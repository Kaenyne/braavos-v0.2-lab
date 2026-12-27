"""
Comprehensive unit tests for BRAAVOS v0.3 Real-Time Calculus (RTC) Admission Engine.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys

import pytest

_THIS_DIR = Path(__file__).resolve().parent
_DEFAULT_REPO = Path(os.environ.get("BRAAVOS_REPO_ROOT", str(Path(__file__).resolve().parents[2])))
for _p in (str(_THIS_DIR), str(_DEFAULT_REPO)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rtc_admission as RTC  # noqa: E402
from v02.compiler import compile_file  # noqa: E402


# =============================================================================
# 1. Core Discrete-Time RTC Curve Operators
# =============================================================================
def test_pjd_arrival_curve_exact_discrete_staircase():
    alpha = RTC.pjd_arrival_curve(horizon=20, period_clks=4.0, jitter_clks=0.0, burst_words=1)
    assert alpha[0] == 0
    assert alpha[1] == 1
    assert alpha[4] == 1
    assert alpha[5] == 2
    assert alpha[8] == 2
    assert alpha[9] == 3
    assert alpha[20] == 5
    assert pytest.approx(alpha.asymptotic_rate) == 0.25


def test_pjd_arrival_curve_with_wheel_jitter_and_burst():
    # Non-uniform wheel gap jitter J = d_max - d_min = 4, period = 8, burst B = 2
    alpha = RTC.pjd_arrival_curve(
        horizon=20, period_clks=8.0, jitter_clks=4.0, burst_words=2, min_spacing_clks=2.0
    )
    assert alpha[0] == 0
    # Peak cap ceil(t/2): t=1 -> 1, t=2 -> 1, t=3 -> 2
    assert alpha[1] == 1
    assert alpha[2] == 1
    assert alpha[3] == 2
    # At t=5: (2-1) + ceil((5+4)/8) = 1 + 2 = 3; peak cap ceil(5/2) = 3
    assert alpha[5] == 3


def test_periodic_pattern_arrival_curve_exact_be_st_offsets():
    # Byte-Engine ST loop: SRAM #3 accesses at offsets [0, 2] mod 6
    alpha_st = RTC.periodic_pattern_arrival_curve(horizon=18, period=6, active_offsets=(0, 2))
    assert alpha_st[0] == 0
    assert alpha_st[1] == 1
    assert alpha_st[2] == 1  # minimum 2-cycle gap between FETCH and ST!
    assert alpha_st[3] == 2  # cycles 0 and 2!
    assert alpha_st[6] == 2
    assert alpha_st[7] == 3
    assert alpha_st[12] == 4
    assert pytest.approx(alpha_st.asymptotic_rate) == 2.0 / 6.0


def test_leftover_service_curve_thiele_exact():
    # Raw SRAM #3 bus beta(t) = t minus a 3-cycle contiguous burst alpha(t) = min(t, 3)
    beta = RTC.linear_curve(horizon=10, rate=1)
    alpha_hi = RTC.burst_blocker_arrival_curve(horizon=10, burst_clks=3)
    rem = RTC.leftover_service_curve(beta, alpha_hi)
    assert list(rem.values) == [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7]

    # Raw SRAM #3 bus minus BE ST [0, 2] mod 6
    beta12 = RTC.linear_curve(horizon=12, rate=1)
    alpha_st = RTC.periodic_pattern_arrival_curve(horizon=12, period=6, active_offsets=(0, 2))
    rem_st = RTC.leftover_service_curve(beta12, alpha_st)
    # t=0:0, t=1:0, t=2:1, t=3:1, t=4:2, t=5:3, t=6:4
    assert list(rem_st.values[:7]) == [0, 0, 1, 1, 2, 3, 4]
    assert pytest.approx(rem_st.asymptotic_rate) == 4.0 / 6.0


def test_backlog_and_delay_bounds_exact():
    # Producer pushes 1 word/clock for 8 words; DMA blocked for K=2 + 1-clk visibility => beta(t)=max(0, t-3)
    alpha = RTC.pjd_arrival_curve(horizon=20, period_clks=1.0, max_words=8)
    beta_cyc = RTC.leftover_service_curve(
        RTC.linear_curve(20, 1), RTC.burst_blocker_arrival_curve(20, 2)
    )
    beta_w = RTC.scale_service_to_words(beta_cyc, 1, startup_clks=1)
    b_max, t_b = RTC.backlog_bound(alpha, beta_w)
    d_max, t_d = RTC.delay_bound(alpha, beta_w)
    assert b_max == 3
    assert d_max == 3
    assert t_b >= 1 and t_d >= 1


# =============================================================================
# 2. Exact `braavos_fifo.v` full && pop Rejection Semantics (`B_max <= 3` vs `4`)
# =============================================================================
def test_braavos_fifo_full_and_pop_cliff_3_vs_4():
    # K=2 blocked cycles + 1-clk sync visibility => B_max=3 (ADMITTED)
    # K=3 blocked cycles + 1-clk sync visibility => B_max=4 (REJECTED by exact <=3, FALSE-ADMITTED by naive <=4!)
    prof_safe = RTC.Sram3WorkloadProfile(
        name="cliff_K2_safe",
        horizon_clks=64,
        host=RTC.HostSpiTrafficProfile(active=True, explicit_burst_clks=2),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_fast_rx", direction="rx",
                word_bits=1, word_period_clks=1.0, total_words=8,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
            ),
        ),
    )
    rep_safe = RTC.evaluate_rtc_admission(prof_safe)
    assert rep_safe.admitted is True
    assert rep_safe.flows[0].b_max == 3
    assert rep_safe.flows[0].naive_false_admit is False

    prof_drop = RTC.Sram3WorkloadProfile(
        name="cliff_K3_full_and_pop_drop",
        horizon_clks=64,
        host=RTC.HostSpiTrafficProfile(active=True, explicit_burst_clks=3),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_fast_rx", direction="rx",
                word_bits=1, word_period_clks=1.0, total_words=8,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
            ),
        ),
    )
    rep_drop = RTC.evaluate_rtc_admission(prof_drop)
    assert rep_drop.admitted is False
    assert rep_drop.naive_admitted is True  # Naive <=4 would falsely admit!
    assert rep_drop.flows[0].b_max == 4
    assert rep_drop.flows[0].naive_false_admit is True


def test_xbar_pre_kick_startup_delay_cliff_3_vs_4():
    # Thread pushes 1 word/clk, kicks DMA via XBAR after K pre-kick words:
    #   startup_delay_clks = K - 1 (+ 1-clk sync visibility = K clks total)
    #   K=3 => B_max=3 (ADMITTED), K=4 => B_max=4 (REJECTED: simultaneous push&&pop at cnt==4!)
    for pre_kick, expect_admit, expect_bmax in ((3, True, 3), (4, False, 4)):
        prof = RTC.Sram3WorkloadProfile(
            name=f"xbar_prekick_{pre_kick}",
            horizon_clks=64,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_xbar_rx", direction="rx",
                    word_bits=1, word_period_clks=1.0, total_words=8,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                    startup_delay_clks=pre_kick - 1,
                ),
            ),
        )
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is expect_admit
        assert rep.flows[0].b_max == expect_bmax


# =============================================================================
# 3. 4-Master SRAM #3 Hierarchy & Host-SPI-Tips-The-Scale Cliff
# =============================================================================
def test_4_master_sram3_host_tips_the_scale():
    # BE ST (33.33%) + DMA0 P=2 (50.00%) + DMA1 P=6 (16.67%) = 100.00%
    # Host OFF => ADMITTED (B_max <= 3); Host ON (+1.5625% => 101.56%) => REJECTED!
    base_flows = (
        RTC.ThreadFlowSpec(
            tid=0, name="dma0_rx", direction="rx",
            word_bits=1, word_period_clks=2.0, total_words=None,
            wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
        ),
        RTC.ThreadFlowSpec(
            tid=1, name="dma1_rx", direction="rx",
            word_bits=3, word_period_clks=6.0, total_words=None,
            wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
        ),
    )

    rep_off = RTC.evaluate_rtc_admission(
        RTC.Sram3WorkloadProfile(
            name="4m_host_off_100pct",
            horizon_clks=512,
            host=RTC.HostSpiTrafficProfile(active=False),
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=base_flows,
        )
    )
    assert rep_off.admitted is True
    assert pytest.approx(rep_off.sram3_bus.total_util_pct, abs=0.05) == 100.0

    rep_on = RTC.evaluate_rtc_admission(
        RTC.Sram3WorkloadProfile(
            name="4m_host_on_101p56pct",
            horizon_clks=512,
            host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=base_flows,
        )
    )
    assert rep_on.admitted is False
    assert rep_on.sram3_bus.total_util_pct > 101.0
    assert rep_on.flows[1].admitted is False


def test_sram4_offload_escapes_sram3_congestion():
    # BE ST (33.3%) + DMA0 P=2 (50%) + DMA1 P=2 (50%) = 133.3% on SRAM #3 -> REJECTED
    # Moving DMA1 to SRAM #4 (sram_sel=1) -> SRAM #3 is 83.3%, SRAM #4 is 50% -> ADMITTED!
    def _make(dma1_sram: int) -> RTC.RtcAdmissionReport:
        return RTC.evaluate_rtc_admission(
            RTC.Sram3WorkloadProfile(
                name=f"sram_sel_{dma1_sram}",
                horizon_clks=256,
                byte_engine=RTC.ByteEngineProfile.st_contender(),
                flows=(
                    RTC.ThreadFlowSpec(
                        tid=0, name="dma0_rx", direction="rx",
                        word_bits=1, word_period_clks=2.0, total_words=32,
                        wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                    ),
                    RTC.ThreadFlowSpec(
                        tid=1, name="dma1_rx", direction="rx",
                        word_bits=1, word_period_clks=2.0, total_words=32,
                        wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=dma1_sram,
                    ),
                ),
            )
        )

    assert _make(0).admitted is False
    rep_s4 = _make(1)
    assert rep_s4.admitted is True
    assert rep_s4.flows[1].b_max == 1


def test_rtl_rr_mode_vs_strict_priority_mode():
    # When DMA0 and DMA1 both saturate SRAM #3 equally (P=2 each, BE idle),
    # strict_priority reserves 50% for DMA0 and leaves 50% for DMA1, so both admit.
    # When DMA0 demands 60% and DMA1 demands 30% (total 90% <= 100%), both admit under both modes.
    flows = (
        RTC.ThreadFlowSpec(
            tid=0, name="dma0", direction="rx",
            word_bits=1, word_period_clks=2.0, total_words=32,
            wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
        ),
        RTC.ThreadFlowSpec(
            tid=1, name="dma1", direction="rx",
            word_bits=1, word_period_clks=2.0, total_words=32,
            wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
        ),
    )
    for mode in ("strict_priority", "rtl_rr"):
        rep = RTC.evaluate_rtc_admission(
            RTC.Sram3WorkloadProfile(name=f"arb_{mode}", horizon_clks=256, flows=flows, dma_arb_mode=mode)
        )
        assert rep.admitted is True


# =============================================================================
# 4. Byte-Engine RX-Drain Consumer Mode
# =============================================================================
def test_byte_engine_rx_drain_rate_cliff():
    # BE drains T0 RX FIFO in 35 clks/word (woken in 6 clks from WAITEV)
    # P=36 clks/word => ADMITTED (B_max=1); P=28 clks/word (N=24) => REJECTED (B_max >= 4)
    for period, expect_admit in ((36.0, True), (28.0, False)):
        prof = RTC.Sram3WorkloadProfile(
            name=f"be_drain_P{int(period)}",
            horizon_clks=1024,
            byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=35, first_service_clks=6),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_rx", direction="rx",
                    word_bits=8, word_period_clks=period, total_words=24,
                    wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
                ),
            ),
        )
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is expect_admit


# =============================================================================
# 5. CRC0 / CRC1 2-Unit Resource Mutex Verification
# =============================================================================
def test_crc_mutex_checks():
    # Valid: CRC0 on T0 TX, CRC1 on T1 RX
    ok = RTC.verify_crc_mutex(
        (
            RTC.CrcClaim(crc_idx=0, tid=0, direction="tx"),
            RTC.CrcClaim(crc_idx=1, tid=1, direction="rx"),
        )
    )
    assert ok.admitted is True
    assert ok.units_used == 2

    # Conflict: both T0 TX and T2 TX claim CRC0
    dup = RTC.verify_crc_mutex(
        (
            RTC.CrcClaim(crc_idx=0, tid=0, direction="tx"),
            RTC.CrcClaim(crc_idx=0, tid=2, direction="tx"),
        )
    )
    assert dup.admitted is False
    assert any("CRC0 resource mutex conflict" in c for c in dup.conflicts)

    # Exceeds 2 physical units
    too_many = RTC.verify_crc_mutex(
        (
            RTC.CrcClaim(crc_idx=0, tid=0, direction="tx"),
            RTC.CrcClaim(crc_idx=1, tid=1, direction="rx"),
            RTC.CrcClaim(crc_idx=1, tid=2, direction="rx"),
        )
    )
    assert too_many.admitted is False
    assert any("exceeding 2 physical CRC units" in c for c in too_many.conflicts)


# =============================================================================
# 6. Drop-In `CompiledProtocol` Integration (`analyze_compiled_protocol`)
# =============================================================================
@pytest.mark.parametrize(
    "bproto_name",
    [
        "eth_10baset_fd.bproto",
        "xbar_dma_bridge.bproto",
        "uart_fd.bproto",
        "asym_4thr_wheel.bproto",
        "dpll_eth_rx.bproto",
    ],
)
def test_analyze_compiled_protocol_real_examples(bproto_name: str):
    ex_path = _DEFAULT_REPO / "v02" / "compiler" / "examples" / bproto_name
    if not ex_path.exists():
        pytest.skip(f"Example not found: {ex_path}")
    comp = compile_file(str(ex_path))
    rep = RTC.analyze_compiled_protocol(comp)
    assert rep.admitted is True, rep.format_report()
    assert rep.crc_mutex.admitted is True
    # Verify JSON serialization and human-readable report formatting
    d = rep.to_dict()
    encoded = json.dumps(d)
    assert json.loads(encoded)["admitted"] is True
    assert "BRAAVOS v0.3 Real-Time Calculus Admission Report" in rep.format_report()


def test_analyze_compiled_protocol_eth_10baset_with_host_and_crc_check():
    ex_path = _DEFAULT_REPO / "v02" / "compiler" / "examples" / "eth_10baset_fd.bproto"
    if not ex_path.exists():
        pytest.skip(f"Example not found: {ex_path}")
    comp = compile_file(str(ex_path))
    rep = RTC.analyze_compiled_protocol(
        comp,
        host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
    )
    assert rep.admitted is True
    assert rep.crc_mutex.units_used == 2
    assert rep.crc_mutex.admitted is True


# =============================================================================
# 7. Showcase Multi-Protocol Admission Certificates
# =============================================================================
def test_all_four_showcase_workloads_admitted():
    profiles = RTC.build_showcase_profiles()
    assert set(profiles.keys()) == {
        "overlap_4thr_15p25mbps",
        "dmx512_dual_ch_dma",
        "line8b10b_5mbps_be_decoder",
        "eth_10baset_fd_dma0_rx",
    }
    for key, prof in profiles.items():
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is True, f"Showcase {key} failed:\n{rep.format_report()}"
        assert rep.max_b_max <= RTC.FIFO_SAFE_BACKLOG or any(
            f.service_agent == "prefill_only" for f in rep.flows
        )
        # Specifically verify 8b/10b 106 < 120 clks/sym has B_max == 1
        if key == "line8b10b_5mbps_be_decoder":
            assert rep.flows[0].b_max == 1
            assert rep.flows[0].arrival_rate_mwps < rep.flows[0].service_rate_mwps
        # Verify 10BASE-T dual CRC0/CRC1 mutex check passed
        if key == "eth_10baset_fd_dma0_rx":
            assert rep.crc_mutex.units_used == 2
            assert rep.crc_mutex.admitted is True


def test_fifo_exclusive_ownership_mutex_rejects_same_fifo_overlap():
    """Concurrent active masters (e.g. Host SPI + DMA0) on the same (tid, dir) FIFO must be rejected statically."""
    for direction in ("tx", "rx"):
        prof = RTC.Sram3WorkloadProfile(
            name=f"fifo_conflict_{direction}",
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name=f"dma0_{direction}", direction=direction,
                    word_period_clks=64.0, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=0, name=f"host_{direction}", direction=direction,
                    word_period_clks=64.0, service_agent="host", sram_sel=0,
                ),
            ),
            horizon_clks=256,
        )
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is False
        assert any("FIFO ownership conflict" in v for v in rep.violations)

    # Disjoint FIFOs (T0 TX via DMA0, T0 RX via Host) remain cleanly admitted
    prof_ok = RTC.Sram3WorkloadProfile(
        name="fifo_disjoint_ok",
        flows=(
            RTC.ThreadFlowSpec(tid=0, name="dma0_tx", direction="tx", word_period_clks=64.0, service_agent="dma0", sram_sel=0),
            RTC.ThreadFlowSpec(tid=0, name="host_rx", direction="rx", word_period_clks=64.0, service_agent="host", sram_sel=0),
        ),
        horizon_clks=256,
    )
    rep_ok = RTC.evaluate_rtc_admission(prof_ok)
    assert rep_ok.admitted is True

