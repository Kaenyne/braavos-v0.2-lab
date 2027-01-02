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
    assert any(not f.admitted for f in rep_on.flows)


def test_sram4_offload_escapes_sram3_congestion():
    # BE ST (33.3%) + DMA0 P=4 (25%, SRAM#3) + DMA1 P=2 (50%, SRAM#3) = 108.3% on SRAM #3 -> REJECTED
    # Moving DMA1 to SRAM #4 (sram_sel=1) isolates DMA1 from SRAM #3 while keeping additive
    # worst-case contention safe (DMA0 >= 33.3% >= 25%, DMA1 >= 75% >= 50%) -> ADMITTED even with Host ON!
    def _make(dma1_sram: int, host_on: bool = False) -> RTC.RtcAdmissionReport:
        return RTC.evaluate_rtc_admission(
            RTC.Sram3WorkloadProfile(
                name=f"sram_sel_{dma1_sram}_host_{int(host_on)}",
                horizon_clks=512,
                host=RTC.HostSpiTrafficProfile(active=host_on, spi_half_clks=2),
                byte_engine=RTC.ByteEngineProfile.st_contender(),
                flows=(
                    RTC.ThreadFlowSpec(
                        tid=0, name="dma0_rx", direction="rx",
                        word_bits=2, word_period_clks=4.0, total_words=32,
                        wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                    ),
                    RTC.ThreadFlowSpec(
                        tid=1, name="dma1_rx", direction="rx",
                        word_bits=1, word_period_clks=2.0, total_words=64,
                        wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=dma1_sram,
                    ),
                ),
            )
        )

    assert _make(0).admitted is False
    rep_s4 = _make(1, host_on=False)
    assert rep_s4.admitted is True, rep_s4.format_report()
    assert rep_s4.flows[1].b_max <= 2
    rep_s4_host = _make(1, host_on=True)
    assert rep_s4_host.admitted is True, rep_s4_host.format_report()


def test_p7_plus_host_non_overlapping_split_bank_contention_rejected():
    # Regression: BE ST (33.3%) + Host SPI (1.56%) + DMA0 P=2 (50%, SRAM#3) + DMA1 P=2 (50%, SRAM#4)
    # Because SRAM #3 blocking (Host+BE) and DMA1 Ext2 port cycles can fall on disjoint clocks,
    # worst-case additive contention leaves DMA0 only 32.55% (< 50%) under rtl_rr -> MUST REJECT!
    prof = RTC.Sram3WorkloadProfile(
        name="p7_plus_host_448w",
        horizon_clks=1024,
        host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
        byte_engine=RTC.ByteEngineProfile.st_contender(),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_dma0_sram3", direction="rx", word_bits=1, word_period_clks=2.0,
                total_words=448, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="t1_dma1_sram4", direction="rx", word_bits=1, word_period_clks=2.0,
                total_words=448, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=1,
            ),
        ),
    )
    rep = RTC.evaluate_rtc_admission(prof)
    assert rep.admitted is False, rep.format_report()
    assert rep.flows[0].admitted is False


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
    "bproto_name,reader_mode",
    [
        ("eth_10baset_fd.bproto", "fd_exceeds_host"),
        ("xbar_dma_bridge.bproto", "self_dma"),
        ("uart_fd.bproto", "host"),
        ("asym_4thr_wheel.bproto", "none"),
        ("dpll_eth_rx.bproto", "too_fast_for_host"),
    ],
)
def test_analyze_compiled_protocol_real_examples(bproto_name: str, reader_mode: str):
    ex_path = _DEFAULT_REPO / "v02" / "compiler" / "examples" / bproto_name
    assert ex_path.is_file(), f"Required committed example missing: {ex_path}"
    comp = compile_file(str(ex_path))
    if reader_mode in ("host", "too_fast_for_host", "fd_exceeds_host"):
        # Without any DMA, BE, or Host reader attached, an unbounded streaming RX/TX loop MUST be rejected!
        rep_unbacked = RTC.analyze_compiled_protocol(comp)
        assert rep_unbacked.admitted is False, (
            f"Unbacked streaming {bproto_name} must be rejected without a reader:\n{rep_unbacked.format_report()}"
        )
        rep_host = RTC.analyze_compiled_protocol(
            comp,
            host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
        )
        if reader_mode == "too_fast_for_host":
            # dpll_eth_rx arrives at 1.250 Mw/s > Host SPI 0.938 Mw/s -> MUST reject Host, admit finite <=4w burst!
            assert rep_host.admitted is False, rep_host.format_report()
            rep = RTC.analyze_compiled_protocol(comp, rx_burst_words=4)
        elif reader_mode == "fd_exceeds_host":
            # Full-duplex 10BASE-T TX+RX = 0.625+0.625 = 1.250 Mw/s > shared Host SPI 0.938 Mw/s -> REJECT!
            assert rep_host.admitted is False, rep_host.format_report()
            # With finite 4w TX burst + ideal-wire 15 MHz Host draining RX (0.625 <= 0.938 Mw/s) -> ADMIT!
            rep = RTC.analyze_compiled_protocol(
                comp,
                host_profile=RTC.HostSpiTrafficProfile(
                    active=True, spi_half_clks=2, include_protocol_overhead=False,
                ),
                tx_burst_words=4,
                rx_burst_words=4,
            )
        else:
            rep = rep_host
    else:
        rep = RTC.analyze_compiled_protocol(comp)
    assert rep.admitted is True, rep.format_report()
    assert rep.crc_mutex.admitted is True
    # Verify JSON serialization and human-readable report formatting (version-aware, ECR D2)
    d = rep.to_dict()
    encoded = json.dumps(d)
    assert json.loads(encoded)["admitted"] is True
    assert f"BRAAVOS {rep.hw_rev} Real-Time Calculus Admission Report" in rep.format_report()


def test_analyze_compiled_protocol_eth_10baset_with_host_and_crc_check():
    ex_path = _DEFAULT_REPO / "v02" / "compiler" / "examples" / "eth_10baset_fd.bproto"
    assert ex_path.is_file(), f"Required committed example missing: {ex_path}"
    comp = compile_file(str(ex_path))
    ideal_15mhz_host = RTC.HostSpiTrafficProfile(
        active=True, spi_half_clks=2, include_protocol_overhead=False,
    )
    # Shared Host SPI alone (even at ideal-wire 0.938 Mw/s) cannot sustain 1.250 Mw/s full-duplex 10BASE-T TX+RX
    rep_fd_host = RTC.analyze_compiled_protocol(
        comp,
        host_profile=ideal_15mhz_host,
    )
    assert rep_fd_host.admitted is False
    assert rep_fd_host.crc_mutex.units_used == 2
    assert rep_fd_host.crc_mutex.admitted is True

    # Adding one-shot DMA0 (len=64, wrap=0) on T1 RX:
    # - Unbounded loop without rx_burst_words (or >64w burst) MUST reject (one-shot descriptor cap!)
    # - Bounded 64-word frame frees ideal-wire 15 MHz Host SPI for T0 TX (0.625 <= 0.938 Mw/s) -> ADMITTED!
    import copy
    comp_dma = copy.deepcopy(comp)
    comp_dma.dmas = [
        {"channel": 0, "name": "eth_rx_dma", "ctrl": (1 << 0) | (1 << 2) | (1 << 3), "base": 0, "length": 64}
    ]
    rep_unbounded_oneshot = RTC.analyze_compiled_protocol(
        comp_dma,
        host_profile=ideal_15mhz_host,
    )
    assert rep_unbounded_oneshot.admitted is False, rep_unbounded_oneshot.format_report()
    rep_over_65 = RTC.analyze_compiled_protocol(
        comp_dma,
        host_profile=ideal_15mhz_host,
        rx_burst_words=65,
    )
    assert rep_over_65.admitted is False, rep_over_65.format_report()
    rep_dma_host = RTC.analyze_compiled_protocol(
        comp_dma,
        host_profile=ideal_15mhz_host,
        rx_burst_words=64,
    )
    assert rep_dma_host.admitted is True, rep_dma_host.format_report()
    assert rep_dma_host.crc_mutex.units_used == 2
    assert rep_dma_host.crc_mutex.admitted is True

    # Hardware wrap=1 only wraps SRAM address (`dma_issue_rem` still halts after `len` words),
    # so unbounded streaming RX MUST still be rejected unless rx_burst_words <= len!
    comp_wrap = copy.deepcopy(comp_dma)
    comp_wrap.dmas[0]["ctrl"] |= (1 << 6)
    rep_wrap_unbounded = RTC.analyze_compiled_protocol(
        comp_wrap,
        host_profile=ideal_15mhz_host,
    )
    assert rep_wrap_unbounded.admitted is False, rep_wrap_unbounded.format_report()
    assert "enable wrap" not in rep_wrap_unbounded.format_report().lower()
    rep_wrap_bounded = RTC.analyze_compiled_protocol(
        comp_wrap,
        host_profile=ideal_15mhz_host,
        rx_burst_words=64,
    )
    assert rep_wrap_bounded.admitted is True, rep_wrap_bounded.format_report()


def test_extractor_preserves_dma_and_be_ownership_conflicts():
    """End-to-end ownership check: ir.py rejects duplicate DMA on same FIFO, and analyze_compiled_protocol
    also catches both duplicate DMA descriptors (e.g. hand-built JSON) and DMA + BE on the same FIFO."""
    import copy
    from v02.compiler import compile_protocol
    from v02.compiler.errors import ResourceError

    # 1. Compile-time ResourceError when two DMA declarations claim the same (tid, dir) FIFO
    dup_dma_src = """
    protocol DupDmaOwn {
        clock 60 MHz;
        pins { rx: uio[0] input; }
        thread t [mode=rx, bits=1, order=lsb, autopush=true, div=31] {
            repeat 8 { shift_in rx; }
            halt;
        }
        dma a [ch=0] { thread = t; dir = rx_to_sram; sram = be; base = 0; len = 8; trigger = immediate; }
        dma b [ch=1] { thread = t; dir = rx_to_sram; sram = la; base = 0; len = 8; trigger = immediate; }
    }
    """
    with pytest.raises(ResourceError, match="exclusive FIFO ownership"):
        compile_protocol(dup_dma_src, wheel_override=[0, 1, 2, 3])

    # 2. Extractor-level defense-in-depth: even on a manually crafted CompiledProtocol with 2 DMAs
    #    on the same (tid, dir), analyze_compiled_protocol must preserve BOTH and reject!
    one_dma_src = """
    protocol OneDmaOwn {
        clock 60 MHz;
        pins { rx: uio[0] input; }
        thread t [mode=rx, bits=1, order=lsb, autopush=true, div=31] {
            repeat 8 { shift_in rx; }
            halt;
        }
        dma a [ch=0] { thread = t; dir = rx_to_sram; sram = be; base = 0; len = 8; trigger = immediate; }
    }
    """
    comp_ok = compile_protocol(one_dma_src, wheel_override=[0, 1, 2, 3])
    assert RTC.analyze_compiled_protocol(comp_ok).admitted is True

    comp_dup = copy.deepcopy(comp_ok)
    comp_dup.dmas.append(
        {"channel": 1, "name": "b", "ctrl": 0x0025, "base": 0, "length": 8}
    )
    rep_dup = RTC.analyze_compiled_protocol(comp_dup)
    assert rep_dup.admitted is False, rep_dup.format_report()
    assert any("FIFO ownership conflict" in v for v in rep_dup.violations)

    # 3. Extractor-level DMA + ByteEngine consumer conflict on the same T0 RX FIFO must NOT be masked!
    rep_dma_be = RTC.analyze_compiled_protocol(
        comp_ok,
        be_profile=RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=35),
    )
    assert rep_dma_be.admitted is False, rep_dma_be.format_report()
    assert any("FIFO ownership conflict" in v for v in rep_dma_be.violations)


def test_horizon_truncation_fails_closed():
    """A tiny horizon H=3 or H=4 must never falsely admit an accumulating 32-word no-service burst."""
    for H in (3, 4, 5, 32, 256):
        prof = RTC.Sram3WorkloadProfile(
            name=f"trunc_32w_H{H}",
            horizon_clks=H,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="t0_rx", direction="rx",
                    word_bits=1, word_period_clks=1.0, total_words=32,
                    wheel_d_min=1, wheel_d_max=1, service_agent="none", sram_sel=0,
                ),
            ),
        )
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is False, f"32w unread burst must reject at H={H}:\n{rep.format_report()}"

    # Positive control: 4-word unread burst fits completely within H=4 -> ADMITTED!
    prof_4w = RTC.Sram3WorkloadProfile(
        name="fit_4w_H4",
        horizon_clks=4,
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_rx", direction="rx",
                word_bits=1, word_period_clks=1.0, total_words=4,
                wheel_d_min=1, wheel_d_max=1, service_agent="none", sram_sel=0,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_4w).admitted is True


def test_analyze_compiled_protocol_no_feeder_tx_burst_cliff():
    """Finite unbacked TX bursts admit <=4 words (prefill) and reject >4 words (5, 32) without hardcoding 4."""
    from v02.compiler import compile_protocol

    for n_words, expect_admit in ((3, True), (4, True), (5, False), (32, False)):
        src = f"""
        protocol FiniteUnbackedTx{n_words} {{
            clock 60 MHz;
            pins {{ dout: uio[0] push_pull init=0; }}
            thread tx_only [mode=tx, bits=8, order=msb, autopull=true] {{
                repeat {n_words} {{
                    repeat 8 {{ shift_out dout; }}
                }}
                halt;
            }}
        }}
        """
        comp = compile_protocol(src)
        rep = RTC.analyze_compiled_protocol(comp)
        assert rep.admitted is expect_admit, (
            f"Unbacked {n_words}-word TX expected admitted={expect_admit}, got {rep.admitted}:\n{rep.format_report()}"
        )
        assert rep.flows[0].b_max == n_words


def test_uart_857143_rounding_boundary_smooth():
    """Symmetric strict_rate_tol_pct=2.0 must not have an artificial rounding cliff at 857,143 Hz (69.999988 clks)."""
    ex_path = _DEFAULT_REPO / "v02" / "compiler" / "examples" / "uart_fd.bproto"
    for baud in (857140, 857141, 857142, 857143, 857144, 857145, 1_200_000, 1_500_000):
        comp = compile_file(str(ex_path), bitrate_override=baud, strict_rate_tol_pct=2.0)
        for tr in comp.timing_reports:
            assert abs(tr.error_pct) <= 2.0 + 1e-6, f"baud={baud} exceeded 2%: {tr}"


def test_split_bank_shared_ext2_dma_port_bound():
    """DMA CH0 (SRAM #3) + DMA CH1 (SRAM #4) still share 1 Ext2 DMA port (1 transfer/clk combined)."""
    for arb_mode in ("strict_priority", "rtl_rr"):
        # 1 word/clk each across split banks => 2.0 > 1.0 transfer/clk -> MUST REJECT!
        prof_2x = RTC.Sram3WorkloadProfile(
            name=f"split_bank_1w_each_{arb_mode}",
            horizon_clks=128,
            dma_arb_mode=arb_mode,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="ch0_sram3_rx", direction="rx",
                    word_bits=1, word_period_clks=1.0, total_words=16,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="ch1_sram4_rx", direction="rx",
                    word_bits=1, word_period_clks=1.0, total_words=16,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=1,
                ),
            ),
        )
        rep_2x = RTC.evaluate_rtc_admission(prof_2x)
        assert rep_2x.admitted is False, rep_2x.format_report()

        # 2/3 word/clk each (P=1.5) => 4/3 > 1.0 transfer/clk -> MUST REJECT!
        prof_4_3 = RTC.Sram3WorkloadProfile(
            name=f"split_bank_2_3w_each_{arb_mode}",
            horizon_clks=128,
            dma_arb_mode=arb_mode,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="ch0_sram3_rx", direction="rx",
                    word_bits=1, word_period_clks=1.5, total_words=32,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="ch1_sram4_rx", direction="rx",
                    word_bits=1, word_period_clks=1.5, total_words=32,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=1,
                ),
            ),
        )
        rep_4_3 = RTC.evaluate_rtc_admission(prof_4_3)
        assert rep_4_3.admitted is False, rep_4_3.format_report()

        # 1/2 word/clk each (P=2.0) => 1.0 <= 1.0 transfer/clk -> ADMITTED!
        prof_ok = RTC.Sram3WorkloadProfile(
            name=f"split_bank_half_each_{arb_mode}",
            horizon_clks=128,
            dma_arb_mode=arb_mode,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="ch0_sram3_rx", direction="rx",
                    word_bits=1, word_period_clks=2.0, total_words=32,
                    wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="ch1_sram4_rx", direction="rx",
                    word_bits=1, word_period_clks=2.0, total_words=32,
                    wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=1,
                ),
            ),
        )
        rep_ok = RTC.evaluate_rtc_admission(prof_ok)
        assert rep_ok.admitted is True, rep_ok.format_report()


def test_analyze_compiled_protocol_no_reader_rx_burst_cliff():
    """Finite unread RX bursts admit <=4 words and reject >4 words (5, 6, 32) without hardcoding 3."""
    from v02.compiler import compile_protocol

    for n_words, expect_admit in ((3, True), (4, True), (5, False), (6, False), (32, False)):
        src = f"""
        protocol FiniteUnreadRx{n_words} {{
            clock 60 MHz;
            pins {{ din: uio[0] input; }}
            thread rx_only [mode=rx, bits=8, order=msb, autopush=true] {{
                repeat {n_words} {{
                    repeat 8 {{ shift_in din; }}
                }}
                halt;
            }}
        }}
        """
        comp = compile_protocol(src)
        rep = RTC.analyze_compiled_protocol(comp)
        assert rep.admitted is expect_admit, (
            f"Unread {n_words}-word RX expected admitted={expect_admit}, got {rep.admitted}:\n{rep.format_report()}"
        )
        assert rep.flows[0].b_max == n_words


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
            RTC.ThreadFlowSpec(tid=0, name="host_rx", direction="rx", word_period_clks=640.0, service_agent="host", sram_sel=0),
        ),
        horizon_clks=1024,
    )
    rep_ok = RTC.evaluate_rtc_admission(prof_ok)
    assert rep_ok.admitted is True


def test_smt_timed_tv_preserves_unknown_verdict(monkeypatch):
    """Solver timeout (UNKNOWN) must stay 'UNKNOWN' instead of being mislabeled as 'SAT'."""
    verif_dir = str(_DEFAULT_REPO / "v02" / "verif")
    if verif_dir not in sys.path:
        sys.path.insert(0, verif_dir)
    import smt_timed_tv as tv

    ex_path = _DEFAULT_REPO / "v02" / "compiler" / "examples" / "uart_fd.bproto"
    ct = tv.capture_compiled_threads(ex_path.read_text(), "uart_fd.bproto")[0]

    def fake_verify_pair(*args, **kwargs):
        return tv.PairCheckResult(
            func_status="UNKNOWN",
            timed_status="UNKNOWN" if kwargs.get("check_timing") else None,
            solve_ms=1.0,
            k_a=kwargs.get("k_a", 24),
            k_b=kwargs.get("k_b", 24),
            entries_checked=[0],
            counterexample=None,
        )

    monkeypatch.setattr(tv, "verify_pair", fake_verify_pair)
    res = tv.validate_peephole_translation(ct.raw_items, ct.merged_items, ct.cfg, k_steps=24)
    assert res["verdict"] == "UNKNOWN"
    assert res["k_steps_bound"] == 24
    assert res["counterexample"] is None


def test_short_oneshot_dma_descriptor_rejected_rx_and_tx():
    """DMA descriptor shorter than thread transfer demand must reject on BOTH RX and TX (even when wrap=true)."""
    from v02.compiler import compile_protocol

    for direction, d_kw, pin_decl, auto_kw, op_stmt in (
        ("rx", "rx_to_sram", "p: uio[0] input;", "autopush=true", "shift_in p;"),
        ("tx", "sram_to_tx", "p: uio[0] push_pull init=0;", "autopull=true", "shift_out p;"),
    ):
        for wrap_flag in (False, True):
            wrap_kw = "wrap = true;" if wrap_flag else ""
            for demand, dlen, expect_ok in (
                (4, 4, True),
                (5, 4, False),
                (8, 4, False),
                (9, 4, False),
                (32, 4, False),
                (64, 8, False),
                (32, 32, True),
            ):
                src = f"""
                protocol ShortDma_{direction}_{demand}_{dlen}_w{int(wrap_flag)} {{
                    clock 60 MHz;
                    pins {{ {pin_decl} }}
                    thread t [mode={direction}, bits=1, order=lsb, {auto_kw}, div=15] {{
                        repeat {demand} {{ {op_stmt} }}
                        halt;
                    }}
                    dma d0 [ch=0] {{ thread = t; dir = {d_kw}; sram = be; base = 0; len = {dlen}; {wrap_kw} trigger = immediate; }}
                }}
                """
                comp = compile_protocol(src, wheel_override=[0, 1, 2, 3])
                rep = RTC.analyze_compiled_protocol(comp)
                assert rep.admitted is expect_ok, (
                    f"{direction} wrap={wrap_flag} demand={demand} len={dlen} expected {expect_ok}:\n{rep.format_report()}"
                )
                if not expect_ok:
                    assert "enable wrap" not in rep.format_report().lower()


def test_long_leading_pause_fails_closed_rx_and_tx():
    """A long leading pause exhausting DFS steps before a 32-word burst must fail closed (never admit)."""
    from v02.compiler import compile_protocol

    for direction, pin_decl, auto_kw, op_stmt in (
        ("rx", "p: uio[0] input;", "autopush=true", "shift_in p;"),
        ("tx", "p: uio[0] push_pull init=0;", "autopull=true", "shift_out p;"),
    ):
        src = f"""
        protocol LongPause_{direction} {{
            clock 60 MHz;
            pins {{ {pin_decl} }}
            thread t [mode={direction}, bits=1, order=lsb, {auto_kw}] {{
                repeat 120 {{
                    delay 1000 ticks;
                }}
                repeat 32 {{ {op_stmt} }}
                halt;
            }}
        }}
        """
        comp = compile_protocol(src)
        rep = RTC.analyze_compiled_protocol(comp)
        assert rep.admitted is False, f"LongPause_{direction} falsely admitted:\n{rep.format_report()}"


def test_two_wire_manchester_and_div_rate_pad_regressions():
    """Verify two-wire Manchester senders pack at 2 bundles/bit without false OE stall and div>0 rate pad stays <=2%."""
    from v02.compiler import compile_protocol

    # Two-wire differential Manchester sender with init=0/1 (already driven before loop -> no Hi-Z glitch hazard)
    manch_src = """
    protocol TwoWireManchReg {
        clock 60 MHz;
        bitrate 10 Mbps;
        pins {
            dp: uio[0] push_pull init=0;
            dn: uio[1] push_pull init=1;
        }
        thread tx [mode=tx, bits=12, order=msb, autopull=true] {
            pull;
            repeat 12 {
                at_rate 10 Mbps {
                    enable_oe dp, dn;
                    shift_out_manchester dp, dn;
                }
            }
            halt;
        }
    }
    """
    comp_m = compile_protocol(manch_src)
    assert comp_m.timing_reports and abs(comp_m.timing_reports[0].error_pct) <= 2.0 + 1e-6

    # div>0 rate padding must not round up past +2% budget (S8108_P21 regression: 1.11 Mbps, 5b NRZ)
    nrz_src = """
    protocol DivPadGuardReg {
        clock 60 MHz;
        bitrate 1.11 Mbps;
        pins {
            dout: uio[0] push_pull init=0;
        }
        thread tx [mode=tx, bits=5, order=lsb, autopull=true] {
            pull;
            repeat 5 {
                at_rate 1.11 Mbps {
                    shift_out dout;
                }
            }
            halt;
        }
    }
    """
    comp_n = compile_protocol(nrz_src)
    assert comp_n.timing_reports and comp_n.timing_reports[0].error_pct <= 2.0 + 1e-6


def test_wave14_compiler_and_dual_tx_rtc_regressions():
    """Regression suite for all 6 compiler bugs (BUG-W14D-01/02, BUG-14B-01..04) and dual-TX RTC refinement."""
    from v02.compiler import compile_protocol

    # BUG-W14D-01: if/else forward join must preserve cur_hiz_with_staged (never pack post-join enable_oe + drive)
    c1 = compile_protocol(
        """
        protocol Bug14D01 {
            clock 60 MHz;
            pins { p: uio[0] push_pull init=0; sel: uio[1] input; }
            thread t [mode=tx, bits=8] {
                drive p=1;
                if sel == 1 { tristate p; } else { enable_oe p; }
                enable_oe p;
                drive p=0;
                halt;
            }
        }
        """,
        wheel_override=[0, 1, 2, 3],
    )
    packed_both = [
        i for i, w in enumerate(c1.threads[0].words32)
        if (((w >> 22) & 0x7) != 0) and (((w >> 28) & 0xF) != 0)
    ]
    assert packed_both == []

    # BUG-W14D-02: init=hiz pin prefers Lane 0 (TX_C1) rather than Lane 1 (SS_L1_1 forces OE=1)
    c2 = compile_protocol(
        """
        protocol Bug14D02 {
            clock 60 MHz;
            pins { p: uio[0] push_pull init=hiz; }
            thread t [mode=tx, bits=8] {
                drive p=1;
                delay 80 ns;
                enable_oe p;
                halt;
            }
        }
        """,
        wheel_override=[0, 1, 2, 3],
    )
    assert all(((w >> 19) & 0x7) == 0 for w in c2.threads[0].words32)

    # BUG-14B-01: div>0 small delay on d_min<3 avoids JNZ if_killed_by_ex branch flush overshoot
    cb1 = compile_protocol(
        """
        protocol Bug14B01 {
            clock 60 MHz;
            pins { p: uio[0] push_pull init=0; }
            thread t [mode=tx, bits=8, div=7] {
                drive p=1;
                delay 5 ticks;
                drive p=0;
                halt;
            }
        }
        """,
        wheel_override=[0, 1, 0, 2],
    )
    flows_b1 = [(w >> 13) & 0xF for w in cb1.threads[0].words32]
    assert 2 not in flows_b1 and 3 not in flows_b1

    # BUG-14B-02: exact wheel flush=1 (not 2) on [0,0,1] for delay 4 ticks -> folded dly=3
    cb2 = compile_protocol(
        """
        protocol Bug14B02 {
            clock 60 MHz;
            pins { p: uio[0] push_pull init=0; }
            thread t [mode=tx, bits=8, div=0] {
                drive p=1;
                delay 4 ticks;
                drive p=0;
                halt;
            }
        }
        """,
        wheel_override=[0, 0, 1],
    )
    assert ((cb2.threads[0].words32[0] >> 10) & 0x7) == 3

    # BUG-14B-04: div>0 at_rate pad loop on d_min<3 asymmetric wheel never self-overshoots Pass 4
    cb4 = compile_protocol(
        """
        protocol Bug14B04 {
            clock 60 MHz;
            pins { p: uio[0] push_pull init=0; }
            thread t0 [mode=tx, bits=8, div=2] {
                repeat 4 { at_rate 1 Mbps { drive p=1; } }
                halt;
            }
            thread t1 [mode=tx, bits=8] { halt; }
            thread t2 [mode=tx, bits=8] { halt; }
            thread t3 [mode=tx, bits=8] { halt; }
        }
        """,
        wheel_override=[0, 1, 0, 2, 3, 2],
    )
    assert cb4.timing_reports and cb4.timing_reports[0].achieved_cycles <= 60

    # Dual-TX RTC exact ch1_tx_full_eff model: split-bank TX0+TX1 admits (no double subtraction);
    # same-bank BE_ST + TX0 + TX1 rejects (CH0 static TX push priority starves CH1).
    rep_split_tx = RTC.evaluate_rtc_admission(
        RTC.Sram3WorkloadProfile(
            name="dual_tx_split_ok",
            horizon_clks=256,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="tx0", direction="tx", word_bits=1, word_period_clks=2.0,
                    total_words=32, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0, prefill_words=3,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="tx1", direction="tx", word_bits=1, word_period_clks=2.0,
                    total_words=32, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=1, prefill_words=3,
                ),
            ),
        )
    )
    assert rep_split_tx.admitted is True, rep_split_tx.format_report()
    rep_same_tx_be = RTC.evaluate_rtc_admission(
        RTC.Sram3WorkloadProfile(
            name="dual_tx_same_be_reject",
            horizon_clks=256,
            byte_engine=RTC.ByteEngineProfile.st_contender(),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="tx0", direction="tx", word_bits=1, word_period_clks=2.0,
                    total_words=32, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0, prefill_words=3,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="tx1", direction="tx", word_bits=1, word_period_clks=2.0,
                    total_words=32, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0, prefill_words=3,
                ),
            ),
        )
    )
    assert rep_same_tx_be.admitted is False, rep_same_tx_be.format_report()


def test_invalid_dma_arb_mode_raises_value_error():
    """Any dma_arb_mode outside ('rtl_rr', 'strict_priority') must raise a clear ValueError."""
    from types import SimpleNamespace
    from v02.compiler import compile_protocol

    bad_modes = ("round_robin", "typo", "RTL_RR", "strict", "", "rr", None, 0)
    for bad in bad_modes:
        with pytest.raises(ValueError, match="Invalid dma_arb_mode"):
            RTC.Sram3WorkloadProfile(name="bad_profile", dma_arb_mode=bad)  # type: ignore[arg-type]

        with pytest.raises(ValueError, match="Invalid dma_arb_mode"):
            RTC.Sram3BusSummary(
                host_util_pct=0.0,
                be_util_pct=0.0,
                dma0_util_pct=0.0,
                dma1_util_pct=0.0,
                total_util_pct=0.0,
                beta_host_rate_mcps=60.0,
                beta_be_rate_mcps=60.0,
                beta_dma0_rate_mcps=60.0,
                beta_dma1_rate_mcps=60.0,
                dma_arb_mode=bad,  # type: ignore[arg-type]
            )

        # Defense-in-depth: even a duck-typed profile bypassing Sram3WorkloadProfile.__post_init__
        # must be rejected by evaluate_rtc_admission instead of falling through to strict_priority.
        fake_prof = SimpleNamespace(
            name="duck_bad",
            clock_hz=RTC.DEFAULT_CLOCK_HZ,
            horizon_clks=64,
            host=RTC.HostSpiTrafficProfile(),
            byte_engine=RTC.ByteEngineProfile(),
            flows=(),
            crc_claims=(),
            la_sram4_burst_clks=0,
            la_sram4_period_clks=None,
            dma_arb_mode=bad,
        )
        with pytest.raises(ValueError, match="Invalid dma_arb_mode"):
            RTC.evaluate_rtc_admission(fake_prof)  # type: ignore[arg-type]

    comp = compile_protocol(
        "protocol ArbCheck { clock 60 MHz; pins { p: uio[0] push_pull init=0; } thread t0 { halt; } }"
    )
    for bad in ("round_robin", "typo", ""):
        with pytest.raises(ValueError, match="Invalid dma_arb_mode"):
            RTC.analyze_compiled_protocol(comp, dma_arb_mode=bad)


def test_verify_hard_deadline_tx_supply_pre_edge_semantics():
    """Standalone pre-edge TX supply verifier enforces strict `s + 1 <= t` FIFO visibility."""
    # Empty demands are trivially safe
    r_empty = RTC.verify_hard_deadline_tx_supply([], [1, 2], initial_prefill=0)
    assert r_empty.safe is True
    assert r_empty.total_demands == 0
    assert r_empty.miss_count == 0

    # Crossbar-triggered DMA pushes word 0 at +2; non-blocking TX_PULL at +0 with prefill=0 misses
    r_miss0 = RTC.verify_hard_deadline_tx_supply([0], [2], initial_prefill=0)
    assert r_miss0.safe is False
    assert r_miss0.miss_count == 1
    assert r_miss0.first_miss_index == 0
    assert r_miss0.first_miss_cycle == 0
    assert r_miss0.first_miss_demanded == 1
    assert r_miss0.first_miss_visible_supply == 0
    assert "hard-deadline non-blocking TX requires prefill >= 1 or waiting pull" in r_miss0.reason

    # Same-edge push/pull collision: push at t=1 is NOT visible before posedge 1 (braavos_fifo.v)
    r_same_edge = RTC.verify_hard_deadline_tx_supply([1], [1], initial_prefill=0)
    assert r_same_edge.safe is False
    assert r_same_edge.first_miss_cycle == 1

    # Prefill=1 covers t=0, but back-to-back demand at t=1 misses push at t=1 (visible only at t=2)
    r_prefill1_miss = RTC.verify_hard_deadline_tx_supply([0, 1, 2, 3], [1, 2, 3, 4], initial_prefill=1)
    assert r_prefill1_miss.safe is False
    assert r_prefill1_miss.first_miss_index == 1
    assert r_prefill1_miss.first_miss_cycle == 1
    assert r_prefill1_miss.first_miss_demanded == 2
    assert r_prefill1_miss.first_miss_visible_supply == 1

    # Prefill=2 or delaying first demand to t=2 (strictly after push at t=1) is safe
    r_prefill2 = RTC.verify_hard_deadline_tx_supply([0, 1, 2, 3], [1, 2, 3, 4], initial_prefill=2)
    assert r_prefill2.safe is True
    assert r_prefill2.min_slack_words == 0

    r_delayed = RTC.verify_hard_deadline_tx_supply([2, 3, 4, 5], [1, 2, 3, 4], initial_prefill=0)
    assert r_delayed.safe is True
    assert r_delayed.min_slack_words == 0
    assert r_delayed.to_dict()["safe"] is True


def test_hard_deadline_tx_crossbar_startup_and_elastic_distinction():
    """Distinguish elastic blocking WAIT_TX (admitted) from non-blocking hard-deadline TX (rejected without prefill)."""
    # Crossbar event at t=0 -> DMA issues read at +1, pushes at +2, visible at +3
    fl_elastic = RTC.ThreadFlowSpec(
        tid=0,
        name="tx_elastic",
        direction="tx",
        word_bits=16,
        word_period_clks=4.0,
        total_words=1,
        wheel_d_min=4,
        wheel_d_max=4,
        service_agent="dma0",
        sram_sel=0,
        prefill_words=0,
        startup_delay_clks=1,
        max_service_words=1,
        hard_deadline_tx=False,
    )
    rep_el = RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=64, flows=(fl_elastic,)))
    assert rep_el.admitted is True

    # Same profile with hard_deadline_tx=True and demand at t=0 must be REJECTED
    fl_hard_no_prefill = RTC.ThreadFlowSpec(
        tid=0,
        name="tx_hard_no_prefill",
        direction="tx",
        word_bits=16,
        word_period_clks=4.0,
        total_words=1,
        wheel_d_min=4,
        wheel_d_max=4,
        service_agent="dma0",
        sram_sel=0,
        initial_tx_prefill=0,
        startup_delay_clks=1,
        max_service_words=1,
        hard_deadline_tx=True,
        first_tx_demand_cycle=0,
    )
    rep_hd0 = RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=64, flows=(fl_hard_no_prefill,)))
    assert rep_hd0.admitted is False
    assert rep_hd0.flows[0].hard_deadline_tx is True
    assert rep_hd0.flows[0].hard_deadline_ok is False
    assert "hard-deadline non-blocking TX requires prefill >= 1 or waiting pull" in rep_hd0.flows[0].reason

    # Prefill=1 recovers hard-deadline admission at t=0
    fl_hard_prefill1 = RTC.ThreadFlowSpec(
        tid=0,
        name="tx_hard_prefill1",
        direction="tx",
        word_bits=16,
        word_period_clks=4.0,
        total_words=1,
        wheel_d_min=4,
        wheel_d_max=4,
        service_agent="dma0",
        sram_sel=0,
        initial_tx_prefill=1,
        startup_delay_clks=1,
        max_service_words=1,
        hard_deadline_tx=True,
        first_tx_demand_cycle=0,
    )
    rep_hd1 = RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=64, flows=(fl_hard_prefill1,)))
    assert rep_hd1.admitted is True
    assert rep_hd1.flows[0].hard_deadline_ok is True

    # Splitting event and pull: push at +2 is NOT visible at t=2 (rejected), IS visible at t=3 (admitted)
    for first_cyc, expected in ((2, False), (3, True), (4, True)):
        fl_split = RTC.ThreadFlowSpec(
            tid=0,
            name=f"tx_hard_split_{first_cyc}",
            direction="tx",
            word_bits=16,
            word_period_clks=4.0,
            total_words=1,
            wheel_d_min=4,
            wheel_d_max=4,
            service_agent="dma0",
            sram_sel=0,
            prefill_words=0,
            startup_delay_clks=1,
            max_service_words=1,
            hard_deadline_tx=True,
            first_tx_demand_cycle=first_cyc,
        )
        rep_sp = RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=64, flows=(fl_split,)))
        assert rep_sp.admitted is expected, f"first_cyc={first_cyc}: {rep_sp.flows[0].reason}"


def test_hard_deadline_tx_360_isolated_boundary_grid_exact():
    """Exhaustively verify all 360 (length x prefill x period x offset) isolated TX boundary points."""
    lengths = (1, 4, 8, 32, 64, 512)
    prefills = (0, 1, 2, 3, 4)
    periods = (1, 2, 3, 4)
    offsets = (0, 1, 2)

    true_admit = false_admit = false_reject = true_reject = 0
    zero_off_safe = zero_off_miss = 0
    for n in lengths:
        for q in prefills:
            for p in periods:
                horizon = max(64, n * p + 8)
                for off in offsets:
                    # Exact isolated immediate-start DMA visibility law: word k visible from t = k + 2
                    exact_safe = all((i + 1) <= q + max(0, off + i * p - 1) for i in range(n))
                    fl = RTC.ThreadFlowSpec(
                        tid=0,
                        name="hard_tx_grid",
                        direction="tx",
                        word_bits=16,
                        word_period_clks=float(p),
                        total_words=n,
                        wheel_d_min=p,
                        wheel_d_max=p,
                        service_agent="dma0",
                        sram_sel=0,
                        prefill_words=q,
                        startup_delay_clks=0,
                        max_service_words=n,
                        hard_deadline_tx=True,
                        first_tx_demand_cycle=off,
                    )
                    rep = RTC.evaluate_rtc_admission(
                        RTC.Sram3WorkloadProfile(horizon_clks=horizon, flows=(fl,))
                    )
                    if rep.admitted and exact_safe:
                        true_admit += 1
                    elif rep.admitted and not exact_safe:
                        false_admit += 1
                    elif (not rep.admitted) and exact_safe:
                        false_reject += 1
                    else:
                        true_reject += 1
                    if off == 0:
                        if exact_safe:
                            zero_off_safe += 1
                        else:
                            zero_off_miss += 1

    assert (true_admit, false_admit, false_reject, true_reject) == (307, 0, 0, 53)
    assert (zero_off_safe, zero_off_miss) == (91, 29)


def test_hard_deadline_tx_sram3_contention_and_validation():
    """Host SPI contention delaying DMA's first push breaks a zero-slack hard-deadline TX profile."""
    fl_base = RTC.ThreadFlowSpec(
        tid=0,
        name="tx_hard_tight",
        direction="tx",
        word_bits=16,
        word_period_clks=4.0,
        total_words=4,
        wheel_d_min=4,
        wheel_d_max=4,
        service_agent="dma0",
        sram_sel=0,
        prefill_words=0,
        startup_delay_clks=0,
        max_service_words=4,
        hard_deadline_tx=True,
        first_tx_demand_cycle=2,
    )
    # Uncontested: DMA pushes at t=1, visible at t=2 -> admitted
    rep_iso = RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=64, flows=(fl_base,)))
    assert rep_iso.admitted is True

    # Contested by 1-cycle Host SPI burst on SRAM #3: DMA push delayed to t=2, visible at t=3 -> rejected
    rep_cont = RTC.evaluate_rtc_admission(
        RTC.Sram3WorkloadProfile(
            horizon_clks=64,
            host=RTC.HostSpiTrafficProfile(active=True, explicit_burst_clks=1),
            flows=(fl_base,),
        )
    )
    assert rep_cont.admitted is False
    assert rep_cont.flows[0].hard_deadline_ok is False

    # Input validation guards
    with pytest.raises(ValueError, match="hard_deadline_tx=True is only valid"):
        RTC.ThreadFlowSpec(tid=0, name="bad_rx", direction="rx", word_period_clks=4.0, hard_deadline_tx=True)
    with pytest.raises(ValueError, match="first_tx_demand_cycle must be >= 0"):
        RTC.ThreadFlowSpec(
            tid=0, name="bad_off", direction="tx", word_period_clks=4.0,
            hard_deadline_tx=True, first_tx_demand_cycle=-1,
        )
    with pytest.raises(ValueError, match="conflicting prefill_words"):
        RTC.ThreadFlowSpec(
            tid=0, name="bad_pre", direction="tx", word_period_clks=4.0,
            prefill_words=1, initial_tx_prefill=2,
        )


# =============================================================================
# 8. Track F3 Regressions (BUG-P2B-RTC-01, BUG-P2B-RTC-02, BUG-P2B-RTC-03)
# =============================================================================
def test_bug_p2b_rtc_01_tx_autonomous_refill_skid_burst_contention():
    """BUG-P2B-RTC-01: TX DMA startup burst of min(len, (4 - prefill) + 1) reads contends with peer DMA."""
    # 1. A3_F1_005 reproducer: slow CH0 TX (prefill=0, P=64) starves fast CH1 hard-deadline TX (first_demand=3)
    prof_f1_005 = RTC.Sram3WorkloadProfile(
        name="repro_A3_F1_005",
        horizon_clks=256,
        dma_arb_mode="rtl_rr",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="tx0_hd", direction="tx", word_bits=8, word_period_clks=64.0,
                total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                hard_deadline_tx=True, initial_tx_prefill=0, first_tx_demand_cycle=20, max_service_words=16,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="tx1_hd", direction="tx", word_bits=8, word_period_clks=1.0,
                total_words=8, wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=0,
                hard_deadline_tx=True, initial_tx_prefill=0, first_tx_demand_cycle=3, max_service_words=16,
            ),
        ),
    )
    rep_f1_005 = RTC.evaluate_rtc_admission(prof_f1_005)
    assert rep_f1_005.admitted is False, rep_f1_005.format_report()
    assert rep_f1_005.flows[1].admitted is False

    # 2. A3_F3_079 reproducer: even prefill=3 issues (4 - 3) + 1 = 2 autonomous reads (FIFO slot + skid)
    #    on top of thread demand, colliding with fast split-bank CH1 RX on the shared Ext2 DMA port!
    prof_f3_079 = RTC.Sram3WorkloadProfile(
        name="repro_A3_F3_079",
        horizon_clks=512,
        dma_arb_mode="rtl_rr",
        la_sram4_burst_clks=3,
        la_sram4_period_clks=24,
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="sb_dma0", direction="tx", word_bits=8, word_period_clks=8.0,
                total_words=64, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=1,
                initial_tx_prefill=3, max_service_words=512,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="sb_dma1", direction="rx", word_bits=8, word_period_clks=1.0,
                burst_words=2, total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=0,
                max_service_words=512,
            ),
        ),
    )
    rep_f3_079 = RTC.evaluate_rtc_admission(prof_f3_079)
    assert rep_f3_079.admitted is False, rep_f3_079.format_report()
    assert rep_f3_079.flows[1].admitted is False

    # 3. A3_F8_004 reproducer: slow CH0 TX (prefill=0, P=128) issues 5 autonomous refill+skid reads
    #    starving fast split-bank CH1 RX (P=1, burst=2) on shared Ext2 port!
    prof_f8_004 = RTC.Sram3WorkloadProfile(
        name="repro_A3_F8_004",
        horizon_clks=256,
        dma_arb_mode="rtl_rr",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="slow_tx0_refill", direction="tx", word_bits=8, word_period_clks=128.0,
                total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                initial_tx_prefill=0, max_service_words=32,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="victim_ch1_rx", direction="rx", word_bits=8, word_period_clks=1.0,
                burst_words=2, total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=1,
                max_service_words=32,
            ),
        ),
    )
    rep_f8_004 = RTC.evaluate_rtc_admission(prof_f8_004)
    assert rep_f8_004.admitted is False, rep_f8_004.format_report()
    assert rep_f8_004.flows[1].admitted is False

    # 4. Symmetric reverse direction: slow CH1 TX (prefill=0) starving fast CH0 RX (P=1, burst=3)
    prof_rev = RTC.Sram3WorkloadProfile(
        name="repro_rev_ch1_tx_starves_ch0_rx",
        horizon_clks=256,
        dma_arb_mode="rtl_rr",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="victim_ch0_rx", direction="rx", word_bits=8, word_period_clks=1.0,
                burst_words=3, total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=1,
                max_service_words=32,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="slow_tx1_refill", direction="tx", word_bits=8, word_period_clks=128.0,
                total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=0,
                initial_tx_prefill=0, max_service_words=32,
            ),
        ),
    )
    rep_rev = RTC.evaluate_rtc_admission(prof_rev)
    assert rep_rev.admitted is False, rep_rev.format_report()
    assert rep_rev.flows[0].admitted is False

    # 5. Positive controls: clean low-rate peer flow and capped len=1 TX descriptor still admit!
    prof_clean = RTC.Sram3WorkloadProfile(
        name="clean_dual_dma_with_refill_burst",
        horizon_clks=256,
        dma_arb_mode="rtl_rr",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="slow_tx0", direction="tx", word_bits=8, word_period_clks=128.0,
                total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                initial_tx_prefill=0, max_service_words=32,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="moderate_ch1_rx", direction="rx", word_bits=8, word_period_clks=4.0,
                total_words=16, wheel_d_min=4, wheel_d_max=4, service_agent="dma1", sram_sel=1,
                max_service_words=32,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_clean).admitted is True

    # Finite dma_len=1 caps autonomous refill burst to min(1, 5) = 1
    prof_len1 = RTC.Sram3WorkloadProfile(
        name="capped_len1_tx0_vs_fast_rx1",
        horizon_clks=256,
        dma_arb_mode="rtl_rr",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="len1_tx0", direction="tx", word_bits=8, word_period_clks=128.0,
                total_words=1, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                initial_tx_prefill=0, max_service_words=1,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="fast_rx1", direction="rx", word_bits=8, word_period_clks=1.0,
                total_words=16, wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=1,
                max_service_words=32,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_len1).admitted is True


def test_bug_p2b_rtc_02_hard_deadline_tx_fifo_cap_and_skid_restart_latency():
    """BUG-P2B-RTC-02: Enforce 4+1 TX FIFO+skid ceiling and 2-cycle post-full skid-drain restart latency."""
    # 1. Exact A3_F1_000 (prefill=4) and A3_F1_001 (prefill=0) live-RTL reproducers:
    #    first_tx_demand_cycle=10, period=1, total_words=6, Host explicit_burst_clks=2 -> MISS at t=15!
    for prefill in (4, 0):
        prof_miss = RTC.Sram3WorkloadProfile(
            name=f"repro_A3_F1_pf{prefill}_host2",
            horizon_clks=256,
            host=RTC.HostSpiTrafficProfile(active=True, targets_sram3=True, explicit_burst_clks=2),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="tx0_hd", direction="tx", word_bits=8, word_period_clks=1.0,
                    total_words=6, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                    hard_deadline_tx=True, initial_tx_prefill=prefill, first_tx_demand_cycle=10,
                    max_service_words=16,
                ),
            ),
        )
        rep_miss = RTC.evaluate_rtc_admission(prof_miss)
        assert rep_miss.admitted is False, f"prefill={prefill} must reject:\n{rep_miss.format_report()}"
        assert rep_miss.flows[0].hard_deadline_ok is False
        assert "t=15 clks" in rep_miss.flows[0].reason

        # Razor-edge positive control: 1-cycle Host burst (or idle Host) is safe on frozen RTL!
        for hb in (0, 1):
            prof_ok = RTC.Sram3WorkloadProfile(
                name=f"repro_A3_F1_pf{prefill}_host{hb}",
                horizon_clks=256,
                host=RTC.HostSpiTrafficProfile(active=(hb > 0), targets_sram3=True, explicit_burst_clks=hb),
                flows=prof_miss.flows,
            )
            rep_ok = RTC.evaluate_rtc_admission(prof_ok)
            assert rep_ok.admitted is True, f"prefill={prefill} host={hb} should admit:\n{rep_ok.format_report()}"
            assert rep_ok.flows[0].hard_deadline_ok is True

    # 2. Immediate demand (first_tx_demand_cycle=0) with prefill=4 + Host burst=2 never fills skid -> ADMIT,
    #    whereas first_tx_demand_cycle=1 issues rd #1 at t=0 -> fills skid at t=1 -> 2-cycle stall -> REJECT!
    for fd, expect_ok in ((0, True), (1, False)):
        prof_fd = RTC.Sram3WorkloadProfile(
            name=f"skid_cliff_fd{fd}",
            horizon_clks=64,
            host=RTC.HostSpiTrafficProfile(active=True, targets_sram3=True, explicit_burst_clks=2),
            flows=(
                RTC.ThreadFlowSpec(
                    tid=0, name="tx0_hd", direction="tx", word_bits=8, word_period_clks=1.0,
                    total_words=6, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                    hard_deadline_tx=True, initial_tx_prefill=4, first_tx_demand_cycle=fd,
                    max_service_words=16,
                ),
            ),
        )
        rep_fd = RTC.evaluate_rtc_admission(prof_fd)
        assert rep_fd.admitted is expect_ok, f"fd={fd} expected {expect_ok}:\n{rep_fd.format_report()}"

    # 3. Finite max_service_words=8 with delayed demand t=10 (isolated): DMA pauses while full
    #    and resumes remaining words after t=10 -> must NOT falsely reject!
    prof_fin = RTC.Sram3WorkloadProfile(
        name="delayed_demand_exact_dma_len8_isolated",
        horizon_clks=64,
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="tx0_hd", direction="tx", word_bits=8, word_period_clks=1.0,
                total_words=8, wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                hard_deadline_tx=True, initial_tx_prefill=4, first_tx_demand_cycle=10,
                max_service_words=8,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_fin).admitted is True

    # 4. Standalone verify_hard_deadline_tx_supply enforces physical 4-word FIFO + 1-word skid pre-demand cap
    r_cap5_ok = RTC.verify_hard_deadline_tx_supply(
        [10, 11, 12, 13, 14], [1, 2, 3, 4, 5, 6, 7, 8, 9], initial_prefill=4
    )
    assert r_cap5_ok.safe is True
    r_cap6_miss = RTC.verify_hard_deadline_tx_supply(
        [10, 11, 12, 13, 14, 15], [1, 2, 3, 4, 5, 6, 7, 8, 9], initial_prefill=4
    )
    assert r_cap6_miss.safe is False
    assert r_cap6_miss.first_miss_cycle == 15
    assert r_cap6_miss.first_miss_visible_supply == 5


def test_bug_p2b_rtc_03_profile_and_curve_input_validation():
    """BUG-P2B-RTC-03: Reject non-positive/non-finite/bool horizon_clks, clock_hz, burst, period, and len."""
    import copy
    from types import SimpleNamespace
    from v02.compiler import compile_protocol

    # 1. Sram3WorkloadProfile horizon_clks & clock_hz & LA burst/period guards
    for bad_h in (0, -1, -10, True, False, 1.5, "64", None):
        with pytest.raises(ValueError, match="horizon_clks"):
            RTC.Sram3WorkloadProfile(horizon_clks=bad_h)  # type: ignore[arg-type]

    for bad_clk in (0, 0.0, -60e6, float("nan"), float("inf"), float("-inf"), True, False, None):
        with pytest.raises(ValueError, match="clock_hz"):
            RTC.Sram3WorkloadProfile(clock_hz=bad_clk)  # type: ignore[arg-type]

    with pytest.raises(ValueError, match="la_sram4_burst_clks"):
        RTC.Sram3WorkloadProfile(la_sram4_burst_clks=-1)
    with pytest.raises(ValueError, match="la_sram4_period_clks"):
        RTC.Sram3WorkloadProfile(la_sram4_burst_clks=6, la_sram4_period_clks=4)

    # 2. Defense-in-depth on duck-typed profile passed directly to evaluate_rtc_admission
    def _duck(**overrides):
        base = dict(
            name="duck",
            clock_hz=RTC.DEFAULT_CLOCK_HZ,
            horizon_clks=64,
            host=RTC.HostSpiTrafficProfile(),
            byte_engine=RTC.ByteEngineProfile(),
            flows=(),
            crc_claims=(),
            la_sram4_burst_clks=0,
            la_sram4_period_clks=None,
            dma_arb_mode="rtl_rr",
        )
        base.update(overrides)
        return SimpleNamespace(**base)

    for bad_h in (0, -10, True):
        with pytest.raises(ValueError, match="horizon_clks"):
            RTC.evaluate_rtc_admission(_duck(horizon_clks=bad_h))  # type: ignore[arg-type]
    for bad_clk in (0.0, -60e6, float("nan"), float("inf")):
        with pytest.raises(ValueError, match="clock_hz"):
            RTC.evaluate_rtc_admission(_duck(clock_hz=bad_clk))  # type: ignore[arg-type]

    # 3. analyze_compiled_protocol validation (horizon_clks, clock_hz, burst caps, negative DMA length)
    comp = compile_protocol(
        "protocol ValCheck { clock 60 MHz; pins { p: uio[0] push_pull init=0; } thread t0 { halt; } }"
    )
    for bad_h in (0, -5, True):
        with pytest.raises(ValueError, match="horizon_clks"):
            RTC.analyze_compiled_protocol(comp, horizon_clks=bad_h)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="rx_burst_words"):
        RTC.analyze_compiled_protocol(comp, rx_burst_words=-1)
    with pytest.raises(ValueError, match="tx_burst_words"):
        RTC.analyze_compiled_protocol(comp, tx_burst_words=-1)

    for bad_clk in (0.0, -60e6, float("nan"), float("inf")):
        comp_bad_clk = copy.deepcopy(comp)
        comp_bad_clk.clock_hz = bad_clk
        with pytest.raises(ValueError, match="clock_hz"):
            RTC.analyze_compiled_protocol(comp_bad_clk)

    comp_neg_len = copy.deepcopy(comp)
    comp_neg_len.dmas = [{"channel": 0, "name": "d0", "ctrl": 0x0001, "base": 0, "length": -4}]
    with pytest.raises(ValueError, match="dma length"):
        RTC.analyze_compiled_protocol(comp_neg_len)

    # 4. ThreadFlowSpec, HostSpiTrafficProfile, ByteEngineProfile & curve primitive guards
    for bad_p in (0.0, -4.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=bad_p)
        with pytest.raises(ValueError):
            RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", bitrate_hz=bad_p)
        with pytest.raises(ValueError):
            RTC.pjd_arrival_curve(32, bad_p)

    with pytest.raises(ValueError):
        RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, burst_words=0)
    with pytest.raises(ValueError):
        RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, total_words=-1)
    with pytest.raises(ValueError):
        RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, max_service_words=-1)
    with pytest.raises(ValueError):
        RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, startup_delay_clks=-1)
    with pytest.raises(ValueError):
        RTC.HostSpiTrafficProfile(active=True, spi_half_clks=0)
    with pytest.raises(ValueError):
        RTC.HostSpiTrafficProfile(active=True, explicit_burst_clks=-2)
    with pytest.raises(ValueError):
        RTC.ByteEngineProfile(active=True, loop_clks=0)
    with pytest.raises(ValueError):
        RTC.burst_blocker_arrival_curve(32, -3)
    with pytest.raises(ValueError):
        RTC.pjd_arrival_curve(32, 4.0, jitter_clks=float("nan"))
    with pytest.raises(ValueError):
        RTC.pjd_arrival_curve(32, 4.0, min_spacing_clks=float("inf"))


# =============================================================================
# BRAAVOS v0.4 Opt-In Fair Round-Robin TX DMA Arbitration Tests
# =============================================================================
def test_v04_fair_rr_tx_dma_admits_dual_ch_rejected_on_v03() -> None:
    """Dual-channel concurrent TX DMA starved on v0.3 (CH0 static TX priority) is
    provably admitted on v0.4 (fair RR tx_rr_last, <=1 ready-cycle wait)."""
    flows = (
        RTC.ThreadFlowSpec(
            tid=0,
            name="ch0_tx_burst",
            direction="tx",
            word_bits=1,
            word_period_clks=2.0,
            total_words=24,
            wheel_d_min=2,
            wheel_d_max=2,
            service_agent="dma0",
            sram_sel=0,
            prefill_words=2,
            hard_deadline_tx=True,
            first_tx_demand_cycle=0,
        ),
        RTC.ThreadFlowSpec(
            tid=1,
            name="ch1_tx_stream",
            direction="tx",
            word_bits=1,
            word_period_clks=2.0,
            total_words=24,
            wheel_d_min=2,
            wheel_d_max=2,
            service_agent="dma1",
            sram_sel=0,
            prefill_words=3,
            hard_deadline_tx=True,
            first_tx_demand_cycle=0,
        ),
    )
    prof_v03 = RTC.Sram3WorkloadProfile(
        name="dual_tx_ch0_ch1_shared_sram3",
        horizon_clks=256,
        flows=flows,
    )
    # Default hw_rev == "v0.3": CH0 static TX push priority starves CH1 during startup burst -> REJECT
    rep_v03 = RTC.evaluate_rtc_admission(prof_v03)
    assert rep_v03.hw_rev == "v0.3"
    assert rep_v03.admitted is False
    assert rep_v03.flows[1].admitted is False

    # Opt-in hw_rev == "v0.4" via kwarg override AND via profile field: fair RR admits BOTH!
    rep_v04_kw = RTC.evaluate_rtc_admission(prof_v03, hw_rev="v0.4")
    assert rep_v04_kw.hw_rev == "v0.4"
    assert rep_v04_kw.admitted is True
    assert rep_v04_kw.flows[0].admitted is True
    assert rep_v04_kw.flows[1].admitted is True
    assert rep_v04_kw.to_dict()["hw_rev"] == "v0.4"

    prof_v04 = RTC.Sram3WorkloadProfile(
        name="dual_tx_ch0_ch1_shared_sram3_v04",
        horizon_clks=256,
        flows=flows,
        hw_rev="v0.4",
    )
    rep_v04_prof = RTC.evaluate_rtc_admission(prof_v04)
    assert rep_v04_prof.admitted is True
    assert rep_v04_prof.flows[1].b_max == rep_v04_kw.flows[1].b_max


def test_v04_fair_rr_tx_dma_split_bank_and_overload_rejection() -> None:
    """v0.4 fair RR TX DMA admits split-bank dual TX (SRAM #3 + SRAM #4 <= 100% TX bus)
    while still soundly rejecting >100% combined TX bus overload."""
    # Split-bank: CH0 TX on SRAM #3 (P=2, 50%) + CH1 TX on SRAM #4 (P=2, 50%) = 100% TX bus
    # CH0 has a 16-word burst at P=1 (initially saturates TX bus on v0.3), CH1 needs steady P=2.
    prof_split = RTC.Sram3WorkloadProfile(
        name="dual_tx_split_bank_sram3_sram4",
        horizon_clks=256,
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="ch0_tx_sram3", direction="tx", word_bits=1, word_period_clks=2.0,
                total_words=24, service_agent="dma0", sram_sel=0, prefill_words=3,
                hard_deadline_tx=True, first_tx_demand_cycle=0,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="ch1_tx_sram4", direction="tx", word_bits=1, word_period_clks=2.0,
                total_words=24, service_agent="dma1", sram_sel=1, prefill_words=3,
                hard_deadline_tx=True, first_tx_demand_cycle=0,
            ),
        ),
    )
    rep_v03 = RTC.evaluate_rtc_admission(prof_split, hw_rev="v0.3")
    rep_v04 = RTC.evaluate_rtc_admission(prof_split, hw_rev="v0.4")
    assert rep_v03.admitted is False
    assert rep_v04.admitted is True

    # Overloaded combined TX push bus: CH0 P=1 (100%) + CH1 P=1 (100%) = 200% > 100% -> REJECT even on v0.4!
    prof_over = RTC.Sram3WorkloadProfile(
        name="dual_tx_overloaded_200pct",
        horizon_clks=128,
        hw_rev="v0.4",
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="ch0_tx_100", direction="tx", word_bits=1, word_period_clks=1.0,
                total_words=32, service_agent="dma0", sram_sel=0, prefill_words=3,
                hard_deadline_tx=True, first_tx_demand_cycle=0,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="ch1_tx_100", direction="tx", word_bits=1, word_period_clks=1.0,
                total_words=32, service_agent="dma1", sram_sel=1, prefill_words=3,
                hard_deadline_tx=True, first_tx_demand_cycle=0,
            ),
        ),
    )
    rep_over = RTC.evaluate_rtc_admission(prof_over)
    assert rep_over.admitted is False


def test_v04_hw_rev_validation_fails_closed() -> None:
    """Invalid hw_rev values raise ValueError on profile construction and evaluation."""
    for bad in ("v0.2", "v0.5", "v4", "", 4, None):
        with pytest.raises(ValueError):
            RTC.Sram3WorkloadProfile(hw_rev=bad)  # type: ignore[arg-type]
    prof = RTC.Sram3WorkloadProfile()
    with pytest.raises(ValueError):
        RTC.evaluate_rtc_admission(prof, hw_rev="v9.9")


def test_v04_be_rx_drain_dma_aware_throttle_guard() -> None:
    """Under hw_rev='v0.4', Byte-Engine rx_drain_loop MUST use 35 clks/word whenever
    ANY DMA flow touches SRAM #3, and 26 clks/word ONLY when zero DMA flows touch SRAM #3.
    """
    # 1. Zero DMA flows on SRAM #3: auto rx_drain_loop uses 26 clks/w -> admits P=28 on v0.4, rejects on v0.3!
    prof_be_only = RTC.Sram3WorkloadProfile(
        name="v04_be_only_p28",
        horizon_clks=1024,
        hw_rev="v0.4",
        byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, first_service_clks=6),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_be_rx", direction="rx", word_bits=7, word_period_clks=28.0,
                total_words=24, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
            ),
        ),
    )
    rep_be_only_v04 = RTC.evaluate_rtc_admission(prof_be_only, hw_rev="v0.4")
    rep_be_only_v03 = RTC.evaluate_rtc_admission(prof_be_only, hw_rev="v0.3")
    assert rep_be_only_v04.admitted is True
    assert rep_be_only_v03.admitted is False

    # 2. DMA ONLY on SRAM #4 (sram_sel=1): does NOT trigger dma_sram3_holdoff -> stays 26 clks/w on v0.4!
    prof_be_sram4_dma = RTC.Sram3WorkloadProfile(
        name="v04_be_p28_plus_sram4_dma",
        horizon_clks=1024,
        hw_rev="v0.4",
        byte_engine=RTC.ByteEngineProfile.rx_drain_loop(tid=0, first_service_clks=6),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="t0_be_rx", direction="rx", word_bits=7, word_period_clks=28.0,
                total_words=24, wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="t1_dma0_sram4", direction="rx", word_bits=2, word_period_clks=8.0,
                total_words=64, wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=1,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_be_sram4_dma, hw_rev="v0.4").admitted is True

    # 3. Concurrent DMA on SRAM #3 (sram_sel=0): BOTH auto rx_drain_loop AND explicit loop_clks=26
    #    MUST automatically throttle to 35 clks/w (srv = 60/35 = 1.714 Mw/s) -> REJECT P=28 & P=32, ADMIT P=36 & P=40!
    for dma_p in (4, 8, 12, 16, 24, 32, 48, 64):
        for be_p in (28, 32, 36, 40):
            for explicit_26 in (False, True):
                be_prof = (
                    RTC.ByteEngineProfile.rx_drain_loop(tid=0, loop_clks=26, first_service_clks=6)
                    if explicit_26
                    else RTC.ByteEngineProfile.rx_drain_loop(tid=0, first_service_clks=6)
                )
                prof = RTC.Sram3WorkloadProfile(
                    name=f"v04_be_p{be_p}_dma_p{dma_p}_exp{explicit_26}",
                    horizon_clks=2048,
                    hw_rev="v0.4",
                    byte_engine=be_prof,
                    flows=(
                        RTC.ThreadFlowSpec(
                            tid=0, name="t0_be_rx", direction="rx", word_bits=be_p // 4,
                            word_period_clks=float(be_p), total_words=48,
                            wheel_d_min=4, wheel_d_max=4, service_agent="be", sram_sel=0,
                        ),
                        RTC.ThreadFlowSpec(
                            tid=1, name="t1_dma0_sram3", direction="rx", word_bits=max(1, dma_p // 4),
                            word_period_clks=float(dma_p), total_words=64,
                            wheel_d_min=4, wheel_d_max=4, service_agent="dma0", sram_sel=0,
                        ),
                    ),
                )
                rep = RTC.evaluate_rtc_admission(prof)
                expected = be_p >= 36
                assert abs(rep.flows[0].service_rate_mwps - (60.0 / 35.0)) < 1e-6
                assert rep.admitted is expected, (
                    f"be_p={be_p}, dma_p={dma_p}, explicit_26={explicit_26}: "
                    f"got admitted={rep.admitted}, expected={expected}\n{rep.format_report()}"
                )







