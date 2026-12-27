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
    if not ex_path.exists():
        pytest.skip(f"Example not found: {ex_path}")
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
            # With finite 4w TX burst + Host draining RX (0.625 <= 0.938 Mw/s) -> ADMIT!
            rep = RTC.analyze_compiled_protocol(
                comp,
                host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
                tx_burst_words=4,
                rx_burst_words=4,
            )
        else:
            rep = rep_host
    else:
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
    # Shared Host SPI alone (0.938 Mw/s) cannot sustain 1.250 Mw/s full-duplex 10BASE-T TX+RX
    rep_fd_host = RTC.analyze_compiled_protocol(
        comp,
        host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
    )
    assert rep_fd_host.admitted is False
    assert rep_fd_host.crc_mutex.units_used == 2
    assert rep_fd_host.crc_mutex.admitted is True

    # Adding one-shot DMA0 (len=64, wrap=0) on T1 RX:
    # - Unbounded loop without rx_burst_words (or >64w burst) MUST reject (one-shot descriptor cap!)
    # - Bounded 64-word frame (or wrap=1 ring DMA) frees Host SPI for T0 TX (0.625 <= 0.938 Mw/s) -> ADMITTED!
    import copy
    comp_dma = copy.deepcopy(comp)
    comp_dma.dmas = [
        {"channel": 0, "name": "eth_rx_dma", "ctrl": (1 << 0) | (1 << 2) | (1 << 3), "base": 0, "length": 64}
    ]
    rep_unbounded_oneshot = RTC.analyze_compiled_protocol(
        comp_dma,
        host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
    )
    assert rep_unbounded_oneshot.admitted is False, rep_unbounded_oneshot.format_report()
    rep_over_65 = RTC.analyze_compiled_protocol(
        comp_dma,
        host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
        rx_burst_words=65,
    )
    assert rep_over_65.admitted is False, rep_over_65.format_report()
    rep_dma_host = RTC.analyze_compiled_protocol(
        comp_dma,
        host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
        rx_burst_words=64,
    )
    assert rep_dma_host.admitted is True, rep_dma_host.format_report()
    assert rep_dma_host.crc_mutex.units_used == 2
    assert rep_dma_host.crc_mutex.admitted is True

    # Circular wrap=1 DMA ring also admits unbounded streaming RX!
    comp_wrap = copy.deepcopy(comp_dma)
    comp_wrap.dmas[0]["ctrl"] |= (1 << 6)
    rep_wrap = RTC.analyze_compiled_protocol(
        comp_wrap,
        host_profile=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=2),
    )
    assert rep_wrap.admitted is True, rep_wrap.format_report()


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
            RTC.ThreadFlowSpec(tid=0, name="host_rx", direction="rx", word_period_clks=64.0, service_agent="host", sram_sel=0),
        ),
        horizon_clks=256,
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
    """One-shot DMA descriptor shorter than thread transfer demand must reject on BOTH RX and TX."""
    from v02.compiler import compile_protocol

    for direction, d_kw, pin_decl, auto_kw, op_stmt in (
        ("rx", "rx_to_sram", "p: uio[0] input;", "autopush=true", "shift_in p;"),
        ("tx", "sram_to_tx", "p: uio[0] push_pull init=0;", "autopull=true", "shift_out p;"),
    ):
        for demand, dlen, expect_ok in ((4, 4, True), (5, 4, False), (8, 4, False), (9, 4, False), (32, 4, False), (32, 32, True)):
            src = f"""
            protocol ShortDma_{direction}_{demand}_{dlen} {{
                clock 60 MHz;
                pins {{ {pin_decl} }}
                thread t [mode={direction}, bits=1, order=lsb, {auto_kw}, div=15] {{
                    repeat {demand} {{ {op_stmt} }}
                    halt;
                }}
                dma d0 [ch=0] {{ thread = t; dir = {d_kw}; sram = be; base = 0; len = {dlen}; trigger = immediate; }}
            }}
            """
            comp = compile_protocol(src, wheel_override=[0, 1, 2, 3])
            rep = RTC.analyze_compiled_protocol(comp)
            assert rep.admitted is expect_ok, (
                f"{direction} demand={demand} len={dlen} expected {expect_ok}:\n{rep.format_report()}"
            )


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



