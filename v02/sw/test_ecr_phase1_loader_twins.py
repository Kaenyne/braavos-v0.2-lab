"""Phase 1 ECR unit & regression tests for Track P1-3 (loader, lockstep twins, assembler, bring-up).

Covers every finding and Appendix A probe assigned to Track P1-3:
  - H1:  Inert staging & strict ext_csr_writes allowlist/bitmask pre-validation (zero SPI writes on error)
  - H3:  Host SPI service baudrate compatibility check & allow_host_spi_override
  - H10: Lockstep twins wheel-gap guard for timed / compiled protocols & timing_reports preservation
  - H11 & A12: Explicit launch_strategy, serialized JSON phase-locked launch, public loader staged-state helpers
  - H12: Exact deferred register-write ordering across staging & commit_staged_protocol()
  - M1:  Strict known hw_rev revision map & contradictory profile rejection
  - M3:  Hot-reload open-drain safety (disconnect stale PINSEL before replacing CSR_PIN_OD_MASK, before new PINSEL)
  - M12: Twin wheel length (even 2..8), exact int, and alternation validation at construction
  - M13: Pre-validate start_pc and enabled trap_pc within [0, len(words32)) before SPI I/O
  - M16: Single-buffer SHA-256 verification and JSON decode (TOCTOU elimination)
  - M17: DMA ownership tracking across HOLD/UNDO/RESUME & live peer/pair-mode validation
  - L6:  Strict 32-bit unsigned int validation of source words in build_twin_bundle
  - L7:  Derive twin step_clks from final wheel circular gap and divider
  - L8:  Render wheel_rationale using actual selected twin TIDs and wheel
  - L9:  Validate bring-up CLI arguments before constructing mock or serial board transports
  - L10: Reject bools and floats in v02_asm.validate_csr_addr before range checks
  - L13: Invalidate partially executed commit queues on mid-commit transport failure
"""

from __future__ import annotations

import hashlib
import inspect
import json
from pathlib import Path
import sys
import warnings

import pytest

_SW_DIR = Path(__file__).resolve().parent
_V02_DIR = _SW_DIR.parent
_EX_DIR = _V02_DIR / "examples"
_REPO_ROOT = _V02_DIR.parent
for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_EX_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import lockstep_twins as LT  # noqa: E402
import rp2350_bringup_minimal as B  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_asm as ASM  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler.backend import (  # noqa: E402
    CompiledProtocol,
    CompiledThread,
    TimingReportEntry,
    _build_expected_csr_writes,
)


def _make_chip_loader(baudrate=5_000_000, hw_rev=0x0401, chip_id=L.CHIP_ID):
    chip = B.BehavioralBraavosV041Chip(chip_id=chip_id, hw_rev=hw_rev)
    csn = L.Pin(L.TT_DBV3_CS_PIN, L.Pin.OUT, value=1)
    spi = L.SoftSPI(baudrate=baudrate, handler=chip.handle_spi)
    loader = L.BraavosV02Loader(spi=spi, csn=csn, baudrate=baudrate)
    return loader, chip


def _make_simple_compiled(
    *,
    name="UNIT_PROTO",
    wheel=(0, 1, 0, 1),
    words32=(0x0000_0001, 0x0000_0002, 0x0000_0003, 0x0000_0004),
    div=0,
    start_pc=0,
    trap_pc=0,
    lanecfg=0x0000,
    pinsel=((0, 1, 0, 0),),
    clcs=(),
    tcam_rules=(),
    tcam_ctrl=None,
    ext_csr_writes=(),
    timing_reports=(),
    metadata=None,
):
    w32 = list(words32)
    u16 = []
    for w in w32:
        u16.append(w & 0xFFFF)
        u16.append((w >> 16) & 0xFFFF)
    pos0 = [i for i, t in enumerate(wheel) if t == 0]
    eff_gap = (pos0[1] - pos0[0]) if len(pos0) > 1 else len(wheel)
    thr = CompiledThread(
        tid=0,
        role="tx",
        words32=w32,
        words_u16=u16,
        labels={},
        div=div,
        shift=0x077,
        lanecfg=lanecfg,
        lanein0=0,
        lanein1=0,
        start_pc=start_pc,
        trap_pc=trap_pc,
        wheel_period=eff_gap,
        step_clks=eff_gap * (div + 1),
        micro_ops_in=len(w32),
    )
    threads = {0: thr}
    csr_writes = _build_expected_csr_writes(
        wheel=list(wheel),
        threads=threads,
        pinsel=list(pinsel),
        crcs=[],
        clcs=list(clcs),
        tcam_rules=list(tcam_rules),
        tcam_ctrl=tcam_ctrl,
        ext_csr_writes=list(ext_csr_writes),
    )
    return CompiledProtocol(
        name=name,
        description="Synthetic compiled protocol for Phase 1 ECR tests",
        clock_hz=60_000_000.0,
        wheel=list(wheel),
        threads=threads,
        pinsel=list(pinsel),
        clcs=list(clcs),
        tcam_rules=list(tcam_rules),
        tcam_ctrl=tcam_ctrl,
        ext_csr_writes=list(ext_csr_writes),
        csr_writes=csr_writes,
        timing_reports=list(timing_reports),
        metadata=dict(metadata or {}),
    )


def _sample_timing_report():
    return TimingReportEntry(
        tid=0,
        thread_name="t0",
        region_id="bit_period",
        target_desc="800 kHz",
        target_hz=800_000.0,
        target_ns=1250.0,
        target_cycles=75.0,
        achieved_cycles=75,
        achieved_ns=1250.0,
        achieved_hz=800_000.0,
        error_ns=0.0,
        error_pct=0.0,
        status="PASS",
    )


# =============================================================================
# H1: Strict ext_csr_writes allowlist, legal bitmasks, and zero-SPI prevalidation
# =============================================================================

@pytest.mark.parametrize(
    "bad_ext_write",
    [
        (L.G_CTRL, 0x0001),          # Thread 0 start (Appendix A H1 probe!)
        (L.G_CTRL, 0x0100),          # Byte-Engine start
        (L.G_ID, 0x0000),            # Read-only chip ID
        (L.TDM_CFG, 0x000B),         # Wheel enable/reset
        (L.TDM_WHEEL0, 0x5454),      # Wheel slot table
        (L.TDM_WHEEL1, 0x0000),
        (L.PINSEL_BASE + 0, 0x0010), # Output crossbar
        (L.PINSEL_BASE + 7, 0x0010),
        (0x000, 0x0001),             # T0 T_CTRL
        (0x001, 0x0000),             # T0 T_PC_CFG
        (0x004, 0x0110),             # T0 T_LANECFG
        (0x027, 0x1234),             # T1 T_TXDATA
        (L.CRC0_BASE, 0x0001),       # CRC0 (typed)
        (L.CLC_BASE, 0x6666),        # CLC0 (typed)
        (L.TCAM_BASE, 0x0001),       # TCAM rule (typed)
        (L.TCAM_CTRL, 0x0001),       # TCAM_CTRL (typed)
        (L.MB_DATA, 0x1234),         # Mailbox
        (L.HOST_IRQ, 0x0001),        # Host IRQ
        (L.CSR_FIFO_DROP_STAT, 0x1), # W1C drop status
        (L.CSR_HW_REV, 0x0401),      # Read-only HW_REV
        (L.LA_STAT, 0x0000),         # Read-only LA_STAT
        (L.EXT2_DMA_STAT, 0x0000),   # Read-only DMA_STAT
        (L.EXT3_CTRL + 5, 0x0000),   # Read-only EXT3_STAT
        (L.DPLL0_CTRL + 4, 0x0000),  # Read-only DPLL0_STAT
        (L.PAIR_STATUS, 0x0000),     # Read-only PAIR_STATUS
        (0x1FF, 0x0001),             # Unmapped CSR
    ],
)
def test_h1_forbidden_ext_csr_writes_emit_zero_spi_writes(bad_ext_write):
    loader, chip = _make_chip_loader()
    proto = _make_simple_compiled(ext_csr_writes=[bad_ext_write])
    chip.write_log.clear()
    chip.read_log.clear()
    with pytest.raises(ValueError, match="Forbidden|reserved"):
        loader.load_protocol(proto, start=False)
    assert chip.write_log == [], f"Forbidden ext write {bad_ext_write} emitted SPI writes: {chip.write_log}"
    assert chip.read_log == []


@pytest.mark.parametrize(
    "bad_bits_write",
    [
        (L.CSR_PIN_OD_MASK, 0x0100),  # bit 8 illegal (only [7:0])
        (L.LA_CTRL, 0x0080),          # bit 7 illegal (only [6:0])
        (L.FUZZ_DLY_HI, 0x0100),      # upper status bits RO
        (L.EXT2_XBAR_CTRL, 0x1000),   # bits [15:12] illegal
        (L.EXT2_DMA_CTRL, 0x1000),    # bits [15:12] illegal
        (L.EXT2_DMA_BASE, 0x0200),    # > 511
        (L.EXT2_DMA_LEN, 513),        # > 512
        (L.EXT3_CTRL, 0x1000),        # bits [15:12] illegal
        (L.EXT3_CTRL + 1, 0x0400),    # EXT3_TRIG_MASK only [9:0]
        (L.DPLL0_CTRL, 0x1000),       # bits [15:12] illegal
        (L.DPLL0_CTRL + 2, 0x4000),   # DPLL0_PINS only [13:0]
        (L.PAIR_CTRL, 0x0002),        # PAIR_CTRL[7:1] unused
    ],
)
def test_h1_illegal_ext_csr_bitfields_emit_zero_spi_writes(bad_bits_write):
    loader, chip = _make_chip_loader()
    proto = _make_simple_compiled(ext_csr_writes=[bad_bits_write])
    chip.write_log.clear()
    with pytest.raises(ValueError, match="Illegal bit|exceeds 512"):
        loader.load_protocol(proto, start=False)
    assert chip.write_log == []


def test_h1_ext3_sw_trig_and_dma_conflicts_prevalidated():
    loader, chip = _make_chip_loader()

    # EXT3 sw_trig (bit 9) + arm (bit 0) MUST be withheld during start=False staging
    proto_ext3 = _make_simple_compiled(
        ext_csr_writes=[(L.EXT3_CTRL, (1 << 0) | (1 << 9) | (2 << 4))]
    )
    loader.load_protocol(proto_ext3, start=False)
    staged_ext3 = chip.mem.get(L.CSR_BASE + L.EXT3_CTRL, 0)
    assert (staged_ext3 & ((1 << 0) | (1 << 9))) == 0
    loader.commit_staged_protocol()
    assert chip.mem[L.CSR_BASE + L.EXT3_CTRL] == ((1 << 0) | (1 << 9) | (2 << 4))

    # Dual-channel same-(tid, direction) conflict in ext_csr_writes rejected with ZERO SPI writes
    chip.write_log.clear()
    bad_dma_proto = _make_simple_compiled(
        ext_csr_writes=[
            (L.EXT2_DMA_BASE, 0),
            (L.EXT2_DMA_LEN, 16),
            (L.EXT2_DMA_CTRL, L.pack_dma_ctrl(start=1, direction=0, tid=0)),
            (L.EXT2_DMA1_BASE, 32),
            (L.EXT2_DMA1_LEN, 16),
            (L.EXT2_DMA1_CTRL, L.pack_dma_ctrl(start=1, direction=0, tid=0)),
        ]
    )
    with pytest.raises(ValueError, match="CH0 and CH1"):
        loader.load_protocol(bad_dma_proto, start=False)
    assert chip.write_log == []

    # Pair-mode + RX DMA on T0 in ext_csr_writes rejected with ZERO SPI writes
    bad_pair_dma = _make_simple_compiled(
        ext_csr_writes=[
            (L.EXT2_DMA_BASE, 0),
            (L.EXT2_DMA_LEN, 16),
            (L.EXT2_DMA_CTRL, L.pack_dma_ctrl(start=1, direction=1, tid=0)),
            (L.PAIR_CTRL, (8 << 8) | 1),
        ]
    )
    with pytest.raises(ValueError, match="PAIR_CTRL"):
        loader.load_protocol(bad_pair_dma, start=False)
    assert chip.write_log == []


# =============================================================================
# H3: Host SPI service rate compatibility check
# =============================================================================

def test_h3_host_service_rate_validation_and_override():
    # Default 5 MHz loader rejects 15 MHz and 7.5 MHz images with ZERO SPI writes
    loader_5m, chip_5m = _make_chip_loader(baudrate=5_000_000)
    assert loader_5m.baudrate == 5_000_000

    img_15m = _make_simple_compiled(
        metadata={"host_service": {"active": True, "host_spi_hz": 15_000_000}}
    )
    chip_5m.write_log.clear()
    with pytest.raises(ValueError, match="Incompatible host_service SPI rate"):
        loader_5m.load_protocol(img_15m, start=False)
    assert chip_5m.write_log == []

    # 7.5 MHz image rejected on 5 MHz loader, accepted on 7.5 MHz loader
    img_7p5m = _make_simple_compiled(
        metadata={"host_service": {"active": True, "host_spi_hz": 7_500_000}}
    )
    with pytest.raises(ValueError, match="loader configured SPI baudrate"):
        loader_5m.load_protocol(img_7p5m, start=False)
    assert chip_5m.write_log == []

    loader_7p5m, chip_7p5m = _make_chip_loader(baudrate=7_500_000)
    loader_7p5m.load_protocol(img_7p5m, start=False)
    assert chip_7p5m.write_log  # Loaded cleanly

    # Even a 7.5 MHz loader rejects 15 MHz (> documented 7.5 MHz max) unless explicitly overridden
    chip_7p5m.write_log.clear()
    with pytest.raises(ValueError, match="max supported Host SPI rate"):
        loader_7p5m.load_protocol(img_15m, start=False)
    assert chip_7p5m.write_log == []

    # Explicit override succeeds with RuntimeWarning
    with pytest.warns(RuntimeWarning, match="allow_host_spi_override=True"):
        loader_5m.load_protocol(img_15m, start=False, allow_host_spi_override=True)
    assert chip_5m.write_log

    # spi_half_clks=2 at 60 MHz (= 15 MHz) rejected; spi_half_clks=6 (= 5 MHz) accepted
    img_half2 = _make_simple_compiled(
        metadata={"host_service": {"active": True, "spi_half_clks": 2}}
    )
    chip_5m.write_log.clear()
    with pytest.raises(ValueError, match="15000000"):
        loader_5m.load_protocol(img_half2, start=False)
    assert chip_5m.write_log == []

    img_half6 = _make_simple_compiled(
        metadata={"host_service": {"active": True, "spi_half_clks": 6}}
    )
    loader_5m.load_protocol(img_half6, start=False)

    # Inactive host_service is allowed cleanly
    img_inactive = _make_simple_compiled(
        metadata={"host_service": {"active": False, "host_spi_hz": 15_000_000}}
    )
    loader_5m.load_protocol(img_inactive, start=False)


# =============================================================================
# H10, M12, L6, L7, L8: Lockstep Twins guards, wheel bounds, step_clks & rationale
# =============================================================================

def test_h10_lockstep_twins_timed_wheel_guard_and_report_preservation():
    # Timed protocol on [0, 1, 2] (gap=3) MUST NOT be silently moved to [0, 1, 0, 1] (gap=2)!
    timed_gap3 = _make_simple_compiled(
        wheel=(0, 1, 2),
        timing_reports=(_sample_timing_report(),),
    )
    with pytest.raises(ValueError, match="issue gap"):
        LT.build_twin_bundle(timed_gap3)
    # Even allow_untimed_wheel_change=True must reject when timed regions exist!
    with pytest.raises(ValueError, match="timed region"):
        LT.build_twin_bundle(timed_gap3, allow_untimed_wheel_change=True)

    # Untimed CompiledProtocol on [0, 1, 2] rejected by default, allowed with explicit flag
    untimed_gap3 = _make_simple_compiled(wheel=(0, 1, 2), timing_reports=())
    with pytest.raises(ValueError, match="allow_untimed_wheel_change"):
        LT.build_twin_bundle(untimed_gap3)
    tw_allowed = LT.build_twin_bundle(untimed_gap3, allow_untimed_wheel_change=True)
    assert tw_allowed.wheel == [0, 1, 0, 1]

    # Protocol already scheduled on matching gap=2 wheel ([0, 1, 0, 1] or [0, 1]) succeeds
    # AND preserves timing_reports into to_compiled_protocol()!
    rep = _sample_timing_report()
    timed_gap2 = _make_simple_compiled(
        wheel=(0, 1, 0, 1),
        timing_reports=(rep,),
    )
    tw_ok = LT.build_twin_bundle(timed_gap2)
    cp_ok = tw_ok.to_compiled_protocol(clock_hz=60_000_000.0)
    assert len(cp_ok.timing_reports) == 1
    assert cp_ok.timing_reports[0].region_id == "bit_period"

    # Explicit timing_reports override on to_compiled_protocol()
    cp_override = tw_ok.to_compiled_protocol(clock_hz=60_000_000.0, timing_reports=[])
    assert cp_override.timing_reports == []


@pytest.mark.parametrize(
    "bad_wheel",
    [
        [],                    # len 0
        [0],                   # len 1
        [0, 1, 0],             # len 3 (odd)
        [0, 1] * 4 + [0],      # len 9 (odd, > 8)
        [0, 1] * 5,            # len 10 (Appendix A M12 probe!)
        [False, True],         # bools
        [0.0, 1.0],            # floats
        [0, 4],                # out-of-range TID
        [0, 0, 1, 1],          # non-alternating
        [1, 0, 1, 0],          # reversed order for primary=0, shadow=1
    ],
)
def test_m12_lockstep_twins_wheel_validation(bad_wheel):
    src = _make_simple_compiled(wheel=(0, 1, 0, 1))
    with pytest.raises(ValueError):
        LT.build_twin_bundle(src, wheel=bad_wheel)


def test_m12_valid_even_wheels_and_l6_l7_l8():
    # Legal even lengths 2, 4, 6, 8 all succeed
    src = _make_simple_compiled(wheel=(0, 1, 0, 1), div=5)
    for n_pairs in (1, 2, 3, 4):
        w = [0, 1] * n_pairs
        tw = LT.build_twin_bundle(src, wheel=w)
        assert tw.wheel == w

    # L6: Source instruction words strictly validated (0 and 0xFFFFFFFF legal; bool/float/-1/overflow rejected)
    src_endpoints = _make_simple_compiled(wheel=(0, 1, 0, 1), words32=(0, 0xFFFFFFFF))
    tw_ep = LT.build_twin_bundle(src_endpoints)
    assert tw_ep.threads[0].words32[:2] == [0, 0xFFFFFFFF]

    for bad_word in (-1, 0x1_0000_0000, 1.5, True, False):
        bad_src = _make_simple_compiled(wheel=(0, 1, 0, 1), words32=(0,))
        bad_src.threads[0].words32 = [bad_word]
        with pytest.raises(ValueError, match="words32"):
            LT.build_twin_bundle(bad_src)

    # L7: step_clks derived from final wheel gap (2) * (div + 1), NOT hardcoded 2
    cp_div5 = LT.build_twin_bundle(src).to_compiled_protocol()
    assert cp_div5.threads[0].div == 5
    assert cp_div5.threads[0].step_clks == 12
    assert cp_div5.threads[1].step_clks == 12

    src_div0 = _make_simple_compiled(wheel=(0, 1, 0, 1), div=0)
    cp_div0 = LT.build_twin_bundle(src_div0).to_compiled_protocol()
    assert cp_div0.threads[0].step_clks == 2

    # L8: wheel_rationale reflects actual custom primary_tid, shadow_tid, and wheel
    tw_custom = LT.build_twin_bundle(
        src_div0,
        primary_tid=2,
        shadow_tid=3,
        wheel=[2, 3],
    )
    cp_custom = tw_custom.to_compiled_protocol()
    assert "[2, 3]" in cp_custom.wheel_rationale
    assert "T2" in cp_custom.wheel_rationale and "T3" in cp_custom.wheel_rationale
    assert "[0, 1, 0, 1]" not in cp_custom.wheel_rationale


# =============================================================================
# H11 & A12: Serialized phase-locked twin launch & public loader staged-state API
# =============================================================================

def test_h11_and_a12_serialized_phase_locked_twin_launch_and_unknown_strategy():
    src = _make_simple_compiled(wheel=(0, 1, 0, 1), div=0)
    tw = LT.build_twin_bundle(src, arm_la=True)
    cp = tw.to_compiled_protocol()
    assert cp.metadata["launch_strategy"] == L.LAUNCH_STRATEGY_LOCKSTEP_TWINS

    # Round-trip through JSON (Appendix A H11 probe!)
    reloaded = CompiledProtocol.from_json(cp.to_json())
    assert reloaded.metadata["launch_strategy"] == "lockstep_twins_phase_locked"

    # 1. Staged load (start=False) + commit_staged_protocol()
    loader, chip = _make_chip_loader()
    loader.load_protocol(reloaded, start=False)
    # Must be 100% inert before commit: wheel disabled, threads stopped, TCAM disabled, LA not armed
    assert (chip.mem[L.CSR_BASE + L.TDM_CFG] & (1 << 3)) == 0
    assert (chip.mem[L.CSR_BASE + L.G_CTRL] & 0xF) == 0
    assert (chip.mem.get(L.CSR_BASE + L.TCAM_CTRL, 0) & 1) == 0
    assert (chip.mem.get(L.CSR_BASE + L.LA_CTRL, 0) & 1) == 0

    commit_start_idx = len(chip.write_log)
    loader.commit_staged_protocol()
    commit_writes = chip.write_log[commit_start_idx:]

    # Exact phase-locked order:
    #   TDM_CFG(en=0) -> G_CTRL(start T0+T1, reset_timer=1) -> CLC_STAT clear -> CLC cfg -> TCAM_CTRL -> LA_CTRL -> TDM_CFG(en=1)
    addrs = [a - L.CSR_BASE for a, _ in commit_writes]
    assert addrs[0] == L.TDM_CFG and (commit_writes[0][1] & (1 << 3)) == 0
    assert addrs[1] == L.G_CTRL and (commit_writes[1][1] & 0x3) == 0x3 and (commit_writes[1][1] & (1 << 11)) != 0
    assert addrs[2] == L.CLC_STAT and commit_writes[2][1] == 0x00F0
    assert (L.CLC_BASE + 2) in addrs[3:-1]
    assert L.TCAM_CTRL in addrs[3:-1]
    assert L.LA_CTRL in addrs[3:-1]
    assert addrs[-1] == L.TDM_CFG and (commit_writes[-1][1] & (1 << 3)) == (1 << 3)
    assert addrs.index(L.G_CTRL) < addrs.index(L.TCAM_CTRL) < addrs.index(L.LA_CTRL) < len(addrs) - 1

    # 2. Direct load_protocol(..., start=True) emits the same phase-locked tail sequence
    loader2, chip2 = _make_chip_loader()
    loader2.load_protocol(reloaded, start=True)
    tail_writes = chip2.write_log[-len(commit_writes):]
    assert tail_writes == commit_writes

    # 3. Unknown launch_strategy rejected BEFORE any SPI write
    bad_strategy = _make_simple_compiled(metadata={"launch_strategy": "unsupported_mode"})
    loader3, chip3 = _make_chip_loader()
    chip3.write_log.clear()
    with pytest.raises(ValueError, match="Unsupported launch_strategy"):
        loader3.load_protocol(bad_strategy, start=False)
    assert chip3.write_log == []

    # 4. A12: lockstep_twins.py must NOT mutate private loader._staged_* attributes directly
    src_code = inspect.getsource(LT.start_twins_phase_locked)
    assert "loader._staged_" not in src_code
    assert "clear_staged_state" in src_code

    # Verify start_twins_phase_locked calls public loader.clear_staged_state()
    loader4, _ = _make_chip_loader()
    cleared = {"called": 0}
    orig_clear = loader4.clear_staged_state

    def _spy_clear():
        cleared["called"] += 1
        orig_clear()

    loader4.clear_staged_state = _spy_clear
    loader4.load_protocol(tw, start=False)
    assert loader4.staged_state == "staged"
    cleared["called"] = 0
    LT.start_twins_phase_locked(loader4, tw)
    assert cleared["called"] == 1
    assert loader4.staged_state == "idle"


# =============================================================================
# H12: Preserve exact order of deferred register writes
# =============================================================================

def test_h12_deferred_register_write_order_preserved():
    # Appendix A H12 probe: [(DPLL0_CTRL, 1), (DPLL0_CTRL, 0)] MUST end with DPLL0_CTRL == 0!
    proto_en_dis = _make_simple_compiled(
        ext_csr_writes=[(L.DPLL0_CTRL, 1), (L.DPLL0_CTRL, 0)]
    )
    loader_st, chip_st = _make_chip_loader()
    loader_st.load_protocol(proto_en_dis, start=False)
    # Inert while staged
    assert chip_st.mem.get(L.CSR_BASE + L.DPLL0_CTRL, 0) == 0
    loader_st.commit_staged_protocol()
    dpll_vals = [v for a, v in chip_st.write_log if a == L.CSR_BASE + L.DPLL0_CTRL]
    assert dpll_vals[-2:] == [1, 0]
    assert chip_st.mem[L.CSR_BASE + L.DPLL0_CTRL] == 0

    # Compare final hardware state against immediate start=True
    loader_imm, chip_imm = _make_chip_loader()
    loader_imm.load_protocol(proto_en_dis, start=True)
    assert chip_imm.mem[L.CSR_BASE + L.DPLL0_CTRL] == chip_st.mem[L.CSR_BASE + L.DPLL0_CTRL] == 0

    # Reverse order: [(DPLL0_CTRL, 0), (DPLL0_CTRL, 1)] -> ends at 1
    proto_dis_en = _make_simple_compiled(
        ext_csr_writes=[(L.DPLL0_CTRL, 0), (L.DPLL0_CTRL, 1)]
    )
    loader_rev, chip_rev = _make_chip_loader()
    loader_rev.load_protocol(proto_dis_en, start=False)
    assert chip_rev.mem.get(L.CSR_BASE + L.DPLL0_CTRL, 0) == 0
    loader_rev.commit_staged_protocol()
    assert chip_rev.mem[L.CSR_BASE + L.DPLL0_CTRL] == 1

    # Interleaved peripheral write after deferred active write preserves exact sequence
    proto_seq = _make_simple_compiled(
        ext_csr_writes=[
            (L.DPLL0_CTRL, 1),
            (L.DPLL0_CTRL + 1, 0x1234),  # DPLL0_STEP
            (L.DPLL0_CTRL, 0),
            (L.DPLL0_CTRL, 1),
        ]
    )
    loader_seq, chip_seq = _make_chip_loader()
    loader_seq.load_protocol(proto_seq, start=False)
    commit_mark = len(chip_seq.write_log)
    loader_seq.commit_staged_protocol()
    commit_dpll = [
        (a - L.CSR_BASE, v)
        for a, v in chip_seq.write_log[commit_mark:]
        if a - L.CSR_BASE in (L.DPLL0_CTRL, L.DPLL0_CTRL + 1)
    ]
    assert commit_dpll == [
        (L.DPLL0_CTRL, 1),
        (L.DPLL0_CTRL + 1, 0x1234),
        (L.DPLL0_CTRL, 0),
        (L.DPLL0_CTRL, 1),
    ]


# =============================================================================
# M1: Reject unknown or contradictory hardware profiles
# =============================================================================

def test_m1_verify_profile_known_map_and_contradiction_guards():
    loader, chip = _make_chip_loader(hw_rev=0x0000)

    # Appendix A M1 probes: unknown "v0.4.2" & contradictory {hw_rev: v0.4.1, min_hw_rev_code: 0}
    chip.read_log.clear()
    with pytest.raises(ValueError, match="Unknown hardware revision"):
        loader.verify_profile({"hw_rev": "v0.4.2"})
    with pytest.raises(ValueError, match="Contradictory profile"):
        loader.verify_profile({"hw_rev": "v0.4.1", "min_hw_rev_code": 0})
    with pytest.raises(ValueError, match="Contradictory profile"):
        loader.verify_profile({"hw_rev": "v0.4", "min_hw_rev_code": 0})
    with pytest.raises(ValueError, match="Contradictory profile"):
        loader.verify_profile({"hw_rev": "v0.3", "min_hw_rev_code": 0, "required_features": ["pin_od_mask"]})
    # Rejected BEFORE touching SPI
    assert chip.read_log == []

    # Valid profiles on legacy v0.3 silicon (hw_rev=0x0000)
    assert loader.verify_profile({"hw_rev": "v0.2"})["verified"] is True
    assert loader.verify_profile({"hw_rev": "v0.3"})["verified"] is True
    with pytest.raises(RuntimeError, match="Incompatible silicon revision"):
        loader.verify_profile({"hw_rev": "v0.4"})
    with pytest.raises(RuntimeError, match="Incompatible silicon revision"):
        loader.verify_profile({"hw_rev": "v0.4.1"})

    # Valid profiles on v0.4.1 silicon (hw_rev=0x0401): legacy, exact, and newer supported all pass
    loader_41, _ = _make_chip_loader(hw_rev=0x0401)
    assert loader_41.verify_profile({"hw_rev": "v0.3"})["verified"] is True
    assert loader_41.verify_profile({"hw_rev": "v0.4"})["verified"] is True
    assert loader_41.verify_profile({"hw_rev": "v0.4.1"})["verified"] is True
    assert loader_41.verify_profile({"hw_rev": "v0.4", "min_hw_rev_code": 0x0401})["verified"] is True

    # Bundle using CSR_PIN_OD_MASK != 0 with contradictory v0.3 / min=0 profile rejected
    od_bundle = _make_simple_compiled(
        ext_csr_writes=[(L.CSR_PIN_OD_MASK, 0x03)],
        metadata={"release_profile": {"hw_rev": "v0.3", "min_hw_rev_code": 0}},
    )
    with pytest.raises(ValueError, match="Contradictory profile"):
        loader_41.verify_profile(od_bundle)


# =============================================================================
# M3: Hot-reload electrical protection (disconnect stale PINSEL before OD change)
# =============================================================================

def test_m3_hot_reload_preserves_od_clamp_during_disconnect_and_before_reconnect():
    loader, chip = _make_chip_loader()

    # Seed active open-drain clamped state on uio[0..1]:
    #   CSR_PIN_OD_MASK = 0x03, PINSEL[0..1] enabled -> T0 lane 0/1,
    #   and T0 left holding push-pull HIGH (t_out=0x3, t_oe=0x3) — safely clamped to Hi-Z by OD_MASK!
    chip.pin_od_mask = 0x03
    chip.t_out[0] = 0x3
    chip.t_oe[0] = 0x3
    chip.mem[L.CSR_BASE + L.PINSEL_BASE + 0] = L.pack_pinsel(1, 0, 0)
    chip.mem[L.CSR_BASE + L.PINSEL_BASE + 1] = L.pack_pinsel(1, 0, 1)
    pad_out, pad_oe, _ = chip.compute_uio_pads()
    assert (pad_out & pad_oe & 0x03) == 0

    # Spy on EVERY single SPI write during hot-reload to assert ZERO push-pull HIGH exposure on uio[0..1]!
    orig_write = chip._write_word
    high_drive_violations = []

    def _checked_write(addr, val):
        orig_write(addr, val)
        po, pe, _ = chip.compute_uio_pads()
        # Any push-pull HIGH on uio[0..1] before replacement bundle intentionally drives them is a hazard
        if (po & pe & 0x03) != 0:
            high_drive_violations.append((hex(addr), hex(val), hex(po), hex(pe), hex(chip.pin_od_mask)))

    chip._write_word = _checked_write

    # Case 1: Hot-reload into a replacement bundle on uio[2] (OD=0x00)
    rep_pp = _make_simple_compiled(
        pinsel=((2, 1, 0, 0),),
        lanecfg=0x0000,
    )
    chip.write_log.clear()
    loader.load_protocol(rep_pp, start=False, clean_state=True)
    assert high_drive_violations == [], f"M3 push-pull HIGH glitch during hot-reload: {high_drive_violations}"

    # Verify ordering: stale PINSEL[0..1] disconnect < CSR_PIN_OD_MASK write < new PINSEL[2] connect
    disc_idxs = [
        i for i, (a, v) in enumerate(chip.write_log)
        if a in (L.CSR_BASE + L.PINSEL_BASE + 0, L.CSR_BASE + L.PINSEL_BASE + 1) and v == 0
    ]
    od_idxs = [i for i, (a, _) in enumerate(chip.write_log) if a == L.CSR_BASE + L.CSR_PIN_OD_MASK]
    new_ps_idxs = [
        i for i, (a, v) in enumerate(chip.write_log)
        if a == L.CSR_BASE + L.PINSEL_BASE + 2 and v != 0
    ]
    assert len(disc_idxs) == 2 and len(od_idxs) == 1 and len(new_ps_idxs) == 1
    assert max(disc_idxs) < od_idxs[0] < new_ps_idxs[0]

    # Case 2: Hot-reload into an I2C open-drain bundle (OD=0x03) whose T_LANECFG has init_out=1, init_oe=1
    # Replacement OD mask MUST be written BEFORE new PINSEL[0..1] are connected!
    rep_od = _make_simple_compiled(
        pinsel=((0, 1, 0, 0), (1, 1, 0, 1)),
        lanecfg=(0x3 << 8) | (0x3 << 4),  # init_oe=3, init_out=3
        ext_csr_writes=[(L.CSR_PIN_OD_MASK, 0x03)],
    )
    chip.write_log.clear()
    loader.load_protocol(rep_od, start=False, clean_state=True)
    assert high_drive_violations == [], f"M3 push-pull HIGH glitch before new OD clamp: {high_drive_violations}"
    od2_idxs = [i for i, (a, v) in enumerate(chip.write_log) if a == L.CSR_BASE + L.CSR_PIN_OD_MASK and v == 0x03]
    new_od_ps_idxs = [
        i for i, (a, v) in enumerate(chip.write_log)
        if a in (L.CSR_BASE + L.PINSEL_BASE + 0, L.CSR_BASE + L.PINSEL_BASE + 1) and v != 0
    ]
    assert od2_idxs and new_od_ps_idxs and od2_idxs[0] < min(new_od_ps_idxs)


# =============================================================================
# M13: Pre-validate start_pc and enabled trap_pc within [0, len(words32))
# =============================================================================

def test_m13_start_pc_and_trap_pc_bounds_prevalidated():
    loader, chip = _make_chip_loader()

    # Final loaded word (index 3 of 4 words) succeeds
    ok_proto = _make_simple_compiled(words32=(1, 2, 3, 4), start_pc=3)
    loader.load_protocol(ok_proto, start=False)

    # First missing word (4) and Appendix A probe (127) fail with ZERO SPI writes
    for bad_start in (4, 127):
        chip.write_log.clear()
        bad_proto = _make_simple_compiled(words32=(1, 2, 3, 4), start_pc=bad_start)
        with pytest.raises(ValueError, match="start_pc"):
            loader.load_protocol(bad_proto, start=False)
        assert chip.write_log == []

    # Enabled TCAM trap with out-of-range trap_pc rejected with ZERO SPI writes
    trap_act_t0 = D.pack_tcam_act(trap_en=1, trap_tid=0, en=1)
    bad_trap = _make_simple_compiled(
        words32=(1, 2, 3, 4),
        start_pc=0,
        trap_pc=4,
        tcam_rules=((0, 0x0001, 0x0001, trap_act_t0),),
        tcam_ctrl=0x0001,
    )
    chip.write_log.clear()
    with pytest.raises(ValueError, match="trap_pc"):
        loader.load_protocol(bad_trap, start=False)
    assert chip.write_log == []

    # Enabled TCAM trap targeting unloaded thread T2 rejected with ZERO SPI writes
    trap_act_t2 = D.pack_tcam_act(trap_en=1, trap_tid=2, en=1)
    bad_trap_unloaded = _make_simple_compiled(
        words32=(1, 2, 3, 4),
        tcam_rules=((0, 0x0001, 0x0001, trap_act_t2),),
        tcam_ctrl=0x0001,
    )
    with pytest.raises(ValueError, match="T2"):
        loader.load_protocol(bad_trap_unloaded, start=False)
    assert chip.write_log == []

    # Valid trap_pc inside [0, len(words32)) succeeds
    ok_trap = _make_simple_compiled(
        words32=(1, 2, 3, 4),
        trap_pc=3,
        tcam_rules=((0, 0x0001, 0x0001, trap_act_t0),),
        tcam_ctrl=0x0001,
    )
    loader.load_protocol(ok_trap, start=False)


# =============================================================================
# M16 & L9: Single-buffer hash/decode (TOCTOU) & CLI argument validation
# =============================================================================

def test_m16_single_buffer_hash_and_decode_blocks_toctou(tmp_path, monkeypatch):
    board = B.MockRP2350Board()
    img_path = tmp_path / "toctou_img.json"

    orig_proto = _make_simple_compiled(
        name="TOCTOU_ORIG",
        words32=(0x1111_2222, 0x3333_4444),
        metadata={"release_profile": {"hw_rev": "v0.4.1", "min_hw_rev_code": 0x0401, "chip_id": L.CHIP_ID}},
    )
    tampered_proto = _make_simple_compiled(
        name="TOCTOU_TAMPERED",
        words32=(0xDEAD_BEEF, 0xBAD0_CAFE),
        metadata={"release_profile": {"hw_rev": "v0.4.1", "min_hw_rev_code": 0x0401, "chip_id": L.CHIP_ID}},
    )
    orig_bytes = orig_proto.to_json().encode("utf-8")
    tampered_bytes = tampered_proto.to_json().encode("utf-8")
    img_path.write_bytes(orig_bytes)
    expected_sha = hashlib.sha256(orig_bytes).hexdigest()

    # Simulate an attacker swapping the file on disk immediately after the first read_bytes()!
    read_calls = {"count": 0}
    orig_read_bytes = Path.read_bytes

    def _swap_after_first_read(self_path):
        data = orig_read_bytes(self_path)
        if self_path == img_path:
            read_calls["count"] += 1
            if read_calls["count"] == 1:
                self_path.write_bytes(tampered_bytes)
        return data

    monkeypatch.setattr(Path, "read_bytes", _swap_after_first_read)

    res = B.load_verify_and_execute_image(board.loader, img_path, expected_sha)
    assert read_calls["count"] == 1, "Expected single read_bytes() call (zero TOCTOU re-open)"
    assert res["protocol_name"] == "TOCTOU_ORIG"
    assert board.loader.read_vliw_program(0, 2, origin=0) == [0x1111_2222, 0x3333_4444]


@pytest.mark.parametrize(
    "bad_argv",
    [
        ["--mock", "--baudrate", "-1"],
        ["--mock", "--baudrate", "0"],
        ["--mock", "--baudrate", "15000000"],
        ["--mock", "--rst-clks", "-1"],
        ["--mock", "--rst-clks", "1"],
        ["--port", "/dev/ttyACM0", "--baudrate", "-1"],
    ],
)
def test_l9_bringup_cli_rejects_bad_args_before_board_construction(bad_argv, monkeypatch, capsys):
    board_constructed = {"mock": 0, "serial": 0}

    def _fail_mock(*args, **kwargs):
        board_constructed["mock"] += 1
        raise AssertionError("MockRP2350Board must not be constructed on invalid args")

    def _fail_serial(*args, **kwargs):
        board_constructed["serial"] += 1
        raise AssertionError("RP2350SerialBoard must not be constructed on invalid args")

    monkeypatch.setattr(B, "MockRP2350Board", _fail_mock)
    monkeypatch.setattr(B, "RP2350SerialBoard", _fail_serial)

    rc = B.main(bad_argv)
    captured = capsys.readouterr()
    assert rc == 1
    assert "error:" in captured.err
    assert "Traceback" not in captured.err
    assert board_constructed == {"mock": 0, "serial": 0}


# =============================================================================
# M17: DMA ownership across HOLD / UNDO / RESUME & live peer / pair-mode checks
# =============================================================================

@pytest.mark.parametrize("ch_owner,direction", [(0, "tx"), (0, "rx"), (1, "tx"), (1, "rx")])
def test_m17_dma_ownership_through_hold_undo_keep_abort(ch_owner, direction):
    ch_peer = 1 - ch_owner
    loader, chip = _make_chip_loader()

    # Configure & HOLD owner channel on T2 (tx or rx)
    loader.configure_dma(ch_owner, tid=2, direction=direction, base=0, length=16, txn_hold=True)

    # Non-conflicting control: peer channel on different direction (same tid) succeeds!
    other_dir = "rx" if direction == "tx" else "tx"
    loader.configure_dma(ch_peer, tid=2, direction=other_dir, base=32, length=16)
    loader.abort_dma(ch_peer)

    # Even after TXN_UNDO (busy=0, armed=0 in hardware), owner still reserves (T2, direction)
    loader.dma_txn_undo(ch_owner, quiesce_thread=False)

    # Peer channel MUST NOT steal held/undone (T2, direction)
    with pytest.raises(ValueError, match="held/undone|conflicts"):
        loader.configure_dma(ch_peer, tid=2, direction=direction, base=32, length=16)

    # Owner channel MUST NOT be reassigned before KEEP or ABORT
    with pytest.raises(ValueError, match="dma_txn_keep|abort_dma"):
        loader.configure_dma(ch_owner, tid=3, direction=direction, base=64, length=16)

    # Releasing via KEEP (when channel is idle) allows peer reuse
    loader.dma_txn_keep(ch_owner)
    loader.configure_dma(ch_peer, tid=2, direction=direction, base=32, length=16, txn_hold=True)

    # Releasing via ABORT also allows owner reuse
    loader.abort_dma(ch_peer)
    loader.configure_dma(ch_owner, tid=2, direction=direction, base=0, length=16)


def test_m17_live_peer_and_pair_mode_guards_on_resume_and_undo_resume():
    loader, chip = _make_chip_loader()

    # 1. Live pair_mode enabled externally blocks resume and undo_resume on RX T0/T1
    loader.configure_dma(0, tid=0, direction="rx", base=0, length=16, txn_hold=True)
    loader.dma_txn_undo(0, quiesce_thread=False)
    # Enable pair_mode in hardware (PAIR_STATUS bit 2)
    chip.mem[L.CSR_BASE + L.PAIR_STATUS] = 1 << 2
    with pytest.raises(ValueError, match="pair_mode"):
        loader.dma_txn_resume(0)
    with pytest.raises(ValueError, match="pair_mode"):
        loader.dma_txn_undo_resume(0)
    chip.mem[L.CSR_BASE + L.PAIR_STATUS] = 0
    # Once pair_mode disabled, resume succeeds cleanly
    loader.dma_txn_resume(0)
    loader.abort_dma(0)

    # 2. Live peer conflict (even after invalidate_cache) blocks resume and undo_resume
    loader.configure_dma(0, tid=2, direction="tx", base=0, length=16, txn_hold=True)
    loader.dma_txn_undo(0, quiesce_thread=False)
    loader.invalidate_cache()
    # Hardware shows CH0 configured on T2 TX (held) AND peer CH1 active on T2 TX!
    chip.mem[L.CSR_BASE + L.EXT2_DMA_CTRL] = L.pack_dma_ctrl(direction=0, tid=2, txn_hold=1)
    chip.mem[L.CSR_BASE + L.EXT2_DMA_STAT] = L.EXT2_DMA_STAT_TXN_HELD | L.EXT2_DMA_STAT_TXN_UNDONE
    chip.mem[L.CSR_BASE + L.EXT2_DMA1_CTRL] = L.pack_dma_ctrl(start=1, direction=0, tid=2)
    chip.mem[L.CSR_BASE + L.EXT2_DMA1_STAT] = 1 << 15  # busy=1
    with pytest.raises(ValueError, match="live .* peer CH1"):
        loader.dma_txn_resume(0)
    with pytest.raises(ValueError, match="live .* peer CH1"):
        loader.dma_txn_undo_resume(0)


# =============================================================================
# L10: v02_asm.validate_csr_addr rejects bools and floats
# =============================================================================

def test_l10_validate_csr_addr_rejects_bool_and_float():
    for bad_val in (True, False, float(0x81FF), float(0x8200) + 0.5, "0x8000", None):
        with pytest.raises(ASM.AsmError, match="exact int"):
            ASM.validate_csr_addr(bad_val, strict_csr=False)
        with pytest.raises(ASM.AsmError, match="exact int"):
            ASM.validate_csr_addr(bad_val, strict_csr=True)

    # Boundary checks: 0x81FF valid; 0x8200 & 0x8FFF warn in legacy mode and error in strict mode
    with warnings.catch_warnings(record=True) as rec:
        warnings.simplefilter("always")
        assert ASM.validate_csr_addr(0x81FF, strict_csr=True) == 0x81FF
    assert rec == []

    for unmapped in (0x8200, 0x8FFF):
        with pytest.warns(UserWarning, match="0x8200..0x8FFF"):
            assert ASM.validate_csr_addr(unmapped, strict_csr=False) == unmapped
        with pytest.raises(ASM.AsmError, match="0x8000..0x81FF"):
            ASM.validate_csr_addr(unmapped, strict_csr=True)

    # consts={} in assemble() rejects bool/float cleanly
    with pytest.raises(ASM.AsmError, match="exact int"):
        ASM.assemble("nop\n", consts={"BAD_FLOAT": float(0x8200) + 0.5})
    with pytest.raises(ASM.AsmError, match="exact int"):
        ASM.assemble("nop\n", consts={"BAD_BOOL": True})


# =============================================================================
# L13: Invalidate partially executed commit queues on mid-commit transport fault
# =============================================================================

@pytest.mark.parametrize("fail_step", [0, 1, 2])
def test_l13_mid_commit_failure_invalidates_queue_standard(fail_step):
    proto = _make_simple_compiled(
        ext_csr_writes=[(L.DPLL0_CTRL, 1), (L.PAIR_CTRL, (4 << 8) | 1)],
    )
    loader, chip = _make_chip_loader()
    loader.load_protocol(proto, start=False)
    assert loader.staged_state == "staged"

    # Inject IOError at commit write index `fail_step` (0=DPLL0, 1=PAIR, 2=G_CTRL start)
    orig_write_reg = loader.write_reg
    calls = {"n": 0}

    def _faulting_write_reg(addr, val):
        idx = calls["n"]
        calls["n"] += 1
        if idx == fail_step:
            raise IOError(f"Injected SPI drop at commit step {fail_step}")
        return orig_write_reg(addr, val)

    loader.write_reg = _faulting_write_reg
    with pytest.raises(IOError, match=f"commit step {fail_step}"):
        loader.commit_staged_protocol()

    # Restore transport and verify retry MUST fail with RuntimeError and ZERO SPI writes!
    loader.write_reg = orig_write_reg
    assert loader.staged_state == "failed"
    chip.write_log.clear()
    with pytest.raises(RuntimeError, match="previously failed"):
        loader.commit_staged_protocol()
    assert chip.write_log == [], f"Retry silently replayed writes: {chip.write_log}"

    # Explicit recovery clears failed state cleanly
    loader.recover_failed_commit()
    assert loader.staged_state == "idle"


@pytest.mark.parametrize("fail_step", [0, 1, 5])
def test_l13_mid_commit_failure_invalidates_queue_lockstep_twins(fail_step):
    src = _make_simple_compiled(wheel=(0, 1, 0, 1))
    cp = LT.build_twin_bundle(src, arm_la=True).to_compiled_protocol()
    loader, chip = _make_chip_loader()
    loader.load_protocol(cp, start=False)
    assert loader.staged_state == "staged"

    orig_write_reg = loader.write_reg
    calls = {"n": 0}

    def _faulting_write_reg(addr, val):
        idx = calls["n"]
        calls["n"] += 1
        if idx == fail_step:
            raise IOError(f"Injected twin commit fault at step {fail_step}")
        return orig_write_reg(addr, val)

    loader.write_reg = _faulting_write_reg
    with pytest.raises(IOError, match=f"step {fail_step}"):
        loader.commit_staged_protocol()

    loader.write_reg = orig_write_reg
    assert loader.staged_state == "failed"
    chip.write_log.clear()
    with pytest.raises(RuntimeError, match="previously failed"):
        loader.commit_staged_protocol()
    assert chip.write_log == []
