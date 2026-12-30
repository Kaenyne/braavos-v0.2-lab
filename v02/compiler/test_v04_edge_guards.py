"""
Unit tests for BRAAVOS v0.4 static edge guards, RP2350 loader helpers, and CLI --hw-rev/--rtc plumbing.

Covers:
  1. Non-wrapping (`wrap=0`) DMA address overflow guard (`base + eff_len <= 512`, `len=0 -> 512`).
  2. Illegal `pair_mode` + RX DMA on `tid in {0, 1}` AND dual-channel same-`(tid, direction)` sharing.
  3. Safe Byte-Engine `soft_reset_byte_engine()` sequence and v0.4 transactional DMA helpers in
     `v02/sw/rp2350_loader.py` (including TX `quiesce_thread=True` safeguard).
  4. End-to-end `--hw-rev {v0.3,v0.4}` + `--rtc` + `--adv-superopt` + `--report` plumbing in
     `v02/compiler/cli.py`.
"""

from __future__ import annotations

import json
import os
import sys

import pytest

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_REPO_ROOT = os.path.dirname(_V02_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
for _p in (_REPO_ROOT, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402

from v02.compiler import (  # noqa: E402
    ResourceError,
    compile_protocol,
    parse_bproto,
    synthesize_frontend,
)
from v02.compiler.cli import main as cli_main  # noqa: E402
from v02.compiler.ir import (  # noqa: E402
    CompiledDma,
    DmaSpec,
    lower_protocol,
    validate_dma_specs,
    validate_pins,
)
from v02.compiler import rtc_admission as RTC  # noqa: E402


# =============================================================================
# Helpers
# =============================================================================
def _lower_bproto(source: str):
    ast = parse_bproto(source)
    pins = validate_pins(ast, source)
    thread_ids = {td.name: idx for idx, td in enumerate(ast.threads)}
    fe = synthesize_frontend(ast, pins, thread_ids, source)
    return lower_protocol(ast, fe, pins, thread_ids, source)


class _MockSpiModel:
    """Behavioral SPI model recording exact ordered bus operations (writes, reads, waits)."""

    def __init__(self, *, be_running_after_stop: bool = False):
        self.mem = {
            L.CSR_BASE + L.G_ID: L.CHIP_ID,
            L.CSR_BASE + L.G_CTRL: 0,
            L.CSR_BASE + L.BE_STAT: (1 << 9),  # BE initially running
        }
        self.be_running_after_stop = be_running_after_stop
        self.events = []  # ordered list of ("write", addr, val) | ("read", addr, count) | ("wait", cycles)

    def handle_spi(self, tx_bytes: bytes) -> bytes:
        cmd = tx_bytes[0]
        addr = (tx_bytes[1] << 8) | tx_bytes[2]
        rx = bytearray(len(tx_bytes))
        if cmd == L.CMD_WRITE:
            n = (len(tx_bytes) - 3) // 2
            for i in range(n):
                w = (tx_bytes[3 + 2 * i] << 8) | tx_bytes[4 + 2 * i]
                a = (addr + i) & 0xFFFF
                self.events.append(("write", a, w))
                self._write_word(a, w)
        elif cmd == L.CMD_READ:
            n = (len(tx_bytes) - 4) // 2
            self.events.append(("read", addr, n))
            for i in range(n):
                a = (addr + i) & 0xFFFF
                val = self.mem.get(a, 0)
                rx[4 + 2 * i] = (val >> 8) & 0xFF
                rx[5 + 2 * i] = val & 0xFF
        else:
            raise AssertionError(f"Unknown SPI opcode 0x{cmd:02X}")
        return bytes(rx)

    def _write_word(self, addr: int, val: int) -> None:
        if addr == L.CSR_BASE + L.G_CTRL:
            running = self.mem.get(addr, 0) & 0xF
            running |= val & 0xF
            running &= ~((val >> 4) & 0xF)
            self.mem[addr] = running
            be_stat = self.mem.get(L.CSR_BASE + L.BE_STAT, 0)
            if (val >> 8) & 1:
                be_stat |= 1 << 9
            if (val >> 9) & 1 and not self.be_running_after_stop:
                be_stat &= ~(1 << 9)
            if (val >> 10) & 1:
                be_stat &= ~0x1FF  # reset BE PC to 0
            self.mem[L.CSR_BASE + L.BE_STAT] = be_stat
            return
        self.mem[addr] = val


def _make_mock_loader(*, be_running_after_stop: bool = False):
    model = _MockSpiModel(be_running_after_stop=be_running_after_stop)
    csn = L.Pin(5, L.Pin.OUT, value=1)
    spi = L.SPI(0, baudrate=5_000_000, handler=model.handle_spi)
    loader = L.BraavosV02Loader(spi=spi, csn=csn)
    return loader, model


# =============================================================================
# 1. Out-of-bounds wrap=0 DMA static guard (ir.py / DmaSpec + .bproto + RTC)
# =============================================================================
@pytest.mark.parametrize(
    ("base", "length", "wrap", "exp_eff_len"),
    [
        (0, 512, 0, 512),
        (0, 0, 0, 512),
        (0x1FE, 2, 0, 2),
        (0x1FF, 1, 0, 1),
        (0x1FD, 5, 1, 5),
        (0x1FF, 0, 1, 512),
        (0x100, 512, 1, 512),
    ],
)
def test_dma_spec_valid_bounds_and_txn_helpers(base, length, wrap, exp_eff_len):
    assert DmaSpec is CompiledDma
    ctrl = D.pack_dma_ctrl(start=1, direction=0, tid=2, sram_sel=0, wrap=wrap)
    spec = DmaSpec(channel=0, name="d0", ctrl=ctrl, base=base, length=length, summary="d0")
    spec.validate(pair_mode=False)
    assert spec.effective_length == exp_eff_len
    assert spec.wrap == wrap
    assert spec.tid == 2
    assert spec.direction == 0
    # Verify all 5 v0.4 transactional write helpers on CH0 and CH1
    assert spec.txn_hold_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_HOLD)
    assert spec.txn_keep_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_KEEP)
    assert spec.txn_undo_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_UNDO)
    assert spec.txn_resume_write() == (D.EXT2_DMA_CTRL, 1 | D.EXT2_DMA_TXN_RESUME)
    assert spec.txn_undo_resume_write() == (
        D.EXT2_DMA_CTRL,
        D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME,
    )
    spec1 = DmaSpec(channel=1, name="d1", ctrl=ctrl, base=base, length=length, summary="d1")
    spec1.validate(pair_mode=False)
    assert spec1.txn_hold_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_HOLD)
    assert spec1.txn_keep_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_KEEP)
    assert spec1.txn_undo_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_UNDO)
    assert spec1.txn_resume_write() == (D.EXT2_DMA1_CTRL, 1 | D.EXT2_DMA_TXN_RESUME)
    assert spec1.txn_undo_resume_write() == (
        D.EXT2_DMA1_CTRL,
        D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME,
    )


@pytest.mark.parametrize(
    ("base", "length"),
    [
        (0x1FD, 5),
        (1, 0),
        (0x1FE, 3),
        (0x1FF, 2),
        (256, 257),
    ],
)
def test_dma_spec_rejects_nowrap_overflow(base, length):
    ctrl = D.pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0, wrap=0)
    spec = DmaSpec(channel=0, name="oob", ctrl=ctrl, base=base, length=length, summary="oob")
    with pytest.raises(ValueError, match="0x1FF.*TXN_HOLD"):
        spec.validate()


def test_bproto_compile_wrap0_bounds_valid_and_rejected():
    # Valid exact boundaries: base=0 len=512, base=0x1FE len=2, wrap=true base=0x1FD len=5
    for base_s, len_s, wrap_s in (
        ("0", "512", "false"),
        ("0x1FE", "2", "false"),
        ("0x1FD", "5", "true"),
    ):
        src = f"""
        protocol DMA_BOUNDS_OK {{
            clock 60 MHz;
            pins {{ p0: uio[0] push_pull init=0; }}
            dma d0 [ch=0] {{
                thread = t0;
                dir = sram_to_tx;
                sram = be;
                base = {base_s};
                len = {len_s};
                wrap = {wrap_s};
            }}
            thread t0 [mode=tx, bits=8] {{ pull; drive p0=1; halt; }}
        }}
        """
        comp = compile_protocol(src)
        assert len(comp.dmas) == 1

    # Rejected non-wrapping overshoot: base=0x1FD, len=5, wrap=false
    src_bad = """
    protocol DMA_BOUNDS_OOB {
        clock 60 MHz;
        pins { p0: uio[0] push_pull init=0; }
        dma d0 [ch=0] {
            thread = t0;
            dir = sram_to_tx;
            sram = be;
            base = 0x1FD;
            len = 5;
            wrap = false;
        }
        thread t0 [mode=tx, bits=8] { pull; drive p0=1; halt; }
    }
    """
    with pytest.raises(ResourceError, match="0x1FF.*TXN_HOLD"):
        compile_protocol(src_bad)


# =============================================================================
# 2. Illegal pair_mode + RX DMA tid in {0, 1} AND dual-channel same-(tid, dir)
# =============================================================================
def test_ir_pair_mode_and_dual_channel_guards():
    # Valid: pair_mode=True with RX DMA on tid=2 and tid=3
    rx_t2 = DmaSpec(0, "rx2", D.pack_dma_ctrl(start=1, direction=1, tid=2), 0, 16, "rx2")
    rx_t3 = DmaSpec(1, "rx3", D.pack_dma_ctrl(start=1, direction=1, tid=3), 32, 16, "rx3")
    validate_dma_specs([rx_t2, rx_t3], pair_mode=True)

    # Valid: pair_mode=True with TX DMA on tid=0 and tid=1 (lockstep owns RX FIFOs only)
    tx_t0 = DmaSpec(0, "tx0", D.pack_dma_ctrl(start=1, direction=0, tid=0), 0, 16, "tx0")
    tx_t1 = DmaSpec(1, "tx1", D.pack_dma_ctrl(start=1, direction=0, tid=1), 32, 16, "tx1")
    validate_dma_specs([tx_t0, tx_t1], pair_mode=True)

    # Valid: CH0 TX + CH1 RX on same tid=2
    tx_t2 = DmaSpec(0, "tx2", D.pack_dma_ctrl(start=1, direction=0, tid=2), 0, 16, "tx2")
    rx_t2_ch1 = DmaSpec(1, "rx2", D.pack_dma_ctrl(start=1, direction=1, tid=2), 32, 16, "rx2")
    validate_dma_specs([tx_t2, rx_t2_ch1], pair_mode=True)

    # Valid: CH0 RX + CH1 RX on different tids (0 and 1 when pair_mode=False)
    rx_t0 = DmaSpec(0, "rx0", D.pack_dma_ctrl(start=1, direction=1, tid=0), 0, 16, "rx0")
    rx_t1 = DmaSpec(1, "rx1", D.pack_dma_ctrl(start=1, direction=1, tid=1), 32, 16, "rx1")
    validate_dma_specs([rx_t0, rx_t1], pair_mode=False)

    # Rejected: pair_mode=True + RX DMA on tid=0 and tid=1
    with pytest.raises(ValueError, match="pair_mode.*core_dma_rx_flush"):
        rx_t0.validate(pair_mode=True)
    with pytest.raises(ValueError, match="pair_mode.*core_dma_rx_flush"):
        rx_t1.validate(pair_mode=True)

    # Rejected: ProtocolIR.validate_dmas() detects pair_compare enable + RX DMA on tid=0
    pir_bad_pair = _lower_bproto(
        """
        protocol PAIR_RX_BAD {
            clock 60 MHz;
            pins { p0: uio[0] input; }
            pair_compare { enable = true; window = 16; threads = (t0, t1); }
            dma rx0 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 0; len = 16; }
            thread t0 [mode=rx, bits=8] { shift_in p0; push; halt; }
            thread t1 [mode=rx, bits=8] { shift_in p0; push; halt; }
        }
        """
    )
    with pytest.raises(ValueError, match="pair_mode"):
        pir_bad_pair.validate_dmas()

    # Valid: ProtocolIR.validate_dmas() accepts pair_compare + RX DMA on tid=2
    pir_ok_pair = _lower_bproto(
        """
        protocol PAIR_RX_T2_OK {
            clock 60 MHz;
            pins { p0: uio[0] input; }
            pair_compare { enable = true; window = 16; threads = (t0, t1); }
            dma rx2 [ch=0] { thread = t2; dir = rx_to_sram; sram = be; base = 0; len = 16; }
            thread t0 [mode=rx, bits=8] { shift_in p0; push; halt; }
            thread t1 [mode=rx, bits=8] { shift_in p0; push; halt; }
            thread t2 [mode=rx, bits=8] { shift_in p0; push; halt; }
        }
        """
    )
    pir_ok_pair.validate_dmas()

    # Rejected: CH0 & CH1 identical (tid, direction) for BOTH TX and RX
    tx_t2_dup = DmaSpec(1, "tx2_dup", D.pack_dma_ctrl(start=1, direction=0, tid=2), 64, 16, "tx2_dup")
    with pytest.raises(ValueError, match="TXN_UNDO"):
        validate_dma_specs([tx_t2, tx_t2_dup])
    rx_t2_dup = DmaSpec(1, "rx2_dup", D.pack_dma_ctrl(start=1, direction=1, tid=2), 64, 16, "rx2_dup")
    with pytest.raises(ValueError, match="TXN_UNDO"):
        validate_dma_specs([rx_t2, rx_t2_dup])


# =============================================================================
# 3. RTC admission guards (wrap=0 OOB, pair_mode + RX T0/T1, same (tid, dir))
# =============================================================================
def test_rtc_admission_dma_bounds_pair_mode_and_sharing():
    # Valid boundaries: base=0 len=512, base=0 len=0, base=0x1FE len=2, wrap=1 base=0x1FD len=5
    for base, raw_len, wrap in (
        (0, 512, False),
        (0, 0, False),
        (0x1FE, 2, False),
        (0x1FD, 5, True),
    ):
        eff_len = 512 if raw_len == 0 else raw_len
        prof = RTC.Sram3WorkloadProfile(
            name="bounds_ok",
            hw_rev="v0.4",
            flows=(
                RTC.ThreadFlowSpec(
                    tid=2,
                    name="ok_flow",
                    direction="tx",
                    word_bits=8,
                    word_period_clks=64.0,
                    total_words=min(eff_len, 4),
                    service_agent="dma0",
                    prefill_words=3,
                    max_service_words=eff_len,
                    dma_base=base,
                    dma_len=raw_len,
                    dma_wrap=wrap,
                ),
            ),
        )
        rep = RTC.evaluate_rtc_admission(prof)
        assert rep.admitted is True, rep.format_report()
        assert rep.hw_rev == "v0.4"
        assert "Hardware Rev : v0.4" in rep.format_report()

    # Rejected wrap=0 overshoots: base=0x1FD len=5 AND base=1 len=0
    for base, raw_len in ((0x1FD, 5), (1, 0)):
        eff_len = 512 if raw_len == 0 else raw_len
        prof_oob = RTC.Sram3WorkloadProfile(
            name="bounds_oob",
            hw_rev="v0.4",
            flows=(
                RTC.ThreadFlowSpec(
                    tid=2,
                    name="oob_flow",
                    direction="tx",
                    word_bits=8,
                    word_period_clks=64.0,
                    total_words=4,
                    service_agent="dma0",
                    prefill_words=3,
                    max_service_words=eff_len,
                    dma_base=base,
                    dma_len=raw_len,
                    dma_wrap=False,
                ),
            ),
        )
        rep_oob = RTC.evaluate_rtc_admission(prof_oob)
        assert rep_oob.admitted is False
        assert rep_oob.naive_admitted is False
        assert any("0x1FF" in v and "TXN_HOLD" in v for v in rep_oob.violations)

    # Valid pair_mode: RX DMA on tid=2 and tid=3
    prof_pair_ok = RTC.Sram3WorkloadProfile(
        name="pair_ok",
        hw_rev="v0.4",
        pair_mode=True,
        flows=(
            RTC.ThreadFlowSpec(
                tid=2, name="rx_t2", direction="rx", word_bits=8, word_period_clks=64.0,
                total_words=8, service_agent="dma0", max_service_words=16, dma_base=0, dma_len=16,
            ),
            RTC.ThreadFlowSpec(
                tid=3, name="rx_t3", direction="rx", word_bits=8, word_period_clks=64.0,
                total_words=8, service_agent="dma1", max_service_words=16, dma_base=32, dma_len=16,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_pair_ok).admitted is True

    # Rejected pair_mode: RX DMA on tid=0 and tid=1
    for bad_tid in (0, 1):
        prof_pair_bad = RTC.Sram3WorkloadProfile(
            name=f"pair_bad_t{bad_tid}",
            hw_rev="v0.4",
            pair_mode=True,
            flows=(
                RTC.ThreadFlowSpec(
                    tid=bad_tid, name=f"rx_t{bad_tid}", direction="rx", word_bits=8,
                    word_period_clks=64.0, total_words=8, service_agent="dma0",
                    max_service_words=16, dma_base=0, dma_len=16,
                ),
            ),
        )
        rep_pb = RTC.evaluate_rtc_admission(prof_pair_bad)
        assert rep_pb.admitted is False
        assert rep_pb.naive_admitted is False
        assert any("pair_mode" in v and "core_dma_rx_flush" in v for v in rep_pb.violations)

    # Valid dual-channel: CH0 TX + CH1 RX on same tid=2
    prof_bidi = RTC.Sram3WorkloadProfile(
        name="bidi_same_tid",
        hw_rev="v0.4",
        flows=(
            RTC.ThreadFlowSpec(
                tid=2, name="tx_t2", direction="tx", word_bits=8, word_period_clks=64.0,
                total_words=8, service_agent="dma0", prefill_words=3, max_service_words=16,
            ),
            RTC.ThreadFlowSpec(
                tid=2, name="rx_t2", direction="rx", word_bits=8, word_period_clks=64.0,
                total_words=8, service_agent="dma1", max_service_words=16,
            ),
        ),
    )
    assert RTC.evaluate_rtc_admission(prof_bidi).admitted is True

    # Rejected dual-channel: CH0 & CH1 identical (tid, dir)
    prof_clash = RTC.Sram3WorkloadProfile(
        name="same_tid_dir_clash",
        hw_rev="v0.4",
        flows=(
            RTC.ThreadFlowSpec(
                tid=2, name="tx_a", direction="tx", word_bits=8, word_period_clks=64.0,
                total_words=8, service_agent="dma0", prefill_words=3, max_service_words=16,
            ),
            RTC.ThreadFlowSpec(
                tid=2, name="tx_b", direction="tx", word_bits=8, word_period_clks=64.0,
                total_words=8, service_agent="dma1", prefill_words=3, max_service_words=16,
            ),
        ),
    )
    rep_cl = RTC.evaluate_rtc_admission(prof_clash)
    assert rep_cl.admitted is False
    assert any("FIFO ownership conflict" in v and "TXN_UNDO" in v for v in rep_cl.violations)

    # Extractor-level analyze_compiled_protocol catches crafted OOB DMA (base=1, len=0, wrap=0)
    # and pair_compare + RX DMA on tid=1
    comp = compile_protocol(
        """
        protocol EXTRACT_GUARD {
            clock 60 MHz;
            pins { p0: uio[0] input; }
            pair_compare { enable = true; window = 16; threads = (t0, t1); }
            thread t0 [mode=rx, bits=8] { shift_in p0; push; halt; }
            thread t1 [mode=rx, bits=8] { shift_in p0; push; halt; }
        }
        """
    )
    comp.dmas = [
        {
            "channel": 0,
            "name": "bad_rx1",
            "ctrl": f"0x{D.pack_dma_ctrl(start=1, direction=1, tid=1, wrap=0):04X}",
            "base": 1,
            "length": 0,
        }
    ]
    rep_ext = RTC.analyze_compiled_protocol(comp, hw_rev="v0.4")
    assert rep_ext.admitted is False
    assert any("0x1FF" in v and "TXN_HOLD" in v for v in rep_ext.violations)
    assert any("pair_mode" in v and "core_dma_rx_flush" in v for v in rep_ext.violations)


# =============================================================================
# 4. rp2350_loader.py soft_reset_byte_engine & v0.4 transactional DMA helpers
# =============================================================================
def test_rp2350_loader_soft_reset_byte_engine_sequence():
    loader, model = _make_mock_loader()

    # Rejects wait_cycles < 2
    with pytest.raises(ValueError, match="wait_cycles >= 2"):
        loader.soft_reset_byte_engine(wait_cycles=1)
    with pytest.raises(ValueError, match="wait_cycles >= 2"):
        loader.soft_reset_byte_engine(wait_cycles=0)

    # Full safe sequence with explicit wait_fn callback
    loader.soft_reset_byte_engine(
        wait_cycles=4,
        wait_fn=lambda n: model.events.append(("wait", n)),
    )
    assert model.events == [
        ("write", L.CSR_BASE + L.G_CTRL, 1 << 9),   # 1. Clear be_run=0
        ("wait", 4),                                 # 2a. Explicit >=2 cycle drain callback
        ("read", L.CSR_BASE + L.BE_STAT, 1),         # 2b. Synchronous SPI BE_STAT read (>=192 clks)
        ("write", L.CSR_BASE + L.G_CTRL, 1 << 10),   # 3. Pulse G_CTRL[10] (be_rst_req=1)
        ("write", L.CSR_BASE + L.G_CTRL, 0),         # 4. Release cleanly
    ]

    # Aborts safely before pulsing reset if BE fails to clear be_run
    loader_stuck, model_stuck = _make_mock_loader(be_running_after_stop=True)
    with pytest.raises(RuntimeError, match="still running"):
        loader_stuck.soft_reset_byte_engine()
    assert not any(
        ev[0] == "write" and ev[1] == L.CSR_BASE + L.G_CTRL and ev[2] == (1 << 10)
        for ev in model_stuck.events
    )


def test_rp2350_loader_dma_bounds_and_txn_helpers():
    loader, model = _make_mock_loader()

    # Static wrap=0 overflow rejected BEFORE touching SPI bus
    with pytest.raises(ValueError, match="0x1FF.*TXN_HOLD"):
        loader.start_dma(channel=0, tid=2, direction=0, base=0x1FD, length=5, wrap=False)
    with pytest.raises(ValueError, match="0x1FF.*TXN_HOLD"):
        loader.configure_dma(channel=0, tid=2, direction=0, base=1, length=0, wrap=False)
    # Static pair_mode + RX T0/T1 rejected BEFORE touching SPI bus
    with pytest.raises(ValueError, match="pair_mode"):
        loader.start_dma(channel=0, tid=0, direction=1, base=0, length=16, pair_mode=True)
    with pytest.raises(ValueError, match="pair_mode"):
        loader.start_dma(channel=1, tid=1, direction="rx", base=0, length=16, pair_mode=True)
    assert model.events == []

    # Valid boundary configurations succeed: base=0 len=0 (512), base=0x1FE len=2, wrap=True base=0x1FD len=5
    loader.configure_dma(channel=0, tid=2, direction="tx", base=0, length=0, wrap=False)
    loader.configure_dma(channel=0, tid=2, direction="tx", base=0x1FE, length=2, wrap=False)
    loader.start_dma(channel=1, tid=3, direction="rx", base=0x1FD, length=5, wrap=True, pair_mode=True)

    # Check exact BASE -> LEN -> CTRL order on CH1 start_dma
    last3 = model.events[-3:]
    assert last3[0] == ("write", L.CSR_BASE + L.EXT2_DMA1_BASE, 0x1FD)
    assert last3[1] == ("write", L.CSR_BASE + L.EXT2_DMA1_LEN, 5)
    assert last3[2][0] == "write" and last3[2][1] == L.CSR_BASE + L.EXT2_DMA1_CTRL

    # Transactional helpers on CH0 (TX on tid=2): HOLD, KEEP, RESUME
    model.events.clear()
    loader.dma_txn_hold(0)
    loader.dma_txn_keep(0)
    loader.dma_txn_resume(0)
    assert model.events == [
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_HOLD),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_KEEP),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, 1 | L.EXT2_DMA_TXN_RESUME),
    ]

    # TX-direction TXN_UNDO with quiesce_thread=True pauses tid=2 BEFORE pulsing TXN_UNDO
    loader.start_threads(1 << 2)
    model.events.clear()
    loader.dma_txn_undo(0, quiesce_thread=True, restart_thread=True)
    assert model.events == [
        ("read", L.CSR_BASE + L.G_CTRL, 1),
        ("write", L.CSR_BASE + L.G_CTRL, (1 << 2) << 4),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO),
        ("write", L.CSR_BASE + L.G_CTRL, 1 << 2),
    ]

    # TX-direction TXN_UNDO_RESUME with quiesce_thread=True (default) pauses tid=2 BEFORE pulsing
    model.events.clear()
    loader.dma_txn_undo_resume(0)
    assert model.events == [
        ("write", L.CSR_BASE + L.G_CTRL, (1 << 2) << 4),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO | L.EXT2_DMA_TXN_RESUME),
    ]

    # TX-direction TXN_UNDO with quiesce_thread=False skips thread pause
    model.events.clear()
    loader.dma_txn_undo(0, quiesce_thread=False)
    assert model.events == [
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO),
    ]

    # RX-direction TXN_UNDO on CH1 (tid=3) does NOT stop the VLIW thread even when quiesce_thread=True
    model.events.clear()
    loader.dma_txn_undo(1, quiesce_thread=True)
    assert model.events == [
        ("write", L.CSR_BASE + L.EXT2_DMA1_CTRL, L.EXT2_DMA_TXN_UNDO),
    ]

    # Works without cached _dma_cfg by reading live DMA_CTRL from hardware
    loader._dma_cfg.clear()
    model.mem[L.CSR_BASE + L.EXT2_DMA_CTRL] = L.pack_dma_ctrl(start=1, direction=0, tid=1)
    model.events.clear()
    loader.dma_txn_undo(0, quiesce_thread=True)
    assert model.events == [
        ("read", L.CSR_BASE + L.EXT2_DMA_CTRL, 1),
        ("write", L.CSR_BASE + L.G_CTRL, (1 << 1) << 4),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO),
    ]


# =============================================================================
# 5. End-to-End CLI --hw-rev {v0.3,v0.4} --rtc --report Plumbing
# =============================================================================
def test_cli_hw_rev_v04_rtc_and_report_end_to_end(tmp_path, capsys):
    src_ok = """
    protocol CLI_V04_DMA_OK {
        clock 60 MHz;
        bitrate 1500000 bps;
        pins {
            mosi: uio[0] push_pull init=0;
            sck:  uio[1] push_pull init=0;
            cs:   uio[3] push_pull init=1;
        }
        dma tx0 [ch=0] {
            thread = t_spi;
            dir = sram_to_tx;
            sram = be;
            base = 0x1FE;
            len = 2;
            wrap = false;
        }
        thread t_spi [mode=tx, bits=8, order=msb] {
            drive cs=0;
            repeat 2 {
                pull;
                repeat 8 {
                    at_rate bitrate {
                        shift_out mosi;
                        drive sck=1;
                        drive sck=0;
                    }
                }
            }
            drive cs=1;
            halt;
        }
    }
    """
    bp = tmp_path / "cli_v04_ok.bproto"
    bp.write_text(src_ok, encoding="utf-8")
    out_json = tmp_path / "cli_v04_ok.json"

    # 1. --hw-rev v0.4 --rtc --report --json
    rc = cli_main([str(bp), "--hw-rev", "v0.4", "--rtc", "--report", "--json", str(out_json)])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert "Hardware Rev : v0.4" in captured.out
    assert "BRAAVOS v0.4 Real-Time Calculus Admission Report" in captured.out
    assert "[ADMITTED]" in captured.out
    payload = json.loads(out_json.read_text(encoding="utf-8"))
    assert payload["metadata"]["hw_rev"] == "v0.4"
    assert payload["metadata"]["rtc_admission"]["hw_rev"] == "v0.4"
    assert payload["metadata"]["rtc_admission"]["admitted"] is True

    # 2. Default --hw-rev (v0.3) backward compatibility
    rc_def = cli_main([str(bp), "--rtc", "--report"])
    out_def = capsys.readouterr().out
    assert rc_def == 0
    assert "Hardware Rev : v0.3" in out_def
    assert "BRAAVOS v0.3 Real-Time Calculus Admission Report" in out_def

    # 3. --adv-superopt --hw-rev v0.4 --rtc --report end-to-end
    rc_adv = cli_main([str(bp), "--adv-superopt", "--hw-rev", "v0.4", "--rtc", "--report"])
    cap_adv = capsys.readouterr()
    assert rc_adv == 0, cap_adv.err
    assert "Hardware Rev : v0.4" in cap_adv.out
    assert "BRAAVOS v0.4 Real-Time Calculus Admission Report" in cap_adv.out

    # 4. Negative CLI test: non-wrapping wrap=0 overshoot rejected with rc=1
    bp_oob = tmp_path / "cli_oob.bproto"
    bp_oob.write_text(src_ok.replace("base = 0x1FE;\n            len = 2;", "base = 0x1FD;\n            len = 5;"), encoding="utf-8")
    rc_oob = cli_main([str(bp_oob), "--hw-rev", "v0.4", "--rtc", "--report"])
    cap_oob = capsys.readouterr()
    assert rc_oob == 1
    assert "0x1FF" in cap_oob.err and "TXN_HOLD" in cap_oob.err

    # 5. Negative CLI test: pair_compare + RX DMA tid=1 rejected by --rtc with rc=1
    bp_pair = tmp_path / "cli_pair_bad.bproto"
    bp_pair.write_text(
        """
        protocol CLI_PAIR_BAD {
            clock 60 MHz;
            pins { p0: uio[0] input; }
            pair_compare { enable = true; window = 16; threads = (t0, t1); }
            dma rx1 [ch=0] { thread = t1; dir = rx_to_sram; sram = be; base = 0; len = 16; }
            thread t0 [mode=rx, bits=8] { shift_in p0; push; halt; }
            thread t1 [mode=rx, bits=8] { shift_in p0; push; halt; }
        }
        """,
        encoding="utf-8",
    )
    rc_pair = cli_main([str(bp_pair), "--hw-rev", "v0.4", "--rtc", "--report"])
    cap_pair = capsys.readouterr()
    assert rc_pair == 1
    assert "pair_mode" in cap_pair.err
    assert "Hardware Rev : v0.4" in cap_pair.out
