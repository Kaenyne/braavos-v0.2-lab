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
        if addr in (L.CSR_BASE + L.EXT2_DMA_CTRL, L.CSR_BASE + L.EXT2_DMA1_CTRL):
            abort = (val >> 1) & 1
            txn_bits = val & 0x0F00
            if (not abort) and txn_bits and not ((val & 1) and not (val & (L.EXT2_DMA_TXN_UNDO | L.EXT2_DMA_TXN_RESUME))):
                # Match RTL `csr_keep_cfg`: TXN_HOLD/KEEP/UNDO/RESUME preserve dma_dir/dma_tid/sram/wrap/xbar [7:2]
                prev = self.mem.get(addr, 0)
                self.mem[addr] = (prev & 0x00FC) | (val & ~0x00FC)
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
    writes = [ev for ev in model.events if ev[0] == "write"]
    assert writes == [
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_HOLD),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_KEEP),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, 1 | L.EXT2_DMA_TXN_RESUME),
    ]

    # TX-direction TXN_UNDO with quiesce_thread=True cross-checks live HW DMA_CTRL and pauses tid=2 BEFORE pulsing TXN_UNDO
    loader.start_threads(1 << 2)
    model.events.clear()
    loader.dma_txn_undo(0, quiesce_thread=True, restart_thread=True)
    assert model.events == [
        ("read", L.CSR_BASE + L.EXT2_DMA_CTRL, 1),
        ("read", L.CSR_BASE + L.G_CTRL, 1),
        ("write", L.CSR_BASE + L.G_CTRL, (1 << 2) << 4),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO),
        ("write", L.CSR_BASE + L.G_CTRL, 1 << 2),
    ]

    # TX-direction TXN_UNDO_RESUME with quiesce_thread=True (default) cross-checks live DMA_CTRL & pauses tid=2
    model.events.clear()
    loader.dma_txn_undo_resume(0)
    assert ("read", L.CSR_BASE + L.EXT2_DMA_CTRL, 1) in model.events
    writes_ur = [ev for ev in model.events if ev[0] == "write"]
    assert writes_ur == [
        ("write", L.CSR_BASE + L.G_CTRL, (1 << 2) << 4),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO | L.EXT2_DMA_TXN_RESUME),
    ]

    # TX-direction TXN_UNDO with quiesce_thread=False skips thread pause
    model.events.clear()
    loader.dma_txn_undo(0, quiesce_thread=False)
    assert model.events == [
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO),
    ]

    # RX-direction TXN_UNDO on CH1 (tid=3) cross-checks live DMA1_CTRL and does NOT stop the VLIW thread
    model.events.clear()
    loader.dma_txn_undo(1, quiesce_thread=True)
    assert model.events == [
        ("read", L.CSR_BASE + L.EXT2_DMA1_CTRL, 1),
        ("write", L.CSR_BASE + L.EXT2_DMA1_CTRL, L.EXT2_DMA_TXN_UNDO),
    ]

    # Live HW DMA_CTRL cross-check catches external DMA reconfiguration even if cache had stale tid!
    model.mem[L.CSR_BASE + L.EXT2_DMA_CTRL] = L.pack_dma_ctrl(start=1, direction=0, tid=1)
    model.events.clear()
    loader.dma_txn_undo(0, quiesce_thread=True)
    assert model.events == [
        ("read", L.CSR_BASE + L.EXT2_DMA_CTRL, 1),
        ("write", L.CSR_BASE + L.G_CTRL, (1 << 1) << 4),
        ("write", L.CSR_BASE + L.EXT2_DMA_CTRL, L.EXT2_DMA_TXN_UNDO),
    ]


# =============================================================================
# 5. End-to-End CLI --hw-rev {v0.3,v0.4} Default v0.4 + Default --rtc + Manifests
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

    # 1. Default CLI (no --hw-rev, no --rtc): defaults to --hw-rev v0.4 AND --rtc enabled!
    rc = cli_main([str(bp), "--report", "--json", str(out_json)])
    captured = capsys.readouterr()
    assert rc == 0, captured.err
    assert "Hardware Rev : v0.4" in captured.out
    assert "BRAAVOS v0.4 Real-Time Calculus Admission Report" in captured.out
    assert "[ADMITTED]" in captured.out
    assert "Checked Properties:" in captured.out
    assert "Release Profile:" in captured.out
    payload = json.loads(out_json.read_text(encoding="utf-8"))
    assert payload["metadata"]["hw_rev"] == "v0.4"
    assert payload["metadata"]["rtc_admission"]["hw_rev"] == "v0.4"
    assert payload["metadata"]["rtc_admission"]["admitted"] is True
    assert payload["release_profile"] == {
        "hw_rev": "v0.4",
        "min_hw_rev_code": 0x0401,
        "chip_id": 0xC402,
        "sys_clk_hz": 60000000,
    }
    assert payload["metadata"]["release_profile"] == payload["release_profile"]
    cp = payload["checked_properties"]
    assert cp["rate_checked_regions"] == 1
    assert cp["unchecked_wait_delay_loops"] == 0
    assert cp["edge_windows_checked"] is False
    assert cp["edge_mode"] == "rate_tol"
    assert cp["rtc_admitted"] is True
    assert cp["pin_safety_checked"] is True
    assert cp["hw_od_mask"] == 0

    # 2. Explicit --hw-rev v0.3 backward compatibility & --no-rtc opt-out
    rc_v03 = cli_main([str(bp), "--hw-rev", "v0.3", "--rtc", "--report"])
    out_v03 = capsys.readouterr().out
    assert rc_v03 == 0
    assert "Hardware Rev : v0.3" in out_v03
    assert "BRAAVOS v0.3 Real-Time Calculus Admission Report" in out_v03

    out_nortc = tmp_path / "cli_nortc.json"
    rc_nortc = cli_main([str(bp), "--no-rtc", "--report", "--json", str(out_nortc)])
    out_nr = capsys.readouterr().out
    assert rc_nortc == 0
    assert "SKIPPED (--no-rtc)" in out_nr
    nr_payload = json.loads(out_nortc.read_text(encoding="utf-8"))
    assert nr_payload["checked_properties"]["rtc_admitted"] is None

    # 3. --adv-superopt --hw-rev v0.4 --rtc --report end-to-end sets edge_windows_checked=True
    out_adv = tmp_path / "cli_adv.json"
    rc_adv = cli_main([str(bp), "--adv-superopt", "--hw-rev", "v0.4", "--rtc", "--report", "--json", str(out_adv)])
    cap_adv = capsys.readouterr()
    assert rc_adv == 0, cap_adv.err
    assert "Hardware Rev : v0.4" in cap_adv.out
    assert "BRAAVOS v0.4 Real-Time Calculus Admission Report" in cap_adv.out
    adv_payload = json.loads(out_adv.read_text(encoding="utf-8"))
    assert adv_payload["checked_properties"]["edge_windows_checked"] is True
    assert adv_payload["checked_properties"]["edge_mode"] == "abs_edge"

    # 4. Negative CLI test: non-wrapping wrap=0 overshoot rejected with rc=1
    bp_oob = tmp_path / "cli_oob.bproto"
    bp_oob.write_text(src_ok.replace("base = 0x1FE;\n            len = 2;", "base = 0x1FD;\n            len = 5;"), encoding="utf-8")
    rc_oob = cli_main([str(bp_oob), "--hw-rev", "v0.4", "--rtc", "--report"])
    cap_oob = capsys.readouterr()
    assert rc_oob == 1
    assert "0x1FF" in cap_oob.err and "TXN_HOLD" in cap_oob.err

    # 5. Negative CLI test: pair_compare + RX DMA tid=1 rejected by default RTC with rc=1
    #    AND existing --json file is NOT modified/replaced!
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
    preserved_json = tmp_path / "preserved.json"
    preserved_json.write_text('{"sentinel": "untouched"}\n', encoding="utf-8")
    rc_pair = cli_main([str(bp_pair), "--report", "--json", str(preserved_json)])
    cap_pair = capsys.readouterr()
    assert rc_pair == 1
    assert "pair_mode" in cap_pair.err
    assert "NOT written or modified" in cap_pair.err
    assert preserved_json.read_text(encoding="utf-8") == '{"sentinel": "untouched"}\n'
    assert "Hardware Rev : v0.4" in cap_pair.out


# =============================================================================
# 6. Auto-Emitted CSR_PIN_OD_MASK, Unchecked Wait/Delay Loops & Clean CLI Errors
# =============================================================================
def test_auto_csr_pin_od_mask_unchecked_loops_and_missing_file(tmp_path, capsys):
    src_od_and_loops = """
    protocol OD_AND_BARE_LOOPS {
        clock 60 MHz;
        pins {
            sda: uio[0] open_drain;
            scl: uio[2] open_drain;
            clk: uio[4] input;
            led: uio[5] push_pull init=0;
        }
        thread t0 [mode=tx, bits=8] {
            repeat 4 {
                wait_rise clk;
                drive sda=0;
                delay 100 ns;
                release sda;
            }
            repeat 2 {
                delay 200 ns;
                drive led=1;
            }
            halt;
        }
    }
    """
    bp = tmp_path / "od_loops.bproto"
    bp.write_text(src_od_and_loops, encoding="utf-8")
    out_json = tmp_path / "od_loops.json"

    comp = compile_protocol(src_od_and_loops)
    # uio[0] (bit 0) and uio[2] (bit 2) -> mask = 0x05 auto-emitted at CSR_PIN_OD_MASK (0x0F9)!
    assert (0x0F9, 0x05) in comp.ext_csr_writes
    assert (0x0F9, 0x05) in comp.csr_writes

    rc = cli_main([str(bp), "--report", "--json", str(out_json)])
    cap = capsys.readouterr()
    assert rc == 0, cap.err
    assert "unchecked_wait_delay_loops : 2" in cap.out
    assert "hw_od_mask                 : 0x05 (HW clamp active)" in cap.out
    data = json.loads(out_json.read_text(encoding="utf-8"))
    assert data["release_profile"]["min_hw_rev_code"] == 0x0401
    assert data["checked_properties"]["rate_checked_regions"] == 0
    assert data["checked_properties"]["unchecked_wait_delay_loops"] == 2
    assert data["checked_properties"]["hw_od_mask"] == 0x05
    assert data["checked_properties"]["pin_safety_checked"] is True

    # Missing .bproto file -> clean error diagnostic on stderr & rc=1 (no Python traceback!)
    missing = tmp_path / "does_not_exist.bproto"
    rc_miss = cli_main([str(missing)])
    cap_miss = capsys.readouterr()
    assert rc_miss == 1
    assert "not found" in cap_miss.err and "does_not_exist.bproto" in cap_miss.err
    assert "Traceback" not in cap_miss.err

    # Directory passed instead of .bproto -> clean error & rc=1
    rc_dir = cli_main([str(tmp_path)])
    cap_dir = capsys.readouterr()
    assert rc_dir == 1
    assert "directory" in cap_dir.err.lower()
    assert "Traceback" not in cap_dir.err


# =============================================================================
# 7. v0.4.1 Loader: verify_profile, OD Mask, FIFO Drop, Live-Reload Gate
# =============================================================================
def test_rp2350_loader_v041_profile_od_fifo_drop_and_live_reload():
    loader, model = _make_mock_loader()

    # v0.3 silicon returns CSR_HW_REV == 0x0000 -> rejects v0.4 & v0.4.1 profiles!
    model.mem[L.CSR_BASE + L.CSR_HW_REV] = 0x0000
    assert loader.read_hw_rev() == 0x0000
    v04_prof = {"hw_rev": "v0.4", "min_hw_rev_code": 0x0400, "chip_id": 0xC402, "sys_clk_hz": 60_000_000}
    v041_prof = {"hw_rev": "v0.4", "min_hw_rev_code": 0x0401, "chip_id": 0xC402, "sys_clk_hz": 60_000_000}
    v03_prof = {"hw_rev": "v0.3", "min_hw_rev_code": 0x0000, "chip_id": 0xC402, "sys_clk_hz": 60_000_000}
    with pytest.raises(RuntimeError, match="Incompatible silicon revision"):
        loader.verify_profile(v04_prof)
    with pytest.raises(RuntimeError, match="Incompatible silicon revision"):
        loader.verify_profile(v041_prof)
    assert loader.verify_profile(v03_prof)["verified"] is True

    # v0.4.1 silicon returns 0x0401 -> accepts v0.3, v0.4, and v0.4.1 profiles!
    model.mem[L.CSR_BASE + L.CSR_HW_REV] = 0x0401
    assert loader.read_hw_rev() == 0x0401
    res = loader.verify_profile(v041_prof)
    assert res["verified"] is True and res["hw_rev"] == 0x0401

    # Wrong CHIP_ID rejected cleanly
    model.mem[L.CSR_BASE + L.G_ID] = 0xDEAD
    with pytest.raises(RuntimeError, match="CHIP_ID mismatch"):
        loader.verify_profile(v041_prof)
    model.mem[L.CSR_BASE + L.G_ID] = L.CHIP_ID

    # HW OD mask CSR (0x80F9)
    loader.set_pin_od_mask(0xA5)
    assert model.mem[L.CSR_BASE + L.CSR_PIN_OD_MASK] == 0xA5
    assert loader.read_pin_od_mask() == 0xA5
    with pytest.raises(ValueError):
        loader.set_pin_od_mask(0x100)
    with pytest.raises(ValueError):
        loader.set_pin_od_mask(True)

    # FIFO drop status CSR (0x80F8) decode & W1C clear
    model.mem[L.CSR_BASE + L.CSR_FIFO_DROP_STAT] = (0x3 << 10) | (1 << 9) | (1 << 8) | (0x5 << 4) | 0x2
    st = loader.read_fifo_drop_status()
    assert st["tx_drop"] == 0x2
    assert st["rx_drop"] == 0x5
    assert st["h2b_drop"] is True
    assert st["b2h_drop"] is True
    assert st["dma_cfg_err"] == 0x3
    assert st["any_drop"] is True
    loader.clear_fifo_drop_status(0x0FFF)
    assert model.events[-1] == ("write", L.CSR_BASE + L.CSR_FIFO_DROP_STAT, 0x0FFF)

    # Live-code-load IMEM protection: refuses IMEM write while any thread is running!
    loader.start_threads(1 << 0)
    with pytest.raises(RuntimeError, match="live IMEM write"):
        loader.load_vliw_program(1, [0x11223344], origin=0)
    # force_live_reload=True succeeds with explicit fetch-steal RuntimeWarning
    with pytest.warns(RuntimeWarning, match="fetch cycle"):
        loader.load_vliw_program(1, [0x11223344], origin=0, force_live_reload=True)
    # Stopped threads allow clean load with zero warnings
    loader.stop_threads(0xF)
    loader.load_vliw_program(1, [0x55667788], origin=0)
    assert loader.read_vliw_program(1, 1, origin=0) == [0x55667788]


# =============================================================================
# 8. Reproduced Bug Regressions in rp2350_loader.py (Re-Audit Sweep)
# =============================================================================
def test_rp2350_loader_strict_validation_bank_bounds_and_spi_guards():
    loader, model = _make_mock_loader()

    # 1. Strict int/range checks: pack_wheel([4]), bool/float, configure_thread(4), div=512, pc=128
    with pytest.raises(ValueError):
        L.pack_wheel([4])
    with pytest.raises(ValueError):
        L.pack_wheel([True])
    with pytest.raises(ValueError):
        L.pack_wheel([1.0])
    with pytest.raises(ValueError):
        loader.configure_thread(4)
    assert model.events == []  # Never wrote 0x8081 G_ID!
    with pytest.raises(ValueError):
        loader.configure_thread(True)
    with pytest.raises(ValueError):
        loader.configure_thread(0, start_pc=128)
    with pytest.raises(ValueError):
        loader.configure_thread(0, trap_pc=128)
    with pytest.raises(ValueError):
        loader.configure_thread(0, div=512)
    with pytest.raises(ValueError):
        loader.configure_thread(0, div=-1)
    with pytest.raises(ValueError):
        loader.configure_thread(0, div=1.5)

    # 2. Shared bank/range validator on reads AND writes (fixes wrap-to-0 & cross-thread read!)
    with pytest.raises(ValueError):
        loader.read_vliw_program(0, 1, origin=128)
    with pytest.raises(ValueError):
        loader.read_vliw_program(0, 2, origin=127)
    with pytest.raises(ValueError):
        loader.load_vliw_program(0, [0, 1], origin=127)
    assert loader.read_vliw_program(0, 0, origin=0) == []
    with pytest.raises(ValueError):
        loader.read_byte_engine(2, origin=511)
    assert loader.read_byte_engine(0, origin=0) == []

    # 3. Strict SPI boundary & response validation
    with pytest.raises(ValueError):
        loader.write_reg(-1, 0)
    with pytest.raises(ValueError):
        loader.write_reg(L.CSR_BASE + L.G_CTRL, -1)
    with pytest.raises(ValueError):
        loader.write_reg(L.CSR_BASE + L.G_CTRL, 0x10000)
    with pytest.raises(ValueError):
        loader.write_words(0x01FF, [1, 2])  # crosses BE_SRAM boundary 0x01FF -> 0x0200
    with pytest.raises(ValueError):
        loader.read_words(0x81FF, 2)  # crosses CSR boundary 0x81FF -> 0x8200
    with pytest.raises(ValueError):
        loader.read_reg(0x2000)  # unmapped gap outside legal windows
    # Explicit raw_write_reg / raw_read_reg bypass window check intentionally
    loader.raw_write_reg(0x2000, 0x1234)
    assert loader.raw_read_reg(0x2000) == 0x1234
    # Short SPI response raises RuntimeError instead of bare IndexError
    with pytest.raises(RuntimeError, match="Short SPI read response"):
        L.decode_read_frame(b"\x00\x00\x00", count=1)

    # 4. Dual-channel same-(tid, direction) rejected even when pair_mode=False
    loader.configure_dma(channel=0, tid=1, direction="rx", base=0, length=16, pair_mode=False)
    with pytest.raises(ValueError, match="conflicts with active CH0.*TXN_UNDO"):
        loader.configure_dma(channel=1, tid=1, direction="rx", base=32, length=16, pair_mode=False)
    # Aborting CH0 clears cache and allows CH1 to take T1 RX
    loader.abort_dma(0)
    loader.configure_dma(channel=1, tid=1, direction="rx", base=32, length=16, pair_mode=False)

    # 5. Safe reset_byte_engine() calls soft_reset_byte_engine() by default
    model.events.clear()
    loader.reset_byte_engine()
    assert model.events == [
        ("write", L.CSR_BASE + L.G_CTRL, 1 << 9),
        ("read", L.CSR_BASE + L.BE_STAT, 1),
        ("write", L.CSR_BASE + L.G_CTRL, 1 << 10),
        ("write", L.CSR_BASE + L.G_CTRL, 0),
    ]


def test_rp2350_loader_inert_staging_replacement_timers_la_and_checked_fifos():
    loader, model = _make_mock_loader()

    # 1. Prevalidation rejects bad bundle BEFORE first SPI write
    class _BadBundle:
        wheel = [4]  # illegal slot!
        threads = {}
        pinsel = []
        be_words = []
        crcs = []
        clcs = []
        tcam_rules = []
        tcam_ctrl = None
        ext_csr_writes = []
        thread_mask = 0

    model.events.clear()
    with pytest.raises(ValueError):
        loader.load_protocol(_BadBundle(), start=False)
    assert model.events == []

    # 2. Replacement clears stale PINSEL & OD mask; start=False is 100% inert!
    model.mem[L.CSR_BASE + L.PINSEL_BASE + 7] = L.pack_pinsel(1, 3, 0)  # stale PINSEL[7]
    model.mem[L.CSR_BASE + L.CSR_PIN_OD_MASK] = 0xFF                    # stale OD mask
    comp_stage = compile_protocol(
        """
        protocol INERT_STAGE {
            clock 60 MHz;
            pins { p0: uio[0] push_pull init=0; p1: uio[1] input; }
            dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 8; }
            reflex r0 on (p1=1) -> drive p0=1;
            thread t0 [mode=tx, bits=8] { pull; drive p0=1; halt; }
        }
        """
    )
    loader.load_protocol(comp_stage, start=False)
    # Stale PINSEL[7] and stale CSR_PIN_OD_MASK were cleared!
    assert model.mem[L.CSR_BASE + L.PINSEL_BASE + 7] == 0
    assert model.mem[L.CSR_BASE + L.CSR_PIN_OD_MASK] == 0
    # 100% inert while start=False: threads stopped, TCAM disabled, DMA not started!
    assert (model.mem[L.CSR_BASE + L.G_CTRL] & 0xF) == 0
    assert (model.mem.get(L.CSR_BASE + L.TCAM_CTRL, 0) & 1) == 0
    assert (model.mem.get(L.CSR_BASE + L.EXT2_DMA_CTRL, 0) & 1) == 0
    # commit_staged_protocol() activates cleanly
    loader.commit_staged_protocol()
    assert (model.mem[L.CSR_BASE + L.G_CTRL] & 0xF) == comp_stage.thread_mask
    assert (model.mem[L.CSR_BASE + L.TCAM_CTRL] & 1) == 1
    assert (model.mem[L.CSR_BASE + L.EXT2_DMA_CTRL] & 1) == 1

    # 3. High-low-high tear-free read_timer24() survives rollover tear!
    tmr_reads = {"hi_calls": 0}
    orig_handle = model.handle_spi

    def _tearing_spi(tx_bytes: bytes) -> bytes:
        cmd = tx_bytes[0]
        addr = (tx_bytes[1] << 8) | tx_bytes[2]
        if cmd == L.CMD_READ and addr == L.CSR_BASE + L.TMR_HI:
            tmr_reads["hi_calls"] += 1
            # 1st read: hi=0x01; then rollover happens before 2nd read -> hi=0x02; 3rd & 4th stabilize at 0x02!
            model.mem[addr] = 0x0001 if tmr_reads["hi_calls"] == 1 else 0x0002
        elif cmd == L.CMD_READ and addr == L.CSR_BASE + L.TMR_LO:
            model.mem[addr] = 0x0005 if tmr_reads["hi_calls"] >= 2 else 0xFFFF
        return orig_handle(tx_bytes)

    loader.spi.handler = _tearing_spi
    assert loader.read_timer24() == 0x020005
    assert tmr_reads["hi_calls"] == 4  # Retried once on tear, then stabilized!
    loader.spi.handler = orig_handle

    # Atomic read_tcap()
    model.mem[L.CSR_BASE + L.TCAP_LO] = 0x3456
    model.mem[L.CSR_BASE + L.TCAP_HI] = 0xAB12
    assert loader.read_tcap() == (0x123456, 0xAB)

    # 4. Wrap-aware dump_la_rle() + streaming iter_la_rle_cycles() + 4-ch trigger guard
    with pytest.raises(ValueError, match="unrecorded upper channels"):
        loader.arm_la(mode_4ch=True, trig_en=True, trig_mask=0x80, trig_val=0x80)
    loader.arm_la(mode_4ch=True, trig_en=True, trig_mask=0x80, trig_val=0x80, allow_unrecorded_trigger=True)

    # Live LA dump refused unless allow_live=True
    model.mem[L.CSR_BASE + L.LA_CTRL] = 0x0000  # 8-ch
    model.mem[L.CSR_BASE + L.LA_STAT] = (1 << 11) | 2  # running=1
    with pytest.raises(RuntimeError, match="still live"):
        loader.dump_la_rle()

    # Wrapped ring buffer rotation: wptr=3 -> oldest at index 3..511, newest at 0..2
    for i in range(L.LA_DEPTH):
        # run_len=1 (run_len_m1=0), sample = i & 0xFF
        model.mem[L.LA_SRAM_BASE + i] = i & 0xFF
    model.mem[L.CSR_BASE + L.LA_STAT] = (1 << 15) | (1 << 13) | 3  # wrapped=1, done=1, wptr=3
    model.mem[L.CSR_BASE + L.LA_CYC_LO] = 600
    model.mem[L.CSR_BASE + L.LA_CYC_HI] = 0
    cap = loader.dump_la_rle()
    assert cap["wrapped"] is True
    assert cap["retained_samples"] == 512
    assert cap["overwritten_samples"] == 88
    assert cap["samples"][0] == 3
    assert cap["samples"][-1] == 2
    assert list(loader.iter_la_rle()) == cap["samples"]

    # 5. Checked FIFO helpers with stable return types
    # TX FIFO full on 2nd word -> accepted=1, dropped=2
    tx_ctrl_addr = L.CSR_BASE + (0 << 5) + L.T_CTRL
    tx_push_cnt = {"n": 0}

    def _fifo_spi(tx_bytes: bytes) -> bytes:
        cmd = tx_bytes[0]
        addr = (tx_bytes[1] << 8) | tx_bytes[2]
        if cmd == L.CMD_WRITE and addr == L.CSR_BASE + (0 << 5) + L.T_TXDATA:
            tx_push_cnt["n"] += 1
        if cmd == L.CMD_READ and addr == tx_ctrl_addr:
            # txf_full (bit 3) becomes 1 after 1 push; rxf_empty (bit 4) = 0 for 1st read then 1
            model.mem[tx_ctrl_addr] = (1 << 3) if tx_push_cnt["n"] >= 1 else 0
        return orig_handle(tx_bytes)

    model.mem[L.CSR_BASE + L.CSR_FIFO_DROP_STAT] = 0
    loader.spi.handler = _fifo_spi
    res_tx = loader.push_tx_checked(0, [0xAA, 0xBB, 0xCC])
    assert res_tx["accepted"] == 1 and res_tx["dropped"] == 2 and res_tx["ok"] is False

    # pop_rx_checked always returns List[int], stopping when rxf_empty==1
    loader.spi.handler = orig_handle
    model.mem[tx_ctrl_addr] = 0  # rxf_empty=0
    model.mem[L.CSR_BASE + (0 << 5) + L.T_RXDATA] = 0xCAFE
    got_one = loader.pop_rx_checked(0, count=1)
    assert isinstance(got_one, list) and got_one == [0xCAFE]
    model.mem[tx_ctrl_addr] = (1 << 4)  # rxf_empty=1
    assert loader.pop_rx_checked(0, count=4) == []
    assert loader.pop_rx_checked(0, count=0) == []


# =============================================================================
# 9. signoff_audit.py Hard SRAM Slew Gate, Skip/Duplicate Guard & Release Mode
# =============================================================================
def test_signoff_audit_sram_slew_gate_skip_duplicate_and_release_mode(tmp_path):
    from v02.verif import signoff_audit as SA

    # 1. parse_checks_rpt_slew separates SRAM macro .lib violations from stdcell advisories
    chk_sram_fail = tmp_path / "checks_slow.rpt"
    chk_sram_fail.write_text(
        """
===========================================================================
 report_check_types -max_slew -max_cap -max_fanout -violators
============================================================================
max slew

Pin                                        Limit        Slew       Slack
------------------------------------------------------------------------
_36663_/C                               0.750000    1.139688   -0.389688 (VIOLATED)
u_be_sram/A_DIN[11]                     0.595200    0.788661   -0.193461 (VIOLATED)
u_be_sram/A_DIN[10]                     0.595200    0.616535   -0.021335 (VIOLATED)

max slew violation count 3
""",
        encoding="utf-8",
    )
    chk_clean_sram = tmp_path / "checks_clean.rpt"
    chk_clean_sram.write_text(
        """
max slew

Pin                                        Limit        Slew       Slack
------------------------------------------------------------------------
_43663_/A1                              0.750000    0.855673   -0.105673 (VIOLATED)

max slew violation count 1
""",
        encoding="utf-8",
    )
    parsed_fail = SA.parse_checks_rpt_slew(chk_sram_fail)
    assert parsed_fail["sram_pin_violators"] == 2
    assert parsed_fail["stdcell_pin_violators"] == 1
    parsed_clean = SA.parse_checks_rpt_slew(chk_clean_sram)
    assert parsed_clean["sram_pin_violators"] == 0
    assert parsed_clean["stdcell_pin_violators"] == 1

    # Build clean passing metrics dict
    metrics = {
        "design__lint_error__count": "0",
        "design__lint_timing_construct__count": "0",
        "design__lint_warning__count": "0",
        "design__inferred_latch__count": "0",
        "design__instance_unmapped__count": "0",
        "synthesis__check_error__count": "0",
        "route__drc_errors": "0",
        "route__antenna_violation__count": "0",
        "antenna__violating__nets": "0",
        "antenna__violating__pins": "0",
        "design__lvs_device_difference__count": "0",
        "design__lvs_net_difference__count": "0",
        "design__lvs_property_fail__count": "0",
        "design__lvs_error__count": "0",
        "design__lvs_unmatched_device__count": "0",
        "design__lvs_unmatched_net__count": "0",
        "design__lvs_unmatched_pin__count": "0",
        "design__critical_disconnected_pin__count": "0",
        "flow__errors__count": "0",
    }
    for _, corner in SA.STA_CORNERS:
        metrics[f"timing__setup__ws__corner:{corner}"] = "2.5"
        metrics[f"timing__setup__wns__corner:{corner}"] = "0.0"
        metrics[f"timing__setup__tns__corner:{corner}"] = "0.0"
        metrics[f"timing__setup_vio__count__corner:{corner}"] = "0"
        metrics[f"timing__hold__ws__corner:{corner}"] = "0.2"
        metrics[f"timing__hold__wns__corner:{corner}"] = "0.0"
        metrics[f"timing__hold__tns__corner:{corner}"] = "0.0"
        metrics[f"timing__hold_vio__count__corner:{corner}"] = "0"
        metrics[f"timing__clock__fmax__corner:{corner}__clock:clk"] = "75.0"
        metrics[f"design__max_cap_violation__count__corner:{corner}"] = "0"
        metrics[f"design__max_fanout_violation__count__corner:{corner}"] = "0"
        metrics[f"design__max_slew_violation__count__corner:{corner}"] = "1"

    # Hard FAIL when SRAM pin slew violation exists in slow corner!
    audit_fail = SA.audit_metrics(
        metrics,
        slew_breakdown={"slow": parsed_fail, "typ": parsed_clean, "fast": parsed_clean},
        require_sram_slew_reports=True,
    )
    assert audit_fail["all_strict_thresholds_passed"] is False
    failed_names = {c["check"] for c in audit_fail["failed_checks"]}
    assert "sta_slow_sram_pin_slew_vio" in failed_names
    assert "sta_all_corners_sram_pin_slew_vio" in failed_names

    # PASS when 0 SRAM pin slew violations (even though stdcell design-target advisory == 1)!
    audit_pass = SA.audit_metrics(
        metrics,
        slew_breakdown={"slow": parsed_clean, "typ": parsed_clean, "fast": parsed_clean},
        require_sram_slew_reports=True,
    )
    assert audit_pass["all_strict_thresholds_passed"] is True
    assert audit_pass["advisories_and_honest_caveats"]["sram_macro_slew_hard_gate"]["pass"] is True
    assert audit_pass["advisories_and_honest_caveats"]["stdcell_design_target_slew_advisories"]["slow"] == 1

    # Hard FAIL in release mode if checks.rpt is missing for any corner!
    audit_missing = SA.audit_metrics(
        metrics,
        slew_breakdown={"slow": parsed_clean, "typ": parsed_clean},
        require_sram_slew_reports=True,
    )
    assert audit_missing["all_strict_thresholds_passed"] is False

    # 2. Precheck skip & duplicate bug regression: 10 skipped tests MUST FAIL!
    pc_dir = tmp_path / "precheck_skip"
    pc_dir.mkdir()
    for drc in ("drc_sg13cmos5l.xml", "drc_pin_label.xml", "drc_zero_area.xml"):
        (pc_dir / drc).write_text("<report-database><items/></report-database>", encoding="utf-8")
    skipped_xml = (
        "<testsuites><testsuite name='Tiny Tapeout Prechecks'>"
        + "".join(f"<testcase name='{n}' time='0.0'><skipped/></testcase>" for n in sorted(SA.EXPECTED_PRECHECK_TESTS))
        + "</testsuite></testsuites>"
    )
    (pc_dir / "results.xml").write_text(skipped_xml, encoding="utf-8")
    pc_skip = SA.parse_precheck_reports(pc_dir)
    assert pc_skip["all_10_passed"] is False
    assert pc_skip["skipped"] == 10
    assert pc_skip["passed"] == 0

    # Duplicate test name replacing a missing expected test MUST FAIL!
    dup_names = sorted(SA.EXPECTED_PRECHECK_TESTS)[:-1] + [sorted(SA.EXPECTED_PRECHECK_TESTS)[0]]
    dup_xml = (
        "<testsuites><testsuite name='Tiny Tapeout Prechecks'>"
        + "".join(f"<testcase name='{n}' time='0.1'/>" for n in dup_names)
        + "</testsuite></testsuites>"
    )
    (pc_dir / "results.xml").write_text(dup_xml, encoding="utf-8")
    pc_dup = SA.parse_precheck_reports(pc_dir)
    assert pc_dup["all_10_passed"] is False
    assert len(pc_dup["duplicate_names"]) == 1
    assert len(pc_dup["missing_expected_tests"]) == 1

    # Exact 10 executed non-skipped precheck tests PASS!
    ok_xml = (
        "<testsuites><testsuite name='Tiny Tapeout Prechecks'>"
        + "".join(f"<testcase name='{n}' time='0.1'/>" for n in sorted(SA.EXPECTED_PRECHECK_TESTS))
        + "</testsuite></testsuites>"
    )
    (pc_dir / "results.xml").write_text(ok_xml, encoding="utf-8")
    pc_ok = SA.parse_precheck_reports(pc_dir)
    assert pc_ok["all_10_passed"] is True and pc_ok["skipped"] == 0 and pc_ok["klayout_drc_all_zero"] is True

    # 3. GL skip & duplicate bug regression
    gl_dir = tmp_path / "gl_bad"
    gl_dir.mkdir()
    gl_dup_names = sorted(SA.EXPECTED_GL_TESTS)[:-1] + [sorted(SA.EXPECTED_GL_TESTS)[0]]
    (gl_dir / "results.xml").write_text(
        "<testsuites><testsuite name='test' time='1.0'>"
        + "".join(f"<testcase name='{n}' time='0.1'/>" for n in gl_dup_names)
        + "</testsuite></testsuites>",
        encoding="utf-8",
    )
    gl_dup = SA.parse_gl_test_results(gl_dir)
    assert gl_dup["all_8_passed"] is False
    assert len(gl_dup["duplicate_names"]) == 1
    assert len(gl_dup["missing_expected_tests"]) == 1

