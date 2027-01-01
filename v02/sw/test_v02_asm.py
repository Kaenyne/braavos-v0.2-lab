"""
Unit tests for `v02/sw/v02_asm.py` — Plain-Text VLIW Assembler & `V02Asm` parity.

Verifies:
  - Every VLIW mnemonic and parallel slot combination
  - Every ISA enum (TX_OP, RX_OP, OE_OP, SS_OP, CRC_OP, FLOW_OP, JFLAG_COND, WAIT_MODE)
  - Label resolution (forward, backward, stacked, inline, non-zero origin)
  - Comments (`;` and `#`), blank lines, constants, `[N]` delay shorthand, `lN`/`low`/`high`
  - Error handling (`AsmError` for syntax, label, range, and overflow violations)
  - Exact bit-for-bit parity against `V02Asm` on real protocols (10BASE-T TX/RX, UART, SPI, WS2812B, I2C)
"""

from __future__ import annotations

import os
import sys

import pytest

_SW_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_SW_DIR)
_SPEC_DIR = os.path.join(_V02_DIR, "spec")
_EX_DIR = os.path.join(_V02_DIR, "examples")
for _p in (_SW_DIR, _SPEC_DIR, _EX_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import novel_protocols as NP  # noqa: E402
import protocols as P  # noqa: E402
from v02_asm import AsmError, V02Asm, V02Program, assemble  # noqa: E402


def test_all_mnemonics_and_parallel_slots():
    src = """
    ; Full mnemonic coverage test
    # Hash comments and blank lines are ignored
    CNT = 8
    DLY_HI = 7

    start:
        nop
        nop dly=3
        nop [5]
        tx=DIFF_PEEK oe=DIFF_DRV crc=TX dly=1
        insn tx=C1 rx=SAMP_L0 oe=L0_DRV ss=L1_TOG crc=RX flow=NEXT dly=2
        pull_wait tx=C0 ss=L3_1
        rpt 2, CNT tx=PULL rx=CLR
        rpt 4                              ; count defaults to 0 (use X)
        set_x 0x155 tx=C0 [DLY_HI]
        set_y 1023 rx=PUSH
        wait DIFF_ACT crc=INIT
        wait PIN_0 1 dly=4
        wait EDGE_FALL l2
        wait CLC 0x05
        jpin 0 1 done rx=SAMP_L0
        jpin l3, low, start ss=L1_0
        jflag TSR_HAS start tx=DIFF_SHIFT
        jflag JF_EOF, done, rx=SAMP_DIFF, crc=RX
        jnz_x start dly=7
        jnz_y start tx=C1
        irq
        irq host=1 tx=L2_0
        irq 1 dly=6
        wait60 500
        wait_60 12 tx=C1
        jmp start dly=1
    done:
        halt tx=IDLE_DIFF oe=ALL_HIZ
    """
    prog = assemble(src)
    assert isinstance(prog, V02Program)
    assert prog.origin == 0
    assert prog.start == 0
    assert prog.labels == {"start": 0, "done": 26}

    ref = V02Asm()
    ref.label("start")
    ref.insn()
    ref.insn(dly=3)
    ref.insn(dly=5)
    ref.insn(tx="DIFF_PEEK", oe="DIFF_DRV", crc="TX", dly=1)
    ref.insn(tx="C1", rx="SAMP_L0", oe="L0_DRV", ss="L1_TOG", crc="RX", flow="NEXT", dly=2)
    ref.insn(flow="PULL_WAIT", tx="C0", ss="L3_1")
    ref.rpt(2, 8, tx="PULL", rx="CLR")
    ref.rpt(4, 0)
    ref.set_x(0x155, tx="C0", dly=7)
    ref.set_y(1023, rx="PUSH")
    ref.wait("DIFF_ACT", 0, crc="INIT")
    ref.wait("PIN_0", 1, dly=4)
    ref.wait("EDGE_FALL", 2)
    ref.wait("CLC", 0x05)
    ref.jpin(0, 1, "done", rx="SAMP_L0")
    ref.jpin(3, 0, "start", ss="L1_0")
    ref.jflag("TSR_HAS", "start", tx="DIFF_SHIFT")
    ref.jflag("EOF", "done", rx="SAMP_DIFF", crc="RX")
    ref.jnz_x("start", dly=7)
    ref.jnz_y("start", tx="C1")
    ref.irq(0)
    ref.irq(1, tx="L2_0")
    ref.irq(1, dly=6)
    ref.wait60(500)
    ref.wait60(12, tx="C1")
    ref.jmp("start", dly=1)
    ref.label("done")
    ref.halt(tx="IDLE_DIFF", oe="ALL_HIZ")

    assert prog.words == ref.assemble()
    assert prog.assemble() == ref.assemble()
    assert prog.to_u16_words() == ref.to_u16_words()


def test_all_isa_enums_with_and_without_prefix():
    for name, code in S.TX_OP.items():
        short = name[len("TX_"):]
        assert assemble(f"tx={name}").words == [S.encode_vliw(tx=code)]
        assert assemble(f"tx={short.lower()}").words == [S.encode_vliw(tx=code)]
        assert assemble(f"tx={code}").words == [S.encode_vliw(tx=code)]

    for name, code in S.RX_OP.items():
        short = name[len("RX_"):]
        assert assemble(f"rx={name}").words == [S.encode_vliw(rx=code)]
        assert assemble(f"rx={short.lower()}").words == [S.encode_vliw(rx=code)]

    for name, code in S.OE_OP.items():
        short = name[len("OE_"):]
        assert assemble(f"oe={name}").words == [S.encode_vliw(oe=code)]
        assert assemble(f"oe={short.lower()}").words == [S.encode_vliw(oe=code)]

    for name, code in S.SS_OP.items():
        short = name[len("SS_"):]
        assert assemble(f"ss={name}").words == [S.encode_vliw(ss=code)]
        assert assemble(f"ss={short.lower()}").words == [S.encode_vliw(ss=code)]

    for name, code in S.CRC_OP.items():
        short = name[len("CRC_"):]
        assert assemble(f"crc={name}").words == [S.encode_vliw(crc=code)]
        assert assemble(f"crc={short.lower()}").words == [S.encode_vliw(crc=code)]

    for name, code in S.JFLAG_COND.items():
        short = name[len("JF_"):]
        exp = [S.encode_vliw(flow=S.FLOW_OP["FLOW_JFLAG"], imm=(code << 7) | 0)]
        assert assemble(f"lbl: jflag {name} lbl").words == exp
        assert assemble(f"lbl: jflag {short.lower()} lbl").words == exp

    for name, code in S.WAIT_MODE.items():
        short = name[len("WM_"):]
        exp = [S.encode_vliw(flow=S.FLOW_OP["FLOW_WAIT"], imm=(code << 7) | 1)]
        assert assemble(f"wait {name} 1").words == exp
        assert assemble(f"wait {short.lower()} 1").words == exp


def test_labels_origin_and_stacked_labels():
    src = """
    a: b: jmp target
    mid:  nop
    target:
          jnz_x a
          jpin l1 high b
          halt
    """
    prog = assemble(src, origin=16)
    assert prog.origin == 16
    assert prog.start == 16
    assert prog.labels == {"a": 16, "b": 16, "mid": 17, "target": 18}

    ref = V02Asm(origin=16)
    ref.label("a").label("b").jmp("target")
    ref.label("mid").insn()
    ref.label("target").jnz_x("a").jpin(1, 1, "b").halt()
    assert prog.words == ref.assemble()


def test_consts_parameter_and_raw_insn_imm():
    src = """
    entry:
        set_x INIT_X
        insn flow=JMP imm=entry
        insn flow=JFLAG imm=entry imm_hi=5
    """
    prog = assemble(src, origin=4, consts={"INIT_X": 42})
    ref = V02Asm(origin=4)
    ref.label("entry")
    ref.set_x(42)
    ref.insn(flow="JMP", imm="entry")
    ref.insn(flow="JFLAG", imm="entry", imm_hi=5)
    assert prog.words == ref.assemble()


def test_bit_exact_parity_10baset_tx_and_rx():
    bundle = P.build_10baset_full_duplex()

    tx_prog = assemble("""
        tx=PULL crc=INIT
    bit_loop:
        tx=DIFF_PEEK oe=DIFF_DRV crc=TX
        jflag TSR_HAS bit_loop tx=DIFF_SHIFT
        halt tx=IDLE_DIFF
    """)
    assert tx_prog.words == bundle.threads[0].words32
    assert tx_prog.to_u16_words() == bundle.threads[0].words_u16

    rx_prog = assemble("""
        wait DIFF_ACT crc=INIT
    samp:
        jflag EOF done rx=SAMP_DIFF crc=RX
        jmp samp
    done:
        halt
    """)
    assert rx_prog.words == bundle.threads[1].words32
    assert rx_prog.to_u16_words() == bundle.threads[1].words_u16


def test_bit_exact_parity_uart_tx_and_rx():
    bundle = P.build_uart(baud=115200)

    tx_prog = assemble("""
    wait_tx:
        pull_wait
    start:
        rpt 1, 8 tx=C0
        tx=TSR
        jflag TSR_HAS start tx=C1
        jmp wait_tx
    """)
    assert tx_prog.words == bundle.threads[0].words32

    rx_prog = assemble("""
    wait_start:
        wait PIN_0 0
        set_x 11
    half_dly:
        jnz_x half_dly
        set_y 7
    bit_loop:
        set_x 7 rx=SAMP_L0
    bit_dly:
        jnz_x bit_dly
        jnz_y bit_loop
        wait PIN_1 0
        jmp wait_start
    """)
    assert rx_prog.words == bundle.threads[1].words32


@pytest.mark.parametrize("mode", [0, 1, 2, 3])
def test_bit_exact_parity_spi_all_modes(mode):
    bundle = P.build_spi(mode=mode, bits=8, clk_div=1)
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    clk_idle = "L1_0" if cpol == 0 else "L1_1"
    clk_act = "L1_1" if cpol == 0 else "L1_0"

    if cpha == 0:
        src = f"""
            ss=L3_0
        word_loop:
            rpt 2, 8 tx=PULL
            tx=TSR ss={clk_idle}
            rx=SAMP_L2 ss={clk_act}
            jflag TX_NEMPTY word_loop rx=PUSH ss={clk_idle}
            halt ss=L3_1
        """
    else:
        src = f"""
            ss=L3_0
        word_loop:
            rpt 2, 8 tx=PULL
            tx=TSR ss={clk_act}
            rx=SAMP_L2 ss={clk_idle}
            jflag TX_NEMPTY word_loop rx=PUSH
            halt ss=L3_1
        """
    prog = assemble(src)
    assert prog.words == bundle.threads[0].words32


def test_bit_exact_parity_ws2812b():
    bundle = NP.build_ws2812b(din_pin=0, reset_us=55.2)
    rst_iters = max(126, int(round(55.2 / 0.4)) - 1)
    prog = assemble(
        """
            pull_wait tx=C0
        bit_loop:
            tx=C1 [7]
            tx=TSR [7]
            tx=C0 [7]
            jflag TSR_HAS bit_loop tx=C0 dly=0
            set_x RST_CNT tx=C0 [7]
        rst_latch:
            jnz_x rst_latch tx=C0 [7]
            halt tx=C0
        """,
        consts={"RST_CNT": rst_iters - 1},
    )
    assert prog.words == bundle.threads[0].words32


def test_bit_exact_parity_i2c_controller():
    bundle = P.build_i2c_controller(div=9)
    prog = assemble("""
        tx=C0
        ss=L1_0
    byte_loop:
        rpt 4, 8 tx=PULL
        tx=TSR ss=L1_0
        ss=L1_1
        wait PIN_1 1
        ss=L1_0
        tx=C1 ss=L1_0
        ss=L1_1
        wait PIN_1 1
        jpin 0 1 nack_stop rx=SAMP_L0
        jflag TX_NEMPTY byte_loop rx=PUSH ss=L1_0
        jmp do_stop
    nack_stop:
        rx=PUSH ss=L1_0
    do_stop:
        tx=C0 ss=L1_0
        ss=L1_1
        wait PIN_1 1
        tx=C1
        halt
    """)
    assert prog.words == bundle.threads[0].words32


@pytest.mark.parametrize(
    "bad_src,kw,match",
    [
        ("", {}, "empty program"),
        ("   ; only comments\n# and hashes\n", {}, "empty program"),
        ("nop", {"origin": -1}, "origin"),
        ("nop", {"origin": 128}, "origin"),
        ("nop\n" * 129, {}, "exceeding"),
        ("nop\n" * 10, {"origin": 120}, "exceeding"),
        ("dup:\nnop\ndup:\nhalt", {}, "duplicate label"),
        ("jmp nowhere", {}, "undefined label"),
        ("bogus_op", {}, "unknown opcode"),
        ("nop foo=1", {}, "unknown slot"),
        ("tx=C0 tx=C1", {}, "duplicate slot"),
        ("nop dly=1 [2]", {}, "duplicate delay"),
        ("tx=NOT_A_TX_OP", {}, "unknown tx"),
        ("nop dly=8", {}, "out of range"),
        ("rpt 0, 8", {}, "out of range"),
        ("rpt 9, 8", {}, "out of range"),
        ("rpt 1, 128", {}, "out of range"),
        ("set_x 1024", {}, "out of range"),
        ("set_y -1", {}, "out of range"),
        ("jpin 4 0 0", {}, "out of range"),
        ("jpin 0 2 0", {}, "out of range"),
        ("jpin 0 1", {}, "expects 3 arguments"),
        ("jflag EOF", {}, "expects 2 arguments"),
        ("jmp 0 flow=HALT", {}, "only valid on 'insn'"),
        ("halt 1", {}, "takes no positional"),
        ("irq host=2", {}, "out of range"),
        ("irq 1 host=1", {}, "both positional"),
        ("wait60 2000", {}, "out of range"),
    ],
)
def test_error_handling(bad_src, kw, match):
    with pytest.raises(AsmError, match=match):
        assemble(bad_src, **kw)


def test_strict_csr_window_guard_v02_asm():
    """Guard against CSR addresses in unmapped 0x8200..0x8FFF (outside v0.4.1 0x8000..0x81FF)."""
    import warnings
    from v02_asm import (
        CSR_UNMAPPED_ALIAS_END,
        CSR_UNMAPPED_ALIAS_START,
        CSR_WINDOW_END,
        CSR_WINDOW_START,
        validate_csr_addr,
    )

    assert (CSR_WINDOW_START, CSR_WINDOW_END) == (0x8000, 0x81FF)
    assert (CSR_UNMAPPED_ALIAS_START, CSR_UNMAPPED_ALIAS_END) == (0x8200, 0x8FFF)

    # Valid v0.4.1 CSR window (0x8000..0x81FF) and non-CSR ranges emit zero warnings even with strict_csr=True
    with warnings.catch_warnings(record=True) as rec:
        warnings.simplefilter("always")
        for addr in (0x0000, 0x4000, 0x6000, 0x8000, 0x8081, 0x80F9, 0x80FA, 0x81FF, 0x9000):
            assert validate_csr_addr(addr, strict_csr=True) == addr
        prog_ok = assemble(
            "GOOD_CSR = 0x81FF\n"
            "nop\n",
            consts={"G_ID_ADDR": 0x8081},
            strict_csr=True,
        )
        assert len(prog_ok.words) == 1
    assert rec == []

    # Unmapped mirror addresses (0x8200..0x8FFF): default emits UserWarning, strict_csr=True raises AsmError
    for bad_addr in (0x8200, 0x8281, 0x82FA, 0x8FFF):
        with pytest.warns(UserWarning, match="0x8200..0x8FFF"):
            assert validate_csr_addr(bad_addr, strict_csr=False) == bad_addr
        with pytest.raises(AsmError, match="0x8000..0x81FF"):
            validate_csr_addr(bad_addr, strict_csr=True)

    # Inline constant & consts={} in assemble()
    with pytest.warns(UserWarning, match="0x8281"):
        assemble("BAD_CSR = 0x8281\nnop\n")
    with pytest.raises(AsmError, match="0x8281"):
        assemble("BAD_CSR = 0x8281\nnop\n", strict_csr=True)
    with pytest.warns(UserWarning, match="0x8200"):
        assemble("nop\n", consts={"BAD_EXT": 0x8200})
    with pytest.raises(AsmError, match="0x8200"):
        assemble("nop\n", consts={"BAD_EXT": 0x8200}, strict_csr=True)

    # Programmatic V02Asm.check_csr_addr()
    asm_warn = V02Asm(strict_csr=False)
    with pytest.warns(UserWarning, match="0x82F9"):
        asm_warn.check_csr_addr(0x82F9)
    asm_strict = V02Asm(strict_csr=True)
    assert asm_strict.check_csr_addr(0x80F9) == 0x80F9
    with pytest.raises(AsmError, match="0x82F9"):
        asm_strict.check_csr_addr(0x82F9)


def test_strict_csr_window_guard_byteasm():
    """Byte-Engine assembler warns/errors on CSR in/out/ld/st targeting 0x8200..0x8FFF."""
    import warnings

    repo_root = os.path.dirname(_V02_DIR)
    sw_root = os.path.join(repo_root, "sw")
    if sw_root not in sys.path:
        sys.path.insert(0, sw_root)
    from braavos import byteasm

    # Valid CSR accesses in 0x8000..0x81FF & non-memory 0x88F7 data literal -> zero warnings
    with warnings.catch_warnings(record=True) as rec:
        warnings.simplefilter("always")
        byteasm.assemble(
            """
            in r1, 0x81
            out r1, 0xF9
            li r2, 0x8123
            ld r3, [r2+0]
            st r3, [r2+4]
            li r4, 0x88F7
            cmpi r4, 0xF7
            halt
            """,
            strict_csr=True,
        )
    assert rec == []

    # Direct in/out targeting unmapped CSR mirror 0x8200..0x8FFF
    with pytest.warns(UserWarning, match="0x8281"):
        byteasm.assemble("in r1, 0x8281\nhalt\n")
    with pytest.raises(byteasm.AsmError, match="0x8281"):
        byteasm.assemble("in r1, 0x8281\nhalt\n", strict_csr=True)
    with pytest.warns(UserWarning, match="0x8200"):
        byteasm.assemble("out r1, 0x200\nhalt\n")
    with pytest.raises(byteasm.AsmError, match="0x8200"):
        byteasm.assemble("out r1, 0x200\nhalt\n", strict_csr=True)

    # Indirect ld/st whose base + offset lands in 0x8200..0x8FFF
    bad_ld = "li r1, 0x8281\nld r2, [r1+0]\nhalt\n"
    with pytest.warns(UserWarning, match="0x8281"):
        byteasm.assemble(bad_ld)
    with pytest.raises(byteasm.AsmError, match="0x8281"):
        byteasm.assemble(bad_ld, strict_csr=True)

    bad_st = "li r1, 0x81F0\nst r2, [r1+0x10]\nhalt\n"
    with pytest.warns(UserWarning, match="0x8200"):
        byteasm.assemble(bad_st)
    with pytest.raises(byteasm.AsmError, match="0x8200"):
        byteasm.assemble(bad_st, strict_csr=True)

