"""
BRAAVOS v0.2 VLIW Protocol Compiler — Comprehensive Unit & Negative Verification Suite.

Covers:
  - Lexer / parser & line:col diagnostics
  - All 6 real `.bproto` examples, JSON roundtrip, report generation, `rp2350_loader` compat
  - Pass 2 automatic TDM wheel & divider solver
  - Pass 3 DAG VLIW bundle packer (real slot merging + RAW/WAW/slot/wait/causal-IO hazards)
  - Automatic `repeat` lowering (`FLOW_RPT` vs `X`/`Y` register loops) & long-delay splitting
  - Pass 5 Pin-CLC LUT4 truth-table synthesis (arbitrary 4-var boolean exprs + chaining)
    and Wildcard TCAM Reflex compilation
  - Negative compile-time static verification (timing overruns, open-drain drive-high
    violations, >128-word code SRAM overflow, >4 LUT vars, >4 CLCs, >6 TCAM rules,
    >4 threads, >4 lanes, register exhaustion, crossbar conflicts, parse/semantic errors)
"""

from __future__ import annotations

import os
import sys

import pytest

_COMP_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMP_DIR)
_REPO_ROOT = os.path.dirname(_V02_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_EX_DIR = os.path.join(_COMP_DIR, "examples")
for _p in (_REPO_ROOT, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    TimingError,
    build_dep_graph,
    compile_file,
    compile_protocol,
    pack_block_dag,
    parse_bproto,
)
from v02.compiler.ir import MicroOp  # noqa: E402


# =============================================================================
# 1. Lexer, Parser & Diagnostics
# =============================================================================
def test_parse_comments_units_and_quantities():
    src = """
    // Line comment
    # Hash comment
    /* Block
       comment */
    protocol TEST_SYNTAX {
        clock 60 MHz;
        bitrate 1.5 Mbps;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] input;
        }
        thread t0 [mode=tx, bits=8, order=lsb, autopull] {
            drive a=1;
            delay 100 ns;
            halt;
        }
    }
    """
    ast = parse_bproto(src, filename="syntax.bproto")
    assert ast.name == "TEST_SYNTAX"
    assert ast.clock_hz == pytest.approx(60_000_000.0)
    assert ast.bitrate_hz == pytest.approx(1_500_000.0)
    assert len(ast.pins) == 2
    assert len(ast.threads) == 1


def test_parse_error_reports_line_and_col():
    src = """protocol BAD {
    clock 60 MHz;
    pins { a: uio[0] push_pull; }
    thread t0 {
        bogus_stmt a;
    }
}"""
    with pytest.raises(ParseError) as exc:
        parse_bproto(src, filename="bad.bproto")
    msg = str(exc.value)
    assert "bad.bproto:5:9" in msg
    assert "bogus_stmt" in msg
    assert "^" in msg


def test_unterminated_block_comment_rejected():
    with pytest.raises(ParseError) as exc:
        parse_bproto("protocol X { /* unclosed ")
    assert "unterminated block comment" in str(exc.value)


# =============================================================================
# 2. All 6 Real `.bproto` Examples, JSON Roundtrip & RP2350 Loader Compatibility
# =============================================================================
@pytest.mark.parametrize(
    "fname,exp_wheel,exp_min_packing",
    [
        ("uart_fd.bproto", [0, 1, 2, 3], 0.75),
        ("spi_mode0.bproto", [0, 1, 2, 3], 1.50),
        ("eth_10baset_fd.bproto", [0, 1, 2], 1.70),
        ("ws2812b.bproto", [0, 1, 2], 0.85),
        ("arm_swd.bproto", [0, 1, 2, 3], 1.50),
        ("i2c_tcam_clc.bproto", [0, 1, 2, 3], 1.30),
    ],
)
def test_all_six_examples_compile_json_and_rp2350_load(fname, exp_wheel, exp_min_packing):
    path = os.path.join(_EX_DIR, fname)
    compiled = compile_file(path)
    assert compiled.wheel == exp_wheel
    assert compiled.packing_ratio >= exp_min_packing
    assert compiled.total_vliw_insns > 0

    # Verify report generation produces clean output
    report = compiled.format_report()
    assert compiled.name in report
    assert "TDM Wheel" in report

    # Verify JSON roundtrip preserves every instruction word and CSR
    jtxt = compiled.to_json()
    reloaded = CompiledProtocol.from_json(jtxt)
    assert reloaded.name == compiled.name
    assert reloaded.wheel == compiled.wheel
    assert reloaded.pinsel == compiled.pinsel
    assert reloaded.clcs == compiled.clcs
    assert reloaded.tcam_rules == compiled.tcam_rules
    assert reloaded.tcam_ctrl == compiled.tcam_ctrl
    assert reloaded.crcs == compiled.crcs
    for tid, tb in compiled.threads.items():
        rtb = reloaded.threads[tid]
        assert rtb.words32 == tb.words32
        assert rtb.div == tb.div
        assert rtb.shift == tb.shift
        assert rtb.lanecfg == tb.lanecfg
        assert rtb.lanein0 == tb.lanein0
        assert rtb.lanein1 == tb.lanein1
        assert rtb.trap_pc == tb.trap_pc

    # Verify direct compatibility with v02/sw/rp2350_loader.py!
    loader = L.BraavosV02Loader()
    loader.load_protocol(compiled, start=True)
    assert len(loader.spi.transactions) >= 5


def test_uart_bitrate_override_exact_matched_divs():
    path = os.path.join(_EX_DIR, "uart_fd.bproto")
    c115 = compile_file(path, bitrate_override=115200)
    assert c115.threads[0].div == 129
    assert c115.threads[1].div == 12
    assert c115.threads[0].step_clks == 10 * c115.threads[1].step_clks

    c1500 = compile_file(path, bitrate_override=1_500_000)
    assert c1500.threads[0].div == 9
    assert c1500.threads[1].div == 0
    assert c1500.timing_reports[0].error_ns == pytest.approx(0.0)
    assert c1500.timing_reports[1].error_ns == pytest.approx(0.0)


# =============================================================================
# 3. Pass 3: DAG VLIW Bundle Packer (Real Slot Merging + Hazard Blocking)
# =============================================================================
def test_dag_packs_four_independent_slots_into_one_bundle():
    ops = [
        MicroOp(uid=0, slot="TX", op="TX_PULL", reads=frozenset({"TX_FIFO"}), writes=frozenset({"TSR", "TX_FIFO"})),
        MicroOp(uid=1, slot="OE", op="OE_L0_DRV", writes=frozenset({"PIN_OE:0"}), is_pin_out=True),
        MicroOp(uid=2, slot="SS", op="SS_L1_0", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
        MicroOp(uid=3, slot="CRC", op="CRC_INIT", writes=frozenset({"CRC"})),
        MicroOp(uid=4, slot="FLOW", op="FLOW_IRQ", imm=1, writes=frozenset({"IRQ"}), is_barrier=True),
    ]
    bundles, _dag = pack_block_dag(ops)
    assert len(bundles) == 1
    b = bundles[0]
    assert b.tx == "TX_PULL"
    assert b.oe == "OE_L0_DRV"
    assert b.ss == "SS_L1_0"
    assert b.crc == "CRC_INIT"
    assert b.flow == "FLOW_IRQ"


def test_dag_blocks_slot_and_waw_and_raw_hazards():
    # RAW hazard: TX_PULL writes TSR -> TX_TSR reads TSR (also slot conflict on TX)
    ops_raw = [
        MicroOp(uid=0, slot="TX", op="TX_PULL", writes=frozenset({"TSR"})),
        MicroOp(uid=1, slot="TX", op="TX_TSR", reads=frozenset({"TSR"}), writes=frozenset({"TSR", "PIN_OUT:0"}), is_pin_out=True),
    ]
    bundles, dag = pack_block_dag(ops_raw)
    assert len(bundles) == 2
    assert any(e.latency == 1 for e in dag.edges)

    # RAW hazard across RX ops: RX_SAMP_L0 -> RX_PUSH
    ops_rx = [
        MicroOp(uid=0, slot="RX", op="RX_SAMP_L0", reads=frozenset({"PIN_IN:0", "RSR"}), writes=frozenset({"RSR"}), is_pin_in=True),
        MicroOp(uid=1, slot="RX", op="RX_PUSH", reads=frozenset({"RSR"}), writes=frozenset({"RSR", "RX_FIFO"})),
    ]
    b_rx, _ = pack_block_dag(ops_rx)
    assert len(b_rx) == 2

    # WAW on SS slot: SS_L1_0 -> SS_L1_1
    ops_waw = [
        MicroOp(uid=0, slot="SS", op="SS_L1_0", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
        MicroOp(uid=1, slot="SS", op="SS_L1_1", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
    ]
    b_waw, _ = pack_block_dag(ops_waw)
    assert len(b_waw) == 2


def test_dag_comb_forwarding_packs_rx_diff_crc_and_jflag_eof():
    ops = [
        MicroOp(uid=0, slot="RX", op="RX_SAMP_DIFF", reads=frozenset({"PIN_IN:2", "PIN_IN:3", "RSR"}), writes=frozenset({"RSR", "FLAG_EOF"}), is_pin_in=True),
        MicroOp(uid=1, slot="CRC", op="CRC_RX", reads=frozenset({"RSR"}), writes=frozenset({"CRC"}), pin_same_cycle_with=0),
        MicroOp(uid=2, slot="FLOW", op="FLOW_JFLAG", imm="done", imm_hi=D.JF_EOF, reads=frozenset({"FLAG_EOF"}), is_branch=True),
    ]
    bundles, _ = pack_block_dag(ops)
    assert len(bundles) == 1
    assert bundles[0].rx == "RX_SAMP_DIFF"
    assert bundles[0].crc == "CRC_RX"
    assert bundles[0].flow == "FLOW_JFLAG"


def test_dag_prevents_io_before_wait_deadlock():
    # RTL suppresses ex_commit while FLOW_WAIT stalls -> SS_L1_1 MUST commit BEFORE wait_high scl!
    ops = [
        MicroOp(uid=0, slot="SS", op="SS_L1_1", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
        MicroOp(uid=1, slot="FLOW", op="FLOW_WAIT", imm=1, imm_hi=D.WM_PIN_1, reads=frozenset({"PIN_IN:1"}), is_pin_in=True, is_barrier=True),
    ]
    bundles, dag = pack_block_dag(ops)
    assert len(bundles) == 2
    assert any(e.reason == "io_before_wait" and e.latency == 1 for e in dag.edges)


def test_dag_enforces_pin_causal_io_order():
    # SPI Mode 0 bit body: drive sclk=0; shift_out mosi; drive sclk=1; shift_in miso;
    # MUST pack into [{sclk=0, shift_out mosi}, {sclk=1, shift_in miso}] — never hoisting shift_in to cycle 0!
    ops = [
        MicroOp(uid=0, slot="SS", op="SS_L1_0", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
        MicroOp(uid=1, slot="TX", op="TX_TSR", reads=frozenset({"TSR"}), writes=frozenset({"TSR", "PIN_OUT:0"}), is_pin_out=True),
        MicroOp(uid=2, slot="SS", op="SS_L1_1", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
        MicroOp(uid=3, slot="RX", op="RX_SAMP_L2", reads=frozenset({"PIN_IN:2", "RSR"}), writes=frozenset({"RSR"}), is_pin_in=True),
    ]
    bundles, _ = pack_block_dag(ops)
    assert len(bundles) == 2
    assert bundles[0].ss == "SS_L1_0" and bundles[0].tx == "TX_TSR" and bundles[0].rx == "RX_NOP"
    assert bundles[1].ss == "SS_L1_1" and bundles[1].rx == "RX_SAMP_L2"


# =============================================================================
# 4. Automatic Repeat Lowering (`RPT` vs `X`/`Y`) & Delay Expansion
# =============================================================================
def test_repeat_auto_selects_rpt_vs_xy_counter():
    src = """
    protocol RPT_MODES {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; }
        thread t0 {
            // Short branch-free -> hardware RPT
            repeat 8 { drive p=1; drive p=0; }
            // Large count (>127) -> automatic Y counter loop
            repeat 200 { drive p=1; drive p=0; }
            // Nested repeat -> outer Y loop, inner hardware RPT!
            repeat 4 {
                repeat 5 { drive p=1; drive p=0; }
            }
            halt;
        }
    }
    """
    c = compile_protocol(src)
    t = c.threads[0]
    assert t.rpt_loops_used == 2
    assert t.reg_loops_used == 2
    assert any("rpt 2, 8" in line for line in t.disassembly)
    assert any("set_y 199" in line for line in t.disassembly)
    assert any("rpt 2, 5" in line for line in t.disassembly)


def test_long_delay_splits_cleanly_with_zero_error():
    src = """
    protocol LONG_DLY {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; }
        thread t0 {
            pulse p=1 for 4000 ns;
            delay 12000 ns;
            drive p=0;
            halt;
        }
    }
    """
    c = compile_protocol(src)
    assert c.threads[0].insn_count < 16
    assert any("jnz_x" in line for line in c.threads[0].disassembly)


# =============================================================================
# 5. Pass 5: Pin-CLC LUT4 Truth-Table & Wildcard TCAM Synthesis
# =============================================================================
def test_lut4_arbitrary_boolean_truth_table_and_chain():
    src = """
    protocol LUT_TEST {
        clock 60 MHz;
        pins {
            a: uio[0] input;
            b: uio[1] input;
            c: uio[2] input;
            d: uio[3] input;
            outp: uio[4] push_pull init=0;
        }
        trigger xor_and = (a ^ b) & (c | !d) sustain 3 edge;
        trigger chained = xor_and & a sustain 1;
        thread t0 { wait_trigger chained; drive outp=1; halt; }
    }
    """
    comp = compile_protocol(src)
    assert len(comp.clcs) == 2
    idx0, lut0, in0, cfg0 = comp.clcs[0]
    assert idx0 == 0
    # Verify every single minterm 0..15 of (a ^ b) & (c | !d)
    exp_lut0 = 0
    for m in range(16):
        a, b, c, d = (m >> 0) & 1, (m >> 1) & 1, (m >> 2) & 1, (m >> 3) & 1
        if (a ^ b) & (c | (1 ^ d)):
            exp_lut0 |= 1 << m
    assert lut0 == exp_lut0
    assert in0 == ((3 << 12) | (2 << 8) | (1 << 4) | 0)
    assert cfg0 == (1 | (3 << 1) | (1 << 8))

    # Verify CLC1 chains CLC0 via CLC_CHAIN0 (14)
    idx1, lut1, in1, _cfg1 = comp.clcs[1]
    assert idx1 == 1
    assert (in1 & 0xF) == D.CLC_CHAIN0
    assert ((in1 >> 4) & 0xF) == D.CLC_UIO0
    # lut1 = b0 & b1 -> true when bits 0 and 1 are both 1 (m in {3, 7, 11, 15})
    assert lut1 == 0x8888


def test_tcam_reflex_synthesis_with_trap_and_tristate():
    src = """
    protocol TCAM_ARB {
        clock 60 MHz;
        pins {
            tx:  uio[0] open_drain;
            rx:  uio[1] input;
            win: uio[2] push_pull init=0;
        }
        reflex arb_kill on (win=1, tx=1, rx=0) state 0 -> tristate tx hold next_state 1 trap can_tx capture_ts;
        thread can_tx [on_trap=arb_lost] {
            drive win=1;
            drive tx=0;
            halt;
            trap arb_lost { drive win=0; irq host; halt; }
        }
    }
    """
    comp = compile_protocol(src)
    assert len(comp.tcam_rules) == 1
    rule, val, mask, act = comp.tcam_rules[0]
    assert rule == 0
    assert val == ((0 << 12) | (1 << 2) | (1 << 0) | (0 << 1))
    assert mask == ((3 << 12) | (1 << 2) | (1 << 0) | (1 << 1))
    exp_act = D.pack_tcam_act(
        pin=0, drv_en=1, out_val=0, oe_val=0, hold=1,
        next_state=1, upd_state=1, trap_en=1, trap_tid=0, cap_ts=1, en=1,
    )
    assert act == exp_act
    assert comp.tcam_ctrl == 0x0009


# =============================================================================
# 6. Negative Compile-Time Static Verification Tests
# =============================================================================
def test_rejects_at_rate_cycle_budget_overrun_high_speed():
    # Two threads -> smallest feasible zero-bubble wheel is [0,1,2] (d=3 clks/slot).
    # 3 sequential writes to same pin take 3*3 = 9 clks > 6 clks (10 Mbps budget)!
    src = """
    protocol TOO_SLOW {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
        }
        thread t0 {
            loop {
                at_rate 10 Mbps {
                    drive a=1;
                    drive a=0;
                    drive a=1;
                }
            }
        }
        thread t1 { loop { drive b=1; drive b=0; } }
    }
    """
    with pytest.raises(TimingError) as exc:
        compile_protocol(src)
    msg = str(exc.value)
    assert "overshoot" in msg
    assert "cycles" in msg and "ns" in msg


def test_rejects_at_rate_pulse_sum_overrun():
    # Pulses sum to 1400 ns (84 clks), exceeding `at_rate 1250 ns` (75 clks)!
    src = """
    protocol PULSE_OVERRUN {
        clock 60 MHz;
        bit_time 1250 ns;
        pins { din: uio[0] push_pull init=0; }
        thread t0 {
            at_rate 1250 ns {
                pulse din=1 for 500 ns;
                pulse din=0 for 900 ns;
            }
            halt;
        }
    }
    """
    with pytest.raises(TimingError) as exc:
        compile_protocol(src)
    assert "overshoot" in str(exc.value)


def test_rejects_open_drain_drive_high_violation():
    src = """
    protocol BAD_OD {
        clock 60 MHz;
        pins { sda: uio[0] open_drain; }
        thread t0 {
            drive sda=1;
            halt;
        }
    }
    """
    with pytest.raises(PinSafetyError) as exc:
        compile_protocol(src)
    assert "open-drain safety violation" in str(exc.value)
    assert "release sda" in str(exc.value)


def test_rejects_open_drain_pulse_high_and_reflex_high():
    src_pulse = """
    protocol BAD_OD_PULSE {
        clock 60 MHz;
        pins { sda: uio[0] open_drain; }
        thread t0 { pulse sda=1 for 100 ns; halt; }
    }
    """
    with pytest.raises(PinSafetyError):
        compile_protocol(src_pulse)

    src_reflex = """
    protocol BAD_OD_REFLEX {
        clock 60 MHz;
        pins { sda: uio[0] open_drain; scl: uio[1] input; }
        reflex bad on (scl=0) -> drive sda=1 hold;
        thread t0 { halt; }
    }
    """
    with pytest.raises(PinSafetyError):
        compile_protocol(src_reflex)


def test_rejects_driving_input_pin():
    src = """
    protocol BAD_INPUT {
        clock 60 MHz;
        pins { rx: uio[1] input; }
        thread t0 { drive rx=1; halt; }
    }
    """
    with pytest.raises(PinSafetyError) as exc:
        compile_protocol(src)
    assert "input-only" in str(exc.value)


def test_rejects_128_word_code_sram_overflow():
    # Emit 130 alternating writes to same pin (cannot pack -> 130+ bundles > 128)
    body = "\n".join(f"drive p={i & 1};" for i in range(132))
    src = f"""
    protocol HUGE_PROG {{
        clock 60 MHz;
        pins {{ p: uio[0] push_pull init=0; }}
        thread t0 {{
            {body}
            halt;
        }}
    }}
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src)
    assert "128-word" in str(exc.value)


def test_rejects_more_than_4_lut4_variables():
    src = """
    protocol TOO_MANY_VARS {
        clock 60 MHz;
        pins {
            p0: uio[0] input; p1: uio[1] input; p2: uio[2] input;
            p3: uio[3] input; p4: uio[4] input;
        }
        trigger big = p0 & p1 & p2 & p3 & p4;
        thread t0 { halt; }
    }
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src)
    assert "4-input Pin-CLC LUT4" in str(exc.value)


def test_rejects_more_than_4_clcs():
    src = """
    protocol TOO_MANY_CLCS {
        clock 60 MHz;
        pins { p0: uio[0] input; }
        trigger c0 = p0;
        trigger c1 = !p0;
        trigger c2 = p0 & prev(p0);
        trigger c3 = !p0 & prev(p0);
        trigger c4 = p0 | prev(p0);
        thread t0 { halt; }
    }
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src)
    assert "4 Pin-CLCs" in str(exc.value)


def test_rejects_more_than_6_tcam_rules():
    rules = "\n".join(f"reflex r{i} on (p0=0) -> next_state {i & 3};" for i in range(7))
    src = f"""
    protocol TOO_MANY_TCAM {{
        clock 60 MHz;
        pins {{ p0: uio[0] input; }}
        {rules}
        thread t0 {{ halt; }}
    }}
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src)
    assert "6 TCAM rules" in str(exc.value)


def test_rejects_more_than_4_threads_and_crossbar_conflicts():
    threads = "\n".join(f"thread t{i} {{ halt; }}" for i in range(5))
    with pytest.raises(ResourceError) as exc:
        compile_protocol(f"protocol P5 {{ clock 60 MHz; {threads} }}")
    assert "4 threads" in str(exc.value)

    src_xbar = """
    protocol XBAR_CONFLICT {
        clock 60 MHz;
        pins { p0: uio[0] push_pull init=0; }
        thread t0 { drive p0=1; halt; }
        thread t1 { drive p0=0; halt; }
    }
    """
    with pytest.raises(ResourceError) as exc2:
        compile_protocol(src_xbar)
    assert "crossbar conflict" in str(exc2.value)


def test_rejects_prev_on_uio6_and_register_exhaustion():
    src_prev = """
    protocol BAD_PREV {
        clock 60 MHz;
        pins { p6: uio[6] input; }
        trigger t = prev(p6);
        thread t0 { halt; }
    }
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src_prev)
    assert "prev_uio" in str(exc.value)

    # Triple-nested non-RPT loops (count=200 > 127 forces counter registers on all 3 levels -> exceeds X & Y!)
    src_reg = """
    protocol REG_EXHAUST {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; }
        thread t0 {
            repeat 200 {
                repeat 200 {
                    repeat 200 { drive p=1; drive p=0; }
                }
            }
            halt;
        }
    }
    """
    with pytest.raises(ResourceError) as exc2:
        compile_protocol(src_reg)
    assert "counter registers" in str(exc2.value)


def test_rejects_semantic_errors():
    with pytest.raises(SemanticError):
        compile_protocol("protocol S1 { clock 60 MHz; thread t0 { drive ghost=0; halt; } }")

    with pytest.raises(SemanticError):
        compile_protocol("protocol S2 { clock 60 MHz; thread t0 { break; halt; } }")

    with pytest.raises(SemanticError):
        compile_protocol("protocol S3 { clock 60 MHz; thread t0 [on_trap=missing_lbl] { halt; } }")


# =============================================================================
# 7. Wave 6B Differential Fuzzing Regression Tests (W6B-01 .. W6B-06)
# =============================================================================
def test_regression_w6b_01_peephole_does_not_merge_branch_into_rpt_body():
    """W6B-01: trailing halt/branch after `repeat` must not merge into the FLOW_RPT body."""
    src = """
    protocol RPT_HALT {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; }
        thread t0 {
            repeat 5 { drive p=1; drive p=0; }
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    assert any("rpt 2, 5" in ln for ln in dis)
    # The 2 bundles following `rpt 2, 5` must NOT contain `halt`
    rpt_idx = next(i for i, ln in enumerate(dis) if "rpt 2, 5" in ln)
    assert "halt" not in dis[rpt_idx + 1]
    assert "halt" not in dis[rpt_idx + 2]
    assert "halt" in dis[rpt_idx + 3]


def test_regression_w6b_02_peephole_blocks_pull_tx_empty_raw_hazard():
    """W6B-02: `pull; if tx_empty` must keep TX_PULL and FLOW_JFLAG TX_NEMPTY in separate cycles."""
    src = """
    protocol PULL_TX_EMPTY {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; tag: uio[1] push_pull init=0; }
        thread t0 [mode=tx, bits=8] {
            pull;
            if tx_empty { drive tag=1; } else { drive tag=0; }
            shift_out tx;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    for ln in comp.threads[0].disassembly:
        assert not ("tx=PULL" in ln and ("TX_EMPTY" in ln or "TX_NEMPTY" in ln)), (
            f"illegal RAW:TX_FIFO merge in bundle: {ln}"
        )


def test_regression_w6b_03_same_lane_tx_oe_ordering_no_hoist_or_collapse():
    """W6B-03: `drive a=1; tristate a;` must not hoist or collapse OE_L0_HIZ into the drive cycle."""
    src = """
    protocol TX_OE_ORDER {
        clock 60 MHz;
        pins { a: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8] {
            pull;
            shift_out a;
            drive a=1;
            tristate a;
            drive a=0;
            enable_oe a;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    hiz_idx = next(i for i, ln in enumerate(dis) if "oe=L0_HIZ" in ln)
    c1_idx = next(i for i, ln in enumerate(dis) if "tx=C1" in ln)
    drv_idx = next(i for i, ln in enumerate(dis) if "oe=L0_DRV" in ln)
    assert hiz_idx > c1_idx, f"tristate hoisted or collapsed onto drive a=1: {dis}"
    assert drv_idx > hiz_idx, f"enable_oe reordered ahead of tristate: {dis}"


def test_regression_w6b_04_arb_check_binds_pin_to_lane_0():
    """W6B-04: `arb_check <pin>` must bind `<pin>` to hardware Lane 0 (used by RX_ARB_CHK)."""
    src = """
    protocol ARB_LANE0 {
        clock 60 MHz;
        pins { bus: uio[0] open_drain; stat: uio[1] push_pull init=0; }
        thread t0 {
            release bus;
            arb_check bus;
            if arb_lost { drive stat=1; }
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    assert comp.threads[0].lane_map[0] == "bus"


def test_regression_w6b_05_timed_pulse_absorbs_trailing_jflag_with_zero_skew():
    """W6B-05: `do { at_rate 1200 ns { pulse 400; shift_out 400; pulse 400; } } while tsr_has;` fits in 72 clks."""
    src = """
    protocol TIMED_ABSORB {
        clock 60 MHz;
        bit_time 1200 ns;
        pins { din: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, autopull] {
            pull;
            do {
                at_rate 1200 ns {
                    pulse din=1 for 400 ns;
                    shift_out din for 400 ns;
                    pulse din=0 for 400 ns;
                }
            } while tsr_has;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    assert len(comp.timing_reports) == 1
    assert comp.timing_reports[0].achieved_cycles == 72
    assert comp.timing_reports[0].error_ns == pytest.approx(0.0)


def test_regression_w6b_06_back_to_back_repeats_do_not_corrupt_rpt_body():
    """W6B-06: consecutive `repeat` loops and `repeat; delay` must not overwrite prior FLOW_RPT body."""
    src = """
    protocol TWO_RPTS {
        clock 60 MHz;
        pins { a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }
        thread t0 {
            repeat 4 { drive a=1; drive a=0; }
            repeat 5 { drive b=1; drive b=0; }
            delay 2 slots;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    r1_idx = next(i for i, ln in enumerate(dis) if "rpt 2, 4" in ln)
    r2_idx = next(i for i, ln in enumerate(dis) if "rpt 2, 5" in ln)
    # Second RPT must start strictly AFTER the 2-bundle body of the first RPT!
    assert r2_idx >= r1_idx + 3, f"second FLOW_RPT overwrote first RPT body: {dis}"
    # Delay after second RPT must not fold into the second RPT body
    assert "dly=" not in dis[r2_idx + 1] and "dly=" not in dis[r2_idx + 2], (
        f"post-loop delay folded into RPT body: {dis}"
    )


# =============================================================================
# 8. Wave 7B Dual-Bound d_max Theorem & Compiler Edge Fixes (L2, L6, L8, L9)
# =============================================================================
def test_wheel_gap_stats_circular_wrap_around():
    """Verify circular wheel-gap statistics `(d_min, d_max, gaps)` including wrap-around."""
    from v02.compiler.scheduler import wheel_gap_stats as sched_wgs
    from v02.compiler.timing_verifier import wheel_gap_stats as verif_wgs, worst_slots_cycles

    assert sched_wgs is verif_wgs
    # Equal-share 8-slot counterexample wheels
    assert sched_wgs([0, 1, 2, 3, 0, 1, 2, 3], 0) == (4, 4, [4, 4])
    assert sched_wgs([0, 1, 2, 0, 3, 1, 2, 3], 0) == (3, 5, [3, 5])
    # Wrap-around gap where last occurrence is near end of wheel
    assert sched_wgs([1, 2, 0, 3, 1, 2, 3, 0], 0) == (3, 5, [5, 3])
    # Single-occurrence, Turbo, and asymmetric wheels
    assert sched_wgs([0, 1, 2, 3], 2) == (4, 4, [4])
    assert sched_wgs([0, 0, 0, 0], 0) == (1, 1, [1, 1, 1, 1])
    assert sched_wgs([0, 1, 0, 2], 0) == (2, 2, [2, 2])
    assert sched_wgs([0, 1, 0, 2], 1) == (4, 4, [4])
    # Circular k-slot worst-case spans
    assert worst_slots_cycles([4, 4], 1) == 4
    assert worst_slots_cycles([3, 5], 1) == 5
    assert worst_slots_cycles([3, 5], 2) == 8
    assert worst_slots_cycles([3, 5], 3) == 13

    with pytest.raises(ValueError):
        sched_wgs([], 0)
    with pytest.raises(ValueError):
        sched_wgs([0, 1, 2], 3)


def test_d_max_dual_bound_passes_uniform_and_rejects_jittered_equal_share_wheel():
    """Wheel A [0,1,2,3,0,1,2,3] passes a 4-clock edge deadline; Wheel B [0,1,2,0,3,1,2,3] fails d_max = 5 > 4."""
    src_4clk = """
    protocol EDGE_4CLK {
        clock 60 MHz;
        pins {
            tx: uio[0] push_pull init=0;
            b1: uio[1] push_pull init=0;
            b2: uio[2] push_pull init=0;
            b3: uio[3] push_pull init=0;
        }
        thread t0 [mode=tx, bits=8, order=msb, autopull] {
            pull;
            repeat 8 {
                at_rate 15 MHz {
                    shift_out tx;
                }
            }
            halt;
        }
        thread t1 { loop { drive b1=1; drive b1=0; } }
        thread t2 { loop { drive b2=1; drive b2=0; } }
        thread t3 { loop { drive b3=1; drive b3=0; } }
    }
    """
    # Wheel A: thread 0 share = 2/8, gaps = [4, 4], d_min = 4, d_max = 4 -> PASS
    comp_a = compile_protocol(src_4clk, wheel_override=[0, 1, 2, 3, 0, 1, 2, 3])
    assert len(comp_a.timing_reports) == 1
    rep_a = comp_a.timing_reports[0]
    assert rep_a.d_min == 4
    assert rep_a.d_max == 4
    assert rep_a.wheel_jitter_ns == pytest.approx(0.0)
    assert rep_a.worst_case_cycles == 4

    # Wheel B: exact same share = 2/8 and d_min = 3, but gaps = [3, 5], d_max = 5 > 4 -> TimingError
    with pytest.raises(TimingError) as exc:
        compile_protocol(src_4clk, wheel_override=[0, 1, 2, 0, 3, 1, 2, 3])
    msg = str(exc.value)
    assert "d_max = 5 > 4" in msg
    assert "J_wheel" in msg


def test_d_max_jittered_wheel_passes_5clk_deadline_and_reports_jitter():
    """Wheel B [0,1,2,0,3,1,2,3] (d_min=3, d_max=5) satisfies a 5-clock (12 MHz) edge deadline."""
    src_5clk = """
    protocol EDGE_5CLK {
        clock 60 MHz;
        pins {
            tx: uio[0] push_pull init=0;
            b1: uio[1] push_pull init=0;
            b2: uio[2] push_pull init=0;
            b3: uio[3] push_pull init=0;
        }
        thread t0 [mode=tx, bits=8, order=msb, autopull] {
            pull;
            repeat 8 {
                at_rate 12 MHz {
                    shift_out tx;
                }
            }
            halt;
        }
        thread t1 { loop { drive b1=1; drive b1=0; } }
        thread t2 { loop { drive b2=1; drive b2=0; } }
        thread t3 { loop { drive b3=1; drive b3=0; } }
    }
    """
    comp_b = compile_protocol(src_5clk, wheel_override=[0, 1, 2, 0, 3, 1, 2, 3])
    rep = comp_b.timing_reports[0]
    assert rep.d_min == 3
    assert rep.d_max == 5
    assert rep.worst_case_cycles == 5
    assert rep.wheel_jitter_ns == pytest.approx(2.0 * (1e9 / 60e6), rel=1e-4)


def test_l9_single_pin_manchester_reserves_lane_1_from_secondary_outputs():
    """L9: single-pin shift_out_manchester reserves Lane 1 so secondary output pins are not clobbered."""
    src = """
    protocol MANCH_L9 {
        clock 60 MHz;
        bitrate 2 Mbps;
        pins {
            tx:   uio[0] push_pull init=0;
            done: uo[0]  push_pull init=0;
        }
        thread t0 [mode=tx, bits=8, order=msb, autopull] {
            pull;
            do {
                at_rate bitrate {
                    shift_out_manchester tx;
                }
            } while tsr_has;
            drive done=1;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    lmap = comp.threads[0].lane_map
    assert lmap[0] == "tx"
    assert 1 not in lmap, f"Lane 1 must stay reserved for TX_DIFF clobber safety, got {lmap}"
    assert "done" in lmap.values()
    done_lane = next(k for k, v in lmap.items() if v == "done")
    assert done_lane in (2, 3)

    # Secondary output requiring OE/toggle/open-drain (lanes 0/1 only) must be rejected cleanly
    src_conflict = """
    protocol MANCH_L9_CONFLICT {
        clock 60 MHz;
        pins {
            tx:  uio[0] push_pull init=0;
            aux: uio[1] open_drain;
        }
        thread t0 [mode=tx, bits=8, order=msb] {
            pull;
            shift_out_manchester tx;
            drive aux=0;
            release aux;
            halt;
        }
    }
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src_conflict)
    assert "lane 1 is reserved by single-pin shift_out_manchester" in str(exc.value)


def test_l6_fast_wheel_div_gt_0_branch_stall_exact_cycles():
    """L6: _bundle_cycles models exact +wheel_d if_killed_by_ex stall for wheel_d < 3 with div > 0."""
    from v02.compiler.scheduler import VliwBundle
    from v02.compiler.timing_verifier import _bundle_cycles

    jmp_b = VliwBundle(flow="FLOW_JMP", imm="L0")
    nop_b = VliwBundle()
    dly_b = VliwBundle(dly=1)

    # d=1 ([0,0,0,0]): div=0 taken branch adds +2; div>0 taken branch or dly!=0 adds +1
    assert _bundle_cycles(jmp_b, wheel_d=1, div=0) == 3
    assert _bundle_cycles(jmp_b, wheel_d=1, div=1) == 3
    assert _bundle_cycles(jmp_b, wheel_d=1, div=5) == 7
    assert _bundle_cycles(nop_b, wheel_d=1, div=5) == 6
    assert _bundle_cycles(dly_b, wheel_d=1, div=2) == 5
    assert _bundle_cycles(jmp_b, wheel_d=1, div=5, branch_taken=False) == 6

    # d=2 ([0,1,0,2]): div=0 taken branch adds +2; div>0 taken branch adds +2
    assert _bundle_cycles(jmp_b, wheel_d=2, div=0) == 4
    assert _bundle_cycles(jmp_b, wheel_d=2, div=1) == 6
    assert _bundle_cycles(jmp_b, wheel_d=2, div=5) == 14
    assert _bundle_cycles(nop_b, wheel_d=2, div=5) == 12
    assert _bundle_cycles(jmp_b, wheel_d=2, div=5, branch_taken=False) == 12

    # d=3, d=4: zero pipeline flush overhead
    assert _bundle_cycles(jmp_b, wheel_d=3, div=0) == 3
    assert _bundle_cycles(jmp_b, wheel_d=3, div=2) == 9
    assert _bundle_cycles(jmp_b, wheel_d=4, div=2) == 12

    # End-to-end verification on wheel_override=[0,1,0,2] with div=1 (sc=4) and 2-bundle loop:
    # 2 bundles * 4 clks + 2 clks if_killed_by_ex taken-branch stall = 10 clks (6 MHz exact)
    src = """
    protocol FAST_DIV_BRANCH {
        clock 60 MHz;
        pins {
            tx: uio[0] push_pull init=0;
            b1: uio[1] push_pull init=0;
            b2: uio[2] push_pull init=0;
        }
        thread t0 [mode=tx, bits=8, order=msb, autopull, div=1] {
            pull;
            do {
                at_rate 6 MHz {
                    shift_out_manchester tx;
                }
            } while tsr_has;
            halt;
        }
        thread t1 { loop { drive b1=1; drive b1=0; } }
        thread t2 { loop { drive b2=1; drive b2=0; } }
    }
    """
    comp = compile_protocol(src, wheel_override=[0, 1, 0, 2])
    assert comp.timing_reports[0].achieved_cycles == 10
    assert comp.timing_reports[0].error_ns == pytest.approx(0.0)

    # Same div=1 loop on [0,1,0,2] cannot meet 7.5 MHz (8 clks) because actual is 10 clks (+25%)
    src_tight = src.replace("at_rate 6 MHz", "at_rate 7.5 MHz")
    with pytest.raises(TimingError) as exc:
        compile_protocol(src_tight, wheel_override=[0, 1, 0, 2])
    assert "requires 10 cycles" in str(exc.value)


def test_l2_cfg_per_path_cycles_inside_at_rate_if_else_diamond():
    """L2: constant-time if/else diamond inside at_rate verifies per-path cycles, not linear sum."""
    src_balanced = """
    protocol NRZI_AT_RATE {
        clock 60 MHz;
        pins {
            aux: uo[0]  push_pull init=0;
            tx:  uio[0] push_pull init=1;
        }
        thread nrzi_tx [mode=tx, bits=8, order=lsb, autopull] {
            pull;
            do {
                at_rate 1 MHz {
                    shift_out aux;
                    delay 1 tick;
                    if pin_low aux {
                        toggle tx;
                    } else {
                        delay 1 tick;
                    }
                }
            } while tsr_has;
            halt;
        }
    }
    """
    comp = compile_protocol(src_balanced)
    assert len(comp.timing_reports) == 1
    rep = comp.timing_reports[0]
    # 5 bundles/bit * 12 clks/bundle = 60 clks (1 MHz exact), both then & else arms equal
    assert rep.achieved_cycles == 60
    assert rep.min_path_cycles == 60
    assert rep.error_ns == pytest.approx(0.0)

    # Unbalanced diamond: then arm = 4 bundles, else arm = 2 bundles, budget = 3 bundles -> rejected
    src_unbalanced = """
    protocol UNBALANCED_IF {
        clock 60 MHz;
        pins {
            sel: uio[0] input;
            out: uio[1] push_pull init=0;
        }
        thread t0 [div=0] {
            at_rate 5 MHz {
                if pin_high sel {
                    drive out=1;
                    drive out=0;
                    drive out=1;
                    drive out=0;
                } else {
                    drive out=0;
                }
            }
            halt;
        }
    }
    """
    # On d=4, div=0: budget 5 MHz = 12 clks (3 slots). Then arm takes jpin(1)+4 drives = 5 slots (20 clks)
    with pytest.raises(TimingError) as exc:
        compile_protocol(src_unbalanced, wheel_override=[0, 1, 2, 3])
    assert "requires 20 cycles" in str(exc.value)


def test_l8_oversample_uses_per_thread_at_rate_without_step_rate():
    """L8: multi-protocol oversampled threads derive dividers from their own at_rate targets."""
    src = """
    protocol DUAL_UART_L8 {
        clock 60 MHz;
        pins {
            tx0: uio[0] push_pull init=1;
            rx0: uio[1] input;
            tx1: uio[2] push_pull init=1;
            rx1: uio[3] input;
        }
        thread uart0_tx [mode=tx, bits=8, order=lsb, autopull] {
            wait_tx;
            pull;
            do {
                drive tx0=0;
                repeat 8 {
                    at_rate 115200 bps {
                        shift_out tx0;
                    }
                }
                drive tx0=1;
            } while tsr_has;
            halt;
        }
        thread uart0_rx [mode=rx, bits=8, order=lsb, autopush, oversample=8] {
            loop {
                wait_low rx0;
                delay 10 ticks;
                repeat 8 {
                    at_rate 115200 bps {
                        shift_in rx0;
                    }
                }
                wait_high rx0;
            }
        }
        thread uart1_tx [mode=tx, bits=8, order=lsb, autopull] {
            wait_tx;
            pull;
            do {
                drive tx1=0;
                repeat 8 {
                    at_rate 375 kbps {
                        shift_out tx1;
                    }
                }
                drive tx1=1;
            } while tsr_has;
            halt;
        }
        thread uart1_rx [mode=rx, bits=8, order=lsb, autopush, oversample=8] {
            loop {
                wait_low rx1;
                delay 10 ticks;
                repeat 8 {
                    at_rate 375 kbps {
                        shift_in rx1;
                    }
                }
                wait_high rx1;
            }
        }
    }
    """
    comp = compile_protocol(src)
    assert comp.wheel == [0, 1, 2, 3]
    # Thread 1 (115200 * 8 = 921.6 kHz -> d=4, div=15 -> 64 clks/tick, 512 clks/bit)
    # Thread 0 (115200 TX) auto-matches Thread 1: 512 / 4 - 1 = 127
    assert comp.threads[1].div == 15
    assert comp.threads[0].div == 127
    # Thread 3 (375k * 8 = 3 MHz -> 20 clks/tick -> d=4, div=4 -> 160 clks/bit exact)
    # Thread 2 (375k TX) auto-matches Thread 3: 160 / 4 - 1 = 39
    assert comp.threads[3].div == 4
    assert comp.threads[2].div == 39
    assert (comp.threads[0].div + 1) == (comp.threads[1].div + 1) * 8
    assert (comp.threads[2].div + 1) == (comp.threads[3].div + 1) * 8


def test_l8_per_thread_at_rate_overrides_protocol_bitrate_for_oversample():
    """L8: explicit per-thread at_rate overrides protocol-level bitrate on oversampled threads."""
    src = """
    protocol MIXED_BITRATE_L8 {
        clock 60 MHz;
        bitrate 115200 bps;
        pins {
            rx_slow: uio[0] input;
            rx_fast: uio[1] input;
        }
        thread slow_rx [mode=rx, bits=8, order=lsb, autopush, oversample=8] {
            loop {
                wait_low rx_slow;
                delay 10 ticks;
                repeat 8 {
                    at_rate bitrate {
                        shift_in rx_slow;
                    }
                }
                wait_high rx_slow;
            }
        }
        thread fast_rx [mode=rx, bits=8, order=lsb, autopush, oversample=8] {
            loop {
                wait_low rx_fast;
                delay 10 ticks;
                repeat 8 {
                    at_rate 500 kbps {
                        shift_in rx_fast;
                    }
                }
                wait_high rx_fast;
            }
        }
    }
    """
    comp = compile_protocol(src)
    # On 2 threads, [0,1,2] (d=3) makes 500 kbps * 8 = 4 MHz (15 clks = 3 * 5 -> div=4) exact
    assert comp.threads[0].div != comp.threads[1].div
    step_fast = comp.threads[1].wheel_period * (comp.threads[1].div + 1)
    assert step_fast * 8 == 120


def test_l2_unbalanced_if_else_reports_distinct_min_and_max_path_cycles():
    """L2: unbalanced if/else within budget passes and records both min_path_cycles and achieved_cycles."""
    src = """
    protocol ASYM_IF_PASS {
        clock 60 MHz;
        pins {
            sel: uio[0] input;
            out: uio[1] push_pull init=0;
        }
        thread t0 [div=0] {
            at_rate 3 MHz {
                if pin_high sel {
                    drive out=1;
                    drive out=0;
                    drive out=1;
                    drive out=0;
                } else {
                    drive out=0;
                }
            }
            halt;
        }
    }
    """
    # Budget 3 MHz = 20 clks on d=4, div=0.
    # Else arm: jpin (4) + drive (4) = 8 clks. Then arm: jpin (4) + 4 drives (16) = 20 clks.
    comp = compile_protocol(src, wheel_override=[0, 1, 2, 3])
    rep = comp.timing_reports[0]
    assert rep.achieved_cycles == 20
    assert rep.min_path_cycles == 8
    assert rep.min_path_cycles < rep.achieved_cycles


def test_regression_w7b_div0_rpt_fallback_pads_inside_loop_after_io():
    """W7B: div=0 repeat at_rate needing >8 padded bundles falls back to X/Y loop with I/O before padding."""
    src = """
    protocol DIV0_LONG_RPT {
        clock 60 MHz;
        pins { io: uio[0] input; }
        thread rx [mode=rx, bits=5, order=lsb, autopush, div=0] {
            repeat 5 {
                at_rate 240 kbps {
                    shift_in io;
                }
            }
            halt;
        }
    }
    """
    # 240 kbps on d=3 (250 clks -> 83 slots > 64 slots = 8*8 -> cannot fit in FLOW_RPT)
    comp = compile_protocol(src, wheel_override=[0, 1, 2])
    dis = comp.threads[0].disassembly
    assert not any("rpt " in ln for ln in dis), f"must not emit unpadded FLOW_RPT: {dis}"
    # shift_in must execute at the HEAD of the loop body (before nop padding and jnz)
    samp_idx = next(i for i, ln in enumerate(dis) if "rx=SAMP_L0" in ln)
    jnz_idx = next(i for i, ln in enumerate(dis) if "jnz_" in ln)
    assert samp_idx < jnz_idx, f"rx=SAMP_L0 must precede padding and loop back-edge: {dis}"
    assert comp.timing_reports[0].achieved_cycles == 249


# =============================================================================
# 9. Compiler v2: Wave 5/7 Peripherals, Arbitrary TDM Wheel Synthesis, Counters & Packing
# =============================================================================
@pytest.mark.parametrize(
    "fname,exp_wheel",
    [
        ("dpll_eth_rx.bproto", [0, 1, 2]),
        ("xbar_dma_bridge.bproto", [0, 1, 2, 3]),
        ("pair_lockstep_rx.bproto", [0, 1, 2]),
        ("asym_4thr_wheel.bproto", [0, 1, 0, 2, 0, 1, 0, 3]),
    ],
)
def test_v2_examples_compile_json_roundtrip_and_loader(fname, exp_wheel):
    path = os.path.join(_EX_DIR, fname)
    comp = compile_file(path)
    assert comp.wheel == exp_wheel
    assert len(comp.csr_writes) > 0

    reloaded = CompiledProtocol.from_json(comp.to_json())
    assert reloaded.wheel == comp.wheel
    assert reloaded.ext_csr_writes == comp.ext_csr_writes
    assert reloaded.csr_writes == comp.csr_writes
    assert reloaded.dplls == comp.dplls
    assert reloaded.xbar_events == comp.xbar_events
    assert reloaded.dmas == comp.dmas
    assert reloaded.glitch_filter == comp.glitch_filter
    assert reloaded.pair_compare == comp.pair_compare
    assert reloaded.auto_fuzzer == comp.auto_fuzzer

    loader = L.BraavosV02Loader()
    loader.load_protocol(comp, start=True)
    assert len(loader.spi.transactions) >= 5
    report = comp.format_report()
    assert comp.name in report


def test_v2_dpll_ext1_ext2_ext3_pair_csr_tables_exact():
    """Verify exact CSR offsets, bitfields, and write ordering for all Wave 5 & Wave 7 silicon blocks."""
    src = """
    protocol FULL_V2_CSRS {
        clock 60 MHz;
        bitrate 1.5 Mbps;

        pins {
            dm:     uio[0] input;
            dp:     uio[1] input;
            victim: uio[2] push_pull init=0;
            trig:   uio[3] input;
        }

        glitch_filter {
            dm: maj3, deglitch(3);
            dp: maj3, deglitch(3);
        }

        trigger trig_rise = trig & !prev(trig) sustain 1;
        reflex  r_hit on (trig=1) state 0 -> next_state 1;

        dpll usb_dpll [unit=0] {
            pin_p = dm;
            pin_n = dp;
            rate = 1.5 Mbps;
            mode = nrz;
            diff = true;
            start = fall;
            kp = 1;
            ki = 2;
            eof_thresh = 6;
            window = 1;
            phase = 0x1234;
        }

        event rx0 -> rx1 action=wake_dma;

        dma rx_buf [ch=1] {
            thread = rx1;
            dir = rx_to_sram;
            sram = la;
            base = 0x100;
            len = 64;
            wrap = true;
            trigger = xbar;
        }

        auto_fuzzer {
            triggers = trig_rise, r_hit;
            match = all;
            pins = victim;
            mode = clk_stretch;
            delay = 10 cycles;
            width = 12 cycles;
            holdoff = 5 cycles;
            max_shots = 3;
            auto_rearm = true;
            stretch_sync = true;
            la_trigger = both;
            arm = true;
        }

        pair_compare {
            enable = true;
            window = 24 cycles;
            threads = (rx0, rx1);
        }

        thread rx0 [mode=rx, bits=8, order=lsb, autopush] {
            wait_dpll usb_dpll;
            shift_in usb_dpll.bit;
            emit_event;
            halt;
        }

        thread rx1 [mode=rx, bits=8, order=lsb, autopush] {
            wait_event;
            wait_dpll 0;
            shift_in dpll0.last;
            drive victim=1;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    ext_map = dict(comp.ext_csr_writes)
    ext_order = [off for off, _ in comp.ext_csr_writes]

    # Ext1 Glitch Filter
    assert ext_map[D.EXT1_THRESH0] == ((2 << 12) | (2 << 9) | (2 << 6) | (3 << 3) | 3)
    assert ext_map[D.EXT1_MAJ3_EN] == 0x0003
    assert ext_map[D.EXT1_DEGL_EN] == 0x0003
    assert ext_map[D.EXT1_BYPASS] == (0x1FFF & ~0x0003)

    # Ext2 Crossbar + DMA CH1 (BASE & LEN before CTRL)
    assert ext_map[D.EXT2_XBAR_ROUTE] == 0x0010
    assert ext_map[D.EXT2_XBAR_CTRL] == (D.EXT2_ACT_WAKE_DMA << (4 + 2))
    assert ext_map[D.EXT2_DMA1_BASE] == 0x0100
    assert ext_map[D.EXT2_DMA1_LEN] == 64
    assert ext_map[D.EXT2_DMA1_CTRL] == (1 | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 6) | (1 << 7))
    assert ext_order.index(D.EXT2_DMA1_BASE) < ext_order.index(D.EXT2_DMA1_CTRL)

    # Ext3 Auto Fuzzer (TRIG_MASK/PIN_MASK/DELAY/WIDTH before CTRL)
    assert ext_map[D.EXT3_TRIG_MASK] == ((1 << 6) | (1 << 0))
    assert ext_map[D.EXT3_PIN_MASK] == ((3 << 8) | (1 << 2))
    assert ext_map[D.EXT3_DELAY] == 10
    assert ext_map[D.EXT3_WIDTH] == ((5 << 8) | 12)
    exp_ext3_ctrl = (
        1 | (1 << 2) | (D.EXT3_FMODE_CLK_STRETCH << 4) | (D.EXT3_LATRIG_BOTH << 7) | (1 << 10) | (1 << 11)
    )
    assert ext_map[D.EXT3_CTRL] == exp_ext3_ctrl
    assert ext_order.index(D.EXT3_WIDTH) < ext_order.index(D.EXT3_CTRL)

    # DPLL0 (STEP/PINS/PHASE before CTRL; step = round(65536 * 1.5e6 / 60e6) = 1638)
    assert ext_map[D.DPLL0_STEP] == 1638
    assert ext_map[D.DPLL0_PINS] == (0 | (1 << 4) | (6 << 8) | (1 << 12))
    assert ext_map[D.DPLL0_PHASE] == 0x1234
    exp_dpll_ctrl = 1 | (0 << 1) | (1 << 2) | (D.DPLL_START_FALL << 3) | (1 << 5) | (1 << 7) | (2 << 8) | (1 << 11)
    assert ext_map[D.DPLL0_CTRL] == exp_dpll_ctrl
    assert ext_order.index(D.DPLL0_STEP) < ext_order.index(D.DPLL0_CTRL)

    # braavos_pair
    assert ext_map[D.PAIR_CTRL] == ((24 << 8) | 1)

    # Fused wait_dpll + shift_in usb_dpll.bit on T0 vs separate wait_dpll + shift_in dpll0.last on T1
    assert any("wait_dpll 0 rx=SAMP_L0" in ln for ln in comp.threads[0].disassembly)
    assert (comp.threads[0].lanein0 & 0x1F) == D.LANE_DPLL0_BIT
    assert (comp.threads[1].lanein0 & 0x1F) == D.LANE_DPLL0_LAST
    assert any("evt" in ln for ln in comp.threads[0].disassembly)
    assert any("wait_evt" in ln for ln in comp.threads[1].disassembly)


def test_v2_peripheral_negative_validations():
    """Verify static resource/safety rejection for invalid DPLL, DMA, Ext1, Ext3, and Pair configs."""
    # >2 DPLLs
    with pytest.raises(ResourceError):
        compile_protocol("""
        protocol BAD_DPLL3 {
            clock 60 MHz;
            pins { a: uio[0] input; }
            dpll d0 { pin_p = a; rate = 1 Mbps; }
            dpll d1 { pin_p = a; rate = 1 Mbps; }
            dpll d2 { pin_p = a; rate = 1 Mbps; }
            thread t0 { halt; }
        }
        """)

    # Driving virtual DPLL pin -> PinSafetyError
    with pytest.raises(PinSafetyError):
        compile_protocol("""
        protocol BAD_DPLL_DRV {
            clock 60 MHz;
            pins { a: uio[0] input; }
            dpll d0 { pin_p = a; rate = 1 Mbps; }
            thread t0 { drive d0.bit=1; halt; }
        }
        """)

    # Ext1 glitch filter on uo pin or invalid threshold
    with pytest.raises(ResourceError):
        compile_protocol("""
        protocol BAD_GF {
            clock 60 MHz;
            pins { o: uo[0] push_pull; }
            glitch_filter { o: maj3; }
            thread t0 { halt; }
        }
        """)

    # Conflicting Ext2 actions for same destination thread
    with pytest.raises(SemanticError):
        compile_protocol("""
        protocol BAD_EVT {
            clock 60 MHz;
            event t0 -> t2 wake;
            event t1 -> t2 trap;
            thread t0 { emit_event; halt; }
            thread t1 { emit_event; halt; }
            thread t2 { wait_event; halt; }
        }
        """)

    # pair_compare on single thread or window > 255
    with pytest.raises(ResourceError):
        compile_protocol("""
        protocol BAD_PAIR {
            clock 60 MHz;
            pair_compare { enable = true; window = 16; }
            thread t0 { halt; }
        }
        """)
    with pytest.raises(ResourceError):
        compile_protocol("""
        protocol BAD_PAIR_WIN {
            clock 60 MHz;
            pair_compare { enable = true; window = 300; }
            thread t0 { halt; }
            thread t1 { halt; }
        }
        """)


def test_v2_synthesize_tdm_wheel_exact_asymmetric_schedules():
    """Verify exact L<=8 arbitrary asymmetric TDM wheel synthesis across share & d_max profiles."""
    from v02.compiler import synthesize_tdm_wheel, wheel_gap_stats

    # 1. 50% / 25% / 25% -> [0, 1, 0, 2]
    w1 = synthesize_tdm_wheel([0, 1, 2], min_shares={0: 0.5, 1: 0.25, 2: 0.25})
    assert w1 == [0, 1, 0, 2]
    assert wheel_gap_stats(w1, 0)[:2] == (2, 2)
    assert wheel_gap_stats(w1, 1)[:2] == (4, 4)
    assert wheel_gap_stats(w1, 2)[:2] == (4, 4)

    # 2. 50% / 25% / 12.5% / 12.5% -> [0, 1, 0, 2, 0, 1, 0, 3] (0 jitter on all 4 threads!)
    w2 = synthesize_tdm_wheel([0, 1, 2, 3], min_shares={0: 0.5, 1: 0.25, 2: 0.125, 3: 0.125})
    assert w2 == [0, 1, 0, 2, 0, 1, 0, 3]
    assert [wheel_gap_stats(w2, t)[:2] for t in range(4)] == [(2, 2), (4, 4), (8, 8), (8, 8)]

    # 3. 37.5% / 37.5% / 25% -> optimal L=8 wheel achieving d_max=(3, 3, 4) (strictly beats naive d_max=5!)
    w3 = synthesize_tdm_wheel([0, 1, 2], min_shares={0: 0.375, 1: 0.375, 2: 0.25})
    assert len(w3) == 8
    assert [w3.count(t) for t in range(3)] == [3, 3, 2]
    assert [wheel_gap_stats(w3, t)[1] for t in range(3)] == [3, 3, 4]

    # 4. 40% / 40% / 20% -> L=5 wheel achieving d_max=(3, 3, 5)
    w4 = synthesize_tdm_wheel([0, 1, 2], min_shares={0: 0.4, 1: 0.4, 2: 0.2})
    assert len(w4) == 5
    assert [wheel_gap_stats(w4, t)[1] for t in range(3)] == [3, 3, 5]

    # 5. Pure max_d_max constraint: (2, 4, 8, 8) -> [0, 1, 0, 2, 0, 1, 0, 3]
    w5 = synthesize_tdm_wheel([0, 1, 2, 3], max_d_max={0: 2, 1: 4, 2: 8, 3: 8})
    assert w5 == [0, 1, 0, 2, 0, 1, 0, 3]

    # 6. Infeasible utilization -> sharp TimingError
    with pytest.raises(TimingError) as exc1:
        synthesize_tdm_wheel([0, 1, 2], min_shares={0: 0.5, 1: 0.4, 2: 0.2})
    assert "sum of minimum slot shares" in str(exc1.value)

    with pytest.raises(TimingError) as exc2:
        synthesize_tdm_wheel([0, 1, 2, 3], max_d_max={0: 3, 1: 3, 2: 3, 3: 3})
    assert "sum(1/d_max)" in str(exc2.value)


def test_v2_bproto_auto_synthesizes_asymmetric_wheels_from_shares_and_rates():
    """Verify end-to-end .bproto wheel synthesis for 37.5/37.5/25% and infeasible share rejection."""
    src_375 = """
    protocol SHARE_375 {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
            c: uio[2] push_pull init=0;
        }
        thread t0 [min_share=37.5%, max_gap=3] { loop { drive a=1; drive a=0; } }
        thread t1 [min_share=3/8,   max_gap=3] { loop { drive b=1; drive b=0; } }
        thread t2 [min_share=25%,   max_gap=4] { loop { drive c=1; drive c=0; } }
    }
    """
    comp = compile_protocol(src_375)
    assert len(comp.wheel) == 8
    assert [comp.wheel.count(t) for t in range(3)] == [3, 3, 2]

    # Infeasible max_gap on 4 threads -> TimingError
    src_bad = """
    protocol BAD_GAP4 {
        clock 60 MHz;
        thread t0 [max_gap=3] { halt; }
        thread t1 [max_gap=3] { halt; }
        thread t2 [max_gap=3] { halt; }
        thread t3 [max_gap=3] { halt; }
    }
    """
    with pytest.raises(TimingError):
        compile_protocol(src_bad)


def test_v2_user_counters_dec_jz_dynamic_repeat_and_register_protection():
    """Verify user `counter`, `set`, `dec_jz`, `dec_nz`, dynamic `repeat`, and compiler register safety."""
    src = """
    protocol COUNTER_TEST {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; flag: uio[1] push_pull init=0; }
        thread t0 {
            counter ones = 6;
            repeat 200 {
                if dec_jz(ones) {
                    drive flag=1;
                    set ones = 6;
                } else {
                    drive p=1;
                }
            }
            // Dynamic hardware FLOW_RPT reading X!
            ones = 4;
            repeat ones {
                drive p=1;
                drive p=0;
            }
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    # User counter `ones` got X; compiler `repeat 200` automatically used Y (no clobber!)
    assert any("set_x 6" in ln for ln in dis)
    assert any("set_y 199" in ln for ln in dis)
    assert any("jnz_x" in ln for ln in dis)
    assert any("jnz_y" in ln for ln in dis)
    assert any("rpt 2, 0" in ln for ln in dis)

    # Exhausting both X and Y with 2 user counters + non-RPT repeat 200 -> ResourceError!
    src_exhaust = """
    protocol COUNTER_EXHAUST {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; }
        thread t0 {
            counter a = 5;
            counter b = 5;
            repeat 200 { drive p=1; drive p=0; }
            halt;
        }
    }
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src_exhaust)
    assert "counter registers" in str(exc.value)


def test_v2_slot_balanced_lane_allocation_and_cross_bundle_peephole():
    """Verify slot-balanced TX/SS lane allocation and dead-code / trampoline peephole optimization."""
    # Two push-pull pins with no shift_out must allocate across SS (L1) and TX (L0) -> 1 bundle!
    src_bal = """
    protocol SLOT_BAL {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
        }
        thread t0 {
            drive a=1;
            drive b=1;
            drive a=0;
            drive b=0;
            halt;
        }
    }
    """
    comp_bal = compile_protocol(src_bal)
    assert comp_bal.threads[0].insn_count == 2  # [tx=C1 ss=L1_1], [halt tx=C0 ss=L1_0]

    # Dead code elimination on i2c_tcam_clc.bproto saves unreachable outer loop jmp (<=29 words)
    comp_i2c = compile_file(os.path.join(_EX_DIR, "i2c_tcam_clc.bproto"))
    assert comp_i2c.total_vliw_insns <= 29


# =============================================================================
# 10. Wave 8E Adversarial Fuzzing Regression Tests (BUG-8E-01 .. BUG-8E-06)
# =============================================================================
def test_regression_bug_8e_01_break_inside_repeat_exits_repeat_not_outer_while():
    """BUG-8E-01: `break` inside `repeat` nested in `while` exits only the `repeat`, not outer `while`."""
    src = """
    protocol BUG_8E_01 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; in0: uio[1] input; }
        thread t0 [mode=tx, bits=8, order=msb] {
            while tx_not_empty {
                pull;
                repeat 4 { shift_out tx; if pin_high in0 { break; } }
            }
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    # Must lower `repeat 4` to Y counter loop (not FLOW_RPT) because body contains `break`
    assert not any("rpt " in ln for ln in dis), f"break inside repeat must not use FLOW_RPT: {dis}"
    # The `jpin L2 high` from `break` must NOT jump to `halt` (`while_end`)!
    jpin_ln = next(ln for ln in dis if "jpin " in ln)
    assert "while_end" not in jpin_ln, f"break exited outer while instead of repeat: {dis}"

    # Standalone `repeat` with `break` must also compile cleanly (not raise SemanticError)
    src_standalone = """
    protocol BUG_8E_01_SOLO {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; in0: uio[1] input; }
        thread t0 [mode=tx, bits=8, order=msb] {
            pull;
            repeat 4 { shift_out tx; if pin_high in0 { break; } }
            halt;
        }
    }
    """
    comp_solo = compile_protocol(src_standalone)
    assert comp_solo.threads[0].insn_count > 0


def test_regression_bug_8e_02_dual_crc_pinned_group_slot_conflict():
    """BUG-8E-02: pack_block_dag checks pinned companion slots/preds (CRC_RX) when scheduling leader RX_SAMP_L2."""
    src = """
    protocol BUG_8E_02 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; ck: uio[1] push_pull init=0; din: uio[2] input; }
        crc c0 = ieee802_3 on tx(t0);
        crc c1 = crc16_usb on rx(t0);
        thread t0 [mode=txrx, bits=8, order=lsb] {
            crc_init; pull;
            drive ck=0; shift_out tx crc; drive ck=1; shift_in din crc;
            push; halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    assert any("tx=TSR" in ln and "crc=TX" in ln for ln in dis), f"missing TX+CRC_TX bundle: {dis}"
    assert any("rx=SAMP_L2" in ln and "crc=RX" in ln for ln in dis), f"missing RX+CRC_RX bundle: {dis}"


def test_regression_bug_8e_03_div0_padding_on_d_lt_3_accounts_for_dly_flush():
    """BUG-8E-03: Pass 4 div=0 padding on d_min < 3 accounts for ex_dly_flush penalty and never over-pads."""
    src = """
    protocol BUG_8E_03 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; ck: uio[1] push_pull init=0; sel: uio[2] input; b1: uio[4] push_pull; b2: uio[5] push_pull; }
        thread t0 [mode=tx, bits=8, order=msb, div=0] {
            pull;
            do {
                at_rate 2500 kHz {
                    if pin_high sel { drive ck=0; shift_out tx; drive ck=1; drive ck=0; } else { shift_out tx; }
                }
            } while tsr_has;
            halt;
        }
        thread t1 { loop { drive b1=1; } }
        thread t2 { loop { drive b2=1; } }
    }
    """
    comp = compile_protocol(src, wheel_override=[0, 1, 0, 2])
    assert len(comp.timing_reports) == 1
    assert comp.timing_reports[0].achieved_cycles == 24
    assert comp.timing_reports[0].error_ns == pytest.approx(0.0)


def test_regression_bug_8e_04_branching_repeat_at_rate_accounts_for_jnz_bundle():
    """BUG-8E-04: branching repeat wrapping at_rate includes FLOW_JNZ_Y back-edge in Pass 2 divider selection."""
    src = """
    protocol BUG_8E_04 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; aux: uio[1] push_pull init=0; in0: uio[2] input; in1: uio[3] input; }
        thread t0 [mode=tx, bits=8, order=msb] {
            pull;
            repeat 2 {
                at_rate 1000 kHz {
                    if pin_high in0 {
                        drive aux=1; shift_out tx; drive aux=0;
                        if pin_high in1 { drive aux=1; shift_out tx; } else { drive aux=0; }
                        drive aux=0;
                    } else {
                        shift_out tx;
                    }
                }
            }
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    assert len(comp.timing_reports) == 1
    assert comp.timing_reports[0].achieved_cycles <= 60


def test_regression_bug_8e_05_shift_in_does_not_steal_lane0_from_two_oe_toggle_pins():
    """BUG-8E-05: allocate_thread_lanes places non-inverted shift_in on Lane 2 when 2 OE/toggle pins need L0/L1."""
    src = """
    protocol BUG_8E_05 {
        clock 60 MHz;
        pins { l0: uio[0] push_pull; l1: uio[1] push_pull; l2: uio[2] input; l3: uio[3] push_pull; }
        thread t0 [mode=txrx, bits=8] {
            drive l0=0; tristate l0; enable_oe l0;
            toggle l1;
            shift_in l2;
            drive l3=1;
            push; halt;
        }
    }
    """
    comp = compile_protocol(src)
    lmap = comp.threads[0].lane_map
    assert lmap[2] == "l2"
    assert {lmap[0], lmap[1]} == {"l0", "l1"}
    assert lmap[3] == "l3"


def test_regression_bug_8e_06_enable_oe_exposes_prior_staged_drive_before_shift_out():
    """BUG-8E-06: `tristate l0; drive l0=1; shift_in in1; enable_oe l0; shift_out l0;` must not merge enable_oe & shift_out."""
    src = """
    protocol BUG_8E_06 {
        clock 60 MHz;
        pins { l0: uio[0] push_pull init=0; in1: uio[1] input; }
        thread t0 [mode=txrx, bits=8, order=msb] {
            pull;
            tristate l0;
            drive l0=1;
            shift_in in1;
            enable_oe l0;
            shift_out l0;
            push; halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    oe_drv_idx = next(i for i, ln in enumerate(dis) if "oe=L0_DRV" in ln)
    tsr_idx = next(i for i, ln in enumerate(dis) if "tx=TSR" in ln)
    assert tsr_idx > oe_drv_idx, f"enable_oe and shift_out merged, clobbering staged drive l0=1: {dis}"


# =============================================================================
# 11. Wave 9 Track A Compiler v2 Fuzzing Regressions (BUG-9A-01 .. BUG-9A-05)
# =============================================================================
def test_regression_bug_9a_01_pareto_asymmetric_tdm_wheel_synthesis():
    """BUG-9A-01: solve_tdm_wheel honors explicit max_gap on Pareto-tradeoff L=6 and L=8 wheels."""
    from v02.compiler import wheel_gap_stats

    src_l6 = """
    protocol BUG_9A_01_L6 {
        clock 60 MHz;
        thread t0 [min_share=3/6, max_gap=2] { halt; }
        thread t1 [min_share=2/6, max_gap=4] { halt; }
        thread t2 [min_share=1/6, max_gap=6] { halt; }
    }
    """
    comp6 = compile_protocol(src_l6)
    assert len(comp6.wheel) == 6
    assert wheel_gap_stats(comp6.wheel, 0)[1] <= 2
    assert wheel_gap_stats(comp6.wheel, 1)[1] <= 4
    assert wheel_gap_stats(comp6.wheel, 2)[1] <= 6

    src_l8 = """
    protocol BUG_9A_01_L8 {
        clock 60 MHz;
        thread t0 [min_share=3/8, max_gap=3] { halt; }
        thread t1 [min_share=2/8, max_gap=5] { halt; }
        thread t2 [min_share=2/8, max_gap=5] { halt; }
        thread t3 [min_share=1/8, max_gap=8] { halt; }
    }
    """
    comp8 = compile_protocol(src_l8)
    assert len(comp8.wheel) == 8
    assert wheel_gap_stats(comp8.wheel, 0)[1] <= 3
    assert [comp8.wheel.count(t) for t in range(4)] == [3, 2, 2, 1]


def test_regression_bug_9a_02_static_repeat_wrapping_dynamic_repeat():
    """BUG-9A-02: outer static repeat falls back to Y loop so inner dynamic `repeat <counter>` uses FLOW_RPT."""
    src = """
    protocol BUG_9A_02 {
        clock 60 MHz;
        pins { a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }
        thread t0 [div=0] {
            counter n = 3;
            repeat 2 {
                repeat n {
                    drive a=1;
                    drive a=0;
                }
                drive b=1;
                drive b=0;
            }
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    assert any("set_x 3" in ln for ln in dis), f"missing user counter X init: {dis}"
    assert any("set_y 1" in ln for ln in dis), f"outer repeat 2 must lower to Y: {dis}"
    assert any("rpt 2, 0" in ln for ln in dis), f"inner dynamic repeat n must emit FLOW_RPT(2, 0): {dis}"
    assert any("jnz_y" in ln for ln in dis), f"missing outer jnz_y back-edge: {dis}"


def test_regression_bug_9a_03_div0_long_delay_does_not_clobber_user_counters():
    """BUG-9A-03: long div=0 delay (>24 slots) raises ResourceError when both X and Y are reserved."""
    src = """
    protocol BUG_9A_03 {
        clock 60 MHz;
        pins { p: uio[0] push_pull init=0; }
        thread t0 [div=0] {
            counter a = 3;
            counter b = 2;
            delay 30 slots;
            do { drive p=1; } while dec_nz(a);
            do { drive p=0; } while dec_nz(b);
            halt;
        }
    }
    """
    with pytest.raises(ResourceError) as exc:
        compile_protocol(src)
    assert "long delay" in str(exc.value)


def test_regression_bug_9a_04_rx_push_not_packed_into_stalling_wait():
    """BUG-9A-04: externally observable RX_PUSH/TX_PULL must commit BEFORE a following stalling wait."""
    src = """
    protocol BUG_9A_04 {
        clock 60 MHz;
        pins { din: uio[0] input; done: uio[1] push_pull init=0; }
        event t1 -> t0 action=wake;
        thread t0 [mode=rx, bits=8, order=msb, div=0] {
            repeat 8 { shift_in din; }
            push;
            wait_event;
            drive done=1;
            halt;
        }
        thread t1 { emit_event; halt; }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    assert not any("wait_evt" in ln and "rx=PUSH" in ln for ln in dis), (
        f"RX_PUSH must not pack into stalling wait_evt: {dis}"
    )
    push_idx = next(i for i, ln in enumerate(dis) if "rx=PUSH" in ln)
    wait_idx = next(i for i, ln in enumerate(dis) if "wait_evt" in ln)
    assert push_idx < wait_idx, f"rx=PUSH must precede wait_evt: {dis}"


def test_regression_bug_9a_05_dce_eliminates_dead_flow_rpt_bodies():
    """BUG-9A-05: Stage-3 peephole DCE removes unreachable dead FLOW_RPT headers AND their bodies."""
    src = """
    protocol BUG_9A_05 {
        clock 60 MHz;
        pins { a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }
        thread t0 [div=0] {
            drive a=1;
            halt;
            repeat 4 {
                drive a=0;
                drive b=1;
            }
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    assert len(dis) == 1 and "halt" in dis[0], f"dead FLOW_RPT body leaked after halt: {dis}"


def test_v2_peephole_preserves_disjoint_tx_slot_ops():
    """Stage-4 cross-bundle peephole must never overwrite TX_PULL with a subsequent TX_C1/TX_L2_1."""
    src = """
    protocol PEEP_TX_SLOT {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, div=0] {
            pull;
            delay 0 slots;
            drive tx=1;
            shift_out tx;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    assert any("tx=PULL" in ln for ln in dis), f"TX_PULL clobbered by cross-bundle merge: {dis}"
    assert any("tx=C1" in ln for ln in dis), f"TX_C1 clobbered by cross-bundle merge: {dis}"


def test_regression_hard_gap_witness_0013():
    """Constrained 3-thread wheel witness (t0 max_gap=2, t1 min_share=1/3, t2 max_gap=7) compiles cleanly."""
    from v02.compiler import synthesize_tdm_wheel, wheel_gap_stats

    expected_w = synthesize_tdm_wheel([0, 1, 2], min_shares={1: 1 / 3}, max_d_max={0: 2, 2: 7})
    assert expected_w == [0, 1, 0, 1, 0, 2]

    src = """
    protocol HARD_GAP {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
            c: uio[2] push_pull init=0;
        }
        thread t0 [max_gap=2] { loop { drive a=1; drive a=0; } }
        thread t1 [min_share=1/3] { loop { drive b=1; drive b=0; } }
        thread t2 [max_gap=7] { loop { drive c=1; drive c=0; } }
    }
    """
    comp = compile_protocol(src)
    assert comp.wheel == [0, 1, 0, 1, 0, 2]
    assert wheel_gap_stats(comp.wheel, 0)[1] <= 2
    assert comp.wheel.count(1) / len(comp.wheel) >= (1 / 3) - 1e-9
    assert wheel_gap_stats(comp.wheel, 2)[1] <= 7


def test_regression_odd_length_max_gap_2_with_at_rate():
    """solve_tdm_wheel considers odd-L (w > L//2) wheels when max_gap=2 and a peer needs exact odd-period at_rate."""
    from v02.compiler import wheel_gap_stats

    src = """
    protocol ODD_L3_AT_RATE {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
        }
        thread t0 [max_gap=2] { loop { drive a=1; drive a=0; } }
        thread t1 { loop { at_rate 20 MHz { drive b=1; } at_rate 20 MHz { drive b=0; } } }
    }
    """
    comp = compile_protocol(src)
    assert comp.wheel == [0, 0, 1]
    assert wheel_gap_stats(comp.wheel, 0)[1] <= 2
    assert wheel_gap_stats(comp.wheel, 1)[:2] == (3, 3)
    assert all(r.status == "PASS" and abs(r.error_ns) < 1e-6 for r in comp.timing_reports)


def test_regression_v2_peephole_preserves_balanced_nrzi_branch_steps():
    """Bug 1: Peephole jump-threading/label-pruning must not unbalance step counts on cycle-timed NRZI branches (P33)."""
    src = """
    protocol P33_NRZI_OP_8B_MSB {
        clock 60 MHz;
        bitrate 571429 bps;
        pins {
            aux: uo[0] push_pull init=0;
            tx: uio[0] open_drain;
        }
        crc crc_tx { width=8; poly=0x31; init=0x0; tap=tx(nrzi_tx); }
        thread nrzi_tx [mode=tx, bits=8, order=msb, autopull, step_rate=4000003 Hz] {
            release tx;
            pull;
            crc_init;
            do {
                shift_out aux crc;
                delay 1 tick;
                if pin_low aux {
                    if pin_low tx { release tx; } else { drive tx=0; }
                } else {
                    delay 3 ticks;
                }
            } while tsr_has;
            delay 7 ticks; release tx; halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis = comp.threads[0].disassembly
    # Nested if-else must keep its explicit trampoline `jmp` so all three bit-cell arms execute in 7 steps
    jmp_lines = [ln for ln in dis if "jmp " in ln]
    assert len(jmp_lines) == 2, f"Expected 2 balanced branch jumps (no trampoline collapse): {dis}"
    assert any("ss=L1_0" in ln and "jmp " not in ln for ln in dis), (
        f"Inner else drive must not merge with outer jmp and shorten arm to 6 steps: {dis}"
    )


def test_regression_v2_counter_delay_set_x_not_folded_into_shift_out():
    """Bug 2: Synthetic `delay N ticks` `set_x` setup step must never fold into preceding `shift_out` or `drive_se0` (P52)."""
    src = """
    protocol P52_DIFF_PU_5B_LSB {
        clock 60 MHz;
        bitrate 666667 bps;
        pins {
            aux:  uo[0] push_pull init=0;
            sync: uo[1] push_pull init=0;
            tdp:  uio[0] push_pull init=hiz;
            tdn:  uio[1] push_pull init=hiz;
        }
        crc crc_tx { width=5; poly=0x5; init=0x1F; tap=tx(diff_ser); }
        thread diff_ser [mode=tx, bits=5, order=lsb, autopull, step_rate=4000002 Hz] {
            pull;
            crc_init;
            drive sync=1;
            do {
                shift_out aux crc;
                delay 4 ticks;
            } while tsr_has;
            drive sync=0;
            halt;
        }
        thread diff_drv [mode=tx, bits=5, order=lsb, step_rate=4000002 Hz] {
            wait_high sync;
            enable_oe tdp, tdn;
            repeat 10 {
                if pin_high aux { drive_diff 1 tdp, tdn; } else { drive_diff 0 tdp, tdn; }
                delay 3 ticks;
            }
            drive_se0 tdp, tdn;
            delay 6 ticks;
            idle_diff tdp, tdn;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    dis0 = comp.threads[0].disassembly
    dis1 = comp.threads[1].disassembly
    assert not any("tx=TSR" in ln and "set_x" in ln for ln in dis0), (
        f"delay 4 ticks set_x folded into shift_out (collapsed 6 steps -> 5 steps): {dis0}"
    )
    assert any("set_x 2" in ln and "tx=" not in ln for ln in dis0), f"missing standalone set_x 2: {dis0}"
    assert not any("tx=SE0" in ln and "set_x" in ln for ln in dis1), (
        f"delay 6 ticks set_x folded into drive_se0: {dis1}"
    )


def test_regression_v2_pwm_open_drain_div0_tail_delay_branch_merge():
    """Bug 4: Open-drain PWM `delay 9 slots` inside `div=0` `at_rate` merges trailing 1-slot NOP into `jflag` (seed 303 P16)."""
    src = """
    protocol P16_PWM_OP_16B_MSB {
        clock 60 MHz;
        bitrate 483871 bps;
        pins { din: uio[0] open_drain; }
        crc crc_tx { width=5; poly=0x9; init=0x1F; tap=tx(pwm_tx); }
        thread pwm_tx [mode=tx, bits=16, order=msb, autopull] {
            release din;
            pull;
            crc_init;
            do {
                at_rate 2066.6677 ns {
                    pulse din=0 for 666.6667 ns;
                    shift_out din crc for 733.3333 ns;
                    release din;
                    delay 600.0000 ns;
                }
            } while tsr_has;
            release din; halt;
        }
    }
    """
    comp = compile_protocol(src)
    assert comp.wheel == [0, 1, 2, 3]
    assert len(comp.timing_reports) == 1
    assert comp.timing_reports[0].status == "PASS"
    assert comp.timing_reports[0].achieved_cycles == 124


def test_regression_v2_uniform_wheel_preferred_over_asymmetric_l6_and_jittered_l8():
    """Bug 3: solve_tdm_wheel prefers canonical uniform [0,1,2,3] over asymmetric L=6 or jittered L=8 when timing is met."""
    # Pattern A: 4-thread PAIR04/PAIR05 with div=0 Manchester RX + diff/NRZI TX
    src_pair = """
    protocol PAIR05_UNIFORM_PREF {
        clock 60 MHz;
        pins {
            a_tdp: uio[0] push_pull init=hiz;
            a_tdn: uio[1] push_pull init=hiz;
            a_rdp: uio[2] input;
            a_rdn: uio[3] input;
            b_io:  uio[4] push_pull init=hiz;
            b_done: uo[2] push_pull init=0;
        }
        thread a_diff_tx [mode=tx, bits=12, order=msb, autopull] {
            pull;
            do {
                at_rate 1905000 bps {
                    enable_oe a_tdp, a_tdn;
                    shift_out_manchester a_tdp, a_tdn;
                }
            } while tsr_has;
            idle_diff a_tdp, a_tdn;
            halt;
        }
        thread a_diff_rx [mode=rx, bits=12, order=msb, autopush] {
            wait_diff_active a_rdp, a_rdn;
            loop {
                at_rate 1905000 bps {
                    shift_in_diff a_rdp, a_rdn;
                    if eof { halt; }
                }
            }
        }
        thread b_manch_tx [mode=tx, bits=16, order=lsb, autopull] {
            enable_oe b_io; pull;
            do {
                at_rate 2500000 bps {
                    shift_out b_io peek;
                    shift_out b_io inv;
                }
            } while tsr_has;
            tristate b_io; drive b_done=1; halt;
        }
        thread b_manch_rx [mode=rx, bits=16, order=lsb, autopush, div=0] {
            wait_high b_done;
            repeat 2 {
                wait_low b_io;
                delay 383.33 ns;
                repeat 16 {
                    at_rate 400.0010 ns {
                        shift_in b_io inv;
                    }
                }
                wait_high b_io;
            }
            halt;
        }
    }
    """
    comp_pair = compile_protocol(src_pair)
    assert comp_pair.wheel == [0, 1, 2, 3], f"Expected uniform [0,1,2,3], got {comp_pair.wheel}"

    # Pattern B: 3-thread TUP2_30-style with step_rate=2MHz + open-drain sync at 855 kbps
    src_tup = """
    protocol TUP_UNIFORM_PREF {
        clock 60 MHz;
        pins {
            aux:  uo[0] push_pull init=0;
            sync: uo[1] push_pull init=0;
            tdp:  uio[0] push_pull init=hiz;
            tdn:  uio[1] push_pull init=hiz;
            sda:  uio[4] open_drain;
            scl:  uio[5] open_drain;
        }
        thread diff_ser [mode=tx, bits=8, order=msb, autopull, step_rate=1999998 Hz] {
            pull; drive sync=1;
            do { shift_out aux; delay 4 ticks; } while tsr_has;
            drive sync=0; halt;
        }
        thread diff_drv [mode=tx, bits=8, order=msb, step_rate=1999998 Hz] {
            wait_high sync; enable_oe tdp, tdn;
            repeat 8 {
                if pin_high aux { drive_diff 1 tdp, tdn; } else { drive_diff 0 tdp, tdn; }
                delay 3 ticks;
            }
            idle_diff tdp, tdn; halt;
        }
        thread sync_od [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {
            pull;
            repeat 8 {
                at_rate 855000 bps {
                    drive scl=0; shift_out sda; release scl; wait_high scl; drive scl=0;
                }
            }
            halt;
        }
    }
    """
    comp_tup = compile_protocol(src_tup)
    assert comp_tup.wheel == [0, 1, 2, 3], f"Expected uniform [0,1,2,3], got {comp_tup.wheel}"


def test_regression_w11b_c1_ieee754_exact_2pct_overshoot():
    """Bug C1: Exact +2.0000% ratio (255 kbps on d=4, div=14 -> 240 clks) must not trip IEEE-754 2.0000000000000036 > 2.0."""
    src = """
    protocol W11B_C1_255K {
        clock 60 MHz;
        pins {
            sda: uio[0] open_drain;
            scl: uio[1] open_drain;
        }
        thread tx [mode=tx, bits=8, order=lsb, autopull] {
            pull;
            do {
                at_rate 255000 bps {
                    drive scl=0;
                    shift_out sda;
                    release scl;
                    drive scl=0;
                }
            } while tsr_has;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    assert comp.wheel in ([0, 1, 2, 3], [0, 1, 2], [0, 1, 0, 2])


def test_regression_w11b_c2_c3_1thread_manchester_d2_and_d1_flush():
    """Bugs C2+C3: 1-thread Manchester at 867 kbps & 1,317 kbps must synthesize [0,1,0,2] (d=2) and handle d=1 flush rounding."""
    for rate in (867000, 1317000):
        src = f"""
        protocol W11B_C2C3_{rate} {{
            clock 60 MHz;
            pins {{
                txp: uio[0] push_pull init=0;
            }}
            thread manch_tx [mode=tx, bits=8, order=msb, autopull] {{
                pull;
                do {{
                    at_rate {rate} bps {{
                        shift_out txp peek;
                        shift_out txp inv;
                    }}
                }} while tsr_has;
                halt;
            }}
        }}
        """
        comp = compile_protocol(src)
        assert comp.timing_reports and comp.timing_reports[0].status == "PASS"
        assert abs(comp.timing_reports[0].error_pct) <= 2.0 + 1e-6
        # Also verify explicit d=2 [0,1,0,2] and Turbo [0,0,0,0] compile cleanly with branch-flush rounding (Bugs C2/C3)
        comp_d2 = compile_protocol(src, wheel_override=[0, 1, 0, 2])
        assert comp_d2.wheel == [0, 1, 0, 2]
        comp_d1 = compile_protocol(src, wheel_override=[0, 0, 0, 0])
        assert comp_d1.wheel == [0, 0, 0, 0]


def test_uart_fd_1200k_exact_rate_auto_wheel_and_two_sided_guard():
    """Wave 12 exact-rate check: uart_fd.bproto @ 1.2 Mbaud (50 clks/bit) auto-selects
    5-slot zero-bubble wheel [0,1,2,3,2] with 0.00% TX/RX error, while forcing
    wheel=[0,1,2,3] raises TimingError instead of falsely reporting PASS at 40/48 clks."""
    uart_path = os.path.join(os.path.dirname(__file__), "examples", "uart_fd.bproto")

    # 1. Auto wheel: hits exact 50.0 clks (0.00% error) on both TX (5w) and RX (8w, 10x oversample)
    comp = compile_file(uart_path, bitrate_override=1_200_000, strict_rate_tol_pct=2.0)
    assert comp.wheel == [0, 1, 2, 3, 2]
    assert len(comp.timing_reports) == 2
    for tr in comp.timing_reports:
        assert tr.achieved_cycles == 50
        assert abs(tr.error_pct) < 1e-6
        assert tr.two_sided_ok is True

    # 2. Forced [0,1,2,3]: 50 clks is not divisible by 4 -> oversample=10 & two-sided check reject
    with pytest.raises(TimingError, match="two-sided exact-rate|oversample="):
        compile_file(uart_path, bitrate_override=1_200_000, wheel_override=[0, 1, 2, 3])

    # 3. 1.5 Mbaud control (40 clks/bit) keeps canonical [0,1,2,3] with 0.00% error
    comp15 = compile_file(uart_path, bitrate_override=1_500_000, strict_rate_tol_pct=2.0)
    assert comp15.wheel == [0, 1, 2, 3]
    for tr in comp15.timing_reports:
        assert tr.achieved_cycles == 40
        assert abs(tr.error_pct) < 1e-6
        assert tr.two_sided_ok is True

    # 4. Explicit strict_rate_tol_pct catches non-oversampled too-fast at_rate emission too
    src_fast = """
    protocol STRICT_TX_ONLY {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=1; }
        thread t [mode=tx, bits=8, order=lsb, autopull] {
            loop {
                pull;
                repeat 8 {
                    at_rate 1200000 bps {
                        shift_out tx;
                    }
                }
            }
        }
    }
    """
    comp_ub = compile_protocol(src_fast, wheel_override=[0, 1, 2, 3])
    assert comp_ub.timing_reports[0].achieved_cycles == 48
    assert comp_ub.timing_reports[0].two_sided_ok is False
    with pytest.raises(TimingError, match="two-sided exact-rate"):
        compile_protocol(src_fast, wheel_override=[0, 1, 2, 3], strict_rate_tol_pct=2.0)


def test_regression_w13c_01_timed_pulse_no_double_steal():
    """BUG-W13C-01: multi-iteration peephole must never decrement timed-pulse dly more than once."""
    src = """
    protocol W13C_01_PulseNoDoubleSteal {
        clock 60 MHz;
        pins {
            dout: uio[0] push_pull init=0;
            aux:  uio[1] push_pull init=0;
            sel0: ui[0] input;
        }
        thread t0 [mode=tx, bits=8, order=msb] {
            pull;
            counter outer [Y] = 2;
            while dec_nz(outer) {
                pulse dout=1 for 400 ns;
                if pin_high sel0 {
                    drive aux=1;
                    break;
                    drive aux=0;
                } else {
                    drive aux=0;
                }
                drive dout=0;
            }
            drive aux=0;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    # 400 ns = 24 clks = 6 slots on [0,1,2,3]: 5 slots (dly=4) + 1 trailing branch slot = 6 slots (NOT dly=3!)
    dly_lines = [ln for ln in comp.threads[0].disassembly if "dly=" in ln]
    assert any("dly=4" in ln for ln in dly_lines), f"Expected dly=4 (20+4=24 clks), got {dly_lines}"


def test_regression_w13c_02_cross_block_enable_oe_exposes_staged_out():
    """BUG-W13C-02: enable_oe followed by drive in a later basic block must keep lat=1 when lane was driven before."""
    src = """
    protocol W13C_02_CrossBlockOE {
        clock 60 MHz;
        pins {
            io_pp: uio[0] push_pull init=hiz;
            sel: ui[0] input;
        }
        thread t0 [mode=tx, bits=8, order=msb] {
            drive io_pp=0;
            enable_oe io_pp;
            tristate io_pp;
            if pin_high sel {
                enable_oe io_pp;
                drive io_pp=1;
            }
            tristate io_pp;
            halt;
        }
    }
    """
    comp = compile_protocol(src)
    # Inside the `if` branch, `oe=L0_DRV` and `tx=C1` must NOT be packed into the same bundle
    for ln in comp.threads[0].disassembly:
        assert not ("tx=C1" in ln and "oe=L0_DRV" in ln), f"Packed enable_oe+drive across blocks: {ln}"


def test_regression_w13c_03_exact_L5_for_12mbps_and_step_rate():
    """BUG-W13C-03: exact L=5 uniform wheel beats coarse L<=4 for 12 Mbps (5 clks) and step_rate=12 MHz."""
    src_12m = """
    protocol W13C_03_12M {
        clock 60 MHz;
        pins { p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; p2: uio[2] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, autopull] { pull; repeat 8 { at_rate 12 Mbps { shift_out p0; } } halt; }
        thread t1 [mode=tx, bits=8, order=msb, autopull] { pull; repeat 8 { at_rate 12 Mbps { shift_out p1; } } halt; }
        thread t2 [mode=tx, bits=8, order=msb, autopull] { pull; repeat 8 { at_rate 12 Mbps { shift_out p2; } } halt; }
    }
    """
    comp = compile_protocol(src_12m, strict_rate_tol_pct=2.0)
    assert len(comp.wheel) == 5
    for tr in comp.timing_reports:
        assert tr.achieved_cycles == 5 and abs(tr.error_pct) < 1e-6

    src_sr = """
    protocol W13C_03_SR12M {
        clock 60 MHz;
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, step_rate=12 MHz] { drive p0=1; drive p0=0; halt; }
    }
    """
    comp_sr = compile_protocol(src_sr)
    assert len(comp_sr.wheel) == 5 and comp_sr.threads[0].step_clks == 5


def test_regression_w13c_04_05_06_nonuniform_divpad_and_dmin_flush():
    """BUG-W13C-04 (non-uniform [0,1,0,2,3]), BUG-W13C-05 (div>0 2-step NOP pad), BUG-W13C-06 (d_min<3 flush)."""
    # BUG-W13C-04: 4 slots on [0,1,0,2,3] (tid=0 gaps=[2,3]) = exact 10 clks (6.00 MHz, 0.00% err)
    src_nu = """
    protocol W13C_04_NonUnif {
        clock 60 MHz;
        wheel [0, 1, 0, 2, 3];
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, autopull, div=0] {
            pull;
            repeat 8 { at_rate 6 MHz { shift_out p0; } }
            halt;
        }
    }
    """
    comp_nu = compile_protocol(src_nu)
    assert comp_nu.timing_reports[0].achieved_cycles == 10
    assert comp_nu.timing_reports[0].min_path_cycles == 8
    assert abs(comp_nu.timing_reports[0].error_pct) < 1e-6
    # First bit enters on gap=3 (no ex_dly_flush -> 8 clks = -20%), so strict mode MUST reject!
    assert comp_nu.timing_reports[0].two_sided_ok is False
    with pytest.raises(TimingError, match="two-sided exact-rate"):
        compile_protocol(src_nu, strict_rate_tol_pct=2.0)

    # BUG-W13C-05: div>0 repeat with 2-bundle body & target_steps=4 pads 2 NOPs -> 60 clks (0.00% err)
    src_os4 = """
    protocol W13C_05_DivPad2 {
        clock 60 MHz;
        bitrate 1 Mbps;
        pins { rx: uio[0] input; dbg: uio[1] push_pull init=0; }
        thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample=4] {
            loop {
                wait_low rx;
                repeat 8 {
                    at_rate bitrate {
                        drive dbg=1;
                        shift_in rx;
                        drive dbg=0;
                    }
                }
                wait_high rx;
            }
        }
    }
    """
    comp_os4 = compile_protocol(src_os4, strict_rate_tol_pct=2.0)
    assert comp_os4.timing_reports[0].achieved_cycles == 60

    # BUG-W13C-06: uart_fd @ 3 Mbps on [0,1] (d_min=2) emits exact 13 slots for `delay 13 ticks`
    uart_path = os.path.join(os.path.dirname(__file__), "examples", "uart_fd.bproto")
    comp_3m = compile_file(uart_path, bitrate_override=3_000_000, strict_rate_tol_pct=2.0)
    assert comp_3m.wheel == [0, 1]
    # Check RX `delay 13 ticks` between `wait PIN_0 0` and `rpt`: each dly>0 incurs +1 flush slot on d_min=2!
    dis = comp_3m.threads[1].disassembly
    wait_idx = next(i for i, l in enumerate(dis) if "wait PIN_0 0" in l)
    rpt_idx = next(i for i, l in enumerate(dis) if "rpt " in l)
    delay_slots = 0
    for l in dis[wait_idx + 1 : rpt_idx]:
        if "dly=" in l:
            dv = int(l.split("dly=")[1].split()[0])
            delay_slots += 1 + dv + (1 if dv > 0 else 0)
        else:
            delay_slots += 1
    assert delay_slots == 13, f"Expected exact 13 slots on d_min=2, got {delay_slots}: {dis[wait_idx:rpt_idx+1]}"


# =============================================================================
# 12. v0.3.4 Timing Verifier Regressions (BUG-TV-01, BUG-TV-02, BUG-TV-03)
# =============================================================================
def test_regression_bug_tv_01_rpt_1inst_flush_turbo():
    """BUG-TV-01 & BUG-P2A-06: timing_verifier models RTL ex_rpt_1inst_flush (+2 clks) on d_min==1, div==0, body_len==1 FLOW_RPT without hoisting FLOW_RPT across at_rate boundaries."""
    # 1. FLOW_RPT stays inside Region 1 (`at_rate 10 MHz`, budget 6 clks) rather than hoisting into Region 0 (`at_rate 60 MHz`),
    #    taking 3 (rpt + ex_rpt_1inst_flush) + 5*1 = 8 clks -> MUST reject!
    src_reject = """
    protocol BUG_TV01_REJECT {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb] {
            at_rate 60 MHz { toggle tx; }
            at_rate 10 MHz {
                repeat 5 { toggle tx; }
            }
            halt;
        }
    }
    """
    with pytest.raises(TimingError, match="requires 8 cycles"):
        compile_protocol(src_reject)

    # 2. Single region containing FLOW_RPT(body_len=1, count=5) + body needs 3 + 5*1 = 8 clks on d_min==1, div==0
    src_in_region = """
    protocol BUG_TV01_IN_REGION {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, step_rate=60 MHz] {
            at_rate 10 MHz {
                drive tx=1;
                repeat 5 { toggle tx; }
            }
            halt;
        }
    }
    """
    with pytest.raises(TimingError, match="requires 8 cycles"):
        compile_protocol(src_in_region)

    comp_8 = compile_protocol(src_in_region.replace("10 MHz", "7.5 MHz"))
    assert comp_8.wheel == [0, 0, 0, 0] and comp_8.threads[0].div == 0
    assert comp_8.timing_reports[0].achieved_cycles == 8
    assert "rpt 1, 5" in comp_8.threads[0].disassembly[0]

    # 3. Adjacent regions keep FLOW_RPT inside Region 1 (BUG-P2A-06): Region 0 pads to 4 clks, Region 1 takes 8 clks
    src_pad = """
    protocol BUG_TV01_PAD {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, step_rate=60 MHz] {
            at_rate 15 MHz { toggle tx; }
            at_rate 7.5 MHz { repeat 5 { toggle tx; } }
            halt;
        }
    }
    """
    comp_pad = compile_protocol(src_pad)
    assert comp_pad.threads[0].div == 0
    assert comp_pad.timing_reports[0].achieved_cycles == 4
    assert comp_pad.timing_reports[1].achieved_cycles == 8
    # Region 0 must not absorb Region 1's FLOW_RPT; Word 1 keeps FLOW_RPT adjacent to its 1-inst body Word 2
    assert "rpt" not in comp_pad.threads[0].disassembly[0]
    assert "rpt 1, 5" in comp_pad.threads[0].disassembly[1]
    assert "tx=TOG" in comp_pad.threads[0].disassembly[2]

    # 4. body_len=2 on d_min==1, div==0 does NOT trigger ex_rpt_1inst_flush -> 1 + 3*2 = 7 clks passes!
    src_len2 = """
    protocol BUG_TV01_LEN2 {
        clock 60 MHz;
        pins { tx: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, step_rate=60 MHz] {
            at_rate 60 MHz { toggle tx; }
            at_rate 8.5 MHz {
                repeat 3 {
                    drive tx=1;
                    drive tx=0;
                }
            }
            halt;
        }
    }
    """
    comp_len2 = compile_protocol(src_len2)
    assert comp_len2.timing_reports[0].achieved_cycles == 1
    assert comp_len2.timing_reports[1].achieved_cycles == 7


def test_regression_bug_tv_02_nonuniform_wheel_min_path_cycles():
    """BUG-TV-02: min_path_cycles uses wheel-phase-aware min flush & best_slots_cycles on non-uniform wheels."""
    from v02.compiler.timing_verifier import best_slots_cycles

    assert best_slots_cycles([3, 2], 1) == 2
    assert best_slots_cycles([3, 2], 2) == 5
    assert best_slots_cycles([3, 2], 3) == 7
    assert best_slots_cycles([3, 4], 8) == 28

    # Non-uniform wheel [0,1,2,0,3] (gaps=[3,2], d_min=2, d_max=3) with div=1 single-toggle loop:
    # Executing the branch on the gap=3 slot incurs 0 flush -> 2 slots = 5 clks (old verifier reported min=6 > 5!)
    src_div1 = """
    protocol BUG_TV02_DIV1 {
        clock 60 MHz;
        pins {
            p0: uio[0] push_pull init=0;
            p1: uio[1] push_pull init=0;
            p2: uio[2] push_pull init=0;
            p3: uio[3] push_pull init=0;
        }
        thread t0 [mode=tx, bits=8, order=msb, div=1] {
            loop {
                at_rate 7.5 MHz { toggle p0; }
            }
        }
        thread t1 [mode=tx, bits=8, order=msb] { loop { toggle p1; } }
        thread t2 [mode=tx, bits=8, order=msb] { loop { toggle p2; } }
        thread t3 [mode=tx, bits=8, order=msb] { loop { toggle p3; } }
    }
    """
    comp1 = compile_protocol(src_div1, wheel_override=[0, 1, 2, 0, 3])
    rep1 = comp1.timing_reports[0]
    assert comp1.threads[0].div == 1
    assert rep1.min_path_cycles == 5
    # Phase-exact bound on gaps=[3,2], div=1: phase 0 takes 2 slots (3+2=5 clks);
    # phase 1 flushes once and takes 3 slots starting at gap=2 (2+3+2=7 clks; 8 is unreachable).
    assert rep1.worst_case_cycles == 7
    assert rep1.min_path_cycles <= 5 <= rep1.worst_case_cycles

    # Same wheel [0,1,2,0,3] with div=0 two-step loop: min = 2 slots = 5 clks, worst = 3 slots = 8 clks
    src_div0 = src_div1.replace("div=1", "div=0").replace("toggle p0;", "drive p0=1; drive p0=0;")
    comp0 = compile_protocol(src_div0, wheel_override=[0, 1, 2, 0, 3])
    rep0 = comp0.timing_reports[0]
    assert comp0.threads[0].div == 0
    assert rep0.min_path_cycles == 5
    assert rep0.worst_case_cycles == 8


def test_regression_bug_tv_03_oversample_nonuniform_exact_span():
    """BUG-TV-03: oversample tick-grid check uses exact circular wheel span instead of floored wheel_d."""
    src_exact = """
    protocol BUG_TV03_EXACT {
        clock 60 MHz;
        pins {
            p0: uio[0] input;
            p1: uio[1] push_pull init=0;
            p2: uio[2] push_pull init=0;
            p3: uio[3] push_pull init=0;
        }
        thread t0 [mode=rx, bits=8, order=lsb, autopush, oversample=4] {
            loop {
                at_rate 2.142857 MHz {
                    delay 3 ticks;
                    shift_in p0;
                }
            }
        }
        thread t1 [mode=tx, bits=8, order=msb] { loop { toggle p1; } }
        thread t2 [mode=tx, bits=8, order=msb] { loop { toggle p2; } }
        thread t3 [mode=tx, bits=8, order=msb] { loop { toggle p3; } }
    }
    """
    # wheel [0,1,2,0,3,1,2] has t0 gaps=[3,4] (avg=3.5 clks/slot); div=1, os=4 => 8 slots = exact 28 clks/bit (0.00% err)
    comp = compile_protocol(src_exact, wheel_override=[0, 1, 2, 0, 3, 1, 2])
    rep = comp.timing_reports[0]
    assert rep.achieved_cycles == 28
    assert rep.min_path_cycles == 28
    assert rep.worst_case_cycles == 28
    assert abs(rep.error_pct) < 0.01
    assert rep.two_sided_ok is True

    # Outward soundness check: 2.5 MHz (24 clks/bit) must be REJECTED (old floored wheel_d=3 falsely thought 24==24!)
    with pytest.raises(TimingError):
        compile_protocol(src_exact.replace("2.142857 MHz", "2.5 MHz"), wheel_override=[0, 1, 2, 0, 3, 1, 2])


def test_regression_nonuniform_wheel_div_gt0_phase_exact_rx_step_bound():
    """Non-uniform wheel div>0 RX step bound: gaps=[1,5] incurs 0 if_killed_by_ex flushes (270 clks -> reject),
    while gaps=[4,2]/[2,4] phase-locks into exact [288, 292] clks/bit (within +/-2% of 289.72 clks)."""
    from v02.compiler.frontend import parse_bproto
    from v02.compiler.ir import lower_protocol
    from v02.compiler.scheduler import schedule_thread, solve_tdm_wheel
    from v02.compiler.timing_verifier import (
        _compute_region_phase_bounds,
        _wheel_max_flush_slots,
        verify_and_finalize_thread,
    )

    assert _wheel_max_flush_slots([1, 5], div=8) == 0
    assert _wheel_max_flush_slots([2, 4], div=8) == 1
    assert _wheel_max_flush_slots([4, 2], div=8) == 1

    src = """
    protocol NONUNIF_RX_207K {
        clock 60 MHz;
        bitrate 207100 bps;
        pins {
            tx: uio[0] push_pull init=1;
            rx: uio[1] input;
        }
        thread async_tx [mode=tx, bits=6, order=msb, autopull] {
            wait_tx;
            pull;
            do {
                drive tx=0;
                repeat 6 {
                    at_rate 207100 bps {
                        shift_out tx;
                    }
                }
                drive tx=1;
            } while tsr_has;
            halt;
        }
        thread async_rx [mode=rx, bits=6, order=msb, autopush, oversample=10] {
            loop {
                wait_low rx;
                delay 13 ticks;
                repeat 6 {
                    at_rate 207100 bps {
                        shift_in rx;
                    }
                }
                wait_high rx;
            }
        }
    }
    """

    # 1. All 5 cyclic-representative wheels where RX (tid=1) has gaps=[1,5]:
    #    No slot exists at clock offset +2, so div>0 if_killed_by_ex NEVER fires.
    #    Old verifier falsely added +1 flush/branch (reporting 294 clks while RTL ran at 270 clks).
    for bad_wheel in (
        [0, 1, 1, 0, 2, 2],
        [0, 1, 1, 2, 2, 2],
        [0, 2, 1, 1, 2, 2],
        [0, 2, 2, 1, 1, 2],
        [0, 2, 2, 2, 1, 1],
    ):
        with pytest.raises(TimingError):
            compile_protocol(src, wheel_override=bad_wheel, strict_rate_tol_pct=2.0)

    # 2. Direct verifier check: even if a caller forces div=8 on gaps=[1,5], phase-exact
    #    evaluation computes exact [270, 270] clks (-6.81%) and rejects it cleanly.
    from v02.compiler.ir import validate_pins
    from v02.compiler.lut_synth import synthesize_frontend

    ast = parse_bproto(src)
    pins = validate_pins(ast, src)
    tids = {td.name: i for i, td in enumerate(ast.threads)}
    fe = synthesize_frontend(ast, pins, tids, src)
    pir = lower_protocol(ast, fe, pins, tids, src)
    wsol = solve_tdm_wheel(pir, wheel_override=[0, 1, 2, 0, 2, 1], strict_rate_tol_pct=2.0)
    st_rx = schedule_thread(pir.threads[1], wsol, ast.clock_hz, ast.bitrate_hz)
    assert st_rx.div == 8
    r_start = next(i for i, it in enumerate(st_rx.items) if it.kind == "rate_start")
    r_end = next(i for i, it in enumerate(st_rx.items) if it.kind == "rate_end")
    sub_rx = st_rx.items[r_start + 1 : r_end]
    assert _compute_region_phase_bounds(sub_rx, [1, 5], 8)[:3] == (270, 270, 270)
    assert _compute_region_phase_bounds(sub_rx, [4, 2], 8)[:3] == (288, 288, 292)

    st_rx.wheel = [0, 1, 1, 0, 2, 2]
    st_rx.d_min = 1
    st_rx.d_max = 5
    st_rx.wheel_gaps = [1, 5]
    with pytest.raises(TimingError, match="270 cycles"):
        verify_and_finalize_thread(pir.threads[1], st_rx, pir, strict_rate_tol_pct=2.0)

    # 3. Valid gaps=[4,2] wheel [0,1,2,0,2,1]: compiles cleanly and reports exact phase span [288, 292]
    comp_ok = compile_protocol(src, wheel_override=[0, 1, 2, 0, 2, 1], strict_rate_tol_pct=2.0)
    rx_rep = next(r for r in comp_ok.timing_reports if r.tid == 1)
    assert rx_rep.min_path_cycles == 288
    assert rx_rep.worst_case_cycles == 292
    assert rx_rep.achieved_cycles == 292
    assert rx_rep.two_sided_ok is True


def test_staged_hiz_two_pins_lane1_deferred_no_early_oe():
    """Two init=hiz push_pull pins: Lane-1 drive is deferred onto enable_oe b (never early SS_L1_1)."""
    src = """
    protocol P {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=hiz;
            b: uio[1] push_pull init=hiz;
        }
        thread t [mode=tx, bits=1, div=0] {
            drive a=1; drive b=1; delay 4 ticks;
            enable_oe a; delay 4 ticks;
            enable_oe b; delay 4 ticks; halt;
        }
    }
    """
    comp = compile_protocol(src)
    th = comp.threads[0]
    assert th.lane_map == {0: "a", 1: "b"}
    assert th.lanecfg == 0x0
    dis = th.disassembly
    assert len(dis) == 4, f"Unexpected bundle count: {dis}"
    # PC0 must stage a=1 only and MUST NOT emit SS_L1_1 while b is Hi-Z
    assert "tx=C1" in dis[0] and "ss=L1_1" not in dis[0], f"Early SS_L1_1 on PC0: {dis}"
    # PC1 enables a only (1Z); b stays Hi-Z
    assert "oe=L0_DRV" in dis[1] and "ss=L1_1" not in dis[1], f"Early SS_L1_1 on PC1: {dis}"
    # PC2 fuses staged b=1 + enable_oe b into SS_L1_1 (no redundant OE_L1_DRV)
    assert "ss=L1_1" in dis[2] and "oe=L1_DRV" not in dis[2], f"Expected fused ss=L1_1 on PC2: {dis}"
    assert "halt" in dis[3]

    # Simultaneous `enable_oe a, b;` splits OE_DIFF_DRV into same-cycle OE_L0_DRV + SS_L1_1
    src_diff = """
    protocol P_DIFF {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=hiz;
            b: uio[1] push_pull init=hiz;
        }
        thread t [mode=tx, bits=1, div=0] {
            drive a=1; drive b=1; delay 4 ticks;
            enable_oe a, b; delay 4 ticks; halt;
        }
    }
    """
    comp_diff = compile_protocol(src_diff)
    dis_diff = comp_diff.threads[0].disassembly
    assert "tx=C1" in dis_diff[0] and "ss=L1_1" not in dis_diff[0], f"Early SS_L1_1 on PC0: {dis_diff}"
    assert "oe=L0_DRV" in dis_diff[1] and "ss=L1_1" in dis_diff[1], f"Expected fused oe=L0_DRV ss=L1_1: {dis_diff}"

    # Post-tristate linear staging on Lane 1 also defers cleanly
    src_tri = """
    protocol P_TRI {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
        }
        thread t [div=0] {
            enable_oe a;
            tristate b;
            drive b=1; delay 4 ticks;
            enable_oe b; delay 4 ticks; halt;
        }
    }
    """
    comp_tri = compile_protocol(src_tri)
    dis_tri = comp_tri.threads[0].disassembly
    hiz_idx = next(i for i, ln in enumerate(dis_tri) if "oe=L1_HIZ" in ln)
    ss_idx = next(i for i, ln in enumerate(dis_tri) if "ss=L1_1" in ln)
    assert ss_idx > hiz_idx and "dly=4" in dis_tri[hiz_idx], f"Post-tristate staging not deferred: {dis_tri}"

    # Linear Hi-Z toggle on Lane 1 defers SS_L1_TOG onto enable_oe b
    src_tog = """
    protocol P_TOG {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=hiz;
            b: uio[1] push_pull init=hiz;
        }
        thread t [div=0] {
            enable_oe a;
            toggle b; delay 4 ticks;
            enable_oe b; halt;
        }
    }
    """
    comp_tog = compile_protocol(src_tog)
    dis_tog = comp_tog.threads[0].disassembly
    assert "ss=L1_TOG" not in dis_tog[0], f"Early SS_L1_TOG on PC0: {dis_tog}"
    assert "ss=L1_TOG" in dis_tog[1], f"Expected deferred SS_L1_TOG at enable_oe b: {dis_tog}"


def test_staged_hiz_sideset_fail_closed_maybe_hiz_and_non_deferrable():
    """Fail-closed PinSafetyError on MAYBE_HIZ, non-dominating, non-deferrable, or Lane-3 Hi-Z side-set."""
    bad_cases = [
        # Forward-branch MAYBE_HIZ (init=hiz, one arm enables)
        """
        protocol P1 {
            clock 60 MHz;
            pins { sel: ui[0] input; a: uio[0] push_pull init=hiz; b: uio[1] push_pull init=hiz; }
            thread t [div=0] {
                enable_oe a;
                if pin_high sel { enable_oe b; }
                drive b=1; halt;
            }
        }
        """,
        # Forward-branch MAYBE_HIZ (init=0, one arm tristates)
        """
        protocol P2 {
            clock 60 MHz;
            pins { sel: ui[0] input; a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }
            thread t [div=0] {
                enable_oe a;
                if pin_high sel { tristate b; }
                drive b=1; halt;
            }
        }
        """,
        # Forward-branch MAYBE_HIZ with toggle (SS_L1_TOG)
        """
        protocol P3 {
            clock 60 MHz;
            pins { sel: ui[0] input; a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }
            thread t [div=0] {
                enable_oe a;
                if pin_high sel { tristate b; }
                toggle b; halt;
            }
        }
        """,
        # Non-dominating staged drive (only one branch stages before joined enable_oe)
        """
        protocol P4 {
            clock 60 MHz;
            pins { sel: ui[0] input; a: uio[0] push_pull init=hiz; b: uio[1] push_pull init=hiz; }
            thread t [div=0] {
                enable_oe a;
                if pin_high sel { drive b=1; }
                enable_oe b; halt;
            }
        }
        """,
        # Staged drive while Hi-Z that never reaches enable_oe
        """
        protocol P5 {
            clock 60 MHz;
            pins { a: uio[0] push_pull init=hiz; b: uio[1] push_pull init=hiz; }
            thread t [div=0] {
                enable_oe a; tristate b;
                drive b=1; halt;
            }
        }
        """,
        # Intervening drive on Lane 1 before enable_oe
        """
        protocol P6 {
            clock 60 MHz;
            pins { a: uio[0] push_pull init=hiz; b: uio[1] push_pull init=hiz; }
            thread t [div=0] {
                enable_oe a;
                drive b=1; drive b=0; delay 4 ticks;
                enable_oe b; halt;
            }
        }
        """,
        # Loop-carried MAYBE_HIZ (iter 1 Hi-Z, iter 2+ enabled)
        """
        protocol P7 {
            clock 60 MHz;
            pins { a: uio[0] push_pull init=hiz; b: uio[1] push_pull init=hiz; }
            thread t [div=0] {
                enable_oe a;
                loop { drive b=1; delay 2 ticks; enable_oe b; }
            }
        }
        """,
        # Lane 3 side-set (SS_L3_1) while init=hiz (hardware has no enable_oe for lane 3)
        """
        protocol P8 {
            clock 60 MHz;
            pins {
                p0: uio[0] push_pull init=0;
                p1: uio[1] push_pull init=0;
                p2: uio[2] push_pull init=hiz;
                p3: uio[3] push_pull init=0;
            }
            thread t [div=0] {
                drive p0=1; drive p1=1; drive p2=1; drive p3=1; halt;
            }
        }
        """,
    ]
    for idx, src in enumerate(bad_cases):
        with pytest.raises(PinSafetyError, match="OE=1"):
            compile_protocol(src)


def test_already_enabled_lane1_and_lane3_sideset_compiles_cleanly():
    """Already-enabled Lane-1 and Lane-3 side-set drives/toggles and clean re-tristated loops compile cleanly."""
    src_en = """
    protocol P_EN {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=0;
            b: uio[1] push_pull init=0;
            c: uio[2] push_pull init=0;
            d: uio[3] push_pull init=0;
        }
        thread t [div=0] {
            enable_oe a;
            enable_oe b;
            drive a=1; drive b=1; drive c=1; drive d=1;
            delay 4 ticks;
            toggle b; drive c=0; drive d=0; halt;
        }
    }
    """
    comp_en = compile_protocol(src_en)
    assert comp_en.threads[0].lane_map[1] == "b"
    assert any("ss=L1_1" in ln for ln in comp_en.threads[0].disassembly)
    assert any("ss=L1_TOG" in ln for ln in comp_en.threads[0].disassembly)
    assert any("ss=L3_1" in ln for ln in comp_en.threads[0].disassembly)

    # Clean loop where Lane-1 pin is re-tristated every iteration -> DEFINITELY_HIZ on every loop entry
    src_loop = """
    protocol P_LOOP_HIZ {
        clock 60 MHz;
        pins {
            a: uio[0] push_pull init=hiz;
            b: uio[1] push_pull init=hiz;
        }
        thread t [div=0] {
            enable_oe a;
            loop { drive b=1; delay 2 ticks; enable_oe b; delay 2 ticks; tristate b; }
        }
    }
    """
    comp_loop = compile_protocol(src_loop)
    dis_loop = comp_loop.threads[0].disassembly
    assert any("ss=L1_1" in ln for ln in dis_loop)
    assert not any("oe=L1_DRV" in ln for ln in dis_loop)


# =============================================================================
# 15. v0.3.6 Adversarial Audit Regressions (Track F1)
# =============================================================================
def test_regression_bug_p2b_comp_01_no_double_absorb_2tick_pulse_branch():
    """BUG-P2B-COMP-01: 2-tick pulse followed by trailing branch must never double-absorb into 1 slot."""
    src = """
    protocol P_PULSE2_BR {
        clock 60 MHz;
        pins { p0: uio[0] push_pull init=0; din: uio[2] input; }
        thread t0 [mode=tx, bits=8, order=msb, div=0] {
            pulse p0=1 for 2 ticks;
            if pin_high din { drive p0=0; } else { drive p0=1; }
            halt;
        }
    }
    """
    comp = compile_protocol(src, wheel_override=[0, 1, 2, 3])
    dis = comp.threads[0].disassembly
    # Word 0 holds the pulse (dly=0 after branch slot absorption) and MUST NOT absorb jpin into Word 0!
    assert ("tx=C1" in dis[0] or "ss=L1_1" in dis[0]) and "jpin" not in dis[0], (
        f"2-tick pulse double-absorbed trailing jpin: {dis}"
    )
    assert "jpin" in dis[1], f"Expected trailing jpin on Word 1: {dis}"


def test_regression_bug_p2a_01_03_04_staged_out_hiz_preservation():
    """BUG-P2A-01/03/04: cur_staged_out init, dynamic repeat, and RPT dry-run fallback preserve enable_oe/drive separation."""
    # BUG-P2A-01: default push_pull (p.init is None, init_oe=1) + bidir init=0 (int 0)
    src_init = """
    protocol P_P2A01 {
        clock 60 MHz;
        pins { a: uio[0] push_pull; b: uio[1] push_pull; }
        thread t0 { tristate a; enable_oe a; drive a=1; drive b=1; halt; }
    }
    """
    dis_init = compile_protocol(src_init).threads[0].disassembly
    assert not any("tx=C1" in ln and "oe=L0_DRV" in ln for ln in dis_init), f"BUG-P2A-01 packed enable_oe+drive: {dis_init}"

    # BUG-P2A-03: dynamic repeat n
    src_dyn = """
    protocol P_P2A03 {
        clock 60 MHz;
        pins { a: uio[0] push_pull init=hiz; }
        thread t0 {
            counter n[X] = 3;
            repeat n { enable_oe a; drive a=1; drive a=0; tristate a; }
            halt;
        }
    }
    """
    dis_dyn = compile_protocol(src_dyn).threads[0].disassembly
    assert not any("tx=C1" in ln and "oe=L0_DRV" in ln for ln in dis_dyn), f"BUG-P2A-03 packed in dynamic repeat: {dis_dyn}"

    # BUG-P2A-04: can_try_rpt dry-run fallback restores Hi-Z/staged state
    src_fb = """
    protocol P_P2A04 {
        clock 60 MHz;
        pins { a: uio[0] push_pull init=hiz; b: uio[1] push_pull; in0: ui[0] input; }
        thread t0 {
            drive a=0;
            repeat 1 {
                enable_oe a;
                drive a=1;
                if pin_high in0 { drive b=1; } else { drive b=0; }
            }
            halt;
        }
    }
    """
    dis_fb = compile_protocol(src_fb).threads[0].disassembly
    assert not any("tx=C1" in ln and "oe=L0_DRV" in ln for ln in dis_fb), f"BUG-P2A-04 dry-run polluted fallback: {dis_fb}"


def test_regression_bug_p2a_02_no_collateral_tristate_lane2():
    """BUG-P2A-02: single-pin tristate on Lane 2 with other active driven lanes must fail closed (never OE_ALL_HIZ)."""
    src = """
    protocol P_P2A02 {
        clock 60 MHz;
        pins {
            p0: uio[0] push_pull init=1;
            p1: uio[1] push_pull init=1;
            p2: uio[2] bidir init=1;
        }
        thread main {
            pull; shift_out p0; toggle p1; shift_in p2; tristate p2; drive p0=0; halt;
        }
    }
    """
    with pytest.raises(ResourceError, match="tristate unsupported"):
        compile_protocol(src)


def test_regression_bug_p2a_06_no_rpt_hoist_outside_at_rate():
    """BUG-P2A-06: repeat inside at_rate must never hoist FLOW_RPT onto a bundle before rate_start."""
    src_reject = """
    protocol P_P2A06_REJ {
        clock 60 MHz;
        pins { sig: uio[0] push_pull init=0; aux: uio[2] push_pull init=0; }
        thread main [step_rate=3 MHz] {
            drive aux=1;
            at_rate 674157 Hz {
                repeat 4 { toggle sig; }
            }
            halt;
        }
    }
    """
    with pytest.raises(TimingError, match="requires 100 cycles"):
        compile_protocol(src_reject, wheel_override=[0, 1, 2, 3])

    comp = compile_protocol(src_reject.replace("674157 Hz", "600000 Hz"), wheel_override=[0, 1, 2, 3])
    dis = comp.threads[0].disassembly
    assert "rpt" not in dis[0], f"FLOW_RPT hoisted outside at_rate into preceding drive aux=1: {dis}"
    assert comp.timing_reports[0].achieved_cycles == 100


def test_regression_bug_p2b_safety_and_hostile_bounds():
    """BUG-P2B-SAFETY-01 & BUG-P2B-CRASH-01..03: electrical safety, hostile rates/overrides/wheel/JSON fail closed."""
    from v02.compiler import CompiledProtocol, CompilerError, ParseError

    # Open-drain & uo electrical safety
    for bad_src in [
        "protocol P { pins { p0: uio[0] open_drain init=1; } thread t0 { drive p0=0; halt; } }",
        "protocol P { pins { p0: uio[0] open_drain; } thread t0 { enable_oe p0; halt; } }",
        "protocol P { pins { p0: uio[0] open_drain; p1: uio[1] open_drain; } thread t0 { drive_diff j p0, p1; halt; } }",
        "protocol P { pins { p0: uio[0] open_drain; p1: uio[1] open_drain; } thread t0 { pull; shift_out_manchester p0, p1; halt; } }",
        "protocol P { pins { p0: uo[0] input; } thread t0 { halt; } }",
        "protocol P { pins { p0: uo[0] push_pull init=0; } thread t0 { shift_in p0; halt; } }",
        "protocol P { pins { p0: uo[0] push_pull init=0; } thread t0 { wait_high p0; halt; } }",
    ]:
        with pytest.raises(PinSafetyError):
            compile_protocol(bad_src)

    # Zero/negative/NaN/Inf rates, impossible ceilings, bad delays/pulses/sustain/dup DMA
    base = "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull init=0; } thread t0 { drive p0=1; halt; } }"
    for kwargs in [
        {"clock_override": 0.0},
        {"clock_override": -60e6},
        {"clock_override": float("nan")},
        {"clock_override": float("inf")},
        {"bitrate_override": 0.0},
        {"bitrate_override": -1e6},
        {"bitrate_override": float("nan")},
        {"bitrate_override": float("inf")},
        {"wheel_override": [-1, 0]},
        {"wheel_override": [0, 4]},
        {"wheel_override": [0.5, 0]},
        {"wheel_override": ["0", 0]},
        {"wheel_override": [0, None]},
    ]:
        with pytest.raises(CompilerError):
            compile_protocol(base, **kwargs)

    for bad_src in [
        "protocol P { clock 0 Hz; pins { p0: uio[0] push_pull; } thread t0 { halt; } }",
        "protocol P { clock 60 MHz; bitrate 0 bps; pins { p0: uio[0] push_pull; } thread t0 { halt; } }",
        "protocol P { clock 60 MHz; bit_time 0 ns; pins { p0: uio[0] push_pull; } thread t0 { halt; } }",
        "protocol P { clock 60 MHz; bitrate 200 MHz; pins { p0: uio[0] push_pull; } thread t0 { halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 { at_rate 0 Hz { drive p0=1; } halt; } }",
        "protocol P { clock 60 MHz; bitrate 10 MHz; pins { p0: uio[0] push_pull; } thread t0 [oversample=0] { halt; } }",
        "protocol P { clock 60 MHz; bitrate 10 MHz; pins { p0: uio[0] push_pull; } thread t0 [oversample=9999] { halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 [step_rate=0 Hz] { halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 [step_rate=200 MHz] { halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 { delay 0 ticks; halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 { delay 0 ns; halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 { delay 0 cycles; halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 { pulse p0=1 for 0 ns; halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 { pulse p0=1 for 1 ns; halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } trigger tr0 = p0 sustain 0; thread t0 { halt; } }",
        "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } dma d0 [ch=0] { thread=t0; dir=sram_to_tx; sram=be; base=0; len=4; } dma d0 [ch=1] { thread=t0; dir=rx_to_sram; sram=be; base=16; len=4; } thread t0 { halt; } }",
    ]:
        with pytest.raises((CompilerError, ParseError)):
            compile_protocol(bad_src)

    # Malformed CompiledProtocol JSON raises ValueError (not AttributeError)
    with pytest.raises(ValueError):
        CompiledProtocol.from_json('{"name": "x", "wheel": [0], "threads": "bad"}')


# =============================================================================
# 16. v0.3.7 FLOW_RPT Loop-Padding Regressions
# =============================================================================
def test_regression_repeat_at_rate_padding_stays_inside_rpt_body():
    """Padding an `at_rate` inside `repeat` must stretch `dly` / grow `FLOW_RPT` body_len (never leak NOPs outside)."""
    from v02.verif.fuzz_compiler_adversarial_v036 import simulate_compiled_rtl_exact

    def _edge_deltas(cp):
        sim = simulate_compiled_rtl_exact(cp, max_cycles=10000)
        edges = []
        prev = sim.uio_out_trace[0] & 1
        for cyc in range(1, len(sim.uio_out_trace)):
            cur = sim.uio_out_trace[cyc] & 1
            if cur != prev:
                edges.append(cyc)
                prev = cur
        return [edges[i + 1] - edges[i] for i in range(len(edges) - 1)]

    # 1. 51-clk strict-tolerance loop on [0,1,2,3] -> stretches dly inside body -> exact 52 clks/bit
    # 2. 67-clk strict-tolerance loop on [0,1,2,3] -> dly already 7 -> inserts nop inside body & grows body_len -> 68 clks
    # 3. 50-clk on [0,1,2] -> 51 clks; 55-clk and 71-clk on [0,1,2,3,1,2,3,1] -> 56 and 72 clks
    for wheel, wanted_clks, exp_clks in [
        ([0, 1, 2, 3], 51, 52),
        ([0, 1, 2, 3], 67, 68),
        ([0, 1, 2], 50, 51),
        ([0, 1, 2, 3, 1, 2, 3, 1], 55, 56),
        ([0, 1, 2, 3, 1, 2, 3, 1], 71, 72),
    ]:
        hz = 60_000_000.0 / wanted_clks
        src = f"""
        protocol P_RPT_PAD_{wanted_clks} {{
            clock 60 MHz;
            pins {{ sig: uio[0] push_pull init=0; }}
            thread main [step_rate=60 MHz] {{
                repeat 6 {{
                    at_rate {hz:.6f} Hz {{
                        toggle sig;
                    }}
                }}
                halt;
            }}
        }}
        """
        cp = compile_protocol(src, wheel_override=wheel, strict_rate_tol_pct=2.0)
        assert cp.timing_reports[0].achieved_cycles == exp_clks
        deltas = _edge_deltas(cp)
        assert len(deltas) == 5 and all(d == exp_clks for d in deltas), (
            f"wheel={wheel} wanted={wanted_clks}: expected 5x {exp_clks}, got {deltas} (dis={cp.threads[0].disassembly})"
        )


def test_regression_repeat_multi_at_rate_trailing_ops_and_outer_at_rate():
    """Multi-step `repeat { at_rate; at_rate }`, trailing ops, >8-word fallback, dynamic fail-closed, and outer `at_rate { repeat }`."""
    from v02.verif.fuzz_compiler_adversarial_v036 import simulate_compiled_rtl_exact

    def _pin_edges(cp, bit=0, max_cycles=10000):
        sim = simulate_compiled_rtl_exact(cp, max_cycles=max_cycles)
        edges = []
        prev = (sim.uio_out_trace[0] >> bit) & 1
        for cyc in range(1, len(sim.uio_out_trace)):
            cur = (sim.uio_out_trace[cyc] >> bit) & 1
            if cur != prev:
                edges.append((cyc, cur))
                prev = cur
        return edges

    # 1. >8-word padded 2-step repeat cleanly falls back to X/Y counter loop with 10 exact edges 60 clks apart
    src_2step_60 = """
    protocol P_RPT_2STEP_60 {
        clock 60 MHz;
        pins { sck: uio[0] push_pull init=0; }
        thread main [step_rate=60 MHz] {
            repeat 5 {
                at_rate 1 MHz { drive sck = 1; }
                at_rate 1 MHz { drive sck = 0; }
            }
            halt;
        }
    }
    """
    cp_60 = compile_protocol(src_2step_60)
    assert cp_60.threads[0].div == 0
    assert cp_60.threads[0].reg_loops_used == 1 and cp_60.threads[0].rpt_loops_used == 0
    e60 = _pin_edges(cp_60, 0)
    d60 = [e60[i + 1][0] - e60[i][0] for i in range(len(e60) - 1)]
    assert len(e60) == 10 and all(d == 60 for d in d60), f"Expected 10 edges 60 clks apart, got {len(e60)} edges, deltas={d60}"

    # 2. <=8-word padded 2-step repeat stays in FLOW_RPT with updated body_len and exact edge spacing
    src_2step_30 = src_2step_60.replace("1 MHz", "2 MHz")
    cp_30 = compile_protocol(src_2step_30)
    assert cp_30.threads[0].rpt_loops_used == 1
    e30 = _pin_edges(cp_30, 0)
    d30 = [e30[i + 1][0] - e30[i][0] for i in range(len(e30) - 1)]
    assert len(e30) == 10 and all(d == 30 for d in d30), f"Expected 10 edges 30 clks apart, got {len(e30)} edges, deltas={d30}"

    # 3. `repeat` with `at_rate` + trailing `toggle` keeps trailing op inside loop body (both <=8 and >8 words)
    for rate_str in ("1 MHz", "500 kHz"):
        src_trail = f"""
        protocol P_RPT_TRAIL {{
            clock 60 MHz;
            pins {{ a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; }}
            thread main [step_rate=60 MHz] {{
                repeat 5 {{
                    at_rate {rate_str} {{ toggle a; }}
                    toggle b;
                }}
                halt;
            }}
        }}
        """
        cp_tr = compile_protocol(src_trail)
        ea = _pin_edges(cp_tr, 0)
        eb = _pin_edges(cp_tr, 1)
        assert len(ea) == 5 and len(eb) == 5, f"rate={rate_str}: lost trailing edges ea={len(ea)}, eb={len(eb)}"

    # 4. Dynamic `repeat n { at_rate ... }` pads inside FLOW_RPT when <=8 words and fails closed with TimingError when >8
    src_dyn_ok = """
    protocol P_DYN_RPT_OK {
        clock 60 MHz;
        pins { sig: uio[0] push_pull init=0; }
        thread main [step_rate=60 MHz] {
            counter n[X] = 4;
            repeat n { at_rate 3 MHz { toggle sig; } }
            halt;
        }
    }
    """
    cp_dyn = compile_protocol(src_dyn_ok)
    ed = _pin_edges(cp_dyn, 0)
    dd = [ed[i + 1][0] - ed[i][0] for i in range(len(ed) - 1)]
    assert len(ed) == 4 and all(d == 20 for d in dd), f"Dynamic repeat expected 4 edges 20 clks apart, got {dd}"

    with pytest.raises(TimingError, match="repeat body only has room"):
        compile_protocol(src_dyn_ok.replace("3 MHz", "500 kHz"))

    # 5. Invariant (BUG-P2A-05/06): outer `at_rate { repeat { ... } }` must NEVER stretch inner FLOW_RPT body bundles
    src_outer = """
    protocol P_OUTER_AT_RATE_INNER_RPT {
        clock 60 MHz;
        pins { sig: uio[0] push_pull init=0; done: uio[1] push_pull init=0; }
        thread main [step_rate=60 MHz] {
            at_rate 2 MHz {
                repeat 4 { toggle sig; }
            }
            drive done = 1;
            halt;
        }
    }
    """
    cp_out = compile_protocol(src_outer, wheel_override=[0, 1, 2, 3])
    esig = _pin_edges(cp_out, 0)
    dsig = [esig[i + 1][0] - esig[i][0] for i in range(len(esig) - 1)]
    assert dsig == [4, 4, 4], f"Outer at_rate stretched inner FLOW_RPT body! deltas={dsig}"
    assert cp_out.timing_reports[0].achieved_cycles == 28


def test_v04_transactional_dma_helpers():
    """Verify v0.4 transactional HOLD/KEEP/UNDO CSR constants and CompiledDma helpers."""
    from v02.compiler.ir import CompiledDma

    assert D.EXT2_DMA_TXN_HOLD == (1 << 8)
    assert D.EXT2_DMA_TXN_KEEP == (1 << 9)
    assert D.EXT2_DMA_TXN_UNDO == (1 << 10)
    assert D.EXT2_DMA_TXN_RESUME == (1 << 11)
    assert D.EXT2_DMA_STAT_TXN_UNDONE == (1 << 11)
    assert D.EXT2_DMA_STAT_TXN_HELD == (1 << 12)
    assert D.dma_ctrl_csr(0) == D.CSR_BASE + D.EXT2_DMA_CTRL
    assert D.dma_ctrl_csr(1) == D.CSR_BASE + D.EXT2_DMA1_CTRL

    ctrl = D.pack_dma_ctrl(start=1, direction=1, tid=2, sram_sel=0, txn_hold=1)
    assert ctrl == (1 | (1 << 2) | (2 << 3) | D.EXT2_DMA_TXN_HOLD)
    ctrl_res = D.pack_dma_ctrl(start=1, txn_resume=1)
    assert ctrl_res == (1 | D.EXT2_DMA_TXN_RESUME)

    d0 = CompiledDma(channel=0, name="rx0", ctrl=ctrl, base=0x100, length=4, summary="rx0")
    d1 = CompiledDma(channel=1, name="rx1", ctrl=ctrl, base=0x140, length=8, summary="rx1")
    assert d0.txn_hold_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_HOLD)
    assert d0.txn_keep_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_KEEP)
    assert d0.txn_undo_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_UNDO)
    assert d0.txn_resume_write() == (D.EXT2_DMA_CTRL, 1 | D.EXT2_DMA_TXN_RESUME)
    assert d0.txn_undo_resume_write() == (D.EXT2_DMA_CTRL, D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME)
    assert d1.txn_hold_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_HOLD)
    assert d1.txn_keep_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_KEEP)
    assert d1.txn_undo_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_UNDO)
    assert d1.txn_resume_write() == (D.EXT2_DMA1_CTRL, 1 | D.EXT2_DMA_TXN_RESUME)
    assert d1.txn_undo_resume_write() == (D.EXT2_DMA1_CTRL, D.EXT2_DMA_TXN_UNDO | D.EXT2_DMA_TXN_RESUME)


def test_v0310_bug3_uneven_wheel_first_bit_strict_rate_tol():
    """v0.3.10 Bug 3: uneven-wheel first-bit short period sets two_sided_ok=False and raises TimingError under strict_rate_tol_pct."""
    import random as _rand

    # 1. Exact shares 5:2 uneven wheel [0,0,0,1,0,0,1] (gaps=[1,1,2,1,2]):
    #    div=11 two-step loop gives 34 clks on first iteration (entry phase 1/3) and 35 clks steady-state (-2.86% > 2.0%).
    src_5_2 = """
    protocol UNEVEN_5_2_FIRST_BIT {
        clock 60 MHz;
        pins { p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, div=11] {
            loop {
                at_rate 1714285.714 Hz {
                    drive p0=1;
                    drive p0=0;
                }
            }
        }
        thread t1 [mode=tx, bits=8, order=msb] { loop { toggle p1; } }
    }
    """
    comp_ns = compile_protocol(src_5_2, wheel_override=[0, 0, 0, 1, 0, 0, 1], strict_rate_tol_pct=None)
    rep = comp_ns.timing_reports[0]
    assert rep.min_path_cycles == 34
    assert rep.achieved_cycles == 35
    assert rep.two_sided_ok is False, "two_sided_ok must be False when first-bit min_path_cycles violates 2% tol!"
    with pytest.raises(TimingError, match="two-sided exact-rate"):
        compile_protocol(src_5_2, wheel_override=[0, 0, 0, 1, 0, 0, 1], strict_rate_tol_pct=2.0)

    # 2. 9 random seeds of strict loops across uneven wheels: 0 false `two_sided_ok=True` leaks!
    uneven_wheels = [
        [0, 0, 0, 1, 0, 0, 1],
        [0, 1, 0, 2, 3],
        [0, 0, 1, 0, 1, 2],
        [0, 1, 0, 1, 2, 0, 2],
        [0, 0, 1, 2, 0, 1, 2, 3],
    ]
    false_leaks = 0
    checked = 0
    for seed in range(9):
        rng = _rand.Random(0x0310B3 + seed)
        w = uneven_wheels[seed % len(uneven_wheels)]
        n_tids = max(w) + 1
        div_val = rng.choice([0, 2, 5, 7, 11, 14])
        op_body = rng.choice(["drive p0=1; drive p0=0;", "drive p0=0; drive p0=1;"])
        # Target slightly above steady-state or exact steady-state on uneven wheel
        pin_decls = "\n".join(f"            p{k}: uio[{k}] push_pull init=0;" for k in range(n_tids))
        bg_thrs = "\n".join(
            f"        thread t{k} [mode=tx, bits=8, order=msb] {{ loop {{ toggle p{k}; }} }}"
            for k in range(1, n_tids)
        )
        # First probe steady achieved_cycles on a loose rate so we can target exact steady-state!
        probe_src = f"""
        protocol UNEVEN_PROBE_{seed} {{
            clock 60 MHz;
            pins {{
{pin_decls}
            }}
            thread t0 [mode=tx, bits=8, order=msb, div={div_val}] {{
                loop {{ at_rate 100000 Hz {{ {op_body} }} }}
            }}
{bg_thrs}
        }}
        """
        c_probe = compile_protocol(probe_src, wheel_override=w)
        steady_clks = c_probe.timing_reports[0].achieved_cycles
        target_hz = 60_000_000.0 / float(steady_clks)
        test_src = probe_src.replace("100000 Hz", f"{target_hz:.3f} Hz")
        c_ns = compile_protocol(test_src, wheel_override=w, strict_rate_tol_pct=None)
        r_ns = c_ns.timing_reports[0]
        min_err_pct = abs((r_ns.min_path_cycles - r_ns.target_cycles) / r_ns.target_cycles) * 100.0
        max_err_pct = abs(r_ns.error_pct)
        violates_2pct = max(min_err_pct, max_err_pct) > 2.0 + 1e-6
        checked += 1
        if violates_2pct:
            if r_ns.two_sided_ok is not False:
                false_leaks += 1
            with pytest.raises(TimingError, match="two-sided exact-rate"):
                compile_protocol(test_src, wheel_override=w, strict_rate_tol_pct=2.0)
        else:
            assert r_ns.two_sided_ok is True
            c_st = compile_protocol(test_src, wheel_override=w, strict_rate_tol_pct=2.0)
            assert c_st.timing_reports[0].two_sided_ok is True
    assert checked == 9
    assert false_leaks == 0, f"Detected {false_leaks} false two_sided_ok=True leaks across 9 uneven-wheel seeds!"


def test_v0310_bug4_cli_strict_rate_tol_and_underrun_warning(tmp_path, capsys):
    """v0.3.10 Bug 4: CLI `--strict-rate-tol` enforcement & clear warning on untimed `-66.7%` under-run."""
    from v02.compiler.cli import main as cli_main

    src_underrun = """
    protocol BUG4_UNDERRUN {
        clock 60 MHz;
        pins { sig: uio[0] push_pull init=0; }
        thread main [mode=tx, bits=8, order=msb] {
            repeat 5 {
                at_rate 600 kHz { toggle sig; }
                at_rate 200 kHz { toggle sig; }
            }
            halt;
        }
    }
    """
    bproto_path = tmp_path / "underrun.bproto"
    bproto_path.write_text(src_underrun, encoding="utf-8")

    # 1. Non-strict compile: second at_rate (-66.7%) emits WARN:UNDERRUN (never silent PASS!)
    comp = compile_protocol(src_underrun)
    assert len(comp.timing_reports) == 2
    assert comp.timing_reports[0].status == "PASS"
    assert comp.timing_reports[0].warning is None
    assert comp.timing_reports[1].status == "WARN:UNDERRUN"
    assert comp.timing_reports[1].error_pct == pytest.approx(-66.6667, abs=0.05)
    assert comp.timing_reports[1].warning is not None and "-66.67%" in comp.timing_reports[1].warning
    rep_text = comp.format_report()
    assert "[WARN:UNDERRUN]" in rep_text
    assert "[PASS] T0 (main) region#1" not in rep_text

    # 2. CLI without --strict-rate-tol: exits 0, shows [WARN:UNDERRUN] in report & warning on stderr
    rc_ok = cli_main([str(bproto_path), "--report"])
    captured = capsys.readouterr()
    assert rc_ok == 0
    assert "[WARN:UNDERRUN]" in captured.out
    assert "warning:" in captured.err and "-66.67%" in captured.err

    # 3. CLI with --strict-rate-tol 2.0: fails cleanly with exit code 1 & TimingError on stderr
    rc_strict = cli_main([str(bproto_path), "--strict-rate-tol", "2.0"])
    captured_st = capsys.readouterr()
    assert rc_strict == 1
    assert "two-sided exact-rate" in captured_st.err

    # 4. CLI rejects invalid negative --strict-rate-tol cleanly
    rc_bad = cli_main([str(bproto_path), "--strict-rate-tol", "-1.0"])
    captured_bad = capsys.readouterr()
    assert rc_bad == 1
    assert "invalid --strict-rate-tol" in captured_bad.err

    # 5. Exact-rate program with step_rate=60 MHz passes CLI --strict-rate-tol 2.0 cleanly with 0 warnings!
    src_exact = src_underrun.replace("[mode=tx, bits=8, order=msb]", "[mode=tx, bits=8, order=msb, step_rate=60 MHz]")
    exact_path = tmp_path / "exact.bproto"
    exact_path.write_text(src_exact, encoding="utf-8")
    rc_ex = cli_main([str(exact_path), "--strict-rate-tol", "2.0", "--report"])
    captured_ex = capsys.readouterr()
    assert rc_ex == 0
    assert "[WARN:UNDERRUN]" not in captured_ex.out
    assert "warning:" not in captured_ex.err


# =============================================================================
# 18. v0.3.12 Track E8 Domain-Predictor Compiler Bug Regressions
# =============================================================================
def test_regression_mixed_gap_dly_underdelay():
    """COMPILER-BUG-MIXED-GAP-DLY-UNDERDELAY: mixed-gap wheels (min_flush != max_flush) never fold phase-dependent dly>0."""
    from v02.compiler.scheduler import _wheel_dly_flush_bounds

    # Verify exact flush bounds: constant-flush wheels vs mixed-gap wheels
    assert _wheel_dly_flush_bounds([0, 1, 2], 0, 3, 3) == (0, 0)
    assert _wheel_dly_flush_bounds([0, 0, 1], 0, 1, 2) == (1, 1)
    assert _wheel_dly_flush_bounds([0, 1, 0, 2], 0, 2, 2) == (1, 1)
    assert _wheel_dly_flush_bounds([0, 1, 2, 0, 3], 0, 2, 3) == (0, 1)
    assert _wheel_dly_flush_bounds([0, 0, 1, 2, 0, 3], 0, 1, 3) == (0, 1)
    assert _wheel_dly_flush_bounds([0, 1, 0, 2, 0, 3, 1], 0, 2, 3) == (0, 1)

    for wheel in ([0, 1, 2, 0, 3], [0, 0, 1, 2, 0, 3], [0, 1, 0, 2, 0, 3, 1]):
        w_str = ", ".join(str(x) for x in wheel)
        for ta in (2, 4):
            src_i2c = f"""
            protocol MIXED_GAP_I2C {{
                clock 60 MHz;
                wheel = [{w_str}];
                pins {{
                    sda: uio[0] open_drain;
                    scl: uio[1] open_drain;
                }}
                thread t0 [mode=tx, bits=8, order=msb, div=0] {{
                    pull;
                    pulse sda=0 for 1 tick;
                    drive scl=0;
                    repeat 8 {{
                        drive scl=0;
                        shift_out sda;
                        release scl;
                        drive scl=0;
                    }}
                    release sda;
                    delay {ta} ticks;
                    release scl;
                    halt;
                }}
            }}
            """
            cp = compile_protocol(src_i2c)
            thr = cp.threads[0]
            # Every bundle on a mixed-gap wheel with small delay must have dly == 0 (exact phase-independent slot count)
            assert all(((w >> 10) & 0x7) == 0 for w in thr.words32), (
                f"Mixed-gap wheel {wheel} ta={ta} emitted phase-dependent dly>0: {thr.disassembly}"
            )
            # Release SDA -> exact `ta` NOPs -> Release SCL + halt
            dis = thr.disassembly
            rel_sda_i = next(i for i, ln in enumerate(dis) if "tx=C1" in ln)
            halt_i = next(i for i, ln in enumerate(dis) if "halt" in ln)
            assert halt_i - rel_sda_i == ta + 1, f"Expected {ta} NOP slots between release sda and halt: {dis}"

        # Also check timed pulse > 1 tick on mixed-gap wheel uses dly == 0 hold bundles
        src_pulse = f"""
        protocol MIXED_GAP_PULSE {{
            clock 60 MHz;
            wheel = [{w_str}];
            pins {{ p0: uio[0] push_pull init=0; }}
            thread t0 [mode=tx, bits=8, order=msb, div=0] {{
                pulse p0=1 for 4 ticks;
                drive p0=0;
                halt;
            }}
        }}
        """
        cp_p = compile_protocol(src_pulse)
        assert all(((w >> 10) & 0x7) == 0 for w in cp_p.threads[0].words32), (
            f"Mixed-gap timed pulse emitted phase-dependent dly>0: {cp_p.threads[0].disassembly}"
        )

    # Constant-flush non-uniform wheel [0, 0, 1] (min_flush == max_flush == 1) still folds dly cleanly
    src_const = """
    protocol CONST_FLUSH_NU {
        clock 60 MHz;
        wheel = [0, 0, 1];
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, bits=8, order=msb, div=0] {
            drive p0=1;
            delay 4 ticks;
            drive p0=0;
            halt;
        }
    }
    """
    cp_c = compile_protocol(src_const)
    # 4 ticks on constant flush=1 folds into dly=3 (1 + 3 + 1 = 5 slots total = drive + 4 ticks)
    assert any("dly=3" in ln for ln in cp_c.threads[0].disassembly), cp_c.threads[0].disassembly


def test_regression_slots_delay_silent_drop():
    """COMPILER-BUG-SLOTS-DELAY-SILENT-DROP: positive `delay 1 slots` under div>=1 never drops to 0 or fuses adjacent pins."""
    for div in (1, 2, 4):
        src = f"""
        protocol SLOTS_DELAY_DIV{div} {{
            clock 60 MHz;
            wheel = [0, 1, 2, 3];
            pins {{
                sda: uio[0] open_drain;
                scl: uio[1] open_drain;
            }}
            thread t0 [mode=tx, bits=8, order=msb, div={div}] {{
                drive sda=0;
                drive scl=0;
                release sda;
                delay 1 slots;
                release scl;
                halt;
            }}
        }}
        """
        cp = compile_protocol(src)
        dis = cp.threads[0].disassembly
        # `release sda` (tx=C1) and `release scl` (ss=L1_1) must NEVER fuse into the same bundle
        assert not any(("tx=C1" in ln and "ss=L1_1" in ln) for ln in dis), (
            f"div={div}: `delay 1 slots` was silently dropped and fused release sda + release scl: {dis}"
        )
        rel_sda_i = next(i for i, ln in enumerate(dis) if "tx=C1" in ln)
        rel_scl_i = next(i for i, ln in enumerate(dis) if "ss=L1_1" in ln)
        assert rel_scl_i >= rel_sda_i + 2, (
            f"div={div}: expected >=1 delay barrier bundle between release sda and release scl: {dis}"
        )

    # Also verify positive sub-slot cycle delay on div=0 never silently drops to 0 slots
    src_div0 = """
    protocol SUBSLOT_DELAY_DIV0 {
        clock 60 MHz;
        wheel = [0, 1, 2, 3];
        pins {
            sda: uio[0] open_drain;
            scl: uio[1] open_drain;
        }
        thread t0 [mode=tx, bits=8, order=msb, div=0] {
            release sda;
            delay 1 cycles;
            release scl;
            halt;
        }
    }
    """
    cp0 = compile_protocol(src_div0)
    dis0 = cp0.threads[0].disassembly
    assert not any(("tx=C1" in ln and "ss=L1_1" in ln) for ln in dis0), (
        f"div=0: `delay 1 cycles` was silently dropped and fused release sda + release scl: {dis0}"
    )


def test_regression_cross_slot_out_hoist():
    """COMPILER-BUG-CROSS-SLOT-OUT-HOIST: cross-slot pin outputs never hoist before earlier pin outputs."""
    # 1. DAG unit check: `pull; drive sda=0; drive scl=0;` must NOT hoist SS_L1_0 into bundle 0 with TX_PULL
    ops_start = [
        MicroOp(uid=0, slot="TX", op="TX_PULL", reads=frozenset({"TX_FIFO"}), writes=frozenset({"TSR", "TX_FIFO"})),
        MicroOp(uid=1, slot="TX", op="TX_C0", writes=frozenset({"PIN_OUT:0"}), is_pin_out=True),
        MicroOp(uid=2, slot="SS", op="SS_L1_0", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
    ]
    bundles, dag = pack_block_dag(ops_start)
    assert len(bundles) == 2
    assert bundles[0].tx == "TX_PULL" and bundles[0].ss == "SS_NONE", f"SS hoisted before TX_C0: {bundles}"
    assert bundles[1].tx == "TX_C0" and bundles[1].ss == "SS_L1_0"
    assert any(e.src == 1 and e.dst == 2 and e.latency == 0 and e.reason == "io_out_to_out" for e in dag.edges)

    # 2. Full compile check for I2C-style `pull; drive sda=0; drive scl=0; halt;`
    src_i2c_start = """
    protocol NO_HOIST_I2C_START {
        clock 60 MHz;
        wheel = [0, 1, 2, 3];
        pins {
            sda: uio[0] open_drain;
            scl: uio[1] open_drain;
        }
        thread t0 [mode=tx, bits=8, order=msb, div=0] {
            pull;
            drive sda=0;
            drive scl=0;
            halt;
        }
    }
    """
    cp = compile_protocol(src_i2c_start)
    dis = cp.threads[0].disassembly
    pull_i = next(i for i, ln in enumerate(dis) if "tx=PULL" in ln)
    sda_i = next(i for i, ln in enumerate(dis) if "tx=C0" in ln)
    scl_i = next(i for i, ln in enumerate(dis) if "ss=L1_0" in ln)
    assert pull_i < sda_i
    assert scl_i >= sda_i, f"drive scl=0 hoisted before drive sda=0: {dis}"

    # 3. `drive sda=0; drive sda=1; drive scl=0;` keeps SS_L1_0 at or after TX_C1 (never hoisted to cycle 0)
    ops_seq = [
        MicroOp(uid=0, slot="TX", op="TX_C0", writes=frozenset({"PIN_OUT:0"}), is_pin_out=True),
        MicroOp(uid=1, slot="TX", op="TX_C1", writes=frozenset({"PIN_OUT:0"}), is_pin_out=True),
        MicroOp(uid=2, slot="SS", op="SS_L1_0", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
    ]
    b_seq, _ = pack_block_dag(ops_seq)
    assert len(b_seq) == 2
    assert b_seq[0].tx == "TX_C0" and b_seq[0].ss == "SS_NONE"
    assert b_seq[1].tx == "TX_C1" and b_seq[1].ss == "SS_L1_0"

    # 4. Intentional same-bundle parallel packing is preserved when both pin outputs are ready on cycle 0
    ops_par = [
        MicroOp(uid=0, slot="TX", op="TX_C0", writes=frozenset({"PIN_OUT:0"}), is_pin_out=True),
        MicroOp(uid=1, slot="SS", op="SS_L1_0", writes=frozenset({"PIN_OUT:1", "PIN_OE:1"}), is_pin_out=True),
    ]
    b_par, _ = pack_block_dag(ops_par)
    assert len(b_par) == 1
    assert b_par[0].tx == "TX_C0" and b_par[0].ss == "SS_L1_0"


def test_regression_shift_out_inv_peek_rejected():
    """Regression: combined `shift_out <pin> inv peek` must raise ResourceError (never silently drop `inv`)."""
    src = """
    protocol inv_peek_bad {
        clock 60 MHz;
        bitrate 1 Mbps;
        pins { tx: uio[0] push_pull init=0; }
        thread main [mode=tx, bits=8] {
            pull;
            shift_out tx inv peek;
            halt;
        }
    }
    """
    with pytest.raises(ResourceError, match="inv.*peek"):
        compile_protocol(src)


# =============================================================================
# 19. v0.3.13 Unified Superoptimizer & Hostile Clean-Room Fuzzing Regressions
# =============================================================================
def test_unified_superopt_adv_exports_and_cli(tmp_path, capsys):
    """Verify adv_superopt public APIs, SuperoptConfig(adv_superopt, hw_rev), and CLI --adv-superopt/--hw-rev."""
    import v02.compiler as C
    from v02.compiler.cli import main as cli_main

    for sym in (
        "CleanRoomBarrelSim",
        "CleanRoomSimTrace",
        "DecodedVliwWord",
        "LaneSpec",
        "JointBundleResult",
        "RtcGateResult",
        "VALID_HW_REVS",
        "decode_word32",
        "encode_word32",
        "enumerate_normalized_4thread_wheels",
        "synthesize_adversarial_rx",
        "synthesize_adversarial_tx",
        "synthesize_spi_target_rx",
        "synthesize_joint_4thread_bundle",
    ):
        assert hasattr(C, sym), f"v02.compiler missing exported symbol {sym}"

    # Invalid hw_rev rejected cleanly
    with pytest.raises(ValueError, match="Invalid hw_rev"):
        C.SuperoptConfig(hw_rev="v9.9")

    # Baseline Pareto-optimal protocol (fail-closed) still propagates rtc_hw_rev for BOTH v0.3 and v0.4!
    src_spi = """
    protocol SPI_HWREV_TEST {
        clock 60 MHz;
        bitrate 2000000 bps;
        pins {
            mosi: uio[0] push_pull init=0;
            sck:  uio[1] push_pull init=0;
            cs:   uio[3] push_pull init=1;
        }
        thread t_spi [mode=tx, bits=8, order=msb] {
            pull;
            drive cs=0;
            repeat 8 {
                at_rate bitrate {
                    shift_out mosi;
                    drive sck=1;
                    drive sck=0;
                }
            }
            drive cs=1;
            halt;
        }
    }
    """
    c_def = compile_protocol(src_spi, superopt=False)
    c_v03 = compile_protocol(
        src_spi,
        superopt=True,
        superopt_config=C.SuperoptConfig(adv_superopt=True, hw_rev="v0.3", max_wheels=12, enable_z3_gate=False),
    )
    c_v04 = compile_protocol(
        src_spi,
        superopt=True,
        superopt_config=C.SuperoptConfig(adv_superopt=True, hw_rev="v0.4", max_wheels=12, enable_z3_gate=False),
    )
    assert c_v03.metadata["superopt"]["verification_gates"]["rtc_hw_rev"] == "v0.3"
    assert c_v03.metadata["superopt"]["verification_gates"]["rtc_be_rx_drain_loop_clks"] == 35
    assert c_v04.metadata["superopt"]["verification_gates"]["rtc_hw_rev"] == "v0.4"
    assert c_v04.metadata["superopt"]["verification_gates"]["rtc_be_rx_drain_loop_clks"] == 26
    assert c_def.wheel == c_v03.wheel or c_v03.metadata["superopt"]["improved"] is True

    # CLI flags --adv-superopt and --hw-rev {v0.3,v0.4}
    bp = tmp_path / "spi_hwrev.bproto"
    bp.write_text(src_spi, encoding="utf-8")
    rc = cli_main([str(bp), "--adv-superopt", "--hw-rev", "v0.4", "--report"])
    out = capsys.readouterr().out
    assert rc == 0
    assert "SPI_HWREV_TEST" in out


def test_regression_mixed_gap_div_br_flush_underdelay():
    """BUG-G2A-01: Mixed-gap div>0 branch-flush delay loops must NEVER under-delay or overshoot on any phase."""
    from v02.compiler import CleanRoomBarrelSim
    from v02.compiler.scheduler import _jnz_loop_slot_bounds, _wheel_div_br_flush_bounds

    # Phase-dependent br_flush wheels: min=0, max=1
    assert _wheel_div_br_flush_bounds([0, 0, 2, 1, 0], 0, 1, 3) == (0, 1)
    assert _wheel_div_br_flush_bounds([0, 0, 0, 3, 2, 3, 2, 0], 0, 1, 5) == (0, 1)
    assert _wheel_div_br_flush_bounds([0, 0, 0, 3, 0, 1, 2], 0, 1, 3) == (0, 1)
    # Fixed-point absorption check on [0, 0, 0, 3, 0, 1, 2] with div=2
    mn10, mx10 = _jnz_loop_slot_bounds([0, 0, 0, 3, 0, 1, 2], 0, 2, 10)
    assert mn10 == 39 and mx10 == 40

    # 1. delay 7 ticks on [0, 0, 2, 1, 0], div=2 -> 1+7=8 ticks = 40 clks on ALL 5 start phases
    src1 = """
    protocol REG_BR_FL_1 {
        clock 60 MHz;
        wheel [0, 0, 2, 1, 0];
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, div=2] { drive p0=1; delay 7 ticks; drive p0=0; halt; }
    }
    """
    cp1 = compile_protocol(src1)
    ct1 = cp1.threads[0]
    p_ln1 = next(ln for ln, nm in ct1.lane_map.items() if nm == "p0")
    for ph in range(len(cp1.wheel)):
        tr = CleanRoomBarrelSim(
            ct1.words32, cp1.wheel, tid=0, div=ct1.div, shift=ct1.shift,
            init_out=(ct1.lanecfg >> 4) & 0xF, init_oe=(ct1.lanecfg >> 8) & 0xF,
            od_mask=ct1.lanecfg & 0xF, init_wheel_idx=ph,
        ).run(2000)
        edges = [c for c, wo, _ in tr.pin_changes if ((wo >> p_ln1) & 1) == 1 or c > 0]
        assert tr.halted and len(tr.pin_changes) >= 3
        width = tr.pin_changes[2][0] - tr.pin_changes[1][0]
        assert width == 40, f"phase={ph} expected 40 clks, got {width}"

    # 2. delay 10 ticks on [0, 0, 0, 3, 2, 3, 2, 0], div=3 -> 1+10=11 ticks = 88 clks on ALL 8 start phases
    src2 = """
    protocol REG_BR_FL_2 {
        clock 60 MHz;
        wheel [0, 0, 0, 3, 2, 3, 2, 0];
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, div=3] { drive p0=1; delay 10 ticks; drive p0=0; halt; }
    }
    """
    cp2 = compile_protocol(src2)
    ct2 = cp2.threads[0]
    for ph in range(len(cp2.wheel)):
        tr = CleanRoomBarrelSim(
            ct2.words32, cp2.wheel, tid=0, div=ct2.div, shift=ct2.shift,
            init_out=(ct2.lanecfg >> 4) & 0xF, init_oe=(ct2.lanecfg >> 8) & 0xF,
            od_mask=ct2.lanecfg & 0xF, init_wheel_idx=ph,
        ).run(2000)
        assert tr.halted and len(tr.pin_changes) >= 3
        width = tr.pin_changes[2][0] - tr.pin_changes[1][0]
        assert width >= 88, f"phase={ph} under-delayed: {width} < 88 clks"

    # 3. pulse 1315 ns (78.90 clks) on [0, 0, 0, 3, 0, 1, 2], div=2 -> tight accuracy (no 99-clk overshoot!)
    src3 = """
    protocol REG_BR_FL_3 {
        clock 60 MHz;
        wheel [0, 0, 0, 3, 0, 1, 2];
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, div=2] { pulse p0=1 for 1315 ns; drive p0=0; halt; }
    }
    """
    cp3 = compile_protocol(src3)
    ct3 = cp3.threads[0]
    for ph in range(len(cp3.wheel)):
        tr = CleanRoomBarrelSim(
            ct3.words32, cp3.wheel, tid=0, div=ct3.div, shift=ct3.shift,
            init_out=(ct3.lanecfg >> 4) & 0xF, init_oe=(ct3.lanecfg >> 8) & 0xF,
            od_mask=ct3.lanecfg & 0xF, init_wheel_idx=ph,
        ).run(2000)
        assert tr.halted and len(tr.pin_changes) >= 3
        width = tr.pin_changes[2][0] - tr.pin_changes[1][0]
        assert 74 <= width <= 86, f"phase={ph} pulse out of tight window [74, 86]: got {width}"


def test_regression_delay_slots_div_truncation_and_div0_dly7_loop():
    """BUG-G2A-02, BUG-G2A-03, BUG-G2A-04: exact slot ceiling on div>0 & exact div=0 dly=7 loop sizing."""
    from v02.compiler import CleanRoomBarrelSim, wheel_gap_profile

    def _min_k_clks(w, k):
        gaps = wheel_gap_profile(tuple(w), 0)
        m = len(gaps)
        return min(sum(gaps[(s + j) % m] for j in range(k)) for s in range(m))

    # BUG-G2A-02: delay 10 slots on div=2 ([0,0,1,3,0]) and delay 13 slots on div=1 ([0,3,2,0])
    for wheel, div, k_slots in (([0, 0, 1, 3, 0], 2, 10), ([0, 3, 2, 0], 1, 13)):
        w_str = ", ".join(str(x) for x in wheel)
        src = f"""
        protocol REG_SLOTS_DIV {{
            clock 60 MHz;
            wheel [{w_str}];
            pins {{ p0: uio[0] push_pull init=0; }}
            thread t0 [mode=tx, div={div}] {{ drive p0=1; delay {k_slots} slots; drive p0=0; halt; }}
        }}
        """
        cp = compile_protocol(src)
        ct = cp.threads[0]
        min_clks = _min_k_clks(wheel, k_slots + div + 1)
        for ph in range(len(wheel)):
            tr = CleanRoomBarrelSim(
                ct.words32, cp.wheel, tid=0, div=ct.div, shift=ct.shift,
                init_out=(ct.lanecfg >> 4) & 0xF, init_oe=(ct.lanecfg >> 8) & 0xF,
                od_mask=ct.lanecfg & 0xF, init_wheel_idx=ph,
            ).run(2000)
            assert tr.halted and len(tr.pin_changes) >= 3
            width = tr.pin_changes[2][0] - tr.pin_changes[1][0]
            assert width >= min_clks, f"wheel={wheel} div={div} k={k_slots} ph={ph}: {width} < {min_clks}"

    # BUG-G2A-03 & BUG-G2A-04: div=0 large delay (>24 slots) on mixed-gap wheel [0, 3, 1, 0, 0]
    src_lg = """
    protocol REG_DIV0_DLY7_MIXED {
        clock 60 MHz;
        wheel [0, 3, 1, 0, 0];
        pins { p0: uio[0] push_pull init=0; }
        thread t0 [mode=tx, div=0] { drive p0=1; delay 1690 ns; drive p0=0; halt; }
    }
    """
    cp_lg = compile_protocol(src_lg)
    ct_lg = cp_lg.threads[0]
    for ph in range(len(cp_lg.wheel)):
        tr = CleanRoomBarrelSim(
            ct_lg.words32, cp_lg.wheel, tid=0, div=ct_lg.div, shift=ct_lg.shift,
            init_out=(ct_lg.lanecfg >> 4) & 0xF, init_oe=(ct_lg.lanecfg >> 8) & 0xF,
            od_mask=ct_lg.lanecfg & 0xF, init_wheel_idx=ph,
        ).run(2000)
        assert tr.halted and len(tr.pin_changes) >= 3
        width = tr.pin_changes[2][0] - tr.pin_changes[1][0]
        # Target = 1690ns (101.4 clks) + 1 step (1.67 clks) = 103.07 clks; previously over-delayed to 118 clks!
        assert 99 <= width <= 108, f"phase={ph} div=0 dly=7 loop width {width} outside [99, 108]"






