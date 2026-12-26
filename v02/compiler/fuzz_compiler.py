"""
BRAAVOS v0.2 VLIW Protocol Compiler — Deterministic Differential Fuzzing Generator.

Generates >= 140 diverse, deterministic, seeded valid `.bproto` programs across 7
distinct architectural families plus 30 negative/adversarial malformed programs:

  1. pin_oe_hazards     (25): Sequential pin writes, toggles, open-drain, dynamic OE
  2. shift_loop_fifo    (25): Shift-out/in, autopull/autopush, RPT/XY/nested loops, CRC
  3. branches_and_waits (20): Pin/flag conditionals, if/else, while, do..while, edge waits
  4. vliw_dag_stress    (25): Heavy multi-slot RAW/WAW/WAR hazard & peephole stress blocks
  5. timed_at_rate      (15): Exact `pulse`, `delay`, `shift_out for dur`, `at_rate` timing
  6. multi_thread_wheel (15): 2-thread and 3-thread concurrent programs & TDM wheels
  7. clc_tcam_frontend  (15): Boolean Pin-CLC LUT4 triggers + Wildcard TCAM reflex rules
  8. negative_adversarial(30): Malformed/infeasible specs expected to raise CompilerError

Can be run standalone (`python3 -m v02.compiler.fuzz_compiler`) for compile-time +
reference-interpreter + negative fuzz verification, or imported by
`test_fuzz_compiler_rtl.py` to execute all 140 programs live on `iverilog` + `cocotb`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import random
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple, Type

from .backend import CompiledProtocol, compile_protocol
from .errors import (
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    TimingError,
)
from .frontend import ProtocolAST, parse_bproto
from .ref_interp import (
    FrontEndRefResult,
    ProtocolRefResult,
    eval_triggers_and_reflexes,
    interpret_protocol,
)


@dataclass
class FuzzCase:
    """One deterministic differential fuzz test case."""

    case_id: str
    family: str
    seed: int
    source: str
    tx_fifos: Dict[int, List[int]] = field(default_factory=dict)
    # Static external levels on uio[0..7] (pin_idx -> 0 or 1; omitted defaults to pull-up 1)
    static_uio_in: Dict[int, int] = field(default_factory=dict)
    # Static external levels on ui[0..4] (pin_idx -> 0 or 1)
    static_ui_in: Dict[int, int] = field(default_factory=dict)
    # Optional clocked peer: (clk_uio_idx, data_in_uio_idx, bits_to_drive_on_fall)
    clocked_peer: Optional[Tuple[int, int, List[int]]] = None
    # Optional timed uio waveform stimulus: list of (cycle_start, uio_ext_oe_mask, uio_ext_val_mask)
    timed_uio_stim: Optional[List[Tuple[int, int, int]]] = None
    # Optional 60 MHz Pin-CLC/TCAM uio_in timeline (8-bit uio values driven externally via ext_oe)
    frontend_uio_timeline: Optional[List[int]] = None
    # Expected pin names to check transitions on (if None, check all driven pins)
    check_pins: Optional[List[str]] = None
    # Expected timing tolerance in 60 MHz cycles for timed pulse checks (None = skip pulse width check)
    pulse_tol_clks: Optional[int] = None
    # Whether threads are expected to halt cleanly
    expect_halt: bool = True
    # Max 60 MHz simulation cycles to wait for completion
    max_sim_clks: int = 1200
    # Check CRC registers against ref_interp
    check_crc: bool = False
    # Check open-drain !(oe & out) invariant on these uio bit indices
    od_uio_indices: List[int] = field(default_factory=list)
    # Optional extra description
    notes: str = ""


@dataclass
class NegativeCase:
    """One negative/adversarial fuzz case expected to fail with a structured CompilerError."""

    case_id: str
    category: str
    expected_error: Type[CompilerError]
    source: str
    notes: str = ""


# =============================================================================
# Family 1: Pin Writes, Toggles, Open-Drain & Dynamic OE Hazards (25 programs)
# =============================================================================
def _gen_pin_oe_hazards(base_seed: int, count: int = 25) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # Multi-pin push_pull drive/toggle patterns across 2-4 uio/uo pins
            n_pins = rng.choice([2, 3, 4])
            pin_names = [f"p{k}" for k in range(n_pins)]
            decls = []
            for k, pn in enumerate(pin_names):
                init_v = rng.choice([0, 1])
                bank = "uo" if (k == n_pins - 1 and rng.random() < 0.35) else "uio"
                idx = k if bank == "uio" else rng.randint(0, 5)
                decls.append(f"        {pn}: {bank}[{idx}] push_pull init={init_v};")
            stmts = []
            n_ops = rng.randint(10, 26)
            for _ in range(n_ops):
                pn = rng.choice(pin_names)
                if rng.random() < 0.25 and pn in pin_names[:2]:
                    stmts.append(f"        toggle {pn};")
                else:
                    val = rng.randint(0, 1)
                    stmts.append(f"        drive {pn}={val};")
            div_attr = f" [div={rng.choice([0, 1, 2])}]" if rng.random() < 0.5 else ""
            src = (
                f"protocol PIN_SEQ_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n" + "\n".join(decls) + "\n    }\n"
                f"    thread t0{div_attr} {{\n" + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"pin_oe_{i:02d}",
                family="pin_oe_hazards",
                seed=seed,
                source=src,
                notes="multi-pin sequential drive/toggle",
            ))

        elif variant == 1:
            # Dynamic OE toggling on lane 0 (forced to lane 0 via shift_out or 2-pin layout)
            # Deliberately tests TX -> OE (drive then tristate) and OE -> TX sequences!
            init_a = rng.choice([0, 1])
            init_b = rng.choice([0, 1])
            stmts = ["        pull;"]
            oe_on = True
            for step in range(rng.randint(8, 16)):
                act = rng.choice(["drive_a", "drive_b", "toggle_oe", "shift_a", "both"])
                if act == "drive_a":
                    stmts.append(f"        drive a={rng.randint(0, 1)};")
                    if not oe_on:
                        stmts.append("        enable_oe a;")
                        oe_on = True
                elif act == "drive_b":
                    stmts.append(f"        drive b={rng.randint(0, 1)};")
                elif act == "toggle_oe":
                    if oe_on:
                        # Drive a distinct value right before tristate to stress TX->OE ordering!
                        stmts.append(f"        drive a={rng.randint(0, 1)};")
                        stmts.append("        tristate a;")
                        oe_on = False
                    else:
                        stmts.append(f"        drive a={rng.randint(0, 1)};")
                        stmts.append("        enable_oe a;")
                        oe_on = True
                elif act == "shift_a":
                    stmts.append("        shift_out a;")
                    if not oe_on:
                        stmts.append("        enable_oe a;")
                        oe_on = True
                else:
                    stmts.append(f"        drive a={rng.randint(0, 1)}; drive b={rng.randint(0, 1)};")
                    if not oe_on:
                        stmts.append("        enable_oe a;")
                        oe_on = True
            tx_word = rng.randint(1, 0xFF)
            src = (
                f"protocol DYN_OE_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a: uio[0] push_pull init={init_a};\n"
                f"        b: uio[1] push_pull init={init_b};\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, autopull] {{\n"
                + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"pin_oe_{i:02d}",
                family="pin_oe_hazards",
                seed=seed,
                source=src,
                tx_fifos={0: [tx_word, rng.randint(0, 0xFF)]},
                notes="dynamic OE drive/tristate/enable_oe hazard sequence",
            ))

        elif variant == 2:
            # Open-drain bus patterns (SDA/SCL style) with strict !(oe & out) verification
            n_od = rng.choice([1, 2])
            decls = [f"        od{k}: uio[{k}] open_drain;" for k in range(n_od)]
            decls.append("        aux: uio[2] push_pull init=0;")
            stmts = []
            for _ in range(rng.randint(10, 20)):
                k = rng.randrange(n_od)
                if rng.random() < 0.5:
                    stmts.append(f"        drive od{k}=0;")
                else:
                    stmts.append(f"        release od{k};")
                if rng.random() < 0.4:
                    stmts.append(f"        drive aux={rng.randint(0, 1)};")
            src = (
                f"protocol OD_SAFE_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n" + "\n".join(decls) + "\n    }\n"
                f"    thread t0 {{\n" + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"pin_oe_{i:02d}",
                family="pin_oe_hazards",
                seed=seed,
                source=src,
                od_uio_indices=list(range(n_od)),
                notes="open-drain drive-low/release safety & transitions",
            ))

        elif variant == 3:
            # Differential TX ops: drive_diff j/k; enable_oe dp, dn; drive_se0; idle_diff
            stmts = [
                f"        drive_diff {rng.choice(['j', 'k'])} dp, dn;",
                "        enable_oe dp, dn;",
            ]
            for _ in range(rng.randint(8, 16)):
                op = rng.choice(["j", "k", "se0", "idle_then_on"])
                if op in ("j", "k"):
                    stmts.append(f"        drive_diff {op} dp, dn;")
                elif op == "se0":
                    stmts.append("        drive_se0 dp, dn;")
                else:
                    stmts.append("        idle_diff dp, dn;")
                    stmts.append("        delay 1 slot;")
                    stmts.append(f"        drive_diff {rng.choice(['j', 'k'])} dp, dn;")
                    stmts.append("        enable_oe dp, dn;")
            stmts.append("        idle_diff dp, dn;")
            src = (
                f"protocol DIFF_TX_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        dp: uio[0] push_pull init=hiz;\n"
                f"        dn: uio[1] push_pull init=hiz;\n"
                f"    }}\n"
                f"    thread t0 {{\n" + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"pin_oe_{i:02d}",
                family="pin_oe_hazards",
                seed=seed,
                source=src,
                notes="differential TX J/K/SE0/idle_diff transitions",
            ))

        else:
            # Explicit TX -> OE hazard pair right at end of block + pre-OE drive ordering
            # Tests: drive p0=1; drive p0=0; tristate p0; delay 2 slots; drive p0=1; enable_oe p0; ...
            v1 = rng.randint(0, 1)
            v2 = 1 ^ v1
            v3 = rng.randint(0, 1)
            v4 = 1 ^ v3
            stmts = [
                f"        drive a={v1};",
                f"        drive a={v2};",
                "        tristate a;",
                "        delay 2 slots;",
                f"        drive a={v3};",
                f"        drive a={v4};",
                "        enable_oe a;",
                f"        drive b={v1};",
                f"        drive a={v3};",
                "        tristate a;",
                "        drive a=0;",
                "        enable_oe a;",
                f"        drive b={v2};",
            ]
            # Force `a` onto lane 0 by including a dead/executed shift_out on `a`
            tx_w = rng.randint(0, 0xFF)
            src = (
                f"protocol TX_OE_HAZ_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a: uio[0] push_pull init={v2};\n"
                f"        b: uio[1] push_pull init={v1};\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb] {{\n"
                f"        pull;\n"
                f"        shift_out a;\n"
                + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"pin_oe_{i:02d}",
                family="pin_oe_hazards",
                seed=seed,
                source=src,
                tx_fifos={0: [tx_w]},
                notes="TX->OE tristate and drive-drive-enable_oe hazard test",
            ))
    return cases


# =============================================================================
# Family 2: Shift Registers, Counted/Nested Loops, FIFOs & CRC (25 programs)
# =============================================================================
def _gen_shift_loop_fifo(base_seed: int, count: int = 25) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # Serial TX shift_out with clock + clocked external RX shift_in (SPI-like)
            bits = rng.choice([4, 8, 12, 16])
            order = rng.choice(["msb", "lsb"])
            autopull = rng.choice([True, False])
            autopush = rng.choice([True, False])
            n_words = rng.randint(1, 3)
            mask = (1 << bits) - 1
            tx_words = [rng.randint(0, mask) for _ in range(n_words)]
            rx_bits_list = [rng.randint(0, 1) for _ in range(n_words * bits)]

            ap_str = (", autopull" if autopull else "") + (", autopush" if autopush else "")
            if autopull:
                loop_hdr = "        pull;\n"
                body_pre = ""
                loop_cond = "tsr_has"
            else:
                loop_hdr = ""
                body_pre = "            pull;\n"
                loop_cond = "tx_not_empty"
            push_stmt = "" if autopush else "            drive clk=0;\n            push;\n"

            src = (
                f"protocol SHIFT_LOOP_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        dout: uio[0] push_pull init=0;\n"
                f"        clk:  uio[1] push_pull init=0;\n"
                f"        din:  uio[2] input;\n"
                f"        cs:   uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    thread t0 [mode=txrx, bits={bits}, order={order}{ap_str}, div=1] {{\n"
                f"        drive cs=0;\n"
                f"{loop_hdr}"
                f"        do {{\n"
                f"{body_pre}"
                f"            repeat {bits} {{\n"
                f"                drive clk=0;\n"
                f"                shift_out dout;\n"
                f"                drive clk=1;\n"
                f"                shift_in din;\n"
                f"            }}\n"
                f"{push_stmt}"
                f"        }} while {loop_cond};\n"
                f"        drive clk=0;\n"
                f"        drive cs=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"shift_loop_{i:02d}",
                family="shift_loop_fifo",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                clocked_peer=(1, 2, rx_bits_list),
                max_sim_clks=2500,
                notes=f"bits={bits} order={order} autopull={autopull} autopush={autopush}",
            ))

        elif variant == 1:
            # Nested repeat loops (outer Y register + inner hardware RPT) driving shift_out & toggle
            outer = rng.randint(2, 4)
            inner = rng.randint(2, 5)
            total_bits = outer * inner
            bits = min(16, max(4, inner))
            order = rng.choice(["msb", "lsb"])
            mask = (1 << bits) - 1
            tx_words = [rng.randint(0, mask) for _ in range(outer)]
            inv_kw = " inv" if rng.random() < 0.4 else ""
            src = (
                f"protocol NESTED_RPT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        d: uio[0] push_pull init=0;\n"
                f"        c: uio[1] push_pull init=0;\n"
                f"        s: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits={bits}, order={order}] {{\n"
                f"        repeat {outer} {{\n"
                f"            pull;\n"
                f"            drive s=1;\n"
                f"            repeat {inner} {{\n"
                f"                drive c=0;\n"
                f"                shift_out d{inv_kw};\n"
                f"                drive c=1;\n"
                f"            }}\n"
                f"            drive c=0;\n"
                f"            drive s=0;\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"shift_loop_{i:02d}",
                family="shift_loop_fifo",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                max_sim_clks=2000,
                notes=f"nested repeat {outer}x{inner} inv={bool(inv_kw)}",
            ))

        elif variant == 2:
            # Large repeat (>127 -> automatic Y countdown loop!) toggling a pin
            # Use count in 128..145 so sim stays fast while forcing Y register lowering
            n_iter = rng.randint(128, 145)
            src = (
                f"protocol LARGE_RPT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p: uio[0] push_pull init=0;\n"
                f"        q: uio[1] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 {{\n"
                f"        drive q=1;\n"
                f"        repeat {n_iter} {{\n"
                f"            drive p=1;\n"
                f"            drive p=0;\n"
                f"        }}\n"
                f"        drive q=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"shift_loop_{i:02d}",
                family="shift_loop_fifo",
                seed=seed,
                source=src,
                max_sim_clks=2500,
                notes=f"large repeat {n_iter} forcing Y register loop",
            ))

        elif variant == 3:
            # Shift-out + hardware CRC verification (presets + custom poly) + peek + rx_clear
            preset = rng.choice(["ieee802_3", "crc16_usb", "crc15_can", "custom"])
            order = "lsb" if preset in ("ieee802_3", "crc16_usb") else "msb"
            bits = rng.choice([8, 16])
            n_words = rng.randint(2, 3)
            mask = (1 << bits) - 1
            tx_words = [rng.randint(1, mask) for _ in range(n_words)]
            if preset == "custom":
                crc_decl = "    crc c0 { width=8; poly=0x07; init=0xFF; tap=tx(t0); }"
            else:
                crc_decl = f"    crc c0 = {preset} on tx(t0);"
            use_peek = rng.random() < 0.5
            peek_line = "                shift_out tx peek;\n" if use_peek else ""
            src = (
                f"protocol SHIFT_CRC_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx: uio[0] push_pull init=0;\n"
                f"        ck: uio[1] push_pull init=0;\n"
                f"    }}\n"
                f"{crc_decl}\n"
                f"    thread t0 [mode=tx, bits={bits}, order={order}, autopull] {{\n"
                f"        crc_init;\n"
                f"        pull;\n"
                f"        do {{\n"
                f"            drive ck=0;\n"
                f"{peek_line}"
                f"            shift_out tx crc;\n"
                f"            drive ck=1;\n"
                f"        }} while tsr_has;\n"
                f"        drive ck=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"shift_loop_{i:02d}",
                family="shift_loop_fifo",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                check_crc=True,
                max_sim_clks=2500,
                notes=f"CRC={preset} bits={bits} order={order} peek={use_peek}",
            ))

        else:
            # Self-loopback shift_out -> delay -> shift_in on same uio[0] pin (with inv + rx_clear!)
            # Uses div=2 (12 clks/step) so 2-FF synchronizer settles cleanly before shift_in!
            bits = rng.choice([6, 8, 10])
            order = rng.choice(["msb", "lsb"])
            inv_rx = rng.choice([False, True])
            mask = (1 << bits) - 1
            tx_words = [rng.randint(1, mask) for _ in range(2)]
            inv_str = " inv" if inv_rx else ""
            src = (
                f"protocol LOOPBACK_SHIFT_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        io: uio[0] push_pull init=0;\n"
                f"        mk: uio[1] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=txrx, bits={bits}, order={order}, div=2] {{\n"
                f"        rx_clear;\n"
                f"        pull;\n"
                f"        repeat {bits} {{\n"
                f"            shift_out io;\n"
                f"            drive mk=1;\n"
                f"            drive mk=0;\n"
                f"            shift_in io{inv_str};\n"
                f"        }}\n"
                f"        push;\n"
                f"        pull;\n"
                f"        repeat {bits} {{\n"
                f"            shift_out io;\n"
                f"            drive mk=1;\n"
                f"            drive mk=0;\n"
                f"            shift_in io{inv_str};\n"
                f"        }}\n"
                f"        push;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"shift_loop_{i:02d}",
                family="shift_loop_fifo",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                max_sim_clks=3000,
                notes=f"self-loopback shift_out->shift_in bits={bits} order={order} inv_rx={inv_rx}",
            ))
    return cases


# =============================================================================
# Family 3: Conditional Branches, While/Do-While & Edge/Level Waits (20 programs)
# =============================================================================
def _gen_branches_and_waits(base_seed: int, count: int = 20) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 4

        if variant == 0:
            # Pin-dependent if / else / nested if with static external input pins
            in0_val = rng.randint(0, 1)
            in1_val = rng.randint(0, 1)
            cond0 = rng.choice(["pin_high in0", "pin_low in0", "!pin_high in0", "in0 == 1", "in0 == 0"])
            cond1 = rng.choice(["pin_high in1", "pin_low in1", "!pin_low in1", "in1 == 1"])
            src = (
                f"protocol BRANCH_PIN_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        out0: uio[0] push_pull init=0;\n"
                f"        out1: uio[1] push_pull init=0;\n"
                f"        in0:  uio[2] input;\n"
                f"        in1:  uio[3] input;\n"
                f"    }}\n"
                f"    thread t0 [mode=txrx, bits=8, order=msb] {{\n"
                f"        drive out0=1;\n"
                f"        if {cond0} {{\n"
                f"            drive out1=1;\n"
                f"            if {cond1} {{\n"
                f"                drive out0=0;\n"
                f"                shift_in in0;\n"
                f"                shift_in in1;\n"
                f"            }} else {{\n"
                f"                drive out1=0;\n"
                f"                shift_in in1;\n"
                f"            }}\n"
                f"            push;\n"
                f"        }} else {{\n"
                f"            drive out0=0;\n"
                f"            drive out1=1;\n"
                f"            if {cond1} {{\n"
                f"                drive out0=1;\n"
                f"            }}\n"
                f"            shift_in in0;\n"
                f"            push;\n"
                f"        }}\n"
                f"        drive out1=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"branch_wait_{i:02d}",
                family="branches_and_waits",
                seed=seed,
                source=src,
                static_uio_in={2: in0_val, 3: in1_val},
                notes=f"nested pin if/else in0={in0_val} in1={in1_val}",
            ))

        elif variant == 1:
            # Data-dependent branches: while tx_not_empty, if tx_empty, if tsr_has, break inside loop
            n_words = rng.randint(1, 3)
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            use_break = rng.random() < 0.5
            if use_break:
                loop_body = (
                    "        loop {\n"
                    "            if tx_empty { drive flag=1; break; }\n"
                    "            pull;\n"
                    "            repeat 4 { shift_out tx; toggle ck; }\n"
                    "            if tsr_has { drive flag=1; } else { drive flag=0; }\n"
                    "            repeat 4 { shift_out tx; toggle ck; }\n"
                    "        }\n"
                )
            else:
                loop_body = (
                    "        while tx_not_empty {\n"
                    "            pull;\n"
                    "            repeat 8 { drive ck=0; shift_out tx; drive ck=1; }\n"
                    "            drive ck=0;\n"
                    "            if tx_empty { drive flag=1; } else { drive flag=0; }\n"
                    "        }\n"
                )
            src = (
                f"protocol BRANCH_DATA_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:   uio[0] push_pull init=0;\n"
                f"        ck:   uio[1] push_pull init=0;\n"
                f"        flag: uio[2] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb] {{\n"
                f"{loop_body}"
                f"        drive flag=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"branch_wait_{i:02d}",
                family="branches_and_waits",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                max_sim_clks=2000,
                notes=f"data-dependent loop/branch break={use_break} n_words={n_words}",
            ))

        elif variant == 2:
            # Wait statements: wait_high, wait_low, wait_rise, wait_fall driven by timed external stimulus
            wait_seq = rng.choice([
                ("wait_low", "wait_high"),
                ("wait_rise", "wait_fall"),
                ("wait_fall", "wait_rise"),
                ("wait_high", "wait_low"),
            ])
            # Build stimulus that starts at opposite polarity, then toggles cleanly with 40-clk holds
            if wait_seq[0] in ("wait_low", "wait_fall"):
                # Start high (1), drop low at clk 40, rise high at clk 100, drop low at clk 160
                stim = [
                    (0, 1 << 2, 1 << 2),
                    (40, 1 << 2, 0),
                    (100, 1 << 2, 1 << 2),
                    (160, 1 << 2, 0),
                ]
                init_ext = {2: 1}
            else:
                # Start low (0), rise high at clk 40, drop low at clk 100, rise high at clk 160
                stim = [
                    (0, 1 << 2, 0),
                    (40, 1 << 2, 1 << 2),
                    (100, 1 << 2, 0),
                    (160, 1 << 2, 1 << 2),
                ]
                init_ext = {2: 0}

            src = (
                f"protocol WAIT_EDGE_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        out0: uio[0] push_pull init=0;\n"
                f"        out1: uio[1] push_pull init=0;\n"
                f"        sig:  uio[2] input;\n"
                f"    }}\n"
                f"    thread t0 {{\n"
                f"        drive out0=1;\n"
                f"        {wait_seq[0]} sig;\n"
                f"        drive out1=1;\n"
                f"        drive out0=0;\n"
                f"        {wait_seq[1]} sig;\n"
                f"        drive out1=0;\n"
                f"        drive out0=1;\n"
                f"        irq;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"branch_wait_{i:02d}",
                family="branches_and_waits",
                seed=seed,
                source=src,
                static_uio_in=init_ext,
                timed_uio_stim=stim,
                max_sim_clks=600,
                notes=f"waits={wait_seq}",
            ))

        else:
            # Hot-path cold-terminating `if <cond> { ... halt; }` and `if !eof` / `arb_check`
            # Test arb_check on open-drain pin with external pull-low contention or no contention!
            ext_pull_low = rng.choice([0, 1])  # 1 means external drives 0 -> arb_lost when we release!
            src = (
                f"protocol ARB_BRANCH_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        bus:  uio[0] open_drain;\n"
                f"        stat: uio[1] push_pull init=0;\n"
                f"        done: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [div=2] {{\n"
                f"        release bus;\n"
                f"        delay 1 tick;\n"
                f"        arb_check bus;\n"
                f"        if arb_lost {{\n"
                f"            drive stat=1;\n"
                f"            drive done=1;\n"
                f"            halt;\n"
                f"        }}\n"
                f"        drive bus=0;\n"
                f"        drive stat=0;\n"
                f"        drive done=1;\n"
                f"        release bus;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            # When ext_pull_low=1, external pin uio[0] is forced low (0) -> arb_check sees in=0 != out=1 -> arb_lost!
            static_in = {0: 0} if ext_pull_low else {0: 1}
            cases.append(FuzzCase(
                case_id=f"branch_wait_{i:02d}",
                family="branches_and_waits",
                seed=seed,
                source=src,
                static_uio_in=static_in,
                od_uio_indices=[0],
                max_sim_clks=600,
                notes=f"arb_check + cold-terminating if arb_lost (ext_low={ext_pull_low})",
            ))
    return cases


# =============================================================================
# Family 4: Aggressive VLIW DAG Packing & Hazard Stress Blocks (25 programs)
# =============================================================================
def _gen_vliw_dag_stress(base_seed: int, count: int = 25) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 5

        if variant == 0:
            # Dense multi-slot blocks: TX + SS + RX + OE + CRC + FLOW all competing in same basic block!
            bits = rng.choice([8, 16])
            order = rng.choice(["msb", "lsb"])
            mask = (1 << bits) - 1
            tx_words = [rng.randint(1, mask) for _ in range(3)]
            in_val = rng.randint(0, 1)

            stmts = ["        crc_init;", "        pull;"]
            pushes_emitted = 0
            for _ in range(rng.randint(12, 22)):
                pool = [
                    "shift_out d0;",
                    "shift_out d0 crc;",
                    "shift_out d0 peek;",
                    f"drive c1={rng.randint(0, 1)};",
                    "toggle c1;",
                    f"drive aux3={rng.randint(0, 1)};",
                    "shift_in in2;",
                    "rx_clear;",
                ]
                if pushes_emitted < 3:
                    pool.append("push;")
                choice = rng.choice(pool)
                if choice == "push;":
                    pushes_emitted += 1
                stmts.append(f"        {choice}")
            stmts.append("        push;")

            src = (
                f"protocol DAG_STRESS_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        d0:   uio[0] push_pull init=0;\n"
                f"        c1:   uio[1] push_pull init=0;\n"
                f"        in2:  uio[2] input;\n"
                f"        aux3: uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    crc c0 = crc16_usb on tx(t0);\n"
                f"    thread t0 [mode=txrx, bits={bits}, order={order}, autopull] {{\n"
                + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"dag_stress_{i:02d}",
                family="vliw_dag_stress",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in_val},
                check_crc=True,
                max_sim_clks=1500,
                notes="dense 5-slot TX+SS+RX+CRC+FLOW DAG packing",
            ))

        elif variant == 1:
            # Pull -> branch hazard stress! (specifically tests peephole merge of TX_PULL + FLOW_JFLAG TX_EMPTY!)
            n_words = rng.choice([1, 2, 3])
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            src = (
                f"protocol PULL_BRANCH_HAZ_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        tag: uio[1] push_pull init=0;\n"
                f"        fin: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb] {{\n"
                f"        do {{\n"
                f"            pull;\n"
                f"            if tx_empty {{ drive tag=1; }} else {{ drive tag=0; }}\n"
                f"            repeat 4 {{ shift_out tx; }}\n"
                f"        }} while tx_not_empty;\n"
                f"        drive fin=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"dag_stress_{i:02d}",
                family="vliw_dag_stress",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                max_sim_clks=1500,
                notes=f"pull immediately followed by tx_empty branch (n_words={n_words})",
            ))

        elif variant == 2:
            # Push + repeat + peephole boundary stress: repeat immediately after drive/push/pull
            # Tests scheduler's `prev_b.flow = "FLOW_RPT"` and `prev_b.flow = "FLOW_SET_Y"` packing!
            n_words = 2
            tx_words = [rng.randint(1, 0xFF) for _ in range(n_words)]
            in_val = rng.randint(0, 1)
            r1 = rng.randint(2, 5)
            r2 = rng.randint(2, 3)
            src = (
                f"protocol RPT_PACK_HAZ_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        tx:  uio[0] push_pull init=0;\n"
                f"        clk: uio[1] push_pull init=0;\n"
                f"        rx:  uio[2] input;\n"
                f"        cs:  uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    thread t0 [mode=txrx, bits=8, order=lsb] {{\n"
                f"        pull;\n"
                f"        drive cs=0;\n"
                f"        repeat {r1} {{ drive clk=0; shift_out tx; drive clk=1; shift_in rx; }}\n"
                f"        push;\n"
                f"        pull;\n"
                f"        repeat {r2} {{\n"
                f"            repeat 2 {{ drive clk=0; shift_out tx; drive clk=1; shift_in rx; }}\n"
                f"            push;\n"
                f"        }}\n"
                f"        drive cs=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"dag_stress_{i:02d}",
                family="vliw_dag_stress",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                static_uio_in={2: in_val},
                max_sim_clks=1500,
                notes="RPT and SET_Y packing into preceding drive/push/pull bundles",
            ))

        elif variant == 3:
            # Causal I/O ordering stress: interleaved pin outputs and pin inputs (JPIN + RX_SAMP + TX + SS)
            in2_v = rng.randint(0, 1)
            stmts = []
            for k in range(rng.randint(6, 12)):
                v0 = rng.randint(0, 1)
                v1 = rng.randint(0, 1)
                stmts.append(f"        drive p0={v0};")
                stmts.append(f"        drive p1={v1};")
                if k % 2 == 0:
                    stmts.append("        shift_in in2;")
                else:
                    stmts.append(f"        if pin_high in2 {{ drive p3=1; }} else {{ drive p3=0; }}")
            stmts.append("        push;")
            src = (
                f"protocol CAUSAL_IO_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p0:  uio[0] push_pull init=0;\n"
                f"        p1:  uio[1] push_pull init=0;\n"
                f"        in2: uio[2] input;\n"
                f"        p3:  uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=rx, bits=8, order=msb] {{\n"
                + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"dag_stress_{i:02d}",
                family="vliw_dag_stress",
                seed=seed,
                source=src,
                static_uio_in={2: in2_v},
                max_sim_clks=1200,
                notes="interleaved pin out/in causal DAG ordering",
            ))

        else:
            # Peephole merge hazard stress: `drive p=1;` followed by `do ... while`, `if`, `halt`, `delay`
            # Also tests WAW on lane 2 (`TX_L2_0/1`) + lane 0 (`TX_C0/1`) + lane 1 (`SS_L1`) + lane 3 (`SS_L3`)
            stmts = []
            for _ in range(rng.randint(10, 18)):
                p = rng.choice(["p0", "p1", "p2", "p3"])
                v = rng.randint(0, 1)
                stmts.append(f"        drive {p}={v};")
                if rng.random() < 0.2:
                    stmts.append(f"        delay {rng.choice([1, 2])} slots;")
            src = (
                f"protocol FOUR_LANE_PACK_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p0: uio[0] push_pull init=0;\n"
                f"        p1: uio[1] push_pull init=1;\n"
                f"        p2: uio[2] push_pull init=0;\n"
                f"        p3: uio[3] push_pull init=1;\n"
                f"    }}\n"
                f"    thread t0 {{\n"
                + "\n".join(stmts) + "\n        halt;\n    }\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"dag_stress_{i:02d}",
                family="vliw_dag_stress",
                seed=seed,
                source=src,
                max_sim_clks=1500,
                notes="4-output-lane TX(L0/L2)+SS(L1/L3)+delay packing",
            ))
    return cases


# =============================================================================
# Family 5: Timed Pulses, Delays & `at_rate` Regions (15 programs)
# =============================================================================
def _gen_timed_at_rate(base_seed: int, count: int = 15) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 3

        if variant == 0:
            # Explicit ns pulses (like WS2812B / 1-Wire) with exact pulse-width verification
            # Pick multiples of 200 ns (12 clks = divisible by both d=3 and d=4!) for exact 0-skew checks
            t_hi = rng.choice([200, 400, 600, 800, 1000])
            t_lo = rng.choice([200, 400, 600, 800])
            n_rep = rng.randint(3, 6)
            src = (
                f"protocol TIMED_PULSE_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        sig: uio[0] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 {{\n"
                f"        repeat {n_rep} {{\n"
                f"            pulse sig=1 for {t_hi} ns;\n"
                f"            pulse sig=0 for {t_lo} ns;\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"timed_rate_{i:02d}",
                family="timed_at_rate",
                seed=seed,
                source=src,
                pulse_tol_clks=0,
                max_sim_clks=2000,
                notes=f"pulse hi={t_hi}ns lo={t_lo}ns x{n_rep}",
            ))

        elif variant == 1:
            # `at_rate` bitrate serial TX with shift_out + auto-selected wheel/div
            rate_khz = rng.choice([1000, 1500, 2000, 3000, 5000])
            bits = rng.choice([8, 12])
            mask = (1 << bits) - 1
            tx_words = [rng.randint(1, mask) for _ in range(2)]
            src = (
                f"protocol AT_RATE_TX_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    bitrate {rate_khz} kHz;\n"
                f"    pins {{\n"
                f"        tx: uio[0] push_pull init=1;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits={bits}, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        do {{\n"
                f"            drive tx=0;\n"
                f"            repeat {bits} {{\n"
                f"                at_rate bitrate {{ shift_out tx; }}\n"
                f"            }}\n"
                f"            drive tx=1;\n"
                f"        }} while tsr_has;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"timed_rate_{i:02d}",
                family="timed_at_rate",
                seed=seed,
                source=src,
                tx_fifos={0: tx_words},
                max_sim_clks=3000,
                notes=f"at_rate {rate_khz} kHz serial TX bits={bits}",
            ))

        else:
            # `at_rate` with sub-bit `pulse` + `shift_out ... for dur` (WS2812B-style PWM)
            # Total bit time = 1200 ns (72 clks, divisible by 3 and 4) = 400 + 400 + 400 ns
            # or 1500 ns (90 clks, divisible by 3) = 450 + 450 + 600 ns
            bit_t, p1, p2, p3 = rng.choice([
                (1200, 400, 400, 400),
                (1250, 400, 400, 450),
                (1500, 450, 450, 600),
            ])
            tx_w = rng.randint(1, 0xFF)
            src = (
                f"protocol PWM_RATE_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    bit_time {bit_t} ns;\n"
                f"    pins {{\n"
                f"        din: uio[0] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order=msb, autopull] {{\n"
                f"        pull;\n"
                f"        do {{\n"
                f"            at_rate {bit_t} ns {{\n"
                f"                pulse din=1 for {p1} ns;\n"
                f"                shift_out din for {p2} ns;\n"
                f"                pulse din=0 for {p3} ns;\n"
                f"            }}\n"
                f"        }} while tsr_has;\n"
                f"        pulse din=0 for 1200 ns;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"timed_rate_{i:02d}",
                family="timed_at_rate",
                seed=seed,
                source=src,
                tx_fifos={0: [tx_w]},
                max_sim_clks=2500,
                notes=f"at_rate {bit_t}ns PWM ({p1}/{p2}/{p3} ns)",
            ))
    return cases


# =============================================================================
# Family 6: Multi-Thread Concurrent & TDM Wheel Variations (15 programs)
# =============================================================================
def _gen_multi_thread_wheels(base_seed: int, count: int = 15) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 3

        if variant == 0:
            # 2 independent concurrent threads with different dividers, bit orders, and shift/drive patterns
            div0 = rng.choice([0, 1, 2])
            div1 = rng.choice([0, 1, 3])
            ord0 = rng.choice(["msb", "lsb"])
            ord1 = rng.choice(["msb", "lsb"])
            w0 = rng.randint(1, 0xFF)
            w1 = rng.randint(1, 0xFF)
            src = (
                f"protocol DUAL_THR_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a0: uio[0] push_pull init=0;\n"
                f"        a1: uio[1] push_pull init=0;\n"
                f"        b0: uio[2] push_pull init=0;\n"
                f"        b1: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=8, order={ord0}, div={div0}] {{\n"
                f"        pull;\n"
                f"        repeat 8 {{ drive a1=0; shift_out a0; drive a1=1; }}\n"
                f"        drive a1=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t1 [mode=tx, bits=8, order={ord1}, div={div1}] {{\n"
                f"        pull;\n"
                f"        repeat 8 {{ drive b1=0; shift_out b0; drive b1=1; }}\n"
                f"        drive b1=0;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"multi_thr_{i:02d}",
                family="multi_thread_wheels",
                seed=seed,
                source=src,
                tx_fifos={0: [w0], 1: [w1]},
                max_sim_clks=2500,
                notes=f"2-thread concurrent div=({div0},{div1}) ord=({ord0},{ord1})",
            ))

        elif variant == 1:
            # 2-thread 10 Mbps / 20 MHz 3-slot wheel [0, 1, 2] via `at_rate 10 Mbps`!
            # Thread 0 drives differential Manchester (2 bundles/bit = 6 clks -> forces [0,1,2] wheel!)
            # Thread 1 drives independent pins concurrently on the same [0,1,2] wheel!
            w0 = rng.randint(1, 0xFFFF)
            n_tog = rng.randint(4, 10)
            src = (
                f"protocol WHEEL3_CONC_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    bitrate 10 Mbps;\n"
                f"    pins {{\n"
                f"        tdp: uio[0] push_pull init=hiz;\n"
                f"        tdn: uio[1] push_pull init=hiz;\n"
                f"        aux: uio[2] push_pull init=0;\n"
                f"        clk: uio[3] push_pull init=0;\n"
                f"    }}\n"
                f"    thread t0 [mode=tx, bits=16, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        enable_oe tdp, tdn;\n"
                f"        do {{\n"
                f"            at_rate 10 Mbps {{\n"
                f"                shift_out_manchester tdp, tdn;\n"
                f"            }}\n"
                f"        }} while tsr_has;\n"
                f"        idle_diff tdp, tdn;\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t1 [div=1] {{\n"
                f"        repeat {n_tog} {{\n"
                f"            drive aux=1; drive clk=1;\n"
                f"            drive aux=0; drive clk=0;\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"multi_thr_{i:02d}",
                family="multi_thread_wheels",
                seed=seed,
                source=src,
                tx_fifos={0: [w0]},
                # Note: `enable_oe tdp, tdn;` before `shift_out_manchester` initializes tdp/tdn from Hi-Z
                # Check all pins cleanly; tdp/tdn transition from Z -> manchester -> Z
                check_pins=["tdp", "tdn", "aux", "clk"],
                max_sim_clks=1500,
                notes="2-thread concurrent on auto [0,1,2] wheel with 10 Mbps Manchester",
            ))

        else:
            # 3-thread concurrent program with mixed push_pull, open_drain, and RX shift_in!
            in_val = rng.randint(0, 1)
            n0 = rng.randint(3, 6)
            n1 = rng.randint(3, 6)
            src = (
                f"protocol TRI_THR_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        p0:  uio[0] push_pull init=0;\n"
                f"        p1:  uio[1] open_drain;\n"
                f"        p2:  uio[2] push_pull init=1;\n"
                f"        in3: uio[3] input;\n"
                f"    }}\n"
                f"    thread t0 [div=0] {{\n"
                f"        repeat {n0} {{ drive p0=1; drive p0=0; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t1 [div=1] {{\n"
                f"        repeat {n1} {{ drive p1=0; release p1; }}\n"
                f"        halt;\n"
                f"    }}\n"
                f"    thread t2 [mode=rx, bits=4, order=msb, autopush, div=2] {{\n"
                f"        drive p2=0;\n"
                f"        repeat 4 {{ shift_in in3; }}\n"
                f"        drive p2=1;\n"
                f"        halt;\n"
                f"    }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"multi_thr_{i:02d}",
                family="multi_thread_wheels",
                seed=seed,
                source=src,
                static_uio_in={3: in_val},
                od_uio_indices=[1],
                max_sim_clks=1500,
                notes="3-thread concurrent mixed push_pull + open_drain + RX autopush",
            ))
    return cases


# =============================================================================
# Family 7: Pin-CLC LUT4 Boolean Triggers & Wildcard TCAM Reflexes (15 programs)
# =============================================================================
def _gen_random_bool_expr(rng: random.Random, atoms: List[str], depth: int = 0) -> str:
    if depth >= 2 or (depth >= 1 and rng.random() < 0.35):
        atom = rng.choice(atoms)
        if rng.random() < 0.35:
            return f"!{atom}"
        return atom
    op = rng.choice(["&", "|", "^"])
    lhs = _gen_random_bool_expr(rng, atoms, depth + 1)
    rhs = _gen_random_bool_expr(rng, atoms, depth + 1)
    expr = f"({lhs} {op} {rhs})"
    if rng.random() < 0.25:
        expr = f"!{expr}"
    return expr


def _gen_clc_tcam_frontend(base_seed: int, count: int = 15) -> List[FuzzCase]:
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        variant = i % 3

        # Build a rich 48-cycle 60 MHz stimulus over uio[0..3] (covering all 16 combinations + edges + holds)
        timeline: List[int] = []
        # Include 2-3 cycle holds so sustain=1..3 can all trigger cleanly, plus transitions for prev()
        for step in range(20):
            pat = rng.randint(0, 0xF)
            hold = rng.choice([1, 2, 3, 4])
            timeline.extend([pat] * hold)
        # Ensure we also sweep through several deterministic patterns
        for pat in (0x0, 0x5, 0xA, 0xF, 0x3, 0xC, 0x0):
            timeline.extend([pat] * 2)

        if variant == 0:
            # 2-4 Pin-CLC LUT4 triggers with arbitrary boolean expressions over a, b, c, d, prev(a), prev(b)
            # + optional CLC0 -> CLC1 chaining!
            n_trigs = rng.randint(2, 4)
            trigs = []
            for t_i in range(n_trigs):
                pool = ["a", "b", "c", "d", "prev(a)", "prev(b)"]
                if t_i == 1 and rng.random() < 0.6:
                    # Chain CLC0 into CLC1!
                    chosen = ["tr0"] + rng.sample(["a", "b", "c"], k=rng.randint(1, 3))
                else:
                    chosen = rng.sample(pool, k=rng.randint(2, 4))
                expr = _gen_random_bool_expr(rng, chosen)
                sustain = rng.choice([1, 1, 2, 3])
                trigs.append(f"    trigger tr{t_i} = {expr} sustain {sustain};")
            src = (
                f"protocol CLC_FUZZ_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a: uio[0] input;\n"
                f"        b: uio[1] input;\n"
                f"        c: uio[2] input;\n"
                f"        d: uio[3] input;\n"
                f"    }}\n"
                + "\n".join(trigs) + "\n"
                f"    thread t0 {{ halt; }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"clc_tcam_{i:02d}",
                family="clc_tcam_frontend",
                seed=seed,
                source=src,
                frontend_uio_timeline=timeline,
                expect_halt=True,
                notes=f"{n_trigs} Pin-CLC LUT4 boolean triggers",
            ))

        elif variant == 1:
            # Pin-CLC triggers + multi-rule stateful Wildcard TCAM reflex machine overriding uio[4] / uio[5]
            tr0_expr = _gen_random_bool_expr(rng, rng.sample(["a", "b", "c", "prev(a)"], k=3))
            tr1_expr = _gen_random_bool_expr(rng, rng.sample(["a", "b", "d", "prev(b)"], k=3))
            v_a = rng.randint(0, 1)
            v_b = rng.randint(0, 1)
            v_c = rng.randint(0, 1)
            src = (
                f"protocol TCAM_FSM_{i} {{\n"
                f"    clock 60 MHz;\n"
                f"    pins {{\n"
                f"        a:    uio[0] input;\n"
                f"        b:    uio[1] input;\n"
                f"        c:    uio[2] input;\n"
                f"        d:    uio[3] input;\n"
                f"        act0: uio[4] push_pull init=0;\n"
                f"        act1: uio[5] open_drain;\n"
                f"    }}\n"
                f"    trigger tr0 = {tr0_expr} sustain 1;\n"
                f"    trigger tr1 = {tr1_expr} sustain 1;\n"
                f"    reflex r0 on (a={v_a}, b={v_b}) state 0 -> drive act0=1 hold next_state 1 capture_ts;\n"
                f"    reflex r1 on (prev(a)={v_a}, c={v_c}) state 1 -> drive act1=0 hold next_state 2;\n"
                f"    reflex r2 on (trigger=tr0) state 2 -> release act0 next_state 3;\n"
                f"    reflex r3 on (d=1) state 3 -> release act1 next_state 0;\n"
                f"    reflex r4 on (trigger=tr1) -> drive act0=0;\n"
                f"    thread t0 {{ halt; }}\n"
                f"}}\n"
            )
            cases.append(FuzzCase(
                case_id=f"clc_tcam_{i:02d}",
                family="clc_tcam_frontend",
                seed=seed,
                source=src,
                frontend_uio_timeline=timeline,
                expect_halt=True,
                od_uio_indices=[5],
                notes="5-rule stateful TCAM FSM + 2 Pin-CLCs + hold/release overrides",
            ))

        else:
            # Pin-CLC / TCAM hardware trap firing into a running thread!
            use_tcam_trap = rng.choice([True, False])
            if use_tcam_trap:
                src = (
                    f"protocol TCAM_TRAP_{i} {{\n"
                    f"    clock 60 MHz;\n"
                    f"    pins {{\n"
                    f"        a:    uio[0] input;\n"
                    f"        b:    uio[1] input;\n"
                    f"        c:    uio[2] input;\n"
                    f"        d:    uio[3] input;\n"
                    f"        flag: uio[4] push_pull init=0;\n"
                    f"    }}\n"
                    f"    trigger tr0 = (a & !b) | (prev(a) & b) sustain 1;\n"
                    f"    reflex fire_trap on (trigger=tr0) state 0 -> next_state 1 trap worker capture_ts;\n"
                    f"    thread worker [on_trap=caught] {{\n"
                    f"        loop {{ delay 1 slot; }}\n"
                    f"        trap caught {{ drive flag=1; irq; halt; }}\n"
                    f"    }}\n"
                    f"}}\n"
                )
            else:
                src = (
                    f"protocol CLC_TRAP_{i} {{\n"
                    f"    clock 60 MHz;\n"
                    f"    pins {{\n"
                    f"        a:    uio[0] input;\n"
                    f"        b:    uio[1] input;\n"
                    f"        c:    uio[2] input;\n"
                    f"        d:    uio[3] input;\n"
                    f"        flag: uio[4] push_pull init=0;\n"
                    f"    }}\n"
                    f"    trigger tr0 = (a ^ b) & c sustain 2;\n"
                    f"    thread worker [on_trap=tr0 -> caught] {{\n"
                    f"        loop {{ delay 1 slot; }}\n"
                    f"        trap caught {{ drive flag=1; irq; halt; }}\n"
                    f"    }}\n"
                    f"}}\n"
                )
            # Guarantee timeline triggers tr0
            trap_timeline = [0x0] * 6 + [0x5] * 6 + [0x7] * 6 + [0x1] * 6 + [0x2] * 6 + [0x0] * 6
            cases.append(FuzzCase(
                case_id=f"clc_tcam_{i:02d}",
                family="clc_tcam_frontend",
                seed=seed,
                source=src,
                frontend_uio_timeline=trap_timeline,
                expect_halt=True,
                notes=f"hardware trap via {'TCAM' if use_tcam_trap else 'Pin-CLC'}",
            ))
    return cases


def _gen_repeat_boundary_stress(base_seed: int, count: int = 5) -> List[FuzzCase]:
    """Stress back-to-back FLOW_RPT loops, repeat->delay, repeat->Y-loop, and repeat->halt boundaries."""
    cases: List[FuzzCase] = []
    for i in range(count):
        seed = base_seed + i
        rng = random.Random(seed)
        r1 = rng.randint(3, 7)
        r2 = rng.randint(3, 7)
        r3 = rng.randint(2, 5)
        src = (
            f"protocol RPT_BOUNDARY_{i} {{\n"
            f"    clock 60 MHz;\n"
            f"    pins {{\n"
            f"        a: uio[0] push_pull init=0;\n"
            f"        b: uio[1] push_pull init=0;\n"
            f"        c: uio[2] push_pull init=0;\n"
            f"    }}\n"
            f"    thread t0 {{\n"
            f"        repeat {r1} {{ drive a=1; drive a=0; }}\n"
            f"        repeat {r2} {{ drive b=1; drive b=0; }}\n"
            f"        delay 2 slots;\n"
            f"        repeat {r3} {{ drive c=1; drive c=0; }}\n"
            f"        halt;\n"
            f"    }}\n"
            f"}}\n"
        )
        cases.append(FuzzCase(
            case_id=f"rpt_bound_{i:02d}",
            family="vliw_dag_stress",
            seed=seed,
            source=src,
            max_sim_clks=1500,
            notes=f"back-to-back repeat({r1},{r2},{r3}) + delay + halt boundary",
        ))
    return cases


# =============================================================================
# Full Valid Fuzz Suite Builder (145 programs)
# =============================================================================
def generate_valid_fuzz_suite(master_seed: int = 20260602) -> List[FuzzCase]:
    """Deterministically generate 145 diverse valid `.bproto` differential fuzz cases."""
    cases: List[FuzzCase] = []
    cases.extend(_gen_pin_oe_hazards(master_seed + 1000, count=25))
    cases.extend(_gen_shift_loop_fifo(master_seed + 2000, count=25))
    cases.extend(_gen_branches_and_waits(master_seed + 3000, count=20))
    cases.extend(_gen_vliw_dag_stress(master_seed + 4000, count=25))
    cases.extend(_gen_repeat_boundary_stress(master_seed + 4500, count=5))
    cases.extend(_gen_timed_at_rate(master_seed + 5000, count=15))
    cases.extend(_gen_multi_thread_wheels(master_seed + 6000, count=15))
    cases.extend(_gen_clc_tcam_frontend(master_seed + 7000, count=15))
    return cases


# =============================================================================
# Negative / Adversarial Fuzz Suite (30 deliberately malformed/infeasible specs)
# =============================================================================
def generate_negative_fuzz_suite() -> List[NegativeCase]:
    """Return 30 malformed / timing-infeasible / resource-exceeding `.bproto` specs."""
    long_body = "\n".join(f"drive p={k & 1};" for k in range(135))
    seven_rules = "\n".join(f"reflex r{k} on (a=0) -> next_state {k & 3};" for k in range(7))
    five_threads = "\n".join(f"thread t{k} {{ halt; }}" for k in range(5))

    return [
        # --- ParseError (9 cases) ---
        NegativeCase("neg_01_bad_char", "parse", ParseError, "protocol P { @ }", "unexpected character"),
        NegativeCase("neg_02_unclosed_comment", "parse", ParseError, "protocol P { /* oops", "unterminated comment"),
        NegativeCase("neg_03_missing_semi", "parse", ParseError, "protocol P { clock 60 MHz thread t0 { halt; } }", "missing semicolon"),
        NegativeCase("neg_04_unknown_unit", "parse", ParseError, "protocol P { clock 60 GHz; thread t0 { halt; } }", "unknown unit"),
        NegativeCase("neg_05_bad_drive_val", "parse", ParseError, "protocol P { pins { a: uio[0] push_pull; } thread t0 { drive a=2; halt; } }", "drive value != 0/1"),
        NegativeCase("neg_06_repeat_zero", "parse", ParseError, "protocol P { pins { a: uio[0] push_pull; } thread t0 { repeat 0 { drive a=1; } halt; } }", "repeat 0"),
        NegativeCase("neg_07_unknown_stmt", "parse", ParseError, "protocol P { pins { a: uio[0] push_pull; } thread t0 { frobnicate a; halt; } }", "unknown statement"),
        NegativeCase("neg_08_bad_pin_bank", "parse", ParseError, "protocol P { pins { a: gpio[0] push_pull; } thread t0 { halt; } }", "invalid pin bank"),
        NegativeCase("neg_09_unclosed_block", "parse", ParseError, "protocol P { pins { a: uio[0] push_pull; } thread t0 { drive a=1;", "EOF inside block"),

        # --- SemanticError (7 cases) ---
        NegativeCase("neg_10_undef_pin", "semantic", SemanticError, "protocol P { thread t0 { drive nope=1; halt; } }", "undefined pin"),
        NegativeCase("neg_11_dup_pin", "semantic", SemanticError, "protocol P { pins { a: uio[0] push_pull; a: uio[1] push_pull; } thread t0 { halt; } }", "duplicate pin"),
        NegativeCase("neg_12_dup_thread", "semantic", SemanticError, "protocol P { thread t0 { halt; } thread t0 { halt; } }", "duplicate thread"),
        NegativeCase("neg_13_break_outside", "semantic", SemanticError, "protocol P { thread t0 { break; halt; } }", "break outside loop"),
        NegativeCase("neg_14_missing_trap", "semantic", SemanticError, "protocol P { thread t0 [on_trap=no_such] { halt; } }", "missing trap block"),
        NegativeCase("neg_15_undef_trig", "semantic", SemanticError, "protocol P { thread t0 { wait_trigger ghost; halt; } }", "undefined trigger"),
        NegativeCase("neg_16_no_threads", "semantic", SemanticError, "protocol P { clock 60 MHz; }", "zero threads"),

        # --- PinSafetyError (5 cases) ---
        NegativeCase("neg_17_od_drive_hi", "pin_safety", PinSafetyError, "protocol P { pins { sda: uio[0] open_drain; } thread t0 { drive sda=1; halt; } }", "open-drain drive=1"),
        NegativeCase("neg_18_od_toggle", "pin_safety", PinSafetyError, "protocol P { pins { sda: uio[0] open_drain; } thread t0 { toggle sda; halt; } }", "open-drain toggle"),
        NegativeCase("neg_19_od_reflex_hi", "pin_safety", PinSafetyError, "protocol P { pins { sda: uio[0] open_drain; scl: uio[1] input; } reflex bad on (scl=0) -> drive sda=1; thread t0 { halt; } }", "open-drain reflex drive=1"),
        NegativeCase("neg_20_drive_input", "pin_safety", PinSafetyError, "protocol P { pins { rx: uio[0] input; } thread t0 { drive rx=0; halt; } }", "driving input pin"),
        NegativeCase("neg_21_ui_push_pull", "pin_safety", PinSafetyError, "protocol P { pins { x: ui[0] push_pull; } thread t0 { halt; } }", "ui bank non-input"),

        # --- TimingError (3 cases) ---
        NegativeCase(
            "neg_22_unsched_rate", "timing", TimingError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] push_pull; } "
            "thread t0 { loop { at_rate 15 Mbps { drive a=1; drive a=0; drive a=1; } } } "
            "thread t1 { loop { drive b=1; drive b=0; } } }",
            "unschedulable 15 Mbps 3-bundle loop on 2-thread wheel",
        ),
        NegativeCase(
            "neg_23_pulse_overrun", "timing", TimingError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; } "
            "thread t0 { at_rate 500 ns { pulse a=1 for 400 ns; pulse a=0 for 400 ns; } halt; } }",
            "pulse sum exceeds at_rate window",
        ),
        NegativeCase(
            "neg_24_missing_bitrate", "timing", TimingError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; } "
            "thread t0 { at_rate bitrate { drive a=1; } halt; } }",
            "at_rate bitrate with no protocol bitrate",
        ),

        # --- ResourceError (6 cases) ---
        NegativeCase(
            "neg_25_code_overflow", "resource", ResourceError,
            f"protocol P {{ clock 60 MHz; pins {{ p: uio[0] push_pull; }} thread t0 {{ {long_body} halt; }} }}",
            ">128 word code SRAM overflow",
        ),
        NegativeCase(
            "neg_26_xbar_conflict", "resource", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; } "
            "thread t0 { drive a=1; halt; } thread t1 { drive a=0; halt; } }",
            "two threads driving same output pin",
        ),
        NegativeCase(
            "neg_27_too_many_tcam", "resource", ResourceError,
            f"protocol P {{ clock 60 MHz; pins {{ a: uio[0] input; }} {seven_rules} thread t0 {{ halt; }} }}",
            ">6 TCAM rules",
        ),
        NegativeCase(
            "neg_28_too_many_threads", "resource", ResourceError,
            f"protocol P {{ clock 60 MHz; {five_threads} }}",
            ">4 threads",
        ),
        NegativeCase(
            "neg_29_five_lut_vars", "resource", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] input; b: uio[1] input; c: uio[2] input; d: uio[3] input; e: uio[4] input; } "
            "trigger t = a & b & c & d & e; thread t0 { halt; } }",
            ">4 LUT4 inputs",
        ),
        NegativeCase(
            "neg_30_five_lanes", "resource", ResourceError,
            "protocol P { clock 60 MHz; pins { a: uio[0] push_pull; b: uio[1] push_pull; c: uio[2] push_pull; d: uio[3] push_pull; e: uio[4] push_pull; } "
            "thread t0 { drive a=1; drive b=1; drive c=1; drive d=1; drive e=1; halt; } }",
            ">4 lanes in one thread",
        ),
    ]


def run_negative_fuzz_suite() -> Dict[str, Any]:
    """Execute all 30 negative/adversarial fuzz cases and verify clean CompilerError rejection."""
    neg_cases = generate_negative_fuzz_suite()
    passed = 0
    failures: List[Dict[str, Any]] = []
    by_error_type: Dict[str, int] = {}

    for nc in neg_cases:
        try:
            compile_protocol(nc.source, filename=f"{nc.case_id}.bproto")
            failures.append({
                "case_id": nc.case_id,
                "reason": f"compiled without error (expected {nc.expected_error.__name__})",
            })
        except CompilerError as exc:
            et = type(exc).__name__
            by_error_type[et] = by_error_type.get(et, 0) + 1
            if isinstance(exc, nc.expected_error):
                passed += 1
            else:
                failures.append({
                    "case_id": nc.case_id,
                    "reason": f"got {et}, expected {nc.expected_error.__name__}: {exc}",
                })
        except Exception as exc:
            failures.append({
                "case_id": nc.case_id,
                "reason": f"UNCAUGHT non-CompilerError {type(exc).__name__}: {exc}",
            })

    return {
        "total": len(neg_cases),
        "passed": passed,
        "failed": len(failures),
        "by_error_type": by_error_type,
        "failures": failures,
    }


def run_reference_and_compile_check(cases: Sequence[FuzzCase]) -> List[Tuple[FuzzCase, ProtocolAST, CompiledProtocol, ProtocolRefResult]]:
    """Parse, compile, and run `ref_interp` on every valid fuzz case."""
    results = []
    for fc in cases:
        ast = parse_bproto(fc.source, filename=f"{fc.case_id}.bproto")
        compiled = compile_protocol(fc.source, filename=f"{fc.case_id}.bproto")
        # Build pin stimulus & sample_queues for ref_interp
        pin_by_hw: Dict[Tuple[str, int], str] = {(p.bank, p.index): p.name for p in ast.pins}
        static_stim: Dict[str, int] = {}
        for idx, val in fc.static_uio_in.items():
            pn = pin_by_hw.get(("uio", idx))
            if pn is not None:
                static_stim[pn] = val
        for idx, val in fc.static_ui_in.items():
            pn = pin_by_hw.get(("ui", idx))
            if pn is not None:
                static_stim[pn] = val

        sample_queues: Dict[int, Dict[str, List[int]]] = {}
        if fc.clocked_peer is not None:
            _clk_idx, din_idx, bits = fc.clocked_peer
            din_name = pin_by_hw.get(("uio", din_idx))
            if din_name is not None:
                sample_queues[0] = {din_name: list(bits)}

        # If timed_uio_stim is present (edge/level waits), provide a time-aware stimulus callable
        pin_stim_arg: Any = static_stim
        if fc.timed_uio_stim is not None:
            # Map cycle thresholds to pin states
            stim_events = list(fc.timed_uio_stim)

            def _timed_fn(pin_name: str, tick: int, clk_cycle: float, _ev=stim_events, _pbh=pin_by_hw) -> int:
                # Find matching uio index
                p_idx = None
                for (bk, idx), nm in _pbh.items():
                    if bk == "uio" and nm == pin_name:
                        p_idx = idx
                        break
                if p_idx is None:
                    return 1
                # Walk stimulus events using tick * 12 clks progression
                sim_t = tick * 12
                val = 1
                for t_start, oe_m, val_m in _ev:
                    if sim_t >= t_start and ((oe_m >> p_idx) & 1):
                        val = (val_m >> p_idx) & 1
                return val

            pin_stim_arg = _timed_fn

        step_clks = {tid: float(tb.step_clks) for tid, tb in compiled.threads.items()}
        wheel_d = {tid: float(tb.wheel_period) for tid, tb in compiled.threads.items()}
        ref = interpret_protocol(
            ast,
            tx_fifos=fc.tx_fifos,
            pin_stimulus=pin_stim_arg,
            sample_queues=sample_queues,
            step_clks=step_clks,
            wheel_d=wheel_d,
        )
        results.append((fc, ast, compiled, ref))
    return results


if __name__ == "__main__":
    valid = generate_valid_fuzz_suite()
    compiled_res = run_reference_and_compile_check(valid)
    neg = run_negative_fuzz_suite()
    tot_uops = sum(c.total_micro_ops for _, _, c, _ in compiled_res)
    tot_vliw = sum(c.total_vliw_insns for _, _, c, _ in compiled_res)
    print(f"Valid fuzz cases compiled & ref-interpreted: {len(compiled_res)}")
    print(f"Total micro-ops -> VLIW words: {tot_uops} -> {tot_vliw} (packing ratio {tot_uops / tot_vliw:.2f}x)")
    print(f"Negative fuzz cases: {neg['passed']}/{neg['total']} passed (failures={neg['failed']})")
    if neg["failures"]:
        for f in neg["failures"]:
            print("  NEG FAIL:", f)
