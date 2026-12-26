"""
BRAAVOS v0.2 VLIW Protocol Compiler — Pass 5: Pin-CLC LUT4 & Wildcard TCAM Synthesizer.

Compiles:
  1. High-level boolean `trigger` expressions over pins & `prev(pins)` into exact
     16-bit Pin-CLC LUT4 truth tables (`CLC_LUT`), 16-bit input mux words (`CLC_IN`),
     and sustain/config registers (`CLC_CFG`).
  2. High-level `reflex` rules into exact 16-bit Wildcard TCAM ternary match
     (`TCAM_VAL`, `TCAM_MASK`) and 16-bit action (`TCAM_ACT`) CSRs.

Enforces hardware limits (4 Pin-CLCs, <=4 unique inputs per LUT4, 6 TCAM rules,
supported pin banks) and static open-drain electrical safety on TCAM overrides.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
import sys
from typing import Dict, List, Optional, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402

from .errors import PinSafetyError, ResourceError, SemanticError
from .frontend import (
    BinaryBool,
    BoolExpr,
    BoolLit,
    PinDecl,
    PinRef,
    ProtocolAST,
    ReflexDecl,
    TriggerDecl,
    UnaryNot,
)


@dataclass(frozen=True)
class SynthesizedCLC:
    """Compiled Pin-CLC LUT4 hardware configuration."""

    idx: int
    name: str
    lut: int
    in_cfg: int
    cfg: int
    input_names: Tuple[str, ...]
    input_codes: Tuple[int, int, int, int]
    sustain: int
    edge_only: bool

    def as_tuple(self) -> Tuple[int, int, int, int]:
        return (self.idx, self.lut, self.in_cfg, self.cfg)


@dataclass(frozen=True)
class SynthesizedTCAM:
    """Compiled Wildcard TCAM Reflex rule."""

    rule: int
    name: str
    val: int
    mask: int
    act: int
    summary: str

    def as_tuple(self) -> Tuple[int, int, int, int]:
        return (self.rule, self.val, self.mask, self.act)


@dataclass
class FrontEndSynthesis:
    """Complete synthesized Pin Front-End configuration (Pin-CLCs + TCAM)."""

    clcs: List[SynthesizedCLC]
    clc_by_name: Dict[str, SynthesizedCLC]
    tcam_rules: List[SynthesizedTCAM]
    tcam_ctrl: Optional[int]


def _resolve_clc_input(
    ref: PinRef,
    pins_by_name: Dict[str, PinDecl],
    prior_clcs: Dict[str, SynthesizedCLC],
    clc_idx: int,
    source: Optional[str],
) -> Tuple[str, int]:
    """Map a boolean expression atom (`pin`, `prev(pin)`, or trigger0 chain) to CLC_IN code."""
    if not ref.prev and ref.name in prior_clcs:
        target = prior_clcs[ref.name]
        if target.idx != 0 or clc_idx == 0:
            raise ResourceError(
                f"Pin-CLC chaining only supports trigger 0 output (CLC_CHAIN0); "
                f"cannot chain trigger '{ref.name}' (CLC{target.idx}) into CLC{clc_idx}",
                ref.loc,
                source,
            )
        return (f"clc0({ref.name})", D.CLC_CHAIN0)

    if ref.name not in pins_by_name:
        raise SemanticError(f"undefined pin or trigger '{ref.name}' in trigger expression", ref.loc, source)
    p = pins_by_name[ref.name]
    if p.bank != "uio":
        raise ResourceError(
            f"Pin-CLC inputs only support uio[0..7] pins; '{p.name}' is on {p.bank}[{p.index}]",
            ref.loc,
            source,
        )
    if ref.prev:
        if not (0 <= p.index <= 5):
            raise ResourceError(
                f"prev({p.name}) requires uio[0..5] (hardware prev_uio is 6 bits); "
                f"'{p.name}' is uio[{p.index}]",
                ref.loc,
                source,
            )
        return (f"prev({p.name})", D.CLC_PREV_UIO0 + p.index)

    if 0 <= p.index <= 5:
        return (p.name, D.CLC_UIO0 + p.index)
    if p.index == 6:
        return (p.name, D.CLC_UIO6)
    if p.index == 7:
        return (p.name, D.CLC_UIO7)
    raise ResourceError(f"pin '{p.name}' index {p.index} out of range for Pin-CLC", ref.loc, source)


def _collect_bool_atoms(
    expr: BoolExpr,
    pins_by_name: Dict[str, PinDecl],
    prior_clcs: Dict[str, SynthesizedCLC],
    clc_idx: int,
    atoms: List[Tuple[str, int]],
    seen: Dict[str, int],
    source: Optional[str],
) -> None:
    if isinstance(expr, BoolLit):
        return
    if isinstance(expr, PinRef):
        key, code = _resolve_clc_input(expr, pins_by_name, prior_clcs, clc_idx, source)
        if key not in seen:
            seen[key] = len(atoms)
            atoms.append((key, code))
        return
    if isinstance(expr, UnaryNot):
        _collect_bool_atoms(expr.operand, pins_by_name, prior_clcs, clc_idx, atoms, seen, source)
        return
    if isinstance(expr, BinaryBool):
        _collect_bool_atoms(expr.left, pins_by_name, prior_clcs, clc_idx, atoms, seen, source)
        _collect_bool_atoms(expr.right, pins_by_name, prior_clcs, clc_idx, atoms, seen, source)
        return
    raise SemanticError(f"unsupported boolean expression node {type(expr).__name__}", expr.loc, source)


def _eval_bool_expr(
    expr: BoolExpr,
    pins_by_name: Dict[str, PinDecl],
    prior_clcs: Dict[str, SynthesizedCLC],
    clc_idx: int,
    seen: Dict[str, int],
    bits: Tuple[int, int, int, int],
    source: Optional[str],
) -> int:
    if isinstance(expr, BoolLit):
        return expr.value & 1
    if isinstance(expr, PinRef):
        key, _ = _resolve_clc_input(expr, pins_by_name, prior_clcs, clc_idx, source)
        return bits[seen[key]] & 1
    if isinstance(expr, UnaryNot):
        return 1 ^ _eval_bool_expr(expr.operand, pins_by_name, prior_clcs, clc_idx, seen, bits, source)
    if isinstance(expr, BinaryBool):
        lv = _eval_bool_expr(expr.left, pins_by_name, prior_clcs, clc_idx, seen, bits, source)
        rv = _eval_bool_expr(expr.right, pins_by_name, prior_clcs, clc_idx, seen, bits, source)
        if expr.op == "&":
            return lv & rv
        if expr.op == "|":
            return lv | rv
        if expr.op == "^":
            return lv ^ rv
    raise SemanticError(f"unsupported boolean operator in trigger", expr.loc, source)


def synthesize_trigger(
    trig: TriggerDecl,
    clc_idx: int,
    pins_by_name: Dict[str, PinDecl],
    prior_clcs: Dict[str, SynthesizedCLC],
    source: Optional[str] = None,
) -> SynthesizedCLC:
    """Synthesize a single `TriggerDecl` into a 16-bit Pin-CLC LUT4 + input mux."""
    if not (0 <= trig.sustain <= 127):
        raise ResourceError(
            f"trigger '{trig.name}' sustain {trig.sustain} out of range [0, 127]",
            trig.loc,
            source,
        )

    atoms: List[Tuple[str, int]] = []
    seen: Dict[str, int] = {}
    _collect_bool_atoms(trig.expr, pins_by_name, prior_clcs, clc_idx, atoms, seen, source)

    if len(atoms) > 4:
        names = ", ".join(k for k, _ in atoms)
        raise ResourceError(
            f"trigger '{trig.name}' uses {len(atoms)} distinct inputs ({names}), "
            f"exceeding 4-input Pin-CLC LUT4 hardware limit",
            trig.loc,
            source,
        )

    padded_codes = [code for _, code in atoms] + [D.CLC_CONST1] * (4 - len(atoms))
    in_cfg = (
        (padded_codes[0] & 0xF)
        | ((padded_codes[1] & 0xF) << 4)
        | ((padded_codes[2] & 0xF) << 8)
        | ((padded_codes[3] & 0xF) << 12)
    )

    lut = 0
    for idx in range(16):
        b = ((idx >> 0) & 1, (idx >> 1) & 1, (idx >> 2) & 1, (idx >> 3) & 1)
        if _eval_bool_expr(trig.expr, pins_by_name, prior_clcs, clc_idx, seen, b, source):
            lut |= 1 << idx

    cfg = 1 | ((trig.sustain & 0x7F) << 1) | ((1 if trig.edge_only else 0) << 8)
    return SynthesizedCLC(
        idx=clc_idx,
        name=trig.name,
        lut=lut,
        in_cfg=in_cfg,
        cfg=cfg,
        input_names=tuple(k for k, _ in atoms),
        input_codes=(padded_codes[0], padded_codes[1], padded_codes[2], padded_codes[3]),
        sustain=trig.sustain,
        edge_only=trig.edge_only,
    )


def synthesize_reflex(
    reflex: ReflexDecl,
    rule_idx: int,
    pins_by_name: Dict[str, PinDecl],
    clc_by_name: Dict[str, SynthesizedCLC],
    thread_ids: Dict[str, int],
    source: Optional[str] = None,
) -> SynthesizedTCAM:
    """Synthesize a single `ReflexDecl` into Wildcard TCAM (val, mask, act) words."""
    # Hardware key: {clc_out[1:0] (15:14), tcam_state[1:0] (13:12), prev_uio[5:0] (11:6), uio_s2[5:0] (5:0)}
    val = 0
    mask = 0
    cond_parts: List[str] = []

    for c in reflex.conditions:
        if c.kind in ("pin", "prev_pin"):
            if c.name not in pins_by_name:
                raise SemanticError(f"undefined pin '{c.name}' in reflex '{reflex.name}'", c.loc, source)
            p = pins_by_name[c.name]
            if p.bank != "uio" or not (0 <= p.index <= 5):
                raise ResourceError(
                    f"TCAM reflex match only supports uio[0..5]; '{p.name}' is {p.bank}[{p.index}]",
                    c.loc,
                    source,
                )
            bit = (6 + p.index) if c.kind == "prev_pin" else p.index
            if (mask >> bit) & 1:
                raise SemanticError(
                    f"duplicate TCAM key condition on '{c.name}' in reflex '{reflex.name}'",
                    c.loc,
                    source,
                )
            mask |= 1 << bit
            val |= (c.value & 1) << bit
            cond_parts.append(f"prev({c.name})={c.value}" if c.kind == "prev_pin" else f"{c.name}={c.value}")
        elif c.kind == "trigger":
            if c.name not in clc_by_name:
                raise SemanticError(f"undefined trigger '{c.name}' in reflex '{reflex.name}'", c.loc, source)
            clc = clc_by_name[c.name]
            if clc.idx not in (0, 1):
                raise ResourceError(
                    f"TCAM key only exposes CLC0 and CLC1 (bits [15:14]); trigger '{c.name}' is CLC{clc.idx}",
                    c.loc,
                    source,
                )
            bit = 14 + clc.idx
            mask |= 1 << bit
            val |= (c.value & 1) << bit
            cond_parts.append(f"clc{clc.idx}({c.name})={c.value}")
        else:
            raise SemanticError(f"unknown reflex condition kind {c.kind!r}", c.loc, source)

    if reflex.state is not None:
        if not (0 <= reflex.state <= 3):
            raise ResourceError(
                f"TCAM state {reflex.state} in reflex '{reflex.name}' out of range [0, 3]",
                reflex.loc,
                source,
            )
        mask |= 0x3 << 12
        val |= (reflex.state & 0x3) << 12
        cond_parts.append(f"state={reflex.state}")

    a = reflex.action
    pin_idx = 0
    drv_en = 0
    out_val = 0
    oe_val = 0
    hold = 0
    clr_hold = 0
    next_state = 0
    upd_state = 0
    trap_en = 0
    trap_tid = 0
    cap_ts = 1 if a.capture_ts else 0
    act_parts: List[str] = []

    if a.drive_pin is not None:
        if a.drive_pin not in pins_by_name:
            raise SemanticError(f"undefined pin '{a.drive_pin}' in reflex '{reflex.name}'", a.loc, source)
        dp = pins_by_name[a.drive_pin]
        if dp.bank != "uio" or not (0 <= dp.index <= 7):
            raise ResourceError(
                f"TCAM override only supports uio[0..7]; '{dp.name}' is {dp.bank}[{dp.index}]",
                a.loc,
                source,
            )
        if dp.mode == "input":
            raise PinSafetyError(
                f"reflex '{reflex.name}' cannot drive input-only pin '{dp.name}'",
                a.loc,
                source,
            )
        if dp.mode == "open_drain" and a.drive_val == 1 and a.drive_oe == 1:
            raise PinSafetyError(
                f"open-drain safety violation in reflex '{reflex.name}': cannot push-pull drive '{dp.name}=1' "
                f"on an open_drain pin (use 'release {dp.name}' instead)",
                a.loc,
                source,
            )
        pin_idx = dp.index
        drv_en = 1
        out_val = a.drive_val or 0
        oe_val = a.drive_oe if a.drive_oe is not None else 1
        hold = 1 if a.hold else 0
        act_parts.append(
            f"tristate {dp.name}" if oe_val == 0 else f"drive {dp.name}={out_val}" + (" hold" if hold else "")
        )

    if a.release_pin is not None:
        if a.release_pin not in pins_by_name:
            raise SemanticError(f"undefined pin '{a.release_pin}' in reflex '{reflex.name}'", a.loc, source)
        rp = pins_by_name[a.release_pin]
        if rp.bank != "uio" or not (0 <= rp.index <= 7):
            raise ResourceError(
                f"TCAM override release only supports uio[0..7]; '{rp.name}' is {rp.bank}[{rp.index}]",
                a.loc,
                source,
            )
        if a.drive_pin is not None and rp.index != pin_idx:
            raise ResourceError(
                f"single TCAM rule '{reflex.name}' cannot target two different pins "
                f"('{a.drive_pin}' and '{a.release_pin}')",
                a.loc,
                source,
            )
        pin_idx = rp.index
        clr_hold = 1
        act_parts.append(f"release {rp.name}")

    if a.next_state is not None:
        if not (0 <= a.next_state <= 3):
            raise ResourceError(
                f"TCAM next_state {a.next_state} in reflex '{reflex.name}' out of range [0, 3]",
                a.loc,
                source,
            )
        next_state = a.next_state
        upd_state = 1
        act_parts.append(f"next_state={next_state}")

    if a.trap_thread is not None:
        if a.trap_thread not in thread_ids:
            raise SemanticError(
                f"undefined thread '{a.trap_thread}' in reflex '{reflex.name}' trap action",
                a.loc,
                source,
            )
        trap_en = 1
        trap_tid = thread_ids[a.trap_thread]
        act_parts.append(f"trap T{trap_tid}({a.trap_thread})")

    if cap_ts:
        act_parts.append("capture_ts")

    act = D.pack_tcam_act(
        pin=pin_idx,
        drv_en=drv_en,
        out_val=out_val,
        oe_val=oe_val,
        hold=hold,
        clr_hold=clr_hold,
        next_state=next_state,
        upd_state=upd_state,
        trap_en=trap_en,
        trap_tid=trap_tid,
        cap_ts=cap_ts,
        en=1,
    )

    summary = f"if ({', '.join(cond_parts)}) -> {', '.join(act_parts)}"
    return SynthesizedTCAM(rule=rule_idx, name=reflex.name, val=val, mask=mask, act=act, summary=summary)


def synthesize_frontend(
    ast: ProtocolAST,
    pins_by_name: Dict[str, PinDecl],
    thread_ids: Dict[str, int],
    source: Optional[str] = None,
) -> FrontEndSynthesis:
    """Synthesize all Pin-CLC triggers and Wildcard TCAM reflex rules for a protocol."""
    if len(ast.triggers) > D.NUM_CLCS:
        raise ResourceError(
            f"protocol '{ast.name}' declares {len(ast.triggers)} triggers, "
            f"exceeding hardware limit of {D.NUM_CLCS} Pin-CLCs",
            ast.triggers[D.NUM_CLCS].loc,
            source,
        )

    clcs: List[SynthesizedCLC] = []
    clc_by_name: Dict[str, SynthesizedCLC] = {}
    for idx, trig in enumerate(ast.triggers):
        if trig.name in clc_by_name:
            raise SemanticError(f"duplicate trigger name '{trig.name}'", trig.loc, source)
        syn = synthesize_trigger(trig, idx, pins_by_name, clc_by_name, source)
        clcs.append(syn)
        clc_by_name[trig.name] = syn

    if len(ast.reflexes) > D.NUM_TCAM_RULES:
        raise ResourceError(
            f"protocol '{ast.name}' declares {len(ast.reflexes)} reflex rules, "
            f"exceeding hardware limit of {D.NUM_TCAM_RULES} TCAM rules",
            ast.reflexes[D.NUM_TCAM_RULES].loc,
            source,
        )

    tcam_rules: List[SynthesizedTCAM] = []
    seen_reflex: set = set()
    for ridx, rdecl in enumerate(ast.reflexes):
        if rdecl.name in seen_reflex:
            raise SemanticError(f"duplicate reflex rule name '{rdecl.name}'", rdecl.loc, source)
        seen_reflex.add(rdecl.name)
        tcam_rules.append(synthesize_reflex(rdecl, ridx, pins_by_name, clc_by_name, thread_ids, source))

    tcam_ctrl = 0x0009 if tcam_rules else None  # en=1, set_state=1, state=0
    return FrontEndSynthesis(
        clcs=clcs,
        clc_by_name=clc_by_name,
        tcam_rules=tcam_rules,
        tcam_ctrl=tcam_ctrl,
    )
