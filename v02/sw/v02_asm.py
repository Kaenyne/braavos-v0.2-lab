"""
BRAAVOS v0.2 Hybrid — 32-bit VLIW Assembler (Python Builder + Plain-Text Frontend).

Supports both:
  1. Plain-text assembly via `assemble(text, origin=0, consts=None)` -> `V02Program`:
       - Labels (`loop:`), `;` or `#` comments, blank lines, `NAME = VALUE` constants
       - Parallel VLIW slots on any instruction:
           `tx=... rx=... oe=... ss=... crc=... dly=N` (or `[N]` delay shorthand)
       - Mnemonics:
           `nop`, `insn`, slot-only (`tx=DIFF_PEEK oe=DIFF_DRV crc=TX`),
           `jmp TARGET`, `jnz_x TARGET`, `jnz_y TARGET`,
           `jpin LANE POL TARGET`, `jflag FLAG TARGET`,
           `rpt BODY_LEN [, COUNT]`, `wait COND [ARG]`,
           `set_x IMM`, `set_y IMM`, `irq [host=0|1]`,
           `pull_wait`, `halt`, `wait60 CYCLES`
  2. Programmatic builder via `V02Asm` (100% backward compatible).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import os
import re
import sys
from typing import Dict, List, Optional, Tuple, Union
import warnings

_SW_DIR = os.path.dirname(os.path.abspath(__file__))
_SPEC_DIR = os.path.join(os.path.dirname(_SW_DIR), "spec")
if _SPEC_DIR not in sys.path:
    sys.path.insert(0, _SPEC_DIR)
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402

# BRAAVOS v0.4.1 strict CSR decode window (0x8000..0x81FF).
# Addresses in 0x8200..0x8FFF formerly mirrored 0x8000..0x81FF on pre-v0.4.1 RTL
# and now decode unmapped (reads return 0x0000; writes are ignored).
CSR_WINDOW_START = 0x8000
CSR_WINDOW_END = 0x81FF
CSR_UNMAPPED_ALIAS_START = 0x8200
CSR_UNMAPPED_ALIAS_END = 0x8FFF


class AsmError(ValueError):
    """Raised on syntax, label, mnemonic, or range errors during VLIW assembly."""


def validate_csr_addr(addr: int, *, strict_csr: bool = False, context: str = "") -> int:
    """Guard against CSR addresses in unmapped alias range `0x8200..0x8FFF`.

    On BRAAVOS v0.4.1 silicon, CSRs decode strictly within `0x8000..0x81FF`
    (`b_addr[15:9] == 7'b1000_000`). Addresses in `0x8200..0x8FFF` decode unmapped
    (reads return `0x0000`, writes have zero effect).

    Rejects booleans and non-integer values (e.g. floats) before range checking.
    By default emits a `UserWarning` on `0x8200..0x8FFF`; when `strict_csr=True`,
    raises `AsmError`.
    """
    prefix = f"{context}: " if context else ""
    if isinstance(addr, bool) or not isinstance(addr, int):
        raise AsmError(
            f"{prefix}CSR address must be an exact int (not bool/float), "
            f"got {addr!r} ({type(addr).__name__})"
        )
    a = addr
    if CSR_UNMAPPED_ALIAS_START <= a <= CSR_UNMAPPED_ALIAS_END:
        msg = (
            f"{prefix}CSR address 0x{a:04X} is in unmapped mirror range 0x8200..0x8FFF "
            f"(outside BRAAVOS v0.4.1 strict CSR decode window 0x8000..0x81FF; "
            f"reads return 0x0000 and writes are ignored)"
        )
        if strict_csr:
            raise AsmError(msg)
        warnings.warn(msg, UserWarning, stacklevel=2)
    return a


@dataclass
class V02Program:
    """Assembled 32-bit VLIW program produced by `assemble()`."""

    words: List[int]
    origin: int = 0
    labels: Dict[str, int] = field(default_factory=dict)

    @property
    def start(self) -> int:
        return self.origin

    def assemble(self) -> List[int]:
        """Return a copy of the assembled 32-bit instruction words."""
        return list(self.words)

    def to_u16_words(self) -> List[int]:
        """Return interleaved [lo16, hi16, ...] ready for Host SPI burst write."""
        out: List[int] = []
        for w in self.words:
            out.append(w & 0xFFFF)
            out.append((w >> 16) & 0xFFFF)
        return out


def _resolve_enum(val: Union[int, str], table: Dict[str, int], prefix: str = "") -> int:
    if isinstance(val, int):
        return val
    key = val.upper()
    if key in table:
        return table[key]
    if prefix and (prefix + key) in table:
        return table[prefix + key]
    raise ValueError(f"Unknown mnemonic '{val}' (expected one of {sorted(table.keys())})")


class V02Asm:
    """Two-pass assembler for BRAAVOS v0.2 32-bit VLIW programs."""

    def __init__(self, origin: int = 0, strict_csr: bool = False):
        self.origin = origin
        self.strict_csr = bool(strict_csr)
        self.labels: Dict[str, int] = {}
        self._items: List[dict] = []

    def check_csr_addr(self, addr: int, context: str = "") -> int:
        """Validate a CSR address against BRAAVOS v0.4.1's strict 0x8000..0x81FF window."""
        return validate_csr_addr(addr, strict_csr=self.strict_csr, context=context)

    @property
    def pc(self) -> int:
        return self.origin + len(self._items)

    def label(self, name: str) -> "V02Asm":
        if name in self.labels:
            raise ValueError(f"Duplicate label: {name}")
        self.labels[name] = self.pc
        return self

    def insn(
        self,
        tx: Union[int, str] = 0,
        rx: Union[int, str] = 0,
        oe: Union[int, str] = 0,
        ss: Union[int, str] = 0,
        crc: Union[int, str] = 0,
        flow: Union[int, str] = 0,
        dly: int = 0,
        imm: Union[int, str] = 0,
        imm_hi: int = 0,
    ) -> "V02Asm":
        """Emit one parallel 32-bit VLIW instruction.

        If `imm` is a label string, it is resolved to a 7-bit PC in [6:0],
        and combined with `imm_hi` in bits [9:7].
        """
        self._items.append({
            "tx": _resolve_enum(tx, S.TX_OP, "TX_"),
            "rx": _resolve_enum(rx, S.RX_OP, "RX_"),
            "oe": _resolve_enum(oe, S.OE_OP, "OE_"),
            "ss": _resolve_enum(ss, S.SS_OP, "SS_"),
            "crc": _resolve_enum(crc, S.CRC_OP, "CRC_"),
            "flow": _resolve_enum(flow, S.FLOW_OP, "FLOW_"),
            "dly": int(dly),
            "imm": imm,
            "imm_hi": int(imm_hi),
        })
        return self

    # Convenience builders for common VLIW control-flow combinations
    def jmp(self, target: Union[int, str], **kw) -> "V02Asm":
        return self.insn(flow="FLOW_JMP", imm=target, **kw)

    def jnz_x(self, target: Union[int, str], **kw) -> "V02Asm":
        return self.insn(flow="FLOW_JNZ_X", imm=target, **kw)

    def jnz_y(self, target: Union[int, str], **kw) -> "V02Asm":
        return self.insn(flow="FLOW_JNZ_Y", imm=target, **kw)

    def jpin(self, lane: int, level: int, target: Union[int, str], **kw) -> "V02Asm":
        imm_hi = ((level & 1) << 2) | (lane & 3)
        return self.insn(flow="FLOW_JPIN", imm=target, imm_hi=imm_hi, **kw)

    def jflag(self, cond: Union[int, str], target: Union[int, str], **kw) -> "V02Asm":
        c = _resolve_enum(cond, S.JFLAG_COND, "JF_")
        return self.insn(flow="FLOW_JFLAG", imm=target, imm_hi=c, **kw)

    def rpt(self, body_len: int, count: int = 0, **kw) -> "V02Asm":
        """Zero-overhead repeat loop: repeats the next `body_len` (1..8) insns `count` times (0=use X)."""
        assert 1 <= body_len <= 8
        assert 0 <= count <= 127
        imm = (((body_len - 1) & 7) << 7) | (count & 0x7F)
        return self.insn(flow="FLOW_RPT", imm=imm, **kw)

    def wait(self, mode: Union[int, str], arg: int = 0, **kw) -> "V02Asm":
        m = _resolve_enum(mode, S.WAIT_MODE, "WM_")
        imm = ((m & 7) << 7) | (arg & 0x7F)
        return self.insn(flow="FLOW_WAIT", imm=imm, **kw)

    def set_x(self, val: int, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_SET_X", imm=val & 0x3FF, **kw)

    def set_y(self, val: int, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_SET_Y", imm=val & 0x3FF, **kw)

    def irq(self, host_irq: int = 0, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_IRQ", imm=host_irq & 1, **kw)

    def halt(self, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_HALT", **kw)

    def wait60(self, cycles: int, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_WAIT_60", imm=cycles & 0x3FF, **kw)

    def wait_dpll(self, unit: int = 0, eof: int = 0, **kw) -> "V02Asm":
        imm = ((eof & 1) << 1) | (unit & 1)
        return self.insn(flow="FLOW_WAIT_DPLL", imm=imm, **kw)

    def evt(self, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_EVT", imm=0, **kw)

    def wait_evt(self, **kw) -> "V02Asm":
        return self.insn(flow="FLOW_EVT", imm=(1 << 9), **kw)

    def assemble(self) -> List[int]:
        """Resolve labels and return list of 32-bit VLIW instruction words."""
        words: List[int] = []
        for item in self._items:
            raw_imm = item["imm"]
            if isinstance(raw_imm, str):
                if raw_imm not in self.labels:
                    raise ValueError(f"Undefined label: '{raw_imm}'")
                pc_tgt = self.labels[raw_imm]
                assert 0 <= pc_tgt < D.THREAD_CODE, f"Label '{raw_imm}' PC {pc_tgt} >= 128"
                imm_val = ((item["imm_hi"] & 0x7) << 7) | (pc_tgt & 0x7F)
            else:
                if item["imm_hi"]:
                    imm_val = ((item["imm_hi"] & 0x7) << 7) | (int(raw_imm) & 0x7F)
                else:
                    imm_val = int(raw_imm) & 0x3FF
            words.append(
                S.encode_vliw(
                    tx=item["tx"],
                    rx=item["rx"],
                    oe=item["oe"],
                    ss=item["ss"],
                    crc=item["crc"],
                    flow=item["flow"],
                    dly=item["dly"],
                    imm=imm_val,
                )
            )
        return words

    def to_u16_words(self) -> List[int]:
        """Return interleaved [lo16, hi16, lo16, hi16, ...] ready for Host SPI burst write."""
        out: List[int] = []
        for w in self.assemble():
            out.append(w & 0xFFFF)
            out.append((w >> 16) & 0xFFFF)
        return out


# =============================================================================
# Plain-Text VLIW Assembly Frontend
# =============================================================================
_SLOT_KEYS = frozenset({"tx", "rx", "oe", "ss", "crc", "flow", "dly", "imm", "imm_hi"})
_ENUM_TABLES: Dict[str, Tuple[Dict[str, int], str, int]] = {
    "tx": (S.TX_OP, "TX_", 0xF),
    "rx": (S.RX_OP, "RX_", 0x7),
    "oe": (S.OE_OP, "OE_", 0x7),
    "ss": (S.SS_OP, "SS_", 0x7),
    "crc": (S.CRC_OP, "CRC_", 0x3),
    "flow": (S.FLOW_OP, "FLOW_", 0xF),
}
_CONST_RE = re.compile(r"^([A-Za-z_]\w*)\s*=\s*([+-]?(?:0[xXbBoO][0-9A-Fa-f_]+|\d+))$")
_LABEL_RE = re.compile(r"^([A-Za-z_]\w*):\s*(.*)$")
_BRACKET_DLY_RE = re.compile(r"^\[([^\]]+)\]$")
_LANE_RE = re.compile(r"^[lL]([0-3])$")
_WAIT_LANE_MODES = frozenset({
    S.WAIT_MODE["WM_PIN_0"],
    S.WAIT_MODE["WM_PIN_1"],
    S.WAIT_MODE["WM_EDGE_RISE"],
    S.WAIT_MODE["WM_EDGE_FALL"],
})


def _parse_int(
    tok: str,
    consts: Dict[str, int],
    lineno: int,
    lo: Optional[int] = None,
    hi: Optional[int] = None,
    name: str = "immediate",
) -> int:
    if tok in consts:
        val = int(consts[tok])
    else:
        try:
            val = int(tok, 0)
        except ValueError as exc:
            raise AsmError(f"line {lineno}: invalid {name} {tok!r}") from exc
    if lo is not None and val < lo:
        raise AsmError(f"line {lineno}: {name} {val} out of range [{lo}, {hi}]")
    if hi is not None and val > hi:
        raise AsmError(f"line {lineno}: {name} {val} out of range [{lo}, {hi}]")
    return val


def _parse_lane(tok: str, consts: Dict[str, int], lineno: int) -> int:
    m = _LANE_RE.match(tok)
    if m:
        return int(m.group(1))
    return _parse_int(tok, consts, lineno, 0, 3, "lane")


def _parse_pol(tok: str, consts: Dict[str, int], lineno: int) -> int:
    low = tok.lower()
    if low == "low":
        return 0
    if low == "high":
        return 1
    return _parse_int(tok, consts, lineno, 0, 1, "polarity")


def _parse_enum_or_int(
    tok: str,
    table: Dict[str, int],
    prefix: str,
    max_val: int,
    consts: Dict[str, int],
    lineno: int,
    name: str,
) -> int:
    if tok in consts:
        val = int(consts[tok])
        if not (0 <= val <= max_val):
            raise AsmError(f"line {lineno}: {name} {val} out of range [0, {max_val}]")
        return val
    try:
        return _resolve_enum(tok, table, prefix)
    except ValueError:
        pass
    try:
        val = int(tok, 0)
    except ValueError as exc:
        raise AsmError(
            f"line {lineno}: unknown {name} {tok!r} (expected one of {sorted(table.keys())})"
        ) from exc
    if not (0 <= val <= max_val):
        raise AsmError(f"line {lineno}: {name} {val} out of range [0, {max_val}]")
    return val


def _parse_target(
    tok: str,
    labels: Dict[str, int],
    consts: Dict[str, int],
    lineno: int,
) -> Union[int, str]:
    if tok in labels:
        return tok
    if tok in consts:
        val = int(consts[tok])
        if not (0 <= val < D.THREAD_CODE):
            raise AsmError(f"line {lineno}: jump target {val} out of range [0, {D.THREAD_CODE - 1}]")
        return val
    try:
        val = int(tok, 0)
    except ValueError as exc:
        raise AsmError(f"line {lineno}: undefined label {tok!r}") from exc
    if not (0 <= val < D.THREAD_CODE):
        raise AsmError(f"line {lineno}: jump target {val} out of range [0, {D.THREAD_CODE - 1}]")
    return val


def assemble(
    text: str,
    origin: int = 0,
    consts: Optional[Dict[str, int]] = None,
    strict_csr: bool = False,
) -> V02Program:
    """Assemble plain-text BRAAVOS v0.2 VLIW source into a `V02Program`.

    Parameters
    ----------
    text : str
        Multi-line VLIW assembly source (`;` or `#` comments, `label:` labels,
        optional `NAME = VALUE` integer constants).
    origin : int, optional
        Starting PC offset within a thread's 128-word code store (default 0).
    consts : dict[str, int], optional
        Predefined integer constants usable anywhere an integer is accepted.
    strict_csr : bool, optional
        If True, raise `AsmError` (instead of emitting a `UserWarning`) when any
        CSR constant/address targets the unmapped mirror range `0x8200..0x8FFF`
        outside BRAAVOS v0.4.1's strict `0x8000..0x81FF` CSR decode window.
    """
    if isinstance(origin, bool) or not isinstance(origin, int) or not (0 <= origin < D.THREAD_CODE):
        raise AsmError(f"origin {origin!r} out of range [0, {D.THREAD_CODE - 1}]")

    sym_consts: Dict[str, int] = dict(consts or {})
    for cname, cval in sym_consts.items():
        validate_csr_addr(cval, strict_csr=strict_csr, context=f"const {cname!r}")

    labels: Dict[str, int] = {}
    items: List[Tuple[int, int, str]] = []
    pc = origin

    # Pass 1: strip comments, collect constants, labels, and instruction lines
    for lineno, raw in enumerate(text.splitlines(), 1):
        line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
        if not line:
            continue

        # Constant definition (only when LHS is not a VLIW slot key)
        cm = _CONST_RE.match(line)
        if cm and cm.group(1).lower() not in _SLOT_KEYS:
            cval = int(cm.group(2), 0)
            validate_csr_addr(cval, strict_csr=strict_csr, context=f"line {lineno}: const {cm.group(1)!r}")
            sym_consts[cm.group(1)] = cval
            continue

        # One or more leading labels on the line
        while True:
            lm = _LABEL_RE.match(line)
            if not lm:
                break
            lbl = lm.group(1)
            if lbl in labels:
                raise AsmError(f"line {lineno}: duplicate label {lbl!r}")
            labels[lbl] = pc
            line = lm.group(2).strip()

        if not line:
            continue

        items.append((lineno, pc, line))
        pc += 1

    if not items:
        raise AsmError("empty program")
    if pc > D.THREAD_CODE:
        raise AsmError(
            f"program ends at word {pc}, exceeding {D.THREAD_CODE}-word thread store"
        )

    # Pass 2: parse each VLIW statement and emit via V02Asm
    asm = V02Asm(origin=origin, strict_csr=strict_csr)
    asm.labels = dict(labels)

    for lineno, _pc, line in items:
        toks = line.replace(",", " ").split()
        first = toks[0]
        if "=" in first or _BRACKET_DLY_RE.match(first):
            op = "insn"
            rest = toks
        else:
            op = first.lower()
            rest = toks[1:]

        pos_args: List[str] = []
        raw_slots: Dict[str, str] = {}
        host_arg: Optional[str] = None

        for tok in rest:
            bm = _BRACKET_DLY_RE.match(tok)
            if bm:
                if "dly" in raw_slots:
                    raise AsmError(f"line {lineno}: duplicate delay specification")
                raw_slots["dly"] = bm.group(1)
            elif "=" in tok:
                k, v = tok.split("=", 1)
                k = k.lower()
                if not v:
                    raise AsmError(f"line {lineno}: missing value for slot {k!r}")
                if k == "host" and op == "irq":
                    if host_arg is not None:
                        raise AsmError(f"line {lineno}: duplicate host= argument")
                    host_arg = v
                elif k in _SLOT_KEYS:
                    if k in raw_slots:
                        raise AsmError(f"line {lineno}: duplicate slot {k!r}")
                    raw_slots[k] = v
                else:
                    raise AsmError(f"line {lineno}: unknown slot {k!r}")
            else:
                pos_args.append(tok)

        # Parse common parallel VLIW slots (tx, rx, oe, ss, crc, dly)
        kw: Dict[str, Union[int, str]] = {}
        for slot_name in ("tx", "rx", "oe", "ss", "crc"):
            if slot_name in raw_slots:
                tbl, pfx, max_v = _ENUM_TABLES[slot_name]
                kw[slot_name] = _parse_enum_or_int(
                    raw_slots[slot_name], tbl, pfx, max_v, sym_consts, lineno, slot_name
                )
        if "dly" in raw_slots:
            kw["dly"] = _parse_int(raw_slots["dly"], sym_consts, lineno, 0, 7, "dly")

        # Validate flow/imm/imm_hi slot restrictions
        if op != "insn":
            for restricted in ("flow", "imm", "imm_hi"):
                if restricted in raw_slots:
                    raise AsmError(
                        f"line {lineno}: {restricted}= is only valid on 'insn' or slot-only lines"
                    )

        # Dispatch opcode
        if op == "insn":
            if pos_args:
                raise AsmError(f"line {lineno}: unexpected positional args {pos_args!r} for 'insn'")
            if "flow" in raw_slots:
                tbl, pfx, max_v = _ENUM_TABLES["flow"]
                kw["flow"] = _parse_enum_or_int(
                    raw_slots["flow"], tbl, pfx, max_v, sym_consts, lineno, "flow"
                )
            if "imm_hi" in raw_slots:
                kw["imm_hi"] = _parse_int(raw_slots["imm_hi"], sym_consts, lineno, 0, 7, "imm_hi")
            if "imm" in raw_slots:
                imm_tok = raw_slots["imm"]
                if imm_tok in labels:
                    kw["imm"] = imm_tok
                else:
                    max_imm = 0x7F if "imm_hi" in raw_slots else 0x3FF
                    kw["imm"] = _parse_int(imm_tok, sym_consts, lineno, 0, max_imm, "imm")
            asm.insn(**kw)

        elif op == "nop":
            if pos_args:
                raise AsmError(f"line {lineno}: 'nop' takes no positional arguments")
            asm.insn(**kw)

        elif op == "jmp":
            if len(pos_args) != 1:
                raise AsmError(f"line {lineno}: 'jmp' expects 1 argument (target)")
            asm.jmp(_parse_target(pos_args[0], labels, sym_consts, lineno), **kw)

        elif op == "jnz_x":
            if len(pos_args) != 1:
                raise AsmError(f"line {lineno}: 'jnz_x' expects 1 argument (target)")
            asm.jnz_x(_parse_target(pos_args[0], labels, sym_consts, lineno), **kw)

        elif op == "jnz_y":
            if len(pos_args) != 1:
                raise AsmError(f"line {lineno}: 'jnz_y' expects 1 argument (target)")
            asm.jnz_y(_parse_target(pos_args[0], labels, sym_consts, lineno), **kw)

        elif op == "jpin":
            if len(pos_args) != 3:
                raise AsmError(f"line {lineno}: 'jpin' expects 3 arguments (lane, pol, target)")
            lane = _parse_lane(pos_args[0], sym_consts, lineno)
            pol = _parse_pol(pos_args[1], sym_consts, lineno)
            tgt = _parse_target(pos_args[2], labels, sym_consts, lineno)
            asm.jpin(lane, pol, tgt, **kw)

        elif op == "jflag":
            if len(pos_args) != 2:
                raise AsmError(f"line {lineno}: 'jflag' expects 2 arguments (flag, target)")
            cond = _parse_enum_or_int(
                pos_args[0], S.JFLAG_COND, "JF_", 7, sym_consts, lineno, "jflag condition"
            )
            tgt = _parse_target(pos_args[1], labels, sym_consts, lineno)
            asm.jflag(cond, tgt, **kw)

        elif op == "rpt":
            if len(pos_args) not in (1, 2):
                raise AsmError(f"line {lineno}: 'rpt' expects 1 or 2 arguments (body_len [, count])")
            body_len = _parse_int(pos_args[0], sym_consts, lineno, 1, 8, "rpt body_len")
            count = (
                _parse_int(pos_args[1], sym_consts, lineno, 0, 127, "rpt count")
                if len(pos_args) == 2
                else 0
            )
            asm.rpt(body_len, count, **kw)

        elif op == "wait":
            if len(pos_args) not in (1, 2):
                raise AsmError(f"line {lineno}: 'wait' expects 1 or 2 arguments (cond [, arg])")
            mode = _parse_enum_or_int(
                pos_args[0], S.WAIT_MODE, "WM_", 7, sym_consts, lineno, "wait mode"
            )
            if len(pos_args) == 2:
                if mode in _WAIT_LANE_MODES:
                    arg = _parse_lane(pos_args[1], sym_consts, lineno)
                else:
                    arg = _parse_int(pos_args[1], sym_consts, lineno, 0, 127, "wait arg")
            else:
                arg = 0
            asm.wait(mode, arg, **kw)

        elif op == "set_x":
            if len(pos_args) != 1:
                raise AsmError(f"line {lineno}: 'set_x' expects 1 argument (imm)")
            val = _parse_int(pos_args[0], sym_consts, lineno, 0, 0x3FF, "set_x imm")
            asm.set_x(val, **kw)

        elif op == "set_y":
            if len(pos_args) != 1:
                raise AsmError(f"line {lineno}: 'set_y' expects 1 argument (imm)")
            val = _parse_int(pos_args[0], sym_consts, lineno, 0, 0x3FF, "set_y imm")
            asm.set_y(val, **kw)

        elif op == "irq":
            if host_arg is not None and pos_args:
                raise AsmError(f"line {lineno}: 'irq' cannot specify both positional arg and host=")
            if len(pos_args) > 1:
                raise AsmError(f"line {lineno}: 'irq' expects at most 1 argument (host=0|1)")
            if host_arg is not None:
                h = _parse_int(host_arg, sym_consts, lineno, 0, 1, "irq host")
            elif pos_args:
                h = _parse_int(pos_args[0], sym_consts, lineno, 0, 1, "irq host")
            else:
                h = 0
            asm.irq(h, **kw)

        elif op == "pull_wait":
            if pos_args:
                raise AsmError(f"line {lineno}: 'pull_wait' takes no positional arguments")
            asm.insn(flow="FLOW_PULL_WAIT", **kw)

        elif op == "halt":
            if pos_args:
                raise AsmError(f"line {lineno}: 'halt' takes no positional arguments")
            asm.halt(**kw)

        elif op in ("wait60", "wait_60"):
            if len(pos_args) != 1:
                raise AsmError(f"line {lineno}: '{op}' expects 1 argument (cycles)")
            cyc = _parse_int(pos_args[0], sym_consts, lineno, 0, 0x3FF, "wait60 cycles")
            asm.wait60(cyc, **kw)

        elif op == "wait_dpll":
            if len(pos_args) not in (1, 2):
                raise AsmError(f"line {lineno}: 'wait_dpll' expects 1 or 2 arguments (unit [, eof])")
            unit = _parse_int(pos_args[0], sym_consts, lineno, 0, 1, "wait_dpll unit")
            eof = _parse_int(pos_args[1], sym_consts, lineno, 0, 1, "wait_dpll eof") if len(pos_args) == 2 else 0
            asm.wait_dpll(unit, eof, **kw)

        elif op == "evt":
            if pos_args:
                raise AsmError(f"line {lineno}: 'evt' takes no positional arguments")
            asm.evt(**kw)

        elif op == "wait_evt":
            if pos_args:
                raise AsmError(f"line {lineno}: 'wait_evt' takes no positional arguments")
            asm.wait_evt(**kw)

        else:
            raise AsmError(f"line {lineno}: unknown opcode {op!r}")

    return V02Program(words=asm.assemble(), origin=origin, labels=dict(labels))

