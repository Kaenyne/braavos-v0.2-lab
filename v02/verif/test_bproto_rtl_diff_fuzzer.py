#!/usr/bin/env python3
"""End-to-End `.bproto` -> Live Frozen-RTL Differential Fuzzer for BRAAVOS v0.4.1.

Independently parses and interprets randomized `.bproto` protocol specifications
with ZERO code shared with `v02/compiler/*.py`, compiles every generated program
through `compile_protocol(...)` (both default baseline and `superopt=True`),
loads the resulting image over real Host SPI onto the unmodified frozen v0.4.1
Verilog RTL (`tt_um_lucasew0_braavos_v02` + behavioral IHP 512x16 SRAM macros)
via a precompiled `iverilog`/`vvp` harness, and asserts exact architectural
equivalence across:
  - Final & traced pin output levels (`uio_out & uio_oe`, `uo_out[5:0]`)
  - Pin output-enable masks (`uio_oe`)
  - Hardware open-drain safety (`od_viol == 0` on every cycle, `CSR_PIN_OD_MASK`)
  - Per-thread RX FIFO fill level and exact popped RX FIFO words
  - Per-thread TX FIFO remaining words / exact TX consumption
  - Per-thread `rx_cnt` / `tx_cnt` shift counters (`T_STATUS`)
  - Per-thread halted vs stalled-running state (`T_CTRL`)
  - Hardware CRC0 / CRC1 final accumulator values (`CRC*_VALUE`)
  - SPI-style clocked MOSI bitstream decoded from the live RTL pin trace

Also includes a 3/3 negative-control self-check injecting deliberate in-memory
compiler faults to prove the differential oracle catches real miscompilations.

Usage:
  pytest -q v02/verif/test_bproto_rtl_diff_fuzzer.py
  python3 v02/verif/test_bproto_rtl_diff_fuzzer.py          # full 540+ campaign + JSON report
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple, Union

import pytest

# Repository paths (always resolved relative to this file; zero hardcoded home paths)
_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"
RESULTS_JSON = _VERIF_DIR / "results" / "bproto_rtl_diff_fuzzer_v041.json"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402


# =============================================================================
# PART 1: INDEPENDENT ZERO-SHARED-CODE `.bproto` PARSER & SEMANTIC INTERPRETER
#         (Uses Python stdlib only; ZERO imports from v02/compiler/*.py!)
# =============================================================================
@dataclass(frozen=True)
class _RefTok:
    kind: str
    val: str


_REF_SINGLE_CHAR = {
    "{": "LBRACE",
    "}": "RBRACE",
    "(": "LPAREN",
    ")": "RPAREN",
    "[": "LBRACK",
    "]": "RBRACK",
    ";": "SEMI",
    ":": "COLON",
    ",": "COMMA",
    "=": "EQ",
    "!": "BANG",
    "~": "TILDE",
    ".": "DOT",
    "/": "SLASH",
    "%": "PERCENT",
}

_REF_CRC_PRESETS: Dict[str, Tuple[int, int, int, bool]] = {
    "ieee802_3": (32, 0xEDB88320, 0xFFFFFFFF, True),
    "crc32": (32, 0xEDB88320, 0xFFFFFFFF, True),
    "crc16_usb": (16, 0xA001, 0xFFFF, True),
    "crc15_can": (15, 0x4599, 0x0000, False),
}


def _ref_tokenize(src: str) -> List[_RefTok]:
    out: List[_RefTok] = []
    i = 0
    n = len(src)
    while i < n:
        ch = src[i]
        if ch in " \t\r\n":
            i += 1
            continue
        if ch == "#" or (ch == "/" and i + 1 < n and src[i + 1] == "/"):
            while i < n and src[i] != "\n":
                i += 1
            continue
        if ch == "/" and i + 1 < n and src[i + 1] == "*":
            i += 2
            while i + 1 < n and not (src[i] == "*" and src[i + 1] == "/"):
                i += 1
            i += 2
            continue
        if ch == "=" and i + 1 < n and src[i + 1] == "=":
            out.append(_RefTok("EQEQ", "=="))
            i += 2
            continue
        if ch == "-" and i + 1 < n and src[i + 1] == ">":
            out.append(_RefTok("ARROW", "->"))
            i += 2
            continue
        if ch in _REF_SINGLE_CHAR:
            out.append(_RefTok(_REF_SINGLE_CHAR[ch], ch))
            i += 1
            continue
        if ch.isdigit():
            s = i
            if ch == "0" and i + 1 < n and src[i + 1] in "xXbBoO":
                i += 2
                while i < n and (src[i].isalnum() or src[i] == "_"):
                    i += 1
                out.append(_RefTok("INT", src[s:i]))
            else:
                is_f = False
                while i < n and (src[i].isdigit() or src[i] == "_"):
                    i += 1
                if i < n and src[i] == "." and i + 1 < n and src[i + 1].isdigit():
                    is_f = True
                    i += 1
                    while i < n and (src[i].isdigit() or src[i] == "_"):
                        i += 1
                out.append(_RefTok("FLOAT" if is_f else "INT", src[s:i]))
            continue
        if ch.isalpha() or ch == "_":
            s = i
            while i < n and (src[i].isalnum() or src[i] == "_"):
                i += 1
            out.append(_RefTok("IDENT", src[s:i]))
            continue
        raise ValueError(f"RefLexer: unexpected char {ch!r} at {i}")
    out.append(_RefTok("EOF", ""))
    return out


@dataclass
class _RefPin:
    name: str
    bank: str
    index: int
    mode: str
    init: Optional[Union[int, str]] = None


@dataclass
class _RefCrc:
    name: str
    width: int
    poly: int
    init: int
    reflect: bool
    tap_dir: str
    tap_thread: str


@dataclass
class _RefCond:
    kind: str
    arg: Optional[str] = None
    negated: bool = False


@dataclass
class _RefStmt:
    kind: str
    args: Dict[str, Any] = field(default_factory=dict)


@dataclass
class _RefThread:
    name: str
    mode: str = "txrx"
    tx_bits: int = 8
    rx_bits: int = 8
    order: str = "msb"
    autopull: bool = False
    autopush: bool = False
    body: List[_RefStmt] = field(default_factory=list)


@dataclass
class _RefProto:
    name: str
    wheel: Optional[List[int]] = None
    pins: Dict[str, _RefPin] = field(default_factory=dict)
    crcs: List[_RefCrc] = field(default_factory=list)
    threads: List[_RefThread] = field(default_factory=list)


class _RefParser:
    """Minimal standalone `.bproto` recursive-descent parser for semantic reference."""

    def __init__(self, src: str) -> None:
        self.toks = _ref_tokenize(src)
        self.pos = 0

    def cur(self) -> _RefTok:
        return self.toks[self.pos]

    def peek(self, off: int = 1) -> _RefTok:
        return self.toks[min(self.pos + off, len(self.toks) - 1)]

    def adv(self) -> _RefTok:
        t = self.toks[self.pos]
        if t.kind != "EOF":
            self.pos += 1
        return t

    def exp(self, kind: str, val: Optional[str] = None) -> _RefTok:
        t = self.cur()
        if t.kind != kind or (val is not None and t.val != val):
            raise ValueError(f"RefParser: expected {val or kind}, got {t.val or t.kind!r}")
        return self.adv()

    def match(self, kind: str, val: Optional[str] = None) -> bool:
        t = self.cur()
        if t.kind == kind and (val is None or t.val == val):
            self.adv()
            return True
        return False

    def parse_int(self) -> int:
        return int(self.exp("INT").val.replace("_", ""), 0)

    def skip_quantity(self) -> None:
        if self.cur().kind == "IDENT" and self.cur().val in ("bitrate", "bit_time"):
            self.adv()
            return
        if self.cur().kind in ("INT", "FLOAT"):
            self.adv()
        else:
            raise ValueError(f"RefParser: expected quantity, got {self.cur()}")
        if self.cur().kind == "IDENT":
            self.adv()

    def parse_protocol(self) -> _RefProto:
        self.exp("IDENT", "protocol")
        name = self.exp("IDENT").val
        proto = _RefProto(name=name)
        self.exp("LBRACE")
        while self.cur().kind != "RBRACE":
            kw = self.cur().val
            if kw in ("clock", "bitrate", "bit_time"):
                self.adv()
                self.skip_quantity()
                self.exp("SEMI")
            elif kw == "wheel":
                self.adv()
                self.match("EQ")
                self.exp("LBRACK")
                w: List[int] = []
                while self.cur().kind != "RBRACK":
                    w.append(self.parse_int())
                    self.match("COMMA")
                self.exp("RBRACK")
                self.exp("SEMI")
                proto.wheel = w
            elif kw == "pins":
                self.adv()
                self.exp("LBRACE")
                while self.cur().kind != "RBRACE":
                    pname = self.exp("IDENT").val
                    self.exp("COLON")
                    bank = self.exp("IDENT").val
                    self.exp("LBRACK")
                    idx = self.parse_int()
                    self.exp("RBRACK")
                    mode = self.exp("IDENT").val
                    init_v: Optional[Union[int, str]] = None
                    while self.cur().kind != "SEMI":
                        opt = self.exp("IDENT").val
                        if opt == "init":
                            self.exp("EQ")
                            if self.cur().kind == "INT":
                                init_v = self.parse_int()
                            else:
                                sv = self.exp("IDENT").val.lower()
                                init_v = "hiz" if sv in ("hiz", "z") else (1 if sv == "high" else 0)
                        else:
                            raise ValueError(f"RefParser: unknown pin opt {opt!r}")
                    self.exp("SEMI")
                    proto.pins[pname] = _RefPin(pname, bank, idx, mode, init_v)
                self.exp("RBRACE")
            elif kw == "crc":
                proto.crcs.append(self._parse_crc())
            elif kw == "thread":
                proto.threads.append(self._parse_thread())
            else:
                raise ValueError(f"RefParser: unsupported top-level {kw!r}")
        self.exp("RBRACE")
        return proto

    def _parse_crc(self) -> _RefCrc:
        self.exp("IDENT", "crc")
        name = self.exp("IDENT").val
        if self.match("EQ"):
            preset = self.exp("IDENT").val.lower()
            w, poly, init, refl = _REF_CRC_PRESETS[preset]
            self.exp("IDENT", "on")
            tdir = self.exp("IDENT").val
            self.exp("LPAREN")
            tthr = self.exp("IDENT").val
            self.exp("RPAREN")
            self.exp("SEMI")
            return _RefCrc(name, w, poly, init, refl, tdir, tthr)
        self.exp("LBRACE")
        w, poly, init, refl, tdir, tthr = 16, 0x1021, 0, False, "tx", ""
        while self.cur().kind != "RBRACE":
            k = self.exp("IDENT").val
            if k == "width":
                self.exp("EQ")
                w = self.parse_int()
            elif k == "poly":
                self.exp("EQ")
                poly = self.parse_int()
            elif k == "init":
                self.exp("EQ")
                init = self.parse_int()
            elif k == "reflect":
                if self.match("EQ"):
                    if self.cur().kind == "INT":
                        refl = bool(self.parse_int())
                    else:
                        refl = self.exp("IDENT").val.lower() == "true"
                else:
                    refl = True
            elif k == "tap":
                self.exp("EQ")
                tdir = self.exp("IDENT").val
                self.exp("LPAREN")
                tthr = self.exp("IDENT").val
                self.exp("RPAREN")
            else:
                raise ValueError(f"RefParser: unknown crc field {k!r}")
            self.exp("SEMI")
        self.exp("RBRACE")
        return _RefCrc(name, w, poly, init, refl, tdir, tthr)

    def _parse_thread(self) -> _RefThread:
        self.exp("IDENT", "thread")
        name = self.exp("IDENT").val
        th = _RefThread(name=name)
        while self.match("LBRACK"):
            while self.cur().kind != "RBRACK":
                k = self.exp("IDENT").val
                if k == "mode":
                    self.exp("EQ")
                    th.mode = self.exp("IDENT").val
                elif k == "bits":
                    self.exp("EQ")
                    b = self.parse_int()
                    th.tx_bits = b
                    th.rx_bits = b
                elif k == "tx_bits":
                    self.exp("EQ")
                    th.tx_bits = self.parse_int()
                elif k == "rx_bits":
                    self.exp("EQ")
                    th.rx_bits = self.parse_int()
                elif k == "order":
                    self.exp("EQ")
                    th.order = self.exp("IDENT").val
                elif k == "autopull":
                    if self.match("EQ"):
                        th.autopull = self.exp("IDENT").val.lower() == "true"
                    else:
                        th.autopull = True
                elif k == "autopush":
                    if self.match("EQ"):
                        th.autopush = self.exp("IDENT").val.lower() == "true"
                    else:
                        th.autopush = True
                elif k in ("div", "oversample", "max_gap", "d_max"):
                    self.exp("EQ")
                    self.parse_int()
                elif k == "step_rate":
                    self.exp("EQ")
                    self.skip_quantity()
                elif k in ("min_share", "share"):
                    self.exp("EQ")
                    self.adv()
                    if self.match("SLASH"):
                        self.adv()
                    self.match("PERCENT")
                else:
                    raise ValueError(f"RefParser: unknown thread attr {k!r}")
                self.match("COMMA")
            self.exp("RBRACK")
        th.body = self._parse_block()
        return th

    def _parse_block(self) -> List[_RefStmt]:
        self.exp("LBRACE")
        out: List[_RefStmt] = []
        while self.cur().kind != "RBRACE":
            out.append(self._parse_stmt())
        self.exp("RBRACE")
        return out

    def _parse_pin_list(self) -> List[str]:
        pins = [self.exp("IDENT").val]
        while self.match("COMMA"):
            pins.append(self.exp("IDENT").val)
        return pins

    def _parse_cond(self) -> _RefCond:
        neg = self.match("BANG") or self.match("TILDE")
        k = self.exp("IDENT").val
        if k in ("tx_empty", "tx_not_empty", "tsr_has"):
            return _RefCond(k, None, neg)
        if k in ("pin_high", "pin_low"):
            return _RefCond(k, self.exp("IDENT").val, neg)
        if k in ("dec_nz", "dec_jz"):
            if self.match("LPAREN"):
                c = self.exp("IDENT").val
                self.exp("RPAREN")
            else:
                c = self.exp("IDENT").val
            return _RefCond(k, c, neg)
        if self.match("EQEQ") or self.match("EQ"):
            v = self.parse_int()
            return _RefCond("pin_high" if v == 1 else "pin_low", k, neg)
        raise ValueError(f"RefParser: unsupported cond {k!r}")

    def _parse_stmt(self) -> _RefStmt:
        kw = self.cur().val
        if kw == "drive":
            self.adv()
            p = self.exp("IDENT").val
            self.exp("EQ")
            v = self.parse_int()
            self.exp("SEMI")
            return _RefStmt("drive", {"pin": p, "val": v})
        if kw == "toggle":
            self.adv()
            p = self.exp("IDENT").val
            self.exp("SEMI")
            return _RefStmt("toggle", {"pin": p})
        if kw == "release":
            self.adv()
            p = self.exp("IDENT").val
            self.exp("SEMI")
            return _RefStmt("release", {"pin": p})
        if kw == "enable_oe":
            self.adv()
            ps = self._parse_pin_list()
            self.exp("SEMI")
            return _RefStmt("enable_oe", {"pins": ps})
        if kw == "tristate":
            self.adv()
            ps = self._parse_pin_list()
            self.exp("SEMI")
            return _RefStmt("tristate", {"pins": ps})
        if kw == "pulse":
            self.adv()
            p = self.exp("IDENT").val
            self.exp("EQ")
            v = self.parse_int()
            self.exp("IDENT", "for")
            self.skip_quantity()
            self.exp("SEMI")
            return _RefStmt("pulse", {"pin": p, "val": v})
        if kw == "delay":
            self.adv()
            self.skip_quantity()
            self.exp("SEMI")
            return _RefStmt("delay", {})
        if kw == "shift_out":
            self.adv()
            p = self.exp("IDENT").val
            inv = peek = crc = False
            while self.cur().kind != "SEMI":
                m = self.exp("IDENT").val
                if m == "inv":
                    inv = True
                elif m == "peek":
                    peek = True
                elif m == "crc":
                    crc = True
                elif m == "for":
                    self.skip_quantity()
                else:
                    raise ValueError(f"RefParser: unknown shift_out mod {m!r}")
            self.exp("SEMI")
            return _RefStmt("shift_out", {"pin": p, "inv": inv, "peek": peek, "crc": crc})
        if kw == "shift_in":
            self.adv()
            p = self.exp("IDENT").val
            inv = crc = False
            while self.cur().kind != "SEMI":
                m = self.exp("IDENT").val
                if m == "inv":
                    inv = True
                elif m == "crc":
                    crc = True
                else:
                    raise ValueError(f"RefParser: unknown shift_in mod {m!r}")
            self.exp("SEMI")
            return _RefStmt("shift_in", {"pin": p, "inv": inv, "crc": crc})
        if kw == "rx_clear":
            self.adv()
            self.exp("SEMI")
            return _RefStmt("rx_clear", {})
        if kw in ("pull", "pull_wait"):
            self.adv()
            self.exp("SEMI")
            return _RefStmt(kw, {})
        if kw == "push":
            self.adv()
            self.exp("SEMI")
            return _RefStmt("push", {})
        if kw == "crc_init":
            self.adv()
            self.exp("SEMI")
            return _RefStmt("crc_init", {})
        if kw in ("halt", "break", "restart"):
            self.adv()
            self.exp("SEMI")
            return _RefStmt(kw, {})
        if kw == "wait_tx":
            self.adv()
            self.exp("SEMI")
            return _RefStmt("wait_tx", {})
        if kw in ("wait_high", "wait_low", "wait_rise", "wait_fall"):
            self.adv()
            p = self.exp("IDENT").val
            self.exp("SEMI")
            return _RefStmt(kw, {"pin": p})
        if kw == "counter":
            self.adv()
            cname = self.exp("IDENT").val
            if self.match("LBRACK"):
                self.exp("IDENT")
                self.exp("RBRACK")
            init_v: Optional[int] = None
            if self.match("EQ"):
                init_v = self.parse_int()
            self.exp("SEMI")
            return _RefStmt("counter", {"name": cname, "init": init_v})
        if kw == "set":
            self.adv()
            cname = self.exp("IDENT").val
            self.exp("EQ")
            v = self.parse_int()
            self.exp("SEMI")
            return _RefStmt("set_counter", {"name": cname, "val": v})
        if kw == "repeat":
            self.adv()
            cnt: Union[int, str] = self.adv().val if self.cur().kind == "IDENT" else self.parse_int()
            body = self._parse_block()
            return _RefStmt("repeat", {"count": cnt, "body": body})
        if kw == "loop":
            self.adv()
            return _RefStmt("loop", {"body": self._parse_block()})
        if kw == "do":
            self.adv()
            body = self._parse_block()
            self.exp("IDENT", "while")
            cond = self._parse_cond()
            self.exp("SEMI")
            return _RefStmt("do_while", {"body": body, "cond": cond})
        if kw == "while":
            self.adv()
            cond = self._parse_cond()
            body = self._parse_block()
            return _RefStmt("while", {"cond": cond, "body": body})
        if kw == "if":
            self.adv()
            cond = self._parse_cond()
            tb = self._parse_block()
            eb: List[_RefStmt] = []
            if self.cur().kind == "IDENT" and self.cur().val == "else":
                self.adv()
                if self.cur().kind == "IDENT" and self.cur().val == "if":
                    eb = [self._parse_stmt()]
                else:
                    eb = self._parse_block()
            return _RefStmt("if", {"cond": cond, "then": tb, "else": eb})
        if kw == "at_rate":
            self.adv()
            self.skip_quantity()
            return _RefStmt("at_rate", {"body": self._parse_block()})
        if self.peek().kind == "EQ":
            cname = self.exp("IDENT").val
            self.exp("EQ")
            v = self.parse_int()
            self.exp("SEMI")
            return _RefStmt("set_counter", {"name": cname, "val": v})
        raise ValueError(f"RefParser: unknown stmt {kw!r}")


def _ref_crc_step(crc: int, width: int, poly: int, reflect: bool, bit: int) -> int:
    """Bit-exact independent CRC-1..32 step function."""
    mask = 0xFFFFFFFF if width == 32 else ((1 << width) - 1)
    if reflect:
        fb = (crc & 1) ^ (bit & 1)
        return ((crc >> 1) ^ (poly if fb else 0)) & mask
    fb = ((crc >> (width - 1)) & 1) ^ (bit & 1)
    return (((crc << 1) ^ (poly if fb else 0))) & mask


def _ref_collect_driven_pins(stmts: Sequence[_RefStmt], out: Set[str]) -> None:
    for s in stmts:
        if s.kind in ("drive", "toggle", "release", "pulse", "shift_out"):
            out.add(s.args["pin"])
        elif s.kind in ("enable_oe", "tristate"):
            out.update(s.args["pins"])
        elif s.kind in ("repeat", "loop", "do_while", "while", "at_rate"):
            _ref_collect_driven_pins(s.args["body"], out)
        elif s.kind == "if":
            _ref_collect_driven_pins(s.args["then"], out)
            _ref_collect_driven_pins(s.args["else"], out)


@dataclass
class RefThreadOutcome:
    tid: int
    name: str
    halted: bool
    stalled: bool
    stall_reason: Optional[str]
    rx_words: List[int]
    rx_fill: int
    tx_remaining: int
    tx_consumed: int
    rx_cnt: int
    tx_cnt: int
    rx_dropped: bool


@dataclass
class RefOutcome:
    uio_oe_mask: int
    uio_driven_high_mask: int
    uo_out_mask: int
    pin_od_mask: int
    threads: Dict[int, RefThreadOutcome]
    crc_values: Dict[int, int]
    spi_tx_bits: Dict[Tuple[int, int], List[int]]  # (mosi_uio_idx, sclk_uio_idx) -> bits on sclk rise


class _ExecHalt(Exception):
    pass


class _ExecStall(Exception):
    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


class _ExecBreak(Exception):
    pass


class _ExecRestart(Exception):
    pass


def interpret_bproto(
    source: str,
    *,
    tx_prefill: Optional[Dict[int, Sequence[int]]] = None,
    ext_ui: int = 0,
    ext_uio_oe: int = 0,
    ext_uio_val: int = 0,
    ext_uio_low: int = 0,
    edge_events: Optional[Sequence[Tuple[str, int, str, int]]] = None,
    spi_watch_pairs: Sequence[Tuple[int, int]] = (),
) -> RefOutcome:
    """Directly interpret `.bproto` source semantics with ZERO shared compiler code.

    `edge_events`: optional list of `(bank, pin_idx, edge_kind, new_level)` where
    `edge_kind` is `"rise"` or `"fall"`, describing external pin transitions that
    arrive during execution (used to unblock `wait_high`/`wait_low`/`wait_rise`/`wait_fall`).
    """
    proto = _RefParser(source).parse_protocol()
    tx_map = {tid: list(ws) for tid, ws in (tx_prefill or {}).items()}
    thread_name_to_tid = {th.name: idx for idx, th in enumerate(proto.threads)}

    # Hardware open-drain mask across all declared uio[0..7] open_drain pins
    hw_od_mask = 0
    for p in proto.pins.values():
        if p.bank == "uio" and p.mode == "open_drain" and 0 <= p.index <= 7:
            hw_od_mask |= 1 << p.index

    # CRC units (up to 2)
    crc_units: List[Dict[str, Any]] = []
    for idx, cd in enumerate(proto.crcs):
        mask = 0xFFFFFFFF if cd.width == 32 else ((1 << cd.width) - 1)
        crc_units.append(
            {
                "idx": idx,
                "width": cd.width,
                "poly": cd.poly,
                "init": cd.init & mask,
                "mask": mask,
                "reflect": cd.reflect,
                "tap_dir": cd.tap_dir,
                "tap_tid": thread_name_to_tid[cd.tap_thread],
                "val": cd.init & mask,
            }
        )

    # Track per-pin architectural (out, oe, is_od, driven_by_any_thread)
    pin_out: Dict[str, int] = {}
    pin_oe: Dict[str, int] = {}
    pin_is_od: Dict[str, bool] = {}
    driven_by_tid: Dict[int, Set[str]] = {}
    all_driven: Set[str] = set()

    for tid, th in enumerate(proto.threads):
        dset: Set[str] = set()
        _ref_collect_driven_pins(th.body, dset)
        driven_by_tid[tid] = dset
        all_driven.update(dset)

    for pname in all_driven:
        p = proto.pins[pname]
        if p.mode == "open_drain":
            pin_is_od[pname] = True
            pin_oe[pname] = 1
            pin_out[pname] = 1 if p.init in (None, "hiz") else (int(p.init) & 1)
        else:
            pin_is_od[pname] = False
            if p.init == "hiz" or (p.init is None and p.mode == "bidir"):
                pin_out[pname] = 0
                pin_oe[pname] = 0
            else:
                pin_out[pname] = 0 if p.init is None else (int(p.init) & 1)
                pin_oe[pname] = 1

    # Map uio index -> pin name (if driven)
    uio_idx_to_pin: Dict[int, str] = {}
    uo_idx_to_pin: Dict[int, str] = {}
    for pname in all_driven:
        p = proto.pins[pname]
        if p.bank == "uio":
            uio_idx_to_pin[p.index] = pname
        elif p.bank == "uo":
            uo_idx_to_pin[p.index] = pname

    # Track external pin levels and available mid-run transitions
    cur_ext_ui = ext_ui & 0x1F
    cur_ext_uio_oe = ext_uio_oe & 0xFF
    cur_ext_uio_val = ext_uio_val & 0xFF
    cur_ext_uio_low = ext_uio_low & 0xFF
    pending_edges: List[Tuple[str, int, str, int]] = list(edge_events or ())

    def phys_uio_bit(idx: int) -> Tuple[int, int]:
        """Return (phys_out, phys_oe) for uio[idx]."""
        pname = uio_idx_to_pin.get(idx)
        if pname is None:
            return 0, 0
        o = pin_out[pname] & 1
        e = pin_oe[pname] & 1
        if pin_is_od[pname] or ((hw_od_mask >> idx) & 1):
            return 0, (e & (1 ^ o))
        return o, e

    def read_pin_level(pname: str) -> int:
        p = proto.pins[pname]
        if p.bank == "ui":
            return (cur_ext_ui >> p.index) & 1
        if p.bank == "uo":
            if pname in all_driven:
                return pin_out[pname] if pin_oe[pname] else 1
            return 0
        # uio wired-AND with external driver (matches testbench bus model)
        po, pe = phys_uio_bit(p.index)
        chip_drv = (pe & po) | (1 ^ pe)
        e_oe = (cur_ext_uio_oe >> p.index) & 1
        e_val = (cur_ext_uio_val >> p.index) & 1
        e_low = (cur_ext_uio_low >> p.index) & 1
        ext_drv = (e_oe & e_val) | ((1 ^ e_oe) & (1 ^ e_low))
        return chip_drv & ext_drv

    def apply_matching_edge(bank: str, idx: int, want_kind: Optional[str] = None, want_lvl: Optional[int] = None) -> bool:
        nonlocal cur_ext_ui, cur_ext_uio_val
        for k, (eb, ei, ek, elvl) in enumerate(pending_edges):
            if eb != bank or ei != idx:
                continue
            if want_kind is not None and ek != want_kind:
                continue
            if want_lvl is not None and elvl != want_lvl:
                continue
            # Consume edge and update external pin level
            if bank == "ui":
                if elvl:
                    cur_ext_ui |= 1 << idx
                else:
                    cur_ext_ui &= ~(1 << idx)
            elif bank == "uio":
                if elvl:
                    cur_ext_uio_val |= 1 << idx
                else:
                    cur_ext_uio_val &= ~(1 << idx)
            pending_edges.pop(k)
            return True
        return False

    spi_bits: Dict[Tuple[int, int], List[int]] = {pair: [] for pair in spi_watch_pairs}
    prev_sclk_lvl: Dict[Tuple[int, int], int] = {}
    for pair in spi_watch_pairs:
        _, sclk_idx = pair
        po, pe = phys_uio_bit(sclk_idx)
        prev_sclk_lvl[pair] = po & pe

    def check_spi_edges() -> None:
        for pair in spi_watch_pairs:
            mosi_idx, sclk_idx = pair
            po_c, pe_c = phys_uio_bit(sclk_idx)
            cur_c = po_c & pe_c
            if cur_c == 1 and prev_sclk_lvl[pair] == 0:
                po_d, pe_d = phys_uio_bit(mosi_idx)
                spi_bits[pair].append(po_d & pe_d)
            prev_sclk_lvl[pair] = cur_c

    thread_outcomes: Dict[int, RefThreadOutcome] = {}

    for tid, th in enumerate(proto.threads):
        init_tx = list(tx_map.get(tid, ()))
        tx_fifo = list(init_tx)
        rx_fifo: List[int] = []
        rx_dropped = False
        tsr = 0
        tx_cnt = 0
        rsr = 0
        rx_cnt = 0
        counters: Dict[str, int] = {}
        lsb = th.order == "lsb"
        step_budget = 5000

        def eval_cond(c: _RefCond) -> bool:
            if c.kind == "tx_empty":
                res = len(tx_fifo) == 0
            elif c.kind == "tx_not_empty":
                res = len(tx_fifo) > 0
            elif c.kind == "tsr_has":
                res = tx_cnt != 0
            elif c.kind == "pin_high":
                assert c.arg is not None
                res = read_pin_level(c.arg) == 1
            elif c.kind == "pin_low":
                assert c.arg is not None
                res = read_pin_level(c.arg) == 0
            elif c.kind in ("dec_nz", "dec_jz"):
                assert c.arg is not None
                cur_v = counters.get(c.arg, 0)
                if cur_v != 0:
                    counters[c.arg] = cur_v - 1
                    res = (c.kind == "dec_nz")
                else:
                    res = (c.kind == "dec_jz")
            else:
                raise ValueError(f"RefInterp: unsupported cond {c.kind!r}")
            return (not res) if c.negated else res

        def exec_stmts(stmts: Sequence[_RefStmt]) -> None:
            nonlocal tsr, tx_cnt, rsr, rx_cnt, rx_dropped, step_budget
            for s in stmts:
                step_budget -= 1
                if step_budget <= 0:
                    raise _ExecStall("step_budget")
                k = s.kind
                if k == "drive":
                    pin_out[s.args["pin"]] = s.args["val"] & 1
                    check_spi_edges()
                elif k == "toggle":
                    pin_out[s.args["pin"]] ^= 1
                    check_spi_edges()
                elif k == "release":
                    pn = s.args["pin"]
                    if proto.pins[pn].mode == "open_drain":
                        pin_out[pn] = 1
                    else:
                        pin_oe[pn] = 0
                    check_spi_edges()
                elif k == "enable_oe":
                    for pn in s.args["pins"]:
                        pin_oe[pn] = 1
                    check_spi_edges()
                elif k == "tristate":
                    for pn in s.args["pins"]:
                        pin_oe[pn] = 0
                    check_spi_edges()
                elif k == "pulse":
                    pin_out[s.args["pin"]] = s.args["val"] & 1
                    check_spi_edges()
                elif k == "delay":
                    pass
                elif k == "pull":
                    if tx_fifo:
                        tsr = tx_fifo.pop(0) & 0xFFFF
                        tx_cnt = th.tx_bits
                elif k == "pull_wait":
                    if not tx_fifo:
                        raise _ExecStall("pull_wait")
                    tsr = tx_fifo.pop(0) & 0xFFFF
                    tx_cnt = th.tx_bits
                elif k == "wait_tx":
                    if not tx_fifo:
                        raise _ExecStall("wait_tx")
                elif k in ("wait_high", "wait_low"):
                    pn = s.args["pin"]
                    p = proto.pins[pn]
                    want = 1 if k == "wait_high" else 0
                    if read_pin_level(pn) != want:
                        if not apply_matching_edge(p.bank, p.index, want_lvl=want):
                            raise _ExecStall(f"{k}:{pn}")
                elif k in ("wait_rise", "wait_fall"):
                    pn = s.args["pin"]
                    p = proto.pins[pn]
                    ekind = "rise" if k == "wait_rise" else "fall"
                    if not apply_matching_edge(p.bank, p.index, want_kind=ekind):
                        raise _ExecStall(f"{k}:{pn}")
                elif k == "shift_out":
                    pn = s.args["pin"]
                    raw_bit = (tsr & 1) if lsb else ((tsr >> (th.tx_bits - 1)) & 1)
                    pin_out[pn] = raw_bit ^ (1 if s.args["inv"] else 0)
                    if s.args["crc"]:
                        for cu in crc_units:
                            if cu["tap_dir"] == "tx" and cu["tap_tid"] == tid:
                                cu["val"] = _ref_crc_step(cu["val"], cu["width"], cu["poly"], cu["reflect"], raw_bit)
                    if not s.args["peek"]:
                        txc_dec = tx_cnt - 1 if tx_cnt > 0 else 0
                        if txc_dec == 0 and th.autopull and tx_fifo:
                            tsr = tx_fifo.pop(0) & 0xFFFF
                            tx_cnt = th.tx_bits
                        else:
                            tsr = (tsr >> 1) if lsb else ((tsr << 1) & 0xFFFF)
                            tx_cnt = txc_dec
                    check_spi_edges()
                elif k == "shift_in":
                    pn = s.args["pin"]
                    samp = read_pin_level(pn) ^ (1 if s.args["inv"] else 0)
                    if s.args["crc"]:
                        for cu in crc_units:
                            if cu["tap_dir"] == "rx" and cu["tap_tid"] == tid:
                                cu["val"] = _ref_crc_step(cu["val"], cu["width"], cu["poly"], cu["reflect"], samp)
                    if lsb:
                        m = 1 << (th.rx_bits - 1)
                        rsr = ((rsr >> 1) & ~m) | (m if samp else 0)
                    else:
                        rsr = ((rsr << 1) & 0xFFFF) | samp
                    rx_cnt += 1
                    if rx_cnt >= th.rx_bits and th.autopush:
                        if len(rx_fifo) < 4:
                            rx_fifo.append(rsr & 0xFFFF)
                        else:
                            rx_dropped = True
                        rsr = 0
                        rx_cnt = 0
                elif k == "rx_clear":
                    rsr = 0
                    rx_cnt = 0
                elif k == "push":
                    if len(rx_fifo) < 4:
                        rx_fifo.append(rsr & 0xFFFF)
                    else:
                        rx_dropped = True
                    rsr = 0
                    rx_cnt = 0
                elif k == "crc_init":
                    for cu in crc_units:
                        if cu["tap_tid"] == tid:
                            cu["val"] = cu["init"]
                elif k == "counter":
                    if s.args["init"] is not None:
                        counters[s.args["name"]] = s.args["init"] & 0x3FF
                    else:
                        counters.setdefault(s.args["name"], 0)
                elif k == "set_counter":
                    counters[s.args["name"]] = s.args["val"] & 0x3FF
                elif k == "repeat":
                    raw_cnt = s.args["count"]
                    iters = max(1, counters.get(raw_cnt, 1) & 0x7F) if isinstance(raw_cnt, str) else int(raw_cnt)
                    try:
                        for _ in range(iters):
                            exec_stmts(s.args["body"])
                    except _ExecBreak:
                        pass
                elif k == "loop":
                    try:
                        while True:
                            exec_stmts(s.args["body"])
                    except _ExecBreak:
                        pass
                elif k == "do_while":
                    try:
                        while True:
                            exec_stmts(s.args["body"])
                            if not eval_cond(s.args["cond"]):
                                break
                    except _ExecBreak:
                        pass
                elif k == "while":
                    try:
                        while eval_cond(s.args["cond"]):
                            exec_stmts(s.args["body"])
                    except _ExecBreak:
                        pass
                elif k == "if":
                    if eval_cond(s.args["cond"]):
                        exec_stmts(s.args["then"])
                    elif s.args["else"]:
                        exec_stmts(s.args["else"])
                elif k == "at_rate":
                    exec_stmts(s.args["body"])
                elif k == "break":
                    raise _ExecBreak()
                elif k == "halt":
                    raise _ExecHalt()
                elif k == "restart":
                    raise _ExecRestart()
                else:
                    raise ValueError(f"RefInterp: unhandled stmt {k!r}")

        halted = False
        stalled = False
        stall_reason: Optional[str] = None
        restarts = 0
        while True:
            try:
                exec_stmts(th.body)
                # Implicit fall-through loops/halts depending on body; fuzzer always ends with halt or wait
                break
            except _ExecHalt:
                halted = True
                break
            except _ExecStall as st:
                stalled = True
                stall_reason = st.reason
                break
            except _ExecRestart:
                restarts += 1
                if restarts > 16:
                    stalled = True
                    stall_reason = "restart_loop"
                    break

        thread_outcomes[tid] = RefThreadOutcome(
            tid=tid,
            name=th.name,
            halted=halted,
            stalled=stalled,
            stall_reason=stall_reason,
            rx_words=rx_fifo,
            rx_fill=len(rx_fifo),
            tx_remaining=len(tx_fifo),
            tx_consumed=len(init_tx) - len(tx_fifo),
            rx_cnt=rx_cnt & 0x1F,
            tx_cnt=tx_cnt & 0x1F,
            rx_dropped=rx_dropped,
        )

    uio_oe_mask = 0
    uio_high_mask = 0
    for idx in range(8):
        po, pe = phys_uio_bit(idx)
        if pe:
            uio_oe_mask |= 1 << idx
            if po:
                uio_high_mask |= 1 << idx

    uo_mask = 0
    for idx in range(6):
        pname = uo_idx_to_pin.get(idx)
        if pname is not None:
            o = pin_out[pname] & 1
            e = pin_oe[pname] & 1
            val = o if e else 1
            if val:
                uo_mask |= 1 << idx

    return RefOutcome(
        uio_oe_mask=uio_oe_mask,
        uio_driven_high_mask=uio_high_mask,
        uo_out_mask=uo_mask,
        pin_od_mask=hw_od_mask,
        threads=thread_outcomes,
        crc_values={cu["idx"]: cu["val"] for cu in crc_units},
        spi_tx_bits=spi_bits,
    )


# =============================================================================
# PART 2: PRECOMPILED LIVE FROZEN-RTL HARNESS (`iverilog` + `vvp`)
# =============================================================================
_TB_DIFF_FUZZ_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_bproto_diff_fuzz ();
  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);

  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  // 60 MHz clock
  initial clk = 1'b0;
  always #8.334 clk = ~clk;

  // Host SPI Mode 0 tasks (preserves ui_in[4:0] external protocol inputs!)
  task spi_byte_w;
    input [7:0] tx_b;
    integer bi;
    begin
      for (bi = 7; bi >= 0; bi = bi - 1) begin
        ui_in[5] = tx_b[bi];
        repeat (2) @(posedge clk);
        ui_in[7] = 1'b1;
        repeat (2) @(posedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_byte_r;
    input  [7:0] tx_b;
    output [7:0] rx_b;
    integer bi;
    begin
      rx_b = 8'd0;
      for (bi = 7; bi >= 0; bi = bi - 1) begin
        ui_in[5] = tx_b[bi];
        repeat (4) @(posedge clk);
        rx_b = {rx_b[6:0], uo_out[7]};
        ui_in[7] = 1'b1;
        repeat (4) @(posedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write16;
    input [15:0] addr;
    input [15:0] data;
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(posedge clk);
      spi_byte_w(8'h02);
      spi_byte_w(addr[15:8]);
      spi_byte_w(addr[7:0]);
      spi_byte_w(data[15:8]);
      spi_byte_w(data[7:0]);
      repeat (2) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  task spi_read16;
    input  [15:0] addr;
    output [15:0] data;
    reg [7:0] dummy, hi, lo;
    begin
      ui_in[6] = 1'b0;
      repeat (4) @(posedge clk);
      spi_byte_r(8'h03, dummy);
      spi_byte_r(addr[15:8], dummy);
      spi_byte_r(addr[7:0], dummy);
      spi_byte_r(8'h00, dummy);
      spi_byte_r(8'h00, hi);
      spi_byte_r(8'h00, lo);
      repeat (4) @(posedge clk);
      ui_in[6] = 1'b1;
      repeat (4) @(posedge clk);
      data = {hi, lo};
    end
  endtask

  reg [1023:0] init_file;
  reg [1023:0] wave_file;
  reg [1023:0] read_file;
  reg [1023:0] trace_file;
  integer      run_clks;
  integer      od_mask;
  integer      trace_mask;

  integer      fd, r, cyc, od_viol, cont_viol;
  reg [15:0]   cmd_addr, cmd_data, rval;

  integer      ev_cyc [0:1023];
  reg [7:0]    ev_oe  [0:1023];
  reg [7:0]    ev_val [0:1023];
  reg [7:0]    ev_low [0:1023];
  reg [4:0]    ev_ui  [0:1023];
  integer      ev_cnt, ev_idx;

  integer      t_ev_cyc, t_oe, t_val, t_low, t_ui;
  integer      trace_fd;
  reg          mon_en;
  integer      mon_cyc;
  reg [7:0]    prev_out, prev_oe;
  reg [5:0]    prev_uo;

  always @(posedge clk) begin
    if (mon_en) begin
      #1;
      if (((uio_oe & uio_out) & od_mask[7:0]) != 8'd0)
        od_viol = od_viol + 1;
      if (uio_contention != 8'd0)
        cont_viol = cont_viol + 1;
      if (trace_fd != 0 && trace_mask != 0) begin
        if (mon_cyc == 0 ||
            ((uio_out & trace_mask[7:0]) !== prev_out) ||
            ((uio_oe  & trace_mask[7:0]) !== prev_oe) ||
            (uo_out[5:0] !== prev_uo)) begin
          prev_out = uio_out & trace_mask[7:0];
          prev_oe  = uio_oe  & trace_mask[7:0];
          prev_uo  = uo_out[5:0];
          $fwrite(trace_fd, "%0d %02x %02x %02x\n", mon_cyc, prev_out, prev_oe, {2'b00, prev_uo});
        end
      end
      mon_cyc = mon_cyc + 1;
    end
  end

  initial begin
    ena         = 1'b1;
    rst_n       = 1'b0;
    ui_in       = 8'h40; // CSN=1, ui[4:0]=0
    uio_ext_low = 8'h00;
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    run_clks    = 1000;
    od_mask     = 0;
    trace_mask  = 255;
    od_viol     = 0;
    cont_viol   = 0;
    ev_cnt      = 0;
    ev_idx      = 0;
    trace_fd    = 0;
    mon_en      = 1'b0;
    mon_cyc     = 0;

    if (!$value$plusargs("RUN_CLKS=%d", run_clks)) run_clks = 1000;
    if (!$value$plusargs("OD_MASK=%h", od_mask)) od_mask = 0;
    if (!$value$plusargs("TRACE_MASK=%h", trace_mask)) trace_mask = 255;

    if ($value$plusargs("WAVE_FILE=%s", wave_file)) begin
      fd = $fopen(wave_file, "r");
      if (fd != 0) begin
        while (!$feof(fd) && ev_cnt < 1024) begin
          r = $fscanf(fd, "%d %h %h %h %h\n", t_ev_cyc, t_oe, t_val, t_low, t_ui);
          if (r == 5) begin
            ev_cyc[ev_cnt] = t_ev_cyc;
            ev_oe[ev_cnt]  = t_oe[7:0];
            ev_val[ev_cnt] = t_val[7:0];
            ev_low[ev_cnt] = t_low[7:0];
            ev_ui[ev_cnt]  = t_ui[4:0];
            ev_cnt = ev_cnt + 1;
          end
        end
        $fclose(fd);
      end
    end

    if ($value$plusargs("TRACE_FILE=%s", trace_file)) begin
      trace_fd = $fopen(trace_file, "w");
    end

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    // Apply initial external pin levels (cyc <= 0) before Host SPI init so 2-FF syncs settle
    while (ev_idx < ev_cnt && ev_cyc[ev_idx] <= 0) begin
      uio_ext_oe  = ev_oe[ev_idx];
      uio_ext_val = ev_val[ev_idx];
      uio_ext_low = ev_low[ev_idx];
      ui_in[4:0]  = ev_ui[ev_idx];
      ev_idx = ev_idx + 1;
    end

    if ($value$plusargs("INIT_FILE=%s", init_file)) begin
      fd = $fopen(init_file, "r");
      if (fd == 0) begin
        $display("ERROR: cannot open INIT_FILE");
        $finish;
      end
      while (!$feof(fd)) begin
        r = $fscanf(fd, "%h %h\n", cmd_addr, cmd_data);
        if (r == 2) begin
          if (cmd_addr == 16'h8080 && (cmd_data & 16'h000f) != 16'h0000) begin
            mon_en = 1'b1;
          end
          spi_write16(cmd_addr, cmd_data);
        end
      end
      $fclose(fd);
    end
    mon_en = 1'b1;

    for (cyc = 1; cyc <= run_clks; cyc = cyc + 1) begin
      while (ev_idx < ev_cnt && ev_cyc[ev_idx] <= cyc) begin
        uio_ext_oe  = ev_oe[ev_idx];
        uio_ext_val = ev_val[ev_idx];
        uio_ext_low = ev_low[ev_idx];
        ui_in[4:0]  = ev_ui[ev_idx];
        ev_idx = ev_idx + 1;
      end
      @(posedge clk);
    end

    mon_en = 1'b0;
    if (trace_fd != 0) begin
      $fwrite(trace_fd, "%0d %02x %02x %02x\n", mon_cyc, uio_out & trace_mask[7:0], uio_oe & trace_mask[7:0], {2'b00, uo_out[5:0]});
      $fclose(trace_fd);
    end

    $display("STAT od_viol=%0d cont_viol=%0d final_out=%02x final_oe=%02x final_uo=%02x",
             od_viol, cont_viol, uio_out, uio_oe, {2'b00, uo_out[5:0]});

    if ($value$plusargs("READ_FILE=%s", read_file)) begin
      fd = $fopen(read_file, "r");
      if (fd != 0) begin
        while (!$feof(fd)) begin
          r = $fscanf(fd, "%h\n", cmd_addr);
          if (r == 1) begin
            spi_read16(cmd_addr, rval);
            $display("READ %04x %04x", cmd_addr, rval);
          end
        end
        $fclose(fd);
      end
    end

    $finish;
  end
endmodule
"""

_VVP_CACHE_PATH: Optional[Path] = None


def ensure_diff_fuzz_vvp() -> Path:
    """Compile unmodified frozen v0.4.1 RTL + IHP SRAMs once into a cached `.vvp` binary."""
    global _VVP_CACHE_PATH
    if _VVP_CACHE_PATH is not None and _VVP_CACHE_PATH.exists():
        return _VVP_CACHE_PATH

    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        pytest.skip("iverilog/vvp not installed")

    tb_hash = hashlib.sha256(_TB_DIFF_FUZZ_VERILOG.encode("utf-8")).hexdigest()[:12]
    build_dir = Path(tempfile.gettempdir()) / "braavos_bproto_diff_fuzz_v041"
    build_dir.mkdir(parents=True, exist_ok=True)
    tb_path = build_dir / f"tb_diff_fuzz_{tb_hash}.v"
    vvp_path = build_dir / f"tb_diff_fuzz_{tb_hash}.vvp"
    lock_tmp = build_dir / f"tb_diff_fuzz_{tb_hash}.{os.getpid()}.vvp"

    if not vvp_path.exists():
        tb_path.write_text(_TB_DIFF_FUZZ_VERILOG, encoding="utf-8")
        sources = [
            _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            _V01_SRC / "braavos_host_spi.v",
            _V01_SRC / "braavos_fifo.v",
            _V01_SRC / "braavos_crc.v",
            _V01_SRC / "braavos_byte_engine.v",
            _V01_SRC / "sram_bb.v",
            _RTL_DIR / "braavos_v02_barrel_core.v",
            _RTL_DIR / "braavos_v02_pin_fe.v",
            _RTL_DIR / "braavos_v02_la_fuzzer.v",
            _RTL_DIR / "braavos_v02_dpll.v",
            _RTL_DIR / "ext1_pin_glitch_filter.v",
            _RTL_DIR / "ext2_thread_xbar_dma.v",
            _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
            _RTL_DIR / "braavos_pair.v",
            _RTL_DIR / "braavos_v02_top.v",
            tb_path,
        ]
        cmd = [
            iverilog,
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{_RTL_DIR}",
            "-o",
            str(lock_tmp),
            *[str(s) for s in sources],
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"iverilog compile failed:\n{res.stdout}\n{res.stderr}")
        os.replace(lock_tmp, vvp_path)

    _VVP_CACHE_PATH = vvp_path
    return vvp_path


def run_compiled_on_frozen_rtl(
    proto: Any,
    *,
    vvp_path: Path,
    run_clks: int = 800,
    tx_prefill: Optional[Dict[int, Sequence[int]]] = None,
    wire_events: Sequence[Tuple[int, int, int, int, int]] = (),
    od_mask: int = 0,
    trace_mask: int = 0xFF,
) -> Dict[str, Any]:
    """Load `CompiledProtocol` over real Host SPI onto frozen v0.4.1 RTL and capture all observables."""
    with tempfile.TemporaryDirectory(prefix="braavos_df_") as tmp:
        tdir = Path(tmp)
        init_f = tdir / "init.txt"
        wave_f = tdir / "wave.txt"
        read_f = tdir / "read.txt"
        trace_f = tdir / "trace.txt"

        init_ops: List[Tuple[int, int]] = []
        init_ops.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
        init_ops.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))

        tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
        init_ops.append((D.csr_addr(D.TDM_WHEEL0), w0 & 0xFFFF))
        init_ops.append((D.csr_addr(D.TDM_WHEEL1), w1 & 0xFFFF))
        init_ops.append((D.csr_addr(D.TDM_CFG), tdm_cfg & 0xFFFF))

        active_tids = sorted(proto.threads.keys())
        for tid in active_tids:
            tb = proto.threads[tid]
            base_code = D.code_addr_lo(tid, 0)
            for idx_u16, u16 in enumerate(tb.words_u16):
                init_ops.append((base_code + idx_u16, u16 & 0xFFFF))
            pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
            init_ops.append((D.thr_csr(tid, D.T_PC_CFG), pc_cfg))
            init_ops.append((D.thr_csr(tid, D.T_DIV), tb.div & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_SHIFT), tb.shift & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_LANECFG), tb.lanecfg & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_LANEIN0), tb.lanein0 & 0xFFFF))
            init_ops.append((D.thr_csr(tid, D.T_LANEIN1), tb.lanein1 & 0xFFFF))

        for pin_idx, en, tid, lane in proto.pinsel:
            init_ops.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))

        for crc_idx, cfg, poly, init in proto.crcs:
            cbase = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            for k, val in enumerate(
                (
                    cfg,
                    poly & 0xFFFF,
                    (poly >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                )
            ):
                init_ops.append((D.csr_addr(cbase + k), val & 0xFFFF))

        for idx, lut, in_cfg, cfg in proto.clcs:
            init_ops.append((D.clc_csr(idx, 0), lut & 0xFFFF))
            init_ops.append((D.clc_csr(idx, 1), in_cfg & 0xFFFF))
            init_ops.append((D.clc_csr(idx, 2), cfg & 0xFFFF))

        for rule, val, mask, act in proto.tcam_rules:
            init_ops.append((D.tcam_csr(rule, 0), val & 0xFFFF))
            init_ops.append((D.tcam_csr(rule, 1), mask & 0xFFFF))
            init_ops.append((D.tcam_csr(rule, 2), act & 0xFFFF))
        if proto.tcam_ctrl is not None:
            init_ops.append((D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl & 0xFFFF))

        for csr_off, csr_val in getattr(proto, "ext_csr_writes", ()):
            init_ops.append((D.csr_addr(csr_off), csr_val & 0xFFFF))

        if tx_prefill:
            for tid, words in sorted(tx_prefill.items()):
                for w in words:
                    init_ops.append((D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF))

        init_ops.append((D.csr_addr(D.G_CTRL), proto.thread_mask))

        # Build structured readback sequence
        read_addrs: List[int] = []
        read_addrs.append(D.csr_addr(D.PIN_OD_MASK))
        read_addrs.append(D.csr_addr(D.FIFO_DROP_STAT))
        for crc_idx, _cfg, _poly, _init in proto.crcs:
            cbase = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            read_addrs.append(D.csr_addr(cbase + 5))
            read_addrs.append(D.csr_addr(cbase + 6))
        for tid in active_tids:
            read_addrs.append(D.thr_csr(tid, D.T_CTRL))
            read_addrs.append(D.thr_csr(tid, D.T_TXDATA))
            read_addrs.append(D.thr_csr(tid, D.T_STATUS))
            # Pop up to 4 RX FIFO entries (empty pops are hardware no-ops)
            for _ in range(4):
                read_addrs.append(D.thr_csr(tid, D.T_RXDATA))

        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in init_ops) + "\n", encoding="utf-8")
        wave_f.write_text(
            "\n".join(f"{c} {oe:02x} {val:02x} {low:02x} {ui:02x}" for c, oe, val, low, ui in sorted(wire_events)) + "\n",
            encoding="utf-8",
        )
        read_f.write_text("\n".join(f"{a:04x}" for a in read_addrs) + "\n", encoding="utf-8")

        cmd = [
            "vvp",
            str(vvp_path),
            f"+INIT_FILE={init_f}",
            f"+WAVE_FILE={wave_f}",
            f"+READ_FILE={read_f}",
            f"+TRACE_FILE={trace_f}",
            f"+RUN_CLKS={run_clks}",
            f"+OD_MASK={od_mask:02x}",
            f"+TRACE_MASK={trace_mask:02x}",
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode != 0:
            raise RuntimeError(f"vvp failed:\n{res.stdout}\n{res.stderr}")

        od_viol = -1
        cont_viol = -1
        final_out = 0
        final_oe = 0
        final_uo = 0
        reads: List[Tuple[int, int]] = []
        for line in res.stdout.splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == "STAT":
                for kv in parts[1:]:
                    k, v = kv.split("=")
                    if k == "od_viol":
                        od_viol = int(v)
                    elif k == "cont_viol":
                        cont_viol = int(v)
                    elif k == "final_out":
                        final_out = int(v, 16)
                    elif k == "final_oe":
                        final_oe = int(v, 16)
                    elif k == "final_uo":
                        final_uo = int(v, 16)
            elif parts[0] == "READ" and len(parts) == 3:
                try:
                    rv = int(parts[2], 16)
                except ValueError:
                    rv = -1
                reads.append((int(parts[1], 16), rv))

        trace: List[Tuple[int, int, int, int]] = []
        if trace_f.exists():
            for line in trace_f.read_text(encoding="utf-8").splitlines():
                p = line.strip().split()
                if len(p) == 4:
                    trace.append((int(p[0]), int(p[1], 16), int(p[2], 16), int(p[3], 16)))

        # Unpack structured readback
        ridx = 0
        pin_od_mask_rd = reads[ridx][1] & 0xFF
        ridx += 1
        fifo_drop_rd = reads[ridx][1] & 0xFFF
        ridx += 1
        crc_rd: Dict[int, int] = {}
        for crc_idx, _cfg, _poly, _init in proto.crcs:
            lo = reads[ridx][1] & 0xFFFF
            hi = reads[ridx + 1][1] & 0xFFFF
            ridx += 2
            crc_rd[crc_idx] = (hi << 16) | lo

        thr_rd: Dict[int, Dict[str, Any]] = {}
        for tid in active_tids:
            t_ctrl = reads[ridx][1]
            t_txdata = reads[ridx + 1][1]
            t_status = reads[ridx + 2][1]
            ridx += 3
            raw_rxs = [reads[ridx + k][1] for k in range(4)]
            ridx += 4
            rx_fill = t_txdata & 0x7
            tx_rem = (t_txdata >> 3) & 0x7
            thr_rd[tid] = {
                "running": bool(t_ctrl & 1),
                "halted": bool((t_ctrl >> 1) & 1),
                "rx_fill": rx_fill,
                "tx_remaining": tx_rem,
                "rx_words": [w & 0xFFFF for w in raw_rxs[:rx_fill]],
                "rx_cnt": (t_status >> 5) & 0x1F,
                "tx_cnt": t_status & 0x1F,
                "t_ctrl": t_ctrl,
                "t_status": t_status,
            }

        return {
            "od_viol": od_viol,
            "cont_viol": cont_viol,
            "final_out": final_out,
            "final_oe": final_oe,
            "final_uo": final_uo & 0x3F,
            "pin_od_mask": pin_od_mask_rd,
            "fifo_drop_stat": fifo_drop_rd,
            "crc_values": crc_rd,
            "threads": thr_rd,
            "trace": trace,
        }


def decode_spi_bits_from_trace(
    trace: Sequence[Tuple[int, int, int, int]],
    mosi_idx: int,
    sclk_idx: int,
) -> List[int]:
    """Decode MOSI bits sampled on every rising edge of SCLK in live RTL pin trace."""
    if not trace:
        return []
    bits: List[int] = []
    prev_c = ((trace[0][1] & trace[0][2]) >> sclk_idx) & 1
    for _cyc, out_v, oe_v, _uo_v in trace[1:]:
        cur_c = ((out_v & oe_v) >> sclk_idx) & 1
        if cur_c == 1 and prev_c == 0:
            bits.append(((out_v & oe_v) >> mosi_idx) & 1)
        prev_c = cur_c
    return bits


# =============================================================================
# PART 3: DETERMINISTIC SHA-256-SEEDED `.bproto` FUZZER GENERATOR (540 CASES)
# =============================================================================
@dataclass
class FuzzCase:
    case_id: str
    family: str
    seed: int
    source: str
    tx_prefill: Dict[int, List[int]] = field(default_factory=dict)
    ext_ui: int = 0
    ext_uio_oe: int = 0
    ext_uio_val: int = 0
    ext_uio_low: int = 0
    wire_events: List[Tuple[int, int, int, int, int]] = field(default_factory=list)
    edge_events: List[Tuple[str, int, str, int]] = field(default_factory=list)
    spi_watch_pairs: List[Tuple[int, int]] = field(default_factory=list)
    run_clks: int = 700
    use_superopt: bool = False
    wheel_label: str = "auto"


def _case_rng(case_id: str) -> Tuple[int, random.Random]:
    seed = int(hashlib.sha256(f"braavos-v041-bproto-rtl-diff:{case_id}".encode("utf-8")).hexdigest()[:16], 16)
    return seed, random.Random(seed)


def _gen_family_a_stalling_waits(idx: int) -> FuzzCase:
    """Family A: Stalling waits preceded by every kind of side-effect (stall + unblock)."""
    case_id = f"A_{idx:03d}"
    seed, rng = _case_rng(case_id)

    # Alternate between stall-deadlock (no unblocking stimulus) and unblocked runs
    will_stall = (idx % 3) != 2
    use_superopt = (idx % 5) == 0

    wait_choices = [
        "pull_wait",
        "wait_tx_pull",
        "wait_tx",
        "wait_high_pin",
        "wait_low_pin",
        "wait_rise_pin",
        "wait_fall_pin",
        "delay_then_pull_wait",
    ]
    wkind = wait_choices[idx % len(wait_choices)]

    order = rng.choice(["msb", "lsb"])
    bits = rng.choice([8, 12, 16])
    # External input pin c on ui[0], wait pin wpin on ui[1]
    c_val = rng.randint(0, 1)
    ext_ui = c_val

    # Decide pin declarations (keeping lane count <= 4 cleanly)
    use_crc = (idx % 7) == 0
    # Choose 1..3 side-effect ops before the wait
    side_effects_pool = [
        "drive_a",
        "toggle_a",
        "enable_oe_b",
        "drive_b_then_enable_oe",
        "tristate_a",
        "drive_od_s",
        "release_od_s",
        "shift_in_push",
        "shift_in_rx_clear",
        "pull_shift_out",
        "set_counter_x",
        "set_counter_y",
        "delay_ticks",
    ]
    if use_crc:
        side_effects_pool.append("crc_init_after_shift")

    # Select a compatible subset of pins and pre-wait operations
    # Keep <= 4 lanes per thread (shift_out requires lane 0; shift_in needs lane 0 or 2;
    # enable_oe/tristate/toggle/open_drain need lane 0 or 1).
    # Scenarios 8 and 9 explicitly test `crc_init;` and `rx_clear;` directly preceding
    # stalling waits (only triggered in the full adversarial corpus, i.e., idx >= 12).
    scenario_mode = (idx % 10) if idx >= 12 else (idx % 8)
    pins_decl: List[str] = []
    pre_stmts: List[str] = []
    post_stmts: List[str] = []
    tx_words: List[int] = []
    crc_decl = ""

    if scenario_mode == 0:
        # Push-pull + Hi-Z OE + Open-drain + input c
        pins_decl = [
            f"a: uio[0] push_pull init={rng.choice([0, 1])};",
            "b: uio[1] push_pull init=hiz;",
            f"s: uio[3] open_drain init={rng.choice(['hiz', '0'])};",
            "c: ui[0] input;",
        ]
        # Note: a + b + s uses 3 output lanes; only pick OE/OD ops on at most 2 of (a,b,s)
        sub = rng.choice(["a_and_b", "a_and_s", "b_and_s", "b_staged"])
        if sub == "a_and_b":
            pre_stmts.append(f"drive a={rng.randint(0, 1)};")
            if rng.random() < 0.5:
                pre_stmts.append("enable_oe b;")
            else:
                pre_stmts.append(f"drive b={rng.randint(0, 1)}; enable_oe b;")
            post_stmts.append("drive a=0; tristate b;")
        elif sub == "a_and_s":
            pre_stmts.append(f"drive a={rng.randint(0, 1)};")
            pre_stmts.append("drive s=0;" if rng.random() < 0.7 else "release s;")
            post_stmts.append("release s; drive a=0;")
        elif sub == "b_and_s":
            pre_stmts.append("enable_oe b;")
            pre_stmts.append("drive s=0;")
            post_stmts.append("release s;")
        else:
            pre_stmts.append(f"drive b={rng.randint(0, 1)};")
            pre_stmts.append("enable_oe b;")
            pre_stmts.append("shift_in c; push;")
            post_stmts.append("drive b=0;")
    elif scenario_mode == 1:
        # shift_in + push before wait
        pins_decl = [
            "a: uio[0] push_pull init=0;",
            "c: ui[0] input;",
        ]
        n_samp = rng.randint(1, 4)
        for _ in range(n_samp):
            pre_stmts.append("shift_in c;")
        pre_stmts.append("push;")
        pre_stmts.append(f"drive a={rng.randint(0, 1)};")
        post_stmts.append("shift_in c; push; toggle a;")
    elif scenario_mode == 2:
        # tristate (disable OE) + open_drain before wait
        pins_decl = [
            f"a: uio[0] push_pull init={rng.choice([0, 1])};",
            "s: uio[2] open_drain init=hiz;",
            "c: ui[0] input;",
        ]
        pre_stmts.append(f"drive a={rng.randint(0, 1)};")
        pre_stmts.append("tristate a;")
        pre_stmts.append("drive s=0;")
        post_stmts.append("enable_oe a; release s;")
    elif scenario_mode == 3:
        # pull + shift_out before second wait
        pins_decl = [
            "a: uio[0] push_pull init=0;",
            "clk_p: uio[1] push_pull init=0;",
            "c: ui[0] input;",
        ]
        tx_words.append(rng.randint(1, (1 << bits) - 1))
        pre_stmts.append("pull; shift_out a; drive clk_p=1; shift_in c; push;")
        post_stmts.append("drive clk_p=0; drive a=1;")
    elif scenario_mode == 4:
        # Counters set_x / set_y + drive + push before wait
        pins_decl = [
            "a: uio[0] push_pull init=0;",
            "s: uio[4] open_drain init=hiz;",
            "c: ui[0] input;",
        ]
        pre_stmts.append(f"counter cx [X] = {rng.randint(1, 5)};")
        pre_stmts.append(f"counter cy [Y] = {rng.randint(1, 5)};")
        pre_stmts.append(f"set cx = {rng.randint(2, 9)};")
        pre_stmts.append(f"set cy = {rng.randint(2, 9)};")
        pre_stmts.append(f"drive a={rng.randint(0, 1)};")
        pre_stmts.append("drive s=0;")
        pre_stmts.append("shift_in c; push;")
        post_stmts.append("release s; drive a=0;")
    elif scenario_mode == 5:
        # Toggle + delay before wait
        pins_decl = [
            f"a: uio[0] push_pull init={rng.choice([0, 1])};",
            "b: uio[1] push_pull init=hiz;",
            "c: ui[0] input;",
        ]
        pre_stmts.append("toggle a;")
        pre_stmts.append(f"delay {rng.randint(1, 4)} ticks;")
        pre_stmts.append("enable_oe b; drive b=1;")
        post_stmts.append("toggle a; tristate b;")
    elif scenario_mode == 6:
        # CRC TX/RX updates before wait
        pins_decl = [
            "a: uio[0] push_pull init=0;",
            "c: ui[0] input;",
        ]
        if rng.random() < 0.5:
            crc_decl = "crc c0 = crc16_usb on tx(t0);"
            tx_words.append(rng.randint(1, (1 << bits) - 1))
            pre_stmts.append("pull; shift_out a crc; shift_out a crc;")
        else:
            crc_decl = "crc c0 = crc15_can on rx(t0);"
            pre_stmts.append("shift_in c crc; shift_in c crc; push;")
        post_stmts.append("drive a=1; push;")
    elif scenario_mode == 7:
        # Open-drain drive/release + shift_in + push before wait
        pins_decl = [
            "s: uio[3] open_drain init=0;",
            "a: uio[5] push_pull init=1;",
            "c: ui[0] input;",
        ]
        pre_stmts.append("release s;" if rng.random() < 0.5 else "drive s=0;")
        pre_stmts.append("drive a=0;")
        pre_stmts.append("shift_in c; shift_in c; push;")
        post_stmts.append("drive a=1; drive s=0;")
    elif scenario_mode == 8:
        # Adversarial: `crc_init;` immediately preceding a stalling wait
        pins_decl = [
            "a: uio[0] push_pull init=0;",
            "c: ui[0] input;",
        ]
        crc_decl = "crc c0 { width=16; poly=0x1021; init=0xABCD; reflect=false; tap=tx(t0); }"
        tx_words.append(rng.randint(1, (1 << bits) - 1))
        pre_stmts.append("pull; shift_out a crc; crc_init;")
        post_stmts.append("drive a=1;")
    else:
        # Adversarial: `rx_clear;` immediately preceding a stalling wait
        pins_decl = [
            "a: uio[0] push_pull init=0;",
            "c: ui[0] input;",
        ]
        pre_stmts.append("shift_in c; rx_clear;")
        post_stmts.append("drive a=1;")

    # Add wait pin if needed
    wire_events: List[Tuple[int, int, int, int, int]] = []
    edge_events: List[Tuple[str, int, str, int]] = []
    wait_stmts: List[str] = []

    if wkind == "pull_wait":
        wait_stmts = ["pull_wait;"]
        if not will_stall:
            tx_words.append(rng.randint(1, (1 << bits) - 1))
    elif wkind == "wait_tx_pull":
        wait_stmts = ["wait_tx;", "pull;"]
        if not will_stall:
            tx_words.append(rng.randint(1, (1 << bits) - 1))
    elif wkind == "wait_tx":
        wait_stmts = ["wait_tx;"]
        if not will_stall:
            tx_words.append(rng.randint(1, (1 << bits) - 1))
    elif wkind == "delay_then_pull_wait":
        wait_stmts = [f"delay {rng.randint(1, 3)} ticks;", "pull_wait;"]
        if not will_stall:
            tx_words.append(rng.randint(1, (1 << bits) - 1))
    else:
        # Pin wait on ui[1] (ensure total lanes <= 4!)
        if len(pins_decl) < 4:
            pins_decl.append("wp: ui[1] input;")
            wpin_name = "wp"
            wpin_idx = 1
        else:
            wpin_name = "c"
            wpin_idx = 0
        if wkind == "wait_high_pin":
            wait_stmts = [f"wait_high {wpin_name};"]
            if will_stall:
                ext_ui &= ~(1 << wpin_idx)
            else:
                ext_ui |= 1 << wpin_idx
        elif wkind == "wait_low_pin":
            wait_stmts = [f"wait_low {wpin_name};"]
            if will_stall:
                ext_ui |= 1 << wpin_idx
            else:
                ext_ui &= ~(1 << wpin_idx)
        elif wkind == "wait_rise_pin":
            wait_stmts = [f"wait_rise {wpin_name};"]
            ext_ui &= ~(1 << wpin_idx)
            if not will_stall:
                wire_events.append((200, 0, 0, 0, ext_ui | (1 << wpin_idx)))
                edge_events.append(("ui", wpin_idx, "rise", 1))
        elif wkind == "wait_fall_pin":
            wait_stmts = [f"wait_fall {wpin_name};"]
            ext_ui |= 1 << wpin_idx
            if not will_stall:
                wire_events.append((200, 0, 0, 0, ext_ui & ~(1 << wpin_idx)))
                edge_events.append(("ui", wpin_idx, "fall", 0))

    wire_events.insert(0, (0, 0, 0, 0, ext_ui))

    body_lines = pre_stmts + wait_stmts + post_stmts + ["halt;"]
    wheel_decl = ""
    wheel_label = "auto"
    if (idx % 6) == 1:
        wheel_decl = "wheel = [0, 0, 0, 0];"
        wheel_label = "[0,0,0,0]"

    src = (
        f"protocol Fuzz_{case_id} {{\n"
        f"    clock 60 MHz;\n"
        f"    {wheel_decl}\n"
        f"    pins {{\n        " + "\n        ".join(pins_decl) + "\n    }\n"
        f"    {crc_decl}\n"
        f"    thread t0 [mode=txrx, bits={bits}, order={order}] {{\n        "
        + "\n        ".join(body_lines)
        + "\n    }\n"
        f"}}\n"
    )
    return FuzzCase(
        case_id=case_id,
        family="A_stalling_waits",
        seed=seed,
        source=src,
        tx_prefill={0: tx_words} if tx_words else {},
        ext_ui=ext_ui,
        wire_events=wire_events,
        edge_events=edge_events,
        run_clks=700,
        use_superopt=use_superopt,
        wheel_label=wheel_label,
    )


def _gen_family_b_bundling_shifts_crc(idx: int) -> FuzzCase:
    """Family B: Multi-slot VLIW bundling, combinational forwarding, shifts, OE, OD, bidir, CRC."""
    case_id = f"B_{idx:03d}"
    seed, rng = _case_rng(case_id)

    order = rng.choice(["msb", "lsb"])
    tx_bits = rng.choice([4, 8, 12, 16])
    rx_bits = rng.choice([1, 4, 8, 12, 16])
    autopull = rng.choice([False, True])
    autopush = rng.choice([False, True])
    use_superopt = (idx % 6) == 0

    sub = idx % 6
    tx_words = [rng.randint(0, (1 << tx_bits) - 1) for _ in range(rng.randint(2, 4))]
    ext_ui = rng.randint(0, 0x1F)
    wire_events = [(0, 0, 0, 0, ext_ui)]
    spi_watch: List[Tuple[int, int]] = []
    crc_decl = ""
    pins_decl: List[str] = []
    body: List[str] = []

    if sub == 0:
        # SPI-like clocked shift_out + shift_in + CRC (16/15/32/8) + CSN
        pins_decl = [
            "mosi: uio[0] push_pull init=0;",
            "sclk: uio[1] push_pull init=0;",
            "miso: ui[0] input;",
            "csn: uio[3] push_pull init=1;",
        ]
        spi_watch = [(0, 1)]
        use_tx_crc = rng.choice([True, False])
        if use_tx_crc:
            crc_decl = rng.choice([
                "crc c0 = crc16_usb on tx(t0);",
                "crc c0 = crc15_can on tx(t0);",
                "crc c0 = crc32 on tx(t0);",
                "crc c0 { width=8; poly=0x07; init=0xFF; reflect=false; tap=tx(t0); }",
            ])
        else:
            crc_decl = "crc c0 { width=16; poly=0x1021; init=0xFFFF; reflect=false; tap=rx(t0); }"
        n_words = min(2, len(tx_words))
        body.append("drive csn=0;")
        body.append("crc_init;")
        for wi in range(n_words):
            if wi == 0 or not autopull:
                body.append("pull;")
            body.append(f"repeat {tx_bits} {{")
            body.append("    drive sclk=0;")
            if use_tx_crc:
                body.append(f"    shift_out mosi {'inv ' if rng.random() < 0.25 else ''}crc;")
            else:
                body.append("    shift_out mosi;")
            body.append("    drive sclk=1;")
            body.append(f"    shift_in miso {'crc' if not use_tx_crc else ''};")
            body.append("}")
            body.append("drive sclk=0;")
            if not autopush:
                body.append("push;")
        body.append("drive csn=1;")
        body.append("halt;")
    elif sub == 1:
        # Heavy OE / staging / tristate / toggle / open-drain combinations
        pins_decl = [
            f"p0: uio[0] push_pull init={rng.choice([0, 1, 'hiz'])};",
            "p1: uio[1] push_pull init=0;",
            "od: uio[2] open_drain init=hiz;",
            "inp: ui[1] input;",
        ]
        if "init=hiz" in pins_decl[0]:
            body.append(f"drive p0={rng.randint(0, 1)}; enable_oe p0;")
        else:
            body.append(f"drive p0={rng.randint(0, 1)};")
        for _ in range(rng.randint(3, 6)):
            op = rng.choice(["drv0", "tog0", "drv1", "od0", "odrel", "trist0_reen", "samp", "dly"])
            if op == "drv0":
                body.append(f"drive p0={rng.randint(0, 1)};")
            elif op == "tog0":
                body.append("toggle p0;")
            elif op == "drv1":
                body.append(f"drive p1={rng.randint(0, 1)};")
            elif op == "od0":
                body.append("drive od=0;")
            elif op == "odrel":
                body.append("release od;")
            elif op == "trist0_reen":
                body.append("tristate p0;")
                body.append(f"delay {rng.randint(1, 2)} ticks;")
                body.append(f"drive p0={rng.randint(0, 1)}; enable_oe p0;")
            elif op == "samp":
                body.append("shift_in inp;")
            elif op == "dly":
                body.append(f"delay {rng.randint(1, 3)} ticks;")
        if rng.random() < 0.35:
            body.append("tristate p0;")
        if not autopush:
            body.append("push;")
        body.append("halt;")
    elif sub == 2:
        # shift_out peek + shift_out inv + shift_in inv + rx_clear
        pins_decl = [
            "txp: uio[0] push_pull init=0;",
            "clk_p: uio[1] push_pull init=0;",
            "rxp: ui[2] input;",
        ]
        spi_watch = [(0, 1)]
        body.append("pull;")
        for _ in range(rng.randint(2, 6)):
            kind = rng.choice(["peek", "shift", "shift_inv", "samp", "clear"])
            if kind == "peek":
                body.append("drive clk_p=0; shift_out txp peek; drive clk_p=1;")
            elif kind == "shift":
                body.append("drive clk_p=0; shift_out txp; drive clk_p=1;")
            elif kind == "shift_inv":
                body.append("drive clk_p=0; shift_out txp inv; drive clk_p=1;")
            elif kind == "samp":
                body.append("shift_in rxp;")
            else:
                body.append("rx_clear;")
        body.append("drive clk_p=0;")
        if not autopush:
            body.append("push;")
        body.append("halt;")
    elif sub == 3:
        # Open-drain I2C-style shift_out on open_drain pin + release + shift_in
        pins_decl = [
            "sda: uio[0] open_drain init=hiz;",
            "scl: uio[1] open_drain init=hiz;",
            "ext: ui[3] input;",
        ]
        tx_bits = 8
        rx_bits = 8
        autopull = False
        autopush = False
        tx_words = [rng.randint(0, 255), rng.randint(0, 255)]
        body.append("drive sda=0; delay 1 ticks; drive scl=0;")
        body.append("pull;")
        body.append("repeat 8 { drive scl=0; shift_out sda; release scl; shift_in ext; drive scl=0; }")
        body.append("push;")
        if rng.random() < 0.5:
            body.append("release scl; release sda;")
        else:
            body.append("drive sda=0; drive scl=0;")
        body.append("halt;")
    elif sub == 4:
        # SWD-style bidirectional turnaround on single `bidir` pin (`enable_oe` -> `shift_out` -> `tristate` -> `shift_in`)
        pins_decl = [
            "dio: uio[0] bidir;",
            "clk_p: uio[1] push_pull init=0;",
        ]
        tx_bits = 4
        rx_bits = 4
        autopull = False
        autopush = False
        tx_words = [rng.randint(0, 15)]
        spi_watch = [(0, 1)]
        body.append("pull;")
        body.append("enable_oe dio;")
        body.append("repeat 4 { drive clk_p=0; shift_out dio; drive clk_p=1; }")
        body.append("drive clk_p=0;")
        body.append("tristate dio;")
        body.append("delay 2 ticks;")
        body.append("repeat 4 { drive clk_p=0; drive clk_p=1; shift_in dio; }")
        body.append("drive clk_p=0;")
        body.append("push;")
        body.append("halt;")
    else:
        # uo[0..5] + uio[0..7] mixed pins + pulse + shift_in inv on lane 0
        pins_decl = [
            "rx0: ui[0] input;",
            "out0: uo[0] push_pull init=0;",
            "out1: uio[4] push_pull init=1;",
            "od1: uio[5] open_drain init=hiz;",
        ]
        autopush = False
        body.append(f"pulse out0={rng.randint(0, 1)} for {rng.randint(1, 3)} ticks;")
        body.append(f"drive out1={rng.randint(0, 1)};")
        body.append("drive od1=0;" if rng.random() < 0.5 else "release od1;")
        for _ in range(rng.randint(2, 6)):
            body.append(f"shift_in rx0 {'inv' if rng.random() < 0.5 else ''};")
        body.append("push;")
        body.append("halt;")

    attrs = ["mode=txrx", f"tx_bits={tx_bits}", f"rx_bits={rx_bits}", f"order={order}"]
    if autopull:
        attrs.append("autopull")
    if autopush:
        attrs.append("autopush")

    src = (
        f"protocol Fuzz_{case_id} {{\n"
        f"    clock 60 MHz;\n"
        f"    pins {{\n        " + "\n        ".join(pins_decl) + "\n    }\n"
        f"    {crc_decl}\n"
        f"    thread t0 [{', '.join(attrs)}] {{\n        "
        + "\n        ".join(body)
        + "\n    }\n"
        f"}}\n"
    )
    return FuzzCase(
        case_id=case_id,
        family="B_bundling_shifts_crc",
        seed=seed,
        source=src,
        tx_prefill={0: tx_words},
        ext_ui=ext_ui,
        wire_events=wire_events,
        spi_watch_pairs=spi_watch,
        run_clks=1000,
        use_superopt=use_superopt,
    )


def _gen_family_c_control_flow(idx: int) -> FuzzCase:
    """Family C: repeat (FLOW_RPT & register loops), counters X/Y, if/else, do..while, while, loop+break."""
    case_id = f"C_{idx:03d}"
    seed, rng = _case_rng(case_id)

    order = rng.choice(["msb", "lsb"])
    bits = rng.choice([4, 8])
    ext_ui = rng.randint(0, 0x1F)
    wire_events = [(0, 0, 0, 0, ext_ui)]
    use_superopt = (idx % 6) == 0

    sub = idx % 6
    tx_words = [rng.randint(1, (1 << bits) - 1) for _ in range(rng.randint(1, 3))]
    spi_watch: List[Tuple[int, int]] = []
    pins_decl = [
        "d0: uio[0] push_pull init=0;",
        "clk_p: uio[1] push_pull init=0;",
        "c0: ui[0] input;",
        "c1: ui[1] input;",
    ]
    body: List[str] = []

    if sub == 0:
        # do { pull; repeat bits { shift_out + shift_in } push; } while tx_not_empty;
        spi_watch = [(0, 1)]
        body.append("do {")
        body.append("    pull;")
        body.append(f"    repeat {bits} {{")
        body.append("        drive clk_p=0; shift_out d0; drive clk_p=1; shift_in c0;")
        body.append("    }")
        body.append("    drive clk_p=0; push;")
        body.append("} while tx_not_empty;")
        body.append("halt;")
    elif sub == 1:
        # Dynamic repeat using counter X + counter Y countdown loop (dec_nz)
        nx = rng.randint(2, 6)
        ny = rng.randint(1, 3)
        body.append(f"counter cx [X] = {nx};")
        body.append(f"counter cy [Y] = {ny};")
        body.append("do {")
        body.append("    repeat cx {")
        body.append("        toggle d0; shift_in c0;")
        body.append("    }")
        body.append("    push;")
        body.append("} while dec_nz(cy);")
        body.append("halt;")
    elif sub == 2:
        # Nested repeat (forces register loop lowering) + if/else on pin_high / tx_empty
        outer = rng.randint(2, 3)
        inner = rng.randint(2, 4)
        body.append(f"repeat {outer} {{")
        body.append("    if pin_high c0 {")
        body.append("        drive d0=1;")
        body.append("    } else {")
        body.append("        drive d0=0;")
        body.append("    }")
        body.append(f"    repeat {inner} {{")
        body.append("        toggle clk_p; shift_in c1;")
        body.append("    }")
        body.append("    push;")
        body.append("}")
        body.append("halt;")
    elif sub == 3:
        # while tx_not_empty + tsr_has comb forwarding loop!
        spi_watch = [(0, 1)]
        tx_words = [rng.randint(1, (1 << bits) - 1) for _ in range(rng.randint(0, 3))]
        body.append("while tx_not_empty {")
        body.append("    pull;")
        body.append("    do {")
        body.append("        drive clk_p=0; shift_out d0; drive clk_p=1; shift_in c0;")
        body.append("    } while tsr_has;")
        body.append("    drive clk_p=0; push;")
        body.append("}")
        body.append("if pin_low c1 { drive d0=1; } else { drive d0=0; }")
        body.append("halt;")
    elif sub == 4:
        # loop { ... if tx_empty { break; } ... } with counter
        body.append(f"counter cx [X] = {rng.randint(1, 3)};")
        body.append("loop {")
        body.append("    if tx_empty { break; }")
        body.append("    pull;")
        body.append("    shift_out d0;")
        body.append("    shift_in c0; push;")
        body.append("}")
        body.append("if dec_nz(cx) { drive clk_p=1; } else { drive clk_p=0; }")
        body.append("halt;")
    else:
        # Large-body repeat (>8 bundles) + if/else diamond
        nrep = rng.randint(2, 3)
        body.append(f"repeat {nrep} {{")
        body.append("    drive d0=1; drive clk_p=0; shift_in c0;")
        body.append("    drive d0=0; drive clk_p=1; shift_in c1;")
        body.append("    if pin_high c0 { toggle d0; }")
        body.append("    drive clk_p=0; shift_in c0;")
        body.append("    push;")
        body.append("}")
        body.append("halt;")

    wheel_decl = ""
    wheel_label = "auto"
    if (idx % 5) == 4:
        wheel_decl = "wheel = [0, 0, 0, 0];"
        wheel_label = "[0,0,0,0]"

    src = (
        f"protocol Fuzz_{case_id} {{\n"
        f"    clock 60 MHz;\n"
        f"    {wheel_decl}\n"
        f"    pins {{\n        " + "\n        ".join(pins_decl) + "\n    }\n"
        f"    thread t0 [mode=txrx, bits={bits}, order={order}] {{\n        "
        + "\n        ".join(body)
        + "\n    }\n"
        f"}}\n"
    )
    return FuzzCase(
        case_id=case_id,
        family="C_control_flow",
        seed=seed,
        source=src,
        tx_prefill={0: tx_words} if tx_words else {},
        ext_ui=ext_ui,
        wire_events=wire_events,
        spi_watch_pairs=spi_watch,
        run_clks=1400,
        use_superopt=use_superopt,
        wheel_label=wheel_label,
    )


def _gen_family_d_multithread_wheels(idx: int) -> FuzzCase:
    """Family D: Multi-thread concurrent programs on uniform & asymmetric TDM wheels (including dual CRC0+CRC1)."""
    case_id = f"D_{idx:03d}"
    seed, rng = _case_rng(case_id)

    wheel_configs = [
        ([0, 1, 2, 3], 4, "[0,1,2,3]"),
        ([0, 0, 1, 2], 3, "[0,0,1,2]"),
        ([0, 1, 0, 2, 0, 3], 4, "[0,1,0,2,0,3]"),
        ([0, 0, 0, 0], 1, "[0,0,0,0]"),
        ([0, 1, 0, 2], 3, "[0,1,0,2]"),
        ([0, 2, 1, 0, 2, 3], 4, "[0,2,1,0,2,3]"),
        ([0, 1, 2], 3, "[0,1,2]"),
        ([0, 1], 2, "[0,1]"),
    ]
    wheel, n_threads, wlabel = wheel_configs[idx % len(wheel_configs)]
    use_superopt = (idx % 5) == 0

    ext_ui = rng.randint(0, 0x1F)
    wire_events = [(0, 0, 0, 0, ext_ui)]
    pins_decl: List[str] = [f"in{k}: ui[{k}] input;" for k in range(4)]
    tx_prefill: Dict[int, List[int]] = {}
    threads_src: List[str] = []
    crc_decls: List[str] = []
    spi_watch: List[Tuple[int, int]] = []

    for tid in range(n_threads):
        p_a = tid * 2
        p_b = tid * 2 + 1
        order = rng.choice(["msb", "lsb"])
        bits = rng.choice([4, 8])
        role = (idx + tid) % 5

        if role == 0:
            # Stalling pull_wait after drive + push (tests multi-thread stall isolation!)
            pins_decl.append(f"t{tid}_a: uio[{p_a}] push_pull init=0;")
            pins_decl.append(f"t{tid}_s: uio[{p_b}] open_drain init=hiz;")
            will_stall = rng.random() < 0.6
            if not will_stall:
                tx_prefill[tid] = [rng.randint(1, (1 << bits) - 1)]
            tbody = [
                f"drive t{tid}_a={rng.randint(0, 1)};",
                f"drive t{tid}_s=0;" if rng.random() < 0.7 else f"release t{tid}_s;",
                f"shift_in in{tid}; push;",
                "pull_wait;" if rng.random() < 0.5 else "wait_tx; pull;",
                f"drive t{tid}_a=0; release t{tid}_s;",
                "halt;",
            ]
        elif role == 1:
            # SPI-style clocked TX/RX loop (+ optional CRC0/CRC1!)
            pins_decl.append(f"t{tid}_d: uio[{p_a}] push_pull init=0;")
            pins_decl.append(f"t{tid}_c: uio[{p_b}] push_pull init=0;")
            spi_watch.append((p_a, p_b))
            n_w = rng.randint(1, 2)
            tx_prefill[tid] = [rng.randint(0, (1 << bits) - 1) for _ in range(n_w)]
            use_crc_here = (len(crc_decls) < 2) and (rng.random() < 0.45)
            if use_crc_here:
                cname = f"c{len(crc_decls)}"
                crc_decls.append(f"crc {cname} = crc16_usb on tx(thr{tid});")
            tbody = [
                "do {",
                "    pull;",
                f"    repeat {bits} {{ drive t{tid}_c=0; shift_out t{tid}_d{' crc' if use_crc_here else ''}; drive t{tid}_c=1; shift_in in{tid}; }}",
                f"    drive t{tid}_c=0; push;",
                "} while tx_not_empty;",
                "halt;",
            ]
        elif role == 2:
            # Hi-Z OE enable + toggle + delay + counter loop (+ optional RX CRC)
            pins_decl.append(f"t{tid}_b: uio[{p_a}] push_pull init=hiz;")
            pins_decl.append(f"t{tid}_p: uio[{p_b}] push_pull init=1;")
            nrep = rng.randint(2, 5)
            use_rx_crc = (len(crc_decls) < 2) and (rng.random() < 0.35)
            if use_rx_crc:
                cname = f"c{len(crc_decls)}"
                crc_decls.append(f"crc {cname} = crc15_can on rx(thr{tid});")
            tbody = [
                f"drive t{tid}_b={rng.randint(0, 1)}; enable_oe t{tid}_b;",
                f"repeat {nrep} {{ toggle t{tid}_b; shift_in in{tid}{' crc' if use_rx_crc else ''}; }}",
                f"delay {rng.randint(1, 3)} ticks;",
                f"drive t{tid}_p={rng.randint(0, 1)};",
                "push;",
                "halt;",
            ]
        elif role == 3:
            # Open-drain pulse + conditional branch on input pin
            pins_decl.append(f"t{tid}_od0: uio[{p_a}] open_drain init=hiz;")
            pins_decl.append(f"t{tid}_od1: uio[{p_b}] open_drain init=0;")
            tbody = [
                f"if pin_high in{tid} {{ drive t{tid}_od0=0; release t{tid}_od1; }} else {{ release t{tid}_od0; drive t{tid}_od1=0; }}",
                f"repeat 3 {{ shift_in in{tid}; }}",
                "push;",
                "halt;",
            ]
        else:
            # Counter X/Y loop + tristate + push
            pins_decl.append(f"t{tid}_a: uio[{p_a}] push_pull init=0;")
            pins_decl.append(f"t{tid}_b: uio[{p_b}] push_pull init=1;")
            tbody = [
                f"counter cx [X] = {rng.randint(1, 3)};",
                "do {",
                f"    toggle t{tid}_a; shift_in in{tid};",
                "} while dec_nz(cx);",
                "push;",
                f"tristate t{tid}_a;" if rng.random() < 0.5 else f"drive t{tid}_b={rng.randint(0, 1)};",
                "halt;",
            ]

        threads_src.append(
            f"    thread thr{tid} [mode=txrx, bits={bits}, order={order}] {{\n        "
            + "\n        ".join(tbody)
            + "\n    }"
        )

    wheel_str = ", ".join(str(x) for x in wheel)
    crc_block = "\n    ".join(crc_decls)
    src = (
        f"protocol Fuzz_{case_id} {{\n"
        f"    clock 60 MHz;\n"
        f"    wheel = [{wheel_str}];\n"
        f"    pins {{\n        " + "\n        ".join(pins_decl) + "\n    }\n"
        f"    {crc_block}\n"
        + "\n".join(threads_src)
        + "\n}\n"
    )
    return FuzzCase(
        case_id=case_id,
        family="D_multithread_wheels",
        seed=seed,
        source=src,
        tx_prefill=tx_prefill,
        ext_ui=ext_ui,
        wire_events=wire_events,
        spi_watch_pairs=spi_watch,
        run_clks=1600,
        use_superopt=use_superopt,
        wheel_label=wlabel,
    )


def _gen_family_e_superopt_timed(idx: int) -> FuzzCase:
    """Family E: Timed `at_rate` protocols & general protocols compiled with `superopt=True` AND baseline."""
    case_id = f"E_{idx:03d}"
    seed, rng = _case_rng(case_id)

    ext_ui = rng.randint(0, 0x1F)
    wire_events = [(0, 0, 0, 0, ext_ui)]
    sub = idx % 4
    spi_watch: List[Tuple[int, int]] = []
    tx_prefill: Dict[int, List[int]] = {}

    if sub == 0:
        # Timed SPI Master at 1..3 Mbps (single thread)
        rate = rng.choice([1_000_000, 1_500_000, 2_000_000, 3_000_000])
        order = rng.choice(["msb", "lsb"])
        n_bytes = rng.randint(1, 2)
        tx_prefill[0] = [rng.randint(0, 255) for _ in range(n_bytes)]
        spi_watch = [(0, 1)]
        src = f"""protocol Fuzz_{case_id} {{
    clock 60 MHz;
    bitrate {rate} bps;
    pins {{
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        miso: ui[0] input;
        csn:  uio[3] push_pull init=1;
    }}
    thread spi_m [mode=txrx, bits=8, order={order}] {{
        drive csn=0;
        do {{
            pull;
            repeat 8 {{
                at_rate bitrate {{
                    drive sclk=0; shift_out mosi;
                    drive sclk=1; shift_in miso;
                }}
            }}
            drive sclk=0;
            push;
        }} while tx_not_empty;
        drive csn=1;
        halt;
    }}
}}
"""
        run_clks = 2200
    elif sub == 1:
        # Timed NRZ TX + Open-Drain toggle multi-thread
        rate = rng.choice([1_000_000, 1_500_000, 2_000_000])
        tx_prefill[0] = [rng.randint(0, 255)]
        src = f"""protocol Fuzz_{case_id} {{
    clock 60 MHz;
    pins {{
        tx0: uio[0] push_pull init=0;
        od1: uio[2] open_drain init=hiz;
        p2:  uio[3] push_pull init=0;
        c1:  ui[1] input;
    }}
    thread nrz [mode=tx, bits=8, order=msb] {{
        pull;
        repeat 8 {{
            at_rate {rate} bps {{
                shift_out tx0;
            }}
        }}
        halt;
    }}
    thread aux [mode=txrx, bits=8, order=msb] {{
        drive od1=0;
        drive p2={rng.randint(0, 1)};
        repeat 4 {{ shift_in c1; }}
        push;
        {'release od1;' if rng.random() < 0.5 else 'drive od1=0;'}
        halt;
    }}
}}
"""
        run_clks = 1800
    elif sub == 2:
        # Timed open-drain bit-bang TX (I2C-like without external clock stretching stall)
        rate = rng.choice([400_000, 500_000, 1_000_000])
        tx_prefill[0] = [rng.randint(0, 255)]
        src = f"""protocol Fuzz_{case_id} {{
    clock 60 MHz;
    bitrate {rate} bps;
    pins {{
        sda: uio[0] open_drain init=hiz;
        scl: uio[1] open_drain init=hiz;
        ack: ui[2] input;
    }}
    thread od_m [mode=txrx, tx_bits=8, rx_bits=1, order=msb] {{
        drive sda=0; delay 1 ticks; drive scl=0;
        pull;
        repeat 8 {{
            at_rate bitrate {{
                drive scl=0; shift_out sda; release scl; drive scl=0;
            }}
        }}
        release sda; release scl; shift_in ack; drive scl=0; push;
        release scl; release sda;
        halt;
    }}
}}
"""
        run_clks = 2800
    else:
        # 2-thread concurrent timed SPI + stalling pull_wait thread under superopt!
        rate = rng.choice([1_500_000, 2_000_000])
        tx_prefill[0] = [rng.randint(0, 255)]
        spi_watch = [(0, 1)]
        stall_t1 = rng.random() < 0.6
        if not stall_t1:
            tx_prefill[1] = [rng.randint(0, 255)]
        src = f"""protocol Fuzz_{case_id} {{
    clock 60 MHz;
    pins {{
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        miso: ui[0] input;
        flag: uio[4] push_pull init=0;
        od_p: uio[5] open_drain init=hiz;
        in1:  ui[1] input;
    }}
    thread spi_t [mode=txrx, bits=8, order=msb] {{
        pull;
        repeat 8 {{
            at_rate {rate} bps {{
                drive sclk=0; shift_out mosi;
                drive sclk=1; shift_in miso;
            }}
        }}
        drive sclk=0; push;
        halt;
    }}
    thread wait_t [mode=txrx, bits=8, order=msb] {{
        drive flag=1;
        drive od_p=0;
        shift_in in1; push;
        pull_wait;
        drive flag=0; release od_p;
        halt;
    }}
}}
"""
        run_clks = 2000

    return FuzzCase(
        case_id=case_id,
        family="E_superopt_timed",
        seed=seed,
        source=src,
        tx_prefill=tx_prefill,
        ext_ui=ext_ui,
        wire_events=wire_events,
        spi_watch_pairs=spi_watch,
        run_clks=run_clks,
        use_superopt=True,
    )


def generate_fuzz_corpus(
    n_a: int = 140,
    n_b: int = 120,
    n_c: int = 100,
    n_d: int = 100,
    n_e: int = 80,
) -> List[FuzzCase]:
    """Generate deterministic corpus of 540 randomized `.bproto` test cases."""
    cases: List[FuzzCase] = []
    for i in range(n_a):
        cases.append(_gen_family_a_stalling_waits(i))
    for i in range(n_b):
        cases.append(_gen_family_b_bundling_shifts_crc(i))
    for i in range(n_c):
        cases.append(_gen_family_c_control_flow(i))
    for i in range(n_d):
        cases.append(_gen_family_d_multithread_wheels(i))
    for i in range(n_e):
        cases.append(_gen_family_e_superopt_timed(i))
    return cases


# =============================================================================
# PART 4: DIFFERENTIAL EVALUATION ENGINE (COMPILER + LIVE RTL vs INTERPRETER)
# =============================================================================
def _compare_ref_and_rtl(
    case: FuzzCase,
    ref: RefOutcome,
    rtl: Dict[str, Any],
    mode_tag: str,
) -> List[str]:
    """Compare every observable between independent `.bproto` interpreter and live frozen RTL."""
    errs: List[str] = []

    if rtl["od_viol"] != 0:
        errs.append(f"[{mode_tag}] open-drain safety violation: od_viol={rtl['od_viol']}")
    if rtl["cont_viol"] != 0:
        errs.append(f"[{mode_tag}] bus contention violation: cont_viol={rtl['cont_viol']}")
    if rtl["pin_od_mask"] != ref.pin_od_mask:
        errs.append(
            f"[{mode_tag}] CSR_PIN_OD_MASK mismatch: rtl=0x{rtl['pin_od_mask']:02x} != ref=0x{ref.pin_od_mask:02x}"
        )
    if rtl["final_oe"] != ref.uio_oe_mask:
        errs.append(
            f"[{mode_tag}] final uio_oe mismatch: rtl=0x{rtl['final_oe']:02x} != ref=0x{ref.uio_oe_mask:02x}"
        )
    rtl_driven_high = rtl["final_out"] & rtl["final_oe"]
    if rtl_driven_high != ref.uio_driven_high_mask:
        errs.append(
            f"[{mode_tag}] final driven-high (uio_out & uio_oe) mismatch: "
            f"rtl=0x{rtl_driven_high:02x} != ref=0x{ref.uio_driven_high_mask:02x}"
        )
    if rtl["final_uo"] != ref.uo_out_mask:
        errs.append(
            f"[{mode_tag}] final uo_out[5:0] mismatch: rtl=0x{rtl['final_uo']:02x} != ref=0x{ref.uo_out_mask:02x}"
        )

    for tid, rth in sorted(ref.threads.items()):
        t_rtl = rtl["threads"].get(tid)
        if t_rtl is None:
            errs.append(f"[{mode_tag}] T{tid}: missing in RTL readback")
            continue
        if t_rtl["halted"] != rth.halted:
            errs.append(f"[{mode_tag}] T{tid} halted mismatch: rtl={t_rtl['halted']} != ref={rth.halted}")
        if rth.stalled and not t_rtl["running"]:
            errs.append(f"[{mode_tag}] T{tid} expected stalled-running ({rth.stall_reason}), got running=False")
        if t_rtl["rx_fill"] != rth.rx_fill:
            errs.append(f"[{mode_tag}] T{tid} rx_fill mismatch: rtl={t_rtl['rx_fill']} != ref={rth.rx_fill}")
        if t_rtl["rx_words"] != rth.rx_words:
            errs.append(
                f"[{mode_tag}] T{tid} rx_words mismatch: "
                f"rtl={[hex(w) for w in t_rtl['rx_words']]} != ref={[hex(w) for w in rth.rx_words]}"
            )
        if t_rtl["tx_remaining"] != rth.tx_remaining:
            errs.append(
                f"[{mode_tag}] T{tid} tx_remaining mismatch: rtl={t_rtl['tx_remaining']} != ref={rth.tx_remaining}"
            )
        if t_rtl["rx_cnt"] != rth.rx_cnt:
            errs.append(f"[{mode_tag}] T{tid} rx_cnt mismatch: rtl={t_rtl['rx_cnt']} != ref={rth.rx_cnt}")
        if t_rtl["tx_cnt"] != rth.tx_cnt:
            errs.append(f"[{mode_tag}] T{tid} tx_cnt mismatch: rtl={t_rtl['tx_cnt']} != ref={rth.tx_cnt}")

    for cidx, want_crc in sorted(ref.crc_values.items()):
        got_crc = rtl["crc_values"].get(cidx)
        if got_crc != want_crc:
            errs.append(
                f"[{mode_tag}] CRC{cidx} value mismatch: rtl=0x{got_crc:08x} != ref=0x{want_crc:08x}"
                if got_crc is not None
                else f"[{mode_tag}] CRC{cidx} missing in RTL readback"
            )

    for pair, want_bits in sorted(ref.spi_tx_bits.items()):
        if want_bits:
            got_bits = decode_spi_bits_from_trace(rtl["trace"], pair[0], pair[1])
            if got_bits != want_bits:
                errs.append(
                    f"[{mode_tag}] SPI trace bits on (mosi=uio[{pair[0]}], sclk=uio[{pair[1]}]) mismatch: "
                    f"rtl={got_bits} != ref={want_bits}"
                )

    return errs


def evaluate_fuzz_case(case: FuzzCase, vvp_path_str: str) -> Dict[str, Any]:
    """Compile (baseline + optional superopt), simulate on live RTL, and diff against independent interpreter."""
    from v02.compiler import SuperoptConfig, compile_protocol

    vvp_path = Path(vvp_path_str)
    t0 = time.monotonic()

    ref = interpret_bproto(
        case.source,
        tx_prefill=case.tx_prefill,
        ext_ui=case.ext_ui,
        ext_uio_oe=case.ext_uio_oe,
        ext_uio_val=case.ext_uio_val,
        ext_uio_low=case.ext_uio_low,
        edge_events=case.edge_events,
        spi_watch_pairs=case.spi_watch_pairs,
    )

    modes: List[Tuple[str, bool]] = [("baseline", False)]
    if case.use_superopt:
        modes.append(("superopt", True))

    all_errors: List[str] = []
    disasms: Dict[str, Dict[int, List[str]]] = {}
    wheels_used: Dict[str, List[int]] = {}
    so_cfg = SuperoptConfig(
        max_wheels=16,
        max_divs_per_thread=6,
        monte_carlo_trials=20,
        time_budget_s=2.0,
        hw_rev="v0.4",
    )

    for mode_tag, use_so in modes:
        try:
            compiled = compile_protocol(
                case.source,
                superopt=use_so,
                superopt_config=so_cfg if use_so else None,
            )
        except Exception as exc:
            all_errors.append(f"[{mode_tag}] compile_protocol raised {type(exc).__name__}: {exc}")
            continue

        wheels_used[mode_tag] = list(compiled.wheel)
        disasms[mode_tag] = {tid: list(tb.disassembly) for tid, tb in compiled.threads.items()}

        rtl = run_compiled_on_frozen_rtl(
            compiled,
            vvp_path=vvp_path,
            run_clks=case.run_clks,
            tx_prefill=case.tx_prefill,
            wire_events=case.wire_events,
            od_mask=ref.pin_od_mask,
            trace_mask=0xFF,
        )
        errs = _compare_ref_and_rtl(case, ref, rtl, mode_tag)
        all_errors.extend(errs)

    elapsed = time.monotonic() - t0
    return {
        "case_id": case.case_id,
        "family": case.family,
        "seed": case.seed,
        "wheel_label": case.wheel_label,
        "use_superopt": case.use_superopt,
        "passed": len(all_errors) == 0,
        "errors": all_errors,
        "wheels_used": wheels_used,
        "elapsed_s": round(elapsed, 4),
        "source": case.source if all_errors else None,
        "disassembly": disasms if all_errors else None,
    }


# =============================================================================
# PART 5: 3/3 NEGATIVE-CONTROL SELF-CHECK (IN-MEMORY FAULT INJECTION)
# =============================================================================
def run_negative_controls(vvp_path: Path) -> Dict[str, Any]:
    """Inject 3 deliberate in-memory compiler faults and verify our fuzzer catches 3/3."""
    from v02.compiler import ir as comp_ir
    from v02.compiler import scheduler as comp_sched

    controls: List[Dict[str, Any]] = []

    # Control 1: Remove FLOW_PULL_WAIT from `_is_stalling_wait_op`
    case1 = FuzzCase(
        case_id="NEG_CTRL_1_PULL_WAIT",
        family="negative_control",
        seed=1,
        source="""protocol NegCtrl1 {
    clock 60 MHz;
    pins { a: uio[0] push_pull init=0; c: ui[0] input; }
    thread t0 [mode=txrx, bits=8, order=msb] {
        drive a=1;
        shift_in c;
        push;
        pull_wait;
        halt;
    }
}
""",
        wire_events=[(0, 0, 0, 0, 1)],
        ext_ui=1,
        run_clks=600,
    )
    orig_is_wait = comp_sched._is_stalling_wait_op
    try:
        comp_sched._is_stalling_wait_op = (
            lambda op: False if op.op == "FLOW_PULL_WAIT" else orig_is_wait(op)
        )
        res1 = evaluate_fuzz_case(case1, str(vvp_path))
    finally:
        comp_sched._is_stalling_wait_op = orig_is_wait
    controls.append(
        {
            "name": "remove_FLOW_PULL_WAIT_from_is_stalling_wait_op",
            "caught": not res1["passed"],
            "errors": res1["errors"],
        }
    )

    # Control 2: Drop OE enable (`OE_L0_DRV` / `OE_L1_DRV` -> `OE_KEEP`) during DAG packing
    case2 = FuzzCase(
        case_id="NEG_CTRL_2_DROP_OE",
        family="negative_control",
        seed=2,
        source="""protocol NegCtrl2 {
    clock 60 MHz;
    pins { b: uio[1] push_pull init=hiz; }
    thread t0 [mode=txrx, bits=8, order=msb] {
        drive b=1;
        enable_oe b;
        halt;
    }
}
""",
        wire_events=[(0, 0, 0, 0, 0)],
        run_clks=600,
    )
    orig_apply_op = comp_sched.VliwBundle.apply_op

    def _faulty_apply_op(self: Any, op: Any) -> None:
        orig_apply_op(self, op)
        if self.oe in ("OE_L0_DRV", "OE_L1_DRV"):
            self.oe = "OE_KEEP"

    try:
        comp_sched.VliwBundle.apply_op = _faulty_apply_op  # type: ignore[method-assign]
        res2 = evaluate_fuzz_case(case2, str(vvp_path))
    finally:
        comp_sched.VliwBundle.apply_op = orig_apply_op  # type: ignore[method-assign]
    controls.append(
        {
            "name": "drop_OE_DRV_in_VliwBundle_apply_op",
            "caught": not res2["passed"],
            "errors": res2["errors"],
        }
    )

    # Control 3: Flip drive polarity (`val ^ 1`) in `_ThreadLowerer._emit_drive`
    case3 = FuzzCase(
        case_id="NEG_CTRL_3_FLIP_DRIVE",
        family="negative_control",
        seed=3,
        source="""protocol NegCtrl3 {
    clock 60 MHz;
    pins { a: uio[0] push_pull init=0; }
    thread t0 [mode=txrx, bits=8, order=msb] {
        drive a=1;
        halt;
    }
}
""",
        wire_events=[(0, 0, 0, 0, 0)],
        run_clks=600,
    )
    orig_emit_drive = comp_ir._ThreadLowerer._emit_drive

    def _faulty_emit_drive(self: Any, pin_name: str, val: int, loc: Any, duration: Any = None) -> Any:
        return orig_emit_drive(self, pin_name, val ^ 1, loc, duration)

    try:
        comp_ir._ThreadLowerer._emit_drive = _faulty_emit_drive  # type: ignore[method-assign]
        res3 = evaluate_fuzz_case(case3, str(vvp_path))
    finally:
        comp_ir._ThreadLowerer._emit_drive = orig_emit_drive  # type: ignore[method-assign]
    controls.append(
        {
            "name": "flip_drive_polarity_in_emit_drive",
            "caught": not res3["passed"],
            "errors": res3["errors"],
        }
    )

    caught_cnt = sum(1 for c in controls if c["caught"])
    return {
        "total": len(controls),
        "caught": caught_cnt,
        "all_caught": caught_cnt == len(controls),
        "controls": controls,
    }


# =============================================================================
# PART 6: FULL CAMPAIGN RUNNER & JSON SUMMARY WRITER
# =============================================================================
def run_campaign(
    cases: Sequence[FuzzCase],
    *,
    workers: int = 4,
    write_json: bool = False,
) -> Dict[str, Any]:
    vvp_path = ensure_diff_fuzz_vvp()
    t0 = time.monotonic()

    results: List[Dict[str, Any]] = []
    if workers <= 1:
        for c in cases:
            results.append(evaluate_fuzz_case(c, str(vvp_path)))
    else:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            futs = {ex.submit(evaluate_fuzz_case, c, str(vvp_path)): c.case_id for c in cases}
            for fut in as_completed(futs):
                results.append(fut.result())
    results.sort(key=lambda r: r["case_id"])

    neg_ctrl = run_negative_controls(vvp_path)
    total_elapsed = time.monotonic() - t0

    by_family: Dict[str, Dict[str, int]] = {}
    failures: List[Dict[str, Any]] = []
    superopt_runs = 0
    for r in results:
        fam = r["family"]
        st = by_family.setdefault(fam, {"total": 0, "passed": 0, "failed": 0})
        st["total"] += 1
        if r["use_superopt"]:
            superopt_runs += 1
        if r["passed"]:
            st["passed"] += 1
        else:
            st["failed"] += 1
            failures.append(r)

    summary = {
        "suite": "bproto_rtl_diff_fuzzer_v041",
        "rtl_target": "tt_um_lucasew0_braavos_v02 (frozen v0.4.1 + IHP 512x16 SRAM)",
        "total_cases": len(results),
        "total_rtl_simulations": len(results) + superopt_runs,
        "superopt_cases": superopt_runs,
        "passed": sum(1 for r in results if r["passed"]),
        "failed": len(failures),
        "elapsed_s": round(total_elapsed, 3),
        "workers": workers,
        "by_family": by_family,
        "negative_controls": neg_ctrl,
        "failures": failures,
    }

    if write_json:
        RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
        RESULTS_JSON.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    return summary


# =============================================================================
# PART 7: PYTEST ENTRYPOINTS
# =============================================================================
def test_negative_controls_3_of_3() -> None:
    """Verify the differential fuzzer catches 3/3 deliberately injected compiler faults."""
    vvp_path = ensure_diff_fuzz_vvp()
    nc = run_negative_controls(vvp_path)
    assert nc["all_caught"], f"Negative controls failed: {nc}"
    assert nc["caught"] == 3 and nc["total"] == 3


def test_bproto_rtl_diff_fuzz_subset() -> None:
    """Fast stratified differential fuzz subset across all 5 families (baseline + superopt)."""
    cases = generate_fuzz_corpus(n_a=12, n_b=12, n_c=8, n_d=8, n_e=6)
    summary = run_campaign(cases, workers=min(4, os.cpu_count() or 2), write_json=False)
    assert summary["negative_controls"]["all_caught"]
    assert summary["failed"] == 0, (
        f"{summary['failed']}/{summary['total_cases']} differential mismatches:\n"
        + "\n".join(f"  {f['case_id']}: {f['errors']}" for f in summary["failures"][:10])
    )


@pytest.mark.parametrize("wait_stmt", ["pull_wait;", "wait_tx; pull;", "wait_high c;"])
def test_regression_crc_init_before_stalling_wait(wait_stmt: str) -> None:
    """Minimal live-RTL reproducer: `crc_init;` preceding a stalling wait must commit before stall."""
    vvp_path = ensure_diff_fuzz_vvp()
    case = FuzzCase(
        case_id=f"REG_CRC_INIT_{wait_stmt}",
        family="regression",
        seed=0,
        source=f"""protocol RegCrcInitWait {{
    clock 60 MHz;
    pins {{ a: uio[0] push_pull init=0; c: ui[0] input; }}
    crc c0 {{ width=16; poly=0x1021; init=0xABCD; reflect=false; tap=tx(t0); }}
    thread t0 [mode=txrx, bits=8, order=msb] {{
        pull;
        shift_out a crc;
        crc_init;
        {wait_stmt}
        halt;
    }}
}}
""",
        tx_prefill={0: [0xFF]},
        ext_ui=0,
        wire_events=[(0, 0, 0, 0, 0)],
        run_clks=600,
    )
    res = evaluate_fuzz_case(case, str(vvp_path))
    assert res["passed"], f"CRC_INIT before wait failed on live RTL: {res['errors']}"


@pytest.mark.parametrize("wait_stmt", ["pull_wait;", "wait_tx; pull;", "wait_low c;"])
def test_regression_rx_clear_before_stalling_wait(wait_stmt: str) -> None:
    """Minimal live-RTL reproducer: `rx_clear;` preceding a stalling wait must commit before stall."""
    vvp_path = ensure_diff_fuzz_vvp()
    case = FuzzCase(
        case_id=f"REG_RX_CLR_{wait_stmt}",
        family="regression",
        seed=0,
        source=f"""protocol RegRxClrWait {{
    clock 60 MHz;
    pins {{ a: uio[0] push_pull init=0; c: ui[0] input; }}
    thread t0 [mode=txrx, bits=8, order=msb] {{
        shift_in c;
        rx_clear;
        {wait_stmt}
        halt;
    }}
}}
""",
        ext_ui=1,
        wire_events=[(0, 0, 0, 0, 1)],
        run_clks=600,
    )
    res = evaluate_fuzz_case(case, str(vvp_path))
    assert res["passed"], f"RX_CLR before wait failed on live RTL: {res['errors']}"


if __name__ == "__main__":
    n_workers = min(4, os.cpu_count() or 4)
    corpus = generate_fuzz_corpus(n_a=140, n_b=120, n_c=100, n_d=100, n_e=80)
    print(f"Running BRAAVOS v0.4.1 .bproto -> Live-RTL differential fuzzer: {len(corpus)} cases on {n_workers} workers...")
    out = run_campaign(corpus, workers=n_workers, write_json=True)
    print(
        f"Done in {out['elapsed_s']:.2f}s | "
        f"passed={out['passed']}/{out['total_cases']} failed={out['failed']} | "
        f"RTL sims={out['total_rtl_simulations']} (superopt={out['superopt_cases']}) | "
        f"neg_ctrl={out['negative_controls']['caught']}/{out['negative_controls']['total']}"
    )
    for fam, st in sorted(out["by_family"].items()):
        print(f"  {fam:24s}: {st['passed']}/{st['total']} passed ({st['failed']} failed)")
    if out["failures"]:
        print("\nDiscovered differential failures:")
        for f in out["failures"][:20]:
            print(f"  {f['case_id']} ({f['family']}): {f['errors']}")
    sys.exit(0 if (out["failed"] == 0 and out["negative_controls"]["all_caught"]) else 1)
