"""
BRAAVOS v0.2 Hybrid — 32-bit VLIW Assembler.

Supports symbolic labels, parallel VLIW slot specification (tx, rx, oe, ss, crc,
flow, dly, imm), and clean helper methods for zero-overhead RPT, JFLAG, JPIN, WAIT,
and multi-word 16-bit host SPI upload streams.
"""

from __future__ import annotations

import os
import sys
from typing import Dict, List, Optional, Tuple, Union

_SW_DIR = os.path.dirname(os.path.abspath(__file__))
_SPEC_DIR = os.path.join(os.path.dirname(_SW_DIR), "spec")
if _SPEC_DIR not in sys.path:
    sys.path.insert(0, _SPEC_DIR)
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402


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

    def __init__(self, origin: int = 0):
        self.origin = origin
        self.labels: Dict[str, int] = {}
        self._items: List[dict] = []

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
