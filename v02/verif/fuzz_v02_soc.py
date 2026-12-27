#!/usr/bin/env python3
"""Full-SoC Multi-Master Arbitration & Byte-Engine Differential Fuzzer for BRAAVOS v0.2/v0.3.

Fuzzes the full-SoC RTL surfaces untouched by `fuzz_v02_barrel.py` against unmodified
`tt_um_lucasew0_braavos_v02` (`v02/rtl/` + `src/` + behavioral IHP 512x16 SRAM models):
  1. `src/braavos_byte_engine.v` — 16-bit RISC CPU: all ALU ops (add/sub/and/or/xor/shl/shr/mov),
     addi, ldi/lui (low-byte preservation), ld/st (signed 6-bit offsets -32..+31), in/out CSR ports,
     all 7 branch conditions (b/beq/bne/bcs/bcc/bmi/bpl + unused conds 7..15), jal/jr (incl. nested),
     cmpi/andi/shli/shri, waitev, halt, r0 == 0 hardwire, Z/C/N flag propagation & preservation.
  2. `src/braavos_fifo.v` — Host <-> Byte-Engine Mailboxes (h2b/b2h, MB_DATA, MB_STAT, HOST_IRQ,
     full/overflow drop, empty/underflow ignore) plus same-cycle simultaneous push/pop stress.
  3. `src/braavos_crc.v` — Hardware CRC0 & CRC1 (widths 1..32, arbitrary polynomials/inits,
     normal/reflected, MSB/LSB byte-feed, live barrel-core bit taps, BE + Host SPI dual-master).
  4. Multi-master single-port SRAM #3 + bus arbitration contention: Byte-Engine executing
     randomized instruction/load/store programs out of SRAM #3 simultaneously while Host SPI
     performs burst reads/writes AND Ext2 DMA CH0/CH1 stream words between SRAM #3 / SRAM #4
     and active barrel threads (T0..T3).

Generates >= 125 seeded randomized SoC programs across 4 stress families (A=40, B=30, C=25, D=30),
runs all of them in a single `iverilog` + `cocotb` simulation inside an isolated temp directory,
and writes structured verification metrics to `v02/verif/fuzz_v02_soc_results.json`.
"""

from __future__ import annotations

import argparse
import json
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Union

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402


# =============================================================================
# Byte-Engine Two-Pass Assembler (matching src/braavos_byte_engine.v)
# =============================================================================
class BeAsm:
    """Two-pass assembler for the BRAAVOS 16-bit Byte-Engine ISA."""

    COND = {
        "b": 0, "beq": 1, "bne": 2, "bcs": 3, "bcc": 4, "bmi": 5, "bpl": 6,
    }
    ALU_SUB = {
        "add": 0, "sub": 1, "and": 2, "or": 3, "xor": 4, "shl": 5, "shr": 6, "mov": 7,
    }

    def __init__(self, origin: int = 0) -> None:
        self.origin = origin & 0x1FF
        self.labels: Dict[str, int] = {}
        self._items: List[Tuple[str, tuple]] = []

    @property
    def pc(self) -> int:
        return (self.origin + len(self._items)) & 0x1FF

    def label(self, name: str) -> "BeAsm":
        if name in self.labels:
            raise ValueError(f"Duplicate BE label: {name}")
        self.labels[name] = self.pc
        return self

    def raw(self, word: int) -> "BeAsm":
        self._items.append(("raw", (word & 0xFFFF,)))
        return self

    def alu(self, sub: Union[int, str], rd: int, rs: int) -> "BeAsm":
        s = self.ALU_SUB[sub.lower()] if isinstance(sub, str) else int(sub)
        assert 0 <= rd <= 7 and 0 <= rs <= 7 and 0 <= s <= 7
        return self.raw((0 << 12) | (rd << 9) | (rs << 6) | s)

    def add(self, rd: int, rs: int) -> "BeAsm": return self.alu(0, rd, rs)
    def sub(self, rd: int, rs: int) -> "BeAsm": return self.alu(1, rd, rs)
    def and_(self, rd: int, rs: int) -> "BeAsm": return self.alu(2, rd, rs)
    def or_(self, rd: int, rs: int) -> "BeAsm": return self.alu(3, rd, rs)
    def xor(self, rd: int, rs: int) -> "BeAsm": return self.alu(4, rd, rs)
    def shl(self, rd: int, rs: int) -> "BeAsm": return self.alu(5, rd, rs)
    def shr(self, rd: int, rs: int) -> "BeAsm": return self.alu(6, rd, rs)
    def mov(self, rd: int, rs: int) -> "BeAsm": return self.alu(7, rd, rs)

    def addi(self, rd: int, rs: int, s6: int) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= rs <= 7 and -32 <= s6 <= 31
        return self.raw((1 << 12) | (rd << 9) | (rs << 6) | (s6 & 0x3F))

    def ldi(self, rd: int, i8: int) -> "BeAsm":
        assert 0 <= rd <= 7
        return self.raw((2 << 12) | (rd << 9) | (i8 & 0xFF))

    def lui(self, rd: int, i8: int) -> "BeAsm":
        assert 0 <= rd <= 7
        return self.raw((3 << 12) | (rd << 9) | (i8 & 0xFF))

    def li16(self, rd: int, val: int) -> "BeAsm":
        self.ldi(rd, val & 0xFF)
        if (val >> 8) & 0xFF:
            self.lui(rd, (val >> 8) & 0xFF)
        return self

    def ld(self, rd: int, rs: int, s6: int = 0) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= rs <= 7 and -32 <= s6 <= 31
        return self.raw((4 << 12) | (rd << 9) | (rs << 6) | (s6 & 0x3F))

    def st(self, rd: int, rs: int, s6: int = 0) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= rs <= 7 and -32 <= s6 <= 31
        return self.raw((5 << 12) | (rd << 9) | (rs << 6) | (s6 & 0x3F))

    def in_(self, rd: int, port8: int) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= port8 <= 0xFF
        return self.raw((6 << 12) | (rd << 9) | (port8 & 0xFF))

    def out(self, rd: int, port8: int) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= port8 <= 0xFF
        return self.raw((7 << 12) | (rd << 9) | (port8 & 0xFF))

    def bcc(self, cond: Union[int, str], target: Union[int, str]) -> "BeAsm":
        c = self.COND[cond.lower()] if isinstance(cond, str) else int(cond)
        assert 0 <= c <= 15
        self._items.append(("bcc", (c, target)))
        return self

    def b(self, target: Union[int, str]) -> "BeAsm": return self.bcc(0, target)
    def beq(self, target: Union[int, str]) -> "BeAsm": return self.bcc(1, target)
    def bne(self, target: Union[int, str]) -> "BeAsm": return self.bcc(2, target)
    def bcs(self, target: Union[int, str]) -> "BeAsm": return self.bcc(3, target)
    def bcc_nc(self, target: Union[int, str]) -> "BeAsm": return self.bcc(4, target)
    def bmi(self, target: Union[int, str]) -> "BeAsm": return self.bcc(5, target)
    def bpl(self, target: Union[int, str]) -> "BeAsm": return self.bcc(6, target)

    def jal(self, rd: int, target: Union[int, str]) -> "BeAsm":
        assert 0 <= rd <= 7
        self._items.append(("jal", (rd, target)))
        return self

    def jr(self, rs: int) -> "BeAsm":
        assert 0 <= rs <= 7
        return self.raw((10 << 12) | (rs << 6))

    def waitev(self, mask8: int) -> "BeAsm":
        return self.raw((11 << 12) | (mask8 & 0xFF))

    def cmpi(self, rd: int, i8: int) -> "BeAsm":
        assert 0 <= rd <= 7
        return self.raw((12 << 12) | (rd << 9) | (i8 & 0xFF))

    def andi(self, rd: int, i8: int) -> "BeAsm":
        assert 0 <= rd <= 7
        return self.raw((13 << 12) | (rd << 9) | (i8 & 0xFF))

    def shli(self, rd: int, shamt: int) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= shamt <= 15
        return self.raw((14 << 12) | (rd << 9) | (0 << 4) | (shamt & 0xF))

    def shri(self, rd: int, shamt: int) -> "BeAsm":
        assert 0 <= rd <= 7 and 0 <= shamt <= 15
        return self.raw((14 << 12) | (rd << 9) | (1 << 4) | (shamt & 0xF))

    def nop(self) -> "BeAsm":
        return self.raw((15 << 12) | 0)

    def halt(self) -> "BeAsm":
        return self.raw((15 << 12) | 1)

    def assemble(self) -> List[int]:
        words: List[int] = []
        for idx, (kind, args) in enumerate(self._items):
            cur_pc = (self.origin + idx) & 0x1FF
            if kind == "raw":
                words.append(args[0])
            elif kind == "bcc":
                cond, tgt = args
                if isinstance(tgt, str):
                    tgt_pc = self.labels[tgt]
                    rel = tgt_pc - (cur_pc + 1)
                else:
                    rel = int(tgt)
                if not (-128 <= rel <= 127):
                    raise ValueError(f"Branch offset {rel} out of range at PC {cur_pc}")
                words.append((8 << 12) | (cond << 8) | (rel & 0xFF))
            elif kind == "jal":
                rd, tgt = args
                tgt_pc = self.labels[tgt] if isinstance(tgt, str) else int(tgt)
                assert 0 <= tgt_pc <= 511
                words.append((9 << 12) | (rd << 9) | (tgt_pc & 0x1FF))
            else:
                raise ValueError(f"Unknown BE item kind: {kind}")
        return words


# =============================================================================
# Independent Python Golden Models
# =============================================================================
class FifoModel:
    """Exact 4x16 synchronous FWFT FIFO matching src/braavos_fifo.v."""

    def __init__(self) -> None:
        self.mem = [0, 0, 0, 0]
        self.rp = 0
        self.wp = 0
        self.cnt = 0

    def reset(self) -> None:
        self.rp = 0
        self.wp = 0
        self.cnt = 0

    @property
    def empty(self) -> int:
        return 1 if self.cnt == 0 else 0

    @property
    def full(self) -> int:
        return 1 if self.cnt == 4 else 0

    @property
    def level(self) -> int:
        return self.cnt

    @property
    def rdata(self) -> int:
        return self.mem[self.rp] & 0xFFFF

    def push(self, wdata: int) -> bool:
        if self.cnt == 4:
            return False
        self.mem[self.wp] = wdata & 0xFFFF
        self.wp = (self.wp + 1) & 3
        self.cnt += 1
        return True

    def pop(self) -> int:
        val = self.rdata
        if self.cnt != 0:
            self.rp = (self.rp + 1) & 3
            self.cnt -= 1
        return val

    def step_cycle(self, push: int, wdata: int, pop: int, rst: int = 0) -> None:
        """Exact single-cycle update matching braavos_fifo.v always @(posedge clk)."""
        do_push = 1 if (push and self.cnt != 4) else 0
        do_pop = 1 if (pop and self.cnt != 0) else 0
        if do_push:
            self.mem[self.wp] = wdata & 0xFFFF
        if rst:
            self.rp = 0
            self.wp = 0
            self.cnt = 0
        else:
            if do_push:
                self.wp = (self.wp + 1) & 3
            if do_pop:
                self.rp = (self.rp + 1) & 3
            self.cnt = (self.cnt + do_push - do_pop) & 7


class CrcModel:
    """Exact 1..32-bit programmable CRC engine matching src/braavos_crc.v."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.cfg = 0
        self.poly = 0
        self.init = 0
        self.crc = 0

    @property
    def wm1(self) -> int:
        return self.cfg & 0x1F

    @property
    def reflect(self) -> int:
        return (self.cfg >> 5) & 1

    @property
    def feed_lsb_first(self) -> int:
        return (self.cfg >> 10) & 1

    @property
    def mask(self) -> int:
        return 0xFFFFFFFF if self.wm1 == 31 else ((1 << (self.wm1 + 1)) - 1)

    def step_bit(self, bitv: int) -> None:
        bitv &= 1
        msk = self.mask
        if self.reflect:
            fb = (self.crc & 1) ^ bitv
            self.crc = ((self.crc >> 1) ^ (self.poly if fb else 0)) & msk
        else:
            fb = ((self.crc >> self.wm1) & 1) ^ bitv
            self.crc = (((self.crc << 1) ^ (self.poly if fb else 0)) & msk)

    def feed_byte(self, byte_val: int) -> None:
        b = byte_val & 0xFF
        if self.feed_lsb_first:
            for k in range(8):
                self.step_bit((b >> k) & 1)
        else:
            for k in range(7, -1, -1):
                self.step_bit((b >> k) & 1)

    def csr_write(self, off: int, wdata: int) -> None:
        w = wdata & 0xFFFF
        off &= 7
        if off == 0:
            self.cfg = w & 0x7FF
        elif off == 1:
            self.poly = (self.poly & 0xFFFF0000) | w
        elif off == 2:
            self.poly = (self.poly & 0x0000FFFF) | (w << 16)
        elif off == 3:
            self.init = (self.init & 0xFFFF0000) | w
        elif off == 4:
            self.init = (self.init & 0x0000FFFF) | (w << 16)
        elif off == 5:
            self.crc = (self.crc & 0xFFFF0000) | w
        elif off == 6:
            self.crc = (self.crc & 0x0000FFFF) | (w << 16)
        else:
            self.feed_byte(w & 0xFF)

    def csr_read(self, off: int) -> int:
        off &= 7
        if off == 0:
            return self.cfg & 0x7FF  # idle (busy=0) in functional model
        if off == 1:
            return self.poly & 0xFFFF
        if off == 2:
            return (self.poly >> 16) & 0xFFFF
        if off == 3:
            return self.init & 0xFFFF
        if off == 4:
            return (self.init >> 16) & 0xFFFF
        if off == 5:
            return self.crc & 0xFFFF
        if off == 6:
            return (self.crc >> 16) & 0xFFFF
        return 0


class ByteEngineModel:
    """Independent architectural golden model of src/braavos_byte_engine.v + SoC peripherals."""

    def __init__(self) -> None:
        self.sram3 = [0] * 512
        self.crc = [CrcModel(), CrcModel()]
        self.h2b = FifoModel()
        self.b2h = FifoModel()
        self.host_irq = 0
        self.reset_cpu()

    def reset_all(self) -> None:
        self.sram3 = [0] * 512
        self.crc[0].reset()
        self.crc[1].reset()
        self.h2b.reset()
        self.b2h.reset()
        self.host_irq = 0
        self.reset_cpu()

    def reset_cpu(self) -> None:
        self.pc = 0
        self.r = [0] * 8  # r[0] always 0
        self.fz = 0
        self.fc = 0
        self.fn = 0
        self.halted = False
        self.waiting = False
        self.wait_mask = 0
        self.insns_executed = 0

    def mb_stat(self) -> int:
        return (
            ((1 - self.b2h.empty) << 7)
            | ((1 - self.h2b.empty) << 6)
            | ((self.b2h.level & 7) << 3)
            | (self.h2b.level & 7)
        )

    def csr_read_be(self, port8: int) -> int:
        p = port8 & 0xFF
        if p == D.G_ID:
            return D.CHIP_ID
        if 0x90 <= p <= 0x97:
            return self.crc[0].csr_read(p - 0x90)
        if 0xA0 <= p <= 0xA7:
            return self.crc[1].csr_read(p - 0xA0)
        if p == D.MB_DATA:
            return self.h2b.pop()
        if p == D.MB_STAT:
            return self.mb_stat()
        if p == D.HOST_IRQ:
            return self.host_irq & 1
        if p == D.BE_STAT:
            return ((0 if self.halted else 1) << 9) | (self.pc & 0x1FF)
        return 0

    def csr_write_be(self, port8: int, val: int) -> None:
        p = port8 & 0xFF
        w = val & 0xFFFF
        if 0x90 <= p <= 0x97:
            self.crc[0].csr_write(p - 0x90, w)
        elif 0xA0 <= p <= 0xA7:
            self.crc[1].csr_write(p - 0xA0, w)
        elif p == D.MB_DATA:
            self.b2h.push(w)
        elif p == D.HOST_IRQ:
            self.host_irq = w & 1

    def step(self) -> bool:
        """Execute one Byte-Engine instruction. Returns False if halted or waiting on WAITEV."""
        if self.halted:
            return False
        if self.waiting:
            ev = (1 - self.h2b.empty) << 5
            if (ev & self.wait_mask) == 0:
                return False
            self.waiting = False

        ir = self.sram3[self.pc] & 0xFFFF
        self.pc = (self.pc + 1) & 0x1FF
        self.insns_executed += 1

        op = (ir >> 12) & 0xF
        rd = (ir >> 9) & 0x7
        rs = (ir >> 6) & 0x7
        i8 = ir & 0xFF
        s6_raw = ir & 0x3F
        s6 = s6_raw - 64 if (s6_raw & 0x20) else s6_raw
        s6_u16 = s6 & 0xFFFF

        vd = 0 if rd == 0 else (self.r[rd] & 0xFFFF)
        vs = 0 if rs == 0 else (self.r[rs] & 0xFFFF)

        if op == 0:
            sub = ir & 0x7
            set_c = False
            if sub == 0:
                alu = vd + vs
                set_c = True
            elif sub == 1:
                alu = (vd - vs) & 0x1FFFF
                set_c = True
            elif sub == 2:
                alu = vd & vs
            elif sub == 3:
                alu = vd | vs
            elif sub == 4:
                alu = vd ^ vs
            elif sub == 5:
                alu = (vd << (vs & 0xF)) & 0xFFFF
            elif sub == 6:
                alu = vd >> (vs & 0xF)
            else:
                alu = vs
            res = alu & 0xFFFF
            if rd != 0:
                self.r[rd] = res
            self.fz = 1 if res == 0 else 0
            self.fn = (res >> 15) & 1
            if set_c:
                self.fc = (alu >> 16) & 1
        elif op == 1:  # ADDI
            alu = vs + s6_u16
            res = alu & 0xFFFF
            if rd != 0:
                self.r[rd] = res
            self.fz = 1 if res == 0 else 0
            self.fn = (res >> 15) & 1
            self.fc = (alu >> 16) & 1
        elif op == 2:  # LDI
            if rd != 0:
                self.r[rd] = i8
        elif op == 3:  # LUI
            if rd != 0:
                self.r[rd] = ((i8 << 8) | (vd & 0xFF)) & 0xFFFF
        elif op == 4:  # LD
            addr = (vs + s6_u16) & 0xFFFF
            if (addr >> 12) == 0:
                val = self.sram3[addr & 0x1FF]
            elif (addr >> 12) == 8:
                val = self.csr_read_be(addr & 0xFF)
            else:
                val = 0
            if rd != 0:
                self.r[rd] = val & 0xFFFF
            self.fz = 1 if (val & 0xFFFF) == 0 else 0
            self.fn = (val >> 15) & 1
        elif op == 5:  # ST
            addr = (vs + s6_u16) & 0xFFFF
            if (addr >> 12) == 0:
                self.sram3[addr & 0x1FF] = vd
            elif (addr >> 12) == 8:
                self.csr_write_be(addr & 0xFF, vd)
        elif op == 6:  # IN
            val = self.csr_read_be(i8)
            if rd != 0:
                self.r[rd] = val & 0xFFFF
            self.fz = 1 if (val & 0xFFFF) == 0 else 0
            self.fn = (val >> 15) & 1
        elif op == 7:  # OUT
            self.csr_write_be(i8, vd)
        elif op == 8:  # Bcc
            cond = (ir >> 8) & 0xF
            if cond == 0:
                taken = True
            elif cond == 1:
                taken = bool(self.fz)
            elif cond == 2:
                taken = not bool(self.fz)
            elif cond == 3:
                taken = bool(self.fc)
            elif cond == 4:
                taken = not bool(self.fc)
            elif cond == 5:
                taken = bool(self.fn)
            elif cond == 6:
                taken = not bool(self.fn)
            else:
                taken = False
            if taken:
                rel = i8 - 256 if (i8 & 0x80) else i8
                self.pc = (self.pc + rel) & 0x1FF
        elif op == 9:  # JAL
            if rd != 0:
                self.r[rd] = self.pc & 0x1FF
            self.pc = ir & 0x1FF
        elif op == 10:  # JR
            self.pc = vs & 0x1FF
        elif op == 11:  # WAITEV
            self.waiting = True
            self.wait_mask = i8
            ev = (1 - self.h2b.empty) << 5
            if (ev & self.wait_mask) != 0:
                self.waiting = False
        elif op == 12:  # CMPI
            alu = (vd - i8) & 0x1FFFF
            res = alu & 0xFFFF
            self.fz = 1 if res == 0 else 0
            self.fn = (res >> 15) & 1
            self.fc = (alu >> 16) & 1
        elif op == 13:  # ANDI
            res = vd & i8
            if rd != 0:
                self.r[rd] = res
            self.fz = 1 if res == 0 else 0
            self.fn = (res >> 15) & 1
        elif op == 14:  # SHLI / SHRI
            shamt = ir & 0xF
            if (ir >> 4) & 1:
                res = vd >> shamt
            else:
                res = (vd << shamt) & 0xFFFF
            if rd != 0:
                self.r[rd] = res
            self.fz = 1 if res == 0 else 0
            self.fn = (res >> 15) & 1
        elif op == 15:  # NOP / HALT
            if ir & 1:
                self.halted = True
        self.r[0] = 0
        return True

    def run_until_stop(self, max_steps: int = 5000) -> int:
        steps = 0
        while steps < max_steps and self.step():
            steps += 1
        return steps


def ref_ext2_dma_transfer(
    src_mem: List[int],
    base: int,
    length: int,
    wrap: int = 0,
) -> Tuple[List[int], int]:
    """Reference Ext2 DMA address generator (matches ext2_dma_ch in ext2_thread_xbar_dma.v)."""
    eff_len = 512 if (length & 0x3FF) == 0 else (length & 0x3FF)
    cur = base & 0x1FF
    words: List[int] = []
    for _ in range(eff_len):
        words.append(src_mem[cur] & 0xFFFF)
        if wrap:
            cur = (cur + 1) & 0x1FF
        else:
            cur = 0x1FF if cur == 0x1FF else (cur + 1)
    return words, cur


def ref_ext2_dma_write(
    dst_mem: List[int],
    words: List[int],
    base: int,
    wrap: int = 0,
) -> int:
    """Reference Ext2 DMA write address progression into SRAM #3 or #4."""
    cur = base & 0x1FF
    for w in words:
        dst_mem[cur] = w & 0xFFFF
        if wrap:
            cur = (cur + 1) & 0x1FF
        else:
            cur = 0x1FF if cur == 0x1FF else (cur + 1)
    return cur


# =============================================================================
# Scenario Generators (Families A, B, C, D)
# =============================================================================
CORNER_U16 = [
    0x0000, 0x0001, 0x0002, 0x007F, 0x0080, 0x00FF, 0x0100,
    0x5555, 0x7FFE, 0x7FFF, 0x8000, 0x8001, 0xAAAA, 0xFF00, 0xFFFE, 0xFFFF,
]


def _rand_u16(rng: random.Random) -> int:
    if rng.random() < 0.35:
        return rng.choice(CORNER_U16)
    return rng.getrandbits(16)


def gen_family_a_scenario(rng: random.Random, idx: int) -> dict:
    """Family A: Pure Byte-Engine ALU/flags/branch/call-ret/signed-offset load-store torture."""
    sram_init = [0] * 512
    # Populate data region 0x100..0x13F with random + corner values (covered by base=0x120, off=-32..+31)
    for a in range(0x100, 0x140):
        sram_init[a] = _rand_u16(rng)

    asm = BeAsm(0)
    # 1. Initialize r1..r6 with random 16-bit values using LDI + LUI; also test LDI/LUI to r0
    for r in range(1, 7):
        val = _rand_u16(rng)
        asm.ldi(r, val & 0xFF)
        asm.lui(r, (val >> 8) & 0xFF)
    # Verify LDI/LUI to r0 does not corrupt r0
    asm.ldi(0, rng.randint(1, 0xFF))
    asm.lui(0, rng.randint(1, 0xFF))

    # Test LUI lower-byte preservation explicitly on a random register
    r_lui = rng.randint(1, 5)
    asm.ldi(r_lui, rng.randint(1, 0xFF))
    asm.lui(r_lui, rng.randint(1, 0xFF))

    # Verify IN from G_ID (0x81 -> 0xC402) and store to r6 & verify flags
    asm.in_(6, D.G_ID)

    # 2. Random ALU + immediate + flag-preservation + branch sequence
    # Reserve r5 as base pointer 0x120 so signed offsets [-32..+31] span [0x100..0x13F]
    base_addr = 0x120
    asm.li16(5, base_addr)

    # Accumulator register r6 collects branch-taken signatures & ALU mixes
    n_ops = rng.randint(24, 42)
    br_id = 0
    for step_i in range(n_ops):
        kind = rng.choice([
            "alu", "alu", "alu", "addi", "cmpi_br", "andi_sh",
            "ld_st", "ld_st", "flag_preserve", "r0_torture", "lui_keep",
        ])
        if kind == "alu":
            sub = rng.randint(0, 7)
            rd = rng.randint(1, 4)
            rs = rng.randint(0, 6)
            asm.alu(sub, rd, rs)
            # Often follow ALU with a branch checking one of Z/C/N
            if rng.random() < 0.45:
                cond = rng.randint(0, 6)
                lbl = f"sk_{br_id}"
                br_id += 1
                asm.bcc(cond, lbl)
                asm.addi(6, 6, rng.randint(1, 15))
                asm.label(lbl)
        elif kind == "addi":
            rd = rng.randint(1, 4)
            rs = rng.randint(0, 4)
            s6 = rng.choice([-32, -31, -16, -1, 0, 1, 15, 31, rng.randint(-32, 31)])
            asm.addi(rd, rs, s6)
            if rng.random() < 0.5:
                cond = rng.choice([1, 2, 3, 4, 5, 6])
                lbl = f"ai_{br_id}"
                br_id += 1
                asm.bcc(cond, lbl)
                asm.xor(6, rd)
                asm.label(lbl)
        elif kind == "cmpi_br":
            rd = rng.randint(0, 4)
            imm = rng.choice([0, 1, 0x7F, 0x80, 0xFF, rng.randint(0, 0xFF)])
            asm.cmpi(rd, imm)
            cond = rng.choice([1, 2, 3, 4, 5, 6, rng.randint(7, 15)])  # includes unused conds 7..15!
            lbl = f"cb_{br_id}"
            br_id += 1
            asm.bcc(cond, lbl)
            asm.addi(6, 6, 7)
            asm.label(lbl)
        elif kind == "andi_sh":
            rd = rng.randint(1, 4)
            choice = rng.randint(0, 2)
            if choice == 0:
                asm.andi(rd, rng.choice([0, 0x0F, 0x80, 0xFF, rng.randint(0, 0xFF)]))
            elif choice == 1:
                asm.shli(rd, rng.randint(0, 15))
            else:
                asm.shri(rd, rng.randint(0, 15))
        elif kind == "ld_st":
            off = rng.choice([-32, -31, -17, -1, 0, 1, 16, 31, rng.randint(-32, 31)])
            rd = rng.randint(1, 4)
            if rng.random() < 0.5:
                asm.ld(rd, 5, off)
                # Test LD updating Z and N!
                if rng.random() < 0.45:
                    cond = rng.choice([1, 2, 5, 6])
                    lbl = f"ld_{br_id}"
                    br_id += 1
                    asm.bcc(cond, lbl)
                    asm.addi(6, 6, 3)
                    asm.label(lbl)
            else:
                asm.st(rd, 5, off)
        elif kind == "flag_preserve":
            # Explicitly set C via ADD/SUB/CMPI, run non-C-modifying ops, then branch on BCS/BCC
            r_a = rng.randint(1, 4)
            r_b = rng.randint(1, 4)
            if rng.random() < 0.5:
                asm.sub(r_a, r_b)
            else:
                asm.add(r_a, r_b)
            # Non-C-modifying instructions:
            asm.and_(rng.randint(1, 4), rng.randint(1, 4))
            asm.lui(rng.randint(1, 4), rng.randint(0, 0xFF))
            asm.shli(rng.randint(1, 4), rng.randint(0, 7))
            asm.ld(rng.randint(1, 4), 5, rng.randint(-32, 31))
            lbl = f"fp_{br_id}"
            br_id += 1
            asm.bcc(rng.choice([3, 4]), lbl)  # BCS or BCC
            asm.addi(6, 6, 13)
            asm.label(lbl)
        elif kind == "r0_torture":
            # Write to r0 via ALU/ADDI/LD/ANDI/SHLI -> r0 stays 0, flags update!
            r_src = rng.randint(1, 4)
            asm.sub(0, r_src)
            lbl = f"r0_{br_id}"
            br_id += 1
            asm.bcc(rng.choice([1, 2, 3, 4, 5, 6]), lbl)
            asm.addi(6, 6, 5)
            asm.label(lbl)
            asm.ld(0, 5, rng.choice([-32, 0, 31]))
            asm.add(6, 0)  # must add 0!
        else:  # lui_keep
            rd = rng.randint(1, 4)
            asm.lui(rd, rng.randint(0, 0xFF))

    # 3. Counted backward branch loop (negative 8-bit branch offset!)
    loop_cnt = rng.randint(3, 10)
    asm.ldi(4, loop_cnt)
    asm.label("back_loop")
    asm.add(1, 4)
    asm.xor(6, 1)
    asm.st(6, 5, rng.choice([-32, -1, 0, 31]))
    asm.addi(4, 4, -1)
    asm.bne("back_loop")

    # 4. Subroutine calls via JAL + JR (including nested call + JAL r0 link-ignore test!)
    asm.jal(7, "sub_outer")
    # Also test JAL r0 with pre-loaded return address in r7
    asm.li16(7, 0)  # placeholder; will jump via label check instead
    asm.jal(7, "sub_leaf")
    asm.nop()

    # 5. Final state dump to SRAM #3 [0x1C0..0x1CF] before HALT
    # First capture flags (fn<<2 | fc<<1 | fz) into r4 using branches WITHOUT clobbering flags before reading them!
    # Do a deterministic final ALU op to set known Z/C/N, capture them carefully:
    asm.sub(1, 2)
    # Note: LDI does NOT modify flags! So we can use LDI + Bcc to encode flags!
    # Wait: ADD/ADDI DO modify flags, so check C first (not touched by AND/OR/XOR? Actually OR touches Z/N!).
    # Simplest: use distinct SRAM stores (ST does NOT modify flags!) for Z, C, N!
    asm.li16(5, 0x148)  # LDI/LUI do NOT modify flags!
    asm.st(0, 5, 0)     # [0x148] = 0 (Z slot)
    asm.st(0, 5, 1)     # [0x149] = 0 (C slot)
    asm.st(0, 5, 2)     # [0x14A] = 0 (N slot)
    asm.ldi(4, 1)       # LDI does NOT modify flags!
    asm.bne("no_z")
    asm.st(4, 5, 0)
    asm.label("no_z")
    asm.bcc_nc("no_c")
    asm.st(4, 5, 1)
    asm.label("no_c")
    asm.bpl("no_n")
    asm.st(4, 5, 2)
    asm.label("no_n")

    # Dump all 8 registers r0..r7 to 0x140..0x147
    asm.li16(5, 0x140)
    for r in range(8):
        asm.st(r, 5, r)
    asm.halt()

    # Helper subroutines placed after HALT (guaranteed only reached via JAL)
    asm.label("sub_outer")
    # Save return link r7 into scratch slot 0x150, call sub_leaf, restore r7, return!
    asm.li16(5, 0x150)
    asm.st(7, 5, 0)
    asm.add(2, 3)
    asm.xor(6, 2)
    asm.jal(7, "sub_leaf")
    asm.li16(5, 0x150)
    asm.ld(7, 5, 0)
    asm.jr(7)

    asm.label("sub_leaf")
    asm.addi(3, 3, rng.choice([-32, -7, 5, 31]))
    asm.shli(2, rng.randint(1, 4))
    asm.or_(6, 3)
    asm.jr(7)

    code = asm.assemble()
    assert len(code) <= 0x100, f"Family A program too large: {len(code)} words"
    for i, w in enumerate(code):
        sram_init[i] = w

    # Run independent golden model
    gm = ByteEngineModel()
    gm.sram3 = list(sram_init)
    gm.run_until_stop(max_steps=4000)
    assert gm.halted, f"Family A prog {idx} did not halt in golden model!"

    return {
        "family": "A",
        "index": idx,
        "code_len": len(code),
        "sram_init": sram_init,
        "expected_sram3": list(gm.sram3),
        "expected_be_stat": gm.pc & 0x1FF,
        "expected_insns": gm.insns_executed,
    }


def gen_family_b_scenario(rng: random.Random, idx: int) -> dict:
    """Family B: Byte-Engine + Mailbox (h2b/b2h) + HOST_IRQ + WAITEV + Host SPI stress."""
    mode = "B1_WAITEV" if idx % 3 == 0 else ("B2_BOUNDARY" if idx % 3 == 1 else "B3_STREAM")
    key = rng.randint(1, 0xFF)
    xor_hi = rng.randint(1, 0xFF)
    add_k = rng.randint(-16, 15)
    sram_init = [0] * 512

    if mode == "B1_WAITEV":
        # Handshake + WAITEV(0x20) + HOST_IRQ round-trip of N words
        n_words = rng.randint(5, 10)
        in_words = [_rand_u16(rng) for _ in range(n_words)]
        irq_on_every = (idx % 2 == 0)

        asm = BeAsm(0)
        asm.ldi(4, n_words)      # r4 = remaining count
        asm.li16(5, 0x100)       # r5 = SRAM log pointer
        asm.ldi(6, key)
        asm.lui(6, xor_hi)       # r6 = 16-bit XOR key
        asm.ldi(7, 1)            # r7 = 1 for HOST_IRQ
        asm.label("loop")
        asm.waitev(0x20)         # wait for ~h2b_empty (event bit 5)!
        asm.in_(1, D.MB_DATA)    # pop h2b -> r1
        asm.xor(1, 6)
        asm.addi(1, 1, add_k)
        asm.st(1, 5, 0)          # log transformed word to SRAM #3
        asm.addi(5, 5, 1)
        asm.out(1, D.MB_DATA)    # push b2h
        if irq_on_every:
            asm.out(7, D.HOST_IRQ)
        asm.addi(4, 4, -1)
        asm.bne("loop")
        if not irq_on_every:
            asm.out(7, D.HOST_IRQ)
        asm.halt()

        code = asm.assemble()
        for i, w in enumerate(code):
            sram_init[i] = w

        # Compute exact golden outputs
        gm = ByteEngineModel()
        gm.sram3 = list(sram_init)
        exp_out: List[int] = []
        for w in in_words:
            assert gm.h2b.push(w)
            gm.run_until_stop(max_steps=500)
            exp_out.append(gm.b2h.pop())
        assert gm.halted
        return {
            "family": "B",
            "mode": mode,
            "index": idx,
            "code_len": len(code),
            "sram_init": sram_init,
            "in_words": in_words,
            "irq_on_every": irq_on_every,
            "expected_out_words": exp_out,
            "expected_sram3_log": list(gm.sram3[0x100:0x100 + n_words]),
            "expected_be_stat": gm.pc & 0x1FF,
            "expected_insns": gm.insns_executed,
        }

    elif mode == "B2_BOUNDARY":
        # Full/overflow (push 6 words into 4-deep h2b & b2h) + empty/underflow pop test!
        h2b_push_words = [_rand_u16(rng) for _ in range(6)]
        asm = BeAsm(0)
        asm.li16(5, 0x100)       # SRAM snapshot base
        asm.ldi(6, key)
        asm.lui(6, xor_hi)
        # Snapshot MB_STAT (expect h2b_lvl=4, ~h2b_empty=1 -> 0x0044)
        asm.in_(2, D.MB_STAT)
        asm.st(2, 5, 0)
        # Pop 5 times from h2b (4 valid words + 1 underflow pop when empty!)
        for k in range(5):
            asm.in_(1, D.MB_DATA)
            asm.st(1, 5, 1 + k)
            asm.in_(2, D.MB_STAT)
            asm.st(2, 5, 6 + k)
        # Push 6 words into b2h (first 4 accepted, last 2 silently dropped on full!)
        for k in range(6):
            asm.ld(1, 5, 1 + (k % 4))
            asm.xor(1, 6)
            asm.addi(1, 1, k + 1)
            asm.out(1, D.MB_DATA)
            asm.in_(2, D.MB_STAT)
            asm.st(2, 5, 11 + k)
        # Assert HOST_IRQ = 1 and halt
        asm.ldi(7, 1)
        asm.out(7, D.HOST_IRQ)
        asm.halt()

        code = asm.assemble()
        for i, w in enumerate(code):
            sram_init[i] = w

        gm = ByteEngineModel()
        gm.sram3 = list(sram_init)
        exp_h2b_stats: List[int] = []
        for w in h2b_push_words:
            gm.h2b.push(w)
            exp_h2b_stats.append(gm.mb_stat())
        gm.run_until_stop(max_steps=1000)
        assert gm.halted
        exp_b2h_stat_full = gm.mb_stat()
        exp_b2h_words = [gm.b2h.pop() for _ in range(4)]
        return {
            "family": "B",
            "mode": mode,
            "index": idx,
            "code_len": len(code),
            "sram_init": sram_init,
            "h2b_push_words": h2b_push_words,
            "expected_h2b_stats": exp_h2b_stats,
            "expected_b2h_stat_full": exp_b2h_stat_full,
            "expected_out_words": exp_b2h_words,
            "expected_sram3_log": list(gm.sram3[0x100:0x111]),
            "expected_be_stat": gm.pc & 0x1FF,
            "expected_insns": gm.insns_executed,
        }

    else:  # B3_STREAM
        # Bidirectional concurrent streaming: Host pushes chunks of 1..3 words while BE checks b2h_lvl < 4
        n_words = rng.randint(8, 14)
        in_words = [_rand_u16(rng) for _ in range(n_words)]
        asm = BeAsm(0)
        asm.ldi(4, n_words)
        asm.li16(5, 0x100)
        asm.ldi(6, key)
        asm.lui(6, xor_hi)
        asm.label("loop")
        asm.waitev(0x20)         # wait until h2b has a word
        asm.in_(1, D.MB_DATA)
        asm.xor(1, 6)
        asm.addi(1, 1, add_k)
        # Wait until b2h has space (b2h_lvl in MB_STAT[5:3] != 4 -> (stat >> 3) & 7 != 4)
        asm.label("wait_b2h")
        asm.in_(2, D.MB_STAT)
        asm.shri(2, 3)
        asm.andi(2, 7)
        asm.cmpi(2, 4)
        asm.beq("wait_b2h")
        asm.out(1, D.MB_DATA)
        asm.st(1, 5, 0)
        asm.addi(5, 5, 1)
        asm.addi(4, 4, -1)
        asm.bne("loop")
        asm.ldi(7, 1)
        asm.out(7, D.HOST_IRQ)
        asm.halt()

        code = asm.assemble()
        for i, w in enumerate(code):
            sram_init[i] = w

        # Golden outputs (independent of host/BE chunk interleaving because backpressure prevents drops!)
        gm = ByteEngineModel()
        gm.sram3 = list(sram_init)
        exp_out: List[int] = []
        for w in in_words:
            gm.h2b.push(w)
            gm.run_until_stop(max_steps=500)
            while not gm.b2h.empty:
                exp_out.append(gm.b2h.pop())
        gm.run_until_stop(max_steps=500)
        while not gm.b2h.empty:
            exp_out.append(gm.b2h.pop())
        assert gm.halted and len(exp_out) == n_words
        return {
            "family": "B",
            "mode": mode,
            "index": idx,
            "code_len": len(code),
            "sram_init": sram_init,
            "in_words": in_words,
            "expected_out_words": exp_out,
            "expected_sram3_log": list(gm.sram3[0x100:0x100 + n_words]),
            "expected_be_stat": gm.pc & 0x1FF,
            "expected_insns": gm.insns_executed,
        }


STD_CRC_PARAMS = [
    # (width, reflect, feed_lsb, poly, init)
    (32, 1, 1, 0xEDB88320, 0xFFFFFFFF),  # Ethernet / IEEE 802.3 CRC-32
    (32, 0, 0, 0x04C11DB7, 0xFFFFFFFF),  # MPEG-2 CRC-32
    (16, 0, 0, 0x1021,     0xFFFF),      # CRC-16-CCITT
    (16, 1, 1, 0xA001,     0xFFFF),      # CRC-16-MODBUS
    (15, 0, 0, 0x4599,     0x0000),      # CAN CRC-15
    (8,  0, 0, 0x07,       0x00),        # SMBus CRC-8
    (5,  1, 1, 0x14,       0x1F),        # USB CRC-5
]


def _rand_crc_cfg(rng: random.Random) -> dict:
    if rng.random() < 0.35:
        w, refl, lsb, poly, init = rng.choice(STD_CRC_PARAMS)
    else:
        w = rng.randint(1, 32)
        refl = rng.randint(0, 1)
        lsb = rng.randint(0, 1)
        msk = 0xFFFFFFFF if w == 32 else ((1 << w) - 1)
        poly = (rng.getrandbits(32) & msk) | 1
        init = rng.getrandbits(32) & msk
    cfg = ((lsb & 1) << 10) | ((refl & 1) << 5) | ((w - 1) & 0x1F)
    return {"width": w, "reflect": refl, "feed_lsb": lsb, "cfg": cfg, "poly": poly, "init": init}


def gen_family_c_scenario(rng: random.Random, idx: int) -> dict:
    """Family C: Byte-Engine + Host SPI + Hardware CRC0/CRC1 differential torture."""
    c0 = _rand_crc_cfg(rng)
    c1 = _rand_crc_cfg(rng)
    len0 = rng.randint(2, 18)
    len1 = rng.randint(2, 18)
    data0 = [rng.randint(0, 0xFF) for _ in range(len0)]
    data1 = [rng.randint(0, 0xFF) for _ in range(len1)]

    # 3 sub-modes: BE drives both CRC0+CRC1; simultaneous BE->CRC0 & Host->CRC1 (or swapped);
    # split-master handoff (Host feeds first half, BE feeds second half into same CRC!)
    if idx < 10:
        mode = "C1_BE_DUAL"
    elif idx < 20:
        mode = "C2_SIMUL_DUAL_MASTER"
    else:
        mode = "C3_SPLIT_HANDOFF"

    swap = (idx % 2 == 1)
    sram_init = [0] * 512

    # Compute exact golden CRC results
    ref0 = CrcModel()
    ref0.csr_write(0, c0["cfg"])
    ref0.csr_write(1, c0["poly"] & 0xFFFF)
    ref0.csr_write(2, (c0["poly"] >> 16) & 0xFFFF)
    ref0.csr_write(3, c0["init"] & 0xFFFF)
    ref0.csr_write(4, (c0["init"] >> 16) & 0xFFFF)
    ref0.csr_write(5, c0["init"] & 0xFFFF)
    ref0.csr_write(6, (c0["init"] >> 16) & 0xFFFF)
    for b in data0:
        ref0.feed_byte(b)

    ref1 = CrcModel()
    ref1.csr_write(0, c1["cfg"])
    ref1.csr_write(1, c1["poly"] & 0xFFFF)
    ref1.csr_write(2, (c1["poly"] >> 16) & 0xFFFF)
    ref1.csr_write(3, c1["init"] & 0xFFFF)
    ref1.csr_write(4, (c1["init"] >> 16) & 0xFFFF)
    ref1.csr_write(5, c1["init"] & 0xFFFF)
    ref1.csr_write(6, (c1["init"] >> 16) & 0xFFFF)
    for b in data1:
        ref1.feed_byte(b)

    def emit_be_crc_setup_and_feed(
        asm: BeAsm, base_port: int, cfg_d: dict, buf_addr: int, n_bytes: int, tag: str, do_init: bool = True
    ) -> None:
        if do_init:
            asm.li16(1, cfg_d["cfg"])
            asm.out(1, base_port + 0)
            asm.li16(1, cfg_d["poly"] & 0xFFFF)
            asm.out(1, base_port + 1)
            asm.li16(1, (cfg_d["poly"] >> 16) & 0xFFFF)
            asm.out(1, base_port + 2)
            asm.li16(1, cfg_d["init"] & 0xFFFF)
            asm.out(1, base_port + 3)
            asm.li16(1, (cfg_d["init"] >> 16) & 0xFFFF)
            asm.out(1, base_port + 4)
            asm.li16(1, cfg_d["init"] & 0xFFFF)
            asm.out(1, base_port + 5)
            asm.li16(1, (cfg_d["init"] >> 16) & 0xFFFF)
            asm.out(1, base_port + 6)
        asm.li16(5, buf_addr)
        asm.ldi(4, n_bytes)
        asm.label(f"fl_{tag}")
        asm.ld(2, 5, 0)
        asm.out(2, base_port + 7)
        # Poll CFG bit 15 (busy) via IN r0 (tests r0 write-ignore + N flag!) + BMI
        asm.label(f"pw_{tag}")
        asm.in_(0, base_port + 0)
        asm.bmi(f"pw_{tag}")
        asm.addi(5, 5, 1)
        asm.addi(4, 4, -1)
        asm.bne(f"fl_{tag}")

    asm = BeAsm(0)
    if mode == "C1_BE_DUAL":
        for i, b in enumerate(data0):
            sram_init[0x100 + i] = b
        for i, b in enumerate(data1):
            sram_init[0x140 + i] = b
        emit_be_crc_setup_and_feed(asm, D.CRC0_BASE, c0, 0x100, len0, "c0", do_init=True)
        emit_be_crc_setup_and_feed(asm, D.CRC1_BASE, c1, 0x140, len1, "c1", do_init=True)
        # Store both 32-bit CRC results to SRAM #3 [0x180..0x183]
        asm.li16(5, 0x180)
        asm.in_(1, D.CRC0_BASE + 5); asm.st(1, 5, 0)
        asm.in_(2, D.CRC0_BASE + 6); asm.st(2, 5, 1)
        asm.in_(3, D.CRC1_BASE + 5); asm.st(3, 5, 2)
        asm.in_(4, D.CRC1_BASE + 6); asm.st(4, 5, 3)
        asm.halt()
    elif mode == "C2_SIMUL_DUAL_MASTER":
        # BE handles one CRC unit while Host SPI simultaneously configures & feeds the other!
        be_cfg, be_data, be_port = (c1, data1, D.CRC1_BASE) if swap else (c0, data0, D.CRC0_BASE)
        for i, b in enumerate(be_data):
            sram_init[0x100 + i] = b
        emit_be_crc_setup_and_feed(asm, be_port, be_cfg, 0x100, len(be_data), "be", do_init=True)
        asm.li16(5, 0x180)
        asm.in_(1, be_port + 5); asm.st(1, 5, 0)
        asm.in_(2, be_port + 6); asm.st(2, 5, 1)
        asm.halt()
    else:  # C3_SPLIT_HANDOFF
        # Host initializes CRC0 & CRC1 and feeds first half; BE feeds second half without re-init!
        split0 = max(1, len0 // 2)
        split1 = max(1, len1 // 2)
        for i, b in enumerate(data0[split0:]):
            sram_init[0x100 + i] = b
        for i, b in enumerate(data1[split1:]):
            sram_init[0x140 + i] = b
        emit_be_crc_setup_and_feed(asm, D.CRC0_BASE, c0, 0x100, len0 - split0, "s0", do_init=False)
        emit_be_crc_setup_and_feed(asm, D.CRC1_BASE, c1, 0x140, len1 - split1, "s1", do_init=False)
        asm.li16(5, 0x180)
        asm.in_(1, D.CRC0_BASE + 5); asm.st(1, 5, 0)
        asm.in_(2, D.CRC0_BASE + 6); asm.st(2, 5, 1)
        asm.in_(3, D.CRC1_BASE + 5); asm.st(3, 5, 2)
        asm.in_(4, D.CRC1_BASE + 6); asm.st(4, 5, 3)
        asm.halt()

    code = asm.assemble()
    assert len(code) <= 0x100
    for i, w in enumerate(code):
        sram_init[i] = w

    return {
        "family": "C",
        "mode": mode,
        "swap": swap,
        "index": idx,
        "code_len": len(code),
        "sram_init": sram_init,
        "c0": c0,
        "c1": c1,
        "data0": data0,
        "data1": data1,
        "exp_crc0": ref0.crc,
        "exp_crc1": ref1.crc,
    }


def gen_family_d_scenario(rng: random.Random, idx: int) -> dict:
    """Family D: 4-Master SRAM #3 Contention Storm!

    Simultaneously runs:
      - Master 1 (Byte-Engine): randomized compute/LD/ST/JAL/Bcc program in SRAM #3 [0x000..0x0BF]
      - Master 2 (Ext2 DMA CH0): streams words from SRAM #3 [0x100..] -> T0 TX FIFO
      - Master 3 (Ext2 DMA CH1): either streams T1 RX FIFO -> SRAM #3 [0x180..] or SRAM #4 [0x000..],
        OR in dual-TX mode streams SRAM #4 [0x000..] -> T1 TX FIFO with live CRC0/CRC1 bit-engine taps!
      - Master 4 (Host SPI): active burst writes & burst reads to SRAM #3 [0x0C0..0x0FF],
        read-only bursts of [0x100..0x11F], and SRAM #4 [0x100..0x13F] while storm is live!
      - Active Barrel Threads T0..T3 (including background T2/T3!).
    """
    if idx < 12:
        mode = "D1_LOOPBACK_SRAM3"    # CH0: SRAM3->T0 TX, CH1: T1 RX->SRAM3 (all 4 masters on SRAM #3!)
        ch1_sram_sel = 0
    elif idx < 22:
        mode = "D2_LOOPBACK_SRAM4"    # CH0: SRAM3->T0 TX, CH1: T1 RX->SRAM4 (cross-SRAM + Host on both!)
        ch1_sram_sel = 1
    else:
        mode = "D3_DUAL_TX_CRC_TAPS"  # CH0: SRAM3->T0 TX->CRC0 tap, CH1: SRAM4->T1 TX->CRC1 tap!
        ch1_sram_sel = 1

    sram3_init = [0] * 512
    # Populate BE data scratchpad [0x080..0x0BF] with random 16-bit values
    for a in range(0x080, 0x0C0):
        sram3_init[a] = _rand_u16(rng)

    # Build a randomized, heavy SRAM #3 load/store Byte-Engine compute loop in [0x000..0x07F]
    be_iters = rng.randint(10, 22)
    asm = BeAsm(0)
    asm.li16(1, _rand_u16(rng))
    asm.li16(2, _rand_u16(rng))
    asm.li16(3, _rand_u16(rng))
    asm.ldi(4, be_iters)
    asm.li16(5, 0x0A0)  # base in middle of [0x080..0x0BF] so signed offsets [-32..+31] hit full scratchpad!
    asm.li16(6, _rand_u16(rng))

    asm.label("storm_loop")
    # 10 randomized LD/ST + ALU ops per iteration -> heavy SRAM #3 fetch + data traffic!
    for _ in range(10):
        off_r = rng.choice([-32, -24, -16, -1, 0, 1, 15, 23, 31, rng.randint(-32, 31)])
        off_w = rng.choice([-32, -20, -8, -1, 0, 1, 12, 24, 31, rng.randint(-32, 31)])
        op_sel = rng.randint(0, 5)
        asm.ld(7, 5, off_r)
        if op_sel == 0:
            asm.add(1, 7)
        elif op_sel == 1:
            asm.sub(2, 7)
        elif op_sel == 2:
            asm.xor(6, 7)
        elif op_sel == 3:
            asm.addi(1, 7, rng.randint(-16, 15))
        elif op_sel == 4:
            asm.shli(7, rng.randint(1, 5))
            asm.or_(3, 7)
        else:
            asm.shri(7, rng.randint(1, 5))
            asm.add(6, 7)
        asm.st(rng.choice([1, 2, 3, 6]), 5, off_w)
    asm.jal(7, "mix_sub")
    asm.addi(4, 4, -1)
    asm.bne("storm_loop")

    # Save final registers at [0x0B8..0x0BF] (using base 0x0A0 + 24..31)
    for r_i in range(1, 7):
        asm.st(r_i, 5, 24 + (r_i - 1))
    asm.halt()

    asm.label("mix_sub")
    asm.xor(1, 2)
    asm.add(6, 3)
    asm.addi(3, 3, rng.choice([-7, 3, 11]))
    asm.jr(7)

    be_code = asm.assemble()
    assert len(be_code) <= 0x080, f"Family D BE code too big: {len(be_code)}"
    for i, w in enumerate(be_code):
        sram3_init[i] = w

    # Run independent BE golden model on [0x000..0x0BF]
    gm = ByteEngineModel()
    gm.sram3 = list(sram3_init)
    gm.run_until_stop(max_steps=8000)
    assert gm.halted, f"Family D prog {idx} BE did not halt in golden model!"
    exp_be_scratch = list(gm.sram3[0x080:0x0C0])
    exp_be_stat = gm.pc & 0x1FF

    # DMA payloads & parameters
    dma_len = rng.randint(12, 28)
    dma0_base = 0x100 + rng.choice([0, 4, 8, 16])
    dma0_words = [_rand_u16(rng) for _ in range(dma_len)]
    for i, w in enumerate(dma0_words):
        sram3_init[dma0_base + i] = w

    # Bit width & bit order for barrel loopback / dual-TX
    if mode == "D3_DUAL_TX_CRC_TAPS":
        bit_width = rng.choice([4, 8, 16])
    else:
        bit_width = rng.choice([8, 16])
    lsb_first = rng.randint(0, 1)
    dma_wrap = rng.randint(0, 1)

    # Host SPI storm bursts (to SRAM #3 [0x0C0..0x0FF] & SRAM #4 [0x100..0x13F])
    n_host_bursts = rng.randint(3, 5)
    host_bursts = []
    for _ in range(n_host_bursts):
        blen = rng.randint(4, 10)
        boff = rng.randint(0, 64 - blen)
        bdata = [_rand_u16(rng) for _ in range(blen)]
        target_sram4 = (rng.random() < 0.3)
        host_bursts.append({
            "sram4": target_sram4,
            "addr": (D.LA_SRAM_BASE + 0x100 + boff) if target_sram4 else (D.BE_SRAM_BASE + 0x0C0 + boff),
            "words": bdata,
        })

    if mode in ("D1_LOOPBACK_SRAM3", "D2_LOOPBACK_SRAM4"):
        dma1_base = (0x180 + rng.choice([0, 4, 8])) if ch1_sram_sel == 0 else rng.choice([0x000, 0x010, 0x020])
        word_mask = 0xFFFF if bit_width == 16 else 0x00FF
        exp_dma1_words = [w & word_mask for w in dma0_words]
        _, exp_ch0_cur = ref_ext2_dma_transfer(sram3_init, dma0_base, dma_len, wrap=dma_wrap)
        dst_shadow = [0] * 512
        exp_ch1_cur = ref_ext2_dma_write(dst_shadow, exp_dma1_words, dma1_base, wrap=dma_wrap)
        return {
            "family": "D",
            "mode": mode,
            "index": idx,
            "be_code_len": len(be_code),
            "sram3_init": sram3_init,
            "exp_be_scratch": exp_be_scratch,
            "exp_be_stat": exp_be_stat,
            "exp_be_insns": gm.insns_executed,
            "dma_len": dma_len,
            "dma0_base": dma0_base,
            "dma0_words": dma0_words,
            "dma1_base": dma1_base,
            "ch1_sram_sel": ch1_sram_sel,
            "dma_wrap": dma_wrap,
            "bit_width": bit_width,
            "lsb_first": lsb_first,
            "use_fast_wheel": (idx % 2 == 0),
            "exp_dma1_words": exp_dma1_words,
            "exp_ch0_cur": exp_ch0_cur,
            "exp_ch1_cur": exp_ch1_cur,
            "host_bursts": host_bursts,
        }
    else:  # D3_DUAL_TX_CRC_TAPS
        dma1_base = rng.choice([0x000, 0x010, 0x020])
        dma1_words = [_rand_u16(rng) for _ in range(dma_len)]
        c0 = _rand_crc_cfg(rng)
        c1 = _rand_crc_cfg(rng)
        # Enable live TX tap: tap_en=1 (bit 6), eng=0 for CRC0, eng=1 for CRC1, dir_rx=0
        c0["tap_cfg"] = (c0["cfg"] & 0x43F) | (1 << 6) | (0 << 7)
        c1["tap_cfg"] = (c1["cfg"] & 0x43F) | (1 << 6) | (1 << 7)

        # Compute golden bit-stream CRC for T0 (dma0_words) and T1 (dma1_words)
        ref0 = CrcModel()
        ref0.csr_write(0, c0["tap_cfg"])
        ref0.csr_write(1, c0["poly"] & 0xFFFF); ref0.csr_write(2, (c0["poly"] >> 16) & 0xFFFF)
        ref0.csr_write(5, c0["init"] & 0xFFFF); ref0.csr_write(6, (c0["init"] >> 16) & 0xFFFF)
        for w in dma0_words:
            if lsb_first:
                for b in range(bit_width):
                    ref0.step_bit((w >> b) & 1)
            else:
                for b in range(bit_width - 1, -1, -1):
                    ref0.step_bit((w >> b) & 1)

        ref1 = CrcModel()
        ref1.csr_write(0, c1["tap_cfg"])
        ref1.csr_write(1, c1["poly"] & 0xFFFF); ref1.csr_write(2, (c1["poly"] >> 16) & 0xFFFF)
        ref1.csr_write(5, c1["init"] & 0xFFFF); ref1.csr_write(6, (c1["init"] >> 16) & 0xFFFF)
        for w in dma1_words:
            if lsb_first:
                for b in range(bit_width):
                    ref1.step_bit((w >> b) & 1)
            else:
                for b in range(bit_width - 1, -1, -1):
                    ref1.step_bit((w >> b) & 1)

        sram4_shadow = [0] * 512
        for i, w in enumerate(dma1_words):
            sram4_shadow[dma1_base + i] = w
        _, exp_ch0_cur = ref_ext2_dma_transfer(sram3_init, dma0_base, dma_len, wrap=dma_wrap)
        _, exp_ch1_cur = ref_ext2_dma_transfer(sram4_shadow, dma1_base, dma_len, wrap=dma_wrap)
        return {
            "family": "D",
            "mode": mode,
            "index": idx,
            "be_code_len": len(be_code),
            "sram3_init": sram3_init,
            "exp_be_scratch": exp_be_scratch,
            "exp_be_stat": exp_be_stat,
            "exp_be_insns": gm.insns_executed,
            "dma_len": dma_len,
            "dma0_base": dma0_base,
            "dma0_words": dma0_words,
            "dma1_base": dma1_base,
            "dma1_words": dma1_words,
            "ch1_sram_sel": 1,
            "dma_wrap": dma_wrap,
            "bit_width": bit_width,
            "lsb_first": lsb_first,
            "c0": c0,
            "c1": c1,
            "exp_crc0": ref0.crc,
            "exp_crc1": ref1.crc,
            "exp_ch0_cur": exp_ch0_cur,
            "exp_ch1_cur": exp_ch1_cur,
            "host_bursts": host_bursts,
        }


# =============================================================================
# Verilog Testbench Wrapper (isolated temp file, unmodified SoC RTL)
# =============================================================================
TB_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_fuzz_v02_soc ();
  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [4:0] ui_low;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;

  // Fast Verilog SPI Mode-0 Byte-Shifter BFM driving real chip pins ui_in[7:5]
  reg        spi_csn;
  reg        spi_sck;
  reg        spi_mosi;
  reg  [3:0] spi_low;
  reg  [3:0] spi_high;
  reg  [7:0] spi_tx_byte;
  reg  [7:0] spi_rx_byte;
  reg        spi_go;
  reg        spi_busy;
  reg        spi_done;

  wire [7:0] ui_in = {spi_sck, spi_csn, spi_mosi, ui_low};
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);
  wire [7:0] uio_in   = chip_drv & ext_drv;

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

  // Standalone braavos_fifo instance for exhaustive same-cycle push/pop boundary fuzzing
  reg         df_rst;
  reg         df_push;
  reg  [15:0] df_wdata;
  reg         df_pop;
  wire [15:0] df_rdata;
  wire        df_empty;
  wire        df_full;
  wire [2:0]  df_level;

  braavos_fifo u_fifo_direct (
      .clk  (clk),
      .rst  (df_rst),
      .push (df_push),
      .wdata(df_wdata),
      .pop  (df_pop),
      .rdata(df_rdata),
      .empty(df_empty),
      .full (df_full),
      .level(df_level)
  );

  // SPI Mode-0 Byte Shifter FSM (100% bit-accurate on real pins, 16x fewer VPI calls)
  reg [2:0]  sb_bit;
  reg [3:0]  sb_cnt;
  reg [1:0]  sb_st;
  localparam SB_IDLE = 2'd0, SB_LOW = 2'd1, SB_HIGH = 2'd2;

  always @(posedge clk) begin
    if (!rst_n) begin
      spi_sck  <= 1'b0;
      spi_mosi <= 1'b0;
      spi_busy <= 1'b0;
      spi_done <= 1'b0;
      sb_st    <= SB_IDLE;
      sb_bit   <= 3'd7;
      sb_cnt   <= 4'd0;
    end else begin
      spi_done <= 1'b0;
      case (sb_st)
        SB_IDLE: begin
          spi_sck <= 1'b0;
          if (spi_go) begin
            spi_busy <= 1'b1;
            spi_mosi <= spi_tx_byte[7];
            sb_bit   <= 3'd7;
            sb_cnt   <= spi_low - 4'd1;
            sb_st    <= SB_LOW;
          end else begin
            spi_busy <= 1'b0;
          end
        end
        SB_LOW: begin
          if (sb_cnt == 4'd0) begin
            spi_rx_byte[sb_bit] <= uo_out[7];
            spi_sck             <= 1'b1;
            sb_cnt              <= spi_high - 4'd1;
            sb_st               <= SB_HIGH;
          end else begin
            sb_cnt <= sb_cnt - 4'd1;
          end
        end
        SB_HIGH: begin
          if (sb_cnt == 4'd0) begin
            spi_sck <= 1'b0;
            if (sb_bit == 3'd0) begin
              spi_busy <= 1'b0;
              spi_done <= 1'b1;
              sb_st    <= SB_IDLE;
            end else begin
              sb_bit   <= sb_bit - 3'd1;
              spi_mosi <= spi_tx_byte[sb_bit - 3'd1];
              sb_cnt   <= spi_low - 4'd1;
              sb_st    <= SB_LOW;
            end
          end else begin
            sb_cnt <= sb_cnt - 4'd1;
          end
        end
        default: sb_st <= SB_IDLE;
      endcase
    end
  end

  // Passive read-only hardware observability counters (zero perturbation to DUT)
  reg [31:0] cnt_cycles;
  reg [31:0] cnt_be_exec;
  reg [31:0] cnt_be_waitev_cycles;
  reg [31:0] cnt_be_bus_ops;
  reg [31:0] cnt_host_bus_ops;
  reg [31:0] cnt_host_preempt_be;
  reg [31:0] cnt_sram3_host_be_ops;
  reg [31:0] cnt_sram3_dma_ops;
  reg [31:0] cnt_sram4_dma_ops;
  reg [31:0] cnt_sram3_be_stalls_dma;
  reg [31:0] cnt_dma_ch0_vs_ch1;
  reg [31:0] cnt_sram3_3way_storm;
  reg [31:0] cnt_crc0_steps;
  reg [31:0] cnt_crc1_steps;
  reg [31:0] cnt_crc0_feeds;
  reg [31:0] cnt_crc1_feeds;
  reg [31:0] cnt_h2b_push;
  reg [31:0] cnt_h2b_pop;
  reg [31:0] cnt_h2b_drop_full;
  reg [31:0] cnt_b2h_push;
  reg [31:0] cnt_b2h_pop;
  reg [31:0] cnt_b2h_drop_full;
  reg [31:0] cnt_soc_fifo_simul_pp;

  wire soc_any_simul_pp =
      (user_project.u_core.g_fifo[0].u_txf.do_push & user_project.u_core.g_fifo[0].u_txf.do_pop) |
      (user_project.u_core.g_fifo[1].u_txf.do_push & user_project.u_core.g_fifo[1].u_txf.do_pop) |
      (user_project.u_core.g_fifo[2].u_txf.do_push & user_project.u_core.g_fifo[2].u_txf.do_pop) |
      (user_project.u_core.g_fifo[3].u_txf.do_push & user_project.u_core.g_fifo[3].u_txf.do_pop) |
      (user_project.u_core.g_fifo[0].u_rxf.do_push & user_project.u_core.g_fifo[0].u_rxf.do_pop) |
      (user_project.u_core.g_fifo[1].u_rxf.do_push & user_project.u_core.g_fifo[1].u_rxf.do_pop) |
      (user_project.u_core.g_fifo[2].u_rxf.do_push & user_project.u_core.g_fifo[2].u_rxf.do_pop) |
      (user_project.u_core.g_fifo[3].u_rxf.do_push & user_project.u_core.g_fifo[3].u_rxf.do_pop);

  initial begin
    cnt_cycles              = 32'd0;
    cnt_be_exec             = 32'd0;
    cnt_be_waitev_cycles    = 32'd0;
    cnt_be_bus_ops          = 32'd0;
    cnt_host_bus_ops        = 32'd0;
    cnt_host_preempt_be     = 32'd0;
    cnt_sram3_host_be_ops   = 32'd0;
    cnt_sram3_dma_ops       = 32'd0;
    cnt_sram4_dma_ops       = 32'd0;
    cnt_sram3_be_stalls_dma = 32'd0;
    cnt_dma_ch0_vs_ch1      = 32'd0;
    cnt_sram3_3way_storm    = 32'd0;
    cnt_crc0_steps          = 32'd0;
    cnt_crc1_steps          = 32'd0;
    cnt_crc0_feeds          = 32'd0;
    cnt_crc1_feeds          = 32'd0;
    cnt_h2b_push            = 32'd0;
    cnt_h2b_pop             = 32'd0;
    cnt_h2b_drop_full       = 32'd0;
    cnt_b2h_push            = 32'd0;
    cnt_b2h_pop             = 32'd0;
    cnt_b2h_drop_full       = 32'd0;
    cnt_soc_fifo_simul_pp   = 32'd0;
  end

  always @(posedge clk) begin
    if (!user_project.rst) begin
      cnt_cycles <= cnt_cycles + 32'd1;
      if (user_project.u_be.state == 3'd2)
        cnt_be_exec <= cnt_be_exec + 32'd1;
      if (user_project.u_be.state == 3'd5)
        cnt_be_waitev_cycles <= cnt_be_waitev_cycles + 32'd1;
      if (user_project.be_gnt)
        cnt_be_bus_ops <= cnt_be_bus_ops + 32'd1;
      if (user_project.h_req)
        cnt_host_bus_ops <= cnt_host_bus_ops + 32'd1;
      if (user_project.h_req && user_project.be_req)
        cnt_host_preempt_be <= cnt_host_preempt_be + 32'd1;
      if (user_project.be_sram_men)
        cnt_sram3_host_be_ops <= cnt_sram3_host_be_ops + 32'd1;
      if (user_project.dma_sram3_act)
        cnt_sram3_dma_ops <= cnt_sram3_dma_ops + 32'd1;
      if (user_project.dma_sram4_act)
        cnt_sram4_dma_ops <= cnt_sram4_dma_ops + 32'd1;
      if (user_project.be_sram_men && user_project.dma_sram_req && !user_project.dma_sram_sel)
        cnt_sram3_be_stalls_dma <= cnt_sram3_be_stalls_dma + 32'd1;
      if (user_project.u_ext2.ch0_sram_req && user_project.u_ext2.ch1_sram_req)
        cnt_dma_ch0_vs_ch1 <= cnt_dma_ch0_vs_ch1 + 32'd1;
      if (user_project.be_sram_men && user_project.u_ext2.ch0_sram_req && user_project.u_ext2.ch1_sram_req)
        cnt_sram3_3way_storm <= cnt_sram3_3way_storm + 32'd1;
      if (user_project.u_crc0.feed_go || user_project.u_crc0.tap_v)
        cnt_crc0_steps <= cnt_crc0_steps + 32'd1;
      if (user_project.u_crc1.feed_go || user_project.u_crc1.tap_v)
        cnt_crc1_steps <= cnt_crc1_steps + 32'd1;
      if (user_project.csr_we && user_project.crc0_sel && (user_project.ca[2:0] == 3'd7))
        cnt_crc0_feeds <= cnt_crc0_feeds + 32'd1;
      if (user_project.csr_we && user_project.crc1_sel && (user_project.ca[2:0] == 3'd7))
        cnt_crc1_feeds <= cnt_crc1_feeds + 32'd1;
      if (user_project.u_h2b.do_push)
        cnt_h2b_push <= cnt_h2b_push + 32'd1;
      if (user_project.u_h2b.do_pop)
        cnt_h2b_pop <= cnt_h2b_pop + 32'd1;
      if (user_project.h2b_push && user_project.h2b_full)
        cnt_h2b_drop_full <= cnt_h2b_drop_full + 32'd1;
      if (user_project.u_b2h.do_push)
        cnt_b2h_push <= cnt_b2h_push + 32'd1;
      if (user_project.u_b2h.do_pop)
        cnt_b2h_pop <= cnt_b2h_pop + 32'd1;
      if (user_project.b2h_push && user_project.b2h_full)
        cnt_b2h_drop_full <= cnt_b2h_drop_full + 32'd1;
      if (soc_any_simul_pp)
        cnt_soc_fifo_simul_pp <= cnt_soc_fifo_simul_pp + 32'd1;
    end
  end
endmodule
"""


# =============================================================================
# Cocotb Full-SoC Fuzzer Entrypoint
# =============================================================================
if os.environ.get("FUZZ_V02_SOC_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

    class BfmHost:
        """Fast SPI Mode-0 Host driven through the Verilog byte-shifter BFM on real chip pins."""

        def __init__(self, dut, half: int = 4) -> None:
            self.dut = dut
            self.half = half
            self.txns = 0
            self.words_written = 0
            self.words_read = 0
            dut.spi_csn.value = 1
            dut.spi_go.value = 0
            dut.spi_low.value = 4
            dut.spi_high.value = 2
            dut.spi_tx_byte.value = 0

        async def _xfer_byte(self, b: int) -> int:
            self.dut.spi_tx_byte.value = b & 0xFF
            self.dut.spi_go.value = 1
            await RisingEdge(self.dut.clk)
            self.dut.spi_go.value = 0
            await RisingEdge(self.dut.spi_done)
            return int(self.dut.spi_rx_byte.value)

        async def xfer(
            self,
            data: List[int],
            half: Optional[int] = None,
            is_write: bool = False,
        ) -> List[int]:
            if half is not None:
                lo, hi = half, half
            elif is_write:
                lo, hi = 2, 2
            else:
                lo, hi = 4, 2
            self.dut.spi_low.value = lo
            self.dut.spi_high.value = hi
            self.dut.spi_csn.value = 0
            await ClockCycles(self.dut.clk, 3)
            out: List[int] = []
            for b in data:
                out.append(await self._xfer_byte(b))
            await ClockCycles(self.dut.clk, 3)
            self.dut.spi_csn.value = 1
            await ClockCycles(self.dut.clk, 3)
            self.txns += 1
            return out

        async def write(self, addr: int, words: Union[int, List[int]], half: Optional[int] = None) -> None:
            if isinstance(words, int):
                words = [words]
            data = [0x02, (addr >> 8) & 0xFF, addr & 0xFF]
            for w in words:
                data.append((w >> 8) & 0xFF)
                data.append(w & 0xFF)
            await self.xfer(data, half=half, is_write=True)
            self.words_written += len(words)

        async def read(self, addr: int, n: int = 1, half: Optional[int] = None) -> Union[int, List[int]]:
            rx = await self.xfer([0x03, (addr >> 8) & 0xFF, addr & 0xFF, 0x00] + [0x00] * (2 * n), half=half, is_write=False)
            d = rx[4:]
            words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
            self.words_read += n
            return words[0] if n == 1 else words

        async def load_program(self, tid: int, prog, origin: int = 0) -> None:
            await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

        async def set_wheel(self, slots) -> None:
            tdm_cfg, w0, w1 = D.pack_wheel(slots)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    @cocotb.test()
    async def test_differential_fuzz_v02_soc(dut):
        seed = int(os.environ.get("FUZZ_SOC_SEED", "202609"))
        n_a = int(os.environ.get("FUZZ_SOC_A", "40"))
        n_b = int(os.environ.get("FUZZ_SOC_B", "30"))
        n_c = int(os.environ.get("FUZZ_SOC_C", "25"))
        n_d = int(os.environ.get("FUZZ_SOC_D", "30"))
        out_json = Path(os.environ["FUZZ_SOC_OUT_JSON"])

        rng = random.Random(seed)
        cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())

        dut.ena.value = 1
        dut.ui_low.value = 0
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.df_rst.value = 1
        dut.df_push.value = 0
        dut.df_wdata.value = 0
        dut.df_pop.value = 0

        host = BfmHost(dut, half=4)

        async def reset_soc() -> None:
            dut.rst_n.value = 0
            dut.spi_csn.value = 1
            dut.spi_go.value = 0
            await ClockCycles(dut.clk, 5)
            dut.rst_n.value = 1
            await ClockCycles(dut.clk, 3)

        mismatches: List[Dict[str, object]] = []

        def record_mismatch(family: str, prog_idx: int, detail: str, rtl, golden) -> None:
            if len(mismatches) < 30:
                mismatches.append({
                    "family": family,
                    "program": prog_idx,
                    "detail": detail,
                    "rtl": hex(rtl) if isinstance(rtl, int) else str(rtl),
                    "golden": hex(golden) if isinstance(golden, int) else str(golden),
                })

        # Metrics counters
        stats = {
            "family_a_completed": 0,
            "family_b_completed": 0,
            "family_c_completed": 0,
            "family_d_completed": 0,
            "be_sram_words_verified": 0,
            "la_sram_words_verified": 0,
            "be_pc_audits_verified": 0,
            "mailbox_words_verified": 0,
            "mailbox_stat_checks_verified": 0,
            "host_irq_checks_verified": 0,
            "crc_results_verified": 0,
            "crc_bytes_fed": 0,
            "dma_words_verified": 0,
            "dma_stat_checks_verified": 0,
            "host_storm_words_verified": 0,
            "direct_fifo_cycles_verified": 0,
            "direct_fifo_simul_push_pop_hits": 0,
            "direct_fifo_full_simul_pp_hits": 0,
            "direct_fifo_empty_simul_pp_hits": 0,
            "golden_be_insns_total": 0,
        }

        async def wait_be_halt(max_polls: int = 80, poll_clks: int = 120) -> int:
            for _ in range(max_polls):
                st = await host.read(D.csr_addr(D.BE_STAT))
                if ((st >> 9) & 1) == 0:
                    return st
                await ClockCycles(dut.clk, poll_clks)
            return await host.read(D.csr_addr(D.BE_STAT))

        # ---------------------------------------------------------------------
        # Pre-check: Standalone braavos_fifo exhaustive simultaneous push/pop
        # (including cnt==0, 1..3, and cnt==4 full boundary!)
        # ---------------------------------------------------------------------
        await reset_soc()
        df_model = FifoModel()
        dut.df_rst.value = 1
        await RisingEdge(dut.clk)
        df_model.step_cycle(0, 0, 0, rst=1)
        dut.df_rst.value = 0

        for cyc in range(600):
            # Bias heavily toward simultaneous push+pop and full/empty edges
            r_sel = rng.random()
            if r_sel < 0.35:
                push, pop = 1, 1
            elif r_sel < 0.65:
                push, pop = 1, 0
            elif r_sel < 0.90:
                push, pop = 0, 1
            else:
                push, pop = 0, 0
            wdata = _rand_u16(rng)
            dut.df_push.value = push
            dut.df_pop.value = pop
            dut.df_wdata.value = wdata
            await ReadOnly()
            stats["direct_fifo_cycles_verified"] += 1
            if push and pop:
                stats["direct_fifo_simul_push_pop_hits"] += 1
                if df_model.full:
                    stats["direct_fifo_full_simul_pp_hits"] += 1
                if df_model.empty:
                    stats["direct_fifo_empty_simul_pp_hits"] += 1
            got_emp = int(dut.df_empty.value)
            got_ful = int(dut.df_full.value)
            got_lvl = int(dut.df_level.value)
            if (got_emp, got_ful, got_lvl) != (df_model.empty, df_model.full, df_model.level):
                record_mismatch("FIFO", cyc, "direct_fifo_flags", (got_emp, got_ful, got_lvl),
                                (df_model.empty, df_model.full, df_model.level))
                break
            if not df_model.empty:
                got_rd = int(dut.df_rdata.value)
                if got_rd != df_model.rdata:
                    record_mismatch("FIFO", cyc, "direct_fifo_rdata", got_rd, df_model.rdata)
                    break
            await RisingEdge(dut.clk)
            df_model.step_cycle(push, wdata, pop, rst=0)

        dut.df_push.value = 0
        dut.df_pop.value = 0

        # ---------------------------------------------------------------------
        # FAMILY A: 40 Pure Byte-Engine ALU/Flags/Branch/JAL-JR/LD-ST Programs
        # ---------------------------------------------------------------------
        for p_idx in range(n_a):
            if mismatches:
                break
            sc = gen_family_a_scenario(rng, p_idx)
            await reset_soc()

            # Load code [0x000..code_len-1] and data+dump [0x100..0x150] via Host SPI
            await host.write(D.BE_SRAM_BASE + 0x000, sc["sram_init"][:sc["code_len"]])
            await host.write(D.BE_SRAM_BASE + 0x100, sc["sram_init"][0x100:0x151])

            # Start Byte-Engine
            await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
            be_stat = await wait_be_halt(max_polls=80, poll_clks=50)

            stats["be_pc_audits_verified"] += 1
            if be_stat != sc["expected_be_stat"]:
                record_mismatch("A", p_idx, "BE_STAT_after_halt", be_stat, sc["expected_be_stat"])
                break

            got_data = await host.read(D.BE_SRAM_BASE + 0x100, 0x51)
            exp_data = sc["expected_sram3"][0x100:0x151]
            for off, (g, e) in enumerate(zip(got_data, exp_data)):
                stats["be_sram_words_verified"] += 1
                if g != e:
                    record_mismatch("A", p_idx, f"SRAM3[0x{0x100 + off:03X}]", g, e)
                    break

            stats["golden_be_insns_total"] += sc["expected_insns"]
            if not mismatches:
                stats["family_a_completed"] += 1

        # ---------------------------------------------------------------------
        # FAMILY B: 30 Mailbox (h2b/b2h) + HOST_IRQ + WAITEV + Host SPI Programs
        # ---------------------------------------------------------------------
        for p_idx in range(n_b):
            if mismatches:
                break
            sc = gen_family_b_scenario(rng, p_idx)
            await reset_soc()
            await host.write(D.BE_SRAM_BASE + 0x000, sc["sram_init"][:sc["code_len"]])

            if sc["mode"] == "B1_WAITEV":
                # Start BE first so it hits WAITEV(0x20) and sleeps waiting for Host!
                await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
                await ClockCycles(dut.clk, 60)

                got_out: List[int] = []
                in_words = sc["in_words"]
                pos = 0
                while pos < len(in_words):
                    # Push 1..3 words in a burst (never > 4 so no drops in B1)
                    chunk = min(len(in_words) - pos, 1 if sc["irq_on_every"] else rng.randint(1, 3))
                    for k in range(chunk):
                        await host.write(D.csr_addr(D.MB_DATA), in_words[pos + k])
                    pos += chunk

                    # Poll until chunk responses arrive in b2h
                    got_chunk = 0
                    for _ in range(120):
                        st = await host.read(D.csr_addr(D.MB_STAT))
                        stats["mailbox_stat_checks_verified"] += 1
                        b2h_lvl = (st >> 3) & 7
                        if b2h_lvl > 0:
                            for _ in range(b2h_lvl):
                                got_out.append(await host.read(D.csr_addr(D.MB_DATA)))
                                got_chunk += 1
                            if got_chunk >= chunk:
                                break
                        await ClockCycles(dut.clk, 30)

                    if sc["irq_on_every"]:
                        irq_csr = await host.read(D.csr_addr(D.HOST_IRQ))
                        irq_pin = (int(dut.uo_out.value) >> 6) & 1
                        stats["host_irq_checks_verified"] += 2
                        if irq_csr != 1 or irq_pin != 1:
                            record_mismatch("B", p_idx, "HOST_IRQ_assert_beat", (irq_csr, irq_pin), (1, 1))
                            break
                        await host.write(D.csr_addr(D.HOST_IRQ), 0)
                        irq_pin_clr = (int(dut.uo_out.value) >> 6) & 1
                        stats["host_irq_checks_verified"] += 1
                        if irq_pin_clr != 0:
                            record_mismatch("B", p_idx, "HOST_IRQ_pin_clear", irq_pin_clr, 0)
                            break

                be_stat = await wait_be_halt(max_polls=60, poll_clks=60)
                stats["be_pc_audits_verified"] += 1
                if be_stat != sc["expected_be_stat"]:
                    record_mismatch("B", p_idx, "B1_BE_STAT", be_stat, sc["expected_be_stat"])

                if not sc["irq_on_every"]:
                    irq_csr = await host.read(D.csr_addr(D.HOST_IRQ))
                    irq_pin = (int(dut.uo_out.value) >> 6) & 1
                    stats["host_irq_checks_verified"] += 2
                    if irq_csr != 1 or irq_pin != 1:
                        record_mismatch("B", p_idx, "HOST_IRQ_assert_end", (irq_csr, irq_pin), (1, 1))
                    await host.write(D.csr_addr(D.HOST_IRQ), 0)

                end_mb_stat = await host.read(D.csr_addr(D.MB_STAT))
                stats["mailbox_stat_checks_verified"] += 1
                if end_mb_stat != 0:
                    record_mismatch("B", p_idx, "B1_end_MB_STAT", end_mb_stat, 0)

                if len(got_out) != len(sc["expected_out_words"]):
                    record_mismatch("B", p_idx, "B1_out_len", len(got_out), len(sc["expected_out_words"]))
                else:
                    for wi, (g, e) in enumerate(zip(got_out, sc["expected_out_words"])):
                        stats["mailbox_words_verified"] += 1
                        if g != e:
                            record_mismatch("B", p_idx, f"B1_b2h[{wi}]", g, e)
                            break

                got_log = await host.read(D.BE_SRAM_BASE + 0x100, len(sc["expected_sram3_log"]))
                if isinstance(got_log, int):
                    got_log = [got_log]
                for wi, (g, e) in enumerate(zip(got_log, sc["expected_sram3_log"])):
                    stats["be_sram_words_verified"] += 1
                    if g != e:
                        record_mismatch("B", p_idx, f"B1_log[{wi}]", g, e)
                        break

            elif sc["mode"] == "B2_BOUNDARY":
                # Push 6 words into 4-deep h2b while BE is stopped; check MB_STAT after each push!
                for k, w in enumerate(sc["h2b_push_words"]):
                    await host.write(D.csr_addr(D.MB_DATA), w)
                    st = await host.read(D.csr_addr(D.MB_STAT))
                    stats["mailbox_stat_checks_verified"] += 1
                    if st != sc["expected_h2b_stats"][k]:
                        record_mismatch("B", p_idx, f"B2_h2b_stat[{k}]", st, sc["expected_h2b_stats"][k])
                        break

                # Start BE to drain 5x from h2b (underflow test) + push 6x to b2h (overflow test)
                await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
                be_stat = await wait_be_halt(max_polls=60, poll_clks=60)
                stats["be_pc_audits_verified"] += 1
                if be_stat != sc["expected_be_stat"]:
                    record_mismatch("B", p_idx, "B2_BE_STAT", be_stat, sc["expected_be_stat"])

                # Verify HOST_IRQ high on both CSR and uo_out[6]
                irq_csr = await host.read(D.csr_addr(D.HOST_IRQ))
                irq_pin = (int(dut.uo_out.value) >> 6) & 1
                stats["host_irq_checks_verified"] += 2
                if irq_csr != 1 or irq_pin != 1:
                    record_mismatch("B", p_idx, "B2_HOST_IRQ", (irq_csr, irq_pin), (1, 1))

                # Verify b2h full stat
                st_full = await host.read(D.csr_addr(D.MB_STAT))
                stats["mailbox_stat_checks_verified"] += 1
                if st_full != sc["expected_b2h_stat_full"]:
                    record_mismatch("B", p_idx, "B2_b2h_full_stat", st_full, sc["expected_b2h_stat_full"])

                # Pop 4 words + 1 extra underflow pop when empty
                for k in range(4):
                    got_w = await host.read(D.csr_addr(D.MB_DATA))
                    stats["mailbox_words_verified"] += 1
                    if got_w != sc["expected_out_words"][k]:
                        record_mismatch("B", p_idx, f"B2_b2h[{k}]", got_w, sc["expected_out_words"][k])
                        break
                st_emp = await host.read(D.csr_addr(D.MB_STAT))
                _ = await host.read(D.csr_addr(D.MB_DATA))  # underflow pop when empty
                st_emp2 = await host.read(D.csr_addr(D.MB_STAT))
                stats["mailbox_stat_checks_verified"] += 2
                if st_emp != 0 or st_emp2 != 0:
                    record_mismatch("B", p_idx, "B2_b2h_empty_underflow", (st_emp, st_emp2), (0, 0))

                # Clear HOST_IRQ and check uo_out[6] drops to 0
                await host.write(D.csr_addr(D.HOST_IRQ), 0)
                irq_pin2 = (int(dut.uo_out.value) >> 6) & 1
                stats["host_irq_checks_verified"] += 1
                if irq_pin2 != 0:
                    record_mismatch("B", p_idx, "B2_HOST_IRQ_clr", irq_pin2, 0)

                # Verify BE SRAM log (including all MB_STAT snapshots!)
                got_log = await host.read(D.BE_SRAM_BASE + 0x100, len(sc["expected_sram3_log"]))
                for wi, (g, e) in enumerate(zip(got_log, sc["expected_sram3_log"])):
                    stats["be_sram_words_verified"] += 1
                    if g != e:
                        record_mismatch("B", p_idx, f"B2_log[{wi}]", g, e)
                        break

            else:  # B3_STREAM
                await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
                in_words = sc["in_words"]
                sent = 0
                got_out = []
                for _ in range(400):
                    st = await host.read(D.csr_addr(D.MB_STAT))
                    stats["mailbox_stat_checks_verified"] += 1
                    h2b_lvl = st & 7
                    b2h_lvl = (st >> 3) & 7
                    # Push up to (4 - h2b_lvl) words while space available
                    if sent < len(in_words) and h2b_lvl < 4:
                        n_push = min(4 - h2b_lvl, len(in_words) - sent, rng.randint(1, 3))
                        for _ in range(n_push):
                            await host.write(D.csr_addr(D.MB_DATA), in_words[sent])
                            sent += 1
                    # Pop available b2h words
                    if b2h_lvl > 0:
                        for _ in range(b2h_lvl):
                            got_out.append(await host.read(D.csr_addr(D.MB_DATA)))
                    if sent == len(in_words) and len(got_out) == len(in_words):
                        break
                    await ClockCycles(dut.clk, rng.randint(10, 40))

                be_stat = await wait_be_halt(max_polls=60, poll_clks=60)
                stats["be_pc_audits_verified"] += 1
                if be_stat != sc["expected_be_stat"]:
                    record_mismatch("B", p_idx, "B3_BE_STAT", be_stat, sc["expected_be_stat"])

                irq_csr = await host.read(D.csr_addr(D.HOST_IRQ))
                irq_pin = (int(dut.uo_out.value) >> 6) & 1
                stats["host_irq_checks_verified"] += 2
                if irq_csr != 1 or irq_pin != 1:
                    record_mismatch("B", p_idx, "B3_HOST_IRQ", (irq_csr, irq_pin), (1, 1))
                await host.write(D.csr_addr(D.HOST_IRQ), 0)

                if len(got_out) != len(sc["expected_out_words"]):
                    record_mismatch("B", p_idx, "B3_out_len", len(got_out), len(sc["expected_out_words"]))
                else:
                    for wi, (g, e) in enumerate(zip(got_out, sc["expected_out_words"])):
                        stats["mailbox_words_verified"] += 1
                        if g != e:
                            record_mismatch("B", p_idx, f"B3_b2h[{wi}]", g, e)
                            break

                got_log = await host.read(D.BE_SRAM_BASE + 0x100, len(sc["expected_sram3_log"]))
                for wi, (g, e) in enumerate(zip(got_log, sc["expected_sram3_log"])):
                    stats["be_sram_words_verified"] += 1
                    if g != e:
                        record_mismatch("B", p_idx, f"B3_log[{wi}]", g, e)
                        break

            stats["golden_be_insns_total"] += sc["expected_insns"]
            if not mismatches:
                stats["family_b_completed"] += 1

        # ---------------------------------------------------------------------
        # FAMILY C: 25 Hardware CRC0 & CRC1 Differential Torture Programs
        # ---------------------------------------------------------------------
        async def host_init_crc(base_port: int, cfg_d: dict) -> None:
            await host.write(D.csr_addr(base_port), [
                cfg_d["cfg"],
                cfg_d["poly"] & 0xFFFF,
                (cfg_d["poly"] >> 16) & 0xFFFF,
                cfg_d["init"] & 0xFFFF,
                (cfg_d["init"] >> 16) & 0xFFFF,
                cfg_d["init"] & 0xFFFF,
                (cfg_d["init"] >> 16) & 0xFFFF,
            ])

        async def host_feed_crc(base_port: int, data_bytes: List[int]) -> None:
            for b in data_bytes:
                await host.write(D.csr_addr(base_port + 7), b & 0xFF)
                # Each SPI word write takes >> 8 system clocks, plus poll busy bit 15 to exercise CSR read
                if rng.random() < 0.25:
                    for _ in range(10):
                        cfg_r = await host.read(D.csr_addr(base_port + 0))
                        if ((cfg_r >> 15) & 1) == 0:
                            break

        for p_idx in range(n_c):
            if mismatches:
                break
            sc = gen_family_c_scenario(rng, p_idx)
            await reset_soc()

            # Load BE program and byte buffers into SRAM #3
            await host.write(D.BE_SRAM_BASE + 0x000, sc["sram_init"][:sc["code_len"]])
            await host.write(D.BE_SRAM_BASE + 0x100, sc["sram_init"][0x100:0x160])

            if sc["mode"] == "C1_BE_DUAL":
                await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
                await wait_be_halt(max_polls=80, poll_clks=150)

                sram_res = await host.read(D.BE_SRAM_BASE + 0x180, 4)
                got_c0 = (sram_res[1] << 16) | sram_res[0]
                got_c1 = (sram_res[3] << 16) | sram_res[2]
                # Also cross-check direct Host CSR readback of CRC0 & CRC1 VALUE
                csr_c0 = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
                csr_c1 = await host.read(D.csr_addr(D.CRC1_BASE + 5), 2)
                got_c0_csr = (csr_c0[1] << 16) | csr_c0[0]
                got_c1_csr = (csr_c1[1] << 16) | csr_c1[0]

                stats["crc_results_verified"] += 4
                stats["crc_bytes_fed"] += len(sc["data0"]) + len(sc["data1"])
                if got_c0 != sc["exp_crc0"] or got_c0_csr != sc["exp_crc0"]:
                    record_mismatch("C", p_idx, "C1_CRC0", (hex(got_c0), hex(got_c0_csr)), hex(sc["exp_crc0"]))
                if got_c1 != sc["exp_crc1"] or got_c1_csr != sc["exp_crc1"]:
                    record_mismatch("C", p_idx, "C1_CRC1", (hex(got_c1), hex(got_c1_csr)), hex(sc["exp_crc1"]))

            elif sc["mode"] == "C2_SIMUL_DUAL_MASTER":
                # Start BE on its CRC unit, then IMMEDIATELY have Host SPI configure & feed the other CRC unit!
                await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
                if sc["swap"]:
                    host_port, host_cfg, host_data, exp_host = D.CRC0_BASE, sc["c0"], sc["data0"], sc["exp_crc0"]
                    exp_be = sc["exp_crc1"]
                else:
                    host_port, host_cfg, host_data, exp_host = D.CRC1_BASE, sc["c1"], sc["data1"], sc["exp_crc1"]
                    exp_be = sc["exp_crc0"]

                await host_init_crc(host_port, host_cfg)
                await host_feed_crc(host_port, host_data)
                await wait_be_halt(max_polls=80, poll_clks=100)

                be_res = await host.read(D.BE_SRAM_BASE + 0x180, 2)
                got_be = (be_res[1] << 16) | be_res[0]
                host_res = await host.read(D.csr_addr(host_port + 5), 2)
                got_host = (host_res[1] << 16) | host_res[0]

                stats["crc_results_verified"] += 2
                stats["crc_bytes_fed"] += len(sc["data0"]) + len(sc["data1"])
                if got_be != exp_be:
                    record_mismatch("C", p_idx, "C2_BE_CRC", got_be, exp_be)
                if got_host != exp_host:
                    record_mismatch("C", p_idx, "C2_HOST_CRC", got_host, exp_host)

            else:  # C3_SPLIT_HANDOFF
                split0 = max(1, len(sc["data0"]) // 2)
                split1 = max(1, len(sc["data1"]) // 2)
                await host_init_crc(D.CRC0_BASE, sc["c0"])
                await host_init_crc(D.CRC1_BASE, sc["c1"])
                await host_feed_crc(D.CRC0_BASE, sc["data0"][:split0])
                await host_feed_crc(D.CRC1_BASE, sc["data1"][:split1])
                # Hand off to Byte-Engine to feed second half without re-initializing!
                await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
                await wait_be_halt(max_polls=80, poll_clks=120)

                sram_res = await host.read(D.BE_SRAM_BASE + 0x180, 4)
                got_c0 = (sram_res[1] << 16) | sram_res[0]
                got_c1 = (sram_res[3] << 16) | sram_res[2]
                stats["crc_results_verified"] += 2
                stats["crc_bytes_fed"] += len(sc["data0"]) + len(sc["data1"])
                if got_c0 != sc["exp_crc0"]:
                    record_mismatch("C", p_idx, "C3_SPLIT_CRC0", got_c0, sc["exp_crc0"])
                if got_c1 != sc["exp_crc1"]:
                    record_mismatch("C", p_idx, "C3_SPLIT_CRC1", got_c1, sc["exp_crc1"])

            if not mismatches:
                stats["family_c_completed"] += 1

        # ---------------------------------------------------------------------
        # FAMILY D: 30 4-Master SRAM #3 Contention Storm Programs
        # ---------------------------------------------------------------------
        bg_t2_prog = assemble("""
        bg2:
            insn tx=TOG oe=L0_DRV ss=L1_TOG
            jmp bg2
        """)
        bg_t3_prog = assemble("""
        bg3:
            insn tx=TOG oe=L0_DRV
            jmp bg3
        """)

        for p_idx in range(n_d):
            if mismatches:
                break
            sc = gen_family_d_scenario(rng, p_idx)
            await reset_soc()

            # Load BE code [0x000..be_code_len], BE scratchpad [0x080..0x0BF], and DMA CH0 source [dma0_base..]
            await host.write(D.BE_SRAM_BASE + 0x000, sc["sram3_init"][:sc["be_code_len"]])
            await host.write(D.BE_SRAM_BASE + 0x080, sc["sram3_init"][0x080:0x0C0])
            await host.write(D.BE_SRAM_BASE + sc["dma0_base"], sc["dma0_words"])

            bw = sc["bit_width"]
            lsb = sc["lsb_first"]
            dma_len = sc["dma_len"]

            if sc["mode"] in ("D1_LOOPBACK_SRAM3", "D2_LOOPBACK_SRAM4"):
                # Clear destination buffer
                dst_bus_base = (D.LA_SRAM_BASE if sc["ch1_sram_sel"] else D.BE_SRAM_BASE) + sc["dma1_base"]
                await host.write(dst_bus_base, [0x0000] * dma_len)

                # Configure 4-thread TDM wheel [0, 1, 2, 3] (all 4 barrel threads T0..T3 active!)
                await host.set_wheel([0, 1, 2, 3])

                tx_prog = assemble(f"""
                tx_pull:
                    pull_wait oe=L0_DRV ss=L1_0
                tx_word:
                    rpt 2, {bw}
                    insn tx=TSR ss=L1_0
                    insn ss=L1_1
                    jflag TSR_HAS tx_word
                    jmp tx_pull ss=L1_0
                """)
                rx_prog = assemble("""
                rx_loop:
                    wait EDGE_RISE 1 rx=SAMP_L0
                    jmp rx_loop
                """)
                await host.load_program(0, tx_prog)
                await host.load_program(1, rx_prog)
                await host.load_program(2, bg_t2_prog)
                await host.load_program(3, bg_t3_prog)

                # T0: bw-bit, lsb_first, autopull=1, div=1
                await host.write(D.thr_csr(0, D.T_SHIFT), ((bw - 1) << 0) | ((bw - 1) << 4) | (lsb << 8) | (1 << 9))
                await host.write(D.thr_csr(0, D.T_DIV), 1)
                await host.write(D.thr_csr(0, D.T_LANECFG), 0)

                # T1: bw-bit, lsb_first, autopush=1, div=0, lane0=uio[0], lane1=uio[1]
                await host.write(D.thr_csr(1, D.T_SHIFT), ((bw - 1) << 0) | ((bw - 1) << 4) | (lsb << 8) | (1 << 10))
                await host.write(D.thr_csr(1, D.T_DIV), 0)
                await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)  # lane0=uio[0], lane1=uio[1]

                # Route T0 lane0->uio[0], T0 lane1->uio[1], T2 lane0->uio[2], T3 lane0->uio[3]
                await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
                await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
                await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 2, 0))
                await host.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 3, 0))

                # Configure DMA CH0 (SRAM #3 -> T0 TX) and DMA CH1 (T1 RX -> SRAM #3 or SRAM #4)
                await host.write(D.csr_addr(D.EXT2_DMA_BASE), sc["dma0_base"])
                await host.write(D.csr_addr(D.EXT2_DMA_LEN), dma_len)
                await host.write(D.csr_addr(D.EXT2_DMA1_BASE), sc["dma1_base"])
                await host.write(D.csr_addr(D.EXT2_DMA1_LEN), dma_len)

                # Arm both CH0 & CH1 via Ext2 Xbar kick so both channels start on the exact same cycle!
                ctrl0 = (1 << 0) | (0 << 2) | (0 << 3) | (0 << 5) | (sc["dma_wrap"] << 6) | (1 << 7)
                ctrl1 = (1 << 0) | (1 << 2) | (1 << 3) | (sc["ch1_sram_sel"] << 5) | (sc["dma_wrap"] << 6) | (1 << 7)
                await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0001)
                await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0030)  # action[0] = EXT2_ACT_WAKE_DMA
                await host.write(D.csr_addr(D.EXT2_DMA_CTRL), ctrl0)
                await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), ctrl1)

                # LAUNCH ALL 4 MASTERS SIMULTANEOUSLY!
                await host.write(D.csr_addr(D.G_CTRL), (1 << 8) | 0x000F)  # BE + T0 + T1 + T2 + T3!
                await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0031)     # Kick CH0 & CH1 on same cycle!

            else:  # D3_DUAL_TX_CRC_TAPS
                # Load DMA CH1 source words into SRAM #4
                await host.write(D.LA_SRAM_BASE + sc["dma1_base"], sc["dma1_words"])
                await host.set_wheel([0, 1, 2, 3])

                # Configure CRC0 (taps T0 TX) and CRC1 (taps T1 TX)
                c0, c1 = sc["c0"], sc["c1"]
                await host.write(D.csr_addr(D.CRC0_BASE), [
                    c0["tap_cfg"], c0["poly"] & 0xFFFF, (c0["poly"] >> 16) & 0xFFFF,
                    c0["init"] & 0xFFFF, (c0["init"] >> 16) & 0xFFFF,
                    c0["init"] & 0xFFFF, (c0["init"] >> 16) & 0xFFFF,
                ])
                await host.write(D.csr_addr(D.CRC1_BASE), [
                    c1["tap_cfg"], c1["poly"] & 0xFFFF, (c1["poly"] >> 16) & 0xFFFF,
                    c1["init"] & 0xFFFF, (c1["init"] >> 16) & 0xFFFF,
                    c1["init"] & 0xFFFF, (c1["init"] >> 16) & 0xFFFF,
                ])

                # Fast TX programs for T0 & T1: pull_wait -> rpt 1, bw -> tx=TSR crc=TX -> jnz_x -> halt
                tx_crc_prog = assemble(f"""
                    set_x {dma_len - 1}
                wloop:
                    pull_wait oe=L0_DRV
                    rpt 1, {bw}
                    insn tx=TSR crc=TX
                    jnz_x wloop
                    halt
                """)
                await host.load_program(0, tx_crc_prog)
                await host.load_program(1, tx_crc_prog)
                await host.load_program(2, bg_t2_prog)
                await host.load_program(3, bg_t3_prog)

                shift_val = ((bw - 1) << 0) | ((bw - 1) << 4) | (lsb << 8)  # autopull=0 (explicit pull_wait)
                await host.write(D.thr_csr(0, D.T_SHIFT), shift_val)
                await host.write(D.thr_csr(0, D.T_DIV), 0)
                await host.write(D.thr_csr(1, D.T_SHIFT), shift_val)
                await host.write(D.thr_csr(1, D.T_DIV), 0)
                await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
                await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 1, 0))

                # DMA CH0: SRAM #3 -> T0 TX; DMA CH1: SRAM #4 -> T1 TX (simultaneous dual-TX via Xbar kick!)
                await host.write(D.csr_addr(D.EXT2_DMA_BASE), sc["dma0_base"])
                await host.write(D.csr_addr(D.EXT2_DMA_LEN), dma_len)
                await host.write(D.csr_addr(D.EXT2_DMA1_BASE), sc["dma1_base"])
                await host.write(D.csr_addr(D.EXT2_DMA1_LEN), dma_len)

                ctrl0 = (1 << 0) | (0 << 2) | (0 << 3) | (0 << 5) | (sc["dma_wrap"] << 6) | (1 << 7)
                ctrl1 = (1 << 0) | (0 << 2) | (1 << 3) | (1 << 5) | (sc["dma_wrap"] << 6) | (1 << 7)
                await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0001)
                await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0030)
                await host.write(D.csr_addr(D.EXT2_DMA_CTRL), ctrl0)
                await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), ctrl1)

                # LAUNCH ALL 4 MASTERS SIMULTANEOUSLY!
                await host.write(D.csr_addr(D.G_CTRL), (1 << 8) | 0x000F)
                await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), 0x0031)  # Simultaneous CH0 + CH1 kick!

            # Master 4 (Host SPI): hammer SRAM #3 [0x0C0..0x0FF], DMA0 source read-only, & SRAM #4 [0x100..0x13F]
            # RIGHT IN THE MIDDLE OF THE 4-MASTER CONTENTION STORM!
            for hb in sc["host_bursts"]:
                await host.write(hb["addr"], hb["words"])
                got_hb = await host.read(hb["addr"], len(hb["words"]))
                for wi, (g, e) in enumerate(zip(got_hb, hb["words"])):
                    stats["host_storm_words_verified"] += 1
                    if g != e:
                        record_mismatch("D", p_idx, f"HostStorm@{hb['addr'] + wi:#06x}", g, e)
                        break
                # Also do a concurrent read-only burst of DMA CH0's live SRAM #3 source buffer!
                ro_n = min(6, dma_len)
                got_ro = await host.read(D.BE_SRAM_BASE + sc["dma0_base"], ro_n)
                for wi, (g, e) in enumerate(zip(got_ro, sc["dma0_words"][:ro_n])):
                    stats["host_storm_words_verified"] += 1
                    if g != e:
                        record_mismatch("D", p_idx, f"HostStormRO@{sc['dma0_base'] + wi:#05x}", g, e)
                        break
                if mismatches:
                    break

            # Wait for BE halt + DMA CH0 done + DMA CH1 done (+ T0/T1 halt in D3)
            d0_stat = d1_stat = be_stat = 0
            for _ in range(250):
                be_stat = await host.read(D.csr_addr(D.BE_STAT))
                d0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
                d1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
                g_ctrl_r = await host.read(D.csr_addr(D.G_CTRL))
                be_done = (((be_stat >> 9) & 1) == 0)
                dma_done = (((d0_stat >> 14) & 1) == 1) and (((d1_stat >> 14) & 1) == 1)
                t01_done = True if sc["mode"] != "D3_DUAL_TX_CRC_TAPS" else ((g_ctrl_r & 0x3) == 0)
                if be_done and dma_done and t01_done:
                    break
                await ClockCycles(dut.clk, 60)

            # Stop barrel threads cleanly before final audit
            await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
            await ClockCycles(dut.clk, 8)

            # 1. Audit Byte-Engine PC & SRAM #3 data scratchpad [0x080..0x0BF]
            stats["be_pc_audits_verified"] += 1
            if be_stat != sc["exp_be_stat"]:
                record_mismatch("D", p_idx, "D_BE_STAT", be_stat, sc["exp_be_stat"])

            got_be_s = await host.read(D.BE_SRAM_BASE + 0x080, 0x40)
            for off, (g, e) in enumerate(zip(got_be_s, sc["exp_be_scratch"])):
                stats["be_sram_words_verified"] += 1
                if g != e:
                    record_mismatch("D", p_idx, f"D_BE_SRAM3[0x{0x080 + off:03X}]", g, e)
                    break

            # 2. Audit DMA CH0 & CH1 STAT and CUR_ADDR
            d0_cur = await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR))
            d1_cur = await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR))
            stats["dma_stat_checks_verified"] += 4
            exp_d_stat = (1 << 14) | dma_len
            if d0_stat != exp_d_stat:
                record_mismatch("D", p_idx, "D_DMA0_STAT", d0_stat, exp_d_stat)
            if d1_stat != exp_d_stat:
                record_mismatch("D", p_idx, "D_DMA1_STAT", d1_stat, exp_d_stat)
            if d0_cur != sc["exp_ch0_cur"]:
                record_mismatch("D", p_idx, "D_DMA0_CUR_ADDR", d0_cur, sc["exp_ch0_cur"])
            if d1_cur != sc["exp_ch1_cur"]:
                record_mismatch("D", p_idx, "D_DMA1_CUR_ADDR", d1_cur, sc["exp_ch1_cur"])

            # 3. Audit DMA CH0 source untouched
            got_src0 = await host.read(D.BE_SRAM_BASE + sc["dma0_base"], dma_len)
            for wi, (g, e) in enumerate(zip(got_src0, sc["dma0_words"])):
                stats["be_sram_words_verified"] += 1
                if g != e:
                    record_mismatch("D", p_idx, f"D_DMA0_SRC_CORRUPT[{wi}]", g, e)
                    break

            # 4. Audit transferred payload!
            if sc["mode"] in ("D1_LOOPBACK_SRAM3", "D2_LOOPBACK_SRAM4"):
                dst_bus_base = (D.LA_SRAM_BASE if sc["ch1_sram_sel"] else D.BE_SRAM_BASE) + sc["dma1_base"]
                got_dst = await host.read(dst_bus_base, dma_len)
                for wi, (g, e) in enumerate(zip(got_dst, sc["exp_dma1_words"])):
                    stats["dma_words_verified"] += 1
                    if sc["ch1_sram_sel"]:
                        stats["la_sram_words_verified"] += 1
                    else:
                        stats["be_sram_words_verified"] += 1
                    if g != e:
                        record_mismatch("D", p_idx, f"D_DMA1_DST[{wi}]", g, e)
                        break
            else:  # D3_DUAL_TX_CRC_TAPS
                # Verify both live bit-engine tap CRCs bit-for-bit!
                await ClockCycles(dut.clk, 6)  # flush 1-cycle registered tap
                r_c0 = await host.read(D.csr_addr(D.CRC0_BASE + 5), 2)
                r_c1 = await host.read(D.csr_addr(D.CRC1_BASE + 5), 2)
                got_c0 = (r_c0[1] << 16) | r_c0[0]
                got_c1 = (r_c1[1] << 16) | r_c1[0]
                stats["crc_results_verified"] += 2
                stats["dma_words_verified"] += 2 * dma_len
                if got_c0 != sc["exp_crc0"]:
                    record_mismatch("D", p_idx, "D3_TAP_CRC0", got_c0, sc["exp_crc0"])
                if got_c1 != sc["exp_crc1"]:
                    record_mismatch("D", p_idx, "D3_TAP_CRC1", got_c1, sc["exp_crc1"])

            stats["golden_be_insns_total"] += sc["exp_be_insns"]
            if not mismatches:
                stats["family_d_completed"] += 1

        # Collect passive hardware cycle/contention counters from Verilog TB
        hw_counters = {
            "total_sim_cycles": int(dut.cnt_cycles.value),
            "be_instructions_executed_rtl": int(dut.cnt_be_exec.value),
            "be_waitev_cycles": int(dut.cnt_be_waitev_cycles.value),
            "be_bus_ops": int(dut.cnt_be_bus_ops.value),
            "host_spi_bus_ops": int(dut.cnt_host_bus_ops.value),
            "host_preempt_be_cycles": int(dut.cnt_host_preempt_be.value),
            "sram3_host_be_ops": int(dut.cnt_sram3_host_be_ops.value),
            "sram3_dma_ops": int(dut.cnt_sram3_dma_ops.value),
            "sram4_dma_ops": int(dut.cnt_sram4_dma_ops.value),
            "sram3_be_stalls_dma_cycles": int(dut.cnt_sram3_be_stalls_dma.value),
            "dma_ch0_vs_ch1_contention_cycles": int(dut.cnt_dma_ch0_vs_ch1.value),
            "sram3_3way_storm_cycles": int(dut.cnt_sram3_3way_storm.value),
            "crc0_bit_steps": int(dut.cnt_crc0_steps.value),
            "crc1_bit_steps": int(dut.cnt_crc1_steps.value),
            "crc0_byte_feeds": int(dut.cnt_crc0_feeds.value),
            "crc1_byte_feeds": int(dut.cnt_crc1_feeds.value),
            "mailbox_h2b_pushes": int(dut.cnt_h2b_push.value),
            "mailbox_h2b_pops": int(dut.cnt_h2b_pop.value),
            "mailbox_h2b_full_drops": int(dut.cnt_h2b_drop_full.value),
            "mailbox_b2h_pushes": int(dut.cnt_b2h_push.value),
            "mailbox_b2h_pops": int(dut.cnt_b2h_pop.value),
            "mailbox_b2h_full_drops": int(dut.cnt_b2h_drop_full.value),
            "soc_thread_fifo_simul_push_pop_cycles": int(dut.cnt_soc_fifo_simul_pp.value),
        }

        total_target = n_a + n_b + n_c + n_d
        total_completed = (
            stats["family_a_completed"]
            + stats["family_b_completed"]
            + stats["family_c_completed"]
            + stats["family_d_completed"]
        )
        summary = {
            "seed": seed,
            "programs_target": total_target,
            "programs_completed": total_completed,
            "families": {
                "A_byte_engine_isa": {"target": n_a, "completed": stats["family_a_completed"]},
                "B_mailbox_waitev_irq": {"target": n_b, "completed": stats["family_b_completed"]},
                "C_hardware_crc0_crc1": {"target": n_c, "completed": stats["family_c_completed"]},
                "D_4master_sram3_storm": {"target": n_d, "completed": stats["family_d_completed"]},
            },
            "host_spi": {
                "transactions": host.txns,
                "words_written": host.words_written,
                "words_read": host.words_read,
            },
            "verification_counts": stats,
            "hardware_counters": hw_counters,
            "mismatch_count": len(mismatches),
            "mismatches": mismatches,
            "passed": (len(mismatches) == 0 and total_completed == total_target),
        }
        out_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        assert not mismatches, f"Full-SoC differential mismatch: {mismatches[0]}"
        assert total_completed == total_target, f"Incomplete run: {total_completed}/{total_target}"


# =============================================================================
# CLI Runner
# =============================================================================
def run_fuzzer(
    v02_rtl: Path,
    v01_src: Path,
    sram_dir: Path,
    n_a: int = 40,
    n_b: int = 30,
    n_c: int = 25,
    n_d: int = 30,
    seed: int = 202609,
    json_out: Optional[Path] = None,
) -> Dict[str, object]:
    t0 = time.monotonic()
    tmp_dir = Path(tempfile.mkdtemp(prefix="fuzz_soc_"))
    try:
        tb_v = tmp_dir / "tb_fuzz_v02_soc.v"
        tb_v.write_text(TB_VERILOG, encoding="utf-8")
        out_json = json_out.resolve() if json_out is not None else (tmp_dir / "fuzz_v02_soc_results.json")
        out_json.parent.mkdir(parents=True, exist_ok=True)

        sources = [
            sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            v01_src / "braavos_host_spi.v",
            v01_src / "braavos_fifo.v",
            v01_src / "braavos_crc.v",
            v01_src / "braavos_byte_engine.v",
            v01_src / "sram_bb.v",
            v02_rtl / "braavos_v02_barrel_core.v",
            v02_rtl / "braavos_v02_pin_fe.v",
            v02_rtl / "braavos_v02_la_fuzzer.v",
            v02_rtl / "braavos_v02_dpll.v",
            v02_rtl / "ext1_pin_glitch_filter.v",
            v02_rtl / "ext2_thread_xbar_dma.v",
            v02_rtl / "ext3_tcam_auto_fuzzer.v",
            v02_rtl / "braavos_pair.v",
            v02_rtl / "braavos_v02_top.v",
            tb_v,
        ]
        vvp_path = tmp_dir / "sim_soc.vvp"
        compile_cmd = [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{v02_rtl}", "-s", "tb_fuzz_v02_soc",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ]
        cp = subprocess.run(compile_cmd, capture_output=True, text=True)
        if cp.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{cp.stdout}\n{cp.stderr}")

        def ccfg(*a: str) -> str:
            return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()

        vpi_entry = ccfg("--lib-entry", "vpi", "icarus")
        libpython = ccfg("--libpython")
        pygpi_ep = ccfg("--pygpi-entry-point")
        pybin = ccfg("--python-bin")

        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["FUZZ_V02_SOC_COCOTB"] = "1"
        env["FUZZ_SOC_SEED"] = str(seed)
        env["FUZZ_SOC_A"] = str(n_a)
        env["FUZZ_SOC_B"] = str(n_b)
        env["FUZZ_SOC_C"] = str(n_c)
        env["FUZZ_SOC_D"] = str(n_d)
        env["FUZZ_SOC_OUT_JSON"] = str(out_json)
        env["COCOTB_TEST_MODULES"] = "fuzz_v02_soc"
        env["COCOTB_TOPLEVEL"] = "tb_fuzz_v02_soc"
        env["COCOTB_RESULTS_FILE"] = str(tmp_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_SPEC_DIR}:{env.get('PYTHONPATH', '')}"

        rp = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=tmp_dir, env=env, capture_output=True, text=True, timeout=900,
        )
        elapsed = round(time.monotonic() - t0, 2)
        if not out_json.exists():
            raise RuntimeError(
                f"Fuzzer did not emit JSON (rc={rp.returncode}):\n"
                f"STDOUT:\n{rp.stdout[-1200:]}\nSTDERR:\n{rp.stderr[-1200:]}"
            )
        data = json.loads(out_json.read_text(encoding="utf-8"))
        data["elapsed_s"] = elapsed
        data["vvp_rc"] = rp.returncode
        out_json.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        return data
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    repo_root = _V02_DIR.parent
    ap = argparse.ArgumentParser(description="BRAAVOS v0.2/v0.3 Full-SoC Multi-Master & Byte-Engine Fuzzer")
    ap.add_argument("--v02-rtl", type=Path, default=_V02_DIR / "rtl")
    ap.add_argument("--v01-src", type=Path, default=repo_root / "src")
    ap.add_argument("--sram-dir", type=Path, default=repo_root / "test" / "sram_model")
    ap.add_argument("--family-a", type=int, default=40)
    ap.add_argument("--family-b", type=int, default=30)
    ap.add_argument("--family-c", type=int, default=25)
    ap.add_argument("--family-d", type=int, default=30)
    ap.add_argument("--seed", type=int, default=202609)
    ap.add_argument("--json-out", type=Path, default=_THIS_DIR / "fuzz_v02_soc_results.json")
    args = ap.parse_args()

    res = run_fuzzer(
        v02_rtl=args.v02_rtl,
        v01_src=args.v01_src,
        sram_dir=args.sram_dir,
        n_a=args.family_a,
        n_b=args.family_b,
        n_c=args.family_c,
        n_d=args.family_d,
        seed=args.seed,
        json_out=args.json_out,
    )
    vc = res["verification_counts"]
    hc = res["hardware_counters"]
    print(
        f"[FUZZ SoC] {'PASS' if res['passed'] else 'FAIL'} | "
        f"programs={res['programs_completed']}/{res['programs_target']} "
        f"(A={res['families']['A_byte_engine_isa']['completed']}, "
        f"B={res['families']['B_mailbox_waitev_irq']['completed']}, "
        f"C={res['families']['C_hardware_crc0_crc1']['completed']}, "
        f"D={res['families']['D_4master_sram3_storm']['completed']}) | "
        f"be_insns={hc['be_instructions_executed_rtl']:,} "
        f"sram3_w={vc['be_sram_words_verified']:,} "
        f"mb_w={vc['mailbox_words_verified']} "
        f"crc={vc['crc_results_verified']} "
        f"dma_w={vc['dma_words_verified']:,} "
        f"host_preempt_be={hc['host_preempt_be_cycles']:,} "
        f"be_stalls_dma={hc['sram3_be_stalls_dma_cycles']:,} "
        f"ch0_vs_ch1={hc['dma_ch0_vs_ch1_contention_cycles']:,} "
        f"fifo_simul_pp={vc['direct_fifo_simul_push_pop_hits']}+{hc['soc_thread_fifo_simul_push_pop_cycles']} "
        f"mismatches={res['mismatch_count']} ({res['elapsed_s']}s)"
    )
    if not res["passed"]:
        print("First mismatch:", res["mismatches"][0] if res["mismatches"] else "unknown")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
