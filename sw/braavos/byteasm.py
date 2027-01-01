"""BRAAVOS byte-engine assembler.

    label:  op operands          ; comment

    add/sub/and/or/xor/shl/shr/mov rd, rs
    addi rd, rs, imm6            ldi rd, imm8          lui rd, imm8      li rd, imm16 (2 words)
    ld rd, [rs+imm6]             st rd, [rs+imm6]
    in rd, port                  out rd, port          (port 0..255, the CSR map)
    b/beq/bne/bcs/bcc/bmi/bpl label
    jal rd, label   call label (= jal r7)   jr rs   ret (= jr r7)
    waitev mask8    cmpi rd, imm8    andi rd, imm8    shli rd, n    shri rd, n
    halt   nop      .word value      name = value (constant)
"""

import re
import warnings

ALU = {"add": 0, "sub": 1, "and": 2, "or": 3, "xor": 4, "shl": 5, "shr": 6, "mov": 7}
BR = {"b": 0, "beq": 1, "bne": 2, "bcs": 3, "bcc": 4, "bmi": 5, "bpl": 6}

CSR_WINDOW_START = 0x8000
CSR_WINDOW_END = 0x81FF
CSR_UNMAPPED_ALIAS_START = 0x8200
CSR_UNMAPPED_ALIAS_END = 0x8FFF


class AsmError(Exception):
    pass


def _check_csr_addr(addr, *, strict_csr=False, context=""):
    a = int(addr)
    if CSR_UNMAPPED_ALIAS_START <= a <= CSR_UNMAPPED_ALIAS_END:
        prefix = f"{context}: " if context else ""
        msg = (
            f"{prefix}CSR address 0x{a:04X} is in unmapped mirror range 0x8200..0x8FFF "
            f"(outside BRAAVOS v0.4.1 strict CSR decode window 0x8000..0x81FF; "
            f"reads return 0x0000 and writes are ignored)"
        )
        if strict_csr:
            raise AsmError(msg)
        warnings.warn(msg, UserWarning, stacklevel=3)


def _reg(t):
    m = re.fullmatch(r"r([0-7])", t.strip().lower())
    if not m:
        raise AsmError(f"expected register r0..r7, got {t!r}")
    return int(m.group(1))


def _size(op):
    return 2 if op == "li" else 1


def assemble(text, origin=0, consts=None, strict_csr=False):
    consts = dict(consts or {})
    labels = {}
    label_pcs = set()
    items = []
    pc = origin
    for raw in text.splitlines():
        line = raw.split(";", 1)[0].split("#", 1)[0].strip()
        if not line:
            continue
        m = re.fullmatch(r"([A-Za-z_]\w*)\s*=\s*(.+)", line)
        if m:
            consts[m.group(1)] = int(m.group(2), 0)
            continue
        while True:
            m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
            if not m:
                break
            labels[m.group(1)] = pc
            label_pcs.add(pc)
            line = m.group(2).strip()
        if not line:
            continue
        op = line.split()[0].lower()
        items.append((pc, line))
        pc += _size(op)

    def val(t):
        t = t.strip()
        if t in labels:
            return labels[t]
        if t in consts:
            return consts[t]
        return int(t, 0)

    # Track known constant register values within basic blocks to catch ld/st into 0x8200..0x8FFF
    reg_const = {0: 0}
    words = []
    for pc, line in items:
        if pc in label_pcs:
            reg_const = {0: 0}
        parts = line.split(None, 1)
        op = parts[0].lower()
        a = [x.strip() for x in parts[1].split(",")] if len(parts) > 1 else []
        if op in ALU:
            rd, rs = _reg(a[0]), _reg(a[1])
            words.append((0 << 12) | (rd << 9) | (rs << 6) | ALU[op])
            if rd != 0:
                if op == "mov" and rs in reg_const:
                    reg_const[rd] = reg_const[rs]
                else:
                    reg_const.pop(rd, None)
        elif op == "addi":
            rd, rs = _reg(a[0]), _reg(a[1])
            imm = val(a[2])
            words.append((1 << 12) | (rd << 9) | (rs << 6) | (imm & 0x3F))
            if rd != 0:
                if rs in reg_const:
                    s6 = (imm & 0x3F) - 64 if (imm & 0x20) else (imm & 0x3F)
                    reg_const[rd] = (reg_const[rs] + s6) & 0xFFFF
                else:
                    reg_const.pop(rd, None)
        elif op in ("ldi", "lui", "cmpi", "andi"):
            rd = _reg(a[0])
            imm = val(a[1]) & 0xFF
            code = {"ldi": 2, "lui": 3, "cmpi": 12, "andi": 13}[op]
            words.append((code << 12) | (rd << 9) | imm)
            if rd != 0:
                if op == "ldi":
                    reg_const[rd] = imm
                elif op == "lui" and rd in reg_const:
                    reg_const[rd] = (imm << 8) | (reg_const[rd] & 0xFF)
                elif op == "andi" and rd in reg_const:
                    reg_const[rd] = reg_const[rd] & imm
                elif op != "cmpi":
                    reg_const.pop(rd, None)
        elif op == "li":
            rd = _reg(a[0])
            v = val(a[1]) & 0xFFFF
            words.append((2 << 12) | (rd << 9) | (v & 0xFF))
            words.append((3 << 12) | (rd << 9) | (v >> 8))
            if rd != 0:
                reg_const[rd] = v
        elif op in ("ld", "st"):
            rd = _reg(a[0])
            m = re.fullmatch(r"\[\s*(r[0-7])\s*(?:([+-])\s*(\w+))?\s*\]", a[1])
            if not m:
                raise AsmError(f"bad address {a[1]!r}")
            rs = _reg(m.group(1))
            off = val(m.group(3)) if m.group(3) else 0
            if m.group(2) == "-":
                off = -off
            if rs in reg_const:
                eff_addr = (reg_const[rs] + off) & 0xFFFF
                _check_csr_addr(eff_addr, strict_csr=strict_csr, context=f"pc {pc} ({op})")
            words.append(((4 if op == "ld" else 5) << 12) | (rd << 9)
                         | (rs << 6) | (off & 0x3F))
            if op == "ld" and rd != 0:
                reg_const.pop(rd, None)
        elif op in ("in", "out"):
            rd = _reg(a[0])
            port_raw = val(a[1])
            if CSR_UNMAPPED_ALIAS_START <= port_raw <= CSR_UNMAPPED_ALIAS_END:
                _check_csr_addr(port_raw, strict_csr=strict_csr, context=f"pc {pc} ({op})")
            elif 0x0200 <= port_raw <= 0x0FFF:
                _check_csr_addr(CSR_WINDOW_START + port_raw, strict_csr=strict_csr, context=f"pc {pc} ({op})")
            words.append(((6 if op == "in" else 7) << 12) | (rd << 9) | (port_raw & 0xFF))
            if op == "in" and rd != 0:
                reg_const.pop(rd, None)
        elif op in BR:
            off = val(a[0]) - (pc + 1)
            if not -128 <= off <= 127:
                raise AsmError(f"branch out of range at {pc}")
            words.append((8 << 12) | (BR[op] << 8) | (off & 0xFF))
        elif op in ("jal", "call"):
            rd, tgt = (_reg(a[0]), a[1]) if op == "jal" else (7, a[0])
            words.append((9 << 12) | (rd << 9) | (val(tgt) & 0x1FF))
            reg_const = {0: 0}
        elif op in ("jr", "ret"):
            rs = _reg(a[0]) if op == "jr" else 7
            words.append((10 << 12) | (rs << 6))
            reg_const = {0: 0}
        elif op == "waitev":
            words.append((11 << 12) | (val(a[0]) & 0xFF))
        elif op in ("shli", "shri"):
            rd = _reg(a[0])
            words.append((14 << 12) | (rd << 9) | (int(op == "shri") << 4) | (val(a[1]) & 15))
            if rd != 0:
                reg_const.pop(rd, None)
        elif op == "halt":
            words.append(0xF001)
        elif op == "nop":
            words.append(0xF000)
        elif op == ".word":
            words.append(val(a[0]) & 0xFFFF)
        else:
            raise AsmError(f"unknown op {op!r} at {pc}")
    return words, labels
