"""BRAAVOS bit-engine assembler.

Syntax (one instruction per line, `;` or `#` comments):

    label:  op operands  [side 0|1|~]  [delay]

    jmp  [!]cond [lN] target     cond: always x-- y-- pin reflex coll txavail rxspace
                                       err txempty doorbell
    wait high|low|rise|fall lN [resync]
    wait txavail|!txavail|doorbell|reflex
    out  lN tsr|0|1|reflex [crc]
    in   lN [dec] [crc]
    set  lN=v [lN=v ...]
    ld   x|y imm|rx|rxcnt
    pull [block] | push [block] | irq | halt | nop
    clr  reflex coll err rx     crcinit tx rx     mode [txstuff] [rxdestuff]

Directives: `.wrap_target` and `.wrap` mark the wrap window (like PIO).
`assemble(text, origin)` returns a Program with absolute jump targets for offset
`origin` in an engine's own 32-word program store.
"""

from dataclasses import dataclass, field
import re

from .regs import STORE_WORDS

OP_JMP, OP_WAIT, OP_OUT, OP_IN, OP_SET, OP_LD, OP_CTL = range(7)

JMP_CONDS = {
    "always": 0, "x--": 1, "y--": 2, "pin": 3, "reflex": 4, "coll": 5,
    "txavail": 6, "rxspace": 7, "err": 8, "txempty": 9, "doorbell": 10,
}
CTL = {"pull": 0, "push": 1, "irq": 2, "clr": 3, "crcinit": 4, "mode": 5, "halt": 6, "nop": 7}


class AsmError(Exception):
    pass


@dataclass
class Program:
    words: list
    origin: int
    wrap_target: int
    wrap: int
    labels: dict = field(default_factory=dict)

    @property
    def start(self):
        return self.origin


def _lane(tok):
    m = re.fullmatch(r"l([0-3])", tok)
    if not m:
        raise AsmError(f"expected lane l0..l3, got {tok!r}")
    return int(m.group(1))


def _common(ss, dly):
    return (ss << 11) | (dly << 8)


def assemble(text, origin=0):
    lines = []
    labels = {}
    wrap_target = None
    wrap = None
    pc = origin
    for raw in text.splitlines():
        line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        while True:
            m = re.match(r"^([A-Za-z_]\w*):\s*(.*)$", line)
            if not m:
                break
            labels[m.group(1)] = pc
            line = m.group(2).strip()
        if not line:
            continue
        if line == ".wrap_target":
            wrap_target = pc
            continue
        if line == ".wrap":
            wrap = pc - 1
            continue
        lines.append((pc, line))
        pc += 1
    if pc - origin == 0:
        raise AsmError("empty program")
    if pc > STORE_WORDS:
        raise AsmError(f"program ends at word {pc}, but a store holds {STORE_WORDS} words")
    words = [_encode(p, l, labels) for p, l in lines]
    return Program(words, origin,
                   wrap_target if wrap_target is not None else origin,
                   wrap if wrap is not None else pc - 1, labels)


def _encode(pc, line, labels):
    toks = line.replace(",", " ").split()
    ss, dly = 0, 0
    # trailing [n] delay
    rest = []
    i = 0
    while i < len(toks):
        t = toks[i]
        m = re.fullmatch(r"\[(\d)\]", t)
        if m:
            dly = int(m.group(1))
        elif t == "side":
            v = toks[i + 1]
            ss = {"0": 1, "1": 2, "~": 3}[v]
            i += 1
        else:
            rest.append(t)
        i += 1
    op, args = rest[0].lower(), rest[1:]

    if op == "jmp":
        if ss or dly:
            raise AsmError("jmp takes no side-set or delay")
        cond = args[0]
        inv = cond.startswith("!")
        cond = cond.lstrip("!")
        lane = 0
        rest_args = args[1:]
        if rest_args and re.fullmatch(r"l[0-3]", rest_args[0]):
            lane = _lane(rest_args[0])
            rest_args = rest_args[1:]
        if cond not in JMP_CONDS:
            # unconditional "jmp label"
            target, c = cond, 0
        else:
            target, c = rest_args[0], JMP_CONDS[cond]
        tgt = labels[target] if target in labels else int(target, 0)
        return (OP_JMP << 13) | (int(inv) << 12) | (c << 8) | (lane << 6) | (tgt & 0x3F)

    if op == "wait":
        what = args[0]
        pol, src, lane, resync = 1, 0, 0, 0
        if what in ("high", "low", "rise", "fall"):
            lane = _lane(args[1])
            src = 0 if what in ("high", "low") else 1
            pol = 1 if what in ("high", "rise") else 0
            resync = int("resync" in args[2:])
        else:
            pol = 0 if what.startswith("!") else 1
            src = {"txavail": 2, "doorbell": 3, "reflex": 4}[what.lstrip("!")]
        arg = (pol << 7) | (resync << 6) | (lane << 4) | src
        return (OP_WAIT << 13) | _common(ss, dly) | arg

    if op == "out":
        lane = _lane(args[0])
        src = {"tsr": 0, "0": 1, "1": 2, "reflex": 3}[args[1]]
        crc = int("crc" in args[2:])
        return (OP_OUT << 13) | _common(ss, dly) | (lane << 6) | (src << 4) | (crc << 3)

    if op == "in":
        lane = _lane(args[0])
        dec = int("dec" in args[1:])
        crc = int("crc" in args[1:])
        return (OP_IN << 13) | _common(ss, dly) | (lane << 6) | (dec << 5) | (crc << 4)

    if op == "set":
        mask = vals = 0
        for a in args:
            l, v = a.split("=")
            n = _lane(l)
            mask |= 1 << n
            vals |= (int(v) & 1) << n
        return (OP_SET << 13) | _common(ss, dly) | (mask << 4) | vals

    if op == "ld":
        if dly:
            raise AsmError("ld takes no delay")
        dst = {"x": 0, "y": 1}[args[0]]
        if args[1] == "rx":
            src, imm = 1, 0
        elif args[1] == "rxcnt":
            src, imm = 2, 0
        else:
            src, imm = 0, int(args[1], 0) & 0xFF
        return (OP_LD << 13) | (dst << 12) | (src << 10) | imm

    if op in CTL:
        a = 0
        if op in ("pull", "push") and "block" in args:
            a = 1
        elif op == "clr":
            for x in args:
                a |= {"reflex": 1, "coll": 2, "err": 4, "rx": 8}[x]
        elif op == "crcinit":
            for x in args:
                a |= {"tx": 1, "rx": 2}[x]
        elif op == "mode":
            for x in args:
                a |= {"txstuff": 1, "rxdestuff": 2}[x]
        return (OP_CTL << 13) | _common(ss, dly) | (CTL[op] << 4) | a

    raise AsmError(f"line {pc}: unknown op {op!r}")
