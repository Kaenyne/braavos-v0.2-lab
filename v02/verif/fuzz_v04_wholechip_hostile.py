#!/usr/bin/env python3
"""
Whole-v0.4-exp-Chip Hostile Concurrent Stress Fuzzer
Targets tt_um_lucasew0_braavos_v02 (v0.4-exp) + behavioral IHP SRAM macros.

Runs 300 randomized full-chip concurrent stress scenarios across 5 categories:
  Cat 1 (80): Dual-DMA (CH0 TX + CH1 RX) + Active BE Fetch-Ahead + Host SPI on SRAM #3
  Cat 2 (80): Mid-Burst Adversarial HOLD/KEEP/UNDO/RESUME + Busy START|RESUME +
              START|RESUME|HOLD + START|UNDO(no-hold) + Zero-Rem + Concurrent CH0/CH1
  Cat 3 (40): Simultaneous C12 W1C Clear + New Hardware Event + FINDING-2 IRQ Collisions
  Cat 4 (60): Full-Chip 4-Thread VLIW + 2x HW DPLL + TCAM Reflex + Pin-CLC + Dual-CRC +
              Dual-DMA + Byte Engine + RLE LA + Host SPI All Active Simultaneously
  Cat 5 (40): Randomized Mid-Run Reset (Hard rst_n & Soft Hot-Reconfig) & Clean Recovery

ZERO oracle weakening: any real hardware bug is captured with minimal seed, cycle trace,
and root cause into v02/verif/results/v04_wholechip_hostile_results.json.
"""

from __future__ import annotations

import concurrent.futures
import json
import os
import random
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO = Path(__file__).resolve().parents[2]
WORK = Path(os.environ.get("BRAAVOS_HOSTILE_WORK", "/tmp/braavos_v04_hostile_work"))
WORK.mkdir(parents=True, exist_ok=True)
VVP_BIN = WORK / "sim_wholechip.vvp"
TB_SRC = Path(__file__).resolve().parent / "tb_hostile_wholechip.v"
RESULTS_JSON = REPO / "v02/verif/results/v04_wholechip_hostile_results.json"
SEED_OFFSET = int(os.environ.get("BRAAVOS_SEED_OFFSET", "0"))

sys.path.insert(0, str(REPO / "test"))
sys.path.insert(0, str(REPO / "sw"))
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402
from braavos import byteasm  # noqa: E402

# DMA CTRL bit masks
DMA_START  = 1 << 0
DMA_ABORT  = 1 << 1
DMA_HOLD   = 1 << 8
DMA_KEEP   = 1 << 9
DMA_UNDO   = 1 << 10
DMA_RESUME = 1 << 11


def pack_dma_ctrl(
    start: int = 0,
    abort: int = 0,
    direction: int = 0,
    tid: int = 0,
    sram_sel: int = 0,
    wrap: int = 0,
    xbar_trig: int = 0,
    hold: int = 0,
    keep: int = 0,
    undo: int = 0,
    resume: int = 0,
) -> int:
    return (
        (start & 1)
        | ((abort & 1) << 1)
        | ((direction & 1) << 2)
        | ((tid & 3) << 3)
        | ((sram_sel & 1) << 5)
        | ((wrap & 1) << 6)
        | ((xbar_trig & 1) << 7)
        | ((hold & 1) << 8)
        | ((keep & 1) << 9)
        | ((undo & 1) << 10)
        | ((resume & 1) << 11)
    )


def pack_dpll_ctrl(
    en: int = 1,
    manchester: int = 0,
    diff_en: int = 0,
    start_mode: int = 0,
    kp_shift: int = 1,
    ki_en: int = 0,
    ki_shift: int = 0,
    inv_in: int = 0,
    reset_st: int = 0,
) -> int:
    return (
        (en & 1)
        | ((manchester & 1) << 1)
        | ((diff_en & 1) << 2)
        | ((start_mode & 3) << 3)
        | ((kp_shift & 3) << 5)
        | ((ki_en & 1) << 7)
        | ((ki_shift & 3) << 8)
        | ((inv_in & 1) << 10)
        | ((reset_st & 1) << 11)
    )


def compile_sim(force: bool = False) -> None:
    if VVP_BIN.exists() and not force and VVP_BIN.stat().st_mtime >= TB_SRC.stat().st_mtime:
        return
    src_files = [
        REPO / "test/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        REPO / "test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        REPO / "src/braavos_v02_top.v",
        REPO / "src/braavos_v02_barrel_core.v",
        REPO / "src/braavos_v02_pin_fe.v",
        REPO / "src/braavos_v02_la_fuzzer.v",
        REPO / "src/braavos_v02_dpll.v",
        REPO / "src/ext1_pin_glitch_filter.v",
        REPO / "src/ext2_thread_xbar_dma.v",
        REPO / "src/ext3_tcam_auto_fuzzer.v",
        REPO / "src/braavos_pair.v",
        REPO / "src/braavos_host_spi.v",
        REPO / "src/braavos_byte_engine.v",
        REPO / "src/braavos_crc.v",
        REPO / "src/braavos_fifo.v",
        REPO / "src/sram_bb.v",
        TB_SRC,
    ]
    cmd = [
        "iverilog",
        "-g2005",
        "-DFUNCTIONAL",
        "-DSIM",
        f"-I{REPO / 'src'}",
        "-o",
        str(VVP_BIN),
    ] + [str(f) for f in src_files]
    subprocess.run(cmd, check=True)


# =============================================================================
# Command Builder & Simulation Runner / Output Parser
# =============================================================================
class CmdBuilder:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def reset(self, low: int = 8, post: int = 6) -> None:
        self.lines.append(f"0 {low} {post}")

    def spi_half(self, wr_h: int = 2, rd_h: int = 4) -> None:
        self.lines.append(f"1 {wr_h} {rd_h}")

    def wr(self, addr: int, val: int) -> None:
        self.lines.append(f"2 {addr & 0xFFFF:04x} {val & 0xFFFF:04x}")

    def wrb(self, addr: int, words: List[int]) -> None:
        if not words:
            return
        if len(words) == 1:
            self.wr(addr, words[0])
            return
        chunk = " ".join(f"{w & 0xFFFF:04x}" for w in words)
        self.lines.append(f"3 {addr & 0xFFFF:04x} {len(words)} {chunk}")

    def rd(self, addr: int, tag: int) -> None:
        self.lines.append(f"4 {addr & 0xFFFF:04x} {tag}")

    def rdb(self, addr: int, count: int, tag: int) -> None:
        self.lines.append(f"5 {addr & 0xFFFF:04x} {count} {tag}")

    def wait(self, cycles: int) -> None:
        if cycles > 0:
            self.lines.append(f"6 {cycles}")

    def set_ext(self, oe: int = 0, val: int = 0, low: int = 0) -> None:
        self.lines.append(f"7 {oe & 0xFF:02x} {val & 0xFF:02x} {low & 0xFF:02x}")

    def set_loopback(self, en_mask: int, srcs: Optional[List[int]] = None) -> None:
        s = srcs if srcs is not None else list(range(8))
        self.lines.append(f"8 {en_mask & 0xFF:02x} " + " ".join(str(x & 7) for x in s))

    def set_od_mask(self, mask: int) -> None:
        self.lines.append(f"9 {mask & 0xFF:02x}")

    def clr_stats(self) -> None:
        self.lines.append("10")

    def dump_stats(self, tag: int) -> None:
        self.lines.append(f"11 {tag}")

    def set_mon(self, tx_mask: int = 0, rx_mask: int = 0) -> None:
        self.lines.append(f"12 {tx_mask & 0xF:x} {rx_mask & 0xF:x}")

    def arm_stream(
        self,
        sid: int,
        pin: int,
        manch: int,
        idle: int,
        per16: int,
        bits: List[int],
        delay: int = 0,
    ) -> None:
        bstr = " ".join(str(b & 1) for b in bits)
        self.lines.append(f"13 {sid} {pin} {manch} {idle} {per16} {len(bits)} {delay} {bstr}")

    def arm_pulse(
        self,
        pid: int,
        pin: int,
        start_off: int,
        width: int,
        val: int,
        period: int,
        count: int,
    ) -> None:
        self.lines.append(f"14 {pid} {pin} {start_off} {width} {val} {period} {count}")

    def wait_until(self, mask: int, max_clks: int, tag: int) -> None:
        self.lines.append(f"15 {mask & 0xFFFF:04x} {max_clks} {tag}")

    def dump_sram3(self, start: int, length: int, tag: int) -> None:
        self.lines.append(f"16 {start & 0x1FF:03x} {length} {tag}")

    def stop_streams(self) -> None:
        self.lines.append("19")

    def spi_wr_abort(self, addr: int, val: int, nbits: int) -> None:
        self.lines.append(f"20 {addr & 0xFFFF:04x} {val & 0xFFFF:04x} {nbits}")

    def set_wheel(self, slots: List[int]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        self.wrb(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        self.wr(D.csr_addr(D.TDM_CFG), tdm_cfg)

    def load_vliw(self, tid: int, prog: V02Asm, origin: int = 0) -> None:
        self.wrb(D.code_addr_lo(tid, origin), prog.to_u16_words())

    def finish(self) -> str:
        return "\n".join(self.lines + ["21"]) + "\n"


@dataclass
class SimResult:
    rd: Dict[int, int] = field(default_factory=dict)
    rdb: Dict[int, List[int]] = field(default_factory=dict)
    sram3: Dict[int, List[int]] = field(default_factory=dict)
    wait_res: Dict[int, Tuple[int, int]] = field(default_factory=dict)  # tag -> (waited, timed_out)
    stats: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    dma_int: Dict[int, Dict[str, Any]] = field(default_factory=dict)
    txlog: Dict[Tuple[int, int], List[int]] = field(default_factory=dict)  # (tag, tid) -> words
    rxlog: Dict[Tuple[int, int], List[int]] = field(default_factory=dict)
    toggles: Dict[int, List[int]] = field(default_factory=dict)
    total_cyc: int = 0
    xz: int = 0
    od: int = 0
    raw_errors: List[str] = field(default_factory=list)


def run_sim(cmd_text: str, case_id: str, keep_on_fail_path: Optional[Path] = None) -> SimResult:
    cmd_file = WORK / "cmds" / f"{case_id}.cmd"
    cmd_file.parent.mkdir(parents=True, exist_ok=True)
    cmd_file.write_text(cmd_text, encoding="utf-8")
    proc = subprocess.run(
        ["vvp", str(VVP_BIN), f"+CMD={cmd_file}"],
        capture_output=True,
        text=True,
        timeout=60,
    )
    res = SimResult()
    if proc.returncode != 0:
        res.raw_errors.append(f"vvp rc={proc.returncode}: {proc.stderr[:400]}")
    for line in proc.stdout.splitlines():
        parts = line.split()
        if not parts:
            continue
        k = parts[0]
        if k == "RD":
            res.rd[int(parts[1])] = int(parts[3], 16)
        elif k == "RDB":
            tag = int(parts[1])
            cnt = int(parts[3])
            res.rdb[tag] = [int(x, 16) for x in parts[4 : 4 + cnt]]
        elif k == "SRAM3":
            tag = int(parts[1])
            cnt = int(parts[3])
            vals = []
            for x in parts[4 : 4 + cnt]:
                vals.append(-1 if ("x" in x.lower() or "z" in x.lower()) else int(x, 16))
            res.sram3[tag] = vals
        elif k == "WAIT_RES":
            res.wait_res[int(parts[1])] = (int(parts[2]), int(parts[3]))
        elif k == "STATS":
            tag = int(parts[1])
            d: Dict[str, Any] = {}
            for tok in parts[2:]:
                nk, nv = tok.split("=")
                if "," in nv:
                    d[nk] = [int(z) for z in nv.split(",")]
                else:
                    d[nk] = int(nv)
            res.stats[tag] = d
        elif k == "DMA_INT":
            tag = int(parts[1])
            d = {}
            for tok in parts[2:]:
                nk, nv = tok.split("=")
                vals = nv.split(",")
                if nk in ("ch0", "ch1"):
                    d[nk] = {
                        "busy": int(vals[0]),
                        "done": int(vals[1]),
                        "cur_addr": int(vals[2], 16),
                        "rem": int(vals[3]),
                        "wdone": int(vals[4]),
                        "held": int(vals[5]),
                        "undone": int(vals[6]),
                        "rif": int(vals[7]),
                        "skid": int(vals[8]),
                    }
                elif nk == "be":
                    d[nk] = {"run": int(vals[0]), "pc": int(vals[1], 16), "pf": int(vals[2])}
                else:
                    d[nk] = [int(z) for z in vals]
            res.dma_int[tag] = d
        elif k == "TXLOG":
            tag, tid, cnt = int(parts[1]), int(parts[2]), int(parts[3])
            res.txlog[(tag, tid)] = [int(x, 16) for x in parts[4 : 4 + cnt]]
        elif k == "RXLOG":
            tag, tid, cnt = int(parts[1]), int(parts[2]), int(parts[3])
            res.rxlog[(tag, tid)] = [int(x, 16) for x in parts[4 : 4 + cnt]]
        elif k == "TOGGLES":
            tag = int(parts[1])
            res.toggles[tag] = [int(x) for x in parts[2:10]]
        elif k == "FINAL_SUMMARY":
            for tok in parts[1:]:
                nk, nv = tok.split("=")
                if nk == "total_cyc":
                    res.total_cyc = int(nv)
                elif nk == "xz":
                    res.xz = int(nv)
                elif nk == "od":
                    res.od = int(nv)
        elif k in ("XZ_VIOLATION", "OD_VIOLATION", "ERROR:"):
            res.raw_errors.append(line)

    if keep_on_fail_path is None:
        try:
            cmd_file.unlink()
        except OSError:
            pass
    return res


# =============================================================================
# Independent Python Golden Models (BE ISA + CRC-1..32)
# =============================================================================
def be_sim_golden(mem_init: Dict[int, int], max_steps: int = 20000) -> Tuple[Dict[int, int], List[int]]:
    """Bit-exact architectural golden model of braavos_byte_engine (SRAM #3 ALU/LD/ST/BR/WAITEV/HALT)."""
    mem = dict(mem_init)
    r = [0] * 8
    pc = 0
    fz = fc = fn = 0
    for _ in range(max_steps):
        ir = mem.get(pc, 0) & 0xFFFF
        pc = (pc + 1) & 0x1FF
        op = (ir >> 12) & 0xF
        rd = (ir >> 9) & 0x7
        rs = (ir >> 6) & 0x7
        i8 = ir & 0xFF
        s6 = ir & 0x3F
        if s6 & 0x20:
            s6 -= 0x40
        vd = 0 if rd == 0 else r[rd]
        vs = 0 if rs == 0 else r[rs]

        if op == 0:  # ALU
            fn3 = ir & 7
            set_c = False
            if fn3 == 0:
                alu = vd + vs
                set_c = True
            elif fn3 == 1:
                alu = (vd - vs) & 0x1FFFF
                set_c = True
            elif fn3 == 2:
                alu = vd & vs
            elif fn3 == 3:
                alu = vd | vs
            elif fn3 == 4:
                alu = vd ^ vs
            elif fn3 == 5:
                alu = (vd << (vs & 0xF)) & 0xFFFF
            elif fn3 == 6:
                alu = (vd >> (vs & 0xF)) & 0xFFFF
            else:
                alu = vs
            val = alu & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
            if set_c:
                fc = (alu >> 16) & 1
        elif op == 1:  # ADDI
            alu = (vs + (s6 & 0xFFFF)) & 0x1FFFF
            val = alu & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 2:  # LDI
            if rd != 0:
                r[rd] = i8
        elif op == 3:  # LUI
            if rd != 0:
                r[rd] = ((i8 << 8) | (vd & 0xFF)) & 0xFFFF
        elif op == 4:  # LD
            addr = (vs + s6) & 0xFFFF
            val = mem.get(addr, 0) & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 5:  # ST
            addr = (vs + s6) & 0xFFFF
            mem[addr] = vd & 0xFFFF
        elif op == 8:  # BR
            cond = (ir >> 8) & 0xF
            taken = {0: 1, 1: fz, 2: 1 - fz, 3: fc, 4: 1 - fc, 5: fn, 6: 1 - fn}.get(cond, 0)
            if taken:
                off = i8 - 256 if (i8 & 0x80) else i8
                pc = (pc + off) & 0x1FF
        elif op == 9:  # JAL
            if rd != 0:
                r[rd] = pc
            pc = ir & 0x1FF
        elif op == 10:  # JR
            pc = vs & 0x1FF
        elif op == 11:  # WAITEV (assume event fires)
            pass
        elif op == 12:  # CMPI
            alu = (vd - i8) & 0x1FFFF
            val = alu & 0xFFFF
            fz = int(val == 0)
            fn = (val >> 15) & 1
            fc = (alu >> 16) & 1
        elif op == 13:  # ANDI
            val = vd & i8
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 14:  # SHLI / SHRI
            sh = ir & 0xF
            val = ((vd >> sh) if (ir & 0x10) else (vd << sh)) & 0xFFFF
            if rd != 0:
                r[rd] = val
            fz = int(val == 0)
            fn = (val >> 15) & 1
        elif op == 15:
            if ir & 1:
                break
        else:
            raise ValueError(f"Unsupported BE op {op} at pc={pc - 1}")
    return mem, r


def crc_golden(bits: List[int], width: int, poly: int, init: int, reflect: int) -> int:
    mask = (1 << width) - 1
    c = init & mask
    top = width - 1
    for b in bits:
        if reflect:
            fb = (c & 1) ^ (b & 1)
            c = ((c >> 1) ^ (poly if fb else 0)) & mask
        else:
            fb = ((c >> top) & 1) ^ (b & 1)
            c = (((c << 1) ^ (poly if fb else 0)) & mask)
    return c


def build_random_be_checksum_prog(
    rng: random.Random,
    origin: int,
    in_addr: int,
    out_addr: int,
    res_addr: int,
    count: int,
    use_waitev: bool = True,
    waitev_mask: int = 0x40,
    passes: int = 1,
) -> List[int]:
    """Generates a randomized ALU+LD+ST+branch+optional WAITEV BE program at `origin`."""
    salt = rng.randint(1, 0xFE)
    sh1 = rng.randint(1, 5)
    sh2 = rng.randint(1, 4)
    op_mix = rng.choice(["xor_add", "sub_xor", "or_add_xor"])
    waitev_line = f"waitev 0x{waitev_mask:02x}" if use_waitev else "nop"
    if op_mix == "xor_add":
        mix_code = f"""
            xor r4, r3
            shli r4, {sh1}
            add r4, r3
            shri r3, {sh2}
            xor r4, r3
        """
    elif op_mix == "sub_xor":
        mix_code = f"""
            add r4, r3
            shli r3, {sh1}
            sub r4, r3
            xor r4, r5
        """
    else:
        mix_code = f"""
            or  r6, r3
            add r4, r6
            shri r6, {sh2}
            xor r4, r6
        """
    src = f"""
        entry:
            ldi  r4, 0x{salt:02x}
            lui  r4, 0x{(salt ^ 0xA5) & 0xFF:02x}
            ldi  r7, {passes}
        outer:
            li   r1, 0x{in_addr:04x}
            li   r2, 0x{out_addr:04x}
            ldi  r5, {count}
            ldi  r6, 0x3C
        loop:
            ld   r3, [r1+0]
            {mix_code}
            st   r4, [r2+0]
            addi r1, r1, 1
            addi r2, r2, 1
            addi r5, r5, -1
            cmpi r5, 0
            bne  loop
            addi r7, r7, -1
            cmpi r7, 0
            bne  outer
            {waitev_line}
            li   r1, 0x{res_addr:04x}
            st   r4, [r1+0]
            halt
    """
    words, _ = byteasm.assemble(src, origin=origin)
    return words


def build_clocked_tx_vliw(n_words: int, dly: int = 3) -> V02Asm:
    """Self-clocked 16-bit TX: lane0=data, lane1=clk (idle 0). 100% rate-independent."""
    p = V02Asm()
    p.set_y(n_words - 1)
    p.label("wloop")
    p.insn(flow="FLOW_PULL_WAIT")
    p.rpt(body_len=2, count=16)
    p.insn(tx="TSR", ss="L1_0", dly=dly)
    p.insn(ss="L1_1", dly=dly)
    p.jnz_y("wloop", ss="L1_0", dly=1)
    p.halt(ss="L1_0")
    return p


def build_clocked_rx_vliw(n_words: int) -> V02Asm:
    """Self-clocked 16-bit RX: lane0=data, lane1=clk. 16-bit autopush."""
    p = V02Asm()
    p.set_y(n_words * 16 - 1)
    p.label("bloop")
    p.wait("WM_PIN_1", 1)
    p.insn(rx="SAMP_L0")
    p.wait("WM_PIN_0", 1)
    p.jnz_y("bloop")
    p.halt()
    return p


def make_be_jump_at_0(target: int) -> int:
    w, _ = byteasm.assemble(f"jal r0, 0x{target:03x}", origin=0)
    return w[0]


# =============================================================================
# CATEGORY 1 (80 scenarios): Dual-DMA (CH0 TX + CH1 RX) + BE Fetch-Ahead + Host SPI on SRAM #3
# =============================================================================
def run_cat1_scenario(idx: int) -> Dict[str, Any]:
    seed = 10000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    case_id = f"cat1_{idx:03d}_s{seed}"

    # Random parameters covering boundaries and uniform spread
    boundary_lens = [1, 2, 3, 4, 5, 7, 8, 15, 16, 24, 31, 32, 48, 63, 64]
    n_words = boundary_lens[idx] if idx < len(boundary_lens) else rng.randint(1, 64)
    tx_wrap = rng.randint(0, 1)
    rx_wrap = rng.randint(0, 1)
    tids = [0, 1, 2, 3]
    rng.shuffle(tids)
    tx_tid, rx_tid = tids[0], tids[1]
    wheel_choices = [
        [0, 1, 2, 3],
        [tx_tid, rx_tid, tids[2], tids[3]],
        [tx_tid, rx_tid, tx_tid, rx_tid],
        [tx_tid, rx_tid],
        [tx_tid, rx_tid, tids[2]],
    ]
    wheel = rng.choice(wheel_choices)
    tx_div = rng.randint(0, 2)
    spi_wr_h = rng.choice([2, 3])
    spi_rd_h = rng.choice([4, 5])

    # Partition SRAM #3 cleanly:
    #   0x000       : jal r0, 0x060
    #   0x060..0x09F: BE code
    #   0x0A0..0x0AF: BE input (16 words)
    #   0x0B0..0x0BF: BE output (16 words)
    #   0x0C0       : BE final result
    #   0x0C8..0x0D7: Host SPI concurrent scratch (16 words)
    #   0x0E0..0x15F: TX region (or wrap across 0x1FF->0x000)
    #   0x160..0x1FF: RX region (or wrap across 0x1FF->0x000 if tx_wrap==0)
    be_origin = 0x060
    be_in_addr = 0x0A0
    be_out_addr = 0x0B0
    be_res_addr = 0x0C0
    host_buf_addr = 0x0C8
    be_cnt = rng.randint(8, 16)

    jmp0 = make_be_jump_at_0(be_origin)
    be_prog = build_random_be_checksum_prog(
        rng,
        be_origin,
        be_in_addr,
        be_out_addr,
        be_res_addr,
        be_cnt,
        use_waitev=(n_words >= 8),
        waitev_mask=0x40,
        passes=(6 if n_words >= 8 else 2),
    )
    be_in_words = [rng.randint(1, 0xFFFE) for _ in range(be_cnt)]

    # Choose TX and RX bases
    do_tx_top_wrap = (tx_wrap == 1) and (n_words >= 2) and (rng.random() < 0.5)
    do_rx_top_wrap = (rx_wrap == 1) and (n_words >= 2) and (not do_tx_top_wrap) and (rng.random() < 0.5)

    if do_tx_top_wrap:
        k = rng.randint(1, min(n_words - 1, 32))
        tx_base = (512 - k) & 0x1FF
        rx_base = rng.randint(0x100, 0x180 - n_words) if n_words <= 64 else 0x100
    elif do_rx_top_wrap:
        k = rng.randint(1, min(n_words - 1, 32))
        rx_base = (512 - k) & 0x1FF
        tx_base = rng.randint(0x0E0, 0x140)
    else:
        tx_base = rng.randint(0x0E0, 0x15F - n_words + 1)
        if rx_wrap == 0 and rng.random() < 0.25:
            rx_base = 512 - n_words  # exact top boundary!
        else:
            rx_base = rng.randint(0x160, 0x200 - n_words)

    tx_payload = [rng.randint(0, 0xFFFF) for _ in range(n_words)]
    # If TX wraps over 0x000, keep 0x000 as jmp0 so BE boots cleanly AND TX sends jmp0!
    for i in range(n_words):
        a = (tx_base + i) & 0x1FF
        if a == 0:
            tx_payload[i] = jmp0

    # Golden BE ISA execution
    be_mem_init: Dict[int, int] = {0: jmp0}
    for i, w in enumerate(be_prog):
        be_mem_init[be_origin + i] = w
    for i, w in enumerate(be_in_words):
        be_mem_init[be_in_addr + i] = w
    be_mem_gold, _ = be_sim_golden(be_mem_init)
    gold_be_out = [be_mem_gold[be_out_addr + i] for i in range(be_cnt)]
    gold_be_res = be_mem_gold[be_res_addr]

    # Build command stream
    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(spi_wr_h, spi_rd_h)

    # Load BE jump, program, input data
    cb.wr(0x0000, jmp0)
    cb.wrb(be_origin, be_prog)
    cb.wrb(be_in_addr, be_in_words)

    # Load TX DMA payload (handling wrap across 0x1FF->0x000)
    for i, w in enumerate(tx_payload):
        a = (tx_base + i) & 0x1FF
        cb.wr(a, w)
    # Pre-fill RX DMA destination with distinct sentinel to prove every word is overwritten
    for i in range(n_words):
        a = (rx_base + i) & 0x1FF
        if a != 0:
            cb.wr(a, 0xBEEF ^ i)

    # Load TX & RX VLIW programs
    p_tx = build_clocked_tx_vliw(n_words, dly=3)
    p_rx = build_clocked_rx_vliw(n_words)
    cb.load_vliw(tx_tid, p_tx)
    cb.load_vliw(rx_tid, p_rx)

    # Configure TX thread: 16-bit TX MSB-first, lane0/1 outputs OE=1, out=0
    cb.wrb(D.thr_csr(tx_tid, D.T_PC_CFG), [0, tx_div, 0x000F, 0x0300, 0, 0])
    # Configure RX thread: 16-bit RX MSB-first autopush, lane0=uio[0], lane1=uio[1]
    cb.wrb(D.thr_csr(rx_tid, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10), 0, (1 << 8) | 0, 0])
    # Map uio[0] = (tx_tid, lane0), uio[1] = (tx_tid, lane1)
    cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, tx_tid, 0))
    cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, tx_tid, 1))
    cb.set_wheel(wheel)

    # Configure DMA CH0 (TX from SRAM #3) and CH1 (RX to SRAM #3)
    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [tx_base, n_words])
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [rx_base, n_words])

    cb.clr_stats()
    # Start BE first & wait 15 clks ONLY if rx_wrap overwrites 0x000; then launch Dual-DMA + VLIW concurrently!
    if do_rx_top_wrap:
        cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
        cb.wait(15)
        cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, sram_sel=0, wrap=rx_wrap))
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tx_tid, sram_sel=0, wrap=tx_wrap))
        cb.wr(D.csr_addr(D.G_CTRL), (1 << rx_tid) | (1 << tx_tid))
    else:
        cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, sram_sel=0, wrap=rx_wrap))
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tx_tid, sram_sel=0, wrap=tx_wrap))
        cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | (1 << rx_tid) | (1 << tx_tid))

    # Concurrent Host SPI hammer on SRAM #3 + CSRs while Dual-DMA + BE fetch-ahead are live!
    host_n = rng.randint(6, 14)
    host_vals = [rng.randint(0, 0xFFFF) for _ in range(host_n)]
    live_csr_tags: List[int] = []
    for k_i, hv in enumerate(host_vals):
        cb.wr(host_buf_addr + k_i, hv)
        if k_i % 2 == 0:
            cb.rd(D.csr_addr(D.EXT2_DMA_STAT), 100 + k_i)
            cb.rd(D.csr_addr(D.EXT2_DMA1_STAT), 200 + k_i)
            live_csr_tags.append(100 + k_i)
        cb.wait(rng.randint(1, 15))

    # Wait for CH0 done + CH1 done + BE halted + all VLIW threads halted
    max_clks = max(30000, n_words * 750 * (tx_div + 1))
    cb.wait_until(0x000F, max_clks, 1)
    cb.dump_stats(1)

    # Read back Host SPI buffer via real Host SPI burst read, plus SRAM #3 dump
    cb.rdb(host_buf_addr, host_n, 10)
    cb.rdb(be_out_addr, be_cnt, 11)
    cb.rd(be_res_addr, 12)
    cb.dump_sram3(0, 512, 20)

    res = run_sim(cb.finish(), case_id)
    errs: List[str] = list(res.raw_errors)

    if res.xz != 0:
        errs.append(f"xz_violations={res.xz}")
    if res.od != 0:
        errs.append(f"od_violations={res.od}")
    waited, timed_out = res.wait_res.get(1, (0, 1))
    if timed_out:
        errs.append(f"HANG/TIMEOUT after {waited} clks; dma_int={res.dma_int.get(1)}")

    st = res.stats.get(1, {})
    di = res.dma_int.get(1, {})
    sram = res.sram3.get(20, [])

    if len(sram) == 512:
        got_rx = [sram[(rx_base + i) & 0x1FF] for i in range(n_words)]
        if got_rx != tx_payload:
            errs.append(f"RX SRAM mismatch: got={got_rx[:8]} exp={tx_payload[:8]}")
    else:
        errs.append("missing SRAM3 dump")

    if res.rdb.get(10) != host_vals:
        errs.append(f"Host SPI scratch mismatch: got={res.rdb.get(10)} exp={host_vals}")
    if res.rdb.get(11) != gold_be_out:
        errs.append(f"BE out mismatch: got={res.rdb.get(11)} exp={gold_be_out}")
    if res.rd.get(12) != gold_be_res:
        errs.append(f"BE res mismatch: got={res.rd.get(12)} exp={gold_be_res}")

    ch0 = di.get("ch0", {})
    ch1 = di.get("ch1", {})
    exp_tx_end = (tx_base + n_words) & 0x1FF if tx_wrap else min(0x1FF, tx_base + n_words)
    exp_rx_end = (rx_base + n_words) & 0x1FF if rx_wrap else min(0x1FF, rx_base + n_words)
    if ch0.get("wdone") != n_words or ch0.get("done") != 1 or ch0.get("busy") != 0:
        errs.append(f"CH0 stat bad: {ch0} exp_len={n_words}")
    if ch1.get("wdone") != n_words or ch1.get("done") != 1 or ch1.get("busy") != 0:
        errs.append(f"CH1 stat bad: {ch1} exp_len={n_words}")
    if ch0.get("cur_addr") != exp_tx_end:
        errs.append(f"CH0 cur_addr={ch0.get('cur_addr'):#x} exp={exp_tx_end:#x}")
    if ch1.get("cur_addr") != exp_rx_end:
        errs.append(f"CH1 cur_addr={ch1.get('cur_addr'):#x} exp={exp_rx_end:#x}")
    if st.get("ch0_irq") != 1 or st.get("ch1_irq") != 1 or st.get("be_halt") != 1:
        errs.append(f"IRQ/halt counts bad: ch0_irq={st.get('ch0_irq')} ch1_irq={st.get('ch1_irq')} be_halt={st.get('be_halt')}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")

    return {
        "case_id": case_id,
        "category": 1,
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "col_be_dma_sram3": st.get("col", [0] * 9)[7],
        "col_host_be": st.get("col", [0] * 9)[8],
        "params": {
            "n_words": n_words,
            "tx_wrap": tx_wrap,
            "rx_wrap": rx_wrap,
            "tx_base": tx_base,
            "rx_base": rx_base,
            "tx_tid": tx_tid,
            "rx_tid": rx_tid,
            "wheel": wheel,
            "tx_div": tx_div,
        },
        "errors": errs,
    }


# =============================================================================
# CATEGORY 2 (80 scenarios): Adversarial HOLD/KEEP/UNDO/RESUME, Busy Races, Zero-Rem, Concurrent CH0/CH1
# =============================================================================
def run_cat2_scenario(idx: int) -> Dict[str, Any]:
    seed = 20000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    case_id = f"cat2_{idx:03d}_s{seed}"

    # Split 80 scenarios across 5 adversarial sub-categories:
    #   0..19  (20): 2A RX mid-stream HOLD/KEEP/UNDO/RESUME + stale RX FIFO flush
    #  20..39  (20): 2B Quiescent TX HOLD/UNDO/RESUME (including wrap=0 top-of-SRAM boundary!)
    #  40..57  (18): 2C Busy START|RESUME (6), START|RESUME|HOLD (6), START|UNDO no-hold (6)
    #  58..67  (10): 2D Zero-remaining START|RESUME and UNDO|RESUME + BE WAITEV
    #  68..79  (12): 2E Back-to-back ABORT -> immediate START + Concurrent BE/Host CH0/CH1
    if idx < 20:
        return _run_cat2a_rx_txn(idx, seed, rng, case_id)
    elif idx < 40:
        return _run_cat2b_tx_hold_undo(idx, seed, rng, case_id)
    elif idx < 58:
        return _run_cat2c_busy_races(idx, seed, rng, case_id)
    elif idx < 68:
        return _run_cat2d_zero_rem(idx, seed, rng, case_id)
    else:
        return _run_cat2e_abort_concurrent(idx, seed, rng, case_id)


def _dma_csrs(ch: int) -> Tuple[int, int, int, int, int]:
    if ch == 0:
        return (
            D.EXT2_DMA_CTRL,
            D.EXT2_DMA_BASE,
            D.EXT2_DMA_LEN,
            D.EXT2_DMA_STAT,
            D.EXT2_DMA_CUR_ADDR,
        )
    return (
        D.EXT2_DMA1_CTRL,
        D.EXT2_DMA1_BASE,
        D.EXT2_DMA1_LEN,
        D.EXT2_DMA1_STAT,
        D.EXT2_DMA1_CUR_ADDR,
    )


def _run_cat2a_rx_txn(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """2A: RX mid-stream HOLD / KEEP / UNDO / RESUME with bad frames & stale RX FIFO flush."""
    ch = rng.randint(0, 1)
    rx_tid = rng.randint(0, 3)
    tx_tid = (rx_tid + 1) % 4  # helper TX thread drives exact 16-bit words into rx_tid over uio[0..1]
    wrap = rng.randint(0, 1)
    ctrl_off, base_off, _, stat_off, cur_off = _dma_csrs(ch)

    n_frames = rng.randint(2, 5)
    frames: List[Tuple[bool, List[int]]] = []
    good_total = 0
    for f_i in range(n_frames):
        flen = rng.randint(1, 5)
        is_good = (f_i == n_frames - 1) if good_total == 0 else (rng.random() < 0.55)
        words = [((f_i + 1) << 12) | ((idx & 0xF) << 8) | rng.randint(0, 0xFF) for _ in range(flen)]
        frames.append((is_good, words))
        if is_good:
            good_total += flen

    if wrap:
        base = rng.choice([510, 511, 509, rng.randint(0x010, 0x1F0)])
    else:
        base = rng.randint(0x010, 0x200 - good_total - 8)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Helper TX thread sends 1 word at a time on demand (each G_CTRL start sends 1 word!)
    p_tx1 = build_clocked_tx_vliw(1, dly=2)
    # RX thread continuously receives 16-bit words from uio[0]/uio[1]
    p_rx_inf = V02Asm()
    p_rx_inf.label("lp")
    p_rx_inf.wait("WM_PIN_1", 1)
    p_rx_inf.insn(rx="SAMP_L0")
    p_rx_inf.wait("WM_PIN_0", 1)
    p_rx_inf.jmp("lp")

    cb.load_vliw(tx_tid, p_tx1)
    cb.load_vliw(rx_tid, p_rx_inf)
    cb.wrb(D.thr_csr(tx_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
    cb.wrb(D.thr_csr(rx_tid, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10), 0, (1 << 8) | 0, 0])
    cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, tx_tid, 0))
    cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, tx_tid, 1))
    cb.set_wheel([tx_tid, rx_tid])

    # Start RX thread & RX DMA for exact good_total words
    cb.wrb(D.csr_addr(base_off), [base, good_total])
    cb.clr_stats()
    cb.wr(D.csr_addr(D.G_CTRL), 1 << rx_tid)
    cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, sram_sel=0, wrap=wrap))

    expected_good: List[int] = []
    sim_rem = good_total
    exp_irqs = 0
    for is_good, words in frames:
        # Take HOLD checkpoint before each frame
        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
        chk_rem = sim_rem
        # Send all words of this frame through live TX->wire->RX->DMA
        for w in words:
            cb.wr(D.thr_csr(tx_tid, D.T_TXDATA), w)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << tx_tid)
            cb.wait(280)
            if sim_rem > 0:
                sim_rem -= 1
                if sim_rem == 0:
                    exp_irqs += 1
        if is_good:
            expected_good.extend(words)
            if rng.random() < 0.7:
                cb.wr(D.csr_addr(ctrl_off), DMA_KEEP)
        else:
            # Bad frame: roll back to chk_rem!
            two_step = rng.random() < 0.5
            if two_step:
                cb.wr(D.csr_addr(ctrl_off), DMA_UNDO)  # stops DMA & rolls back
                # Push 1..3 stale words into RX FIFO while DMA is stopped!
                n_stale = rng.randint(1, 3)
                for s_i in range(n_stale):
                    cb.wr(D.thr_csr(tx_tid, D.T_TXDATA), 0xBAD0 | s_i)
                    cb.wr(D.csr_addr(D.G_CTRL), 1 << tx_tid)
                    cb.wait(280)
                # Hold & UNDO|RESUME to flush stale RX FIFO in 1 cycle!
                cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
                cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
            else:
                cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
            sim_rem = chk_rem
            if sim_rem == 0:
                exp_irqs += 1

    cb.wait_until(1 << ch, 5000, 1)
    cb.wr(D.csr_addr(D.G_CTRL), 0x00F0)  # stop threads
    cb.dump_stats(1)
    cb.dump_sram3(0, 512, 20)

    res = run_sim(cb.finish(), case_id)
    errs: List[str] = list(res.raw_errors)
    st = res.stats.get(1, {})
    di = res.dma_int.get(1, {})
    ch_d = di.get("ch0" if ch == 0 else "ch1", {})
    sram = res.sram3.get(20, [])

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT ch={ch} state={ch_d}")
    if len(sram) == 512:
        got = [sram[(base + i) & 0x1FF] for i in range(good_total)]
        if got != expected_good:
            errs.append(f"RX TXN SRAM mismatch: got={[hex(x) for x in got]} exp={[hex(x) for x in expected_good]}")
    exp_addr = (base + good_total) & 0x1FF if wrap else min(0x1FF, base + good_total)
    if ch_d.get("wdone") != good_total or ch_d.get("done") != 1 or ch_d.get("busy") != 0:
        errs.append(f"CH{ch} bad end state: {ch_d} exp_wdone={good_total}")
    if ch_d.get("cur_addr") != exp_addr:
        errs.append(f"CH{ch} cur_addr={ch_d.get('cur_addr'):#x} exp={exp_addr:#x}")
    if di.get("rxf", [0]*4)[rx_tid] != 0:
        errs.append(f"stale RX FIFO words remaining: {di.get('rxf')}")
    irq_cnt = st.get("ch0_irq" if ch == 0 else "ch1_irq")
    if irq_cnt != exp_irqs:
        errs.append(f"expected {exp_irqs} IRQs, got {irq_cnt}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 2,
        "subcat": "2A_rx_hold_keep_undo_resume",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {"ch": ch, "rx_tid": rx_tid, "wrap": wrap, "base": base, "good_total": good_total, "exp_irqs": exp_irqs},
        "errors": errs,
    }


def _run_cat2b_tx_hold_undo(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """2B: Quiescent TX HOLD/UNDO/RESUME (including wrap=0 top-of-SRAM base+len==512!)."""
    ch = rng.randint(0, 1)
    tid = rng.randint(0, 3)
    # Cover wrap=0 normal, wrap=0 top-of-SRAM (base+len==512 reaching 0x1FF), and wrap=1 across 0x1FF->0x000
    sub_idx = idx - 20
    if sub_idx < 4:
        # Specifically hit wrap=0 base+len==512 where word 0x1FF IS issued before TXN_HOLD!
        wrap = 0
        n_words = rng.randint(2, 5)
        base = 512 - n_words
    elif sub_idx < 10:
        wrap = 1
        n_words = rng.randint(4, 18)
        base = 512 - rng.randint(1, min(n_words - 1, 6))
    else:
        wrap = rng.randint(0, 1)
        n_words = rng.randint(3, 20)
        base = rng.randint(0x010, 0x1D0)

    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)
    payload = [0x4000 | ((sub_idx & 0x1F) << 6) | i for i in range(n_words)]

    # Consumer VLIW: pops n_words from TX FIFO
    p_pop = V02Asm()
    p_pop.set_y(n_words - 1)
    p_pop.label("lp")
    p_pop.insn(flow="FLOW_PULL_WAIT")
    p_pop.jnz_y("lp")
    p_pop.halt()

    # Optional pre-HOLD partial drain (0..min(3, n_words-2) words popped BEFORE HOLD, then pause!)
    pre_pop = 0 if n_words <= 4 else rng.randint(0, min(3, n_words - 3))
    p_pre = V02Asm()
    if pre_pop > 0:
        p_pre.set_y(pre_pop - 1)
        p_pre.label("plp")
        p_pre.insn(flow="FLOW_PULL_WAIT")
        p_pre.jnz_y("plp")
    p_pre.halt()

    p_rest = V02Asm(origin=16)
    rem_pop = n_words - pre_pop
    p_rest.set_y(rem_pop - 1)
    p_rest.label("rlp")
    p_rest.insn(flow="FLOW_PULL_WAIT")
    p_rest.jnz_y("rlp")
    p_rest.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.set_mon(tx_mask=(1 << tid), rx_mask=0)

    # Write sentinels before and after buffer in SRAM #3
    if not wrap and base > 0:
        cb.wr(base - 1, 0xDEAD)
    for i, w in enumerate(payload):
        cb.wr((base + i) & 0x1FF, w)

    cb.load_vliw(tid, p_pre, origin=0)
    cb.load_vliw(tid, p_rest, origin=16)
    cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([tid])

    cb.wrb(D.csr_addr(base_off), [base, n_words])
    cb.clr_stats()
    # Start TX DMA; thread is stopped (quiescent!) or pops pre_pop words then halts
    cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=0, wrap=wrap))
    if pre_pop > 0:
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait_until(1 << (4 + tid), 500, 1)
    cb.wait(30)  # let TX FIFO fill (up to 4 words + optional skid) while thread is quiescent!

    # Issue TXN_HOLD while quiescent!
    cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)
    cb.dump_stats(1)

    # Now UNDO + RESUME (1-write or 2-write) -> flushes TX FIFO and must re-send ALL unpopped words!
    if rng.random() < 0.5:
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
    else:
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO)
        cb.wait(rng.randint(2, 12))
        cb.wr(D.csr_addr(ctrl_off), DMA_START | DMA_RESUME)
    cb.wait(25)

    # Start remaining consumer from PC=16 to drain all rem_pop words!
    cb.wr(D.thr_csr(tid, D.T_PC_CFG), 16)
    cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
    cb.wait_until((1 << ch) | (1 << (4 + tid)), 3000, 2)
    cb.dump_stats(2)

    res = run_sim(cb.finish(), case_id)
    errs: List[str] = list(res.raw_errors)
    got_tx = res.txlog.get((2, tid), [])
    di2 = res.dma_int.get(2, {})
    ch_d = di2.get("ch0" if ch == 0 else "ch1", {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(2, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT waiting for TX drain: got {len(got_tx)}/{n_words} ch={ch_d}")
    if got_tx != payload:
        errs.append(
            f"TX HOLD/UNDO word corruption (wrap={wrap} base={base:#x} len={n_words} pre_pop={pre_pop}): "
            f"got={[hex(x) for x in got_tx]} exp={[hex(x) for x in payload]}"
        )
    if ch_d.get("wdone") != n_words or ch_d.get("done") != 1 or ch_d.get("busy") != 0:
        errs.append(f"CH{ch} bad end state: {ch_d} exp_wdone={n_words}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 2,
        "subcat": "2B_quiescent_tx_hold_undo_resume",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {"ch": ch, "tid": tid, "wrap": wrap, "base": base, "n_words": n_words, "pre_pop": pre_pop},
        "errors": errs,
    }


def _run_cat2c_busy_races(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """2C: Busy START|RESUME (6), Busy START|RESUME|HOLD (6), Busy START|UNDO no-hold (6)."""
    sub = idx - 40
    if sub < 6:
        race_kind = "START_RESUME"
        race_cmd = DMA_START | DMA_RESUME
    elif sub < 12:
        race_kind = "START_RESUME_HOLD"
        race_cmd = DMA_START | DMA_RESUME | DMA_HOLD
    else:
        race_kind = "START_UNDO_NO_HOLD"
        race_cmd = DMA_START | DMA_UNDO

    ch = rng.randint(0, 1)
    tid = rng.randint(0, 3)
    direction = 0 if (sub % 3 != 2) else 1  # emphasize TX (skid/rif) + also cover RX
    sram_sel = rng.randint(0, 1) if direction == 0 else 0
    sbase = D.LA_SRAM_BASE if sram_sel else D.BE_SRAM_BASE
    n_words = rng.randint(10, 18)
    base = rng.randint(0x020, 0x160)
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    if direction == 0:
        payload = [0x5000 | ((sub & 0x1F) << 5) | i for i in range(n_words)]
        cb.wrb(sbase + base, payload)
        p_slow = V02Asm()
        p_slow.set_y(n_words - 1)
        p_slow.label("lp")
        p_slow.insn(flow="FLOW_PULL_WAIT", dly=7)
        p_slow.jnz_y("lp", dly=7)
        p_slow.halt()
        cb.load_vliw(tid, p_slow)
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 16, 0x00FF, 0, 0, 0])
        cb.set_wheel([tid])
        cb.set_mon(tx_mask=(1 << tid), rx_mask=0)
        cb.wrb(D.csr_addr(base_off), [base, n_words])
        cb.clr_stats()
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=sram_sel))
        cb.wait(25)  # fills 4-word TX FIFO + 1 word in skid_valid!
        # Inject 1st race while DMA is guaranteed busy with skid_valid=1!
        cb.wr(D.csr_addr(ctrl_off), race_cmd)
        cb.dump_stats(1)
        # Start slow consumer (dly=7 + div=2 => ~48 clks/word => >=480 clks total) and inject 2nd race mid-flight!
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(rng.randint(10, 35))
        cb.wr(D.csr_addr(ctrl_off), race_cmd)
        cb.wait_until((1 << ch) | (1 << (4 + tid)), 8000, 2)
        cb.dump_stats(2)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        di1 = res.dma_int.get(1, {}).get("ch0" if ch == 0 else "ch1", {})
        di2 = res.dma_int.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
        got_tx = res.txlog.get((2, tid), [])
        st2 = res.stats.get(2, {})

        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"TIMEOUT ({race_kind}) TX got {len(got_tx)}/{n_words} di2={di2}")
        if got_tx != payload:
            errs.append(f"{race_kind} DROPPED/CORRUPTED TX WORDS: got={len(got_tx)}/{n_words} {[hex(x) for x in got_tx]} exp={[hex(x) for x in payload]}")
        if di2.get("wdone") != n_words or di2.get("done") != 1:
            errs.append(f"{race_kind} bad end wdone={di2.get('wdone')}/{n_words} done={di2.get('done')}")
        if st2.get("ch0_irq" if ch == 0 else "ch1_irq") != 1:
            errs.append(f"{race_kind} bad IRQ count={st2.get('ch0_irq' if ch == 0 else 'ch1_irq')}")
        # For START|RESUME|HOLD while busy: verify whether HOLD took effect or was silently ignored!
        if race_kind == "START_RESUME_HOLD" and di1.get("held") != 1:
            errs.append(f"START_RESUME_HOLD_IGNORED_HOLD: busy START|RESUME|HOLD silently dropped TXN_HOLD (txn_held={di1.get('held')}, expected 1)")
    else:
        # RX direction busy race
        p_rx = V02Asm()
        p_rx.set_y(n_words - 1)
        p_rx.label("lp")
        p_rx.rpt(body_len=1, count=7, rx="SAMP_L0")
        p_rx.insn(rx="SAMP_L0", dly=4)
        p_rx.jnz_y("lp", dly=4)
        p_rx.halt()
        cb.load_vliw(tid, p_rx)
        cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 3, (7 << 4) | (1 << 10), 0, tid, 0])
        cb.set_wheel([tid])
        cb.set_ext(oe=(1 << tid), val=(1 << tid), low=0)
        cb.wrb(D.csr_addr(base_off), [base, n_words])
        cb.clr_stats()
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=1, tid=tid, sram_sel=0))
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(rng.randint(20, 80))
        cb.wr(D.csr_addr(ctrl_off), race_cmd)
        cb.dump_stats(1)
        cb.wait_until((1 << ch) | (1 << (4 + tid)), 8000, 2)
        cb.dump_stats(2)
        cb.dump_sram3(base, n_words, 20)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        di1 = res.dma_int.get(1, {}).get("ch0" if ch == 0 else "ch1", {})
        di2 = res.dma_int.get(2, {}).get("ch0" if ch == 0 else "ch1", {})
        got_sram = res.sram3.get(20, [])
        if res.xz != 0:
            errs.append(f"xz={res.xz}")
        if res.wait_res.get(2, (0, 1))[1] != 0:
            errs.append(f"TIMEOUT ({race_kind}) RX di2={di2}")
        if got_sram != [0x00FF] * n_words or di2.get("wdone") != n_words:
            errs.append(f"{race_kind} RX mismatch: wdone={di2.get('wdone')}/{n_words} sram={got_sram}")
        if race_kind == "START_RESUME_HOLD" and di1.get("held") != 1:
            errs.append(f"START_RESUME_HOLD_IGNORED_HOLD: busy START|RESUME|HOLD silently dropped TXN_HOLD (txn_held={di1.get('held')}, expected 1)")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 2,
        "subcat": f"2C_{race_kind}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {"race_kind": race_kind, "ch": ch, "tid": tid, "dir": direction, "sram_sel": sram_sel, "n_words": n_words},
        "errors": errs,
    }


def _run_cat2d_zero_rem(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """2D: Zero-remaining START|RESUME and UNDO|RESUME -> dma_done=1 + 1-cycle IRQ + BE WAITEV wake."""
    ch = rng.randint(0, 1)
    tid = rng.randint(0, 3)
    mode = "START_RESUME" if (idx % 2 == 0) else "UNDO_RESUME"
    sram_sel = rng.randint(0, 1)
    sbase = D.LA_SRAM_BASE if sram_sel else D.BE_SRAM_BASE
    base = rng.randint(0x080, 0x180)
    n_words = rng.randint(1, 4)
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)

    be_words, _ = byteasm.assemble(
        """
            waitev 0x40
            li  r1, 0x01e0
            li  r2, 0xcafe
            st  r2, [r1+0]
            halt
        """,
        origin=0,
    )

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, be_words)
    cb.wr(0x01E0, 0x0000)
    cb.wrb(sbase + base, [0x7700 + i for i in range(n_words)])
    # Run initial TX burst (1..4 words -> finishes into TX FIFO immediately, rem==0!)
    cb.wrb(D.csr_addr(base_off), [base, n_words])
    cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=sram_sel))
    cb.wait_until(1 << ch, 500, 1)
    # Drain TX FIFO so hold_eff_tx_q == 0 -> txn_chk_rem == 0!
    p_pop = V02Asm()
    p_pop.set_y(n_words - 1)
    p_pop.label("lp")
    p_pop.insn(flow="FLOW_PULL_WAIT")
    p_pop.jnz_y("lp")
    p_pop.halt()
    cb.load_vliw(tid, p_pop)
    cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([tid])
    cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
    cb.wait_until(1 << (4 + tid), 500, 2)

    if mode == "UNDO_RESUME":
        cb.wr(D.csr_addr(ctrl_off), DMA_HOLD)  # snapshots rem == 0!

    # Start BE waiting on WAITEV 0x40, clear stats, then trigger zero-rem resume!
    cb.clr_stats()
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wait(30)
    if mode == "START_RESUME":
        cb.wr(D.csr_addr(ctrl_off), DMA_START | DMA_RESUME)
    else:
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)

    cb.wait_until(0x0004, 1000, 3)  # BE halted
    cb.dump_stats(3)
    cb.rd(0x01E0, 10)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(3, {})
    ch_d = res.dma_int.get(3, {}).get("ch0" if ch == 0 else "ch1", {})
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(3, (0, 1))[1] != 0:
        errs.append(f"BE WAITEV 0x40 HUNG on zero-rem {mode}! st={st} ch={ch_d}")
    if ch_d.get("done") != 1 or ch_d.get("busy") != 0 or ch_d.get("wdone") != n_words:
        errs.append(f"Zero-rem {mode} bad DMA state: {ch_d}")
    if st.get("ch0_irq" if ch == 0 else "ch1_irq") != 1:
        errs.append(f"Zero-rem {mode} expected 1 IRQ pulse, got {st.get('ch0_irq' if ch == 0 else 'ch1_irq')}")
    if res.rd.get(10) != 0xCAFE:
        errs.append(f"BE marker mismatch: got={res.rd.get(10):#x}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 2,
        "subcat": f"2D_zero_rem_{mode}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {"mode": mode, "ch": ch, "tid": tid, "sram_sel": sram_sel, "n_words": n_words},
        "errors": errs,
    }


def _run_cat2e_abort_concurrent(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """2E: Back-to-back ABORT -> immediate START + Concurrent BE(CH0) / Host(CH1) commands."""
    n1 = rng.randint(8, 16)
    n2 = rng.randint(6, 16)
    base0_a = rng.randint(0x0A0, 0x0D0)
    base0_b = rng.randint(0x100, 0x130)
    base1_b = rng.randint(0x160, 0x1A0)
    pay0_a = [0xEE00 | i for i in range(n1)]
    pay0_b = [0x1100 | ((idx & 0xF) << 5) | i for i in range(n2)]
    pay1_b = [0x2200 | ((idx & 0xF) << 5) | i for i in range(n2)]

    # BE program: waits short time, issues ABORT on CH0, immediately starts CH0 with base0_b/n2, then halts!
    # Also flushes T0 TX FIFO via HOLD+UNDO before fresh start? Better: ABORT CH0 while T0 drains old, OR
    # start fresh on T2 while CH0 aborted T0! Using T2 on fresh start avoids leftover T0 TX FIFO words while
    # proving CH0 internal skid_valid / rd_in_flight are 100% wiped on ABORT -> immediate START!
    ch0_ctrl_b = pack_dma_ctrl(start=1, direction=0, tid=2, sram_sel=0)
    be_prog, _ = byteasm.assemble(
        f"""
            li   r1, 0x{D.csr_addr(D.EXT2_DMA_CTRL):04x}
            li   r2, 0x{D.csr_addr(D.EXT2_DMA_BASE):04x}
            li   r3, 0x{D.csr_addr(D.EXT2_DMA_LEN):04x}
            ldi  r4, 0x{DMA_ABORT:02x}
            st   r4, [r1+0]
            li   r5, 0x{base0_b:04x}
            st   r5, [r2+0]
            li   r5, 0x{n2:04x}
            st   r5, [r3+0]
            li   r5, 0x{ch0_ctrl_b:04x}
            st   r5, [r1+0]
            halt
        """,
        origin=0,
    )

    p_pop2 = V02Asm()
    p_pop2.set_y(n2 - 1)
    p_pop2.label("lp")
    p_pop2.insn(flow="FLOW_PULL_WAIT")
    p_pop2.jnz_y("lp")
    p_pop2.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, be_prog)
    cb.wrb(base0_a, pay0_a)
    cb.wrb(base0_b, pay0_b)
    cb.wrb(base1_b, pay1_b)
    cb.load_vliw(2, p_pop2)
    cb.load_vliw(3, p_pop2)
    cb.wrb(D.thr_csr(2, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.wrb(D.thr_csr(3, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([2, 3])
    cb.set_mon(tx_mask=0xC, rx_mask=0)  # monitor T2 & T3

    # Start dirty CH0 on T0 & dirty CH1 on T1 (both stall with skid_valid=1!)
    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [base0_a, n1])
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [base0_a, n1])
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0))
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=0, tid=1, sram_sel=0))
    cb.wait(30)  # BOTH CH0 & CH1 now have skid_valid=1!

    cb.clr_stats()
    # Launch BE (which immediately ABORTs + restarts CH0 on T2) WHILE Host SPI simultaneously ABORTs + restarts CH1 on T3!
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_ABORT)
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [base1_b, n2])
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=0, tid=3, sram_sel=0))
    cb.wr(D.csr_addr(D.G_CTRL), (1 << 2) | (1 << 3))

    cb.wait_until(0x00C7, 4000, 1)  # CH0 done, CH1 done, BE halted, T2/T3 halted
    cb.dump_stats(1)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    di = res.dma_int.get(1, {})
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT di={di}")
    if res.txlog.get((1, 2)) != pay0_b:
        errs.append(f"CH0 post-ABORT mismatch: got={res.txlog.get((1,2))} exp={pay0_b}")
    if res.txlog.get((1, 3)) != pay1_b:
        errs.append(f"CH1 post-ABORT mismatch: got={res.txlog.get((1,3))} exp={pay1_b}")
    if st.get("ch0_irq") != 1 or st.get("ch1_irq") != 1:
        errs.append(f"post-ABORT IRQ bad: ch0={st.get('ch0_irq')} ch1={st.get('ch1_irq')}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 2,
        "subcat": "2E_abort_restart_concurrent_ch0_ch1",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {"n1": n1, "n2": n2},
        "errors": errs,
    }


# =============================================================================
# CATEGORY 3 (40 scenarios): C12 W1C Exact Same-Cycle Collisions + FINDING-2 IRQ Storm
# =============================================================================
def run_cat3_scenario(idx: int) -> Dict[str, Any]:
    seed = 30000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    case_id = f"cat3_{idx:03d}_s{seed}"

    if idx < 10:
        return _run_cat3_tirq_ttrap(idx, seed, rng, case_id)
    elif idx < 18:
        return _run_cat3_host_irq(idx, seed, rng, case_id)
    elif idx < 26:
        return _run_cat3_clc_stat(idx, seed, rng, case_id)
    elif idx < 32:
        return _run_cat3_xbar_tcam(idx, seed, rng, case_id)
    else:
        return _run_cat3_finding2_storm(idx, seed, rng, case_id)


def _run_cat3_tirq_ttrap(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """Exact same-cycle W1C collision on T_CTRL[6] (t_irq) and adjacent thread isolation."""
    tid = idx % 4
    other_tid = (tid + 1) % 4
    wheel_len = rng.choice([2, 3, 4])
    wheel = [tid, other_tid] if wheel_len == 2 else ([tid, other_tid, (tid + 2) % 4] if wheel_len == 3 else [0, 1, 2, 3])
    dly_val = 165

    p_other = V02Asm()
    p_other.irq(host_irq=0)
    p_other.halt()

    p_t = V02Asm()
    p_t.wait60(dly_val)
    p_t.irq(host_irq=0)
    p_t.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.load_vliw(other_tid, p_other)
    cb.load_vliw(tid, p_t)
    cb.wrb(D.thr_csr(other_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel(wheel)

    # Fire other_tid once so t_irq[other_tid] == 1 throughout
    cb.wr(D.csr_addr(D.G_CTRL), 1 << other_tid)
    cb.wait(30)
    cb.clr_stats()

    # Sweep wait(phase) before colliding W1C write across 0..31 -> covers every single clock edge & wheel residue!
    phases = list(range(0, 32))
    for k_i, ph in enumerate(phases):
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(ph)
        cb.wr(D.thr_csr(tid, D.T_CTRL), 0x0041)  # W1C irq bit 6 while keeping running=1!
        cb.wait(44 - ph)
        cb.rd(D.thr_csr(tid, D.T_CTRL), 100 + k_i)
        cb.dump_stats(100 + k_i)
    cb.rd(D.thr_csr(other_tid, D.T_CTRL), 999)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    if res.xz != 0:
        errs.append(f"xz={res.xz}")

    prev_col = 0
    exact_hits = 0
    for k_i, ph in enumerate(phases):
        st = res.stats.get(100 + k_i, {})
        cur_col = st.get("col", [0] * 9)[0]
        tctrl = res.rd.get(100 + k_i, 0)
        tirq_bit = (tctrl >> 6) & 1
        if cur_col > prev_col:
            exact_hits += (cur_col - prev_col)
            if tirq_bit != 1:
                errs.append(f"C12 T_IRQ LOST on exact same-cycle collision at phase={ph}! T_CTRL={tctrl:#06x}")
        prev_col = cur_col

    if exact_hits == 0:
        errs.append(f"Missed exact T_IRQ collision window (wheel={wheel})")
    if ((res.rd.get(999, 0) >> 6) & 1) != 1:
        errs.append(f"Cross-thread W1C clobber: other_tid={other_tid} T_CTRL={res.rd.get(999, 0):#06x}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 3,
        "subcat": "3A_c12_t_irq_exact_collision",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "exact_collisions": exact_hits,
        "errors": errs,
    }


def _run_cat3_host_irq(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """Exact same-cycle collision between CSR_HOST_IRQ clear (0) and core_host_irq_pulse."""
    tid = idx % 4
    wheel_len = rng.choice([1, 2, 4])
    wheel = [tid] if wheel_len == 1 else ([tid, (tid + 1) % 4] if wheel_len == 2 else [0, 1, 2, 3])
    dly_val = 165

    p_t = V02Asm()
    p_t.wait60(dly_val)
    p_t.irq(host_irq=1)
    p_t.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.load_vliw(tid, p_t)
    cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel(wheel)
    cb.clr_stats()

    phases = list(range(0, 32))
    for k_i, ph in enumerate(phases):
        cb.wr(D.csr_addr(D.HOST_IRQ), 0)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait(ph)
        cb.wr(D.csr_addr(D.HOST_IRQ), 0)  # colliding clear!
        cb.wait(44 - ph)
        cb.rd(D.csr_addr(D.HOST_IRQ), 100 + k_i)
        cb.dump_stats(100 + k_i)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    if res.xz != 0:
        errs.append(f"xz={res.xz}")

    prev_col = 0
    exact_hits = 0
    for k_i, ph in enumerate(phases):
        cur_col = res.stats.get(100 + k_i, {}).get("col", [0] * 9)[2]
        hirq = res.rd.get(100 + k_i, 0) & 1
        if cur_col > prev_col:
            exact_hits += (cur_col - prev_col)
            if hirq != 1:
                errs.append(f"C12 HOST_IRQ LOST on exact collision at phase={ph}!")
        prev_col = cur_col
    if exact_hits == 0:
        errs.append(f"Missed exact HOST_IRQ collision window (wheel={wheel})")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 3,
        "subcat": "3B_c12_host_irq_exact_collision",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "exact_collisions": exact_hits,
        "errors": errs,
    }


def _run_cat3_clc_stat(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """Exact same-cycle W1C collision on CSR_CLC_STAT[7:4] vs clc_fire_now (same & adjacent bits)."""
    clc_idx = idx % 4
    adj_idx = (clc_idx + 1) % 4
    pin_a = clc_idx
    pin_b = adj_idx
    sustain = rng.randint(1, 3)

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    lut_buf = D.make_lut4(lambda a, b, c, d: a)
    cb.wrb(D.clc_csr(clc_idx, 0), [lut_buf, pin_a, (sustain << 1) | 1])
    cb.wrb(D.clc_csr(adj_idx, 0), [lut_buf, pin_b, (1 << 1) | 1])
    cb.set_ext(oe=(1 << pin_b), val=(1 << pin_b), low=0)
    cb.wait(6)
    cb.set_ext(oe=(1 << pin_a) | (1 << pin_b), val=0, low=0)
    cb.wait(6)
    cb.clr_stats()

    starts = list(range(155, 175))
    w1c_mask = 1 << (4 + clc_idx)
    for k_i, st_off in enumerate(starts):
        cb.wr(D.csr_addr(D.CLC_STAT), w1c_mask)
        cb.wait(4)
        cb.arm_pulse(0, pin_a, st_off, sustain + 3, 1, 200, 1)
        cb.wr(D.csr_addr(D.CLC_STAT), w1c_mask)
        cb.wait(25)
        cb.stop_streams()
        cb.rd(D.csr_addr(D.CLC_STAT), 100 + k_i)
        cb.dump_stats(100 + k_i)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    prev_col = 0
    exact_hits = 0
    for k_i, st_off in enumerate(starts):
        cur_col = res.stats.get(100 + k_i, {}).get("col", [0] * 9)[3]
        cstat = res.rd.get(100 + k_i, 0)
        if ((cstat >> (4 + adj_idx)) & 1) != 1:
            errs.append(f"Adjacent CLC{adj_idx} latched bit clobbered at st_off={st_off}: CLC_STAT={cstat:#06x}")
        if cur_col > prev_col:
            exact_hits += (cur_col - prev_col)
            if ((cstat >> (4 + clc_idx)) & 1) != 1:
                errs.append(f"C12 CLC{clc_idx} LOST on exact collision at st_off={st_off}: CLC_STAT={cstat:#06x}")
        prev_col = cur_col
    if exact_hits == 0:
        errs.append("Missed exact CLC_STAT collision window")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 3,
        "subcat": "3C_c12_clc_stat_exact_collision",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "exact_collisions": exact_hits,
        "errors": errs,
    }


def _run_cat3_xbar_tcam(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """Exact same-cycle collision on EXT2_XBAR_STAT W1C (even) or TCAM_CTRL[5] clear (odd)."""
    do_xbar = (idx % 2 == 0)
    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    if do_xbar:
        src_tid = rng.randint(0, 3)
        dst_tid = (src_tid + 1) % 4
        adj_tid = (src_tid + 2) % 4
        wheel_len = rng.choice([1, 2, 4])
        wheel = [src_tid] if wheel_len == 1 else ([src_tid, dst_tid] if wheel_len == 2 else [0, 1, 2, 3])
        route = (1 << src_tid) << (dst_tid * 4)
        cb.wr(D.csr_addr(D.EXT2_XBAR_ROUTE), route | ((1 << src_tid) << (adj_tid * 4)))
        cb.wr(D.csr_addr(D.EXT2_XBAR_CTRL), 1 << src_tid)  # latches adj_tid & dst_tid
        cb.wr(D.csr_addr(D.EXT2_XBAR_ROUTE), route)
        p = V02Asm()
        p.wait60(165)
        p.evt()
        p.halt()
        cb.load_vliw(src_tid, p)
        cb.wrb(D.thr_csr(src_tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
        cb.set_wheel(wheel)
        cb.clr_stats()

        phases = list(range(0, 32))
        for k_i, ph in enumerate(phases):
            cb.wr(D.csr_addr(D.EXT2_XBAR_STAT), 1 << dst_tid)
            cb.wr(D.csr_addr(D.G_CTRL), 1 << src_tid)
            cb.wait(ph)
            cb.wr(D.csr_addr(D.EXT2_XBAR_STAT), 1 << dst_tid)
            cb.wait(44 - ph)
            cb.rd(D.csr_addr(D.EXT2_XBAR_STAT), 100 + k_i)
            cb.dump_stats(100 + k_i)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        prev_col = 0
        exact_hits = 0
        for k_i, ph in enumerate(phases):
            cur_col = res.stats.get(100 + k_i, {}).get("col", [0] * 9)[4]
            xst = res.rd.get(100 + k_i, 0)
            if ((xst >> adj_tid) & 1) != 1:
                errs.append(f"XBAR adjacent bit {adj_tid} clobbered: {xst:#06x}")
            if cur_col > prev_col:
                exact_hits += (cur_col - prev_col)
                if ((xst >> dst_tid) & 1) != 1:
                    errs.append(f"C12 XBAR doorbell LOST on exact collision at phase={ph}: {xst:#06x}")
            prev_col = cur_col
        if exact_hits == 0:
            errs.append(f"Missed exact XBAR_STAT collision window (wheel={wheel})")
        subcat = "3D_c12_xbar_stat_exact_collision"
    else:
        pin = rng.randint(0, 5)
        cb.set_ext(oe=(1 << pin), val=0, low=0)
        cb.wait(6)
        cb.wrb(D.tcam_csr(0, 0), [1 << pin, 1 << pin, D.pack_tcam_act(en=1, cap_ts=1)])
        cb.wr(D.csr_addr(D.TCAM_CTRL), 1)
        cb.clr_stats()

        starts = list(range(155, 175))
        for k_i, st_off in enumerate(starts):
            cb.wr(D.csr_addr(D.TCAM_CTRL), (1 << 5) | 1)
            cb.wait(4)
            cb.arm_pulse(0, pin, st_off, 1, 1, 200, 1)
            cb.wr(D.csr_addr(D.TCAM_CTRL), (1 << 5) | 1)
            cb.wait(25)
            cb.stop_streams()
            cb.rd(D.csr_addr(D.TCAM_STAT), 100 + k_i)
            cb.dump_stats(100 + k_i)

        res = run_sim(cb.finish(), case_id)
        errs = list(res.raw_errors)
        prev_col = 0
        exact_hits = 0
        for k_i, st_off in enumerate(starts):
            cur_col = res.stats.get(100 + k_i, {}).get("col", [0] * 9)[5]
            tst = res.rd.get(100 + k_i, 0)
            if cur_col > prev_col:
                exact_hits += (cur_col - prev_col)
                if (tst & 1) != 1 or ((tst >> 6) & 0xFF) < 1:
                    errs.append(f"C12 TCAM hit LOST on exact collision at st_off={st_off}: TCAM_STAT={tst:#06x}")
            prev_col = cur_col
        if exact_hits == 0:
            errs.append("Missed exact TCAM_CTRL collision window")
        subcat = "3D_c12_tcam_stat_exact_collision"

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 3,
        "subcat": subcat,
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "exact_collisions": exact_hits,
        "errors": errs,
    }


def _run_cat3_finding2_storm(idx: int, seed: int, rng: random.Random, case_id: str) -> Dict[str, Any]:
    """FINDING-2: Simultaneous DMA0_DONE + DMA1_DONE + T_IRQ + CLC_FIRE + Host SPI W1C under load."""
    n_words = rng.randint(4, 12)
    # T0 consumes CH0 TX, T1 consumes CH1 TX; T2 fires periodic FLOW_IRQ; CLC0 fires on uio[4]
    # Byte Engine executes WAITEV 0x40 in a loop, polls BOTH DMA_STAT & DMA1_STAT until both done==1,
    # writes confirmation words to SRAM #3 @ 0x01D0..0x01D2, and halts!
    be_prog, _ = byteasm.assemble(
        f"""
        wait_both:
            waitev 0x40
            li   r1, 0x{D.csr_addr(D.EXT2_DMA_STAT):04x}
            ld   r2, [r1+0]
            li   r3, 0x{D.csr_addr(D.EXT2_DMA1_STAT):04x}
            ld   r4, [r3+0]
            and  r2, r4
            shri r2, 14
            andi r2, 1
            cmpi r2, 1
            bne  wait_both
            li   r5, 0x01d0
            li   r6, 0x5a5a
            st   r6, [r5+0]
            halt
        """,
        origin=0,
    )

    p_pop = V02Asm()
    p_pop.set_y(n_words - 1)
    p_pop.label("lp")
    p_pop.insn(flow="FLOW_PULL_WAIT", dly=2)
    p_pop.jnz_y("lp", dly=2)
    p_pop.halt()

    p_irq = V02Asm()
    p_irq.set_y(3)
    p_irq.label("ilp")
    p_irq.wait60(rng.randint(25, 45))
    p_irq.irq(host_irq=1)
    p_irq.jnz_y("ilp")
    p_irq.halt()

    pay0 = [0x9100 | i for i in range(n_words)]
    pay1 = [0x9200 | i for i in range(n_words)]

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.wrb(0x0000, be_prog)
    cb.wrb(0x0080, pay0)
    cb.wrb(0x00C0, pay1)
    cb.wr(0x01D0, 0x0000)

    cb.load_vliw(0, p_pop)
    cb.load_vliw(1, p_pop)
    cb.load_vliw(2, p_irq)
    for t in range(3):
        cb.wrb(D.thr_csr(t, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([0, 1, 2])
    cb.set_mon(tx_mask=0x3, rx_mask=0)

    # Configure CLC0 on uio[4]
    lut_buf = D.make_lut4(lambda a, b, c, d: a)
    cb.wrb(D.clc_csr(0, 0), [lut_buf, 4, (1 << 1) | 1])
    cb.set_ext(oe=0x10, val=0, low=0)

    # Configure CH0 (T0, SRAM #3) & CH1 (T1, SRAM #3) with identical lengths so they complete near-simultaneously!
    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [0x0080, n_words])
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [0x00C0, n_words])

    cb.clr_stats()
    # Start BE, CH0, CH1, T0, T1, T2, plus periodic CLC0 pulses!
    cb.wr(D.csr_addr(D.G_CTRL), 1 << 8)
    cb.arm_pulse(0, 4, 20, 4, 1, 35, 10)
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0))
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=0, tid=1, sram_sel=0))
    cb.wr(D.csr_addr(D.G_CTRL), 0x0007)

    # Concurrently clear T2_IRQ, HOST_IRQ, CLC_STAT via Host SPI while DMA0+DMA1 finish!
    for _ in range(5):
        cb.wr(D.thr_csr(2, D.T_CTRL), 0x0041)
        cb.wr(D.csr_addr(D.CLC_STAT), 0x0010)
        cb.wr(D.csr_addr(D.HOST_IRQ), 0x0000)

    cb.wait_until(0x000F, 6000, 1)
    cb.stop_streams()
    cb.dump_stats(1)
    cb.rd(0x01D0, 10)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    di = res.dma_int.get(1, {})
    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"FINDING-2 TIMEOUT: di={di} st={st}")
    if res.txlog.get((1, 0)) != pay0:
        errs.append(f"CH0 TX mismatch: got={res.txlog.get((1,0))} exp={pay0}")
    if res.txlog.get((1, 1)) != pay1:
        errs.append(f"CH1 TX mismatch: got={res.txlog.get((1,1))} exp={pay1}")
    if st.get("ch0_irq") != 1 or st.get("ch1_irq") != 1:
        errs.append(f"DMA IRQ count bad: ch0={st.get('ch0_irq')} ch1={st.get('ch1_irq')}")
    if res.rd.get(10) != 0x5A5A:
        errs.append(f"BE WAITEV storm failed: got={res.rd.get(10):#x}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 3,
        "subcat": "3E_finding2_multi_irq_storm",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "exact_collisions": sum(st.get("col", [0] * 9)[:7]),
        "errors": errs,
    }


# =============================================================================
# CATEGORY 4 (60 scenarios): Full-Chip 4-Thread VLIW + 2x DPLL + TCAM + Pin-CLC +
#                            Dual-CRC + Dual-DMA + Byte Engine + LA + Host SPI
# =============================================================================
CRC_PROFILES = [
    ("CRC8_07", 8, 0x07, 0x00, 0),
    ("CRC8_31_FF", 8, 0x31, 0xFF, 0),
    ("CRC16_CCITT", 16, 0x1021, 0xFFFF, 0),
    ("CRC16_MODBUS", 16, 0xA001, 0xFFFF, 1),
    ("CRC32_IEEE", 32, 0xEDB88320, 0xFFFFFFFF, 1),
]


def run_cat4_scenario(idx: int) -> Dict[str, Any]:
    seed = 40000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    case_id = f"cat4_{idx:03d}_s{seed}"

    # Parameters
    n_bytes = rng.randint(6, 14)
    # NRZ bit period for T0 -> DPLL0 -> T1: exact multiple of 4-slot wheel [0,1,2,3]
    # On 4-slot wheel, dly=3 -> 4 slots = 16 clks/bit (step=4096); dly=5 -> 6 slots = 24 clks/bit (step=2731);
    # dly=7 -> 8 slots = 32 clks/bit (step=2048).
    nrz_dly, bit_clks, dpll0_step = rng.choice([(3, 16, 4096), (5, 24, 2731), (7, 32, 2048)])
    lsb_first = rng.randint(0, 1)
    crc_name, crc_w, crc_poly, crc_init, crc_refl = CRC_PROFILES[idx % len(CRC_PROFILES)]

    # Manchester stream for External Streamer 0 -> uio[3] -> DPLL1 -> T2
    manch_nbytes = rng.randint(4, 9)
    manch_nom_half = rng.choice([12, 16, 20])  # half-bit period in clocks (full bit = 24, 32, 40 clks)
    manch_full = manch_nom_half * 2
    dpll1_step = round(65536 / manch_full)
    # Inject real frequency drift (-1.5% .. +1.5%) in fixed-point x16!
    drift_pct = rng.uniform(-0.015, 0.015)
    manch_half_per16 = round(manch_nom_half * 16 * (1.0 + drift_pct))

    # TX NRZ payload bytes (first byte has guaranteed transitions 0x55/0xA5, rest random)
    tx_bytes = [rng.choice([0x55, 0xAA, 0xA5, 0x5A])] + [rng.randint(0, 0xFF) for _ in range(n_bytes - 1)]
    tx_bits: List[int] = []
    for b in tx_bytes:
        if lsb_first:
            for bi in range(8):
                tx_bits.append((b >> bi) & 1)
        else:
            for bi in range(7, -1, -1):
                tx_bits.append((b >> bi) & 1)
    gold_crc = crc_golden(tx_bits, crc_w, crc_poly, crc_init, crc_refl)

    # Manchester payload: 1-byte preamble 0x55 (MSB-first: 0,1,0,1,0,1,0,1 -> starts with bit 0 = 1->0 so idle 0->1 is rising edge!)
    manch_pre = 0x55
    manch_pay = [rng.randint(0, 0xFF) for _ in range(manch_nbytes)]
    manch_all = [manch_pre] + manch_pay
    manch_bits: List[int] = []
    for b in manch_all:
        for bi in range(7, -1, -1):
            manch_bits.append((b >> bi) & 1)

    # Byte Engine concurrent checksum in SRAM #3
    be_origin = 0x000
    be_in_addr = 0x060
    be_out_addr = 0x070
    be_res_addr = 0x080
    be_cnt = rng.randint(8, 14)
    be_prog = build_random_be_checksum_prog(
        rng, be_origin, be_in_addr, be_out_addr, be_res_addr, be_cnt, use_waitev=False
    )
    be_in_words = [rng.randint(1, 0xFFFE) for _ in range(be_cnt)]
    be_mem_init = {be_origin + i: w for i, w in enumerate(be_prog)}
    for i, w in enumerate(be_in_words):
        be_mem_init[be_in_addr + i] = w
    be_mem_gold, _ = be_sim_golden(be_mem_init)
    gold_be_res = be_mem_gold[be_res_addr]

    tx_sram_base = 0x0A0
    rx_sram_base = 0x100

    # Thread 0: TX NRZ on lane0 (uio[0], idle=1), start bit=0, then n_bytes * 8 data bits + CRC_TX, stop=1
    # Note: rpt(1, 7) occupies 1 slot, so start bit & bit-7 jnz_y use dly = nrz_dly - 1 => exact (nrz_dly + 1) slots/bit!
    p_t0 = V02Asm()
    p_t0.insn(tx="C1", oe="L0_DRV", crc="INIT", dly=2)  # idle high + init CRC0
    p_t0.set_y(n_bytes - 1)
    p_t0.insn(flow="FLOW_PULL_WAIT")  # pre-pull byte 0 while still idle=1
    p_t0.insn(tx="C0", dly=nrz_dly - 1)   # 1-bit falling-edge START bit (0) + 1-slot rpt = exact bit_clks!
    p_t0.label("bloop")
    p_t0.rpt(body_len=1, count=7)
    p_t0.insn(tx="TSR", crc="TX", dly=nrz_dly)
    # 8th bit of byte: autopull loads next byte seamlessly (dly=nrz_dly-1 + 1-slot rpt = exact bit_clks!)
    p_t0.jnz_y("bloop", tx="TSR", crc="TX", dly=nrz_dly - 1)
    p_t0.insn(tx="C1", dly=nrz_dly)
    p_t0.halt()

    # Thread 1: RX from DPLL0 (LANE_DPLL0_BIT=24 on lane0) + CRC1 RX tap + 8-bit autopush -> DMA CH1
    p_t1 = V02Asm()
    p_t1.insn(crc="INIT")
    p_t1.wait_dpll(unit=0)  # discard start bit (0)
    p_t1.set_y(n_bytes * 8 - 1)
    p_t1.label("rloop")
    p_t1.wait_dpll(unit=0, rx="SAMP_L0", crc="RX")
    p_t1.jnz_y("rloop")
    p_t1.halt()

    # Thread 2: RX from DPLL1 (Manchester on uio[3], LANE_DPLL1_BIT=28 on lane0) + Open-Drain toggling on lane1 (uio[2])!
    # Lane1 has OD mask bit 1 set in T2_LANECFG, so even SS_L1_TOG / SS_L1_1 / SS_L1_0 MUST obey !(oe & out) in HW!
    p_t2 = V02Asm()
    p_t2.set_y(len(manch_bits) - 1)
    p_t2.label("mloop")
    p_t2.wait_dpll(unit=1, rx="SAMP_L0", ss="L1_TOG")
    p_t2.jnz_y("mloop", ss="L1_1")  # tries to drive 1 on OD lane -> HW must release OE=0, out=0!
    p_t2.halt(ss="L1_HIZ")

    # Thread 3: Runs FLOW_RPT + FLOW_WAIT_60 until TCAM Rule 0 traps it to PC=16 -> FLOW_EVT + FLOW_IRQ + HALT!
    p_t3_main = V02Asm(origin=0)
    p_t3_main.label("spin")
    p_t3_main.rpt(body_len=1, count=4)
    p_t3_main.wait60(8)
    p_t3_main.jmp("spin")

    p_t3_trap = V02Asm(origin=16)
    p_t3_trap.evt()
    p_t3_trap.irq(host_irq=0)
    p_t3_trap.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.set_od_mask(1 << 2)  # Enforce HW open-drain safety !(uio_oe[2] & uio_out[2]) EVERY cycle!
    cb.set_mon(tx_mask=0, rx_mask=(1 << 2))  # Capture T2 Manchester RX bytes!

    # Load BE program & inputs, TX payload
    cb.wrb(be_origin, be_prog)
    cb.wrb(be_in_addr, be_in_words)
    cb.wrb(tx_sram_base, tx_bytes)

    # Load all 4 VLIW threads
    cb.load_vliw(0, p_t0)
    cb.load_vliw(1, p_t1)
    cb.load_vliw(2, p_t2)
    cb.load_vliw(3, p_t3_main, origin=0)
    cb.load_vliw(3, p_t3_trap, origin=16)

    # Thread CSRs
    t0_shift = 7 | (lsb_first << 8) | (1 << 9)  # 8b TX, autopull=1
    t1_shift = (7 << 4) | (lsb_first << 8) | (1 << 10)  # 8b RX, autopush=1
    t2_shift = (7 << 4) | (1 << 10)  # 8b RX MSB-first, autopush=1
    # T0: lane0 init out=1, oe=1 -> lanecfg = (1<<8)|(1<<4) = 0x0110
    cb.wrb(D.thr_csr(0, D.T_PC_CFG), [0, 0, t0_shift, 0x0110, 0, 0])
    # T1: lane0 input = LANE_DPLL0_BIT (24)
    cb.wrb(D.thr_csr(1, D.T_PC_CFG), [0, 0, t1_shift, 0x0000, D.LANE_DPLL0_BIT, 0])
    # T2: lane0 input = LANE_DPLL1_BIT (28), lane1 OD mask = bit 1 (0x0002), init out=1 oe=0
    cb.wrb(D.thr_csr(2, D.T_PC_CFG), [0, 0, t2_shift, 0x0022, D.LANE_DPLL1_BIT, 0])
    # T3: start_pc=0, trap_pc=16 (bits [14:8])
    cb.wrb(D.thr_csr(3, D.T_PC_CFG), [(16 << 8) | 0, 0, 0x0077, 0x0000, 0, 0])

    # Pin crossbar: uio[0]=(T0,L0), uio[2]=(T2,L1 OD)
    cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    cb.wr(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 2, 1))
    cb.set_wheel([0, 1, 2, 3])

    # Configure CRC0 (TX tap on T0) & CRC1 (RX tap on T1)
    crc0_cfg = ((crc_w - 1) & 0x1F) | (crc_refl << 5) | (1 << 6) | (0 << 7) | (0 << 9)
    crc1_cfg = ((crc_w - 1) & 0x1F) | (crc_refl << 5) | (1 << 6) | (1 << 7) | (1 << 9)
    cb.wrb(D.csr_addr(D.CRC0_BASE), [crc0_cfg, crc_poly & 0xFFFF, (crc_poly >> 16) & 0xFFFF, crc_init & 0xFFFF, (crc_init >> 16) & 0xFFFF])
    cb.wrb(D.csr_addr(D.CRC1_BASE), [crc1_cfg, crc_poly & 0xFFFF, (crc_poly >> 16) & 0xFFFF, crc_init & 0xFFFF, (crc_init >> 16) & 0xFFFF])

    # Configure DPLL0 (NRZ on uio[0], DPLL_START_FALL, kp_shift=1, ki_en=0)
    cb.wr(D.dpll_csr(0, 1), dpll0_step)
    cb.wr(D.dpll_csr(0, 2), (0 << 12) | (4 << 8) | (1 << 4) | 0)  # pin_p = uio[0]
    cb.wr(D.dpll_csr(0, 0), pack_dpll_ctrl(en=1, manchester=0, diff_en=0, start_mode=D.DPLL_START_FALL, kp_shift=1, ki_en=0, reset_st=1))

    # Drive idle external pin levels (uio[3]=0 for Manchester idle, uio[4]=0 for CLC0/TCAM idle) BEFORE enabling DPLL1/CLC0/TCAM!
    cb.set_ext(oe=(1 << 4) | (1 << 3), val=0, low=(1 << 2) if (idx % 3 == 0) else 0)
    cb.wait(6)

    # Configure DPLL1 (Manchester on uio[3], DPLL_START_ANY, kp_shift=1, ki_en=1, ki_shift=1)
    cb.wr(D.dpll_csr(1, 1), dpll1_step)
    cb.wr(D.dpll_csr(1, 2), (0 << 12) | (4 << 8) | (1 << 4) | 3)  # pin_p = uio[3]
    cb.wr(D.dpll_csr(1, 0), pack_dpll_ctrl(en=1, manchester=1, diff_en=0, start_mode=D.DPLL_START_ANY, kp_shift=1, ki_en=1, ki_shift=1, reset_st=1))

    # Configure Pin-CLC0 watching uio[4] (sustain 2) & TCAM Rule 0 watching clc_out[0] (key bit 14)
    # TCAM key = {clc_out_r[1:0], tcam_state[1:0], prev_uio[5:0], uio_s2[5:0]} -> clc_out[0] is bit 14!
    lut_buf = D.make_lut4(lambda a, b, c, d: a)
    cb.wrb(D.clc_csr(0, 0), [lut_buf, 4, (2 << 1) | 1])
    # Rule 0: match clc_out[0]==1 && tcam_state==0 -> override uio[5]=0 (hold=1), state->1, trap T3, cap_ts=1!
    tcam_val = (1 << 14)
    tcam_mask = (1 << 14) | (3 << 12)
    tcam_act = D.pack_tcam_act(pin=5, drv_en=1, out_val=0, oe_val=1, hold=1, next_state=1, upd_state=1, trap_en=1, trap_tid=3, cap_ts=1, en=1)
    cb.wrb(D.tcam_csr(0, 0), [tcam_val, tcam_mask, tcam_act])
    cb.wr(D.csr_addr(D.TCAM_CTRL), 1)

    # Configure Ext2 Crossbar: T3 -> T0 doorbell (wake mode, sets doorbell_pend[0])
    cb.wr(D.csr_addr(D.EXT2_XBAR_ROUTE), (1 << 3) << 0)

    # Configure RLE Logic Analyzer (immediate capture on uio[7:0], 8ch mode)
    cb.wr(D.csr_addr(D.LA_CTRL), 0x0001)  # arm!

    # Configure Dual-DMA (CH0: TX SRAM #3 -> T0; CH1: RX T1 -> SRAM #3)
    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [tx_sram_base, n_bytes])
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [rx_sram_base, n_bytes])
    cb.clr_stats()

    # LAUNCH EVERYTHING SIMULTANEOUSLY!
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=1, sram_sel=0))
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0))
    cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | 0x000F)  # Start BE + ALL 4 VLIW THREADS!
    cb.arm_stream(0, pin=3, manch=1, idle=0, per16=manch_half_per16, bits=manch_bits, delay=10)
    cb.arm_pulse(0, pin=4, start_off=rng.randint(80, 300), width=8, val=1, period=1000, count=1)

    # Concurrent Host SPI live reads while everything is firing!
    for r_i in range(4):
        cb.wait(rng.randint(30, 80))
        cb.rd(D.csr_addr(D.G_CTRL), 200 + r_i)
        cb.rd(D.dpll_csr(0, 4), 210 + r_i)
        cb.rd(D.dpll_csr(1, 4), 220 + r_i)
        cb.rd(D.csr_addr(D.LA_STAT), 230 + r_i)

    # Wait for CH0 done, CH1 done, BE halted, ALL 4 VLIW threads halted!
    cb.wait_until(0x000F, 12000, 1)
    cb.wr(D.csr_addr(D.LA_CTRL), 0x0002)  # stop LA
    cb.stop_streams()
    cb.dump_stats(1)

    # Read back all verification CSRs & buffers
    cb.dump_sram3(rx_sram_base, n_bytes, 20)
    cb.rd(be_res_addr, 30)
    cb.rd(D.csr_addr(D.CRC0_BASE + 5), 31)
    cb.rd(D.csr_addr(D.CRC0_BASE + 6), 32)
    cb.rd(D.csr_addr(D.CRC1_BASE + 5), 33)
    cb.rd(D.csr_addr(D.CRC1_BASE + 6), 34)
    cb.rd(D.csr_addr(D.TCAM_STAT), 35)
    cb.rd(D.csr_addr(D.CLC_STAT), 36)
    cb.rd(D.csr_addr(D.EXT2_XBAR_STAT), 37)
    cb.rd(D.thr_csr(3, D.T_CTRL), 38)
    cb.rd(D.dpll_csr(0, 4), 39)
    cb.rd(D.dpll_csr(1, 4), 40)
    cb.rd(D.csr_addr(D.LA_STAT), 41)
    cb.rd(D.csr_addr(D.LA_CYC_LO), 42)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    di = res.dma_int.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.od != 0:
        errs.append(f"OD_VIOLATION count={res.od}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT di={di} st={st}")

    got_nrz = res.sram3.get(20, [])
    if got_nrz != tx_bytes:
        errs.append(f"T0->DPLL0->T1->DMA1 mismatch: got={[hex(x) for x in got_nrz]} exp={[hex(x) for x in tx_bytes]}")

    crc_mask = (1 << crc_w) - 1
    got_crc0 = (res.rd.get(31, 0) | (res.rd.get(32, 0) << 16)) & crc_mask
    got_crc1 = (res.rd.get(33, 0) | (res.rd.get(34, 0) << 16)) & crc_mask
    if got_crc0 != gold_crc or got_crc1 != gold_crc:
        errs.append(f"{crc_name} mismatch: crc0={got_crc0:#x} crc1={got_crc1:#x} gold={gold_crc:#x}")

    got_manch = res.rxlog.get((1, 2), [])
    if got_manch != manch_all:
        errs.append(f"DPLL1->T2 Manchester mismatch (drift={drift_pct*100:+.2f}%): got={[hex(x) for x in got_manch]} exp={[hex(x) for x in manch_all]}")

    if res.rd.get(30) != gold_be_res:
        errs.append(f"BE checksum mismatch: got={res.rd.get(30):#x} exp={gold_be_res:#x}")
    if (res.rd.get(35, 0) & 1) != 1:
        errs.append(f"TCAM Rule 0 did not fire: TCAM_STAT={res.rd.get(35,0):#06x}")
    if ((res.rd.get(36, 0) >> 4) & 1) != 1:
        errs.append(f"Pin-CLC0 did not latch: CLC_STAT={res.rd.get(36,0):#06x}")
    if (res.rd.get(37, 0) & 1) != 1:
        errs.append(f"Ext2 XBAR doorbell[0] not set by T3 trap: XBAR_STAT={res.rd.get(37,0):#06x}")
    if ((res.rd.get(38, 0) >> 7) & 1) != 1:
        errs.append(f"T3 trap bit not set: T3_CTRL={res.rd.get(38,0):#06x}")
    if ((res.rd.get(40, 0) >> 1) & 1) != 1:
        errs.append(f"DPLL1 did not achieve lock! dpll1_stat={res.rd.get(40,0):#06x}")
    if (res.rd.get(41, 0) & 0x3FF) == 0:
        errs.append(f"LA captured 0 words! LA_STAT={res.rd.get(41,0):#06x}")
    if st.get("ch0_irq") != 1 or st.get("ch1_irq") != 1:
        errs.append(f"DMA IRQ bad: ch0={st.get('ch0_irq')} ch1={st.get('ch1_irq')}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 4,
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {
            "n_bytes": n_bytes,
            "bit_clks": bit_clks,
            "lsb_first": lsb_first,
            "crc": crc_name,
            "manch_nbytes": manch_nbytes,
            "drift_pct": round(drift_pct * 100, 3),
        },
        "errors": errs,
    }


# =============================================================================
# CATEGORY 5 (40 scenarios): Randomized Mid-Run Reset (Hard & Soft) & Clean Recovery
# =============================================================================
def run_cat5_scenario(idx: int) -> Dict[str, Any]:
    seed = 50000 + SEED_OFFSET + idx
    rng = random.Random(seed)
    case_id = f"cat5_{idx:03d}_s{seed}"

    hard_reset = (idx < 20)
    t_abort = rng.randint(35, 180)
    do_spi_abort = rng.random() < 0.5

    # Phase 1: Dirty multi-subsystem active state (infinite BE loop, mid-burst Dual-DMA, active DPLL0/1, VLIW RPT)
    be_inf, _ = byteasm.assemble(
        """
        spin:
            addi r1, r1, 1
            li   r2, 0x01e8
            st   r1, [r2+0]
            ld   r3, [r2+0]
            xor  r1, r3
            b    spin
        """,
        origin=0,
    )
    p1_rpt = V02Asm()
    p1_rpt.label("lp")
    p1_rpt.rpt(body_len=2, count=50)
    p1_rpt.insn(tx="TOG", oe="L0_DRV", dly=1)
    p1_rpt.wait60(5)
    p1_rpt.jmp("lp")

    p1_dpll = V02Asm()
    p1_dpll.label("dl")
    p1_dpll.wait_dpll(unit=0, rx="SAMP_L0")
    p1_dpll.jmp("dl")

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)

    # Load dirty Phase-1 state
    cb.wrb(0x0000, be_inf)
    cb.wrb(0x0100, [0xDD00 | i for i in range(32)])
    cb.load_vliw(0, p1_rpt)
    cb.load_vliw(1, p1_dpll)
    cb.wrb(D.thr_csr(0, D.T_PC_CFG), [0, 0, 0x00FF, 0x0100, 0, 0])
    cb.wrb(D.thr_csr(1, D.T_PC_CFG), [0, 0, (7 << 4) | (1 << 10), 0, D.LANE_DPLL0_BIT, 0])
    cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    cb.set_wheel([0, 1, 2, 3])

    # Arm DPLL0 on uio[3] with dirty active stream + TCAM hold override on uio[5]
    cb.wr(D.dpll_csr(0, 1), 2048)
    cb.wr(D.dpll_csr(0, 2), (0 << 12) | (4 << 8) | (1 << 4) | 3)
    cb.wr(D.dpll_csr(0, 0), pack_dpll_ctrl(en=1, manchester=0, start_mode=D.DPLL_START_ANY, kp_shift=1, ki_en=1, reset_st=1))
    cb.arm_stream(0, pin=3, manch=0, idle=1, per16=32 * 16, bits=[0, 1, 0, 1, 1, 0, 1, 0] * 4, delay=5)

    cb.wrb(D.tcam_csr(0, 0), [0, 0, D.pack_tcam_act(pin=5, drv_en=1, out_val=1, oe_val=1, hold=1, en=1)])
    cb.wr(D.csr_addr(D.TCAM_CTRL), 1)

    # Start Dual-DMA mid-burst + BE fetch-ahead + VLIW RPT!
    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [0x0100, 32])
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [0x0140, 32])
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=0, sram_sel=0))
    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=1, sram_sel=0))
    cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | 0x0003)

    # Let everything get deeply dirty mid-flight!
    cb.wait(t_abort)
    if do_spi_abort:
        cb.spi_wr_abort(D.csr_addr(D.EXT2_DMA_CTRL), 0xFFFF, rng.randint(7, 35))

    # Phase 2: Interrupt (Hard rst_n OR Soft Hot-Reconfig — SRAMs NEVER wiped!)
    cb.stop_streams()
    if hard_reset:
        cb.reset(rng.randint(3, 12), 6)
    else:
        # Soft hot-reconfig with ZERO rst_n!
        cb.wr(D.csr_addr(D.G_CTRL), 0x06F0)  # stop all 4 threads, stop BE (bit9), reset BE (bit10)
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_ABORT)
        cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), DMA_ABORT)
        # Flush any queued TX FIFO on T0 via HOLD + UNDO
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_HOLD)
        cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), DMA_UNDO)
        cb.wr(D.dpll_csr(0, 0), pack_dpll_ctrl(en=0, reset_st=1))
        cb.wr(D.dpll_csr(1, 0), pack_dpll_ctrl(en=0, reset_st=1))
        cb.wr(D.csr_addr(D.TCAM_CTRL), (1 << 5) | (1 << 4))  # disarm + clear overrides + clear stat
        cb.wr(D.csr_addr(D.CLC_STAT), 0x00F0)
        cb.wr(D.csr_addr(D.HOST_IRQ), 0)
        cb.wr(D.csr_addr(D.PINSEL_BASE + 0), 0)
        cb.wait(6)

    # Phase 3: Brand-new clean follow-up workload on completely different threads/buffers/BE/DPLL!
    tids = [0, 1, 2, 3]
    rng.shuffle(tids)
    tx_tid, rx_tid = tids[0], tids[1]
    n_words = rng.randint(6, 20)
    tx_wrap = rng.randint(0, 1)
    rx_wrap = rng.randint(0, 1)
    tx_base = rng.randint(0x0A0, 0x100)
    rx_base = rng.randint(0x160, 0x1C0)
    payload = [0x3000 | ((idx & 0x3F) << 5) | i for i in range(n_words)]

    be_origin = 0x000
    be_in_addr = 0x050
    be_out_addr = 0x060
    be_res_addr = 0x070
    be_cnt = rng.randint(6, 12)
    be_prog = build_random_be_checksum_prog(
        rng, be_origin, be_in_addr, be_out_addr, be_res_addr, be_cnt, use_waitev=True, waitev_mask=0x40
    )
    be_in_words = [rng.randint(1, 0xFFFE) for _ in range(be_cnt)]
    be_mem_init = {be_origin + i: w for i, w in enumerate(be_prog)}
    for i, w in enumerate(be_in_words):
        be_mem_init[be_in_addr + i] = w
    be_mem_gold, _ = be_sim_golden(be_mem_init)
    gold_be_res = be_mem_gold[be_res_addr]

    p_tx = build_clocked_tx_vliw(n_words, dly=3)
    p_rx = build_clocked_rx_vliw(n_words)

    cb.wrb(be_origin, be_prog)
    cb.wrb(be_in_addr, be_in_words)
    cb.wrb(tx_base, payload)
    cb.wrb(rx_base, [0xAAAA] * n_words)

    cb.load_vliw(tx_tid, p_tx)
    cb.load_vliw(rx_tid, p_rx)
    cb.wrb(D.thr_csr(tx_tid, D.T_PC_CFG), [0, 0, 0x000F, 0x0300, 0, 0])
    cb.wrb(D.thr_csr(rx_tid, D.T_PC_CFG), [0, 0, (15 << 4) | (1 << 10), 0, (1 << 8) | 0, 0])
    cb.wr(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, tx_tid, 0))
    cb.wr(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, tx_tid, 1))
    cb.set_wheel([tx_tid, rx_tid])

    # Also run a clean DPLL0 NRZ receive on a 3rd thread to prove zero stale DPLL residue!
    dpll_tid = tids[2]
    dpll_bytes = [rng.randint(0, 0xFF) for _ in range(4)]
    dpll_bits = [0]  # falling start bit
    for b in dpll_bytes:
        for bi in range(7, -1, -1):
            dpll_bits.append((b >> bi) & 1)
    p_d2 = V02Asm()
    p_d2.wait_dpll(unit=0)
    p_d2.set_y(31)
    p_d2.label("dlp")
    p_d2.wait_dpll(unit=0, rx="SAMP_L0")
    p_d2.jnz_y("dlp")
    p_d2.halt()
    cb.load_vliw(dpll_tid, p_d2)
    cb.wrb(D.thr_csr(dpll_tid, D.T_PC_CFG), [0, 0, (7 << 4) | (1 << 10), 0, D.LANE_DPLL0_BIT, 0])
    cb.set_wheel([tx_tid, rx_tid, dpll_tid])
    cb.set_mon(tx_mask=0, rx_mask=(1 << dpll_tid))

    cb.wr(D.dpll_csr(0, 1), 2048)
    cb.wr(D.dpll_csr(0, 2), (0 << 12) | (4 << 8) | (1 << 4) | 3)
    cb.wr(D.dpll_csr(0, 0), pack_dpll_ctrl(en=1, manchester=0, start_mode=D.DPLL_START_FALL, kp_shift=1, ki_en=0, reset_st=1))
    cb.set_ext(oe=(1 << 3), val=(1 << 3), low=0)  # idle high before falling start bit
    cb.wait(6)

    cb.wrb(D.csr_addr(D.EXT2_DMA_BASE), [tx_base, n_words])
    cb.wrb(D.csr_addr(D.EXT2_DMA1_BASE), [rx_base, n_words])
    cb.clr_stats()

    cb.wr(D.csr_addr(D.EXT2_DMA1_CTRL), pack_dma_ctrl(start=1, direction=1, tid=rx_tid, sram_sel=0, wrap=rx_wrap))
    cb.wr(D.csr_addr(D.EXT2_DMA_CTRL), pack_dma_ctrl(start=1, direction=0, tid=tx_tid, sram_sel=0, wrap=tx_wrap))
    cb.wr(D.csr_addr(D.G_CTRL), (1 << 8) | (1 << tx_tid) | (1 << rx_tid) | (1 << dpll_tid))
    cb.arm_stream(0, pin=3, manch=0, idle=1, per16=32 * 16, bits=dpll_bits, delay=10)

    cb.wait_until(0x000F, 15000, 1)
    cb.stop_streams()
    cb.dump_stats(1)
    cb.dump_sram3(rx_base, n_words, 20)
    cb.rd(be_res_addr, 30)

    res = run_sim(cb.finish(), case_id)
    errs = list(res.raw_errors)
    st = res.stats.get(1, {})
    di = res.dma_int.get(1, {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.od != 0:
        errs.append(f"od={res.od}")
    if res.wait_res.get(1, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT recovery ({'hard' if hard_reset else 'soft'}): di={di}")
    if res.sram3.get(20) != payload:
        errs.append(f"Recovery RX SRAM mismatch: got={res.sram3.get(20)} exp={payload}")
    if res.rd.get(30) != gold_be_res:
        errs.append(f"Recovery BE res mismatch: got={res.rd.get(30):#x} exp={gold_be_res:#x}")
    if res.rxlog.get((1, dpll_tid)) != dpll_bytes:
        errs.append(f"Recovery DPLL0 mismatch: got={res.rxlog.get((1, dpll_tid))} exp={dpll_bytes}")
    if st.get("ch0_irq") != 1 or st.get("ch1_irq") != 1 or st.get("be_halt") != 1:
        errs.append(f"Recovery IRQ/halt bad: ch0={st.get('ch0_irq')} ch1={st.get('ch1_irq')} be_halt={st.get('be_halt')}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    return {
        "case_id": case_id,
        "category": 5,
        "subcat": "5A_hard_rst_n" if hard_reset else "5B_soft_hot_reconfig",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {"hard_reset": hard_reset, "t_abort": t_abort, "do_spi_abort": do_spi_abort, "n_words": n_words},
        "errors": errs,
    }


def run_cat6_scenario(idx: int) -> Dict[str, Any]:
    """Cat 6 (80 cases): Mid-Burst dma_base Overwrite + Back-to-Back Queuing Matrix.

    Exhaustively covers all 8 rows of:
      wrap in {0, 1} x hold_cmd in {TXN_HOLD, START|TXN_RESUME|TXN_HOLD} x base_modified in {0, 1}
    (10 cases per row = 80 cases), including:
      - wrap=0 top-of-SRAM 0x1FF (base_A + len_A == 512) with mid-burst dma_base overwrite
        (both done-before-HOLD len<=4 and active mid-burst len=5..10 with skid + TX FIFO)
      - wrap=0 mid-SRAM bursts with active pipe/TX FIFO and mid-burst dma_base overwrite
      - wrap=1 wrap-around across 0x1FF->0x000 with mid-burst dma_base overwrite
      - Full back-to-back queuing verification: when base_modified==1, after Transfer A rolls
        back via UNDO+RESUME and completes bit-exact, immediately issue fresh START (without
        rewriting DMA_BASE/DMA_LEN) and verify Transfer B streams from pre-programmed (base_B, len_B)!
    """
    seed = 60000 + idx
    rng = random.Random(seed)
    case_id = f"cat6_{idx:02d}"

    # Deterministic coverage of all 8 matrix rows (10 cases per row)
    row = idx % 8
    rep = idx // 8  # 0..9 within each row
    wrap = (row >> 2) & 1
    use_srh = (row >> 1) & 1       # 0=standalone TXN_HOLD, 1=START|TXN_RESUME|TXN_HOLD
    base_modified = row & 1        # 0=base unchanged, 1=mid-burst dma_base/dma_len pre-programmed!

    ch = rng.randint(0, 1)
    tid = rng.randint(0, 3)
    ctrl_off, base_off, _, _, _ = _dma_csrs(ch)

    # Half of wrap=0 rows explicitly hit exact top-of-SRAM 0x1FF boundary (addr_sat==1)!
    is_top_sram = (wrap == 0) and (rep < 5)
    if is_top_sram:
        # Cover done-before-HOLD (2..4) AND active mid-burst (5..10) at exact 512 boundary!
        n_a = [2, 3, 4, 6, 8][rep]
        base_a = 512 - n_a
    elif wrap == 1 and rep < 5:
        n_a = rng.randint(5, 12)
        base_a = 512 - rng.randint(1, min(n_a - 1, 5))
    else:
        n_a = rng.randint(5, 14)
        base_a = rng.randint(0x020, 0x160)

    # Pre-pop 0..min(3, n_a-2) words before HOLD (keep >=1 word queued in TX FIFO at HOLD!)
    if is_top_sram and n_a <= 4:
        pre_pop = rng.randint(0, n_a - 1)
    elif use_srh and rep % 2 == 0:
        # Ensure channel is actively busy (len>=6, pre_pop=0..1 -> 4 in TXF + 1 in skid, rem>=1)
        n_a = max(n_a, 6)
        if is_top_sram:
            base_a = 512 - n_a
        pre_pop = rng.randint(0, min(1, n_a - 5))
    else:
        pre_pop = rng.randint(0, min(3, max(0, n_a - 2)))

    # Non-overlapping Transfer B region for back-to-back queuing when base_modified==1
    n_b = rng.randint(3, 8)
    used_a = {(base_a + i) & 0x1FF for i in range(n_a)}
    if not wrap and base_a > 0:
        used_a.add(base_a - 1)
    base_b = 0x010
    for cand in range(0x010, 0x1E0, 0x10):
        cand_set = {(cand + i) & 0x1FF for i in range(n_b)}
        if not (cand_set & used_a):
            base_b = cand
            break

    payload_a = [0x6000 | ((idx & 0x3F) << 5) | i for i in range(n_a)]
    payload_b = [0xB000 | ((idx & 0x3F) << 5) | i for i in range(n_b)]

    # VLIW programs for thread `tid` (slot 0: pre_pop, slot 16: rem_a, slot 32: n_b)
    p_pre = V02Asm(origin=0)
    if pre_pop > 0:
        p_pre.set_y(pre_pop - 1)
        p_pre.label("plp")
        p_pre.insn(flow="FLOW_PULL_WAIT")
        p_pre.jnz_y("plp")
    p_pre.halt()

    rem_a = n_a - pre_pop
    p_rest_a = V02Asm(origin=16)
    p_rest_a.set_y(rem_a - 1)
    p_rest_a.label("rlp")
    p_rest_a.insn(flow="FLOW_PULL_WAIT")
    p_rest_a.jnz_y("rlp")
    p_rest_a.halt()

    p_b = V02Asm(origin=32)
    p_b.set_y(n_b - 1)
    p_b.label("blp")
    p_b.insn(flow="FLOW_PULL_WAIT")
    p_b.jnz_y("blp")
    p_b.halt()

    cb = CmdBuilder()
    cb.reset(8, 6)
    cb.spi_half(2, 4)
    cb.set_mon(tx_mask=(1 << tid), rx_mask=0)

    if not wrap and base_a > 0:
        cb.wr(base_a - 1, 0xDEAD)
    for i, w in enumerate(payload_a):
        cb.wr((base_a + i) & 0x1FF, w)
    if base_modified:
        for i, w in enumerate(payload_b):
            cb.wr((base_b + i) & 0x1FF, w)

    cb.load_vliw(tid, p_pre, origin=0)
    cb.load_vliw(tid, p_rest_a, origin=16)
    cb.load_vliw(tid, p_b, origin=32)
    cb.wrb(D.thr_csr(tid, D.T_PC_CFG), [0, 0, 0x00FF, 0, 0, 0])
    cb.set_wheel([tid])

    cb.wrb(D.csr_addr(base_off), [base_a, n_a])
    cb.clr_stats()
    cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=0, wrap=wrap))
    if pre_pop > 0:
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait_until(1 << (4 + tid), 500, 1)
    cb.wait(28)  # let DMA fill TX FIFO (+ skid when rem > 0; or reach 0x1FF addr_sat=1!)

    # Legal mid-burst pre-programming of DMA_BASE (+ DMA_LEN) for next transfer B!
    if base_modified:
        cb.wrb(D.csr_addr(base_off), [base_b, n_b])

    # Snapshot checkpoint via standalone TXN_HOLD or START|TXN_RESUME|TXN_HOLD!
    hold_cmd = (DMA_START | DMA_RESUME | DMA_HOLD) if use_srh else DMA_HOLD
    cb.wr(D.csr_addr(ctrl_off), hold_cmd)
    cb.dump_stats(1)

    # Roll back via TXN_UNDO + RESUME (1-write or 2-write) -> MUST recover Transfer A from true cursor!
    if rng.random() < 0.5:
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO | DMA_RESUME)
    else:
        cb.wr(D.csr_addr(ctrl_off), DMA_UNDO)
        cb.wait(rng.randint(2, 10))
        cb.wr(D.csr_addr(ctrl_off), DMA_START | DMA_RESUME)
    cb.wait(24)

    # Drain remaining rem_a words of Transfer A!
    cb.wr(D.thr_csr(tid, D.T_PC_CFG), 16)
    cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
    cb.wait_until((1 << ch) | (1 << (4 + tid)), 3000, 2)
    cb.dump_stats(2)

    # Back-to-back queuing: immediately launch Transfer B with fresh START (reusing pre-programmed base_b, n_b)!
    if base_modified:
        cb.wr(D.csr_addr(ctrl_off), pack_dma_ctrl(start=1, direction=0, tid=tid, sram_sel=0, wrap=0))
        cb.wr(D.thr_csr(tid, D.T_PC_CFG), 32)
        cb.wr(D.csr_addr(D.G_CTRL), 1 << tid)
        cb.wait_until((1 << ch) | (1 << (4 + tid)), 3000, 3)
        cb.dump_stats(3)

    res = run_sim(cb.finish(), case_id)
    errs: List[str] = list(res.raw_errors)
    got_a = res.txlog.get((2, tid), [])
    di2 = res.dma_int.get(2, {})
    ch_d2 = di2.get("ch0" if ch == 0 else "ch1", {})

    if res.xz != 0:
        errs.append(f"xz={res.xz}")
    if res.wait_res.get(2, (0, 1))[1] != 0:
        errs.append(f"TIMEOUT Transfer A: got {len(got_a)}/{n_a} ch={ch_d2}")
    if got_a != payload_a:
        errs.append(
            f"Transfer A corruption (row={row} wrap={wrap} srh={use_srh} mod={base_modified} "
            f"top={is_top_sram} base_a={base_a:#x} base_b={base_b:#x} n_a={n_a} pre_pop={pre_pop}): "
            f"got={[hex(x) for x in got_a]} exp={[hex(x) for x in payload_a]}"
        )
    if ch_d2.get("wdone") != n_a or ch_d2.get("done") != 1 or ch_d2.get("busy") != 0:
        errs.append(f"Transfer A bad end state: {ch_d2} exp_wdone={n_a}")

    if base_modified:
        got_ab = res.txlog.get((3, tid), [])
        di3 = res.dma_int.get(3, {})
        ch_d3 = di3.get("ch0" if ch == 0 else "ch1", {})
        if res.wait_res.get(3, (0, 1))[1] != 0:
            errs.append(f"TIMEOUT Transfer B: got {len(got_ab) - len(got_a)}/{n_b} ch={ch_d3}")
        if got_ab != payload_a + payload_b:
            errs.append(
                f"Back-to-back Transfer B mismatch (base_b={base_b:#x} n_b={n_b}): "
                f"got_b={[hex(x) for x in got_ab[len(payload_a):]]} exp_b={[hex(x) for x in payload_b]}"
            )
        if ch_d3.get("wdone") != n_b or ch_d3.get("done") != 1 or ch_d3.get("busy") != 0:
            errs.append(f"Transfer B bad end state: {ch_d3} exp_wdone={n_b}")

    if errs:
        (WORK / f"FAIL_{case_id}.cmd").write_text(cb.finish(), encoding="utf-8")
    row_tag = f"w{wrap}_{'srh' if use_srh else 'hold'}_{'mod' if base_modified else 'unch'}"
    return {
        "case_id": case_id,
        "category": 6,
        "subcat": f"6_{row_tag}",
        "seed": seed,
        "passed": len(errs) == 0,
        "cycles": res.total_cyc,
        "xz": res.xz,
        "od": res.od,
        "params": {
            "row": row,
            "wrap": wrap,
            "use_srh": use_srh,
            "base_modified": base_modified,
            "is_top_sram": is_top_sram,
            "ch": ch,
            "tid": tid,
            "base_a": base_a,
            "n_a": n_a,
            "pre_pop": pre_pop,
            "base_b": base_b if base_modified else None,
            "n_b": n_b if base_modified else None,
        },
        "errors": errs,
    }


def _dispatch(task: Tuple[int, int]) -> Dict[str, Any]:
    cat, idx = task
    if cat == 1:
        return run_cat1_scenario(idx)
    elif cat == 2:
        return run_cat2_scenario(idx)
    elif cat == 3:
        return run_cat3_scenario(idx)
    elif cat == 4:
        return run_cat4_scenario(idx)
    elif cat == 5:
        return run_cat5_scenario(idx)
    elif cat == 6:
        return run_cat6_scenario(idx)
    raise ValueError(cat)


def main() -> int:
    t0 = time.time()
    compile_sim(force=("--recompile" in sys.argv))

    tasks: List[Tuple[int, int]] = []
    counts = {1: 80, 2: 80, 3: 40, 4: 60, 5: 40, 6: 80}
    for cat, n in counts.items():
        for i in range(n):
            tasks.append((cat, i))

    print(f"[v0.4-exp hostile] Running {len(tasks)} whole-chip scenarios across 4 workers...")
    results: List[Dict[str, Any]] = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=4) as ex:
        for r in ex.map(_dispatch, tasks):
            results.append(r)

    elapsed = time.time() - t0

    # Aggregate statistics per category
    cat_names = {
        1: "Cat1_DualDMA_BE_HostSPI_SRAM3",
        2: "Cat2_Adversarial_HOLD_KEEP_UNDO_RESUME_Races",
        3: "Cat3_C12_W1C_and_FINDING2_IRQ_Collisions",
        4: "Cat4_FullChip_4Thr_2DPLL_TCAM_CLC_DualCRC_DualDMA_BE_LA",
        5: "Cat5_MidRun_Reset_HotReconfig_Recovery",
        6: "Cat6_MidBurst_DMA_Base_Overwrite_BackToBack",
    }

    summary_cats: Dict[str, Any] = {}
    total_cycles = 0
    total_xz = 0
    total_od = 0
    total_pass = 0
    total_fail = 0
    failures: List[Dict[str, Any]] = []

    for cat in range(1, 7):
        cr = [r for r in results if r["category"] == cat]
        p = sum(1 for r in cr if r["passed"])
        f = len(cr) - p
        cyc = sum(r["cycles"] for r in cr)
        xz = sum(r["xz"] for r in cr)
        od = sum(r["od"] for r in cr)
        total_cycles += cyc
        total_xz += xz
        total_od += od
        total_pass += p
        total_fail += f
        subcats: Dict[str, Dict[str, int]] = {}
        for r in cr:
            sc = r.get("subcat", "all")
            if sc not in subcats:
                subcats[sc] = {"passed": 0, "failed": 0}
            if r["passed"]:
                subcats[sc]["passed"] += 1
            else:
                subcats[sc]["failed"] += 1
                failures.append(r)
        extra: Dict[str, Any] = {}
        if cat == 1:
            extra["total_be_dma_sram3_collisions"] = sum(r.get("col_be_dma_sram3", 0) for r in cr)
            extra["total_host_be_bus_collisions"] = sum(r.get("col_host_be", 0) for r in cr)
        if cat == 3:
            extra["total_exact_same_cycle_c12_collisions"] = sum(r.get("exact_collisions", 0) for r in cr)
        summary_cats[cat_names[cat]] = {
            "total": len(cr),
            "passed": p,
            "failed": f,
            "cycles": cyc,
            "xz_violations": xz,
            "od_violations": od,
            "subcategories": subcats,
            **extra,
        }
        print(f"  {cat_names[cat]}: {p}/{len(cr)} PASS ({f} FAIL), {cyc:,} cycles, xz={xz}, od={od}")
        if f > 0:
            for sc, d in subcats.items():
                if d["failed"] > 0:
                    print(f"    -> {sc}: {d['passed']}/{d['passed'] + d['failed']} PASS ({d['failed']} FAIL)")

    report = {
        "campaign": "BRAAVOS v0.4-exp Whole-Chip Hostile Concurrent Stress Fuzzer",
        "top_module_rtl": "src/braavos_v02_top.v",
        "top_module": "tt_um_lucasew0_braavos_v02",
        "sram_model": "IHP RM_IHPSG13_1P_512x16_c2_bm_bist behavioral",
        "elapsed_sec": round(elapsed, 2),
        "totals": {
            "scenarios": len(results),
            "passed": total_pass,
            "failed": total_fail,
            "total_sim_cycles": total_cycles,
            "total_xz_violations": total_xz,
            "total_od_violations": total_od,
        },
        "categories": summary_cats,
        "failures": failures,
    }
    RESULTS_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(
        f"\n[v0.4-exp hostile] DONE in {elapsed:.1f}s: {total_pass}/{len(results)} PASS, "
        f"{total_fail} FAIL, {total_cycles:,} total cycles, xz={total_xz}, od={total_od}."
    )
    print(f"[v0.4-exp hostile] Results written to {RESULTS_JSON}")
    return 0 if total_fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
