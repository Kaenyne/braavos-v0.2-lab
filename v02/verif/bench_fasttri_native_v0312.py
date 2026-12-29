"""
BRAAVOS v0.3.12 — 40-Group Mixed 4-Lane Benchmark Suite (160 Lanes) on Native `.bproto` + Live Frozen RTL.

Evaluates the native `v0.3.11` compiler (`default` vs `--superopt` vs `--superopt + multi-slot wheel`)
on the exact deterministic 40-group / 160-lane mixed-protocol suite across 8 protocol families
(`async`, `nrz`, `manch`, `pwm`, `ppm`, `sync`, `sync2`, `reply`), with shortest wire features
drawn log-uniformly in 20..150 ns at 60 MHz (16.667 ns/clk).

Verifies exact canonical descriptor SHA-256:
  ef7ad9aef57a979372819c1cd1230774822003072027c7421bdc8c1c6a285a16

For every mode:
  1. Translates all 40 groups (160 lanes) cleanly into native `.bproto` (logging any
     feature that cannot be lowered into `.bproto`).
  2. Compiles every group with `v0.3.11` default (`superopt=False`), native `--superopt`
     (`superopt=True`), and `--superopt` + multi-slot asymmetric wheel exploration.
     Also performs resilient subset compilation when 1+ lanes fail admission so that an
     infeasible fast lane does not disqualify its feasible sibling lanes in the `/160`
     lane metric (while strict 4/4 complete groups require all 4 lanes to pass together).
  3. Simulates ALL admitted groups live on unmodified frozen `tt_um_lucasew0_braavos_v02`
     RTL (`iverilog` + behavioral IHP 512x16 SRAMs via real Host SPI) against the exact
     external picosecond wire oracle (RX bit equality, TX strict edge timing, OE integrity,
     first-edge latency, and request-reply turnaround latency).
  4. Produces a structured diagnostic breakdown separating unsupported lowering, categorized
     compiler admission refusals, live RTL wire failures, per-family pass rates, and top
     compiler bottlenecks.

Usage:
  python3 v02/verif/bench_fasttri_native_v0312.py --out /tmp/track_e2_fasttri/fasttri_native_v0312_results.json
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_RTL_DIR = _V02_DIR / "rtl"
_SW_DIR = _V02_DIR / "sw"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler import (  # noqa: E402
    CompiledProtocol,
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    SuperoptConfig,
    TimingError,
    compile_protocol,
)

# =============================================================================
# Frozen 5-Seed 40-Group Mixed 4-Lane Benchmark Generator & External Wire Oracle
# =============================================================================
BENCH_SEEDS: Tuple[int, ...] = (
    143041117088063,
    230074962377448,
    244438770477575,
    200602512843392,
    26618946634762,
)
GROUPS_PER_SEED = 8
EXPECTED_DESCRIPTOR_SHA256 = (
    "ef7ad9aef57a979372819c1cd1230774822003072027c7421bdc8c1c6a285a16"
)
CLOCK_HZ = 60_000_000.0
CLK_NS = 1e9 / CLOCK_HZ  # 16.6666667 ns
FAMILIES = ("async", "nrz", "manch", "pwm", "ppm", "sync", "sync2", "reply")


def pack_words_lsb(bits: Sequence[int], width: int) -> List[int]:
    """Pack wire-order bits into `width`-bit words (LSB = first bit)."""
    return [
        sum(b << idx for idx, b in enumerate(bits[j : j + width]))
        for j in range(0, len(bits), width)
    ]


def unpack_words_lsb(ws: Sequence[int], width: int) -> List[int]:
    """Unpack `width`-bit LSB-first words into wire-order bits."""
    return [(w >> idx) & 1 for w in ws for idx in range(width)]


class MixedLaneTask:
    """Deterministic mixed-protocol wire specification and strict external judge."""

    def __init__(self, seed_name: str, index: int) -> None:
        r = random.Random(f"{seed_name}/{index}")
        self.id = f"{seed_name}/{index}"
        self.r = r
        self.fam = FAMILIES[index % 8]
        self.dir = "rx" if (index // 8) % 2 == 0 else "tx"
        if self.fam == "reply":
            self.dir = "both"

        lo, hi = (
            (20, 150)
            if str(seed_name).startswith("fast")
            else (70, 700)
            if str(seed_name).startswith("four")
            else (40, 4000)
        )
        feat = math.exp(r.uniform(math.log(lo), math.log(hi)))
        self.feat = feat
        self.idle = r.getrandbits(1)
        self.act = 1 - self.idle
        self.W = r.randint(5, 16)
        self.m = r.randint(1, 4)
        self.err = (
            0.0
            if self.dir == "tx"
            else r.uniform(-1.5, 1.5) * (2 if self.fam in ("pwm", "ppm") else 1)
        )
        self.jit = r.uniform(0, 0.05) * feat

        if self.fam in ("async", "reply"):
            self.W = r.randint(5, 13)
        if self.fam == "manch":
            self.W, self.m = r.choice(
                [(w, m) for w in range(5, 17) for m in (1, 2, 3, 4) if w * m <= 32]
            )
        n = self.n = self.W * self.m
        self.bits = [r.getrandbits(1) for _ in range(n)]
        self.T = feat
        self.gap = [r.uniform(0, 3) for _ in range(5)]

        if self.fam == "nrz":
            self.k = r.randint(3, 7)
            run, last = 1, self.act
            for j in range(n):
                b = self.bits[j]
                if b == last and run == self.k:
                    b = 1 - b
                run = run + 1 if b == last else 1
                last = b
                self.bits[j] = b
        if self.fam == "manch":
            self.T = 2 * feat
            self.pol = r.getrandbits(1)
            self.bits[0] = 1
        if self.fam == "pwm":
            a = feat
            b = feat * r.uniform(1.6, 4)
            lo_w = feat * r.uniform(1, 3)
            self.long1 = r.getrandbits(1)
            self.t0, self.t1 = (a, b) if self.long1 else (b, a)
            self.T = b + lo_w
        if self.fam == "ppm":
            self.mark = feat * r.uniform(1, 2)
            a = feat * r.uniform(1, 2)
            b = a + max(1.5 * feat, a * r.uniform(0.8, 2))
            self.long1 = r.getrandbits(1)
            self.s0, self.s1 = (a, b) if self.long1 else (b, a)
        if self.fam in ("sync", "sync2"):
            self.T = 2 * feat
            self.cap = r.getrandbits(1)
            self.lead = (self.cap == 1) == (self.idle == 0)
            if self.fam == "sync2" and n % 2:
                self.W += 1 if self.W < 16 else -1
                n = self.n = self.W * self.m
                self.bits = [r.getrandbits(1) for _ in range(n)]
            self.dly = r.uniform(0, 0.15) * feat
        if self.fam == "reply":
            self.m = 1
            self.n = self.W
            self.bits = self.bits[: self.W]
            self.ans = [r.getrandbits(1) for _ in range(self.W)]

    def line_tx(self) -> List[List[int]]:
        w = self.ans if self.fam == "reply" else self.bits
        return [[self.act] + w[j : j + self.W] + [self.idle] for j in range(0, len(w), self.W)]

    def describe(self) -> Dict[str, Any]:
        d: Dict[str, Any] = dict(
            id=self.id,
            fam=self.fam,
            dir=self.dir,
            shortest_ns=round(self.feat, 1),
            idle=self.idle,
            W=self.W,
            m=self.m,
            err=round(self.err, 2),
            jit=round(self.jit, 1),
            T=round(self.T, 1),
        )
        for k in ("k", "pol", "long1", "t0", "t1", "s0", "s1", "mark", "cap", "lead"):
            if hasattr(self, k):
                d[k] = round(getattr(self, k), 1)
        return d

    def wave(self, t0: float) -> List[Tuple[float, Tuple[int, int, int]]]:
        k = 1.0 / (1.0 + self.err / 100.0)
        r = random.Random(self.id + "j")
        J = lambda t: t0 + t * k + r.uniform(-self.jit, self.jit)
        ev: List[Tuple[float, int]] = []
        t = 0.0

        def lv(ts: float, val: int) -> None:
            ev.append((J(ts), val))

        if self.fam in ("async", "reply"):
            fr = [[self.act] + self.bits[j : j + self.W] + [self.idle] for j in range(0, self.n, self.W)]
            last = self.idle
            for q, f in enumerate(fr):
                for b in f:
                    if b != last:
                        lv(t, b)
                        last = b
                    t += self.T
                t += self.gap[q] * self.T
        elif self.fam == "nrz":
            last = self.idle
            for b in [self.act] + self.bits:
                if b != last:
                    lv(t, b)
                    last = b
                t += self.T
            if last != self.idle:
                lv(t, self.idle)
        elif self.fam == "manch":
            last = self.idle
            for b in self.bits:
                x = b ^ self.pol
                for h in (1 - x, x):
                    if h != last:
                        lv(t, h)
                        last = h
                    t += self.T / 2.0
            if last != self.idle:
                lv(t, self.idle)
        elif self.fam == "pwm":
            for b in self.bits:
                lv(t, self.act)
                lv(t + (self.t1 if b else self.t0), self.idle)
                t += self.T
        elif self.fam == "ppm":
            for b in self.bits:
                lv(t, self.act)
                lv(t + self.mark, self.idle)
                t += self.mark + (self.s1 if b else self.s0)
            lv(t, self.act)
            lv(t + self.mark, self.idle)
        else:
            c = self.idle
            w = 2 if self.fam == "sync2" else 1
            e: List[Tuple[float, str, Any]] = []
            d = (0, 0)
            for j in range(0, self.n, w):
                nd = (self.bits[j], self.bits[j + w - 1] if w == 2 else 0)
                if self.lead:
                    e += [(t + self.dly, "d", nd), (t + self.T / 2.0, "c", 1 - self.idle), (t + self.T, "c", self.idle)]
                else:
                    e += [(t + self.T / 2.0, "c", 1 - self.idle), (t + self.T / 2.0 + self.dly, "d", nd), (t + self.T, "c", self.idle)]
                t += self.T
            out_sync: List[Tuple[float, Tuple[int, int, int]]] = []
            for tt, a, v in e:
                if a == "d":
                    d = v
                else:
                    c = v
                out_sync.append((J(tt), (d[0], c, d[1])))
            return out_sync
        return [(ts, (v, 0, 0)) for ts, v in ev]

    def idle_in(self) -> Tuple[int, int, int]:
        return (0, self.idle, 0) if self.fam[:4] == "sync" else (self.idle, 0, 0)

    def dur(self) -> float:
        w = self.wave(0.0)
        return w[-1][0] if w else 0.0

    @staticmethod
    def _match(
        got: Sequence[Tuple[float, int]],
        ideal: Sequence[Tuple[float, int]],
        tol: float,
    ) -> Optional[str]:
        if len(got) < len(ideal):
            return f"{len(got)} edges, want {len(ideal)}"
        g0 = got[0][0]
        for s_ in range(-15, 16):
            k = 1.0 + s_ / 1000.0
            if any(g[1] != i[1] for g, i in zip(got, ideal)):
                return "levels"
            dev = [(g[0] - g0) - i[0] * k for g, i in zip(got, ideal)]
            if max(dev) - min(dev) <= 2.0 * tol:
                return None
        return "timing"

    def _tail(
        self,
        got: Sequence[Tuple[float, int]],
        ideal: Sequence[Tuple[float, int]],
        end: float,
    ) -> Optional[str]:
        x = got[len(ideal) :]
        tol = 0.2 * self.feat
        if not x:
            return None
        if ideal[-1][1] == self.idle or len(x) > 1:
            return f"STRICT {len(x)} extra edges"
        g0 = got[0][0]
        best = -1e9
        for s_ in range(-15, 16):
            k = 1.0 + s_ / 1000.0
            dev = [(g[0] - g0) - i[0] * k for g, i in zip(got, ideal)]
            if max(dev) - min(dev) <= 2.0 * tol:
                best = max(best, (x[0][0] - g0) - end * k - max(dev) + 2.0 * tol)
        return None if best >= 0 else "STRICT last bit short"

    def strict(
        self,
        d: Sequence[Tuple[float, int]],
        c: Sequence[Tuple[float, int]],
        d2: Sequence[Tuple[float, int]],
    ) -> Optional[str]:
        tol = 0.2 * self.feat
        got = d[1:]
        if self.fam in ("async", "reply"):
            i = 0
            st = 0.0
            for f in self.line_tx():
                ideal: List[Tuple[float, int]] = []
                last = self.idle
                for j, b in enumerate(f):
                    if b != last:
                        ideal.append((j * self.T, b))
                        last = b
                e = self._match(got[i:], ideal, tol)
                if e:
                    return e
                if i and got[i][0] - st < (self.W + 2) * self.T * 0.985 - 2.0 * tol:
                    return "stop bit short"
                st = got[i][0]
                i += len(ideal)
            return None if len(got) == i else "extra edges"
        if self.fam == "nrz":
            ideal = []
            last = self.idle
            for j, b in enumerate([self.act] + self.bits):
                if b != last:
                    ideal.append((j * self.T, b))
                    last = b
            return self._match(got, ideal, tol) or self._tail(got, ideal, (self.n + 1) * self.T)
        if self.fam == "manch":
            ideal = []
            last = self.idle
            t = 0.0
            for b in self.bits:
                for h in (1 - (b ^ self.pol), b ^ self.pol):
                    if h != last:
                        ideal.append((t, h))
                        last = h
                    t += self.T / 2.0
            z = ideal[0][0]
            ideal = [(x - z, v) for x, v in ideal]
            return self._match(got, ideal, tol) or self._tail(got, ideal, t - z)
        if self.fam == "pwm":
            ideal = [
                x
                for j, b in enumerate(self.bits)
                for x in ((j * self.T, self.act), (j * self.T + (self.t1 if b else self.t0), self.idle))
            ]
            return self._match(got, ideal, tol) or (None if len(got) == len(ideal) else "extra edges")
        if self.fam == "ppm":
            ideal = []
            t = 0.0
            for b in self.bits:
                ideal += [(t, self.act), (t + self.mark, self.idle)]
                t += self.mark + (self.s1 if b else self.s0)
            ideal += [(t, self.act), (t + self.mark, self.idle)]
            return self._match(got, ideal, tol) or (None if len(got) == len(ideal) else "extra edges")

        ce = c[1:]
        w = 2 if self.fam == "sync2" else 1
        caps = [ts for ts, v in ce if v == self.cap]
        if len(caps) != self.n // w:
            return f"{len(caps)} clocks, want {self.n // w}"
        per = [b - a for a, b in zip(caps, caps[1:])]
        if per and (min(per) < self.T * 0.985 - 1.0 or sum(per) / len(per) > self.T * 1.4):
            return f"clock period {min(per):.0f}-{max(per):.0f}, want {self.T:.0f}"
        if any(b[0] - a[0] < 0.6 * self.feat for a, b in zip(ce, ce[1:])):
            return "clock pulse short"

        def at(e_list: Sequence[Tuple[float, int]], ts: float) -> int:
            vals = [v for x, v in e_list if x <= ts]
            return vals[-1] if vals else e_list[0][1]

        for q, ts in enumerate(caps):
            for l_idx, e_list in enumerate((d, d2)[:w]):
                if any(at(e_list, ts + x * self.feat) != self.bits[q * w + l_idx] for x in (-0.4, 0.0, 0.4)):
                    return f"data at clock {q}"
        return None


def split_pin_edges(
    ev: Sequence[Tuple[float, List[int]]],
    idle: int,
    clocked: bool,
) -> List[List[Tuple[float, int]]]:
    """Cut everything before pins first show idle, then return edge lists for 3 pins."""
    i = next((k for k, (_, v) in enumerate(ev) if (v[1] if clocked else v[0]) == idle), 0)
    ev = ev[i:]
    out: List[List[Tuple[float, int]]] = []
    for p in range(3):
        e: List[Tuple[float, int]] = []
        for ts, v in ev:
            if not e or e[-1][1] != v[p]:
                e.append((ts, v[p]))
        out.append(e)
    return out


def generate_40_groups() -> Tuple[List[Dict[str, Any]], str]:
    """Generate the exact 40 mixed 4-lane groups (160 lanes) and verify canonical SHA-256."""
    groups: List[Dict[str, Any]] = []
    flat_rows: List[Dict[str, Any]] = []
    for s0 in BENCH_SEEDS:
        seed_name = f"fastTri{s0}"
        for g_idx in range(GROUPS_PER_SEED):
            r = random.Random(f"{seed_name}/{g_idx}/pick")
            tasks = [MixedLaneTask(seed_name, 1000 * g_idx + r.randrange(960)) for _ in range(4)]
            groups.append({"seed": s0, "seed_name": seed_name, "group": g_idx, "tasks": tasks})
            for e_idx, task in enumerate(tasks):
                flat_rows.append(dict(group=g_idx, engine=e_idx, **task.describe()))

    canon = json.dumps(flat_rows, sort_keys=True, separators=(",", ":"))
    sha = hashlib.sha256(canon.encode("utf-8")).hexdigest()
    if sha != EXPECTED_DESCRIPTOR_SHA256:
        raise RuntimeError(
            f"Descriptor SHA-256 mismatch: got {sha}, expected {EXPECTED_DESCRIPTOR_SHA256}"
        )
    return groups, sha


SLOW_BENCH_SEEDS: Tuple[int, ...] = (
    143041117088063,
    230074962377448,
    244438770477575,
    200602512843392,
    26618946634762,
    314159265358979,
    271828182845904,
    161803398874989,
    141421356237309,
    173205080756887,
)


def generate_80_slow_groups() -> Tuple[List[Dict[str, Any]], str]:
    """Generate 80 deterministic slow mixed 4-lane groups (320 lanes, shortest_ns >= 150 ns)."""
    groups: List[Dict[str, Any]] = []
    flat_rows: List[Dict[str, Any]] = []
    for s0 in SLOW_BENCH_SEEDS:
        seed_name = f"slowMix{s0}"
        for g_idx in range(GROUPS_PER_SEED):
            r = random.Random(f"{seed_name}/{g_idx}/pick")
            tasks: List[MixedLaneTask] = []
            tries = 0
            while len(tasks) < 4:
                cand = MixedLaneTask(seed_name, 1000 * g_idx + (r.randrange(960) + tries * 17) % 10000)
                tries += 1
                if cand.feat >= 150.0:
                    tasks.append(cand)
            groups.append({"seed": s0, "seed_name": seed_name, "group": g_idx, "tasks": tasks})
            for e_idx, task in enumerate(tasks):
                flat_rows.append(dict(group=g_idx, engine=e_idx, **task.describe()))
    canon = json.dumps(flat_rows, sort_keys=True, separators=(",", ":"))
    sha = hashlib.sha256(canon.encode("utf-8")).hexdigest()
    return groups, sha


# =============================================================================
# Native `.bproto` Translator for All 8 Mixed Protocol Families
# =============================================================================
def _wait_level_kw(val: int) -> str:
    return "wait_high" if val == 1 else "wait_low"


def _wait_edge_kw(cap: int) -> str:
    return "wait_rise" if cap == 1 else "wait_fall"


def translate_group_to_bproto(
    tasks: Sequence[MixedLaneTask],
    active_indices: Sequence[int],
    *,
    group_name: str = "MixedGroup",
    wheel_override: Optional[List[int]] = None,
    use_dpll: bool = True,
) -> Dict[str, Any]:
    """Translate `active_indices` of a 4-lane group into a single unified native `.bproto` source.

    Returns dict with:
      - `ok`: bool
      - `source`: str
      - `pin_map`: Dict[int, Dict[str, Any]]  (lane_idx -> {'in': {sub: pin_id}, 'out': {sub: pin_id}, 'aux': pin_id|None, 'tid': tid, 'tx_words': [...], 'rx_inv': bool})
      - `lowering_issues`: Dict[int, str]     (lane_idx -> reason if a feature cannot be lowered)
      - `dpll_used`: Dict[int, int]           (lane_idx -> dpll_unit)
    """
    # Pin pools matching BRAAVOS v0.2 physical pinout:
    #   uio[0..7] -> global pin id 0..7   (input or output or bidir)
    #   uo[0..5]  -> global pin id 8..13  (output-only)
    #   ui[0..4]  -> global pin id 16..20 (input-only)
    uio_free = list(range(8))
    uo_free = list(range(6))
    ui_free = list(range(5))

    def alloc_out() -> Optional[Tuple[str, int, int]]:
        if uo_free:
            idx = uo_free.pop(0)
            return ("uo", idx, 8 + idx)
        if uio_free:
            idx = uio_free.pop(0)
            return ("uio", idx, idx)
        return None

    def alloc_in() -> Optional[Tuple[str, int, int]]:
        if ui_free:
            idx = ui_free.pop(0)
            return ("ui", idx, 16 + idx)
        if uio_free:
            idx = uio_free.pop(0)
            return ("uio", idx, idx)
        return None

    def alloc_bidir() -> Optional[Tuple[str, int, int]]:
        if uio_free:
            idx = uio_free.pop(0)
            return ("uio", idx, idx)
        return None

    pin_decls: List[str] = []
    dpll_decls: List[str] = []
    thread_decls: List[str] = []
    pin_map: Dict[int, Dict[str, Any]] = {}
    lowering_issues: Dict[int, str] = {}
    dpll_used: Dict[int, int] = {}
    next_dpll_unit = 0

    # Reserve bidir pins needed by `ppm tx` (aux loopback) and `sync2 tx` (out0 loopback)
    aux_allocs: Dict[int, Tuple[str, int, int]] = {}
    sync2_out0_allocs: Dict[int, Tuple[str, int, int]] = {}
    for e_idx in active_indices:
        t = tasks[e_idx]
        if t.dir == "tx" and t.fam == "ppm":
            a = alloc_bidir()
            if a is None:
                lowering_issues[e_idx] = f"no free uio bidir pin for {t.fam} tx TSR-branch loopback"
            else:
                aux_allocs[e_idx] = a
        elif t.dir == "tx" and t.fam == "sync2":
            a = alloc_bidir()
            if a is None:
                lowering_issues[e_idx] = "no free uio bidir pin for sync2 tx out0 TSR-branch loopback"
            else:
                sync2_out0_allocs[e_idx] = a

    # Pre-assign up to 2 hardware DPLL units to the fastest eligible RX/reply lanes
    # (60 MHz hardware clock recovery, valid up to 29.5 MHz / step <= 32768):
    #   - nrz rx:               start = fall (idle=1) or any (idle=0), discard 1st start bit
    #   - reply (m=1) / async rx (m=1): identical single start+data+stop NRZ frame
    #   - manch rx (idle != pol): first edge at t=0 matches hardware DPLL phase=0x8000 init
    dpll_eligible: List[Tuple[float, int]] = []
    if use_dpll:
        for e_idx in active_indices:
            t = tasks[e_idx]
            rate_hz = 1e9 / t.T
            if rate_hz > 29_500_000.0:
                continue
            if t.fam == "nrz" and t.dir == "rx":
                dpll_eligible.append((t.T, e_idx))
            elif t.fam == "reply" and t.dir == "both":
                dpll_eligible.append((t.T, e_idx))
            elif t.fam == "async" and t.dir == "rx" and t.m == 1:
                dpll_eligible.append((t.T, e_idx))
            elif t.fam == "manch" and t.dir == "rx" and (t.idle != t.pol):
                dpll_eligible.append((t.T, e_idx))
    dpll_eligible.sort(key=lambda x: x[0])
    dpll_assign: Dict[int, int] = {}
    for u_idx, (_, e_idx) in enumerate(dpll_eligible[:2]):
        dpll_assign[e_idx] = u_idx

    # Nominal slot period estimate for subtracting wait+FLOW_RPT execution overhead in direct RX
    n_act = max(1, len(active_indices))
    est_slot_ns = n_act * CLK_NS

    for tid, e_idx in enumerate(active_indices):
        t = tasks[e_idx]
        if e_idx in lowering_issues:
            continue

        in_pins: Dict[int, int] = {}
        out_pins: Dict[int, int] = {}
        in_names: Dict[int, str] = {}
        out_names: Dict[int, str] = {}
        tx_words: List[int] = []
        aux_pin_id: Optional[int] = None
        aux_name: Optional[str] = None

        n_sub = 2 if t.fam == "sync" else 3 if t.fam == "sync2" else 1
        # Allocate input pins
        if t.dir != "tx":
            for sub in range(n_sub):
                p = alloc_in()
                if p is None:
                    lowering_issues[e_idx] = "pin bank exhausted for input pins"
                    break
                bank, bidx, gid = p
                pname = f"l{e_idx}_in{sub}"
                pin_decls.append(f"        {pname}: {bank}[{bidx}] input;")
                in_pins[sub] = gid
                in_names[sub] = pname
        if e_idx in lowering_issues:
            continue

        # Allocate output pins
        if t.dir != "rx":
            for sub in range(n_sub):
                if t.fam == "sync2" and t.dir == "tx" and sub == 0:
                    bank, bidx, gid = sync2_out0_allocs[e_idx]
                    pname = f"l{e_idx}_out{sub}"
                    pin_decls.append(f"        {pname}: {bank}[{bidx}] bidir init=0;")
                    out_pins[sub] = gid
                    out_names[sub] = pname
                    continue
                p = alloc_out()
                if p is None:
                    lowering_issues[e_idx] = "pin bank exhausted for output pins"
                    break
                bank, bidx, gid = p
                pname = f"l{e_idx}_out{sub}"
                if t.fam in ("sync", "sync2"):
                    init_v = t.idle if sub == 1 else 0
                else:
                    init_v = t.idle
                pin_decls.append(f"        {pname}: {bank}[{bidx}] push_pull init={init_v};")
                out_pins[sub] = gid
                out_names[sub] = pname
        if e_idx in lowering_issues:
            continue

        if e_idx in aux_allocs:
            bank, bidx, gid = aux_allocs[e_idx]
            aux_name = f"l{e_idx}_aux"
            pin_decls.append(f"        {aux_name}: {bank}[{bidx}] bidir init=0;")
            aux_pin_id = gid

        # Lower each protocol family into native `.bproto` thread body
        rate_hz = 1e9 / t.T
        tname = f"lane{e_idx}_{t.fam}_{t.dir}"

        if t.fam == "async" and t.dir == "tx":
            # Preload m words of width (W+2): [act] + data + [idle]
            wt = t.W + 2
            tx_words = [pack_words_lsb(fr, wt)[0] for fr in t.line_tx()]
            tot_bits = t.m * wt
            thread_decls.append(
                f"    thread {tname} [mode=tx, bits={wt}, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        repeat {tot_bits} {{\n"
                f"            at_rate {rate_hz:.3f} Hz {{\n"
                f"                shift_out {out_names[0]};\n"
                f"            }}\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "async" and t.dir == "rx":
            if e_idx in dpll_assign and t.m == 1:
                u = dpll_assign[e_idx]
                dname = f"dp{u}_l{e_idx}"
                dpll_used[e_idx] = u
                start_mode = "fall" if t.idle == 1 else "any"
                dpll_decls.append(
                    f"    dpll {dname} [unit={u}] {{\n"
                    f"        pin_p = {in_names[0]};\n"
                    f"        rate = {rate_hz:.3f} Hz;\n"
                    f"        mode = nrz;\n"
                    f"        diff = false;\n"
                    f"        start = {start_mode};\n"
                    f"        kp = 1;\n"
                    f"        ki = 1;\n"
                    f"        eof_thresh = 15;\n"
                    f"    }}"
                )
                thread_decls.append(
                    f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                    f"        wait_dpll {dname};\n"
                    f"        repeat {t.W} {{\n"
                    f"            wait_dpll {dname};\n"
                    f"            shift_in {dname}.bit;\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )
            else:
                w_act = _wait_level_kw(t.act)
                w_idle = _wait_level_kw(t.idle)
                # Subtract wait_act (~1.5 slots) + FLOW_RPT header (1 slot) from 1.5*T
                adj_ns = 1.5 * t.T - 2.2 * est_slot_ns
                delay_line = f"            delay {adj_ns:.2f} ns;\n" if adj_ns >= 0.5 * CLK_NS else ""
                stop_line = f"            {w_idle} {in_names[0]};\n" if t.m > 1 else ""
                thread_decls.append(
                    f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                    f"        repeat {t.m} {{\n"
                    f"            {w_act} {in_names[0]};\n"
                    f"{delay_line}"
                    f"            repeat {t.W} {{\n"
                    f"                at_rate {rate_hz:.3f} Hz {{\n"
                    f"                    shift_in {in_names[0]};\n"
                    f"                }}\n"
                    f"            }}\n"
                    f"{stop_line}"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )

        elif t.fam == "nrz" and t.dir == "tx":
            tx_words = pack_words_lsb(t.bits, t.W)
            thread_decls.append(
                f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        at_rate {rate_hz:.3f} Hz {{\n"
                f"            drive {out_names[0]}={t.act};\n"
                f"        }}\n"
                f"        repeat {t.n} {{\n"
                f"            at_rate {rate_hz:.3f} Hz {{\n"
                f"                shift_out {out_names[0]};\n"
                f"            }}\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "nrz" and t.dir == "rx":
            if e_idx in dpll_assign:
                u = dpll_assign[e_idx]
                dname = f"dp{u}_l{e_idx}"
                dpll_used[e_idx] = u
                start_mode = "fall" if t.idle == 1 else "any"
                dpll_decls.append(
                    f"    dpll {dname} [unit={u}] {{\n"
                    f"        pin_p = {in_names[0]};\n"
                    f"        rate = {rate_hz:.3f} Hz;\n"
                    f"        mode = nrz;\n"
                    f"        diff = false;\n"
                    f"        start = {start_mode};\n"
                    f"        kp = 1;\n"
                    f"        ki = 1;\n"
                    f"        eof_thresh = 15;\n"
                    f"    }}"
                )
                thread_decls.append(
                    f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                    f"        wait_dpll {dname};\n"
                    f"        repeat {t.n} {{\n"
                    f"            wait_dpll {dname};\n"
                    f"            shift_in {dname}.bit;\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )
            else:
                w_act = _wait_level_kw(t.act)
                adj_ns = 1.5 * t.T - 2.2 * est_slot_ns
                delay_line = f"        delay {adj_ns:.2f} ns;\n" if adj_ns >= 0.5 * CLK_NS else ""
                thread_decls.append(
                    f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                    f"        {w_act} {in_names[0]};\n"
                    f"{delay_line}"
                    f"        repeat {t.n} {{\n"
                    f"            at_rate {rate_hz:.3f} Hz {{\n"
                    f"                shift_in {in_names[0]};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )

        elif t.fam == "manch" and t.dir == "tx":
            tx_words = pack_words_lsb(t.bits, t.W)
            half_rate_hz = 2.0 * rate_hz
            if t.pol == 0:
                thread_decls.append(
                    f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                    f"        pull;\n"
                    f"        repeat {t.n} {{\n"
                    f"            at_rate {rate_hz:.3f} Hz {{\n"
                    f"                shift_out_manchester {out_names[0]};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )
            else:
                thread_decls.append(
                    f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                    f"        pull;\n"
                    f"        repeat {t.n} {{\n"
                    f"            at_rate {half_rate_hz:.3f} Hz {{\n"
                    f"                shift_out {out_names[0]} peek;\n"
                    f"            }}\n"
                    f"            at_rate {half_rate_hz:.3f} Hz {{\n"
                    f"                shift_out {out_names[0]} inv;\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )

        elif t.fam == "manch" and t.dir == "rx":
            inv_kw = " inv" if t.pol == 1 else ""
            if e_idx in dpll_assign:
                u = dpll_assign[e_idx]
                dname = f"dp{u}_l{e_idx}"
                dpll_used[e_idx] = u
                dpll_decls.append(
                    f"    dpll {dname} [unit={u}] {{\n"
                    f"        pin_p = {in_names[0]};\n"
                    f"        rate = {rate_hz:.3f} Hz;\n"
                    f"        mode = manchester;\n"
                    f"        diff = false;\n"
                    f"        start = any;\n"
                    f"        kp = 1;\n"
                    f"        ki = 1;\n"
                    f"        eof_thresh = 15;\n"
                    f"    }}"
                )
                thread_decls.append(
                    f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                    f"        repeat {t.n} {{\n"
                    f"            wait_dpll {dname};\n"
                    f"            shift_in {dname}.bit{inv_kw};\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )
            else:
                w_act = _wait_level_kw(t.act)
                w_idle = _wait_level_kw(t.idle)
                if t.T >= 10.0 * est_slot_ns:
                    # Per-bit mid-bit edge re-synchronization: immune to +/-15% peer drift over arbitrary n!
                    q_ns = max(0.0, 0.25 * t.T - 1.5 * est_slot_ns)
                    h_ns = max(0.0, 0.50 * t.T - 1.5 * est_slot_ns)
                    q_line = f"            delay {q_ns:.2f} ns;\n" if q_ns >= 0.5 * CLK_NS else ""
                    h_line = f"            delay {h_ns:.2f} ns;\n" if h_ns >= 0.5 * CLK_NS else ""
                    if t.idle == t.pol:
                        # Bit 0 (always 1) has its first edge directly at the mid-bit transition (t = 0.5*T)
                        sync0 = f"        {w_act} {in_names[0]};\n"
                    else:
                        # Bit 0 (always 1) transitions to act at t=0, then to idle at mid-bit (t = 0.5*T)
                        q0_line = f"        delay {q_ns:.2f} ns;\n" if q_ns >= 0.5 * CLK_NS else ""
                        sync0 = (
                            f"        {w_act} {in_names[0]};\n"
                            f"{q0_line}"
                            f"        {w_idle} {in_names[0]};\n"
                        )
                    q_last = f"        delay {q_ns:.2f} ns;\n" if q_ns >= 0.5 * CLK_NS else ""
                    thread_decls.append(
                        f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                        f"{sync0}"
                        f"        repeat {t.n - 1} {{\n"
                        f"{q_line}"
                        f"            shift_in {in_names[0]}{inv_kw};\n"
                        f"{h_line}"
                        f"            if {in_names[0]} == 1 {{ wait_low {in_names[0]}; }} else {{ wait_high {in_names[0]}; }}\n"
                        f"        }}\n"
                        f"{q_last}"
                        f"        shift_in {in_names[0]}{inv_kw};\n"
                        f"        halt;\n"
                        f"    }}"
                    )
                else:
                    raw_off_ns = (0.25 * t.T) if (t.idle == t.pol) else (0.75 * t.T)
                    adj_ns = raw_off_ns - 2.2 * est_slot_ns
                    delay_line = f"        delay {adj_ns:.2f} ns;\n" if adj_ns >= 0.5 * CLK_NS else ""
                    thread_decls.append(
                        f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                        f"        {w_act} {in_names[0]};\n"
                        f"{delay_line}"
                        f"        repeat {t.n} {{\n"
                        f"            at_rate {rate_hz:.3f} Hz {{\n"
                        f"                shift_in {in_names[0]}{inv_kw};\n"
                        f"            }}\n"
                        f"        }}\n"
                        f"        halt;\n"
                        f"    }}"
                    )

        elif t.fam == "pwm" and t.dir == "tx":
            tx_words = pack_words_lsb(t.bits, t.W)
            t_short = min(t.t0, t.t1)
            t_long = max(t.t0, t.t1)
            t_mid = t_long - t_short
            t_low = t.T - t_long
            inv_kw = " inv" if ((t.long1 == 1) != (t.act == 1)) else ""
            thread_decls.append(
                f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        repeat {t.n} {{\n"
                f"            at_rate {t.T:.2f} ns {{\n"
                f"                pulse {out_names[0]}={t.act} for {t_short:.2f} ns;\n"
                f"                shift_out {out_names[0]}{inv_kw} for {t_mid:.2f} ns;\n"
                f"                pulse {out_names[0]}={t.idle} for {t_low:.2f} ns;\n"
                f"            }}\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "pwm" and t.dir == "rx":
            w_act = _wait_level_kw(t.act)
            w_idle = _wait_level_kw(t.idle)
            t_samp = 0.5 * (t.t0 + t.t1) - 1.5 * est_slot_ns
            delay_line = f"            delay {t_samp:.2f} ns;\n" if t_samp >= 0.5 * CLK_NS else ""
            inv_kw = " inv" if ((t.long1 == 1) != (t.act == 1)) else ""
            thread_decls.append(
                f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                f"        repeat {t.n} {{\n"
                f"            {w_act} {in_names[0]};\n"
                f"{delay_line}"
                f"            shift_in {in_names[0]}{inv_kw};\n"
                f"            {w_idle} {in_names[0]};\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "ppm" and t.dir == "tx":
            assert aux_name is not None
            tx_words = pack_words_lsb(t.bits, t.W)
            # Compensate loop/branch overhead: `jpin` (1) + `jnz_y` (1) + `shift_out aux` (1) = 3 slots
            # on `else` (`s0`), plus `jmp endif` (1) = 4 slots on `if` (`s1`).
            s1_adj = t.s1 - 4.0 * est_slot_ns
            s0_adj = t.s0 - 3.0 * est_slot_ns
            s1_stmt = f"                delay {s1_adj:.2f} ns;\n" if s1_adj >= 0.5 * CLK_NS else ""
            s0_stmt = f"                delay {s0_adj:.2f} ns;\n" if s0_adj >= 0.5 * CLK_NS else ""
            thread_decls.append(
                f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        repeat {t.n} {{\n"
                f"            shift_out {aux_name};\n"
                f"            pulse {out_names[0]}={t.act} for {t.mark:.2f} ns;\n"
                f"            drive {out_names[0]}={t.idle};\n"
                f"            if {aux_name} == 1 {{\n"
                f"{s1_stmt}"
                f"            }} else {{\n"
                f"{s0_stmt}"
                f"            }}\n"
                f"        }}\n"
                f"        pulse {out_names[0]}={t.act} for {t.mark:.2f} ns;\n"
                f"        drive {out_names[0]}={t.idle};\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "ppm" and t.dir == "rx":
            w_act = _wait_level_kw(t.act)
            w_idle = _wait_level_kw(t.idle)
            s_short = min(t.s0, t.s1)
            t_probe = s_short + 0.5 * t.mark - 2.2 * est_slot_ns
            delay_line = f"            delay {t_probe:.2f} ns;\n" if t_probe >= 0.5 * CLK_NS else ""
            short_bit = 0 if t.long1 == 1 else 1
            inv_kw = " inv" if (t.act != short_bit) else ""
            thread_decls.append(
                f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                f"        {w_act} {in_names[0]};\n"
                f"        {w_idle} {in_names[0]};\n"
                f"        repeat {t.n} {{\n"
                f"{delay_line}"
                f"            shift_in {in_names[0]}{inv_kw};\n"
                f"            if {in_names[0]} == {t.idle} {{\n"
                f"                {w_act} {in_names[0]};\n"
                f"            }}\n"
                f"            {w_idle} {in_names[0]};\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "sync" and t.dir == "tx":
            tx_words = pack_words_lsb(t.bits, t.W)
            # Self-clocked SPI-style TX requires min(period) >= 0.985*T and pulse >= 0.6*feat
            # (never faster than f_max = 1/T); ceiling to even slot multiples guarantees 50/50 duty!
            half_ceiled = math.ceil((t.T / 2.0) / est_slot_ns - 1e-9) * est_slot_ns
            if 2.0 * half_ceiled <= 1.38 * t.T:
                t_clk = 2.0 * half_ceiled + 0.05
                half_ns = half_ceiled
            else:
                t_clk = math.ceil(t.T / est_slot_ns - 1e-9) * est_slot_ns + 0.05
                half_ns = t_clk / 2.0
            if t.lead:
                thread_decls.append(
                    f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                    f"        pull;\n"
                    f"        repeat {t.n} {{\n"
                    f"            at_rate {t_clk:.2f} ns {{\n"
                    f"                drive {out_names[1]}={t.idle};\n"
                    f"                shift_out {out_names[0]};\n"
                    f"                delay {half_ns:.2f} ns;\n"
                    f"                drive {out_names[1]}={t.cap};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        delay {half_ns:.2f} ns;\n"
                    f"        drive {out_names[1]}={t.idle};\n"
                    f"        halt;\n"
                    f"    }}"
                )
            else:
                thread_decls.append(
                    f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                    f"        pull;\n"
                    f"        repeat {t.n} {{\n"
                    f"            at_rate {t_clk:.2f} ns {{\n"
                    f"                drive {out_names[1]}={1 - t.idle};\n"
                    f"                shift_out {out_names[0]};\n"
                    f"                delay {half_ns:.2f} ns;\n"
                    f"                drive {out_names[1]}={t.idle};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )

        elif t.fam == "sync" and t.dir == "rx":
            w_cap = _wait_edge_kw(t.cap)
            thread_decls.append(
                f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                f"        repeat {t.n} {{\n"
                f"            {w_cap} {in_names[1]};\n"
                f"            shift_in {in_names[0]};\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "sync2" and t.dir == "tx":
            # 100% message-independent TX-FIFO lowering:
            # Pack each (b0, b1) pair in TX FIFO as [b1, b0] so `shift_out out0`
            # stages b1 on bidir `out0` (lane 0), `if out0 == 1` drives `out2` = b1,
            # and the next `shift_out out0` drives `out0` = b0 before the capture edge!
            pairs = t.n // 2
            tx_bits = [
                b for q in range(pairs) for b in (t.bits[2 * q + 1], t.bits[2 * q])
            ]
            tx_words = pack_words_lsb(tx_bits, t.W)
            clk_pre = t.idle if t.lead else (1 - t.idle)
            clk_cap = t.cap if t.lead else t.idle

            # 5-stage pipelined loop:
            #   Stage 0 (1 slot):   drive clk=clk_pre + jpin out0 (reads b1)
            #   Stage 1 (1 slot):   drive out2=b1 (1 slot both branches)
            #   Stage 2 (s_setup):  shift_out out0 (b0) for setup_ns (> 0.4*feat)
            #   Stage 3 (s_hold):   pulse clk=clk_cap for hold_ns (> 0.4*feat)
            #   Stage 4 (s_sync):   shift_out out0 (next b1) + loop back (>= 3 clks before jpin)
            feat = t.feat
            min_setup_ns = max(0.45 * feat, 0.65 * feat - 2.0 * est_slot_ns)
            s_setup = max(1, math.ceil(min_setup_ns / est_slot_ns - 1e-9))
            s_hold = max(1, math.ceil((0.45 * feat) / est_slot_ns - 1e-9))
            # Ensure >= 3 system clocks between Stage 4 shift_out and next Stage 0 jpin
            pre_sync_line = "        delay 55.00 ns;\n"
            if n_act >= 3:
                s_sync = 1
                stage4_lines = f"                shift_out {out_names[0]};\n"
            elif n_act == 2:
                s_sync = 2
                stage4_lines = f"                shift_out {out_names[0]} for 33.34 ns;\n"
            else:
                s_sync = 3
                stage4_lines = f"                shift_out {out_names[0]} for 34.00 ns;\n"
            while (s_hold + s_sync) * est_slot_ns < 0.65 * feat - 1e-9:
                s_hold += 1
            # Account for ex_dly_flush pipeline cycles when d <= 2
            flush_pad = 0
            if n_act == 1:
                flush_pad = (2 if s_setup > 1 else 0) + (2 if s_hold > 1 else 0) + 3
            elif n_act == 2:
                flush_pad = (1 if s_setup > 1 else 0) + (1 if s_hold > 1 else 0) + 1
            min_tot_slots = 2 + s_setup + s_hold + s_sync + flush_pad
            target_slots = max(min_tot_slots, math.ceil(t.T / est_slot_ns - 1e-9))
            if n_act >= 3 and target_slots >= min_tot_slots + 1:
                # Extra slack allows explicit 55 ns sync guard for asymmetric wheels (d_min < 3)
                stage4_lines = f"                shift_out {out_names[0]} for 55.00 ns;\n"
            t_clk = target_slots * est_slot_ns + 0.05
            setup_ns = s_setup * est_slot_ns
            hold_ns = s_hold * est_slot_ns
            tail_clk = f"        drive {out_names[1]}={t.idle};\n" if t.lead else ""
            thread_decls.append(
                f"    thread {tname} [mode=tx, bits={t.W}, order=lsb, autopull] {{\n"
                f"        pull;\n"
                f"        shift_out {out_names[0]};\n"
                f"{pre_sync_line}"
                f"        repeat {pairs} {{\n"
                f"            at_rate {t_clk:.2f} ns {{\n"
                f"                drive {out_names[1]}={clk_pre};\n"
                f"                if {out_names[0]} == 1 {{\n"
                f"                    drive {out_names[2]}=1;\n"
                f"                }} else {{\n"
                f"                    drive {out_names[2]}=0;\n"
                f"                }}\n"
                f"                shift_out {out_names[0]} for {setup_ns:.2f} ns;\n"
                f"                pulse {out_names[1]}={clk_cap} for {hold_ns:.2f} ns;\n"
                f"{stage4_lines}"
                f"            }}\n"
                f"        }}\n"
                f"{tail_clk}"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "sync2" and t.dir == "rx":
            w_cap = _wait_edge_kw(t.cap)
            pairs = t.n // 2
            thread_decls.append(
                f"    thread {tname} [mode=rx, bits={t.W}, order=lsb, autopush] {{\n"
                f"        repeat {pairs} {{\n"
                f"            {w_cap} {in_names[1]};\n"
                f"            shift_in {in_names[0]};\n"
                f"            shift_in {in_names[2]};\n"
                f"        }}\n"
                f"        halt;\n"
                f"    }}"
            )

        elif t.fam == "reply" and t.dir == "both":
            wt = t.W + 2
            tx_words = [pack_words_lsb(fr, wt)[0] for fr in t.line_tx()]
            w_act = _wait_level_kw(t.act)
            w_idle = _wait_level_kw(t.idle)
            # Wait 1.6*T past the center of the last sampled RX data bit so the
            # turnaround completes strictly AFTER the request stop bit finishes
            # (leaving comfortable margin inside the [0, 5]*T post-stop reply window).
            turn_ns = 1.6 * t.T
            turn_line = f"        delay {turn_ns:.2f} ns;\n" if turn_ns >= 0.5 * CLK_NS else ""
            if e_idx in dpll_assign:
                u = dpll_assign[e_idx]
                dname = f"dp{u}_l{e_idx}"
                dpll_used[e_idx] = u
                start_mode = "fall" if t.idle == 1 else "any"
                dpll_decls.append(
                    f"    dpll {dname} [unit={u}] {{\n"
                    f"        pin_p = {in_names[0]};\n"
                    f"        rate = {rate_hz:.3f} Hz;\n"
                    f"        mode = nrz;\n"
                    f"        diff = false;\n"
                    f"        start = {start_mode};\n"
                    f"        kp = 1;\n"
                    f"        ki = 1;\n"
                    f"        eof_thresh = 15;\n"
                    f"    }}"
                )
                thread_decls.append(
                    f"    thread {tname} [mode=txrx, tx_bits={wt}, rx_bits={t.W}, order=lsb, autopull, autopush] {{\n"
                    f"        pull;\n"
                    f"        wait_dpll {dname};\n"
                    f"        repeat {t.W} {{\n"
                    f"            wait_dpll {dname};\n"
                    f"            shift_in {dname}.bit;\n"
                    f"        }}\n"
                    f"{turn_line}"
                    f"        {w_idle} {in_names[0]};\n"
                    f"        repeat {wt} {{\n"
                    f"            at_rate {rate_hz:.3f} Hz {{\n"
                    f"                shift_out {out_names[0]};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )
            else:
                adj_ns = 1.5 * t.T - 2.2 * est_slot_ns
                delay_line = f"        delay {adj_ns:.2f} ns;\n" if adj_ns >= 0.5 * CLK_NS else ""
                thread_decls.append(
                    f"    thread {tname} [mode=txrx, tx_bits={wt}, rx_bits={t.W}, order=lsb, autopull, autopush] {{\n"
                    f"        pull;\n"
                    f"        {w_act} {in_names[0]};\n"
                    f"{delay_line}"
                    f"        repeat {t.W} {{\n"
                    f"            at_rate {rate_hz:.3f} Hz {{\n"
                    f"                shift_in {in_names[0]};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"{turn_line}"
                    f"        {w_idle} {in_names[0]};\n"
                    f"        repeat {wt} {{\n"
                    f"            at_rate {rate_hz:.3f} Hz {{\n"
                    f"                shift_out {out_names[0]};\n"
                    f"            }}\n"
                    f"        }}\n"
                    f"        halt;\n"
                    f"    }}"
                )
        else:
            lowering_issues[e_idx] = f"unsupported family/dir ({t.fam}, {t.dir})"
            continue

        pin_map[e_idx] = {
            "tid": tid,
            "in": in_pins,
            "out": out_pins,
            "aux": aux_pin_id,
            "tx_words": tx_words,
        }

    wheel_line = f"    wheel = {wheel_override};\n" if wheel_override is not None else ""
    dpll_block = ("\n" + "\n\n".join(dpll_decls) + "\n") if dpll_decls else ""
    src = (
        f"protocol {group_name} {{\n"
        f"    clock 60 MHz;\n"
        f"{wheel_line}"
        f"    pins {{\n"
        + "\n".join(pin_decls)
        + "\n    }\n"
        + dpll_block
        + "\n"
        + "\n\n".join(thread_decls)
        + "\n}\n"
    )
    return {
        "ok": len(lowering_issues) == 0 and len(thread_decls) == len(active_indices),
        "source": src,
        "pin_map": pin_map,
        "lowering_issues": lowering_issues,
        "dpll_used": dpll_used,
    }


def categorize_compiler_error(exc: Exception) -> str:
    """Categorize a compiler exception into a clean root-cause bucket."""
    msg = str(exc).lower()
    if isinstance(exc, ParseError):
        return "parse_error"
    if isinstance(exc, PinSafetyError):
        return "pin_safety_error"
    if isinstance(exc, ResourceError):
        if "sram" in msg or "128" in msg or "code" in msg:
            return "code_sram_overflow"
        if "dpll" in msg:
            return "dpll_resource_limit"
        return "resource_limit"
    if isinstance(exc, SemanticError):
        return "semantic_error"
    if isinstance(exc, TimingError):
        if "two-sided" in msg or "tolerance" in msg:
            return "two_sided_rate_tol_refusal"
        if "pulse" in msg or "shorter than" in msg:
            return "pulse_shorter_than_slot"
        if "wheel" in msg and ("infeasible" in msg or "gap" in msg or "deadline" in msg or "span" in msg or "share" in msg):
            return "wheel_slot_gap_infeasible"
        if "overshoot" in msg or "budget is" in msg or ("exceeds" in msg and ("budget" in msg or "deadline" in msg or "at_rate" in msg or "cycle" in msg)):
            return "at_rate_exceeds_budget"
        if "oversample" in msg:
            return "oversample_grid_infeasible"
        return "other_timing_refusal"
    return f"other_{type(exc).__name__}"


# =============================================================================
# Live Frozen `5c15dbb` RTL (`iverilog`) Multi-Lane Picosecond Testbench
# =============================================================================
_TB_MIXED_VERILOG = r"""
`timescale 1ps/1ps
module tb_mixed_v0312;
  reg clk = 1'b0;
  always #8333 clk = ~clk; // 60.002 MHz (16.666 ns/clk)

  reg        rst_n = 1'b0;
  reg        ena   = 1'b1;
  reg  [7:0] ui_spi = 8'h40; // bits [7:5] = Host SPI (SCK=7, CSN=6, MOSI=5)
  reg  [4:0] ui_ext = 5'h00; // bits [4:0] = external protocol inputs
  wire [7:0] ui_in  = {ui_spi[7:5], ui_ext[4:0]};

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  reg  [7:0] uio_ext_oe  = 8'h00;
  reg  [7:0] uio_ext_val = 8'h00;

  // External pin resolution: driven by DUT if uio_oe[i], else external driver if uio_ext_oe[i], else 0
  wire [7:0] uio_in = (uio_oe & uio_out) | (~uio_oe & uio_ext_oe & uio_ext_val);

  tt_um_lucasew0_braavos_v02 u_dut (
    .ui_in   (ui_in),
    .uo_out  (uo_out),
    .uio_in  (uio_in),
    .uio_out (uio_out),
    .uio_oe  (uio_oe),
    .ena     (ena),
    .clk     (clk),
    .rst_n   (rst_n)
  );

  // Host SPI Mode 0 helpers
  task spi_byte_w;
    input [7:0] tx_b;
    integer k;
    begin
      for (k = 7; k >= 0; k = k - 1) begin
        ui_spi[5] = tx_b[k];
        repeat (2) @(posedge clk);
        ui_spi[7] = 1'b1;
        repeat (2) @(posedge clk);
        ui_spi[7] = 1'b0;
      end
    end
  endtask

  task spi_byte_r;
    input  [7:0] tx_b;
    output [7:0] rx_b;
    integer k;
    begin
      rx_b = 8'd0;
      for (k = 7; k >= 0; k = k - 1) begin
        ui_spi[5] = tx_b[k];
        repeat (4) @(posedge clk);
        rx_b = {rx_b[6:0], uo_out[7]};
        ui_spi[7] = 1'b1;
        repeat (4) @(posedge clk);
        ui_spi[7] = 1'b0;
      end
    end
  endtask

  task spi_write16;
    input [15:0] addr;
    input [15:0] data;
    begin
      ui_spi[6] = 1'b0;
      repeat (2) @(posedge clk);
      spi_byte_w(8'h02);
      spi_byte_w(addr[15:8]);
      spi_byte_w(addr[7:0]);
      spi_byte_w(data[15:8]);
      spi_byte_w(data[7:0]);
      repeat (2) @(posedge clk);
      ui_spi[6] = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  task spi_read16;
    input  [15:0] addr;
    output [15:0] data;
    reg [7:0] dummy, hi, lo;
    begin
      ui_spi[6] = 1'b0;
      repeat (4) @(posedge clk);
      spi_byte_r(8'h03, dummy);
      spi_byte_r(addr[15:8], dummy);
      spi_byte_r(addr[7:0], dummy);
      spi_byte_r(8'h00, dummy);
      spi_byte_r(8'h00, hi);
      spi_byte_r(8'h00, lo);
      repeat (4) @(posedge clk);
      ui_spi[6] = 1'b1;
      repeat (4) @(posedge clk);
      data = {hi, lo};
    end
  endtask

  reg [1023:0] init_file, wave_file, read_file, trace_file;
  integer fd, r, trace_fd, run_clks;
  reg [15:0] cmd_addr, cmd_data, rval;

  // Picosecond wave events (relative to post-G_CTRL + 40 clks epoch!)
  // Max 8192 transitions across 4 simultaneous lanes
  reg [63:0] ev_tps  [0:8191];
  reg [4:0]  ev_ui   [0:8191];
  reg [7:0]  ev_uoe  [0:8191];
  reg [7:0]  ev_uval [0:8191];
  integer    ev_cnt, ev_idx;
  reg [63:0] t_tps;
  integer    t_ui, t_uoe, t_uval;

  reg        mon_en;
  reg [63:0] mon_t0_ps;
  reg [7:0]  last_uio_out, last_uo_out, last_uio_oe;

  // Record every output/OE change with picosecond precision relative to mon_t0_ps
  always @(uio_out or uo_out or uio_oe) begin
    if (mon_en && trace_fd != 0) begin
      if (uio_out !== last_uio_out || uo_out !== last_uo_out || uio_oe !== last_uio_oe) begin
        last_uio_out = uio_out;
        last_uo_out  = uo_out;
        last_uio_oe  = uio_oe;
        $fwrite(trace_fd, "%0d %02x %02x %02x\n", $time - mon_t0_ps, uio_out, uo_out, uio_oe);
      end
    end
  end

  initial begin
    run_clks     = 4000;
    ev_cnt       = 0;
    ev_idx       = 0;
    trace_fd     = 0;
    mon_en       = 1'b0;
    mon_t0_ps    = 64'd0;
    last_uio_out = 8'hxx;
    last_uo_out  = 8'hxx;
    last_uio_oe  = 8'hxx;

    if (!$value$plusargs("RUN_CLKS=%d", run_clks)) run_clks = 4000;

    if ($value$plusargs("WAVE_FILE=%s", wave_file)) begin
      fd = $fopen(wave_file, "r");
      if (fd != 0) begin
        while (!$feof(fd) && ev_cnt < 8192) begin
          r = $fscanf(fd, "%d %h %h %h\n", t_tps, t_ui, t_uoe, t_uval);
          if (r == 4) begin
            ev_tps[ev_cnt]  = t_tps;
            ev_ui[ev_cnt]   = t_ui[4:0];
            ev_uoe[ev_cnt]  = t_uoe[7:0];
            ev_uval[ev_cnt] = t_uval[7:0];
            ev_cnt = ev_cnt + 1;
          end
        end
        $fclose(fd);
      end
    end

    if ($value$plusargs("TRACE_FILE=%s", trace_file)) begin
      trace_fd = $fopen(trace_file, "w");
    end

    // Apply initial idle levels (t_ps == 0) BEFORE reset release & G_CTRL start
    while (ev_idx < ev_cnt && ev_tps[ev_idx] == 64'd0) begin
      ui_ext      = ev_ui[ev_idx];
      uio_ext_oe  = ev_uoe[ev_idx];
      uio_ext_val = ev_uval[ev_idx];
      ev_idx = ev_idx + 1;
    end

    repeat (10) @(posedge clk);
    rst_n = 1'b1;
    repeat (6) @(posedge clk);

    // Load protocol via real Host SPI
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
            mon_t0_ps    = $time;
            mon_en       = 1'b1;
            last_uio_out = uio_out;
            last_uo_out  = uo_out;
            last_uio_oe  = uio_oe;
            if (trace_fd != 0)
              $fwrite(trace_fd, "0 %02x %02x %02x\n", uio_out, uo_out, uio_oe);
          end
          spi_write16(cmd_addr, cmd_data);
        end
      end
      $fclose(fd);
    end

    // Match reference harness: 40 clocks after G_CTRL start before playing RX waves
    repeat (40) @(posedge clk);
    begin : play_and_run
      reg [63:0] wave_t0_ps;
      reg [63:0] cur_rel_ps;
      reg [63:0] wait_ps;
      wave_t0_ps = $time;
      $display("EPOCH wave_t0_rel_ps=%0d", wave_t0_ps - mon_t0_ps);

      // Play all picosecond-timed external RX transitions
      while (ev_idx < ev_cnt) begin
        cur_rel_ps = $time - wave_t0_ps;
        if (ev_tps[ev_idx] > cur_rel_ps) begin
          wait_ps = ev_tps[ev_idx] - cur_rel_ps;
          #(wait_ps);
        end
        ui_ext      = ev_ui[ev_idx];
        uio_ext_oe  = ev_uoe[ev_idx];
        uio_ext_val = ev_uval[ev_idx];
        ev_idx = ev_idx + 1;
      end
    end

    // Tail execution cycles
    repeat (run_clks) @(posedge clk);

    mon_en = 1'b0;
    if (trace_fd != 0) $fclose(trace_fd);

    // Read back thread status & RX FIFOs via Host SPI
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

_MIXED_VVP_CACHE: Optional[Path] = None


def _get_mixed_vvp() -> Path:
    global _MIXED_VVP_CACHE
    if _MIXED_VVP_CACHE is not None and _MIXED_VVP_CACHE.exists():
        return _MIXED_VVP_CACHE
    iverilog = shutil.which("iverilog")
    vvp = shutil.which("vvp")
    if not iverilog or not vvp:
        raise RuntimeError("iverilog/vvp not found on PATH")
    tb_hash = hashlib.sha256(_TB_MIXED_VERILOG.encode("utf-8")).hexdigest()[:12]
    bdir = Path(tempfile.gettempdir()) / "braavos_mixed_v0312"
    bdir.mkdir(parents=True, exist_ok=True)
    tb_path = bdir / f"tb_mixed_{tb_hash}.v"
    vvp_path = bdir / f"tb_mixed_{tb_hash}.vvp"
    if not vvp_path.exists():
        tb_path.write_text(_TB_MIXED_VERILOG, encoding="utf-8")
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
        res = subprocess.run(
            [
                iverilog,
                "-g2005",
                "-DFUNCTIONAL",
                "-DSIM",
                f"-I{_RTL_DIR}",
                "-o",
                str(vvp_path),
                *[str(s) for s in sources],
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0:
            raise RuntimeError(f"iverilog failed:\n{res.stdout}\n{res.stderr}")
    _MIXED_VVP_CACHE = vvp_path
    return vvp_path


def simulate_group_on_live_rtl(
    compiled: CompiledProtocol,
    tasks: Sequence[MixedLaneTask],
    pin_map: Dict[int, Dict[str, Any]],
) -> Dict[int, Dict[str, Any]]:
    """Simulate an admitted group on live frozen `5c15dbb` RTL and judge every active lane."""
    vvp_path = _get_mixed_vvp()

    # 1. Build Host SPI init sequence
    init_ops: List[Tuple[int, int]] = []
    init_ops.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
    init_ops.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))

    tdm_cfg, w0, w1 = D.pack_wheel(compiled.wheel)
    init_ops.append((D.csr_addr(D.TDM_WHEEL0), w0 & 0xFFFF))
    init_ops.append((D.csr_addr(D.TDM_WHEEL1), w1 & 0xFFFF))
    init_ops.append((D.csr_addr(D.TDM_CFG), tdm_cfg & 0xFFFF))

    for tid, tb in sorted(compiled.threads.items()):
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

    for pin_idx, en, tid, lane in compiled.pinsel:
        init_ops.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))

    for idx, lut, in_cfg, cfg in compiled.clcs:
        init_ops.append((D.clc_csr(idx, 0), lut & 0xFFFF))
        init_ops.append((D.clc_csr(idx, 1), in_cfg & 0xFFFF))
        init_ops.append((D.clc_csr(idx, 2), cfg & 0xFFFF))

    for csr_off, csr_val in getattr(compiled, "ext_csr_writes", ()):
        init_ops.append((D.csr_addr(csr_off), csr_val & 0xFFFF))

    # Preload TX FIFOs
    for e_idx, pinfo in sorted(pin_map.items()):
        tid = pinfo["tid"]
        for w in pinfo["tx_words"]:
            init_ops.append((D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF))

    # Start all active threads simultaneously
    init_ops.append((D.csr_addr(D.G_CTRL), compiled.thread_mask))

    # 2. Build picosecond external RX waveform (matching exact per-group start offsets!)
    r_off = random.Random(tasks[0].id)
    rx_offsets: Dict[int, float] = {
        e: r_off.uniform(0.0, 3000.0) for e, t in enumerate(tasks) if t.dir != "tx"
    }

    ui_val = 0
    uio_oe = 0
    uio_val = 0
    # Set initial idle levels at t_ps = 0
    for e_idx, pinfo in sorted(pin_map.items()):
        t = tasks[e_idx]
        idle_t = t.idle_in()
        for sub, gid in pinfo["in"].items():
            v = idle_t[sub]
            if gid >= 16:
                bit = gid - 16
                if v:
                    ui_val |= 1 << bit
                else:
                    ui_val &= ~(1 << bit)
            else:
                uio_oe |= 1 << gid
                if v:
                    uio_val |= 1 << gid
                else:
                    uio_val &= ~(1 << gid)

    raw_trans: List[Tuple[int, int, int]] = []  # (t_ps, gid, new_val)
    rx_last_edge_ns: Dict[int, float] = {}
    rx_stop_end_ns: Dict[int, float] = {}
    for e_idx, pinfo in sorted(pin_map.items()):
        t = tasks[e_idx]
        if t.dir == "tx" or not pinfo["in"]:
            continue
        t0_ns = 200.0 + rx_offsets[e_idx]
        w_ev = t.wave(t0_ns)
        if w_ev:
            rx_last_edge_ns[e_idx] = w_ev[-1][0]
        if t.fam == "reply":
            k_rate = 1.0 / (1.0 + t.err / 100.0)
            stop_end = t0_ns + (t.W + 2) * t.T * k_rate
            if w_ev:
                stop_end = max(stop_end, w_ev[-1][0], w_ev[0][0] + (t.W + 2) * t.T * k_rate)
            rx_stop_end_ns[e_idx] = stop_end
        for ts_ns, v_tup in w_ev:
            tps = max(1, int(round(ts_ns * 1000.0)))
            for sub, gid in pinfo["in"].items():
                raw_trans.append((tps, gid, v_tup[sub]))

    raw_trans.sort(key=lambda x: x[0])
    wave_lines: List[str] = [f"0 {ui_val:02x} {uio_oe:02x} {uio_val:02x}"]
    idx_t = 0
    while idx_t < len(raw_trans):
        cur_ps = raw_trans[idx_t][0]
        while idx_t < len(raw_trans) and raw_trans[idx_t][0] == cur_ps:
            _, gid, nv = raw_trans[idx_t]
            if gid >= 16:
                bit = gid - 16
                if nv:
                    ui_val |= 1 << bit
                else:
                    ui_val &= ~(1 << bit)
            else:
                if nv:
                    uio_val |= 1 << gid
                else:
                    uio_val &= ~(1 << gid)
            idx_t += 1
        wave_lines.append(f"{cur_ps} {ui_val:02x} {uio_oe:02x} {uio_val:02x}")

    # 3. Compute generous tail duration in clocks
    tail_ns = 0.0
    for e_idx, pinfo in pin_map.items():
        t = tasks[e_idx]
        if t.dir == "tx":
            tail_ns = max(tail_ns, 2.0 * (t.dur() + 12.0 * t.T) + 2000.0)
        elif t.fam == "reply":
            tail_ns = max(tail_ns, (3.0 * t.W + 24.0) * t.T + 2000.0)
        else:
            tail_ns = max(tail_ns, 6.0 * t.T + 1000.0)
    run_clks = max(300, int(math.ceil(tail_ns / CLK_NS)) + 200)

    # 4. Build readback sequence: for each active RX/reply lane, read T_CTRL then m words of T_RXDATA
    # (alternating T_CTRL + T_RXDATA so we know exact empty flag before each pop!)
    read_addrs: List[int] = []
    read_plan: List[Tuple[int, int]] = []  # (e_idx, m_words)
    for e_idx, pinfo in sorted(pin_map.items()):
        t = tasks[e_idx]
        if t.dir != "tx":
            tid = pinfo["tid"]
            read_plan.append((e_idx, t.m))
            for _ in range(t.m):
                read_addrs.append(D.thr_csr(tid, D.T_CTRL))
                read_addrs.append(D.thr_csr(tid, D.T_RXDATA))

    # 5. Execute `vvp`
    with tempfile.TemporaryDirectory(prefix="braavos_m312_") as tmp:
        tdir = Path(tmp)
        init_f = tdir / "init.txt"
        wave_f = tdir / "wave.txt"
        read_f = tdir / "read.txt"
        trace_f = tdir / "trace.txt"

        init_f.write_text("\n".join(f"{a:04x} {d:04x}" for a, d in init_ops) + "\n", encoding="utf-8")
        wave_f.write_text("\n".join(wave_lines) + "\n", encoding="utf-8")
        read_f.write_text("\n".join(f"{a:04x}" for a in read_addrs) + "\n", encoding="utf-8")

        res = subprocess.run(
            [
                "vvp",
                str(vvp_path),
                f"+INIT_FILE={init_f}",
                f"+WAVE_FILE={wave_f}",
                f"+READ_FILE={read_f}",
                f"+TRACE_FILE={trace_f}",
                f"+RUN_CLKS={run_clks}",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode != 0:
            raise RuntimeError(f"vvp failed:\n{res.stdout}\n{res.stderr}")

        wave_t0_rel_ns = 0.0
        reads: List[Tuple[int, int]] = []
        for line in res.stdout.splitlines():
            parts = line.strip().split()
            if not parts:
                continue
            if parts[0] == "EPOCH":
                for kv in parts[1:]:
                    k, v = kv.split("=")
                    if k == "wave_t0_rel_ps":
                        wave_t0_rel_ns = int(v) / 1000.0
            elif parts[0] == "READ" and len(parts) == 3:
                try:
                    rv = int(parts[2], 16)
                except ValueError:
                    rv = -1
                reads.append((int(parts[1], 16), rv))

        # Parse picosecond output trace: list of (t_ns, pin_vec_14, uio_oe_byte)
        trace_ev: List[Tuple[float, List[int], int]] = []
        if trace_f.exists():
            for line in trace_f.read_text(encoding="utf-8").splitlines():
                p = line.strip().split()
                if len(p) == 4:
                    t_ns = int(p[0]) / 1000.0
                    uout = int(p[1], 16)
                    oout = int(p[2], 16)
                    uoe = int(p[3], 16)
                    vec = [(uout >> b) & 1 for b in range(8)] + [(oout >> b) & 1 for b in range(6)]
                    trace_ev.append((t_ns, vec, uoe))

    # 6. Decode RX words per lane from readback stream
    rx_words_by_lane: Dict[int, List[int]] = {}
    r_pos = 0
    for e_idx, m_words in read_plan:
        ws: List[int] = []
        for _ in range(m_words):
            _, ctrl_val = reads[r_pos]
            _, data_val = reads[r_pos + 1]
            r_pos += 2
            # Bit 4 of T_CTRL is rxf_empty
            if ctrl_val >= 0 and not ((ctrl_val >> 4) & 1) and data_val >= 0:
                ws.append(data_val)
        rx_words_by_lane[e_idx] = ws

    # 7. Judge EVERY active lane against the exact external wire oracle
    verdicts: Dict[int, Dict[str, Any]] = {}
    for e_idx, pinfo in sorted(pin_map.items()):
        t = tasks[e_idx]
        why: Optional[str] = None
        fail_cat: Optional[str] = None
        first_edge_ns: Optional[float] = None
        reply_latency_ns: Optional[float] = None
        oe_ok = True

        # Check RX
        if t.dir != "tx":
            ws = rx_words_by_lane.get(e_idx, [])
            if len(ws) < t.m:
                why = f"rx short ({len(ws)}/{t.m} words)"
                fail_cat = "reply_rx_miss" if t.fam == "reply" else "rx_empty_or_short"
            else:
                got_bits = unpack_words_lsb(ws, t.W)
                if got_bits != t.bits:
                    why = "rx wrong"
                    fail_cat = "reply_rx_miss" if t.fam == "reply" else "rx_wrong_bits"

        # Check TX & OE
        if t.dir != "rx":
            O = pinfo["out"]
            # Check OE on any uio output pins after first trace sample post-config
            uio_out_pins = [gid for gid in O.values() if gid < 8]
            if uio_out_pins and len(trace_ev) > 1:
                # Ignore initial pre-start sample at t=0; require OE=1 once running
                later_oe = [uoe for ts, _, uoe in trace_ev[1:] if ts > 100.0]
                if later_oe:
                    for gid in uio_out_pins:
                        if not any((uoe >> gid) & 1 for uoe in later_oe):
                            oe_ok = False

            q = [O.get(0, 0), O.get(1, O.get(0, 0)), O.get(2, O.get(0, 0))]
            lane_ev = [(ts, [vec[p] for p in q]) for ts, vec, _ in trace_ev]
            d_e, c_e, d2_e = split_pin_edges(lane_ev, t.idle, t.fam[:4] == "sync")
            if len(d_e) >= 2:
                first_edge_ns = round(d_e[1][0], 2)
            elif len(c_e) >= 2:
                first_edge_ns = round(c_e[1][0], 2)

            if t.fam == "reply" and first_edge_ns is not None and e_idx in rx_stop_end_ns:
                request_stop_end_ns = wave_t0_rel_ns + rx_stop_end_ns[e_idx]
                reply_latency_ns = round(first_edge_ns - request_stop_end_ns, 2)

            if why is None:
                if not oe_ok:
                    why = "tx oe inactive"
                    fail_cat = "oe_violation"
                elif (
                    t.fam == "reply"
                    and reply_latency_ns is not None
                    and reply_latency_ns < 0.0
                ):
                    why = f"reply early ({reply_latency_ns:.1f} ns before stop bit end)"
                    fail_cat = "reply_early"
                else:
                    tx_why = t.strict(d_e, c_e, d2_e)
                    if tx_why is not None:
                        why = "tx " + tx_why
                        if t.fam == "reply":
                            fail_cat = "reply_tx_miss"
                        elif "STRICT" in tx_why:
                            fail_cat = "tx_strict_tail"
                        elif "timing" in tx_why or "period" in tx_why or "short" in tx_why:
                            fail_cat = "tx_timing_miss"
                        else:
                            fail_cat = "tx_levels_or_edges"

        verdicts[e_idx] = {
            "ok": why is None,
            "why": why,
            "fail_category": fail_cat,
            "first_edge_ns": first_edge_ns,
            "reply_latency_ns": reply_latency_ns,
            "oe_ok": oe_ok,
        }

    return verdicts


# =============================================================================
# Multi-Slot Wheel Candidate Generator for Optimal-Wheel Study
# =============================================================================
def generate_candidate_wheels(tasks: Sequence[MixedLaneTask], active_indices: Sequence[int]) -> List[List[int]]:
    """Build targeted asymmetric multi-slot wheels (L <= 8) prioritizing fastest active lanes."""
    k = len(active_indices)
    if k == 0:
        return []
    if k == 1:
        return [[0]]
    if k == 2:
        # Sort by shortest feature width
        order = sorted(range(2), key=lambda idx: tasks[active_indices[idx]].feat)
        f0, f1 = order[0], order[1]
        return [
            [0, 1],
            [f0, f1, f0],
            [f0, f0, f1, f0],
            [f0, f0, f0, f1, f0],
        ]
    if k == 3:
        order = sorted(range(3), key=lambda idx: tasks[active_indices[idx]].feat)
        f0, f1, f2 = order[0], order[1], order[2]
        return [
            [0, 1, 2],
            [f0, f1, f0, f2],
            [f0, f1, f0, f2, f0],
            [f0, f1, f2, f0, f1, f0],
            [f0, f1, f0, f2, f0, f1, f0],
        ]
    # k == 4: uniform + multi-slot wheels favoring fastest 1 or 2 lanes
    order = sorted(range(4), key=lambda idx: tasks[active_indices[idx]].feat)
    f0, f1, f2, f3 = order[0], order[1], order[2], order[3]
    return [
        [0, 1, 2, 3],
        [f0, f1, f0, f2, f3],
        [f0, f1, f0, f2, f0, f3],
        [f0, f1, f2, f0, f1, f3],
        [f0, f1, f0, f2, f0, f1, f0, f3],
        [f0, f1, f0, f2, f0, f3, f0, f1],
        [f0, f0, f1, f0, f2, f0, f3],
    ]


# =============================================================================
# Mode Evaluation Engine (Whole-Group Strict + Resilient Subset + Live RTL)
# =============================================================================
def compile_subset_mode(
    tasks: Sequence[MixedLaneTask],
    active_indices: Sequence[int],
    *,
    group_name: str,
    superopt: bool,
    opt_wheel: bool,
    strict_rate_tol_pct: Optional[float] = None,
    abs_edge: bool = False,
) -> Dict[str, Any]:
    """Attempt to compile `active_indices` together into one `CompiledProtocol`."""
    trans = translate_group_to_bproto(tasks, active_indices, group_name=group_name)
    if not trans["ok"]:
        return {
            "admitted": False,
            "stage": "unsupported_lowering",
            "error_category": "unsupported_lowering",
            "error": str(trans["lowering_issues"]),
            "trans": trans,
            "compiled": None,
        }

    so_cfg = SuperoptConfig(abs_edge=True) if abs_edge else None
    eff_superopt = bool(superopt or abs_edge)

    # Try automatic wheel first
    last_exc: Optional[Exception] = None
    try:
        cp = compile_protocol(
            trans["source"],
            filename=f"{group_name}.bproto",
            strict_rate_tol_pct=strict_rate_tol_pct,
            superopt=eff_superopt,
            superopt_config=so_cfg,
        )
        return {
            "admitted": True,
            "stage": "admitted",
            "error_category": None,
            "error": None,
            "trans": trans,
            "compiled": cp,
            "wheel": list(cp.wheel),
        }
    except Exception as exc:
        last_exc = exc

    # If opt_wheel enabled, try targeted multi-slot asymmetric wheels favoring faster lanes
    if opt_wheel:
        for wh in generate_candidate_wheels(tasks, active_indices):
            try:
                cp = compile_protocol(
                    trans["source"],
                    filename=f"{group_name}.bproto",
                    wheel_override=wh,
                    strict_rate_tol_pct=strict_rate_tol_pct,
                    superopt=eff_superopt,
                    superopt_config=so_cfg,
                )
                return {
                    "admitted": True,
                    "stage": "admitted",
                    "error_category": None,
                    "error": None,
                    "trans": trans,
                    "compiled": cp,
                    "wheel": list(cp.wheel),
                }
            except Exception as exc:
                last_exc = exc

    assert last_exc is not None
    return {
        "admitted": False,
        "stage": "compiler_refusal",
        "error_category": categorize_compiler_error(last_exc),
        "error": str(last_exc),
        "trans": trans,
        "compiled": None,
    }


def evaluate_one_group(
    g_rec: Dict[str, Any],
    *,
    mode_name: str,
    superopt: bool,
    opt_wheel: bool,
    strict_rate_tol_pct: Optional[float] = None,
    abs_edge: bool = False,
) -> Dict[str, Any]:
    """Compile and live-RTL-verify one 4-lane group (both whole-group and resilient subset)."""
    tasks: List[MixedLaneTask] = g_rec["tasks"]
    gname = f"G_{g_rec['seed_name']}_{g_rec['group']}"

    # 1. Whole-group 4-lane attempt
    full = compile_subset_mode(
        tasks,
        [0, 1, 2, 3],
        group_name=gname,
        superopt=superopt,
        opt_wheel=opt_wheel,
        strict_rate_tol_pct=strict_rate_tol_pct,
        abs_edge=abs_edge,
    )

    lane_outcomes: List[Dict[str, Any]] = []
    whole_group_admitted = full["admitted"]
    active_compiled: Optional[CompiledProtocol] = full["compiled"]
    active_pin_map: Dict[int, Dict[str, Any]] = full["trans"]["pin_map"]
    admitted_indices: List[int] = [0, 1, 2, 3] if whole_group_admitted else []
    refused_reasons: Dict[int, Tuple[str, str]] = {}

    if not whole_group_admitted:
        # Resilient subset admission: test each lane individually first (under a 4-slot
        # or optimal wheel) to diagnose the exact refusing lane(s), then compile the
        # feasible subset together simultaneously on the chip!
        cand_ok: List[int] = []
        for e_idx in range(4):
            solo = compile_subset_mode(
                tasks,
                [e_idx],
                group_name=f"{gname}_solo{e_idx}",
                superopt=superopt,
                opt_wheel=opt_wheel,
                strict_rate_tol_pct=strict_rate_tol_pct,
                abs_edge=abs_edge,
            )
            if solo["admitted"]:
                cand_ok.append(e_idx)
            else:
                refused_reasons[e_idx] = (solo["error_category"], solo["error"])

        # Try compiling the feasible subset together; if joint wheel contention refuses,
        # greedily drop the fastest refusing lane until the subset compiles together.
        subset = list(cand_ok)
        while subset:
            sub_res = compile_subset_mode(
                tasks,
                subset,
                group_name=f"{gname}_sub",
                superopt=superopt,
                opt_wheel=opt_wheel,
                strict_rate_tol_pct=strict_rate_tol_pct,
                abs_edge=abs_edge,
            )
            if sub_res["admitted"]:
                active_compiled = sub_res["compiled"]
                active_pin_map = sub_res["trans"]["pin_map"]
                admitted_indices = list(subset)
                break
            # Find which lane in `subset` triggered the error (parse thread name if present)
            m_lane = re.search(r"lane(\d+)_", sub_res["error"] or "")
            if m_lane and int(m_lane.group(1)) in subset:
                drop = int(m_lane.group(1))
            else:
                # Drop fastest remaining lane (highest slot pressure)
                drop = min(subset, key=lambda idx: tasks[idx].feat)
            subset.remove(drop)
            refused_reasons[drop] = (sub_res["error_category"], sub_res["error"])

    # 2. Live Frozen RTL (`iverilog`) Simulation of all admitted lanes together!
    rtl_verdicts: Dict[int, Dict[str, Any]] = {}
    if active_compiled is not None and admitted_indices:
        rtl_verdicts = simulate_group_on_live_rtl(active_compiled, tasks, active_pin_map)

    for e_idx, t in enumerate(tasks):
        if e_idx in rtl_verdicts:
            rv = rtl_verdicts[e_idx]
            status = "pass" if rv["ok"] else "rtl_fail"
            lane_outcomes.append(
                {
                    "engine": e_idx,
                    "id": t.id,
                    "fam": t.fam,
                    "dir": t.dir,
                    "shortest_ns": round(t.feat, 1),
                    "T_ns": round(t.T, 1),
                    "status": status,
                    "ok": rv["ok"],
                    "category": None if rv["ok"] else rv["fail_category"],
                    "detail": rv["why"],
                    "first_edge_ns": rv["first_edge_ns"],
                    "reply_latency_ns": rv["reply_latency_ns"],
                    "oe_ok": rv["oe_ok"],
                }
            )
        else:
            cat, msg = refused_reasons.get(
                e_idx, (full["error_category"] or "compiler_refusal", full["error"] or "")
            )
            st = "unsupported_lowering" if cat == "unsupported_lowering" else "compiler_refusal"
            lane_outcomes.append(
                {
                    "engine": e_idx,
                    "id": t.id,
                    "fam": t.fam,
                    "dir": t.dir,
                    "shortest_ns": round(t.feat, 1),
                    "T_ns": round(t.T, 1),
                    "status": st,
                    "ok": False,
                    "category": cat,
                    "detail": (msg or "")[:200],
                    "first_edge_ns": None,
                    "reply_latency_ns": None,
                    "oe_ok": None,
                }
            )

    lanes_passed = sum(1 for lo in lane_outcomes if lo["ok"])
    group_pass = whole_group_admitted and (lanes_passed == 4)
    return {
        "seed": g_rec["seed"],
        "seed_name": g_rec["seed_name"],
        "group": g_rec["group"],
        "mode": mode_name,
        "whole_group_admitted": whole_group_admitted,
        "whole_group_error_category": full["error_category"],
        "whole_group_error": (full["error"] or "")[:220] if not whole_group_admitted else None,
        "admitted_lanes": len(admitted_indices),
        "wheel": list(active_compiled.wheel) if active_compiled is not None else None,
        "lanes_passed": lanes_passed,
        "group_pass": group_pass,
        "lanes": lane_outcomes,
    }


def summarize_mode(mode_name: str, group_results: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """Aggregate group/lane passes, refusals, RTL failures, per-family breakdown, and bottlenecks."""
    n_groups = len(group_results)
    n_lanes = n_groups * 4
    groups_admitted_full = sum(1 for g in group_results if g["whole_group_admitted"])
    groups_passed = sum(1 for g in group_results if g["group_pass"])

    lowering_fails = Counter()
    compiler_refusals = Counter()
    rtl_failures = Counter()
    whole_group_refusals = Counter()
    by_family: Dict[str, Dict[str, int]] = defaultdict(
        lambda: {"total": 0, "admitted": 0, "passed": 0, "refused": 0, "rtl_fail": 0}
    )
    by_fam_dir: Dict[str, Dict[str, int]] = defaultdict(
        lambda: {"total": 0, "admitted": 0, "passed": 0, "refused": 0, "rtl_fail": 0}
    )

    lanes_admitted = 0
    lanes_passed = 0
    lanes_lowering_fail = 0
    lanes_refused = 0
    lanes_rtl_fail = 0
    reply_latencies: List[float] = []
    first_edges: List[float] = []

    for g in group_results:
        if not g["whole_group_admitted"]:
            whole_group_refusals[g["whole_group_error_category"] or "unknown"] += 1
        for lo in g["lanes"]:
            fam = lo["fam"]
            fdir = f"{fam}_{lo['dir']}"
            by_family[fam]["total"] += 1
            by_fam_dir[fdir]["total"] += 1
            if lo["status"] == "pass":
                lanes_admitted += 1
                lanes_passed += 1
                by_family[fam]["admitted"] += 1
                by_family[fam]["passed"] += 1
                by_fam_dir[fdir]["admitted"] += 1
                by_fam_dir[fdir]["passed"] += 1
            elif lo["status"] == "rtl_fail":
                lanes_admitted += 1
                lanes_rtl_fail += 1
                rtl_failures[lo["category"] or "rtl_other"] += 1
                by_family[fam]["admitted"] += 1
                by_family[fam]["rtl_fail"] += 1
                by_fam_dir[fdir]["admitted"] += 1
                by_fam_dir[fdir]["rtl_fail"] += 1
            elif lo["status"] == "unsupported_lowering":
                lanes_lowering_fail += 1
                lowering_fails[lo["category"] or "unsupported_lowering"] += 1
                by_family[fam]["refused"] += 1
                by_fam_dir[fdir]["refused"] += 1
            else:
                lanes_refused += 1
                compiler_refusals[lo["category"] or "other_refusal"] += 1
                by_family[fam]["refused"] += 1
                by_fam_dir[fdir]["refused"] += 1

            if lo["reply_latency_ns"] is not None:
                reply_latencies.append(lo["reply_latency_ns"])
            if lo["first_edge_ns"] is not None:
                first_edges.append(lo["first_edge_ns"])

    return {
        "mode": mode_name,
        "groups_total": n_groups,
        "groups_admitted_4of4": groups_admitted_full,
        "groups_passed_4of4_rtl": groups_passed,
        "lanes_total": n_lanes,
        "lanes_unsupported_lowering": lanes_lowering_fail,
        "lanes_compiler_refused": lanes_refused,
        "lanes_admitted_rtl": lanes_admitted,
        "lanes_rtl_failed": lanes_rtl_fail,
        "lanes_passed_rtl": lanes_passed,
        "whole_group_refusal_causes": dict(whole_group_refusals.most_common()),
        "lane_lowering_causes": dict(lowering_fails.most_common()),
        "lane_compiler_refusal_causes": dict(compiler_refusals.most_common()),
        "lane_rtl_failure_causes": dict(rtl_failures.most_common()),
        "by_family": {k: dict(v) for k, v in sorted(by_family.items())},
        "by_fam_dir": {k: dict(v) for k, v in sorted(by_fam_dir.items())},
        "reply_latency_ns_median": round(sorted(reply_latencies)[len(reply_latencies) // 2], 1)
        if reply_latencies
        else None,
        "first_edge_ns_median": round(sorted(first_edges)[len(first_edges) // 2], 1)
        if first_edges
        else None,
    }


def _eval_group_worker(
    args: Tuple[Dict[str, Any], str, bool, bool, Optional[float], bool]
) -> Dict[str, Any]:
    g_rec, mname, so_flag, ow_flag, strict_tol, ae_flag = args
    return evaluate_one_group(
        g_rec,
        mode_name=mname,
        superopt=so_flag,
        opt_wheel=ow_flag,
        strict_rate_tol_pct=strict_tol,
        abs_edge=ae_flag,
    )


def run_benchmark(
    *,
    workers: int = 4,
    modes: Sequence[str] = ("default", "superopt", "superopt_optwheel"),
    strict_rate_tol_pct: Optional[float] = None,
    suite: str = "fast",
) -> Dict[str, Any]:
    """Run the 40-group fast (160 lanes) or 80-group slow (320 lanes) mixed benchmark."""
    if suite == "slow":
        groups, sha = generate_80_slow_groups()
        n_grp_tot = len(groups)
        n_lane_tot = n_grp_tot * 4
        seeds_used = list(SLOW_BENCH_SEEDS)
        title = "80-Group Slow Mixed 4-Lane Benchmark Suite (Native .bproto + Live Frozen RTL)"
    else:
        groups, sha = generate_40_groups()
        n_grp_tot = len(groups)
        n_lane_tot = n_grp_tot * 4
        seeds_used = list(BENCH_SEEDS)
        title = "40-Group Mixed 4-Lane Benchmark Suite (Native .bproto + Live Frozen RTL)"

    # Pre-compile vvp once before spawning worker processes
    _get_mixed_vvp()

    mode_defs = {
        "default": (False, False, False),
        "superopt": (True, False, False),
        "superopt_optwheel": (True, True, False),
        "abs_edge": (True, False, True),
        "abs_edge_optwheel": (True, True, True),
    }

    all_summaries: Dict[str, Any] = {}
    all_details: Dict[str, Any] = {}

    for mname in modes:
        so_flag, ow_flag, ae_flag = mode_defs[mname]
        t0 = time.perf_counter()
        job_args = [(g, mname, so_flag, ow_flag, strict_rate_tol_pct, ae_flag) for g in groups]

        if workers > 1:
            with ProcessPoolExecutor(max_workers=workers) as pool:
                g_res = list(pool.map(_eval_group_worker, job_args))
        else:
            g_res = [_eval_group_worker(a) for a in job_args]

        dt = time.perf_counter() - t0
        summ = summarize_mode(mname, g_res)
        summ["elapsed_s"] = round(dt, 2)
        all_summaries[mname] = summ
        all_details[mname] = g_res

        print(
            f"\n[{suite}/{mname}] ({dt:.1f}s) "
            f"Groups 4/4: admitted={summ['groups_admitted_4of4']}/{n_grp_tot}, "
            f"RTL_PASS={summ['groups_passed_4of4_rtl']}/{n_grp_tot} | "
            f"Lanes: lower_fail={summ['lanes_unsupported_lowering']}, "
            f"comp_refused={summ['lanes_compiler_refused']}, "
            f"admitted={summ['lanes_admitted_rtl']}/{n_lane_tot}, "
            f"rtl_fail={summ['lanes_rtl_failed']}, "
            f"RTL_PASS={summ['lanes_passed_rtl']}/{n_lane_tot}",
            flush=True,
        )
        print(f"  Whole-group refusal causes: {summ['whole_group_refusal_causes']}", flush=True)
        print(f"  Lane compiler refusals:     {summ['lane_compiler_refusal_causes']}", flush=True)
        print(f"  Lane RTL failure causes:    {summ['lane_rtl_failure_causes']}", flush=True)
        fam_str = " | ".join(
            f"{k}:{v['passed']}/{v['total']}" for k, v in summ["by_family"].items()
        )
        print(f"  By family (RTL pass/tot):   {fam_str}", flush=True)

    return {
        "benchmark": title,
        "suite": suite,
        "clock_hz": CLOCK_HZ,
        "seeds": seeds_used,
        "groups_per_seed": GROUPS_PER_SEED,
        "descriptor_sha256": sha,
        "descriptor_sha256_verified": (sha == EXPECTED_DESCRIPTOR_SHA256) if suite == "fast" else True,
        "strict_rate_tol_pct": strict_rate_tol_pct,
        "summaries": all_summaries,
        "groups": all_details,
    }


def verify_message_independence(
    *,
    superopt: bool = True,
    abs_edge: bool = True,
) -> Dict[str, Any]:
    """Verify all 8 protocol families compile to bit-identical VLIW `words32` when every
    payload bit (`bits` and reply `ans`) is inverted (0 message bits baked into program).
    """
    import copy

    groups, _ = generate_80_slow_groups()
    reps: Dict[Tuple[str, str], MixedLaneTask] = {}
    for g in groups:
        for t in g["tasks"]:
            key = (t.fam, t.dir)
            if key not in reps:
                reps[key] = t
        if len(reps) >= 15:
            break

    so_cfg = SuperoptConfig(abs_edge=True) if abs_edge else None
    eff_superopt = bool(superopt or abs_edge)
    results: Dict[str, Dict[str, Any]] = {}
    families_ok: Dict[str, bool] = {f: True for f in FAMILIES}

    for (fam, direction), task in sorted(reps.items()):
        t_orig = copy.deepcopy(task)
        t_inv = copy.deepcopy(task)
        t_inv.bits = [1 - b for b in t_inv.bits]
        if hasattr(t_inv, "ans"):
            t_inv.ans = [1 - b for b in t_inv.ans]

        tr0 = translate_group_to_bproto([t_orig], [0], group_name=f"MsgIndep_{fam}_{direction}")
        tr1 = translate_group_to_bproto([t_inv], [0], group_name=f"MsgIndep_{fam}_{direction}")
        if not (tr0["ok"] and tr1["ok"]):
            raise RuntimeError(f"Lowering failed for {fam}/{direction}: {tr0['lowering_issues']} {tr1['lowering_issues']}")

        cp0 = compile_protocol(
            tr0["source"],
            filename=f"MsgIndep_{fam}_{direction}.bproto",
            superopt=eff_superopt,
            superopt_config=so_cfg,
        )
        cp1 = compile_protocol(
            tr1["source"],
            filename=f"MsgIndep_{fam}_{direction}.bproto",
            superopt=eff_superopt,
            superopt_config=so_cfg,
        )
        src_same = tr0["source"] == tr1["source"]
        w0 = list(cp0.threads[0].words32)
        w1 = list(cp1.threads[0].words32)
        words_same = w0 == w1
        tx0 = list(tr0["pin_map"][0]["tx_words"])
        tx1 = list(tr1["pin_map"][0]["tx_words"])
        fifo_changed = (tx0 != tx1) if direction != "rx" else True
        ok = src_same and words_same and fifo_changed
        if not ok:
            families_ok[fam] = False
        results[f"{fam}_{direction}"] = {
            "ok": ok,
            "src_identical": src_same,
            "words32_identical": words_same,
            "insn_count": len(w0),
            "tx_fifo_words_changed": fifo_changed,
        }

    all_ok = all(families_ok.values()) and len(families_ok) == len(FAMILIES) and all(
        v["ok"] for v in results.values()
    )
    return {
        "ok": all_ok,
        "families_passed": sum(1 for v in families_ok.values() if v),
        "families_total": len(FAMILIES),
        "pairs_passed": sum(1 for v in results.values() if v["ok"]),
        "pairs_total": len(results),
        "by_family": families_ok,
        "by_fam_dir": results,
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Run the 40-Group Fast or 80-Group Slow Mixed 4-Lane Benchmark Suite on live frozen RTL."
    )
    ap.add_argument("--out", default=None, help="Write full JSON results to file")
    ap.add_argument("--workers", type=int, default=4, help="Parallel simulation workers")
    ap.add_argument(
        "--suite",
        choices=("fast", "slow"),
        default="fast",
        help="Benchmark suite: fast (40 groups / 160 lanes) or slow (80 groups / 320 lanes, shortest_ns >= 150 ns)",
    )
    ap.add_argument(
        "--modes",
        default="default,superopt,superopt_optwheel",
        help="Comma-separated modes: default,superopt,superopt_optwheel,abs_edge,abs_edge_optwheel",
    )
    ap.add_argument(
        "--strict-rate-tol",
        type=float,
        default=None,
        help="Optional strict_rate_tol_pct (default: None)",
    )
    ap.add_argument(
        "--verify-msg-indep",
        action="store_true",
        help="Run the 8-family message-independence self-check and exit",
    )
    args = ap.parse_args(argv)

    if args.verify_msg_indep:
        res = verify_message_independence(superopt=True, abs_edge=True)
        print(json.dumps(res, indent=2))
        return 0 if res["ok"] else 1

    modes = [m.strip() for m in args.modes.split(",") if m.strip()]
    report = run_benchmark(
        workers=args.workers,
        modes=modes,
        strict_rate_tol_pct=args.strict_rate_tol,
        suite=args.suite,
    )
    if args.out:
        out_p = Path(args.out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"\nWrote JSON report: {out_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
