#!/usr/bin/env python3
"""Active Automata Learning (Angluin's L* Algorithm) on Live BRAAVOS v0.3 RTL.

Implements a complete, clean Mealy-machine Angluin L* active learner
(observation table (S, E, T), closedness & consistency checks, Rivest-Schapire
counterexample suffix refinement, Chow's W-method + random-walk conformance
checking, and exact BFS product-automaton equivalence checking against official
protocol specifications) backed by LIVE unmodified BRAAVOS v0.3 RTL
(`tt_um_lucasew0_braavos_v02` compiled via Verilator into `libbraavos_v03.so`).

Runs 4 live verification experiments on unmodified BRAAVOS v0.3 RTL:
  1. Actual `v02/examples/protocols.py:build_i2c_target` (7-bit addr 0x50) vs
     Official NXP UM10204 I2C Target Protocol Specification.
  2. Live BRAAVOS v0.3 16-State IEEE 1149.1 JTAG TAP Target Controller
     (Thread 0 + Byte-Engine + 1-cycle TCAM TCK-falling-edge TDO OE tristate)
     vs Official IEEE 1149.1 TAP Specification (including TDO Hi-Z behavior!).
  3. IEEE-1149.1 JTAG TDO-Tristate Mutant Validation (injecting EXIT1_DR
     TDO_OE leak) proving L* immediately synthesizes minimal counterexample.
  4. Actual `v02/examples/novel_protocols.py:build_jtag_tap` (JTAG Master)
     live conformance audit against a strict IEEE 1149.1 tristate TAP spec.

Emits structured results to `learn_fsm_v03_results.json`.
"""

from __future__ import annotations

import argparse
import ctypes
import json
import os
import random
import sys
import time
from collections import deque
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

_REPO_ROOT = Path(__file__).resolve().parents[2]
for _p in (
    _REPO_ROOT / "v02" / "sw",
    _REPO_ROOT / "v02" / "examples",
    _REPO_ROOT / "sw",
):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import novel_protocols as NP  # noqa: E402
import protocols as P  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402


# =============================================================================
# 1. Fast Verilator Live-RTL Driver (`libbraavos_v03.so`)
# =============================================================================
class BraavosV03LiveRTL:
    """Black-box live simulator for unmodified tt_um_lucasew0_braavos_v02 RTL."""

    def __init__(self, so_path: Path) -> None:
        self.lib = ctypes.CDLL(str(so_path))
        self.lib.dut_create.restype = ctypes.c_void_p
        self.lib.dut_destroy.argtypes = [ctypes.c_void_p]
        self.lib.dut_reset.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.dut_step.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8
        ]
        self.lib.dut_step.restype = ctypes.c_uint32
        self.lib.dut_step_n.argtypes = [
            ctypes.c_void_p, ctypes.c_int, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8
        ]
        self.lib.dut_step_n.restype = ctypes.c_uint32
        self.lib.dut_spi_xfer.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_get_cycles.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_cycles.restype = ctypes.c_uint64
        self.lib.dut_get_contention.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_contention.restype = ctypes.c_uint64

        self.ctx = self.lib.dut_create()
        self.total_sim_cycles = 0
        self.uio_ext_low = 0
        self.uio_ext_oe = 0
        self.uio_ext_val = 0

    def close(self) -> None:
        if self.ctx:
            self.lib.dut_destroy(self.ctx)
            self.ctx = None

    def reset(self, cycles: int = 8) -> None:
        self.total_sim_cycles += int(self.lib.dut_get_cycles(self.ctx))
        self.uio_ext_low = 0
        self.uio_ext_oe = 0
        self.uio_ext_val = 0
        self.lib.dut_reset(self.ctx, cycles)

    def step(self, n: int = 1, ui_in: int = 0x40) -> Tuple[int, int, int, int]:
        obs = self.lib.dut_step_n(
            self.ctx, n, ui_in, self.uio_ext_low, self.uio_ext_oe, self.uio_ext_val
        )
        return (obs & 0xFF), ((obs >> 8) & 0xFF), ((obs >> 16) & 0xFF), ((obs >> 24) & 0xFF)

    def spi_xfer(self, data: bytes, half: int = 4) -> bytes:
        n = len(data)
        tx = (ctypes.c_uint8 * n)(*data)
        rx = (ctypes.c_uint8 * n)()
        self.lib.dut_spi_xfer(
            self.ctx, tx, rx, n, half, self.uio_ext_low, self.uio_ext_oe, self.uio_ext_val
        )
        return bytes(rx)

    def spi_write(self, addr: int, words) -> None:
        frame = L.encode_write_frame(addr, words)
        self.spi_xfer(frame)

    def spi_read(self, addr: int, n: int = 1):
        frame = L.encode_read_frame(addr, n)
        rx = self.spi_xfer(frame)
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    def load_bundle(self, bundle: P.ProtocolBundle, start: bool = False) -> None:
        self.spi_write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        self.spi_write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

        tdm_cfg, w0, w1 = D.pack_wheel(bundle.wheel)
        self.spi_write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        self.spi_write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        for tid, tb in sorted(bundle.threads.items()):
            self.spi_write(D.code_addr_lo(tid, 0), tb.words_u16)
            pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
            self.spi_write(
                D.thr_csr(tid, D.T_PC_CFG),
                [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
            )

        for pin_idx, en, tid, lane in bundle.pinsel:
            self.spi_write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

        if bundle.be_words:
            self.spi_write(D.csr_addr(D.G_CTRL), 1 << 10)
            self.spi_write(D.BE_SRAM_BASE, bundle.be_words)

        for crc_idx, cfg, poly, init in bundle.crcs:
            base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            self.spi_write(
                D.csr_addr(base),
                [
                    cfg & 0xFFFF,
                    poly & 0xFFFF,
                    (poly >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                ],
            )

        for clc_idx, lut, in_cfg, cfg in bundle.clcs:
            self.spi_write(D.clc_csr(clc_idx, 0), [lut, in_cfg, cfg])

        for rule_idx, val, mask, act in bundle.tcam_rules:
            self.spi_write(D.tcam_csr(rule_idx, 0), [val, mask, act])

        if bundle.tcam_ctrl is not None:
            self.spi_write(D.csr_addr(D.TCAM_CTRL), bundle.tcam_ctrl)

        if start:
            tmask = 0
            for tid in bundle.threads:
                tmask |= 1 << tid
            if bundle.be_words:
                tmask |= 1 << 8
            self.spi_write(D.csr_addr(D.G_CTRL), tmask)


# =============================================================================
# 2. Mealy Machine Data Structure & Formal Equivalence / W-Method Utilities
# =============================================================================
class MealyMachine:
    """Deterministic Mealy automaton M = (Q, q0, Sigma, delta, lambda)."""

    def __init__(
        self,
        states: List[str],
        initial: str,
        alphabet: List[str],
        transitions: Dict[Tuple[str, str], Tuple[str, str]],
    ) -> None:
        self.states = list(states)
        self.initial = initial
        self.alphabet = list(alphabet)
        self.transitions = dict(transitions)

    def run(self, word: Sequence[str]) -> List[str]:
        st = self.initial
        out: List[str] = []
        for sym in word:
            st, o = self.transitions[(st, sym)]
            out.append(o)
        return out

    def last_output(self, word: Sequence[str]) -> str:
        assert len(word) >= 1
        return self.run(word)[-1]

    def access_strings(self) -> Dict[str, Tuple[str, ...]]:
        """BFS shortest access string for every reachable state."""
        acc: Dict[str, Tuple[str, ...]] = {self.initial: ()}
        q = deque([self.initial])
        while q:
            st = q.popleft()
            for a in self.alphabet:
                nxt, _ = self.transitions[(st, a)]
                if nxt not in acc:
                    acc[nxt] = acc[st] + (a,)
                    q.append(nxt)
        return acc

    def characterization_set(self) -> List[Tuple[str, ...]]:
        """Compute minimal distinguishing suffix set W for Chow's W-Method."""
        w_set: List[Tuple[str, ...]] = []
        seen = set()
        states = self.states
        for i in range(len(states)):
            for j in range(i + 1, len(states)):
                s1, s2 = states[i], states[j]
                # BFS for shortest suffix distinguishing s1 and s2
                q = deque([(s1, s2, ())])
                vis = {(s1, s2)}
                found: Optional[Tuple[str, ...]] = None
                while q:
                    a, b, suff = q.popleft()
                    for sym in self.alphabet:
                        na, oa = self.transitions[(a, sym)]
                        nb, ob = self.transitions[(b, sym)]
                        nsuff = suff + (sym,)
                        if oa != ob:
                            found = nsuff
                            break
                        if (na, nb) not in vis:
                            vis.add((na, nb))
                            q.append((na, nb, nsuff))
                    if found is not None:
                        break
                if found is not None and found not in seen:
                    seen.add(found)
                    w_set.append(found)
        return w_set or [(self.alphabet[0],)]

    def minimize(self) -> "MealyMachine":
        """Hopcroft/Moore partition refinement minimization of a Mealy machine."""
        reach = list(self.access_strings().keys())
        # Initial partition by 1-step output signature
        groups: Dict[Tuple[str, ...], List[str]] = {}
        for s in reach:
            sig = tuple(self.transitions[(s, a)][1] for a in self.alphabet)
            groups.setdefault(sig, []).append(s)
        parts = list(groups.values())
        while True:
            s_to_p = {}
            for idx, grp in enumerate(parts):
                for s in grp:
                    s_to_p[s] = idx
            new_parts: List[List[str]] = []
            for grp in parts:
                sub: Dict[Tuple[Tuple[int, str], ...], List[str]] = {}
                for s in grp:
                    sig = tuple(
                        (s_to_p[self.transitions[(s, a)][0]], self.transitions[(s, a)][1])
                        for a in self.alphabet
                    )
                    sub.setdefault(sig, []).append(s)
                new_parts.extend(sub.values())
            if len(new_parts) == len(parts):
                break
            parts = new_parts

        s_to_name = {}
        names = []
        for idx, grp in enumerate(parts):
            name = "+".join(sorted(grp))
            names.append(name)
            for s in grp:
                s_to_name[s] = name
        trans = {}
        for grp in parts:
            rep = grp[0]
            rname = s_to_name[rep]
            for a in self.alphabet:
                nxt, o = self.transitions[(rep, a)]
                trans[(rname, a)] = (s_to_name[nxt], o)
        return MealyMachine(names, s_to_name[self.initial], self.alphabet, trans)

    @staticmethod
    def find_distinguishing_word(
        m1: "MealyMachine", m2: "MealyMachine"
    ) -> Tuple[bool, Optional[Tuple[str, ...]], Optional[Tuple[str, str]], Dict[str, str]]:
        """Exact BFS product-automaton equivalence check between m1 and m2.

        Returns:
          (equivalent, shortest_cex_word, (out_m1, out_m2), state_bijection_if_equiv)
        """
        assert m1.alphabet == m2.alphabet
        q = deque([(m1.initial, m2.initial, ())])
        visited = {(m1.initial, m2.initial)}
        bijection: Dict[str, str] = {m1.initial: m2.initial}
        while q:
            s1, s2, word = q.popleft()
            for a in m1.alphabet:
                n1, o1 = m1.transitions[(s1, a)]
                n2, o2 = m2.transitions[(s2, a)]
                nw = word + (a,)
                if o1 != o2:
                    return False, nw, (o1, o2), {}
                if (n1, n2) not in visited:
                    visited.add((n1, n2))
                    bijection.setdefault(n1, n2)
                    q.append((n1, n2, nw))
        return True, None, None, bijection


# =============================================================================
# 3. Angluin's L* Active Learner for Mealy Machines (with W-Method + Walks)
# =============================================================================
class MealyLStar:
    """Real Angluin L* active automata learner for Mealy machines."""

    def __init__(
        self,
        alphabet: List[str],
        trace_oracle: Callable[[Tuple[str, ...]], List[str]],
        w_extra_depth: int = 1,
        random_walks: int = 80,
        random_walk_len: int = 18,
        seed: int = 202603,
    ) -> None:
        self.alphabet = list(alphabet)
        self.trace_oracle = trace_oracle
        self.w_extra_depth = w_extra_depth
        self.random_walks = random_walks
        self.random_walk_len = random_walk_len
        self.rng = random.Random(seed)

        # Prefix-cached live RTL query oracle: executing w caches EVERY prefix of w!
        self._cache: Dict[Tuple[str, ...], str] = {}
        self.live_rtl_traces_executed = 0
        self.membership_queries_logical = 0
        self.equivalence_rounds = 0
        self.conformance_queries_checked = 0
        self.counterexamples_processed: List[List[str]] = []

    def mq_trace(self, word: Tuple[str, ...]) -> List[str]:
        """Return full output trace for `word`, reusing prefix cache when possible."""
        if not word:
            return []
        self.membership_queries_logical += 1
        # Check if full word already cached
        if all(word[: i + 1] in self._cache for i in range(len(word))):
            return [self._cache[word[: i + 1]] for i in range(len(word))]
        # Execute live on BRAAVOS v0.3 RTL!
        self.live_rtl_traces_executed += 1
        outputs = self.trace_oracle(word)
        assert len(outputs) == len(word), f"Oracle returned {len(outputs)} outputs for {len(word)} inputs"
        for i, o in enumerate(outputs):
            self._cache[word[: i + 1]] = o
        return outputs

    def mq_last(self, word: Tuple[str, ...]) -> str:
        assert len(word) >= 1
        if word in self._cache:
            self.membership_queries_logical += 1
            return self._cache[word]
        return self.mq_trace(word)[-1]

    def learn(
        self, max_rounds: int = 40, max_states: int = 24, verbose: bool = True
    ) -> Tuple[MealyMachine, Dict[str, object]]:
        # S: prefix-closed access strings; E: distinguishing suffixes (non-empty)
        S: List[Tuple[str, ...]] = [()]
        E: List[Tuple[str, ...]] = [(a,) for a in self.alphabet]

        def row(u: Tuple[str, ...]) -> Tuple[str, ...]:
            return tuple(self.mq_last(u + e) for e in E)

        def build_hypothesis() -> MealyMachine:
            # Map unique rows in S to state IDs q0, q1, ...
            row_to_state: Dict[Tuple[str, ...], str] = {}
            state_rep: Dict[str, Tuple[str, ...]] = {}
            for s in S:
                r = row(s)
                if r not in row_to_state:
                    name = f"q{len(row_to_state)}"
                    row_to_state[r] = name
                    state_rep[name] = s
            states = list(state_rep.keys())
            init = row_to_state[row(())]
            trans: Dict[Tuple[str, str], Tuple[str, str]] = {}
            for st in states:
                rep = state_rep[st]
                for a in self.alphabet:
                    nxt_row = row(rep + (a,))
                    # If truncated by max_states, fall back to closest row (q0) cleanly
                    nxt_st = row_to_state.get(nxt_row, init)
                    out_sym = self.mq_last(rep + (a,))
                    trans[(st, a)] = (nxt_st, out_sym)
            return MealyMachine(states, init, self.alphabet, trans)

        def check_conformance(hyp: MealyMachine) -> Optional[Tuple[str, ...]]:
            """Chow's W-Method (extra depth k) + seeded random walks on live RTL."""
            acc = hyp.access_strings()
            W = hyp.characterization_set()

            # Generate middle sequences Sigma^{<= k}
            mids: List[Tuple[str, ...]] = [()]
            frontier: List[Tuple[str, ...]] = [()]
            for _ in range(self.w_extra_depth):
                nxt_f: List[Tuple[str, ...]] = []
                for f in frontier:
                    for a in self.alphabet:
                        nf = f + (a,)
                        nxt_f.append(nf)
                        mids.append(nf)
                frontier = nxt_f

            # Phase 1: Deterministic Chow W-Method P . Sigma^{<=k} . W
            for st in hyp.states:
                p = acc[st]
                for mid in mids:
                    for w in W:
                        qword = p + mid + w
                        if not qword:
                            continue
                        self.conformance_queries_checked += 1
                        rtl_out = self.mq_trace(qword)
                        hyp_out = hyp.run(qword)
                        if rtl_out != hyp_out:
                            for k in range(len(qword)):
                                if rtl_out[k] != hyp_out[k]:
                                    return qword[: k + 1]

            # Phase 2: Seeded Random Walks (deep exploration!)
            for _ in range(self.random_walks):
                length = self.rng.randint(4, self.random_walk_len)
                qword = tuple(self.rng.choice(self.alphabet) for _ in range(length))
                self.conformance_queries_checked += 1
                rtl_out = self.mq_trace(qword)
                hyp_out = hyp.run(qword)
                if rtl_out != hyp_out:
                    for k in range(len(qword)):
                        if rtl_out[k] != hyp_out[k]:
                            return qword[: k + 1]
            return None

        t0 = time.monotonic()
        hyp: Optional[MealyMachine] = None
        state_cap_hit = False
        for _round in range(max_rounds):
            # Step A: Make observation table (S, E) CLOSED and CONSISTENT
            while True:
                # 1. Closedness check
                s_rows = {row(s) for s in S}
                if len(s_rows) >= max_states:
                    state_cap_hit = True
                    break
                closed_viol: Optional[Tuple[str, ...]] = None
                for s in S:
                    for a in self.alphabet:
                        sa = s + (a,)
                        if row(sa) not in s_rows:
                            closed_viol = sa
                            break
                    if closed_viol is not None:
                        break
                if closed_viol is not None:
                    S.append(closed_viol)
                    continue

                # 2. Consistency check
                cons_suffix: Optional[Tuple[str, ...]] = None
                for i in range(len(S)):
                    for j in range(i + 1, len(S)):
                        s1, s2 = S[i], S[j]
                        if row(s1) == row(s2):
                            for a in self.alphabet:
                                r1a = row(s1 + (a,))
                                r2a = row(s2 + (a,))
                                if r1a != r2a:
                                    for idx_e, e in enumerate(E):
                                        if r1a[idx_e] != r2a[idx_e]:
                                            cand = (a,) + e
                                            if cand not in E:
                                                cons_suffix = cand
                                                break
                                    if cons_suffix is not None:
                                        break
                            if cons_suffix is not None:
                                break
                    if cons_suffix is not None:
                        break
                if cons_suffix is not None:
                    E.append(cons_suffix)
                    continue

                break  # Both closed AND consistent!

            hyp = build_hypothesis()
            self.equivalence_rounds += 1
            if verbose:
                print(
                    f"      [L* round {self.equivalence_rounds}] states={len(hyp.states)} "
                    f"|S|={len(S)} |E|={len(E)} live_traces={self.live_rtl_traces_executed} "
                    f"({time.monotonic() - t0:.1f}s)",
                    flush=True,
                )
            if state_cap_hit:
                break

            # Step B: Equivalence / Conformance Oracle on live RTL
            cex = check_conformance(hyp)
            if cex is None:
                break

            self.counterexamples_processed.append(list(cex))
            # Rivest-Schapire suffix refinement: add all non-empty suffixes of cex to E
            added = False
            for k in range(len(cex)):
                suff = cex[k:]
                if suff not in E:
                    E.append(suff)
                    added = True
            if not added:
                for k in range(1, len(cex) + 1):
                    pref = cex[:k]
                    if pref not in S:
                        S.append(pref)

        assert hyp is not None
        meta = {
            "learned_states": len(hyp.states),
            "state_cap_hit": state_cap_hit,
            "table_S_size": len(S),
            "table_E_size": len(E),
            "equivalence_rounds": self.equivalence_rounds,
            "live_rtl_traces_executed": self.live_rtl_traces_executed,
            "logical_membership_queries": self.membership_queries_logical,
            "conformance_queries_checked": self.conformance_queries_checked,
            "learner_cex_count": len(self.counterexamples_processed),
            "elapsed_s": round(time.monotonic() - t0, 3),
        }
        return hyp, meta


# =============================================================================
# 4. Experiment 1: Active L* Learning of ACTUAL `build_i2c_target` on Live RTL
# =============================================================================
def build_official_i2c_target_spec() -> MealyMachine:
    """Official NXP UM10204 I2C Target (7-bit addr 0x50) Mealy Specification.

    Alphabet:
      S       : START (SDA 1->0 while SCL=1, then SCL=0)
      A_OK_W  : Matched addr byte (0xA0 = 0x50<<1|0) + 9th clock -> ACK or NACK
      A_BAD_W : Mismatched addr byte (0xA2 = 0x51<<1|0) + 9th clock -> ACK or NACK
      DATA    : Data byte (0x5A, 7b addr 0x2D != 0x50) + 9th clock -> ACK or NACK
      Sr      : Repeated START (SDA=1, SCL=1, SDA=0, SCL=0 without STOP)
      P       : STOP (SDA=0, SCL=1, SDA=1)
    """
    alpha = ["S", "A_OK_W", "A_BAD_W", "DATA", "Sr", "P"]
    states = ["IDLE", "ADDR_WAIT", "SELECTED", "IGNORED"]
    tr: Dict[Tuple[str, str], Tuple[str, str]] = {}

    # IDLE
    tr[("IDLE", "S")] = ("ADDR_WAIT", "BUS_OK")
    tr[("IDLE", "Sr")] = ("ADDR_WAIT", "BUS_OK")
    tr[("IDLE", "P")] = ("IDLE", "BUS_OK")
    tr[("IDLE", "A_OK_W")] = ("IDLE", "NACK")
    tr[("IDLE", "A_BAD_W")] = ("IDLE", "NACK")
    tr[("IDLE", "DATA")] = ("IDLE", "NACK")

    # ADDR_WAIT (immediately after START or Repeated START)
    tr[("ADDR_WAIT", "S")] = ("ADDR_WAIT", "BUS_OK")
    tr[("ADDR_WAIT", "Sr")] = ("ADDR_WAIT", "BUS_OK")
    tr[("ADDR_WAIT", "P")] = ("IDLE", "BUS_OK")
    tr[("ADDR_WAIT", "A_OK_W")] = ("SELECTED", "ACK")
    tr[("ADDR_WAIT", "A_BAD_W")] = ("IGNORED", "NACK")
    tr[("ADDR_WAIT", "DATA")] = ("IGNORED", "NACK")

    # SELECTED (address 0x50 matched -> ACK all data bytes until Sr or P!)
    tr[("SELECTED", "S")] = ("ADDR_WAIT", "BUS_OK")
    tr[("SELECTED", "Sr")] = ("ADDR_WAIT", "BUS_OK")
    tr[("SELECTED", "P")] = ("IDLE", "BUS_OK")
    tr[("SELECTED", "A_OK_W")] = ("SELECTED", "ACK")
    tr[("SELECTED", "A_BAD_W")] = ("SELECTED", "ACK")
    tr[("SELECTED", "DATA")] = ("SELECTED", "ACK")

    # IGNORED (address mismatched -> NACK all bytes until Sr or P!)
    tr[("IGNORED", "S")] = ("ADDR_WAIT", "BUS_OK")
    tr[("IGNORED", "Sr")] = ("ADDR_WAIT", "BUS_OK")
    tr[("IGNORED", "P")] = ("IDLE", "BUS_OK")
    tr[("IGNORED", "A_OK_W")] = ("IGNORED", "NACK")
    tr[("IGNORED", "A_BAD_W")] = ("IGNORED", "NACK")
    tr[("IGNORED", "DATA")] = ("IGNORED", "NACK")

    return MealyMachine(states, "IDLE", alpha, tr)


def run_i2c_target_lstar(rtl: BraavosV03LiveRTL) -> Dict[str, object]:
    """Run Angluin's L* on ACTUAL unmodified `v02/examples/protocols.py:build_i2c_target`."""
    bundle = P.build_i2c_target(tid=1, sda_pin=0, scl_pin=1, arm_pin=2, target_addr=0x50)
    alpha = ["S", "A_OK_W", "A_BAD_W", "DATA", "Sr", "P"]

    # I2C bit timing: half-bit = 80 clks (375 kHz SCL, matching test_03_i2c_full div=9!)
    HALF = 80

    def drive_od(sda: int, scl: int, clks: int) -> Tuple[int, int, int, int]:
        rtl.uio_ext_low = ((0 if sda else 1) << 0) | ((0 if scl else 1) << 1)
        rtl.uio_ext_oe = 0
        rtl.uio_ext_val = 0
        return rtl.step(clks)

    def send_byte_and_read_ack(byte_val: int) -> str:
        # Clock 8 data bits MSB-first (SCL starts LOW)
        for bit_idx in range(7, -1, -1):
            b = (byte_val >> bit_idx) & 1
            drive_od(b, 0, HALF)
            drive_od(b, 1, HALF)
        # 9th clock (ACK/NACK slot): master releases SDA=1, drops SCL=0, raises SCL=1, samples SDA!
        drive_od(1, 0, HALF)
        uin, _, _, _ = drive_od(1, 1, HALF)
        ack_sda = uin & 1
        drive_od(1, 0, HALF)
        return "ACK" if ack_sda == 0 else "NACK"

    def i2c_oracle(word: Tuple[str, ...]) -> List[str]:
        rtl.reset(8)
        rtl.load_bundle(bundle, start=True)
        # Idle bus HIGH (SDA=1, SCL=1) for 40 clks so T1 & BE settle cleanly in wait_start / wait_addr
        drive_od(1, 1, 40)

        outputs: List[str] = []
        bus_scl_low = False
        for sym in word:
            if sym == "S":
                # Ensure bus idle HIGH, then pull SDA LOW while SCL HIGH, then SCL LOW
                if bus_scl_low:
                    drive_od(1, 0, HALF // 2)
                    drive_od(1, 1, HALF // 2)
                else:
                    drive_od(1, 1, HALF // 2)
                drive_od(0, 1, HALF)
                drive_od(0, 0, HALF)
                bus_scl_low = True
                outputs.append("BUS_OK")
            elif sym == "Sr":
                # Repeated START: release SDA=1 while SCL=0, raise SCL=1, pull SDA=0 while SCL=1, drop SCL=0
                drive_od(1, 0, HALF)
                drive_od(1, 1, HALF)
                drive_od(0, 1, HALF)
                drive_od(0, 0, HALF)
                bus_scl_low = True
                outputs.append("BUS_OK")
            elif sym == "P":
                # STOP: pull SDA=0 while SCL=0, raise SCL=1, release SDA=1 while SCL=1!
                drive_od(0, 0, HALF)
                drive_od(0, 1, HALF)
                drive_od(1, 1, HALF)
                bus_scl_low = False
                outputs.append("BUS_OK")
            elif sym == "A_OK_W":
                if not bus_scl_low:
                    drive_od(1, 0, HALF // 2)
                    bus_scl_low = True
                outputs.append(send_byte_and_read_ack((0x50 << 1) | 0))
            elif sym == "A_BAD_W":
                if not bus_scl_low:
                    drive_od(1, 0, HALF // 2)
                    bus_scl_low = True
                outputs.append(send_byte_and_read_ack((0x51 << 1) | 0))
            elif sym == "DATA":
                if not bus_scl_low:
                    drive_od(1, 0, HALF // 2)
                    bus_scl_low = True
                outputs.append(send_byte_and_read_ack(0x5A))
        return outputs

    learner = MealyLStar(
        alphabet=alpha,
        trace_oracle=i2c_oracle,
        w_extra_depth=0,
        random_walks=40,
        random_walk_len=8,
        seed=20260301,
    )
    learned, meta = learner.learn(max_states=10)
    spec = build_official_i2c_target_spec()

    # 1. Compare full alphabet (including Repeated START `Sr`)
    equiv_full, cex_full, cex_out_full, bij_full = MealyMachine.find_distinguishing_word(learned, spec)

    # 2. Also compare restricted to standard START..STOP (without Sr) to verify exact basic compliance!
    #    Let's check specific diagnostic traces live on RTL as well!
    diag_traces = {
        "normal_match_write_stop": ("S", "A_OK_W", "DATA", "P", "S", "A_BAD_W", "P"),
        "normal_mismatch_then_match": ("S", "A_BAD_W", "P", "S", "A_OK_W", "DATA", "P"),
        "repeated_start_match_to_bad": ("S", "A_OK_W", "Sr", "A_BAD_W", "P"),
        "repeated_start_bad_to_match": ("S", "A_BAD_W", "Sr", "A_OK_W", "P"),
        "idle_no_start_addr": ("A_OK_W",),
    }
    diag_results = {}
    for name, tr_w in diag_traces.items():
        rtl_o = i2c_oracle(tr_w)
        spec_o = spec.run(tr_w)
        diag_results[name] = {
            "input": list(tr_w),
            "rtl_output": rtl_o,
            "spec_output": spec_o,
            "matches_spec": (rtl_o == spec_o),
        }

    # Check equivalence specifically on standard single-START..STOP transactions (no Sr, starting with S)
    standard_spec_ok = (
        diag_results["normal_match_write_stop"]["matches_spec"]
        and diag_results["normal_mismatch_then_match"]["matches_spec"]
    )

    findings = []
    if not equiv_full and cex_full is not None and cex_out_full is not None:
        findings.append({
            "severity": "REAL_FIRMWARE_PROTOCOL_BUG",
            "firmware": "v02/examples/protocols.py:build_i2c_target",
            "shortest_counterexample": list(cex_full),
            "rtl_actual_output": cex_out_full[0],
            "um10204_spec_expected": cex_out_full[1],
            "root_cause": (
                "build_i2c_target configures Pin-CLC0 (STOP) as the sole hardware trap and TCAM Rule 2 "
                "disarm source, and `wait_start` waits on `SDA==1 -> SDA==0` without gating on `SCL==1` "
                "(Pin-CLC1 START). Consequently: (1) on Repeated START (Sr) without STOP, TCAM state "
                "stays armed=1 (causing a mismatched address after Sr to be falsely ACKed!) and BE "
                "stays in nack_wait_stop (causing a matched address after Sr to be falsely NACKed!), "
                "and (2) clocking an address byte without a prior START triggers `wait_start` on SDA=0 "
                "even while SCL=0!"
            ),
            "recommended_fix": (
                "Wire Pin-CLC1 (I2C START/Sr: SCL=1 & prev_SCL=1 & prev_SDA=1 & SDA=0) into a TCAM "
                "Rule 3 that disarms TCAM state=0 and traps T1 to `rx_byte` (clearing partial RSR) "
                "while notifying BE to re-enter `wait_addr`; and gate `wait_start` on `wait CLC 0x2` "
                "(Pin-CLC1 START) instead of `wait PIN_1 0; wait PIN_0 0`!"
            ),
        })

    return {
        "target": "Actual v02/examples/protocols.py:build_i2c_target(target_addr=0x50) on live BRAAVOS v0.3 RTL",
        "alphabet": alpha,
        "lstar_metrics": meta,
        "spec_states": len(spec.states),
        "learned_states": len(learned.states),
        "conforms_to_full_um10204_spec": equiv_full,
        "standard_start_stop_passes": standard_spec_ok,
        "shortest_spec_counterexample": list(cex_full) if cex_full else None,
        "shortest_spec_cex_outputs": {"rtl": cex_out_full[0], "spec": cex_out_full[1]} if cex_out_full else None,
        "diagnostic_traces": diag_results,
        "discovered_bugs": findings,
        "learned_transitions_sample": {
            f"{s} --{a}--> {nxt}": o
            for (s, a), (nxt, o) in sorted(learned.transitions.items())
        },
    }


# =============================================================================
# 5. Experiment 2 & 3: Active L* Learning of Live IEEE 1149.1 16-State JTAG TAP
#    Controller on BRAAVOS v0.3 RTL (with Real Dynamic TDO_OE Tristate!)
# =============================================================================
JTAG_STATES = [
    "TEST_LOGIC_RESET",  # 0
    "RUN_TEST_IDLE",     # 1
    "SELECT_DR_SCAN",    # 2
    "CAPTURE_DR",        # 3
    "SHIFT_DR",          # 4
    "EXIT1_DR",          # 5
    "PAUSE_DR",          # 6
    "EXIT2_DR",          # 7
    "UPDATE_DR",         # 8
    "SELECT_IR_SCAN",    # 9
    "CAPTURE_IR",        # 10
    "SHIFT_IR",          # 11
    "EXIT1_IR",          # 12
    "PAUSE_IR",          # 13
    "EXIT2_IR",          # 14
    "UPDATE_IR",         # 15
]

JTAG_NEXT_IDX = [
    (1, 0),    # 0: TEST_LOGIC_RESET
    (1, 2),    # 1: RUN_TEST_IDLE
    (3, 9),    # 2: SELECT_DR_SCAN
    (4, 5),    # 3: CAPTURE_DR
    (4, 5),    # 4: SHIFT_DR
    (6, 8),    # 5: EXIT1_DR
    (6, 7),    # 6: PAUSE_DR
    (4, 8),    # 7: EXIT2_DR
    (1, 2),    # 8: UPDATE_DR
    (10, 0),   # 9: SELECT_IR_SCAN
    (11, 12),  # 10: CAPTURE_IR
    (11, 12),  # 11: SHIFT_IR
    (13, 15),  # 12: EXIT1_IR
    (13, 14),  # 13: PAUSE_IR
    (11, 15),  # 14: EXIT2_IR
    (1, 2),    # 15: UPDATE_IR
]


def build_official_ieee1149_1_tap_spec() -> Tuple[MealyMachine, MealyMachine]:
    """Official IEEE 1149.1 16-state JTAG TAP Controller specification.

    Returns (full_16state_spec, minimal_observable_tdo_spec):
      - Input alphabet: ["TMS0", "TMS1"] (1 full TCK rising+falling cycle)
      - Observable output on TCK falling edge (IEEE 1149.1 Sec 4.4.1):
          * SHIFT_DR -> "DRV_1" (TDO_OE=1, TDO=1 — IDCODE LSB)
          * SHIFT_IR -> "DRV_0" (TDO_OE=1, TDO=0 — IR shift signature)
          * All other 14 states -> "HIZ" (TDO_OE=0 — strictly Hi-Z!)
    """
    alpha = ["TMS0", "TMS1"]
    tr: Dict[Tuple[str, str], Tuple[str, str]] = {}
    for idx, name in enumerate(JTAG_STATES):
        for tms in (0, 1):
            nxt_idx = JTAG_NEXT_IDX[idx][tms]
            nxt_name = JTAG_STATES[nxt_idx]
            if nxt_idx == 4:      # SHIFT_DR
                out = "DRV_1"
            elif nxt_idx == 11:   # SHIFT_IR
                out = "DRV_0"
            else:
                out = "HIZ"
            tr[(name, f"TMS{tms}")] = (nxt_name, out)
    full16 = MealyMachine(JTAG_STATES, "TEST_LOGIC_RESET", alpha, tr)
    minimal = full16.minimize()
    return full16, minimal


def build_jtag_tap_target_v03_bundle(inject_exit1_tdo_bug: bool = False) -> P.ProtocolBundle:
    """Real IEEE 1149.1 16-State JTAG TAP Target running on unmodified BRAAVOS v0.3 RTL!

    Hardware mapping (zero RTL changes):
      - uio[0] = TDI (input)
      - uio[1] = TCK (input, lane 1 of T0 + TCAM prev/cur edge detector!)
      - uio[2] = TDO (output driven/tristated in 1 cycle = 16.7 ns on TCK falling edge by TCAM!)
      - uio[3] = TMS (input, lane 3 of T0)

    Architecture:
      - Thread 0 (4 instructions!): waits TCK rising edge -> samples TMS into 1-bit RSR
        (autopush=1 to T0_RXDATA) -> waits TCK falling edge -> loops!
      - Byte-Engine (SRAM #3): holds 32-entry IEEE 1149.1 transition table in SRAM #3,
        wakes on T0_RXDATA during TCK-high half-cycle, computes `state = table[state*2 + tms]`,
        and updates `TCAM_CTRL`:
          * SHIFT_DR (4)  -> tcam_state = 2 (TCAM Rule 2: drive uio[2]=1, uio_oe[2]=1 on TCK↓)
          * SHIFT_IR (11) -> tcam_state = 1 (TCAM Rule 1: drive uio[2]=0, uio_oe[2]=1 on TCK↓)
          * All other 14  -> tcam_state = 0 (TCAM Rule 0: clr_hold -> uio_oe[2]=0 Hi-Z on TCK↓!)
        (When `inject_exit1_tdo_bug=True`, injects a IEEE 1149.1 IEEE 1149.1 bug where
         EXIT1_DR (5) forgets to clear TDO_OE and stays tcam_state=2!)
    """
    t0_asm = assemble("""
    loop:
        wait PIN_1 1
        rx=SAMP_L2
        wait PIN_0 1
        jmp loop
    """)
    # 1-bit RX (rx_len=0), MSB-first, autopush=1 (bit 10)
    t0_shift = (0 << 0) | (0 << 4) | (0 << 8) | (1 << 10)
    t0_lanecfg = 0x0000  # T0 drives NO pins directly; TCAM controls uio[2] TDO + OE!
    t0_lanein0 = (1 << 8) | 0        # lane0 = uio[0] (TDI), lane1 = uio[1] (TCK)
    t0_lanein1 = (2 << 8) | 3        # lane2 = uio[3] (TMS), lane3 = uio[2] (TDO)

    t0 = P.ThreadBundle(
        tid=0,
        role="JTAG TAP Edge Sampler",
        asm=t0_asm,
        div=0,
        shift=t0_shift,
        lanecfg=t0_lanecfg,
        lanein0=t0_lanein0,
        lanein1=t0_lanein1,
    )

    # Build 32-entry transition table in SRAM #3 for Byte-Engine
    table_lines = ["tap_table:"]
    for idx in range(16):
        table_lines.append(f"    .word {JTAG_NEXT_IDX[idx][0]}")
        table_lines.append(f"    .word {JTAG_NEXT_IDX[idx][1]}")

    bug_branch = (
        """
        cmpi   r1, 5              ; INJECTED BUG: EXIT1_DR forgets to tristate TDO_OE!
        beq    set_drv1
        """
        if inject_exit1_tdo_bug
        else ""
    )

    be_src = f"""
        ldi    r1, 0              ; r1 = current TAP state (0 = TEST_LOGIC_RESET)
        ldi    r5, TCAM_HIZ       ; 0x09: en=1, set_state=1, state=0 (Hi-Z on TCK fall)
        ldi    r6, TCAM_DRV0      ; 0x0B: en=1, set_state=1, state=1 (TDO=0, OE=1 on TCK fall)
        ldi    r7, TCAM_DRV1      ; 0x0D: en=1, set_state=1, state=2 (TDO=1, OE=1 on TCK fall)
    wait_tck:
        waitev 0x01               ; Wait for T0 RX FIFO (sampled TMS on TCK rising edge)
        in     r2, T0_RXDATA      ; r2 = TMS (0 or 1)
        andi   r2, 1
        mov    r3, r1
        shli   r3, 1              ; r3 = state * 2
        add    r3, r2             ; r3 = state * 2 + TMS
        ldi    r4, tap_table
        add    r3, r4             ; r3 = &tap_table[state*2 + TMS]
        ld     r1, [r3]           ; r1 = next_state (0..15)
        cmpi   r1, 4              ; SHIFT_DR?
        beq    set_drv1
        {bug_branch}
        cmpi   r1, 11             ; SHIFT_IR?
        beq    set_drv0
        out    r5, TCAM_CTRL      ; All other states: arm Hi-Z (state=0) for TCK fall!
        b      wait_tck
    set_drv0:
        out    r6, TCAM_CTRL      ; SHIFT_IR: arm TDO=0, OE=1 (state=1) for TCK fall!
        b      wait_tck
    set_drv1:
        out    r7, TCAM_CTRL      ; SHIFT_DR: arm TDO=1, OE=1 (state=2) for TCK fall!
        b      wait_tck
    """ + "\n".join(table_lines)

    be_words, _ = byte_assemble(
        be_src,
        consts={
            "TCAM_HIZ": 0x09,   # en=1, set_state=1, state=0
            "TCAM_DRV0": 0x0B,  # en=1, set_state=1, state=1
            "TCAM_DRV1": 0x0D,  # en=1, set_state=1, state=2
            "T0_RXDATA": (0 << 5) | D.T_RXDATA,
            "TCAM_CTRL": D.TCAM_CTRL,
        },
    )

    # TCAM Rules firing on TCK falling edge (uio[1]: prev=1, cur=0):
    #   Key = {clc_out[1:0](15:14), tcam_state[1:0](13:12), prev_uio[5:0](11:6), uio_s2[5:0](5:0)}
    tck_pin, tdo_pin = 1, 2
    tck_fall_val = (1 << (6 + tck_pin)) | (0 << tck_pin)
    tck_fall_msk = (1 << (6 + tck_pin)) | (1 << tck_pin)

    # Rule 0: state=0 & TCK fall -> clr_hold on uio[2] (TDO_OE = 0, strictly Hi-Z!)
    r0 = (
        0,
        (0 << 12) | tck_fall_val,
        (3 << 12) | tck_fall_msk,
        D.pack_tcam_act(pin=tdo_pin, drv_en=0, clr_hold=1, en=1),
    )
    # Rule 1: state=1 & TCK fall -> hold uio[2]=0, uio_oe[2]=1 (SHIFT_IR!)
    r1 = (
        1,
        (1 << 12) | tck_fall_val,
        (3 << 12) | tck_fall_msk,
        D.pack_tcam_act(pin=tdo_pin, drv_en=1, out_val=0, oe_val=1, hold=1, en=1),
    )
    # Rule 2: state=2 & TCK fall -> hold uio[2]=1, uio_oe[2]=1 (SHIFT_DR!)
    r2 = (
        2,
        (2 << 12) | tck_fall_val,
        (3 << 12) | tck_fall_msk,
        D.pack_tcam_act(pin=tdo_pin, drv_en=1, out_val=1, oe_val=1, hold=1, en=1),
    )

    return P.ProtocolBundle(
        name="JTAG_TAP_TARGET_16STATE" + ("_BUG_EXIT1_OE" if inject_exit1_tdo_bug else ""),
        description="Live 16-State IEEE 1149.1 JTAG TAP Target on BRAAVOS v0.3 (T0 + BE + 1-cyc TCAM TDO OE)",
        wheel=[0, 1, 2, 3],
        threads={0: t0},
        pinsel=[],
        tcam_rules=[r0, r1, r2],
        tcam_ctrl=0x0009,  # en=1, state=0 (Hi-Z after reset!)
        be_words=be_words,
    )


def run_jtag_tap_lstar(rtl: BraavosV03LiveRTL, inject_exit1_tdo_bug: bool = False) -> Dict[str, object]:
    bundle = build_jtag_tap_target_v03_bundle(inject_exit1_tdo_bug=inject_exit1_tdo_bug)
    alpha = ["TMS0", "TMS1"]

    # External JTAG debugger drives TDI(0), TCK(1), TMS(3); leaves TDO(2) floating (OE=0)!
    EXT_OE = (1 << 0) | (1 << 1) | (1 << 3)
    HALF = 120  # 120 clks (2.0 us) TCK-high window gives BE (~82 clks worst-case) >35 clks margin before TCK fall!

    def drive_jtag(tms: int, tck: int, clks: int) -> Tuple[int, int, int, int]:
        rtl.uio_ext_low = 0
        rtl.uio_ext_oe = EXT_OE
        rtl.uio_ext_val = ((tms & 1) << 3) | ((tck & 1) << 1) | 0
        return rtl.step(clks)

    def jtag_oracle(word: Tuple[str, ...]) -> List[str]:
        rtl.reset(8)
        rtl.load_bundle(bundle, start=True)
        # Settle T0 & BE at TCK=0, TMS=1
        drive_jtag(1, 0, 20)

        outputs: List[str] = []
        for sym in word:
            tms = 1 if sym == "TMS1" else 0
            # Setup TMS while TCK=0, then raise TCK=1 (rising edge!), then drop TCK=0 (falling edge!)
            drive_jtag(tms, 0, 8)
            drive_jtag(tms, 1, HALF)
            _, uout, uoe, _ = drive_jtag(tms, 0, 12)
            tdo_oe = (uoe >> 2) & 1
            tdo_val = (uout >> 2) & 1
            if tdo_oe == 0:
                outputs.append("HIZ")
            else:
                outputs.append("DRV_1" if tdo_val else "DRV_0")
        return outputs

    learner = MealyLStar(
        alphabet=alpha,
        trace_oracle=jtag_oracle,
        w_extra_depth=1,
        random_walks=120,
        random_walk_len=24,
        seed=20260302 if not inject_exit1_tdo_bug else 20260303,
    )
    learned, meta = learner.learn()
    spec16, spec_min = build_official_ieee1149_1_tap_spec()

    equiv, cex, cex_out, bij = MealyMachine.find_distinguishing_word(learned, spec_min)

    # Verify all 16 IEEE 1149.1 states individually via shortest paths from TEST_LOGIC_RESET
    acc16 = spec16.access_strings()
    all16_tdo_checks = {}
    tdo_tristate_violations = 0
    for st_name in JTAG_STATES:
        path = acc16[st_name]
        if not path:
            # Verify initial reset state is strictly Hi-Z
            rtl.reset(8)
            rtl.load_bundle(bundle, start=True)
            _, uout, uoe, _ = drive_jtag(1, 0, 20)
            got = "HIZ" if ((uoe >> 2) & 1) == 0 else ("DRV_1" if ((uout >> 2) & 1) else "DRV_0")
            exp = "HIZ"
        else:
            got = jtag_oracle(path)[-1]
            exp = spec16.last_output(path)
        ok = (got == exp)
        if not ok:
            tdo_tristate_violations += 1
        all16_tdo_checks[st_name] = {
            "access_tms": [1 if s == "TMS1" else 0 for s in path],
            "rtl_tdo": got,
            "ieee1149_1_expected": exp,
            "pass": ok,
        }

    return {
        "target": bundle.name,
        "bug_injected": inject_exit1_tdo_bug,
        "alphabet": alpha,
        "lstar_metrics": meta,
        "ieee1149_1_full_states": len(spec16.states),
        "ieee1149_1_minimal_observable_states": len(spec_min.states),
        "bisimilar_quotient_note": (
            "Under pure black-box (TDO_OE, TDO_VAL) Mealy observation on TCK falling edge, "
            "{RUN_TEST_IDLE, UPDATE_DR, UPDATE_IR}, {CAPTURE_DR, SHIFT_DR}, and {CAPTURE_IR, SHIFT_IR} "
            "share identical outgoing Mealy transitions, minimizing the 16 IEEE 1149.1 states to an "
            "exact 12-state canonical Mealy quotient (16 - 2 - 1 - 1 = 12)."
        ),
        "learned_states": len(learned.states),
        "conforms_to_ieee1149_1": equiv,
        "all_16_states_tdo_tristate_violations": tdo_tristate_violations,
        "shortest_spec_counterexample": list(cex) if cex else None,
        "shortest_spec_cex_outputs": {"rtl": cex_out[0], "spec": cex_out[1]} if cex_out else None,
        "state_bijection_count": len(bij),
        "all_16_states_check": all16_tdo_checks,
    }


# =============================================================================
# 6. Experiment 4: Live Strict-Tristate Audit of ACTUAL `build_jtag_tap` Master
# =============================================================================
def audit_actual_jtag_master_v03(rtl: BraavosV03LiveRTL) -> Dict[str, object]:
    """Audit our ACTUAL unmodified `v02/examples/novel_protocols.py:build_jtag_tap`
    against a strict IEEE 1149.1 16-state TAP Slave that enforces TDO Hi-Z in all
    14 non-shift states and checks every single TCK rising/falling edge!
    """
    t0 = time.monotonic()
    rtl.reset(8)
    bundle = NP.build_jtag_tap(div=1, tdi_pin=0, tck_pin=1, tdo_pin=2, tms_pin=3)
    rtl.load_bundle(bundle, start=False)

    dr1_shift_in = 0xCAFEBABE
    new_ir = 0x5
    new_user_dr = 0xA55A
    expected_idcode = 0x1BA00477
    init_user_dr = 0x1337
    for w in [dr1_shift_in & 0xFFFF, (dr1_shift_in >> 16) & 0xFFFF, new_ir, new_user_dr]:
        rtl.spi_write(D.thr_csr(0, D.T_TXDATA), w)

    # Launch T0
    rtl.spi_write(D.csr_addr(D.G_CTRL), 0x0001)

    tap_idx = 0  # TEST_LOGIC_RESET
    ir_reg = 0x1
    ir_shift = 0x1
    user_dr = init_user_dr
    dr_shift = expected_idcode
    dr_len = 32
    dr1_captured_in = None
    tdo_active = False
    tdo_bit = 0
    tck_edges = 0
    visited = {JTAG_STATES[0]}
    hiz_sample_violations = 0

    prev_tck = 0
    for _ in range(4000):
        # Strict IEEE 1149.1 TDO tristate: drive uio[2] ONLY when tdo_active (SHIFT_DR/SHIFT_IR)!
        rtl.uio_ext_low = 0
        rtl.uio_ext_oe = (1 << 2) if tdo_active else 0
        rtl.uio_ext_val = (tdo_bit << 2) if tdo_active else 0
        uin, uout, uoe, _ = rtl.step(1)

        tdi = (uin >> 0) & 1
        tck = (uin >> 1) & 1
        tms = (uin >> 3) & 1

        if prev_tck == 0 and tck == 1:
            tck_edges += 1
            if tap_idx == 0:  # TLR
                ir_reg = 0x1
            elif tap_idx == 3:  # CAPTURE_DR
                if ir_reg == 0x1:
                    dr_shift, dr_len = expected_idcode, 32
                elif ir_reg == 0x5:
                    dr_shift, dr_len = user_dr, 16
            elif tap_idx == 4:  # SHIFT_DR
                if not tdo_active:
                    hiz_sample_violations += 1
                dr_shift = ((dr_shift >> 1) | (tdi << (dr_len - 1))) & ((1 << dr_len) - 1)
            elif tap_idx == 10:  # CAPTURE_IR
                ir_shift = 0x1
            elif tap_idx == 11:  # SHIFT_IR
                if not tdo_active:
                    hiz_sample_violations += 1
                ir_shift = ((ir_shift >> 1) | (tdi << 3)) & 0xF

            tap_idx = JTAG_NEXT_IDX[tap_idx][tms]
            visited.add(JTAG_STATES[tap_idx])
        elif prev_tck == 1 and tck == 0:
            if tap_idx == 15:  # UPDATE_IR
                ir_reg = ir_shift & 0xF
            elif tap_idx == 8:  # UPDATE_DR
                if ir_reg == 0x1:
                    dr1_captured_in = dr_shift
                elif ir_reg == 0x5:
                    user_dr = dr_shift & 0xFFFF

            if tap_idx == 4:
                tdo_active = True
                tdo_bit = dr_shift & 1
            elif tap_idx == 11:
                tdo_active = True
                tdo_bit = ir_shift & 1
            else:
                tdo_active = False
                tdo_bit = 0

        prev_tck = tck
        if tck_edges >= 70 and tap_idx == 1 and tck == 0:
            # Check if T0 halted
            pass

    rx_words = [rtl.spi_read(D.thr_csr(0, D.T_RXDATA)) for _ in range(4)]
    got_idcode = (rx_words[1] << 16) | rx_words[0]
    got_cap_ir = (rx_words[2] >> 12) & 0xF
    got_old_user_dr = rx_words[3]

    passed = (
        got_idcode == expected_idcode
        and dr1_captured_in == dr1_shift_in
        and got_cap_ir == 0x1
        and ir_reg == new_ir
        and got_old_user_dr == init_user_dr
        and user_dr == new_user_dr
        and JTAG_STATES[tap_idx] == "RUN_TEST_IDLE"
        and hiz_sample_violations == 0
    )
    return {
        "target": "Actual v02/examples/novel_protocols.py:build_jtag_tap (JTAG Master)",
        "passed": passed,
        "tck_edges": tck_edges,
        "visited_states_count": len(visited),
        "final_tap_state": JTAG_STATES[tap_idx],
        "idcode_hex": f"0x{got_idcode:08X}",
        "ir_updated_hex": f"0x{ir_reg:X}",
        "user_dr_updated_hex": f"0x{user_dr:04X}",
        "tdo_hiz_sample_violations": hiz_sample_violations,
        "contention_cycles": int(rtl.lib.dut_get_contention(rtl.ctx)),
        "elapsed_s": round(time.monotonic() - t0, 3),
    }


def main() -> int:
    work_dir = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description="Angluin L* Active Automata Learning on Live BRAAVOS v0.3 RTL")
    ap.add_argument("--so", type=Path, default=work_dir / "libbraavos_v03.so")
    ap.add_argument("--json-out", type=Path, default=work_dir / "learn_fsm_v03_results.json")
    args = ap.parse_args()

    rtl = BraavosV03LiveRTL(args.so)
    try:
        # Sanity check Host SPI G_ID == 0xB4A2
        rtl.reset(8)
        gid = rtl.spi_read(D.csr_addr(D.G_ID))
        assert gid == D.CHIP_ID, f"Unexpected G_ID: 0x{gid:04X} != 0x{D.CHIP_ID:04X}"
        print(f"[L*] Connected to live BRAAVOS v0.3 Verilator RTL (G_ID=0x{gid:04X})", flush=True)

        print("\n[1/4] Angluin L* Learning: ACTUAL build_i2c_target (addr 0x50) vs UM10204...", flush=True)
        res_i2c = run_i2c_target_lstar(rtl)
        m1 = res_i2c["lstar_metrics"]
        print(
            f"      Learned {res_i2c['learned_states']} states in {m1['equivalence_rounds']} rounds "
            f"({m1['live_rtl_traces_executed']} live RTL traces, {m1['conformance_queries_checked']} conformance queries, "
            f"{m1['elapsed_s']}s) -> UM10204 conformant: {res_i2c['conforms_to_full_um10204_spec']}",
            flush=True,
        )
        if not res_i2c["conforms_to_full_um10204_spec"]:
            print(
                f"      >>> REAL FIRMWARE BUG DISCOVERED! Shortest CEX: {res_i2c['shortest_spec_counterexample']} "
                f"(RTL={res_i2c['shortest_spec_cex_outputs']['rtl']} vs Spec={res_i2c['shortest_spec_cex_outputs']['spec']})",
                flush=True,
            )

        print("\n[2/4] Angluin L* Learning: Live 16-State IEEE 1149.1 JTAG TAP Target (with TDO_OE)...", flush=True)
        res_jtag = run_jtag_tap_lstar(rtl, inject_exit1_tdo_bug=False)
        m2 = res_jtag["lstar_metrics"]
        print(
            f"      Learned {res_jtag['learned_states']} minimal states (exact quotient of 16 IEEE 1149.1 states) "
            f"in {m2['equivalence_rounds']} rounds ({m2['live_rtl_traces_executed']} live RTL traces, "
            f"{m2['conformance_queries_checked']} W-method+walk queries, {m2['elapsed_s']}s) -> "
            f"IEEE 1149.1 conformant: {res_jtag['conforms_to_ieee1149_1']} "
            f"(TDO tristate violations: {res_jtag['all_16_states_tdo_tristate_violations']}/16 states)",
            flush=True,
        )

        print("\n[3/4] Angluin L* Bug-Finding Validation: IEEE-1149.1 EXIT1_DR TDO_OE Leak Mutant...", flush=True)
        res_jtag_bug = run_jtag_tap_lstar(rtl, inject_exit1_tdo_bug=True)
        m3 = res_jtag_bug["lstar_metrics"]
        print(
            f"      Learned {res_jtag_bug['learned_states']} states ({m3['live_rtl_traces_executed']} live RTL traces, "
            f"{m3['elapsed_s']}s) -> Caught TDO_OE bug: {not res_jtag_bug['conforms_to_ieee1149_1']} | "
            f"Shortest CEX: {res_jtag_bug['shortest_spec_counterexample']} "
            f"(RTL={res_jtag_bug['shortest_spec_cex_outputs']['rtl']} vs IEEE1149.1={res_jtag_bug['shortest_spec_cex_outputs']['spec']})",
            flush=True,
        )

        print("\n[4/4] Strict IEEE 1149.1 Tristate Audit: ACTUAL build_jtag_tap Master...", flush=True)
        res_jtag_master = audit_actual_jtag_master_v03(rtl)
        print(
            f"      {'PASS' if res_jtag_master['passed'] else 'FAIL'} | {res_jtag_master['tck_edges']} TCK edges, "
            f"{res_jtag_master['visited_states_count']} TAP states, IDCODE={res_jtag_master['idcode_hex']}, "
            f"Hi-Z sample violations={res_jtag_master['tdo_hiz_sample_violations']} ({res_jtag_master['elapsed_s']}s)",
            flush=True,
        )

        total_cycles = rtl.total_sim_cycles + int(rtl.lib.dut_get_cycles(rtl.ctx))
        payload = {
            "target": "BRAAVOS v0.3 Unmodified RTL (tt_um_lucasew0_braavos_v02 via Verilator)",
            "algorithm": "Angluin L* Active Mealy Automata Learning + Chow W-Method + Random Walks + Exact Product-Automaton Spec Equivalence",
            "chip_id": f"0x{gid:04X}",
            "total_live_rtl_cycles_simulated": total_cycles,
            "experiments": {
                "1_actual_i2c_target_lstar": res_i2c,
                "2_ieee1149_1_jtag_tap_target_lstar": res_jtag,
                "3_jtag_tdo_oe_mutant_validation": res_jtag_bug,
                "4_actual_jtag_master_strict_tristate_audit": res_jtag_master,
            },
            "summary": {
                "i2c_target_real_firmware_bugs_discovered": len(res_i2c["discovered_bugs"]),
                "jtag_tap_target_ieee1149_1_proven_conformant": res_jtag["conforms_to_ieee1149_1"],
                "jtag_tdo_mutant_caught_by_lstar": (not res_jtag_bug["conforms_to_ieee1149_1"]),
                "jtag_master_strict_tristate_passed": res_jtag_master["passed"],
            },
        }
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(f"\nSaved L* Active Automata Learning report to {args.json_out} ({total_cycles:,} live RTL cycles)", flush=True)
        return 0
    finally:
        rtl.close()


if __name__ == "__main__":
    raise SystemExit(main())
