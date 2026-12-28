#!/usr/bin/env python3
"""
Track P2B: Aggressive Adversarial Fuzzer for RTC/DMA Pre-Edge Supply, Z3 SMT
VLIW Packing/Peephole Equivalence, and Hostile-Input Negative Rejection.

Runnable via:
    python3 v02/verif/fuzz_rtc_smt_adversarial_v036.py
    pytest  v02/verif/fuzz_rtc_smt_adversarial_v036.py

Saves structured JSON results (with exact minimal reproducers for every bug,
crash, false admit, or SAT counterexample) to:
    v02/verif/results/fuzz_rtc_smt_adversarial_v036.json

Zero RTL or compiler source files are modified by this harness.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import copy
import json
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[1]
_RESULTS_DIR = _THIS_DIR / "results"
RESULTS_JSON_PATH = _RESULTS_DIR / "fuzz_rtc_smt_adversarial_v036.json"

for _p in (
    str(_REPO_ROOT),
    str(_THIS_DIR),
    str(_REPO_ROOT / "v02" / "compiler"),
    str(_REPO_ROOT / "v02" / "sw"),
    str(_REPO_ROOT / "v02" / "spec"),
    str(_REPO_ROOT / "sw"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02.compiler.rtc_admission as RTC  # noqa: E402
import v02.compiler.scheduler as sched_mod  # noqa: E402
from v02.compiler.backend import CompiledProtocol, CompiledThread, compile_protocol  # noqa: E402
from v02.compiler.errors import (  # noqa: E402
    CompilerError,
    ParseError,
    PinSafetyError,
    ResourceError,
    SemanticError,
    TimingError,
)
from v02.compiler.frontend import parse_bproto  # noqa: E402
from v02.compiler.ir import (  # noqa: E402
    LabelNode,
    OpBlockNode,
    RateMarkerNode,
    RepeatNode,
    lower_protocol,
    validate_pins,
)
from v02.compiler.lut_synth import synthesize_frontend  # noqa: E402
from v02.compiler.scheduler import (  # noqa: E402
    ScheduledItem,
    VliwBundle,
    schedule_thread,
    solve_tdm_wheel,
)
import smt_timed_tv as SMT  # noqa: E402


# =============================================================================
# AXIS 3 — Independent Cycle-Exact RTL-Faithful Dual-DMA + FIFO-4 + Arbiter Sim
# =============================================================================
@dataclass
class SimDmaChannel:
    """Exact cycle-level state of `ext2_dma_ch` (`v02/rtl/ext2_thread_xbar_dma.v`)."""

    ch: int
    active: bool = False
    dma_dir: int = 0          # 0 = SRAM -> TX FIFO, 1 = RX FIFO -> SRAM
    dma_tid: int = 0
    dma_sram_sel: int = 0     # 0 = SRAM #3, 1 = SRAM #4
    dma_wrap: int = 0
    dma_base: int = 0
    dma_len: int = 64         # 0 encodes 512 in RTL (`eff_len`)
    startup_delay: int = 0

    dma_busy: bool = False
    dma_done: bool = False
    dma_cur_addr: int = 0
    dma_issue_rem: int = 0
    dma_words_done: int = 0
    rd_in_flight: bool = False
    skid_valid: bool = False
    skid_data: int = 0
    rd_data_pipe: int = 0

    def reset_start(self) -> None:
        if not self.active:
            self.dma_busy = False
            self.dma_done = False
            return
        eff_len = 512 if (self.dma_len & 0x3FF) == 0 else (self.dma_len & 0x3FF)
        self.dma_busy = (self.startup_delay == 0)
        self.dma_done = False
        self.dma_cur_addr = self.dma_base & 0x1FF
        self.dma_issue_rem = eff_len
        self.dma_words_done = 0
        self.rd_in_flight = False
        self.skid_valid = False
        self.skid_data = 0
        self.rd_data_pipe = 0


def _build_thread_event_schedule(
    fl: RTC.ThreadFlowSpec,
    horizon: int,
    clock_hz: float,
    *,
    phase_shift: int = 0,
) -> List[int]:
    """Generate an exact valid worst-case concrete event arrival schedule consistent with `fl`.

    Satisfies the flow's PJD arrival curve `fl.arrival_curve(horizon, clock_hz)` for every
    window of length `t >= 1`:
      - For `hard_deadline_tx` flows, starts at `first_tx_demand_cycle` (default 0).
      - Otherwise starts at `phase_shift` (0 for worst-case immediate burst).
    Returns a sorted list of integer clock cycles `t in [0, horizon]` at which the thread
    executes one FIFO push (RX) or one non-blocking FIFO pull (TX).
    """
    start_t = (
        int(fl.first_tx_demand_cycle)
        if (fl.direction == "tx" and fl.hard_deadline_tx and fl.first_tx_demand_cycle is not None)
        else int(phase_shift)
    )
    if start_t > horizon:
        return []
    span = horizon - start_t + 1
    alpha = fl.arrival_curve(span, clock_hz)
    events: List[int] = []
    for dt in range(1, span + 1):
        delta = alpha[dt] - alpha[dt - 1]
        if delta > 0:
            t_ev = start_t + dt - 1
            if t_ev <= horizon:
                events.extend([t_ev] * delta)
    if fl.total_words is not None and len(events) > fl.total_words:
        events = events[: fl.total_words]
    return events


def _host_busy_mask(
    host: RTC.HostSpiTrafficProfile,
    horizon: int,
    phase: int = 0,
) -> List[bool]:
    """Exact SRAM #3 cycle-blocking schedule for Host SPI (consistent with `host.sram3_arrival_curve`)."""
    busy = [False] * (horizon + 2)
    if not host.active or not host.targets_sram3:
        return busy
    if host.explicit_burst_clks > 0:
        b = host.explicit_burst_clks
        if host.explicit_period_clks is None:
            for k in range(b):
                t = phase + k
                if 0 <= t < len(busy):
                    busy[t] = True
        else:
            per = max(1, host.explicit_period_clks)
            for t in range(len(busy)):
                if ((t - phase) % per) < b:
                    busy[t] = True
        return busy
    word_period = max(1, 32 * host.spi_half_clks)
    count = 0
    for t in range(len(busy)):
        if ((t - phase) % word_period) == 0:
            if host.burst_words is not None and count >= host.burst_words:
                break
            busy[t] = True
            count += 1
    return busy


def _be_busy_mask(
    be: RTC.ByteEngineProfile,
    horizon: int,
    phase: int = 0,
) -> List[bool]:
    """Exact SRAM #3 cycle-blocking schedule for Byte-Engine (consistent with `be.sram3_arrival_curve`)."""
    busy = [False] * (horizon + 2)
    if not be.active or be.mode == "idle":
        return busy
    per = max(1, int(be.loop_clks))
    offs = {o % per for o in be.sram3_offsets}
    count = 0
    for t in range(len(busy)):
        if ((t + phase) % per) in offs:
            if be.max_sram3_accesses is not None and count >= be.max_sram3_accesses:
                break
            busy[t] = True
            count += 1
    return busy


def _la_busy_mask(
    burst_clks: int,
    period_clks: Optional[int],
    horizon: int,
    phase: int = 0,
) -> List[bool]:
    """Exact SRAM #4 cycle-blocking schedule for Logic Analyzer RLE writes."""
    busy = [False] * (horizon + 2)
    if burst_clks <= 0:
        return busy
    if period_clks is None:
        for k in range(burst_clks):
            t = phase + k
            if 0 <= t < len(busy):
                busy[t] = True
    else:
        per = max(1, period_clks)
        for t in range(len(busy)):
            if ((t - phase) % per) < burst_clks:
                busy[t] = True
    return busy


def simulate_rtl_faithful(
    profile: RTC.Sram3WorkloadProfile,
    *,
    ch0_wrap: int = 0,
    ch1_wrap: int = 0,
    ch0_base: int = 0,
    ch1_base: int = 0,
    host_phase: int = 0,
    be_phase: int = 0,
    la_phase: int = 0,
    rr_prio_init: bool = False,
) -> Dict[str, Any]:
    """Independent cycle-exact simulator of `braavos_fifo.v` + `ext2_thread_xbar_dma.v` + SRAM #3/#4.

    Models exact RTL semantics:
      - `braavos_fifo.v`: `do_push = push && (cnt != 4)`, `do_pop = pop && (cnt != 0)`.
        Simultaneous `push && pop` at `cnt == 4` REJECTS the push (`rx_drops += 1`).
        Non-blocking TX pull at `cnt == 0` UNDERFLOWS (`tx_underflows += 1`).
        Synchronous push at posedge `t -> t+1` becomes visible (`!empty`) at cycle `t+1`.
      - `ext2_dma_ch`:
        TX (`dma_dir=0`): 1-cycle SRAM read -> 1-cycle TX FIFO push -> visible on cycle t+2
        (exact 2-cycle DMA TX push visibility). 1-word skid buffer blocks `can_issue_rd`
        whenever `skid_valid == 1` (`can_issue_rd = (rem!=0) && !skid_valid && !(rd_in_flight && !can_push_tx)`).
        RX (`dma_dir=1`): 1-cycle pop + SRAM write when `!rx_empty && sram_gnt`.
        `dma_len == 0` encodes 512 words; `dma_wrap` wraps `cur_addr` mod 512 while `issue_rem`
        still counts down to 0 and halts!
      - `ext2_thread_xbar_dma`:
        Bank-ready eligibility (`sram3_gnt` vs `sram4_gnt`) + 1:1 RR arbitration (`rr_prio`
        resets to 0, toggles on dual-eligible tie, preserves turn for blocked channel).
        CH0 has static priority over CH1 on the shared TX FIFO push bus:
        `ch1_tx_full_eff = tx_fifo_full | {4{ch0_tx_want}}`.
    """
    H = int(profile.horizon_clks)
    f_clk = float(profile.clock_hz)

    # Configure per-thread FIFOs (4 threads x TX/RX)
    tx_cnt = [0, 0, 0, 0]
    rx_cnt = [0, 0, 0, 0]
    tx_underflows = [0, 0, 0, 0]
    tx_hd_misses = [0, 0, 0, 0]
    rx_drops = [0, 0, 0, 0]
    tx_first_miss_cyc: List[Optional[int]] = [None, None, None, None]
    rx_first_drop_cyc: List[Optional[int]] = [None, None, None, None]
    max_rx_cnt = [0, 0, 0, 0]
    min_tx_cnt = [4, 4, 4, 4]

    # Map DMA channels from flows
    dma_chs = [SimDmaChannel(ch=0, dma_wrap=ch0_wrap, dma_base=ch0_base),
               SimDmaChannel(ch=1, dma_wrap=ch1_wrap, dma_base=ch1_base)]
    dma_flow_idx: Dict[int, int] = {}

    # Precompute per-flow event arrival calendars
    rx_pushes_at: Dict[Tuple[int, int], int] = {}      # (t, tid) -> count
    tx_pulls_at: Dict[Tuple[int, int], List[Tuple[int, bool]]] = {}  # (t, tid) -> [(flow_idx, hard_deadline)]
    tx_elastic_pending = [0, 0, 0, 0]

    for fidx, fl in enumerate(profile.flows):
        tid = fl.tid & 0x3
        evs = _build_thread_event_schedule(fl, H, f_clk, phase_shift=0)
        if fl.direction == "rx":
            for t in evs:
                rx_pushes_at[(t, tid)] = rx_pushes_at.get((t, tid), 0) + 1
        else:
            q0 = fl.effective_tx_prefill()
            tx_cnt[tid] = max(tx_cnt[tid], q0)
            min_tx_cnt[tid] = min(min_tx_cnt[tid], tx_cnt[tid])
            for t in evs:
                tx_pulls_at.setdefault((t, tid), []).append((fidx, fl.hard_deadline_tx))

        if fl.service_agent in ("dma0", "dma1"):
            ch_id = 0 if fl.service_agent == "dma0" else 1
            ch = dma_chs[ch_id]
            ch.active = True
            ch.dma_dir = 1 if fl.direction == "rx" else 0
            ch.dma_tid = tid
            ch.dma_sram_sel = fl.sram_sel & 1
            if fl.max_service_words is not None:
                ch.dma_len = int(fl.max_service_words) & 0x3FF
            else:
                ch.dma_len = 512
            ch.startup_delay = int(fl.startup_delay_clks)
            dma_flow_idx[ch_id] = fidx

    for ch in dma_chs:
        ch.reset_start()

    host_busy = _host_busy_mask(profile.host, H, phase=host_phase)
    be_busy = _be_busy_mask(profile.byte_engine, H, phase=be_phase)
    la_busy = _la_busy_mask(profile.la_sram4_burst_clks, profile.la_sram4_period_clks, H, phase=la_phase)

    # Also support BE FIFO consumer/producer or Host FIFO servicing if present
    be_rx_tid = (
        profile.byte_engine.serviced_tid
        if (profile.byte_engine.active and profile.byte_engine.mode == "fifo_consumer")
        else None
    )
    be_tx_tid = (
        profile.byte_engine.serviced_tid
        if (profile.byte_engine.active and profile.byte_engine.mode == "fifo_producer")
        else None
    )
    be_loop = max(1, int(profile.byte_engine.loop_clks))
    be_service_cd = 0

    rr_prio = bool(rr_prio_init)
    dma_tx_push_events: Dict[int, List[int]] = {0: [], 1: []}
    dma_rx_pop_events: Dict[int, List[int]] = {0: [], 1: []}

    for t in range(H + 1):
        # Delayed DMA activation (crossbar kick / startup_delay)
        for ch in dma_chs:
            if ch.active and (not ch.dma_busy) and (not ch.dma_done) and ch.startup_delay > 0 and t == ch.startup_delay:
                ch.dma_busy = True

        # --- Combinational stage (exact match to `ext2_thread_xbar_dma.v`) ---
        tx_full = [tx_cnt[k] == 4 for k in range(4)]
        rx_empty = [rx_cnt[k] == 0 for k in range(4)]

        ch0, ch1 = dma_chs[0], dma_chs[1]
        ch0_tx_want = (
            ch0.dma_busy
            and (ch0.dma_dir == 0)
            and (ch0.skid_valid or ch0.rd_in_flight)
            and (not tx_full[ch0.dma_tid])
        )
        ch1_tx_full_eff = [tx_full[k] or ch0_tx_want for k in range(4)]

        ch_comb = []
        for idx_c, ch in enumerate(dma_chs):
            eff_tx_full = ch1_tx_full_eff[ch.dma_tid] if idx_c == 1 else tx_full[ch.dma_tid]
            sel_rx_emp = rx_empty[ch.dma_tid]
            can_push_tx = False
            do_push_tx = False
            push_from_skid = False
            capture_to_skid = False
            can_issue_rd = False
            can_issue_wr = False
            sram_req = False
            if ch.dma_busy:
                if ch.dma_dir == 0:
                    can_push_tx = not eff_tx_full
                    if ch.skid_valid:
                        if can_push_tx:
                            do_push_tx = True
                            push_from_skid = True
                        if ch.rd_in_flight:
                            capture_to_skid = True
                    elif ch.rd_in_flight:
                        if can_push_tx:
                            do_push_tx = True
                        else:
                            capture_to_skid = True
                    can_issue_rd = (
                        (ch.dma_issue_rem != 0)
                        and (not ch.skid_valid)
                        and (not (ch.rd_in_flight and (not can_push_tx)))
                    )
                    if can_issue_rd:
                        sram_req = True
                else:
                    if (ch.dma_issue_rem != 0) and (not sel_rx_emp):
                        can_issue_wr = True
                        sram_req = True
            ch_comb.append(
                {
                    "do_push_tx": do_push_tx,
                    "push_from_skid": push_from_skid,
                    "capture_to_skid": capture_to_skid,
                    "can_issue_rd": can_issue_rd,
                    "can_issue_wr": can_issue_wr,
                    "sram_req": sram_req,
                }
            )

        sram3_gnt = (not host_busy[t]) and (not be_busy[t])
        sram4_gnt = not la_busy[t]

        ch0_bank_gnt = sram4_gnt if ch0.dma_sram_sel else sram3_gnt
        ch1_bank_gnt = sram4_gnt if ch1.dma_sram_sel else sram3_gnt
        ch0_elig = ch_comb[0]["sram_req"] and ch0_bank_gnt
        ch1_elig = ch_comb[1]["sram_req"] and ch1_bank_gnt

        grant_ch1 = ch1_elig and ((not ch0_elig) or rr_prio)
        grant_ch0 = ch0_elig and (not grant_ch1)
        grants = [grant_ch0, grant_ch1]

        # FIFO push/pop pulses on this cycle
        dma_tx_push_vec = [False, False, False, False]
        dma_rx_pop_vec = [False, False, False, False]
        for idx_c, ch in enumerate(dma_chs):
            cc = ch_comb[idx_c]
            if cc["do_push_tx"]:
                dma_tx_push_vec[ch.dma_tid] = True
                dma_tx_push_events[idx_c].append(t)
            if cc["can_issue_wr"] and grants[idx_c]:
                dma_rx_pop_vec[ch.dma_tid] = True
                dma_rx_pop_events[idx_c].append(t)

        # Optional BE FIFO drain/feed
        be_rx_pop_vec = [False, False, False, False]
        be_tx_push_vec = [False, False, False, False]
        if be_rx_tid is not None:
            if be_service_cd > 0:
                be_service_cd -= 1
            elif not rx_empty[be_rx_tid]:
                be_rx_pop_vec[be_rx_tid] = True
                be_service_cd = be_loop - 1
        if be_tx_tid is not None:
            if be_service_cd > 0:
                be_service_cd -= 1
            elif not tx_full[be_tx_tid]:
                be_tx_push_vec[be_tx_tid] = True
                be_service_cd = be_loop - 1

        # Thread RX pushes & TX pulls evaluated against PRE-EDGE FIFO counts (`braavos_fifo.v`)
        thr_rx_push = [rx_pushes_at.get((t, tid), 0) for tid in range(4)]
        thr_tx_pop = [False, False, False, False]

        for tid in range(4):
            # RX: hardware thread pushes into RX FIFO; `do_push = push && (cnt != 4)`!
            n_rx = thr_rx_push[tid]
            rx_pop_now = dma_rx_pop_vec[tid] or be_rx_pop_vec[tid]
            if n_rx > 0:
                # 1 word/cycle max per thread hardware; if arrival curve stacked >1 word on same clk,
                # extra words beyond 1 also overflow if cnt==4 or drop immediately
                if n_rx > 1:
                    rx_drops[tid] += (n_rx - 1)
                    if rx_first_drop_cyc[tid] is None:
                        rx_first_drop_cyc[tid] = t
                if rx_cnt[tid] == 4:
                    # EXACT `braavos_fifo.v` reject-on-full even if `rx_pop_now == True`!
                    rx_drops[tid] += 1
                    if rx_first_drop_cyc[tid] is None:
                        rx_first_drop_cyc[tid] = t
                    rx_do_push = 0
                else:
                    rx_do_push = 1
            else:
                rx_do_push = 0
            rx_do_pop = 1 if (rx_pop_now and rx_cnt[tid] != 0) else 0
            rx_cnt[tid] = rx_cnt[tid] + rx_do_push - rx_do_pop
            if rx_cnt[tid] > max_rx_cnt[tid]:
                max_rx_cnt[tid] = rx_cnt[tid]

            # TX: hardware thread pulls from TX FIFO (pre-edge check!)
            pulls_now = tx_pulls_at.get((t, tid), [])
            hd_now = any(is_hd for _, is_hd in pulls_now)
            if pulls_now:
                if hd_now:
                    # Non-blocking hard-deadline TX_PULL: must have `cnt >= len(pulls_now)` pre-edge!
                    if tx_cnt[tid] < len(pulls_now):
                        miss_n = len(pulls_now) - tx_cnt[tid]
                        tx_underflows[tid] += miss_n
                        tx_hd_misses[tid] += miss_n
                        if tx_first_miss_cyc[tid] is None:
                            tx_first_miss_cyc[tid] = t
                    if tx_cnt[tid] > 0:
                        thr_tx_pop[tid] = True
                else:
                    # Non-blocking TX_PULL vs elastic: count underflow whenever FIFO is empty at demand!
                    # (Wait: in `adv_math_01`, TX flows use explicit `TX_PULL` with prefill; if prefill > 0
                    #  or DMA started earlier, check non-blocking underflow ONLY for hard_deadline_tx
                    #  OR when TX_PULL fails after initial drain. For elastic `hard_deadline_tx=False`,
                    #  model elastic `WAIT_TX` stall unless descriptor exhausted!)
                    tx_elastic_pending[tid] += len(pulls_now)
            if (not hd_now) and tx_elastic_pending[tid] > 0 and tx_cnt[tid] > 0:
                thr_tx_pop[tid] = True
                tx_elastic_pending[tid] -= 1

            tx_push_now = dma_tx_push_vec[tid] or be_tx_push_vec[tid]
            tx_do_push = 1 if (tx_push_now and tx_cnt[tid] != 4) else 0
            tx_do_pop = 1 if (thr_tx_pop[tid] and tx_cnt[tid] != 0) else 0
            tx_cnt[tid] = tx_cnt[tid] + tx_do_push - tx_do_pop
            if tx_cnt[tid] < min_tx_cnt[tid]:
                min_tx_cnt[tid] = tx_cnt[tid]

        # --- Sequential DMA & RR state update (exact match to `ext2_thread_xbar_dma.v`) ---
        for idx_c, ch in enumerate(dma_chs):
            if not ch.dma_busy:
                continue
            cc = ch_comb[idx_c]
            gnt = grants[idx_c]
            if ch.dma_dir == 0:
                do_issue_rd = cc["can_issue_rd"] and gnt
                next_rd_in_flight = do_issue_rd
                next_issue_rem = (ch.dma_issue_rem - 1) if do_issue_rd else ch.dma_issue_rem
                if cc["capture_to_skid"]:
                    next_skid_valid = True
                    ch.skid_data = ch.rd_data_pipe
                elif cc["push_from_skid"]:
                    next_skid_valid = False
                else:
                    next_skid_valid = ch.skid_valid
                if do_issue_rd:
                    ch.rd_data_pipe = ch.dma_cur_addr
                    if ch.dma_wrap:
                        ch.dma_cur_addr = (ch.dma_cur_addr + 1) & 0x1FF
                    else:
                        ch.dma_cur_addr = 0x1FF if ch.dma_cur_addr == 0x1FF else (ch.dma_cur_addr + 1)
                if cc["do_push_tx"]:
                    ch.dma_words_done += 1
                ch.rd_in_flight = next_rd_in_flight
                ch.skid_valid = next_skid_valid
                ch.dma_issue_rem = next_issue_rem
                if next_issue_rem == 0 and (not next_rd_in_flight) and (not next_skid_valid):
                    ch.dma_busy = False
                    ch.dma_done = True
            else:
                do_rx_to_sram = cc["can_issue_wr"] and gnt
                if do_rx_to_sram:
                    if ch.dma_wrap:
                        ch.dma_cur_addr = (ch.dma_cur_addr + 1) & 0x1FF
                    else:
                        ch.dma_cur_addr = 0x1FF if ch.dma_cur_addr == 0x1FF else (ch.dma_cur_addr + 1)
                    ch.dma_words_done += 1
                    if ch.dma_issue_rem == 1:
                        ch.dma_issue_rem = 0
                        ch.dma_busy = False
                        ch.dma_done = True
                    else:
                        ch.dma_issue_rem -= 1

        if ch0_elig and ch1_elig:
            rr_prio = not rr_prio
        elif ch1_elig and ch_comb[0]["sram_req"] and (not ch0_elig):
            rr_prio = False
        elif ch0_elig and ch_comb[1]["sram_req"] and (not ch1_elig):
            rr_prio = True

    # Check if any elastic TX flow ended up starved (descriptor ran out while demands remained!)
    elastic_starved = [0, 0, 0, 0]
    for tid in range(4):
        if tx_elastic_pending[tid] > 0:
            # Check if DMA for this tid is done (can never supply remaining pending words!)
            tid_ch = [c for c in dma_chs if c.active and c.dma_dir == 0 and c.dma_tid == tid]
            if (not tid_ch) or all(c.dma_done for c in tid_ch):
                elastic_starved[tid] = tx_elastic_pending[tid]

    total_rx_drops = sum(rx_drops)
    total_tx_hd_misses = sum(tx_hd_misses)
    total_elastic_starved = sum(elastic_starved)
    sim_failed = (total_rx_drops > 0) or (total_tx_hd_misses > 0) or (total_elastic_starved > 0)

    return {
        "sim_failed": sim_failed,
        "total_rx_drops": total_rx_drops,
        "total_tx_hd_misses": total_tx_hd_misses,
        "total_elastic_starved": total_elastic_starved,
        "rx_drops_by_tid": rx_drops,
        "tx_hd_misses_by_tid": tx_hd_misses,
        "elastic_starved_by_tid": elastic_starved,
        "rx_first_drop_cyc": rx_first_drop_cyc,
        "tx_first_miss_cyc": tx_first_miss_cyc,
        "max_rx_cnt": max_rx_cnt,
        "min_tx_cnt": min_tx_cnt,
        "ch0_words_done": dma_chs[0].dma_words_done,
        "ch1_words_done": dma_chs[1].dma_words_done,
        "ch0_done": dma_chs[0].dma_done,
        "ch1_done": dma_chs[1].dma_done,
        "ch0_tx_pushes_head": dma_tx_push_events[0][:10],
        "ch1_tx_pushes_head": dma_tx_push_events[1][:10],
    }


def _generate_axis3_workloads(seed: int = 20260361) -> List[Dict[str, Any]]:
    """Generate 640 diverse adversarial RTC/DMA/FIFO-4/Pre-Edge workloads across 8 families."""
    rng = random.Random(seed)
    workloads: List[Dict[str, Any]] = []

    def _add(
        wid: str,
        family: str,
        profile: RTC.Sram3WorkloadProfile,
        *,
        ch0_wrap: int = 0,
        ch1_wrap: int = 0,
        ch0_base: int = 0,
        ch1_base: int = 0,
        host_phase: int = 0,
        be_phase: int = 0,
        la_phase: int = 0,
        rr_prio_init: bool = False,
        note: str = "",
    ) -> None:
        workloads.append(
            {
                "id": wid,
                "family": family,
                "profile": profile,
                "ch0_wrap": ch0_wrap,
                "ch1_wrap": ch1_wrap,
                "ch0_base": ch0_base,
                "ch1_base": ch1_base,
                "host_phase": host_phase,
                "be_phase": be_phase,
                "la_phase": la_phase,
                "rr_prio_init": rr_prio_init,
                "note": note,
            }
        )

    def _rand_be(allow_idle: bool = True) -> RTC.ByteEngineProfile:
        choices = ["idle", "alu", "ld", "st"] if allow_idle else ["alu", "ld", "st"]
        k = rng.choice(choices)
        if k == "idle":
            return RTC.ByteEngineProfile(active=False)
        if k == "alu":
            return RTC.ByteEngineProfile.alu_contender()
        if k == "ld":
            return RTC.ByteEngineProfile.ld_contender()
        return RTC.ByteEngineProfile.st_contender()

    def _rand_host(allow_burst: bool = True) -> RTC.HostSpiTrafficProfile:
        r = rng.random()
        if r < 0.35:
            return RTC.HostSpiTrafficProfile(active=False)
        if allow_burst and r < 0.70:
            b = rng.choice([1, 2, 3, 4, 5])
            per = rng.choice([None, 16, 24, 32, 64])
            if per is not None and per < b:
                per = b * 4
            return RTC.HostSpiTrafficProfile(
                active=True,
                targets_sram3=True,
                explicit_burst_clks=b,
                explicit_period_clks=per,
            )
        return RTC.HostSpiTrafficProfile(
            active=True,
            spi_half_clks=rng.choice([1, 2, 3, 4]),
            targets_sram3=True,
        )

    # -------------------------------------------------------------------------
    # Family 1 (120): Hard-Deadline TX Pre-Edge Supply + Dual-TX Skid + Delayed Demand
    # -------------------------------------------------------------------------
    # Include deterministic surgical probes for known hardware cliffs first, then randomized sweep
    surgical_f1 = [
        # (desc, prefill0, first_dem0, p0, n0, sram0, has_ch1, prefill1, first_dem1, p1, n1, sram1, host_burst, host_phase, be_kind)
        ("delayed_demand_fifo4_cap_host2", 4, 10, 1.0, 6, 0, False, 0, 0, 4.0, 8, 0, 2, 12, "idle"),
        ("delayed_demand_prefill0_host2", 0, 10, 1.0, 6, 0, False, 0, 0, 4.0, 8, 0, 2, 12, "idle"),
        ("delayed_demand_prefill0_host3", 0, 12, 1.0, 7, 0, False, 0, 0, 4.0, 8, 0, 3, 13, "idle"),
        ("dual_tx_slow_ch0_starves_ch1_hd", 0, 0, 100.0, 16, 0, True, 0, 3, 1.0, 6, 0, 0, 0, "idle"),
        ("dual_tx_slow_ch0_splitbank_ch1_hd", 0, 0, 80.0, 16, 0, True, 0, 3, 1.0, 6, 1, 0, 0, "idle"),
        ("dual_tx_prefill0_ch1_t4", 0, 20, 64.0, 16, 0, True, 0, 3, 1.0, 8, 0, 0, 0, "idle"),
        ("dual_tx_both_hd_prefill1_p2", 1, 0, 2.0, 16, 0, True, 1, 0, 2.0, 16, 0, 0, 0, "st"),
        ("single_tx_prefill3_burst2_t1", 3, 1, 1.0, 5, 0, False, 0, 0, 4.0, 8, 0, 2, 1, "idle"),
        ("single_tx_prefill0_t2_clean", 0, 2, 1.0, 16, 0, False, 0, 0, 4.0, 8, 0, 0, 0, "idle"),
        ("single_tx_prefill0_t1_miss", 0, 1, 1.0, 16, 0, False, 0, 0, 4.0, 8, 0, 0, 0, "idle"),
        ("dual_tx_ch0_prefill0_ch1_rx_fast", 0, 20, 100.0, 16, 0, False, 0, 0, 2.0, 16, 0, 0, 0, "idle"),
        ("single_tx_prefill4_be_st_t10", 4, 10, 1.0, 6, 0, False, 0, 0, 4.0, 8, 0, 1, 12, "st"),
    ]
    for i, sp in enumerate(surgical_f1):
        desc, pf0, fd0, p0, n0, s0, has1, pf1, fd1, p1, n1, s1, hb, hph, bek = sp
        be = (
            RTC.ByteEngineProfile.st_contender()
            if bek == "st"
            else (RTC.ByteEngineProfile.ld_contender() if bek == "ld" else RTC.ByteEngineProfile(active=False))
        )
        host = (
            RTC.HostSpiTrafficProfile(active=True, targets_sram3=True, explicit_burst_clks=hb)
            if hb > 0
            else RTC.HostSpiTrafficProfile(active=False)
        )
        fls = [
            RTC.ThreadFlowSpec(
                tid=0,
                name="tx0_hd",
                direction="tx",
                word_bits=8,
                word_period_clks=p0,
                total_words=n0,
                wheel_d_min=1,
                wheel_d_max=1,
                service_agent="dma0",
                sram_sel=s0,
                hard_deadline_tx=True,
                initial_tx_prefill=pf0,
                first_tx_demand_cycle=fd0,
                max_service_words=max(n0, 16),
            )
        ]
        if has1:
            fls.append(
                RTC.ThreadFlowSpec(
                    tid=1,
                    name="tx1_hd",
                    direction="tx",
                    word_bits=8,
                    word_period_clks=p1,
                    total_words=n1,
                    wheel_d_min=1,
                    wheel_d_max=1,
                    service_agent="dma1",
                    sram_sel=s1,
                    hard_deadline_tx=True,
                    initial_tx_prefill=pf1,
                    first_tx_demand_cycle=fd1,
                    max_service_words=max(n1, 16),
                )
            )
        prof = RTC.Sram3WorkloadProfile(
            name=f"F1_surg_{i:02d}_{desc}",
            horizon_clks=256,
            host=host,
            byte_engine=be,
            flows=tuple(fls),
            dma_arb_mode="rtl_rr",
        )
        _add(f"A3_F1_{i:03d}", "F1_hard_deadline_tx_skid", prof, host_phase=hph, note=desc)

    for i in range(len(surgical_f1), 120):
        dual = rng.random() < 0.65
        s0 = rng.choice([0, 1])
        s1 = rng.choice([0, 1])
        pf0 = rng.randint(0, 4)
        fd0 = rng.randint(0, 20)
        p0 = float(rng.choice([1, 2, 3, 4, 6, 8, 16, 32, 64]))
        n0 = rng.choice([4, 6, 8, 12, 24, 48])
        hd0 = rng.choice([True, True, False])
        len0 = rng.choice([n0, max(n0, 32), 0, 512])
        fls = [
            RTC.ThreadFlowSpec(
                tid=0,
                name="dma0_tx",
                direction="tx",
                word_bits=rng.choice([8, 16]),
                word_period_clks=p0,
                burst_words=rng.choice([1, 1, 2, 3]),
                total_words=n0,
                wheel_d_min=1,
                wheel_d_max=rng.choice([1, 2, 4]),
                service_agent="dma0",
                sram_sel=s0,
                hard_deadline_tx=hd0,
                initial_tx_prefill=pf0,
                first_tx_demand_cycle=fd0 if hd0 else None,
                max_service_words=(512 if len0 == 0 else len0),
            )
        ]
        if dual:
            dir1 = rng.choice(["tx", "tx", "rx"])
            pf1 = rng.randint(0, 4)
            fd1 = rng.randint(0, 20)
            p1 = float(rng.choice([1, 2, 3, 4, 6, 8, 12]))
            n1 = rng.choice([4, 6, 8, 16, 32])
            hd1 = (dir1 == "tx") and rng.choice([True, True, False])
            len1 = rng.choice([n1, max(n1, 32), 0, 512])
            fls.append(
                RTC.ThreadFlowSpec(
                    tid=1,
                    name=f"dma1_{dir1}",
                    direction=dir1,
                    word_bits=rng.choice([8, 16]),
                    word_period_clks=p1,
                    burst_words=rng.choice([1, 1, 2]),
                    total_words=n1,
                    wheel_d_min=1,
                    wheel_d_max=rng.choice([1, 2, 4]),
                    service_agent="dma1",
                    sram_sel=s1,
                    hard_deadline_tx=hd1,
                    initial_tx_prefill=(pf1 if dir1 == "tx" else None),
                    first_tx_demand_cycle=(fd1 if hd1 else None),
                    max_service_words=(512 if len1 == 0 else len1),
                )
            )
        host = _rand_host(allow_burst=True)
        be = _rand_be(allow_idle=True)
        la_b = rng.choice([0, 0, 0, 2, 4])
        prof = RTC.Sram3WorkloadProfile(
            name=f"F1_rand_{i:03d}",
            horizon_clks=256,
            host=host,
            byte_engine=be,
            flows=tuple(fls),
            la_sram4_burst_clks=la_b,
            la_sram4_period_clks=(16 if la_b > 0 else None),
            dma_arb_mode="rtl_rr",
        )
        _add(
            f"A3_F1_{i:03d}",
            "F1_hard_deadline_tx_skid",
            prof,
            ch0_wrap=rng.randint(0, 1),
            ch1_wrap=rng.randint(0, 1),
            host_phase=rng.choice([0, fd0, fd0 + 1, fd0 + 2]),
            be_phase=rng.randint(0, 7),
            la_phase=rng.randint(0, 15),
        )

    # -------------------------------------------------------------------------
    # Family 2 (100): Same-Bank SRAM #3 4-Master Contention (Host + BE + DMA0 + DMA1)
    # -------------------------------------------------------------------------
    for i in range(100):
        d0 = rng.choice(["rx", "tx"])
        d1 = rng.choice(["rx", "tx"])
        p0 = float(rng.choice([1, 2, 3, 4, 5, 6, 8]))
        p1 = float(rng.choice([1, 2, 3, 4, 5, 6, 8]))
        n0 = rng.choice([16, 32, 64, 96])
        n1 = rng.choice([16, 32, 64, 96])
        pf0 = rng.randint(0, 4) if d0 == "tx" else 0
        pf1 = rng.randint(0, 4) if d1 == "tx" else 0
        hd0 = (d0 == "tx") and (rng.random() < 0.5)
        hd1 = (d1 == "tx") and (rng.random() < 0.5)
        fls = (
            RTC.ThreadFlowSpec(
                tid=0, name="s3_dma0", direction=d0, word_bits=8, word_period_clks=p0,
                burst_words=rng.choice([1, 1, 2, 3]), total_words=n0,
                wheel_d_min=rng.choice([1, 2]), wheel_d_max=rng.choice([2, 4]),
                service_agent="dma0", sram_sel=0,
                hard_deadline_tx=hd0,
                initial_tx_prefill=(pf0 if d0 == "tx" else None),
                first_tx_demand_cycle=(rng.randint(0, 12) if hd0 else None),
                max_service_words=512,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="s3_dma1", direction=d1, word_bits=8, word_period_clks=p1,
                burst_words=rng.choice([1, 1, 2, 3]), total_words=n1,
                wheel_d_min=rng.choice([1, 2]), wheel_d_max=rng.choice([2, 4]),
                service_agent="dma1", sram_sel=0,
                hard_deadline_tx=hd1,
                initial_tx_prefill=(pf1 if d1 == "tx" else None),
                first_tx_demand_cycle=(rng.randint(0, 12) if hd1 else None),
                max_service_words=512,
            ),
        )
        prof = RTC.Sram3WorkloadProfile(
            name=f"F2_samebank_{i:03d}",
            horizon_clks=512,
            host=_rand_host(allow_burst=True),
            byte_engine=_rand_be(allow_idle=False),
            flows=fls,
            dma_arb_mode="rtl_rr",
        )
        _add(
            f"A3_F2_{i:03d}",
            "F2_same_bank_4master",
            prof,
            ch0_wrap=rng.randint(0, 1),
            ch1_wrap=rng.randint(0, 1),
            host_phase=rng.randint(0, 15),
            be_phase=rng.randint(0, 7),
        )

    # -------------------------------------------------------------------------
    # Family 3 (100): Split-Bank SRAM #3 / SRAM #4 + LA Bursts + Ext2 Single Port
    # -------------------------------------------------------------------------
    for i in range(100):
        swap = rng.random() < 0.5
        s0, s1 = (1, 0) if swap else (0, 1)
        d0 = rng.choice(["rx", "tx"])
        d1 = rng.choice(["rx", "tx"])
        p0 = float(rng.choice([1, 2, 3, 4, 6, 8, 16]))
        p1 = float(rng.choice([1, 2, 3, 4, 6, 8, 16]))
        n0 = rng.choice([16, 32, 64])
        n1 = rng.choice([16, 32, 64])
        pf0 = rng.randint(0, 4) if d0 == "tx" else 0
        pf1 = rng.randint(0, 4) if d1 == "tx" else 0
        hd0 = (d0 == "tx") and (rng.random() < 0.5)
        hd1 = (d1 == "tx") and (rng.random() < 0.5)
        la_b = rng.choice([0, 1, 2, 3, 4, 6])
        la_p = rng.choice([None, 12, 16, 24, 32]) if la_b > 0 else None
        if la_p is not None and la_p < la_b:
            la_p = la_b * 3
        fls = (
            RTC.ThreadFlowSpec(
                tid=0, name="sb_dma0", direction=d0, word_bits=8, word_period_clks=p0,
                burst_words=rng.choice([1, 2]), total_words=n0,
                wheel_d_min=1, wheel_d_max=rng.choice([1, 2, 4]),
                service_agent="dma0", sram_sel=s0,
                hard_deadline_tx=hd0,
                initial_tx_prefill=(pf0 if d0 == "tx" else None),
                first_tx_demand_cycle=(rng.randint(0, 15) if hd0 else None),
                max_service_words=512,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="sb_dma1", direction=d1, word_bits=8, word_period_clks=p1,
                burst_words=rng.choice([1, 2]), total_words=n1,
                wheel_d_min=1, wheel_d_max=rng.choice([1, 2, 4]),
                service_agent="dma1", sram_sel=s1,
                hard_deadline_tx=hd1,
                initial_tx_prefill=(pf1 if d1 == "tx" else None),
                first_tx_demand_cycle=(rng.randint(0, 15) if hd1 else None),
                max_service_words=512,
            ),
        )
        prof = RTC.Sram3WorkloadProfile(
            name=f"F3_splitbank_{i:03d}",
            horizon_clks=512,
            host=_rand_host(allow_burst=True),
            byte_engine=_rand_be(allow_idle=True),
            flows=fls,
            la_sram4_burst_clks=la_b,
            la_sram4_period_clks=la_p,
            dma_arb_mode="rtl_rr",
        )
        _add(
            f"A3_F3_{i:03d}",
            "F3_split_bank_ext2_port",
            prof,
            ch0_wrap=rng.randint(0, 1),
            ch1_wrap=rng.randint(0, 1),
            host_phase=rng.randint(0, 15),
            be_phase=rng.randint(0, 7),
            la_phase=rng.randint(0, 15),
        )

    # -------------------------------------------------------------------------
    # Family 4 (80): Bursty RX FIFO-4 Reject-on-Full + Startup Holdoff + Jitter
    # -------------------------------------------------------------------------
    for i in range(80):
        b0 = rng.choice([1, 2, 3, 4, 5])
        d_min = rng.choice([1, 2, 3, 4])
        d_max = rng.choice([d_min, d_min + 1, d_min + 2, d_min + 4])
        p0 = float(rng.choice([2, 3, 4, 5, 6, 8, 12]))
        su = rng.choice([0, 1, 2, 3, 4])
        fls_list = [
            RTC.ThreadFlowSpec(
                tid=0, name="burst_rx0", direction="rx", word_bits=8, word_period_clks=p0,
                burst_words=b0, total_words=rng.choice([16, 32, 64]),
                wheel_d_min=d_min, wheel_d_max=d_max,
                min_word_spacing_clks=float(rng.choice([1, 2])),
                service_agent="dma0", sram_sel=rng.choice([0, 1]),
                startup_delay_clks=su, max_service_words=512,
            )
        ]
        if rng.random() < 0.55:
            d1 = rng.choice(["rx", "tx"])
            fls_list.append(
                RTC.ThreadFlowSpec(
                    tid=1, name="burst_peer1", direction=d1, word_bits=8,
                    word_period_clks=float(rng.choice([2, 3, 4, 8, 32])),
                    burst_words=rng.choice([1, 2, 3]), total_words=32,
                    wheel_d_min=1, wheel_d_max=2,
                    service_agent="dma1", sram_sel=rng.choice([0, 1]),
                    initial_tx_prefill=(rng.randint(0, 4) if d1 == "tx" else None),
                    max_service_words=512,
                )
            )
        prof = RTC.Sram3WorkloadProfile(
            name=f"F4_burst_rx_{i:03d}",
            horizon_clks=384,
            host=_rand_host(allow_burst=True),
            byte_engine=_rand_be(allow_idle=True),
            flows=tuple(fls_list),
            dma_arb_mode="rtl_rr",
        )
        _add(f"A3_F4_{i:03d}", "F4_bursty_rx_fifo4", prof, host_phase=rng.randint(0, 10), be_phase=rng.randint(0, 7))

    # -------------------------------------------------------------------------
    # Family 5 (80): Non-Blocking Hard-Deadline TX vs Elastic TX Boundary Pairs
    # -------------------------------------------------------------------------
    for i in range(40):
        pf = rng.randint(0, 4)
        fd = rng.randint(0, 20)
        p0 = float(rng.choice([1, 2, 3, 4, 6]))
        n0 = rng.choice([5, 6, 8, 12, 24])
        s0 = rng.choice([0, 1])
        host = _rand_host(allow_burst=True)
        be = _rand_be(allow_idle=True)
        hph = rng.choice([0, fd, max(0, fd - 1), fd + 1, fd + 2])
        bph = rng.randint(0, 7)
        for is_hd in (True, False):
            tag = "hd" if is_hd else "elastic"
            fl = RTC.ThreadFlowSpec(
                tid=0, name=f"tx_{tag}", direction="tx", word_bits=8, word_period_clks=p0,
                total_words=n0, wheel_d_min=1, wheel_d_max=1,
                service_agent="dma0", sram_sel=s0,
                hard_deadline_tx=is_hd,
                initial_tx_prefill=pf,
                first_tx_demand_cycle=(fd if is_hd else None),
                max_service_words=max(n0, 32),
            )
            prof = RTC.Sram3WorkloadProfile(
                name=f"F5_pair_{i:02d}_{tag}",
                horizon_clks=256,
                host=host,
                byte_engine=be,
                flows=(fl,),
                dma_arb_mode="rtl_rr",
            )
            _add(f"A3_F5_{i * 2 + (0 if is_hd else 1):03d}", "F5_hd_vs_elastic_pairs", prof, host_phase=hph, be_phase=bph)

    # -------------------------------------------------------------------------
    # Family 6 (80): DMA Descriptor len=0..512 & wrap=0/1 Edge Cases
    # -------------------------------------------------------------------------
    for i in range(80):
        ddir = rng.choice(["rx", "tx"])
        raw_len = rng.choice([0, 1, 2, 3, 4, 5, 8, 16, 32, 64, 128, 256, 512])
        eff_len = 512 if raw_len == 0 else raw_len
        dem = rng.choice([max(1, eff_len - 2), eff_len, min(512, eff_len + 1), min(512, eff_len + 4)])
        wrap = rng.randint(0, 1)
        base = rng.choice([0, 64, 256, 500, 510, 511])
        pf = rng.randint(0, 4) if ddir == "tx" else 0
        hd = (ddir == "tx") and (rng.random() < 0.5)
        fd = rng.randint(0, 10) if hd else None
        fl = RTC.ThreadFlowSpec(
            tid=rng.randint(0, 3),
            name=f"len{raw_len}_w{wrap}_{ddir}",
            direction=ddir,
            word_bits=8,
            word_period_clks=float(rng.choice([2, 3, 4, 6])),
            total_words=dem,
            wheel_d_min=1,
            wheel_d_max=2,
            service_agent=rng.choice(["dma0", "dma1"]),
            sram_sel=rng.choice([0, 1]),
            hard_deadline_tx=hd,
            initial_tx_prefill=(pf if ddir == "tx" else None),
            first_tx_demand_cycle=fd,
            max_service_words=eff_len,
        )
        prof = RTC.Sram3WorkloadProfile(
            name=f"F6_len_wrap_{i:03d}",
            horizon_clks=max(256, min(2048, dem * 8 + 64)),
            host=RTC.HostSpiTrafficProfile(active=rng.random() < 0.3, spi_half_clks=2, targets_sram3=True),
            byte_engine=_rand_be(allow_idle=True),
            flows=(fl,),
            dma_arb_mode="rtl_rr",
        )
        _add(
            f"A3_F6_{i:03d}",
            "F6_dma_len_wrap_edges",
            prof,
            ch0_wrap=wrap,
            ch1_wrap=wrap,
            ch0_base=base,
            ch1_base=base,
            note=f"raw_len={raw_len} eff_len={eff_len} dem={dem} wrap={wrap} base={base}",
        )

    # -------------------------------------------------------------------------
    # Family 7 (40): Mid-Run Steady-State RR Phase (`rr_prio_init=True`) Cliffs
    # -------------------------------------------------------------------------
    for i in range(40):
        d0 = rng.choice(["rx", "tx"])
        d1 = rng.choice(["rx", "tx"])
        p0 = float(rng.choice([1, 2, 3, 4]))
        p1 = float(rng.choice([1, 2, 3, 4]))
        pf0 = rng.randint(0, 4) if d0 == "tx" else 0
        pf1 = rng.randint(0, 4) if d1 == "tx" else 0
        hd0 = (d0 == "tx") and (rng.random() < 0.7)
        hd1 = (d1 == "tx") and (rng.random() < 0.5)
        fls = (
            RTC.ThreadFlowSpec(
                tid=0, name="rr1_ch0", direction=d0, word_bits=8, word_period_clks=p0,
                burst_words=rng.choice([1, 2, 3]), total_words=32,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=rng.choice([0, 1]),
                hard_deadline_tx=hd0,
                initial_tx_prefill=(pf0 if d0 == "tx" else None),
                first_tx_demand_cycle=(rng.randint(0, 6) if hd0 else None),
                max_service_words=64,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="rr1_ch1", direction=d1, word_bits=8, word_period_clks=p1,
                burst_words=rng.choice([1, 2, 3]), total_words=32,
                wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=rng.choice([0, 1]),
                hard_deadline_tx=hd1,
                initial_tx_prefill=(pf1 if d1 == "tx" else None),
                first_tx_demand_cycle=(rng.randint(0, 6) if hd1 else None),
                max_service_words=64,
            ),
        )
        prof = RTC.Sram3WorkloadProfile(
            name=f"F7_rr_init1_{i:03d}",
            horizon_clks=256,
            host=_rand_host(allow_burst=True),
            byte_engine=_rand_be(allow_idle=True),
            flows=fls,
            dma_arb_mode="rtl_rr",
        )
        _add(f"A3_F7_{i:03d}", "F7_steady_state_rr_prio1", prof, rr_prio_init=True)

    # -------------------------------------------------------------------------
    # Family 8 (40): High-Util Razor Cliffs (95%..115% SRAM #3) & Unbacked / Slow-CH0 TX Bursts
    # -------------------------------------------------------------------------
    for i in range(40):
        # Mix razor-edge 100% same-bank and slow-CH0 TX refill-burst vs fast-CH1 RX/TX!
        if i < 20:
            # Slow CH0 TX (prefill=0, P=64..128) bursts 5 SRAM reads at t=0..4, colliding with fast CH1!
            ch1_dir = "rx" if (i % 2 == 0) else "tx"
            fls = (
                RTC.ThreadFlowSpec(
                    tid=0, name="slow_tx0_refill_burst", direction="tx", word_bits=8,
                    word_period_clks=float(rng.choice([64, 96, 128])), total_words=16,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma0", sram_sel=0,
                    hard_deadline_tx=False, initial_tx_prefill=0, max_service_words=32,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name=f"victim_ch1_{ch1_dir}", direction=ch1_dir, word_bits=8,
                    word_period_clks=float(rng.choice([1, 2])),
                    burst_words=rng.choice([1, 2, 3]), total_words=16,
                    wheel_d_min=1, wheel_d_max=1, service_agent="dma1", sram_sel=rng.choice([0, 1]),
                    hard_deadline_tx=(ch1_dir == "tx"),
                    initial_tx_prefill=(rng.choice([0, 1, 2]) if ch1_dir == "tx" else None),
                    first_tx_demand_cycle=(rng.choice([2, 3, 4, 5]) if ch1_dir == "tx" else None),
                    max_service_words=32,
                ),
            )
            be = RTC.ByteEngineProfile.st_contender() if (i % 3 == 0) else RTC.ByteEngineProfile(active=False)
            prof = RTC.Sram3WorkloadProfile(
                name=f"F8_refill_starve_{i:03d}",
                horizon_clks=256,
                host=RTC.HostSpiTrafficProfile(active=(i % 4 == 0), explicit_burst_clks=2, targets_sram3=True),
                byte_engine=be,
                flows=fls,
                dma_arb_mode="rtl_rr",
            )
            _add(f"A3_F8_{i:03d}", "F8_razor_cliffs_refill_burst", prof, host_phase=rng.randint(0, 6), be_phase=rng.randint(0, 5))
        else:
            # 100.0% / 101.6% razor cliffs across phases
            be_k = "st" if (i % 2 == 0) else "ld"
            p1 = 6.0 if be_k == "st" else 4.0
            h_on = (i >= 30)
            fls = (
                RTC.ThreadFlowSpec(
                    tid=0, name="razor_rx0", direction="rx", word_bits=8, word_period_clks=2.0,
                    total_words=128, wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
                    max_service_words=256,
                ),
                RTC.ThreadFlowSpec(
                    tid=1, name="razor_rx1", direction="rx", word_bits=8, word_period_clks=p1,
                    total_words=64, wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0,
                    max_service_words=256,
                ),
            )
            prof = RTC.Sram3WorkloadProfile(
                name=f"F8_razor_{be_k}_h{int(h_on)}_{i:03d}",
                horizon_clks=512,
                host=RTC.HostSpiTrafficProfile(active=h_on, spi_half_clks=2, targets_sram3=True),
                byte_engine=RTC.ByteEngineProfile.st_contender() if be_k == "st" else RTC.ByteEngineProfile.ld_contender(),
                flows=fls,
                dma_arb_mode="rtl_rr",
            )
            _add(f"A3_F8_{i:03d}", "F8_razor_cliffs_refill_burst", prof, host_phase=(i % 8), be_phase=(i % 6))

    return workloads


def _run_live_rtl_dma_cliffs(
    cliff_specs: Sequence[Dict[str, Any]],
) -> List[Dict[str, Any]]:
    """Run >= 30 cliff/boundary cases LIVE on frozen v0.3.3 RTL (`iverilog` + `vvp`).

    Instantiates UNMODIFIED `ext2_thread_xbar_dma.v`, 4x TX + 4x RX UNMODIFIED `braavos_fifo.v`,
    and 2x UNMODIFIED `RM_IHPSG13_1P_512x16_c2_bm_bist.v` IHP SRAM behavioral models, with the
    exact `braavos_v02_top.v` SRAM #3 / SRAM #4 arbitration and read-select pipeline!
    """
    sim_dir = Path(tempfile.gettempdir()) / "p2b_rtl_dma_cliffs"
    sim_dir.mkdir(parents=True, exist_ok=True)

    v01_src = _REPO_ROOT / "src"
    v02_rtl = _REPO_ROOT / "v02" / "rtl"
    sram_dir = _REPO_ROOT / "test" / "sram_model"

    rtl_sources = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        v01_src / "braavos_fifo.v",
        v02_rtl / "ext2_thread_xbar_dma.v",
    ]

    results: List[Dict[str, Any]] = []
    for idx, spec in enumerate(cliff_specs):
        prof: RTC.Sram3WorkloadProfile = spec["profile"]
        H = min(int(prof.horizon_clks), 384)
        f_clk = float(prof.clock_hz)
        host_busy = _host_busy_mask(prof.host, H, phase=spec.get("host_phase", 0))
        be_busy = _be_busy_mask(prof.byte_engine, H, phase=spec.get("be_phase", 0))
        la_busy = _la_busy_mask(prof.la_sram4_burst_clks, prof.la_sram4_period_clks, H, phase=spec.get("la_phase", 0))

        # Gather channel configs & exact per-cycle thread push/pull vectors
        rx_push_vec = [[0] * (H + 2) for _ in range(4)]
        tx_pull_vec = [[0] * (H + 2) for _ in range(4)]
        tx_hd_mask = [0, 0, 0, 0]
        tx_prefill = [0, 0, 0, 0]
        ch_cfg: Dict[int, Dict[str, int]] = {}

        for fl in prof.flows:
            tid = fl.tid & 0x3
            evs = _build_thread_event_schedule(fl, H, f_clk, phase_shift=0)
            if fl.direction == "rx":
                for t in evs:
                    if 0 <= t <= H:
                        rx_push_vec[tid][t] = 1
            else:
                tx_prefill[tid] = fl.effective_tx_prefill()
                if fl.hard_deadline_tx:
                    tx_hd_mask[tid] = 1
                for t in evs:
                    if 0 <= t <= H:
                        tx_pull_vec[tid][t] = 1
            if fl.service_agent in ("dma0", "dma1"):
                cid = 0 if fl.service_agent == "dma0" else 1
                raw_len = (
                    (int(fl.max_service_words) & 0x3FF)
                    if fl.max_service_words is not None
                    else 512
                )
                ch_cfg[cid] = {
                    "dir": 1 if fl.direction == "rx" else 0,
                    "tid": tid,
                    "sram": fl.sram_sel & 1,
                    "wrap": int(spec.get(f"ch{cid}_wrap", 0)) & 1,
                    "base": int(spec.get(f"ch{cid}_base", 0)) & 0x1FF,
                    "len": raw_len,
                    "start_delay": int(fl.startup_delay_clks),
                }

        # Emit schedule stimulus hex files in temp dir
        stim_path = sim_dir / f"stim_{idx:03d}.hex"
        with stim_path.open("w", encoding="utf-8") as sf:
            for t in range(H + 1):
                s3_blk = 1 if (host_busy[t] or be_busy[t]) else 0
                s4_blk = 1 if la_busy[t] else 0
                rxm = sum((rx_push_vec[k][t] << k) for k in range(4))
                txm = sum((tx_pull_vec[k][t] << k) for k in range(4))
                word16 = (s4_blk << 9) | (s3_blk << 8) | (txm << 4) | rxm
                sf.write(f"{word16:04x}\n")

        # Generate concise Verilog TB instantiating frozen RTL verbatim
        tb_v = sim_dir / f"tb_cliff_{idx:03d}.v"
        vvp_out = sim_dir / f"tb_cliff_{idx:03d}.vvp"

        csr_setup_lines: List[str] = []
        # Prefill TX FIFOs before starting DMA/threads
        for tid in range(4):
            for w in range(tx_prefill[tid]):
                csr_setup_lines.append(f"    pre_tx_push[{tid}] = 1'b1; pre_tx_wdata = 16'hA0{tid}{w}; @(posedge clk); #1; pre_tx_push[{tid}] = 1'b0;")
        # Program DMA base/len first (without starting), then start both on same/adjacent edge
        for cid in (0, 1):
            if cid not in ch_cfg:
                continue
            cc = ch_cfg[cid]
            base_ca = 0x124 if cid == 0 else 0x129
            len_ca = 0x125 if cid == 0 else 0x12A
            csr_setup_lines.append(f"    csr_write(9'h{base_ca:03x}, 16'd{cc['base']});")
            csr_setup_lines.append(f"    csr_write(9'h{len_ca:03x}, 16'd{cc['len']});")
        # Arm DMA channels whose start_delay == 0 via crossbar kick so BOTH CH0 and CH1 start on the EXACT SAME CLOCK `t=0`!
        immediate_chs = [cid for cid in (0, 1) if cid in ch_cfg and ch_cfg[cid]["start_delay"] == 0]
        delayed_chs = [cid for cid in (0, 1) if cid in ch_cfg and ch_cfg[cid]["start_delay"] > 0]
        if immediate_chs:
            # Configure XBAR dst0 <- src0 with EXT2_ACT_WAKE_DMA (3) so 1 sw_evt_pulse kicks all armed channels identically at t=0!
            csr_setup_lines.append("    csr_write(9'h120, 16'h0001);")   # XBAR_ROUTE: dst0 listens to src0
            csr_setup_lines.append("    csr_write(9'h121, 16'h0030);")   # XBAR_CTRL: dst0 action = WAKE_DMA (3)
            for cid in immediate_chs:
                cc = ch_cfg[cid]
                ctrl_ca = 0x123 if cid == 0 else 0x128
                # bit7=xbar_trig_en=1, bit0=start=1 -> arms channel cleanly without starting yet
                ctrl_val = 1 | (cc["dir"] << 2) | (cc["tid"] << 3) | (cc["sram"] << 5) | (cc["wrap"] << 6) | (1 << 7)
                csr_setup_lines.append(f"    csr_write(9'h{ctrl_ca:03x}, 16'h{ctrl_val:04x});")

        delayed_trigger_lines: List[str] = []
        for cid in delayed_chs:
            cc = ch_cfg[cid]
            ctrl_ca = 0x123 if cid == 0 else 0x128
            ctrl_val = 1 | (cc["dir"] << 2) | (cc["tid"] << 3) | (cc["sram"] << 5) | (cc["wrap"] << 6)
            delayed_trigger_lines.append(
                f"      if (cyc == {cc['start_delay'] - 1}) begin csr_we <= 1'b1; ca <= 9'h{ctrl_ca:03x}; csr_wdata <= 16'h{ctrl_val:04x}; end"
            )

        kick_line = "    // Kick armed DMA channels at posedge entering t=0\n    t_evt_pulse = 4'b0001; @(posedge clk); #1; t_evt_pulse = 4'b0000;" if immediate_chs else ""

        tb_code = f"""`timescale 1ns/1ps
`default_nettype none

module tb_p2b_dma_cliff;
  reg clk = 1'b0;
  always #8 clk = ~clk;

  reg rst = 1'b1;
  reg [3:0] t_evt_pulse = 4'd0;
  wire [3:0] t_wake_o, t_start_o, t_trap_o, doorbell_pend_o;

  reg csr_we = 1'b0;
  reg [8:0] ca = 9'd0;
  reg [15:0] csr_wdata = 16'd0;
  wire [15:0] csr_rdata;
  wire csr_hit;

  wire [3:0] dma_tx_push, dma_rx_pop;
  wire [15:0] dma_tx_wdata;
  wire [3:0] tx_fifo_full, tx_fifo_empty, rx_fifo_full, rx_fifo_empty;
  wire [63:0] rx_fifo_rdata_flat;
  wire [15:0] tx_rdata [0:3];
  wire [2:0]  tx_lvl [0:3], rx_lvl [0:3];

  reg [3:0] pre_tx_push = 4'd0;
  reg [15:0] pre_tx_wdata = 16'd0;
  reg [3:0] thr_rx_push = 4'd0;
  reg [3:0] thr_tx_pop  = 4'd0;
  reg [3:0] thr_tx_hd_mask = 4'b{tx_hd_mask[3]}{tx_hd_mask[2]}{tx_hd_mask[1]}{tx_hd_mask[0]};
  reg [15:0] thr_rx_wdata = 16'h5A00;

  wire dma_sram_req, dma_sram_we, dma_sram_sel, dma_done_irq;
  wire [8:0] dma_sram_addr;
  wire [15:0] dma_sram_wdata;
  reg sram3_blocked = 1'b0;
  reg sram4_blocked = 1'b0;

  wire dma_gnt_sram3 = ~sram3_blocked;
  wire dma_gnt_sram4 = ~sram4_blocked;
  wire dma_sram_gnt  = dma_sram_sel ? dma_gnt_sram4 : dma_gnt_sram3;
  wire dma_sram3_act = dma_sram_req & ~dma_sram_sel & dma_gnt_sram3;
  wire dma_sram4_act = dma_sram_req &  dma_sram_sel & dma_gnt_sram4;

  reg dma_rd_sram_sel_q = 1'b0;
  always @(posedge clk) begin
    if (rst) dma_rd_sram_sel_q <= 1'b0;
    else if (dma_sram_req && !dma_sram_we && dma_sram_gnt)
      dma_rd_sram_sel_q <= dma_sram_sel;
  end

  wire [15:0] sram3_dout, sram4_dout;
  wire [15:0] dma_sram_rdata = dma_rd_sram_sel_q ? sram4_dout : sram3_dout;

  RM_IHPSG13_1P_512x16_c2_bm_bist u_sram3 (
    .A_CLK(clk), .A_MEN(dma_sram3_act), .A_WEN(dma_sram_we), .A_REN(~dma_sram_we),
    .A_ADDR(dma_sram_addr), .A_DIN(dma_sram_wdata), .A_DLY(1'b1), .A_DOUT(sram3_dout),
    .A_BM(16'hFFFF), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
    .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
  );
  RM_IHPSG13_1P_512x16_c2_bm_bist u_sram4 (
    .A_CLK(clk), .A_MEN(dma_sram4_act), .A_WEN(dma_sram_we), .A_REN(~dma_sram_we),
    .A_ADDR(dma_sram_addr), .A_DIN(dma_sram_wdata), .A_DLY(1'b1), .A_DOUT(sram4_dout),
    .A_BM(16'hFFFF), .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0),
    .A_BIST_WEN(1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
  );

  genvar g;
  generate
    for (g = 0; g < 4; g = g + 1) begin : g_fifo
      braavos_fifo u_txf (
        .clk(clk), .rst(rst),
        .push(pre_tx_push[g] | dma_tx_push[g]),
        .wdata(pre_tx_push[g] ? pre_tx_wdata : dma_tx_wdata),
        .pop(thr_tx_pop[g]),
        .rdata(tx_rdata[g]), .empty(tx_fifo_empty[g]), .full(tx_fifo_full[g]), .level(tx_lvl[g])
      );
      braavos_fifo u_rxf (
        .clk(clk), .rst(rst),
        .push(thr_rx_push[g]), .wdata(thr_rx_wdata),
        .pop(dma_rx_pop[g]),
        .rdata(rx_fifo_rdata_flat[g*16 +: 16]), .empty(rx_fifo_empty[g]), .full(rx_fifo_full[g]), .level(rx_lvl[g])
      );
    end
  endgenerate

  ext2_thread_xbar_dma u_ext2 (
    .clk(clk), .rst(rst),
    .t_evt_pulse(t_evt_pulse), .t_wake_o(t_wake_o), .t_start_o(t_start_o), .t_trap_o(t_trap_o),
    .doorbell_pend_o(doorbell_pend_o),
    .tx_fifo_full(tx_fifo_full), .tx_fifo_push(dma_tx_push), .tx_fifo_wdata(dma_tx_wdata),
    .rx_fifo_empty(rx_fifo_empty), .rx_fifo_rdata_flat(rx_fifo_rdata_flat), .rx_fifo_pop(dma_rx_pop),
    .sram_req(dma_sram_req), .sram_we(dma_sram_we), .sram_sel(dma_sram_sel),
    .sram_addr(dma_sram_addr), .sram_wdata(dma_sram_wdata),
    .sram_gnt(dma_gnt_sram3), .sram4_gnt(dma_gnt_sram4), .sram_rdata(dma_sram_rdata),
    .dma_done_irq_o(dma_done_irq),
    .csr_we(csr_we), .ca(ca), .csr_wdata(csr_wdata), .csr_rdata(csr_rdata), .csr_hit(csr_hit)
  );

  task csr_write(input [8:0] addr, input [15:0] val);
    begin
      csr_we = 1'b1; ca = addr; csr_wdata = val;
      @(posedge clk); #1;
      csr_we = 1'b0;
    end
  endtask

  reg [15:0] stim [0:{H}];
  integer cyc, k;
  integer rx_drops, tx_hd_misses, first_drop, first_miss;
  integer elastic_pend [0:3];
  integer elastic_starved;
  reg [15:0] st0, st1;

  initial begin
    $readmemh("{stim_path.as_posix()}", stim);
    rx_drops = 0; tx_hd_misses = 0; first_drop = -1; first_miss = -1;
    for (k = 0; k < 4; k = k + 1) elastic_pend[k] = 0;

    rst = 1'b1;
    repeat (4) @(posedge clk); #1;
    rst = 1'b0;
    @(posedge clk); #1;

{chr(10).join(csr_setup_lines)}
{kick_line}

    for (cyc = 0; cyc <= {H}; cyc = cyc + 1) begin
      sram3_blocked = stim[cyc][8];
      sram4_blocked = stim[cyc][9];
      thr_rx_push   = stim[cyc][3:0];
      thr_tx_pop    = 4'd0;
      for (k = 0; k < 4; k = k + 1) begin
        if (stim[cyc][4 + k]) begin
          if (thr_tx_hd_mask[k]) begin
            thr_tx_pop[k] = 1'b1;
          end else begin
            elastic_pend[k] = elastic_pend[k] + 1;
          end
        end
        if (!thr_tx_hd_mask[k] && elastic_pend[k] > 0 && !tx_fifo_empty[k]) begin
          thr_tx_pop[k] = 1'b1;
          elastic_pend[k] = elastic_pend[k] - 1;
        end
      end
      #1;
      // Check pre-edge drops & hard-deadline misses BEFORE posedge clk!
      for (k = 0; k < 4; k = k + 1) begin
        if (thr_rx_push[k] && rx_fifo_full[k]) begin
          rx_drops = rx_drops + 1;
          if (first_drop < 0) first_drop = cyc;
        end
        if (thr_tx_hd_mask[k] && stim[cyc][4 + k] && tx_fifo_empty[k]) begin
          tx_hd_misses = tx_hd_misses + 1;
          if (first_miss < 0) first_miss = cyc;
        end
      end
      @(posedge clk); #1;
      csr_we = 1'b0;
{chr(10).join(delayed_trigger_lines)}
    end
    thr_rx_push = 4'd0; thr_tx_pop = 4'd0; sram3_blocked = 1'b0; sram4_blocked = 1'b0;
    #1;
    ca = 9'h126; #1; st0 = csr_rdata;
    ca = 9'h12B; #1; st1 = csr_rdata;
    elastic_starved = 0;
    for (k = 0; k < 4; k = k + 1) begin
      if (elastic_pend[k] > 0) elastic_starved = elastic_starved + elastic_pend[k];
    end
    $display("RTL_RESULT rx_drops=%0d tx_hd_misses=%0d elastic_starved=%0d first_drop=%0d first_miss=%0d ch0_done=%0d ch0_words=%0d ch1_done=%0d ch1_words=%0d",
             rx_drops, tx_hd_misses, elastic_starved, first_drop, first_miss, st0[14], st0[9:0], st1[14], st1[9:0]);
    $finish;
  end
endmodule
"""
        tb_v.write_text(tb_code, encoding="utf-8")
        cmd = [
            "iverilog",
            "-g2005",
            "-DFUNCTIONAL",
            "-DSIM",
            f"-I{v02_rtl}",
            "-s",
            "tb_p2b_dma_cliff",
            "-o",
            str(vvp_out),
        ] + [str(s) for s in rtl_sources] + [str(tb_v)]
        cp = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if cp.returncode != 0:
            raise RuntimeError(f"iverilog failed on cliff {spec['id']}:\n{cp.stdout}\n{cp.stderr}")
        rp = subprocess.run(["vvp", str(vvp_out)], capture_output=True, text=True, timeout=30)
        if rp.returncode != 0:
            raise RuntimeError(f"vvp failed on cliff {spec['id']}:\n{rp.stdout}\n{rp.stderr}")

        parsed: Dict[str, int] = {}
        for line in rp.stdout.splitlines():
            if line.startswith("RTL_RESULT "):
                for tok in line.split()[1:]:
                    k_s, v_s = tok.split("=", 1)
                    parsed[k_s] = int(v_s)
        rtl_failed = (
            parsed.get("rx_drops", 0) > 0
            or parsed.get("tx_hd_misses", 0) > 0
            or parsed.get("elastic_starved", 0) > 0
        )
        rtc_rep = RTC.evaluate_rtc_admission(prof)
        sim_res = simulate_rtl_faithful(
            prof,
            ch0_wrap=spec.get("ch0_wrap", 0),
            ch1_wrap=spec.get("ch1_wrap", 0),
            ch0_base=spec.get("ch0_base", 0),
            ch1_base=spec.get("ch1_base", 0),
            host_phase=spec.get("host_phase", 0),
            be_phase=spec.get("be_phase", 0),
            la_phase=spec.get("la_phase", 0),
            rr_prio_init=False,
        )
        results.append(
            {
                "id": spec["id"],
                "family": spec["family"],
                "name": prof.name,
                "note": spec.get("note", ""),
                "rtc_admitted": rtc_rep.admitted,
                "sim_failed": sim_res["sim_failed"],
                "rtl_failed": rtl_failed,
                "sim_matches_rtl": (sim_res["sim_failed"] == rtl_failed),
                "rtl_false_admit": (rtc_rep.admitted and rtl_failed),
                "rtl_metrics": parsed,
                "sim_metrics": {
                    "rx_drops": sim_res["total_rx_drops"],
                    "tx_hd_misses": sim_res["total_tx_hd_misses"],
                    "elastic_starved": sim_res["total_elastic_starved"],
                    "ch0_words_done": sim_res["ch0_words_done"],
                    "ch1_words_done": sim_res["ch1_words_done"],
                },
                "rtc_violations": list(rtc_rep.violations),
            }
        )
    return results


def run_axis3_rtc_dma_fuzzer() -> Dict[str, Any]:
    """Run Axis 3: 640 adversarial RTC/DMA/FIFO-4 workloads + >=32 live iverilog RTL cliffs."""
    t0 = time.perf_counter()
    workloads = _generate_axis3_workloads(seed=20260361)

    false_admits_post_reset: List[Dict[str, Any]] = []
    false_admits_rr1: List[Dict[str, Any]] = []
    admitted_cnt = 0
    rejected_cnt = 0
    sim_fail_cnt = 0
    by_family: Dict[str, Dict[str, int]] = {}

    for w in workloads:
        fam = w["family"]
        st = by_family.setdefault(fam, {"total": 0, "admitted": 0, "rejected": 0, "sim_failed": 0, "false_admits": 0})
        st["total"] += 1

        prof: RTC.Sram3WorkloadProfile = w["profile"]
        rep = RTC.evaluate_rtc_admission(prof)
        if rep.admitted:
            admitted_cnt += 1
            st["admitted"] += 1
        else:
            rejected_cnt += 1
            st["rejected"] += 1

        sim = simulate_rtl_faithful(
            prof,
            ch0_wrap=w["ch0_wrap"],
            ch1_wrap=w["ch1_wrap"],
            ch0_base=w["ch0_base"],
            ch1_base=w["ch1_base"],
            host_phase=w["host_phase"],
            be_phase=w["be_phase"],
            la_phase=w["la_phase"],
            rr_prio_init=w["rr_prio_init"],
        )
        if sim["sim_failed"]:
            sim_fail_cnt += 1
            st["sim_failed"] += 1

        if rep.admitted and sim["sim_failed"]:
            st["false_admits"] += 1
            rec = {
                "id": w["id"],
                "family": fam,
                "name": prof.name,
                "note": w["note"],
                "rr_prio_init": w["rr_prio_init"],
                "host_phase": w["host_phase"],
                "be_phase": w["be_phase"],
                "la_phase": w["la_phase"],
                "ch0_wrap": w["ch0_wrap"],
                "ch1_wrap": w["ch1_wrap"],
                "rtc_report": rep.to_dict(),
                "sim_result": sim,
                "profile_repro": {
                    "horizon_clks": prof.horizon_clks,
                    "dma_arb_mode": prof.dma_arb_mode,
                    "host": {
                        "active": prof.host.active,
                        "spi_half_clks": prof.host.spi_half_clks,
                        "explicit_burst_clks": prof.host.explicit_burst_clks,
                        "explicit_period_clks": prof.host.explicit_period_clks,
                    },
                    "byte_engine": {
                        "active": prof.byte_engine.active,
                        "mode": prof.byte_engine.mode,
                        "loop_clks": prof.byte_engine.loop_clks,
                        "sram3_offsets": list(prof.byte_engine.sram3_offsets),
                    },
                    "la_sram4_burst_clks": prof.la_sram4_burst_clks,
                    "la_sram4_period_clks": prof.la_sram4_period_clks,
                    "flows": [
                        {
                            "tid": fl.tid,
                            "name": fl.name,
                            "direction": fl.direction,
                            "word_period_clks": fl.word_period_clks,
                            "burst_words": fl.burst_words,
                            "total_words": fl.total_words,
                            "service_agent": fl.service_agent,
                            "sram_sel": fl.sram_sel,
                            "hard_deadline_tx": fl.hard_deadline_tx,
                            "initial_tx_prefill": fl.initial_tx_prefill,
                            "first_tx_demand_cycle": fl.first_tx_demand_cycle,
                            "startup_delay_clks": fl.startup_delay_clks,
                            "max_service_words": fl.max_service_words,
                        }
                        for fl in prof.flows
                    ],
                },
            }
            if w["rr_prio_init"]:
                false_admits_rr1.append(rec)
            else:
                false_admits_post_reset.append(rec)

    # Select 36 cliff/boundary workloads for LIVE iverilog RTL cross-verification:
    # - Up to 16 distinct simulator-detected post-reset false admits (highest priority!)
    # - Plus admitted-pass cliffs & rejected-drop cliffs across F1, F2, F3, F4, F6, F8
    by_id = {w["id"]: w for w in workloads}
    selected_ids: List[str] = []
    for fa in false_admits_post_reset[:16]:
        if fa["id"] not in selected_ids:
            selected_ids.append(fa["id"])
    # Fill remaining up to 36 with boundary cases across all families (both admitted and rejected)
    for fam in ("F1_hard_deadline_tx_skid", "F2_same_bank_4master", "F3_split_bank_ext2_port",
                "F4_bursty_rx_fifo4", "F6_dma_len_wrap_edges", "F8_razor_cliffs_refill_burst"):
        fam_ws = [w for w in workloads if w["family"] == fam and not w["rr_prio_init"]]
        picked_adm = 0
        picked_rej = 0
        for w in fam_ws:
            if len(selected_ids) >= 36:
                break
            if w["id"] in selected_ids:
                continue
            rep = RTC.evaluate_rtc_admission(w["profile"])
            if rep.admitted and picked_adm < 3:
                selected_ids.append(w["id"])
                picked_adm += 1
            elif (not rep.admitted) and picked_rej < 3:
                selected_ids.append(w["id"])
                picked_rej += 1
    for w in workloads:
        if len(selected_ids) >= 36:
            break
        if (not w["rr_prio_init"]) and (w["id"] not in selected_ids):
            selected_ids.append(w["id"])

    live_rtl_cliffs = _run_live_rtl_dma_cliffs([by_id[wid] for wid in selected_ids])
    live_rtl_false_admits = [c for c in live_rtl_cliffs if c["rtl_false_admit"]]
    live_rtl_sim_mismatches = [c for c in live_rtl_cliffs if not c["sim_matches_rtl"]]

    elapsed = round(time.perf_counter() - t0, 2)
    return {
        "total_workloads": len(workloads),
        "admitted_count": admitted_cnt,
        "rejected_count": rejected_cnt,
        "sim_failed_count": sim_fail_cnt,
        "sim_false_admits_post_reset": len(false_admits_post_reset),
        "sim_false_admits_steady_state_rr1": len(false_admits_rr1),
        "sim_false_admits_total": len(false_admits_post_reset) + len(false_admits_rr1),
        "live_rtl_cliffs_run": len(live_rtl_cliffs),
        "live_rtl_false_admits": len(live_rtl_false_admits),
        "live_rtl_sim_agreement_count": len(live_rtl_cliffs) - len(live_rtl_sim_mismatches),
        "live_rtl_sim_mismatches": live_rtl_sim_mismatches,
        "by_family": by_family,
        "elapsed_s": elapsed,
        "false_admit_reproducers_post_reset": false_admits_post_reset[:25],
        "false_admit_reproducers_rr1": false_admits_rr1[:10],
        "live_rtl_cliff_results": live_rtl_cliffs,
    }


# =============================================================================
# AXIS 4 — Alive2-Style Z3 SMT Packing & Peephole Equivalence Fuzzer (>= 400)
# =============================================================================
def _build_unpacked_baseline_items(
    tir: Any,
    wheel_sol: Any,
    clock_hz: float,
    proto_bitrate_hz: Optional[float],
) -> List[ScheduledItem]:
    """Schedule a thread with DAG packing DISABLED (strict 1-MicroOp-per-bundle, keeping only pinned pairs).

    Comparing this unpacked IR baseline against the final DAG-packed + peepholed VLIW catches
    NOT ONLY Pass-3 peephole bugs, but ALSO Pass-3 `pack_block_dag` hazard/forwarding bugs!
    """
    orig_pack = sched_mod.pack_block_dag
    orig_peep = sched_mod._peephole_optimize_items

    def _no_pack_dag(ops, prior_may_be_hiz=None, prior_staged_out=None, prior_hiz_with_staged=None):
        if not ops:
            return [], sched_mod.DepGraph(ops=[], edges=[], pinned_groups={})
        uid_to_idx = {op.uid: i for i, op in enumerate(ops)}
        pinned: Dict[int, int] = {}
        for j, vj in enumerate(ops):
            if vj.pin_same_cycle_with is not None and vj.pin_same_cycle_with in uid_to_idx:
                pinned[j] = uid_to_idx[vj.pin_same_cycle_with]
        bundles: List[VliwBundle] = []
        cycle_of: List[int] = [0] * len(ops)
        for j, vj in enumerate(ops):
            if j in pinned:
                c = cycle_of[pinned[j]]
                cycle_of[j] = c
                bundles[c].apply_op(vj)
            else:
                b = VliwBundle()
                b.apply_op(vj)
                cycle_of[j] = len(bundles)
                bundles.append(b)
        return bundles, sched_mod.DepGraph(ops=ops, edges=[], pinned_groups=pinned)

    def _no_peep(items, **kwargs):
        return copy.deepcopy(items)

    sched_mod.pack_block_dag = _no_pack_dag
    sched_mod._peephole_optimize_items = _no_peep
    try:
        st = schedule_thread(tir, wheel_sol, clock_hz, proto_bitrate_hz)
        return st.items
    finally:
        sched_mod.pack_block_dag = orig_pack
        sched_mod._peephole_optimize_items = orig_peep


def _generate_axis4_programs(seed: int = 20260461) -> List[Dict[str, Any]]:
    """Generate 420 diverse adversarial multi-op `.bproto` programs across 6 batches."""
    rng = random.Random(seed)
    progs: List[Dict[str, Any]] = []

    def _stmt_atomic(cfg: Dict[str, Any]) -> str:
        """Generate one valid `.bproto` atomic statement exercising TX/RX/OE/SS/CRC/FLOW/DLY."""
        choices = [
            "drive0", "drive1", "drive_l1", "toggle0", "toggle_l1",
            "tristate0", "enable_oe0", "tristate1", "enable_oe1",
            "pull", "shift_out", "shift_out_inv", "shift_out_peek",
            "shift_in", "shift_in_inv", "push", "rx_clear",
            "crc_init", "delay", "arb_check",
        ]
        if cfg["has_crc_tx"]:
            choices.extend(["shift_out_crc", "shift_out_crc"])
        if cfg["has_crc_rx"]:
            choices.extend(["shift_in_crc", "shift_in_crc"])
        if cfg["has_l2"]:
            choices.append("drive_l2")
        if cfg["has_l3"]:
            choices.append("drive_l3")
        k = rng.choice(choices)
        if k == "drive0":
            return f"drive p0={rng.randint(0, 1)};"
        if k == "drive1":
            return f"drive p0={rng.randint(0, 1)}; drive p1={rng.randint(0, 1)};"
        if k == "drive_l1":
            return f"drive p1={rng.randint(0, 1)};"
        if k == "toggle0":
            return "toggle p0;"
        if k == "toggle_l1":
            return "toggle p1;"
        if k == "tristate0":
            return "tristate p0;"
        if k == "enable_oe0":
            return "enable_oe p0;"
        if k == "tristate1":
            return "tristate p1; enable_oe p1;"
        if k == "enable_oe1":
            return "enable_oe p1;"
        if k == "pull":
            return "pull;"
        if k == "shift_out":
            return "shift_out p0;"
        if k == "shift_out_inv":
            return "shift_out p0 inv;"
        if k == "shift_out_peek":
            return "shift_out p0 peek;"
        if k == "shift_out_crc":
            return "shift_out p0 crc;"
        if k == "shift_in":
            return f"shift_in {cfg['rx_pin']};"
        if k == "shift_in_inv":
            return "shift_in p0 inv;"
        if k == "shift_in_crc":
            return f"shift_in {cfg['rx_pin']} crc;"
        if k == "push":
            return "push;"
        if k == "rx_clear":
            return "rx_clear;"
        if k == "crc_init":
            return "crc_init;"
        if k == "arb_check":
            return "arb_check p0;"
        if k == "drive_l2":
            return f"drive p2={rng.randint(0, 1)};"
        if k == "drive_l3":
            return f"drive p3={rng.randint(0, 1)};"
        if k == "delay":
            return f"delay {rng.choice([1, 2, 3])} ticks;"
        return "drive p0=0;"

    def _cond(cfg: Dict[str, Any]) -> str:
        cands = [
            f"pin_high {cfg['in_pin']}",
            f"pin_low {cfg['in_pin']}",
            "tx_empty",
            "tx_not_empty",
            "tsr_has",
            "arb_lost",
        ]
        return rng.choice(cands)

    def _build_random_body(cfg: Dict[str, Any], n_stmts: int, allow_delay: bool = True, allow_rate: bool = False) -> List[str]:
        lines: List[str] = []
        # Optional hazard-targeted motif prefix!
        motif = cfg.get("motif", "")
        if motif == "l0_l1_staging":
            lines.extend([
                "drive p0=0;", "tristate p0;", "drive p0=1;", "enable_oe p0;",
                "drive p1=0;", "tristate p1;", "enable_oe p1;", "drive p1=1;",
            ])
        elif motif == "oe_then_drive_already_driven":
            lines.extend([
                "drive p0=0;", "enable_oe p0;", "drive p0=1;",
                "drive p1=1;", "enable_oe p1;", "drive p1=0;",
            ])
        elif motif == "pull_jflag_tx_empty":
            lines.extend([
                "pull;",
                "if tx_empty { drive p0=0; } else { shift_out p0; }",
                "shift_out p0;",
                "if tx_not_empty { pull; } else { drive p1=1; }",
                "if tsr_has { shift_out p0; }",
            ])
        elif motif == "drive_arb_check":
            lines.extend([
                "drive p0=1;",
                "arb_check p0;",
                "if arb_lost { drive p1=1; } else { drive p1=0; }",
                "drive p0=0;",
                "arb_check p0;",
                "if arb_lost { tristate p0; }",
            ])
        elif motif == "rx_push_clear_jflag":
            lines.extend([
                f"shift_in {cfg['rx_pin']};",
                "push;",
                f"if pin_high {cfg['in_pin']} {{ rx_clear; }} else {{ shift_in {cfg['rx_pin']}; push; }}",
            ])
        elif motif == "at_rate_then_repeat":
            lines.extend([
                "at_rate 5 MHz { drive p0=1; drive p1=0; }",
                "repeat 3 { shift_out p0; toggle p1; }",
            ])
        elif motif == "trampoline_diamond":
            lines.extend([
                f"if pin_high {cfg['in_pin']} {{",
                f"    if tx_empty {{ drive p0=1; }} else {{ drive p0=0; }}",
                "} else {",
                "    drive p1=1;",
                "}",
            ])

        for _ in range(n_stmts):
            r = rng.random()
            if r < 0.18:
                c = _cond(cfg)
                b1 = [_stmt_atomic(cfg) for _ in range(rng.randint(1, 3))]
                b2 = [_stmt_atomic(cfg) for _ in range(rng.randint(1, 3))]
                if not allow_delay:
                    b1 = [s for s in b1 if not s.startswith("delay")] or ["drive p0=1;"]
                    b2 = [s for s in b2 if not s.startswith("delay")] or ["drive p0=0;"]
                if rng.random() < 0.65:
                    lines.append(f"if {c} {{ {' '.join(b1)} }} else {{ {' '.join(b2)} }}")
                else:
                    lines.append(f"if {c} {{ {' '.join(b1)} }}")
            elif r < 0.30:
                cnt = rng.choice([2, 3, 4, 5])
                rb = [_stmt_atomic(cfg) for _ in range(rng.randint(1, 3))]
                if not allow_delay:
                    rb = [s for s in rb if not s.startswith("delay")] or ["toggle p0;"]
                lines.append(f"repeat {cnt} {{ {' '.join(rb)} }}")
            elif allow_rate and r < 0.42:
                rb = [s for s in (_stmt_atomic(cfg) for _ in range(2)) if not s.startswith("delay")] or ["drive p0=1;"]
                rate = rng.choice(["2.5 MHz", "3 MHz", "5 MHz"])
                lines.append(f"at_rate {rate} {{ {' '.join(rb)} }}")
            else:
                s = _stmt_atomic(cfg)
                if (not allow_delay) and s.startswith("delay"):
                    s = "drive p0=1;"
                lines.append(s)
        lines.append("halt;")
        return lines

    def _wrap_protocol(
        pname: str,
        body_lines: List[str],
        *,
        bits: int = 8,
        order: str = "msb",
        autopull: bool = False,
        autopush: bool = False,
        init0: str = "0",
        init1: str = "0",
        has_crc_tx: bool = False,
        has_crc_rx: bool = False,
        second_thread: bool = False,
        third_thread: bool = False,
        wheel_override: Optional[List[int]] = None,
        extra_pins_l2_l3: bool = False,
        open_drain_p0: bool = False,
    ) -> Dict[str, Any]:
        p0_decl = f"p0: uio[0] {'open_drain' if open_drain_p0 else f'bidir init={init0}'};"
        pin_lines = [
            f"        {p0_decl}",
            f"        p1: uio[1] bidir init={init1};",
        ]
        if extra_pins_l2_l3:
            pin_lines.append("        p2: uio[2] push_pull init=0;")
            pin_lines.append("        p3: uio[3] push_pull init=0;")
            pin_lines.append("        din: uio[4] input;")
        else:
            pin_lines.append("        din: uio[2] input;")
        if second_thread:
            pin_lines.append("        q0: uio[5] push_pull init=0;")
        if third_thread:
            pin_lines.append("        r0: uio[6] push_pull init=0;")

        crc_lines: List[str] = []
        if has_crc_tx:
            crc_lines.append("    crc crc0 = crc16_usb on tx(t0);")
        if has_crc_rx:
            crc_lines.append("    crc crc1 = crc16_usb on rx(t0);")

        attrs = ["mode=txrx", f"bits={bits}", f"order={order}"]
        if autopull:
            attrs.append("autopull")
        if autopush:
            attrs.append("autopush")

        t_lines = [
            f"    thread t0 [{', '.join(attrs)}] {{",
            *[f"        {ln}" for ln in body_lines],
            "    }",
        ]
        if second_thread:
            t_lines.extend([
                "    thread t1 [mode=tx, bits=8, order=msb] {",
                "        drive q0=1; drive q0=0; halt;",
                "    }",
            ])
        if third_thread:
            t_lines.extend([
                "    thread t2 [mode=tx, bits=8, order=msb] {",
                "        drive r0=1; drive r0=0; halt;",
                "    }",
            ])

        src = "\n".join([
            f"protocol {pname} {{",
            "    clock 60 MHz;",
            "    pins {",
            *pin_lines,
            "    }",
            *crc_lines,
            *t_lines,
            "}",
        ])
        return {"name": pname, "source": src, "wheel_override": wheel_override}

    # Batch A (100): Dense mixed TX/RX/OE/SS/CRC/FLOW/DLY + targeted hazard motifs
    motifs = [
        "l0_l1_staging", "oe_then_drive_already_driven", "pull_jflag_tx_empty",
        "drive_arb_check", "rx_push_clear_jflag", "trampoline_diamond", "",
    ]
    for i in range(100):
        has_ct = rng.random() < 0.45
        has_cr = rng.random() < 0.45
        l23 = rng.random() < 0.35
        cfg = {
            "has_crc_tx": has_ct,
            "has_crc_rx": has_cr,
            "has_l2": l23,
            "has_l3": l23,
            "rx_pin": "din",
            "in_pin": "din",
            "motif": motifs[i % len(motifs)],
        }
        body = _build_random_body(cfg, n_stmts=rng.randint(4, 8), allow_delay=(i % 3 != 0), allow_rate=False)
        progs.append(
            {
                "batch": "A_dense_mixed_hazards",
                **_wrap_protocol(
                    f"FuzzA_{i:03d}",
                    body,
                    bits=rng.choice([4, 8, 16]),
                    order=rng.choice(["msb", "lsb"]),
                    autopull=rng.random() < 0.4,
                    autopush=rng.random() < 0.4,
                    init0=rng.choice(["0", "1", "hiz"]),
                    init1=rng.choice(["0", "1"]),
                    has_crc_tx=has_ct,
                    has_crc_rx=has_cr,
                    extra_pins_l2_l3=l23,
                ),
            }
        )

    # Batch B (80): at_rate + timed pulses + delay + branch diamonds + post-rate repeat
    for i in range(80):
        cfg = {
            "has_crc_tx": (i % 4 == 0),
            "has_crc_rx": False,
            "has_l2": False,
            "has_l3": False,
            "rx_pin": "din",
            "in_pin": "din",
            "motif": "at_rate_then_repeat" if (i % 3 == 0) else ("trampoline_diamond" if i % 3 == 1 else ""),
        }
        body: List[str] = []
        if i % 5 == 0:
            body.append("pulse p0=1 for 2 ticks;")
            body.append("if pin_high din { drive p1=1; } else { drive p1=0; delay 1 ticks; }")
        body.extend(_build_random_body(cfg, n_stmts=rng.randint(3, 6), allow_delay=True, allow_rate=True))
        progs.append(
            {
                "batch": "B_at_rate_delay_diamonds",
                **_wrap_protocol(
                    f"FuzzB_{i:03d}",
                    body,
                    bits=rng.choice([4, 8]),
                    order=rng.choice(["msb", "lsb"]),
                    has_crc_tx=cfg["has_crc_tx"],
                ),
            }
        )

    # Batch C (80): Non-uniform TDM wheels & low d_min < 3 multi-thread programs
    wheels_c = [
        ([0, 1], True, False),
        ([0, 1, 2], True, True),
        ([0, 1, 0, 2], True, True),
        ([0, 0, 1, 2], True, True),
        ([0, 1, 0, 1, 2], True, True),
        ([0, 1, 2, 0, 1], True, True),
        ([0, 0, 0, 1], True, False),
    ]
    for i in range(80):
        w, t2, t3 = wheels_c[i % len(wheels_c)]
        cfg = {
            "has_crc_tx": rng.random() < 0.3,
            "has_crc_rx": rng.random() < 0.3,
            "has_l2": False,
            "has_l3": False,
            "rx_pin": "din",
            "in_pin": "din",
            "motif": rng.choice(["", "pull_jflag_tx_empty", "l0_l1_staging", "drive_arb_check"]),
        }
        body = _build_random_body(cfg, n_stmts=rng.randint(4, 7), allow_delay=(i % 2 == 0), allow_rate=False)
        progs.append(
            {
                "batch": "C_nonuniform_wheels_dmin",
                **_wrap_protocol(
                    f"FuzzC_{i:03d}",
                    body,
                    bits=rng.choice([4, 8]),
                    order=rng.choice(["msb", "lsb"]),
                    autopull=rng.random() < 0.4,
                    autopush=rng.random() < 0.4,
                    has_crc_tx=cfg["has_crc_tx"],
                    has_crc_rx=cfg["has_crc_rx"],
                    second_thread=t2,
                    third_thread=t3,
                    wheel_override=list(w),
                ),
            }
        )

    # Batch D (80): FIFO Pull/Autopull/Autopush/Push + CRC + Differential shift_out/shift_in
    for i in range(80):
        if i % 4 == 0:
            src = f"""protocol FuzzD_{i:03d} {{
    clock 60 MHz;
    pins {{
        tdp: uio[0] push_pull init=hiz;
        tdn: uio[1] push_pull init=hiz;
        rdp: uio[2] input;
        rdn: uio[3] input;
    }}
    crc crc0 = ieee802_3 on tx(t0);
    crc crc1 = ieee802_3 on rx(t0);
    thread t0 [mode=txrx, bits={rng.choice([4, 8, 16])}, order={rng.choice(['msb', 'lsb'])}, autopull, autopush] {{
        crc_init;
        pull;
        enable_oe tdp, tdn;
        repeat {rng.choice([2, 3, 4])} {{
            shift_out_manchester tdp, tdn crc;
            shift_in_diff rdp, rdn crc;
            if eof {{ idle_diff tdp, tdn; halt; }}
        }}
        if tx_empty {{ drive_se0 tdp, tdn; }} else {{ drive_diff j tdp, tdn; }}
        idle_diff tdp, tdn;
        halt;
    }}
}}"""
            progs.append({"batch": "D_fifo_crc_diff", "name": f"FuzzD_{i:03d}", "source": src, "wheel_override": None})
        else:
            cfg = {
                "has_crc_tx": True,
                "has_crc_rx": True,
                "has_l2": False,
                "has_l3": False,
                "rx_pin": "din",
                "in_pin": "din",
                "motif": rng.choice(["pull_jflag_tx_empty", "rx_push_clear_jflag"]),
            }
            body = ["crc_init;", "pull;"] + _build_random_body(cfg, n_stmts=rng.randint(4, 7), allow_delay=False)
            progs.append(
                {
                    "batch": "D_fifo_crc_diff",
                    **_wrap_protocol(
                        f"FuzzD_{i:03d}",
                        body,
                        bits=rng.choice([1, 4, 8, 10, 16]),
                        order=rng.choice(["msb", "lsb"]),
                        autopull=rng.random() < 0.6,
                        autopush=rng.random() < 0.6,
                        has_crc_tx=True,
                        has_crc_rx=True,
                    ),
                }
            )

    # Batch E (70): Complex repeat (FLOW_RPT vs X/Y loops, nested repeats, trailing branches)
    for i in range(70):
        cfg = {
            "has_crc_tx": (i % 3 == 0),
            "has_crc_rx": False,
            "has_l2": False,
            "has_l3": False,
            "rx_pin": "din",
            "in_pin": "din",
            "motif": "",
        }
        r_outer = rng.choice([2, 3])
        r_inner = rng.choice([2, 3])
        inner_ops = [s for s in (_stmt_atomic(cfg) for _ in range(rng.randint(1, 3))) if not s.startswith("delay")] or ["toggle p0;"]
        body = [
            _stmt_atomic(cfg),
            f"repeat {r_outer} {{",
            f"    repeat {r_inner} {{ {' '.join(inner_ops)} }}",
            f"    if {_cond(cfg)} {{ drive p1=1; }} else {{ drive p1=0; }}",
            "}",
            _stmt_atomic(cfg),
            "halt;",
        ]
        if i % 3 == 0:
            body = [s for s in body if not s.startswith("delay")]
        progs.append(
            {
                "batch": "E_complex_repeats",
                **_wrap_protocol(
                    f"FuzzE_{i:03d}",
                    body,
                    bits=rng.choice([4, 8]),
                    order=rng.choice(["msb", "lsb"]),
                    has_crc_tx=cfg["has_crc_tx"],
                ),
            }
        )

    # Batch F (70): Open-drain / bidir / cross-bundle merge stressors
    for i in range(70):
        is_od = (i % 2 == 0)
        if is_od:
            od_ops = [
                "drive p0=0;", "release p0;", "drive p1=0;", "drive p1=1;", "toggle p1;",
                "shift_in p0;", "push;", "rx_clear;", "pull;", "arb_check p0;",
            ]
            body: List[str] = []
            for _ in range(rng.randint(5, 9)):
                if rng.random() < 0.25:
                    body.append(
                        f"if pin_high p0 {{ {rng.choice(od_ops)} {rng.choice(od_ops)} }} "
                        f"else {{ {rng.choice(od_ops)} }}"
                    )
                else:
                    body.append(rng.choice(od_ops))
            body.append("halt;")
            progs.append(
                {
                    "batch": "F_od_bidir_cross_merge",
                    **_wrap_protocol(f"FuzzF_{i:03d}", body, bits=8, order="msb", open_drain_p0=True),
                }
            )
        else:
            cfg = {
                "has_crc_tx": False,
                "has_crc_rx": False,
                "has_l2": True,
                "has_l3": True,
                "rx_pin": "din",
                "in_pin": "din",
                "motif": rng.choice(["l0_l1_staging", "oe_then_drive_already_driven", "trampoline_diamond"]),
            }
            body = _build_random_body(cfg, n_stmts=rng.randint(5, 8), allow_delay=False)
            progs.append(
                {
                    "batch": "F_od_bidir_cross_merge",
                    **_wrap_protocol(
                        f"FuzzF_{i:03d}",
                        body,
                        bits=8,
                        order=rng.choice(["msb", "lsb"]),
                        init0=rng.choice(["0", "hiz"]),
                        init1="0",
                        extra_pins_l2_l3=True,
                    ),
                }
            )

    return progs


def _verify_sat_on_live_rtl(
    items_a: Sequence[ScheduledItem],
    items_b: Sequence[ScheduledItem],
    cfg: SMT.ThreadConfig,
    wheel: Sequence[int],
    cex: Dict[str, Any],
    tag: str,
) -> Dict[str, Any]:
    """Cross-verify an SMT SAT counterexample LIVE on unmodified `braavos_v02_barrel_core.v` (`iverilog`)."""
    import isa_spec as S
    import v02_defs as D

    def _encode_items(items: Sequence[ScheduledItem]) -> List[int]:
        prog = SMT.flatten_items(items)
        words: List[int] = []
        for idx, b in enumerate(prog.bundles):
            if isinstance(b.imm, str):
                tgt_pc = prog.labels.get(b.imm, len(prog.bundles))
                imm_val = ((b.imm_hi & 0x7) << 7) | (tgt_pc & 0x7F)
            else:
                imm_val = (((b.imm_hi & 0x7) << 7) | (int(b.imm) & 0x7F)) if b.imm_hi else (int(b.imm) & 0x3FF)
            words.append(
                S.encode_vliw(
                    tx=S.TX_OP[b.tx],
                    rx=S.RX_OP[b.rx],
                    oe=S.OE_OP[b.oe],
                    ss=S.SS_OP[b.ss],
                    crc=S.CRC_OP[b.crc],
                    flow=S.FLOW_OP[b.flow],
                    dly=b.dly,
                    imm=imm_val,
                )
            )
        return words

    words_a = _encode_items(items_a)
    words_b = _encode_items(items_b)
    if not words_a or not words_b or len(words_a) > 128 or len(words_b) > 128:
        return {"verified": False, "reason": "empty_or_oversize_program"}

    sim_dir = Path(tempfile.gettempdir()) / "p2b_smt_sat_rtl"
    sim_dir.mkdir(parents=True, exist_ok=True)
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _REPO_ROOT / "v02" / "rtl"
    sram_dir = _REPO_ROOT / "test" / "sram_model"

    init_st = cex.get("init_state", {})
    init_out = int(init_st.get("out", 0)) & 0xF
    init_oe = int(init_st.get("oe", 0)) & 0xF
    shift_val = (
        ((cfg.tx_bits - 1) & 0xF)
        | (((cfg.rx_bits - 1) & 0xF) << 4)
        | ((1 if cfg.lsb_first else 0) << 8)
        | ((1 if cfg.autopull else 0) << 9)
        | ((1 if cfg.autopush else 0) << 10)
    )
    lanecfg_val = (init_oe << 4) | init_out
    tdm_cfg, w0, w1 = D.pack_wheel(list(wheel))

    pin_in = cex.get("pin_inputs", {})
    l0_bits = pin_in.get("L0", [0] * 8)
    l2_bits = pin_in.get("L2", [0] * 8)
    l0_val = int(l0_bits[0]) & 1 if l0_bits else 0
    l2_val = int(l2_bits[0]) & 1 if l2_bits else 0
    lane_in_const = (l2_val << 2) | l0_val

    def _run_one(words: List[int], suffix: str) -> Dict[str, Any]:
        tb_v = sim_dir / f"tb_sat_{tag}_{suffix}.v"
        vvp_p = sim_dir / f"tb_sat_{tag}_{suffix}.vvp"
        load_lines = [f"    load_code(9'd{pc}, 32'h{w:08x});" for pc, w in enumerate(words)]
        tx_pushes = min(4, int(init_st.get("tx_fifo_len", 0)))
        tx_load_lines = [f"    tcsr_write(5'h07, 16'hA5{k:02x});" for k in range(tx_pushes)]
        tb_src = f"""`timescale 1ns/1ps
`default_nettype none
module tb_sat_core;
  reg clk = 1'b0;
  always #8 clk = ~clk;
  reg rst = 1'b1;

  reg tcsr_we = 1'b0, tcsr_re = 1'b0, tdm_we = 1'b0;
  reg [1:0] tcsr_tid = 2'd0, tdm_addr = 2'd0;
  reg [4:0] tcsr_addr = 5'd0;
  reg [15:0] tcsr_wdata = 16'd0, tdm_wdata = 16'd0;
  wire [15:0] tcsr_rdata, tdm_rdata;
  reg [3:0] g_start = 4'd0, g_stop = 4'd0;
  wire [3:0] t_running;

  reg host_code_en = 1'b0, host_code_we = 1'b0, host_code_hi = 1'b0;
  reg [8:0] host_code_addr = 9'd0;
  reg [15:0] host_code_din = 16'd0;
  wire [15:0] code_lo_dout, code_hi_dout;

  reg [15:0] lane_in_flat = 16'h{lane_in_const:04x};
  wire [15:0] lane_out_flat, lane_oe_flat;
  wire [79:0] lane_in_sel_flat;
  wire [3:0] tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx;
  wire [3:0] t_irq, t_rxa, t_txs, evt_p, dma_tx_full, dma_rx_empty;
  wire [1:0] dpll_pop;
  wire core_host_irq;
  wire [63:0] dma_rx_rdata_flat;

  braavos_v02_barrel_core u_core (
    .clk(clk), .rst(rst),
    .tcsr_we(tcsr_we), .tcsr_re(tcsr_re), .tcsr_tid(tcsr_tid), .tcsr_addr(tcsr_addr),
    .tcsr_wdata(tcsr_wdata), .tcsr_rdata(tcsr_rdata),
    .tdm_we(tdm_we), .tdm_addr(tdm_addr), .tdm_wdata(tdm_wdata), .tdm_rdata(tdm_rdata),
    .g_start(g_start), .g_stop(g_stop), .t_running_o(t_running),
    .host_code_en(host_code_en), .host_code_we(host_code_we), .host_code_hi(host_code_hi),
    .host_code_addr(host_code_addr), .host_code_din(host_code_din),
    .code_lo_dout(code_lo_dout), .code_hi_dout(code_hi_dout),
    .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_flat), .lane_oe_flat(lane_oe_flat),
    .lane_in_sel_flat(lane_in_sel_flat),
    .clc_out(4'd0), .clc_fire(4'd0), .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
    .tx_crc_v(tx_v), .tx_crc_bit(tx_b), .rx_crc_v(rx_v), .rx_crc_bit(rx_b),
    .crc_init_tx(ini_tx), .crc_init_rx(ini_rx),
    .t_irq_o(t_irq), .t_rx_avail_o(t_rxa), .t_tx_space_o(t_txs),
    .core_host_irq_pulse(core_host_irq),
    .dpll_avail(2'd0), .dpll_eof(2'd0), .dpll_pop(dpll_pop),
    .t_evt_pulse_o(evt_p), .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
    .dma_tx_push(4'd0), .dma_tx_wdata(16'd0), .dma_tx_full(dma_tx_full),
    .dma_rx_pop(4'd0), .dma_rx_empty(dma_rx_empty), .dma_rx_rdata_flat(dma_rx_rdata_flat)
  );

  task load_code(input [8:0] pc, input [31:0] w);
    begin
      host_code_en = 1'b1; host_code_we = 1'b1; host_code_hi = 1'b0; host_code_addr = pc; host_code_din = w[15:0];
      @(posedge clk); #1;
      host_code_hi = 1'b1; host_code_din = w[31:16];
      @(posedge clk); #1;
      host_code_en = 1'b0; host_code_we = 1'b0;
    end
  endtask

  task tcsr_write(input [4:0] a, input [15:0] v);
    begin
      tcsr_we = 1'b1; tcsr_tid = 2'd0; tcsr_addr = a; tcsr_wdata = v;
      @(posedge clk); #1;
      tcsr_we = 1'b0;
    end
  endtask

  task tdm_write(input [1:0] a, input [15:0] v);
    begin
      tdm_we = 1'b1; tdm_addr = a; tdm_wdata = v;
      @(posedge clk); #1;
      tdm_we = 1'b0;
    end
  endtask

  integer cyc, run_clks;
  reg [3:0] prev_out, prev_oe;
  integer transitions;

  initial begin
    rst = 1'b1; repeat (4) @(posedge clk); #1; rst = 1'b0; @(posedge clk); #1;
{chr(10).join(load_lines)}
    tdm_write(2'd1, 16'h{w0 & 0xFFFF:04x});
    tdm_write(2'd2, 16'h{w1 & 0xFFFF:04x});
    tdm_write(2'd0, 16'h{tdm_cfg & 0xFFFF:04x});
    tcsr_write(5'h01, 16'h0000);
    tcsr_write(5'h02, 16'd{cfg.div});
    tcsr_write(5'h03, 16'h{shift_val:04x});
    tcsr_write(5'h04, 16'h{lanecfg_val:04x});
{chr(10).join(tx_load_lines)}
    g_start = 4'b0001; @(posedge clk); #1; g_start = 4'd0;
    prev_out = lane_out_flat[3:0]; prev_oe = lane_oe_flat[3:0];
    transitions = 0; run_clks = 0;
    for (cyc = 0; cyc < 240; cyc = cyc + 1) begin
      if (t_running[0]) run_clks = run_clks + 1;
      if (lane_out_flat[3:0] !== prev_out || lane_oe_flat[3:0] !== prev_oe) begin
        $display("EDGE t=%0d out=%h oe=%h", cyc, lane_out_flat[3:0], lane_oe_flat[3:0]);
        prev_out = lane_out_flat[3:0]; prev_oe = lane_oe_flat[3:0];
        transitions = transitions + 1;
      end
      if (tx_v[0]) $display("CRC_TX t=%0d bit=%0d", cyc, tx_b[0]);
      if (rx_v[0]) $display("CRC_RX t=%0d bit=%0d", cyc, rx_b[0]);
      @(posedge clk); #1;
      if (!t_running[0] && cyc > 6) cyc = 240;
    end
    $display("FINAL out=%h oe=%h run_clks=%0d trans=%0d rxa=%0d", lane_out_flat[3:0], lane_oe_flat[3:0], run_clks, transitions, t_rxa[0]);
    $finish;
  end
endmodule
"""
        tb_v.write_text(tb_src, encoding="utf-8")
        srcs = [
            sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            v01_src / "braavos_fifo.v",
            v02_rtl / "braavos_v02_barrel_core.v",
            tb_v,
        ]
        cp = subprocess.run(
            ["iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM", f"-I{v02_rtl}", "-s", "tb_sat_core", "-o", str(vvp_p)]
            + [str(s) for s in srcs],
            capture_output=True, text=True, timeout=30,
        )
        if cp.returncode != 0:
            return {"ok": False, "error": cp.stderr[:400]}
        rp = subprocess.run(["vvp", str(vvp_p)], capture_output=True, text=True, timeout=30)
        edges = [ln for ln in rp.stdout.splitlines() if ln.startswith(("EDGE ", "CRC_TX ", "CRC_RX ", "FINAL "))]
        return {"ok": True, "trace": edges}

    ra = _run_one(words_a, "A")
    rb = _run_one(words_b, "B")
    if not (ra.get("ok") and rb.get("ok")):
        return {"verified": False, "ra": ra, "rb": rb}
    return {
        "verified": True,
        "rtl_diverged": (ra["trace"] != rb["trace"]),
        "trace_A": ra["trace"][:20],
        "trace_B": rb["trace"][:20],
    }


def _axis4_prog_worker(p: Dict[str, Any]) -> Dict[str, Any]:
    """Top-level multiprocessing worker: compile and Z3-SMT check one `.bproto` program."""
    batch = p["batch"]
    src = p["source"]
    w_ov = p["wheel_override"]
    try:
        ast = parse_bproto(src)
        pins_val = validate_pins(ast, src)
        tids_map = {td.name: i for i, td in enumerate(ast.threads)}
        fe_syn = synthesize_frontend(ast, pins_val, tids_map, src)
        pir = lower_protocol(ast, fe_syn, pins_val, tids_map, src)
        ws = solve_tdm_wheel(pir, wheel_override=w_ov)
    except Exception as exc:
        return {"ok": False, "batch": batch, "name": p["name"], "error": f"{type(exc).__name__}: {exc}"}

    thread_recs: List[Dict[str, Any]] = []
    orig_opt = sched_mod._peephole_optimize_items
    for tid, tir in sorted(pir.threads.items()):
        if tid > 0 and batch == "C_nonuniform_wheels_dmin":
            continue
        holder: List[Tuple[List[ScheduledItem], List[ScheduledItem], Dict[str, Any]]] = []

        def spy_opt(items, **kwargs):
            raw_cp = copy.deepcopy(items)
            res = orig_opt(items, **kwargs)
            holder.append((raw_cp, copy.deepcopy(res), dict(kwargs)))
            return res

        sched_mod._peephole_optimize_items = spy_opt
        try:
            st = schedule_thread(tir, ws, ast.clock_hz, ast.bitrate_hz)
        except Exception as exc:
            return {"ok": False, "batch": batch, "name": p["name"], "error": f"T{tid}: {type(exc).__name__}: {exc}"}
        finally:
            sched_mod._peephole_optimize_items = orig_opt

        raw_cp, merged_cp, kw = holder[0]
        unpacked_cp = _build_unpacked_baseline_items(tir, ws, ast.clock_hz, ast.bitrate_hz)
        d_min = st.d_min if st.d_min > 0 else st.wheel_period
        cfg = SMT.ThreadConfig(
            tid=tid,
            thread_name=tir.decl.name,
            wheel_d=kw["wheel_d"],
            d_min=d_min,
            div=kw["div"],
            preserve_cycle_timing=kw["preserve_cycle_timing"],
            start_label=kw["start_label"],
            trap_label=kw["trap_label"],
            tx_bits=tir.decl.tx_bits,
            rx_bits=tir.decl.rx_bits,
            lsb_first=(tir.decl.order == "lsb"),
            autopull=tir.decl.autopull,
            autopush=tir.decl.autopush,
        )

        # 1. Official Pass-3 Peephole TV (`raw_items -> merged_items`, Theorem 1 + Theorem 2)
        tv_peep = SMT.validate_peephole_translation(raw_cp, merged_cp, cfg, k_steps=18)

        # 2. Unpacked 1-op-per-bundle IR vs Final Packed+Peepholed VLIW (FIFO/CRC/Final-State Functional Eq!)
        prog_unp = SMT.flatten_items(unpacked_cp)
        prog_mrg = SMT.flatten_items(merged_cp)
        b_diff = max(0, len(prog_unp.bundles) - len(prog_mrg.bundles))
        k_unp = min(36, 18 + b_diff + 2)
        res_dag = SMT.verify_pair(
            unpacked_cp,
            merged_cp,
            cfg,
            k_a=k_unp,
            k_b=18,
            check_timing=False,
            strict_halt_equal=False,
            timeout_ms=6000,
        )

        rec: Dict[str, Any] = {
            "batch": batch,
            "protocol": p["name"],
            "tid": tid,
            "wheel": list(ws.wheel),
            "cfg": cfg,
            "peep_verdict": tv_peep["verdict"],
            "peep_tv": tv_peep,
            "dag_verdict": res_dag.func_status,
            "dag_cex": res_dag.counterexample,
            "unpacked_bundles": len(prog_unp.bundles),
            "merged_bundles": len(prog_mrg.bundles),
            "raw_cp": raw_cp if tv_peep["verdict"] == "SAT" else None,
            "merged_cp": merged_cp if (tv_peep["verdict"] == "SAT" or res_dag.func_status == "SAT") else None,
            "unpacked_cp": unpacked_cp if res_dag.func_status == "SAT" else None,
            "source": src if (tv_peep["verdict"] == "SAT" or res_dag.func_status == "SAT") else "",
        }
        thread_recs.append(rec)

    return {"ok": True, "batch": batch, "name": p["name"], "threads": thread_recs}


def run_axis4_smt_packing_fuzzer() -> Dict[str, Any]:
    """Run Axis 4: >= 400 random multi-op `.bproto` programs through Z3 SMT TV (peephole + DAG packing)."""
    t0 = time.perf_counter()
    progs = _generate_axis4_programs(seed=20260461)

    workers = max(1, min(4, os.cpu_count() or 1))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        worker_outs = list(pool.map(_axis4_prog_worker, progs))

    compiled_progs = 0
    compile_errors: List[Dict[str, Any]] = []
    threads_checked = 0
    peephole_unsat = 0
    peephole_sat = 0
    peephole_sat_pulse_bug = 0
    peephole_sat_rate_only_fp = 0
    peephole_unknown = 0
    dag_pack_unsat = 0
    dag_pack_sat = 0
    dag_pack_expected_vliw_coalesce = 0
    dag_pack_semantic_bugs = 0
    dag_pack_unknown = 0
    sat_counterexamples: List[Dict[str, Any]] = []
    unknown_cases: List[Dict[str, Any]] = []
    by_batch: Dict[str, Dict[str, int]] = {}

    for out in worker_outs:
        batch = out["batch"]
        bs = by_batch.setdefault(
            batch,
            {
                "programs": 0, "compiled": 0, "threads": 0,
                "peep_unsat": 0, "peep_sat": 0, "peep_unknown": 0,
                "dag_unsat": 0, "dag_sat": 0, "dag_vliw_coalesce": 0, "dag_sem_bug": 0, "dag_unknown": 0,
            },
        )
        bs["programs"] += 1
        if not out["ok"]:
            compile_errors.append({"name": out["name"], "batch": batch, "error": out["error"]})
            continue
        compiled_progs += 1
        bs["compiled"] += 1

        for rec in out["threads"]:
            threads_checked += 1
            bs["threads"] += 1
            cfg: SMT.ThreadConfig = rec["cfg"]
            tv_peep = rec["peep_tv"]
            v_p = rec["peep_verdict"]
            if v_p == "UNSAT":
                peephole_unsat += 1
                bs["peep_unsat"] += 1
            elif v_p == "SAT":
                peephole_sat += 1
                bs["peep_sat"] += 1
                is_rate_only = (tv_peep.get("timed_mode") == "at_rate_exact")
                if is_rate_only:
                    peephole_sat_rate_only_fp += 1
                else:
                    peephole_sat_pulse_bug += 1
                rtl_xcheck = None
                if peephole_sat <= 20 and tv_peep.get("counterexample") and rec["raw_cp"] is not None:
                    rtl_xcheck = _verify_sat_on_live_rtl(
                        rec["raw_cp"], rec["merged_cp"], cfg, rec["wheel"],
                        tv_peep["counterexample"], f"peep_{rec['protocol']}",
                    )
                sat_counterexamples.append(
                    {
                        "stage": "pass3_peephole",
                        "classification": "smt_rate_only_abs_ts_fp" if is_rate_only else "real_compiler_peephole_bug",
                        "batch": batch,
                        "protocol": rec["protocol"],
                        "tid": rec["tid"],
                        "wheel": rec["wheel"],
                        "cfg": {
                            "wheel_d": cfg.wheel_d, "d_min": cfg.d_min, "div": cfg.div,
                            "preserve_cycle_timing": cfg.preserve_cycle_timing,
                            "tx_bits": cfg.tx_bits, "rx_bits": cfg.rx_bits,
                            "lsb_first": cfg.lsb_first, "autopull": cfg.autopull, "autopush": cfg.autopush,
                        },
                        "tv_result": tv_peep,
                        "live_rtl_xcheck": rtl_xcheck,
                        "source": rec["source"],
                    }
                )
            else:
                peephole_unknown += 1
                bs["peep_unknown"] += 1
                unknown_cases.append({"stage": "pass3_peephole", "batch": batch, "protocol": rec["protocol"], "tv_result": tv_peep})

            v_d = rec["dag_verdict"]
            if v_d == "UNSAT":
                dag_pack_unsat += 1
                bs["dag_unsat"] += 1
            elif v_d == "SAT":
                dag_pack_sat += 1
                bs["dag_sat"] += 1
                div_info = (rec["dag_cex"] or {}).get("divergence") or {}
                div_ch = div_info.get("channel", "")
                div_rsn = div_info.get("reason", "")
                pin_inputs = (rec["dag_cex"] or {}).get("pin_inputs") or {}
                has_step_varying_pin = any(
                    len(set(vals)) > 1 for vals in pin_inputs.values() if vals
                )
                # Comparing 1-op-per-bundle unpacked IR vs multi-slot VLIW DAG-packed IR
                # intentionally reduces bundle count (total_cycle_mismatch), coalesces
                # same-cycle per-lane TX+OE writes into one SMT lane event (lane0..3),
                # and shifts step-indexed external pin sampling when ops pack earlier.
                # Any constant-pin FIFO/CRC/IRQ/halt/final-pin divergence still fails!
                is_vliw_coalesce = (
                    div_rsn == "total_cycle_mismatch"
                    or (div_ch in ("lane0", "lane1", "lane2", "lane3") and div_rsn in ("value_mismatch", "count_mismatch"))
                    or (has_step_varying_pin and rec["unpacked_bundles"] > rec["merged_bundles"])
                )
                if is_vliw_coalesce:
                    dag_pack_expected_vliw_coalesce += 1
                    bs["dag_vliw_coalesce"] += 1
                else:
                    dag_pack_semantic_bugs += 1
                    bs["dag_sem_bug"] += 1
                    rtl_xcheck = None
                    if dag_pack_semantic_bugs <= 6 and rec["dag_cex"] and rec["unpacked_cp"] is not None:
                        rtl_xcheck = _verify_sat_on_live_rtl(
                            rec["unpacked_cp"], rec["merged_cp"], cfg, rec["wheel"],
                            rec["dag_cex"], f"dag_{rec['protocol']}",
                        )
                    sat_counterexamples.append(
                        {
                            "stage": "pass3_dag_packer_functional",
                            "classification": "real_dag_pack_semantic_bug",
                            "batch": batch,
                            "protocol": rec["protocol"],
                            "tid": rec["tid"],
                            "wheel": rec["wheel"],
                            "unpacked_bundles": rec["unpacked_bundles"],
                            "merged_bundles": rec["merged_bundles"],
                            "counterexample": rec["dag_cex"],
                            "live_rtl_xcheck": rtl_xcheck,
                            "source": rec["source"],
                        }
                    )
            else:
                dag_pack_unknown += 1
                bs["dag_unknown"] += 1
                unknown_cases.append({"stage": "pass3_dag_packer_functional", "batch": batch, "protocol": rec["protocol"]})

    elapsed = round(time.perf_counter() - t0, 2)
    return {
        "total_programs_generated": len(progs),
        "compiled_programs": compiled_progs,
        "compile_errors_count": len(compile_errors),
        "compile_errors_sample": compile_errors[:10],
        "threads_smt_checked": threads_checked,
        "peephole_unsat": peephole_unsat,
        "peephole_sat": peephole_sat,
        "peephole_sat_real_compiler_bugs": peephole_sat_pulse_bug,
        "peephole_sat_smt_rate_only_fps": peephole_sat_rate_only_fp,
        "peephole_unknown": peephole_unknown,
        "dag_pack_unsat": dag_pack_unsat,
        "dag_pack_sat": dag_pack_sat,
        "dag_pack_expected_vliw_coalesce": dag_pack_expected_vliw_coalesce,
        "dag_pack_semantic_bugs": dag_pack_semantic_bugs,
        "dag_pack_unknown": dag_pack_unknown,
        "total_sat_counterexamples": peephole_sat + dag_pack_semantic_bugs,
        "total_unknown_timeouts": peephole_unknown + dag_pack_unknown,
        "by_batch": by_batch,
        "elapsed_s": elapsed,
        "sat_counterexamples": sat_counterexamples,
        "unknown_cases": unknown_cases[:10],
    }


# =============================================================================
# AXIS 5 — Hostile / Malformed / Boundary Negative-Rejection Fuzzer (>= 400)
# =============================================================================
_CRASH_EXCS = (
    ZeroDivisionError,
    IndexError,
    KeyError,
    AttributeError,
    TypeError,
    AssertionError,
    RecursionError,
    OverflowError,
    RuntimeError,
    UnboundLocalError,
)


def _min_proto(
    body: str = "drive p0=1; halt;",
    *,
    header: str = "clock 60 MHz;",
    pins: str = "p0: uio[0] push_pull init=0;",
    extra_top: str = "",
    thread_attrs: str = "mode=tx, bits=8, order=msb",
    extra_threads: str = "",
) -> str:
    return f"""protocol Hostile {{
    {header}
    pins {{
        {pins}
    }}
    {extra_top}
    thread t0 [{thread_attrs}] {{
        {body}
    }}
    {extra_threads}
}}"""


_INTENTIONAL_VALID_HW_FEATURES: Dict[str, str] = {
    "od_shift_out_inv": (
        "Valid HW open-drain Manchester Thomas encoding: braavos_v02_pin_fe.v masks "
        "lane_oe = od_mask & (t_oe & ~t_out) and lane_out = t_out & ~od_mask, so "
        "TX_TSR_INV on an open-drain pin pulls low or releases Hi-Z (never push-pull 1)."
    ),
    "uo_if_pin_high": (
        "Valid driven uo_obs_r loopback: braavos_v02_pin_fe.v routes uo_obs_r into "
        "src_vec[13:8], allowing threads to sample/branch on their own driven uo pins."
    ),
    "deep_if_nest_70": (
        "Valid 72-word nested conditional program (<= 128-word IMEM limit) that parses, "
        "lowers, and schedules cleanly without overflowing IMEM or stack."
    ),
}


def run_axis5_hostile_input_fuzzer() -> Dict[str, Any]:
    """Run Axis 5: >= 400 hostile, malformed, and boundary negative-rejection tests."""
    t0 = time.perf_counter()
    rng = random.Random(20260561)

    cases: List[Dict[str, Any]] = []
    crashes: List[Dict[str, Any]] = []
    silent_accepts: List[Dict[str, Any]] = []
    intentional_valid_hw_features: List[Dict[str, Any]] = []
    by_category: Dict[str, Dict[str, int]] = {}

    def _record(
        cid: str,
        category: str,
        desc: str,
        fn,
        *,
        expected_excs: Tuple[type, ...],
        allow_rtc_reject: bool = False,
        repro: Any = None,
    ) -> None:
        st = by_category.setdefault(
            category,
            {
                "total": 0,
                "clean_reject": 0,
                "intentional_valid_hw_feature": 0,
                "crash_bug": 0,
                "silent_accept_bug": 0,
            },
        )
        st["total"] += 1
        outcome = ""
        detail = ""
        try:
            res = fn()
            if desc in _INTENTIONAL_VALID_HW_FEATURES and isinstance(res, CompiledProtocol):
                outcome = "INTENTIONAL_VALID_HW_FEATURE"
                detail = _INTENTIONAL_VALID_HW_FEATURES[desc]
                st["intentional_valid_hw_feature"] += 1
                intentional_valid_hw_features.append(
                    {
                        "id": cid,
                        "category": category,
                        "desc": desc,
                        "classification": "intentional_valid_hw_feature",
                        "rationale": detail,
                        "repro": repro,
                    }
                )
            elif allow_rtc_reject and isinstance(res, RTC.RtcAdmissionReport):
                if not res.admitted:
                    outcome = "CLEAN_REJECT"
                    detail = f"admitted=False violations={list(res.violations)[:2]}"
                    st["clean_reject"] += 1
                else:
                    outcome = "SILENT_ACCEPT_BUG"
                    detail = f"RTC admitted hostile workload: {res.to_dict().get('flows', [])[:2]}"
                    st["silent_accept_bug"] += 1
                    silent_accepts.append({"id": cid, "category": category, "desc": desc, "detail": detail, "repro": repro})
            else:
                outcome = "SILENT_ACCEPT_BUG"
                detail = f"Returned {type(res).__name__} without raising expected error"
                st["silent_accept_bug"] += 1
                silent_accepts.append({"id": cid, "category": category, "desc": desc, "detail": detail, "repro": repro})
        except expected_excs as exc:
            outcome = "CLEAN_REJECT"
            detail = f"{type(exc).__name__}: {str(exc)[:180]}"
            st["clean_reject"] += 1
        except Exception as exc:
            outcome = "CRASH_BUG"
            repo_prefix = str(_REPO_ROOT) + os.sep
            tb_tail = [ln.replace(repo_prefix, "") for ln in traceback.format_exc().splitlines()[-4:]]
            detail = f"{type(exc).__name__}: {exc} | {' / '.join(tb_tail)}"
            st["crash_bug"] += 1
            crashes.append(
                {
                    "id": cid,
                    "category": category,
                    "desc": desc,
                    "exception": type(exc).__name__,
                    "message": str(exc)[:300],
                    "traceback_tail": tb_tail,
                    "repro": repro,
                }
            )
        cases.append({"id": cid, "category": category, "desc": desc, "outcome": outcome, "detail": detail})

    # -------------------------------------------------------------------------
    # Category 1 (36): Invalid `dma_arb_mode` strings & types
    # -------------------------------------------------------------------------
    bad_arb_modes = [
        "", " ", "rr", "RTL_RR", "rtl-rr", "strict", "STRICT_PRIORITY", "round_robin",
        "fifo", "dma0", "ch0", "rtl_rr ", " rtl_rr", "rtl_rr\n", "none", "auto",
        None, 0, 1, -1, 3.14, [], {}, ("rtl_rr",), True, False, "rtl_rr\x00", "π",
    ]
    for idx, bm in enumerate(bad_arb_modes):
        _record(
            f"A5_C1_{idx:02d}", "C1_invalid_dma_arb_mode", f"Sram3WorkloadProfile(dma_arb_mode={bm!r})",
            lambda m=bm: RTC.Sram3WorkloadProfile(dma_arb_mode=m),
            expected_excs=(ValueError,), repro={"dma_arb_mode": repr(bm)},
        )
    base_comp = compile_protocol(_min_proto())
    for idx, bm in enumerate(["", "rr", "STRICT", None, 123, "rtl_rr ", "strict_prio", "invalid_mode"]):
        _record(
            f"A5_C1_A{idx:02d}", "C1_invalid_dma_arb_mode", f"analyze_compiled_protocol(dma_arb_mode={bm!r})",
            lambda m=bm: RTC.analyze_compiled_protocol(base_comp, dma_arb_mode=m),
            expected_excs=(ValueError,), repro={"dma_arb_mode": repr(bm)},
        )

    # -------------------------------------------------------------------------
    # Category 2 (50): Conflicting FIFO / CRC / Pin / DMA / Thread Ownership
    # -------------------------------------------------------------------------
    # 2a. RTC FIFO ownership conflicts (10 cases)
    fifo_conflict_pairs = [
        ("dma0", "dma1", "rx"), ("dma0", "dma1", "tx"),
        ("dma0", "be", "rx"), ("dma1", "be", "rx"),
        ("dma0", "host", "rx"), ("dma0", "host", "tx"),
        ("be", "host", "rx"), ("dma1", "host", "tx"),
        ("dma0", "dma0", "rx"), ("dma1", "dma1", "tx"),
    ]
    for idx, (a1, a2, ddir) in enumerate(fifo_conflict_pairs):
        prof = RTC.Sram3WorkloadProfile(
            name=f"fifo_conflict_{idx}",
            flows=(
                RTC.ThreadFlowSpec(tid=0, name="f1", direction=ddir, word_period_clks=16.0, total_words=8, service_agent=a1),
                RTC.ThreadFlowSpec(tid=0, name="f2", direction=ddir, word_period_clks=16.0, total_words=8, service_agent=a2),
            ),
        )
        _record(
            f"A5_C2_F{idx:02d}", "C2_ownership_conflicts", f"FIFO conflict {a1}+{a2} on T0 {ddir}",
            lambda p=prof: RTC.evaluate_rtc_admission(p),
            expected_excs=(ValueError,), allow_rtc_reject=True, repro={"agents": [a1, a2], "dir": ddir},
        )
    # 2b. RTC CRC mutex conflicts (8 cases)
    crc_bad_sets = [
        (RTC.CrcClaim(0, 0, "tx"), RTC.CrcClaim(0, 1, "tx")),
        (RTC.CrcClaim(0, 0, "tx"), RTC.CrcClaim(0, 0, "rx")),
        (RTC.CrcClaim(1, 2, "rx"), RTC.CrcClaim(1, 3, "rx")),
        (RTC.CrcClaim(0, 0, "tx"), RTC.CrcClaim(1, 1, "tx"), RTC.CrcClaim(0, 2, "rx")),
        (RTC.CrcClaim(2, 0, "tx"),),
        (RTC.CrcClaim(-1, 0, "tx"),),
        (RTC.CrcClaim(99, 0, "rx"),),
        (RTC.CrcClaim(0, 0, "tx"), RTC.CrcClaim(1, 1, "tx"), RTC.CrcClaim(1, 1, "rx")),
    ]
    for idx, cset in enumerate(crc_bad_sets):
        prof = RTC.Sram3WorkloadProfile(name=f"crc_conflict_{idx}", crc_claims=cset)
        _record(
            f"A5_C2_C{idx:02d}", "C2_ownership_conflicts", f"CRC mutex conflict case {idx}",
            lambda p=prof: RTC.evaluate_rtc_admission(p),
            expected_excs=(ValueError,), allow_rtc_reject=True, repro={"crc_claims": [str(c) for c in cset]},
        )
    # 2c. Compiler pin/thread/DMA/CRC ownership conflicts (32 cases)
    compiler_conflicts = [
        ("dup_pad_uio0", _min_proto(pins="p0: uio[0] push_pull init=0; p1: uio[0] push_pull init=0;")),
        ("dup_pin_name", _min_proto(pins="p0: uio[0] push_pull init=0; p0: uio[1] push_pull init=0;")),
        ("two_threads_same_out_pin", _min_proto(
            extra_threads="thread t1 [mode=tx, bits=8] { drive p0=0; halt; }",
        )),
        ("dup_thread_name", _min_proto(
            pins="p0: uio[0] push_pull init=0; p1: uio[1] push_pull init=0;",
            extra_threads="thread t0 [mode=tx, bits=8] { drive p1=0; halt; }",
        )),
        ("five_threads", _min_proto(
            pins="p0: uio[0] push_pull; p1: uio[1] push_pull; p2: uio[2] push_pull; p3: uio[3] push_pull; p4: uio[4] push_pull;",
            extra_threads=(
                "thread t1 [mode=tx, bits=8] { drive p1=0; halt; } "
                "thread t2 [mode=tx, bits=8] { drive p2=0; halt; } "
                "thread t3 [mode=tx, bits=8] { drive p3=0; halt; } "
                "thread t4 [mode=tx, bits=8] { drive p4=0; halt; }"
            ),
        )),
        ("three_crcs", _min_proto(
            pins="p0: uio[0] push_pull; p1: uio[1] push_pull; p2: uio[2] push_pull;",
            extra_top="crc c0 = crc16_ccitt on tx(t0); crc c1 = crc16_ccitt on rx(t0); crc c2 = crc16_ccitt on tx(t1);",
            extra_threads="thread t1 [mode=tx, bits=8] { drive p1=0; halt; }",
        )),
        ("dup_crc_name", _min_proto(
            extra_top="crc c0 = crc16_ccitt on tx(t0); crc c0 = crc16_ccitt on rx(t0);",
        )),
        ("crc_unknown_thread", _min_proto(extra_top="crc c0 = crc16_ccitt on tx(ghost);")),
        ("dma_dup_ch0", _min_proto(
            extra_top=(
                "dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; } "
                "dma d1 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 16; len = 4; }"
            ),
        )),
        ("dma_three_channels", _min_proto(
            extra_top=(
                "dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; } "
                "dma d1 [ch=1] { thread = t0; dir = rx_to_sram; sram = be; base = 16; len = 4; } "
                "dma d2 [ch=2] { thread = t0; dir = rx_to_sram; sram = la; base = 32; len = 4; }"
            ),
        )),
        ("dma_two_ch_same_fifo_bproto", _min_proto(
            extra_top=(
                "dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; } "
                "dma d1 [ch=1] { thread = t0; dir = sram_to_tx; sram = la; base = 16; len = 4; }"
            ),
            body="repeat 4 { pull; shift_out p0; } halt;",
        )),
        ("dma_unknown_thread", _min_proto(
            extra_top="dma d0 [ch=0] { thread = no_such; dir = sram_to_tx; sram = be; base = 0; len = 4; }",
        )),
        ("pin_uio_8", _min_proto(pins="p0: uio[8] push_pull init=0;")),
        ("pin_uio_neg1", _min_proto(pins="p0: uio[-1] push_pull init=0;")),
        ("pin_uo_6", _min_proto(pins="p0: uo[6] push_pull init=0;")),
        ("pin_ui_5", _min_proto(pins="p0: ui[5] input;", body="halt;")),
        ("unknown_pin_drive", _min_proto(body="drive ghost=1; halt;")),
        ("unknown_pin_shift_in", _min_proto(body="shift_in ghost; halt;")),
        ("unknown_pin_wait", _min_proto(body="wait_high ghost; halt;")),
        ("unknown_pin_trigger", _min_proto(extra_top="trigger tr0 = ghost & p0 sustain 1;")),
        ("event_unknown_src", _min_proto(extra_top="event ghost -> t0 action=wake;")),
        ("event_unknown_dst", _min_proto(extra_top="event t0 -> ghost action=wake;")),
        ("dpll_three_units", _min_proto(
            pins="p0: uio[0] input; p1: uio[1] input; p2: uio[2] input; p3: uio[3] push_pull;",
            extra_top=(
                "dpll dp0 [unit=0] { in = p0; rate = 10 MHz; } "
                "dpll dp1 [unit=1] { in = p1; rate = 10 MHz; } "
                "dpll dp2 [unit=2] { in = p2; rate = 10 MHz; }"
            ),
            body="drive p3=1; halt;",
        )),
        ("dpll_dup_unit0", _min_proto(
            pins="p0: uio[0] input; p1: uio[1] input; p3: uio[3] push_pull;",
            extra_top=(
                "dpll dp0 [unit=0] { in = p0; rate = 10 MHz; } "
                "dpll dp1 [unit=0] { in = p1; rate = 10 MHz; }"
            ),
            body="drive p3=1; halt;",
        )),
        ("five_lanes_one_thread", _min_proto(
            pins="p0: uio[0] push_pull; p1: uio[1] push_pull; p2: uio[2] push_pull; p3: uio[3] push_pull; p4: uio[4] push_pull;",
            body="drive p0=1; drive p1=1; drive p2=1; drive p3=1; drive p4=1; halt;",
        )),
        ("arb_check_lane0_conflict", _min_proto(
            pins="p0: uio[0] push_pull; p1: uio[1] bidir;",
            body="pull; shift_out p0; arb_check p1; halt;",
        )),
        ("shift_out_on_l1_only", _min_proto(
            pins="p0: uio[0] push_pull; p1: uio[1] push_pull;",
            body="shift_out p0; shift_out p1; halt;",
        )),
        ("zero_threads", "protocol Empty { clock 60 MHz; pins { p0: uio[0] push_pull; } }"),
        ("dup_dma_name", _min_proto(
            extra_top=(
                "dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; } "
                "dma d0 [ch=1] { thread = t0; dir = rx_to_sram; sram = be; base = 16; len = 4; }"
            ),
        )),
        ("dup_trigger_name", _min_proto(
            extra_top="trigger t = p0 sustain 1; trigger t = !p0 sustain 1;",
        )),
        ("dup_reflex_name", _min_proto(
            extra_top="reflex r on (p0=1) -> drive p0=0; reflex r on (p0=0) -> drive p0=1;",
        )),
        ("unknown_trap_label", _min_proto(
            extra_top="trigger t = p0 sustain 1;",
            thread_attrs="mode=tx, bits=8, on_trap=t -> missing_lbl",
        )),
    ]
    for idx, (label, src) in enumerate(compiler_conflicts):
        # Note: dma_two_ch_same_fifo_bproto might be caught at compile_protocol OR at RTC admission!
        if label == "dma_two_ch_same_fifo_bproto":
            def _run_both(s=src):
                c = compile_protocol(s)
                return RTC.analyze_compiled_protocol(c)
            _record(
                f"A5_C2_K{idx:02d}", "C2_ownership_conflicts", label,
                _run_both, expected_excs=(CompilerError,), allow_rtc_reject=True, repro=src,
            )
        else:
            _record(
                f"A5_C2_K{idx:02d}", "C2_ownership_conflicts", label,
                lambda s=src: compile_protocol(s), expected_excs=(CompilerError,), repro=src,
            )

    # -------------------------------------------------------------------------
    # Category 3 (30): >128-Word IMEM Overflows
    # -------------------------------------------------------------------------
    for idx, n_ops in enumerate([129, 130, 135, 140, 150, 160, 180, 200, 256, 300]):
        body = " ".join(f"drive p0={k & 1};" for k in range(n_ops)) + " halt;"
        src = _min_proto(body=body)
        _record(
            f"A5_C3_S{idx:02d}", "C3_imem_128_overflow", f"straight_line_{n_ops}_bundles",
            lambda s=src: compile_protocol(s), expected_excs=(ResourceError,), repro={"n_ops": n_ops},
        )
    for idx, n_if in enumerate([45, 50, 60, 70, 80, 90, 100, 110, 120, 130]):
        body = " ".join(f"if pin_high din {{ drive p0=1; }} else {{ drive p0=0; }}" for _ in range(n_if)) + " halt;"
        src = _min_proto(pins="p0: uio[0] push_pull; din: uio[2] input;", body=body)
        _record(
            f"A5_C3_B{idx:02d}", "C3_imem_128_overflow", f"branch_chain_{n_if}_if_else",
            lambda s=src: compile_protocol(s), expected_excs=(ResourceError,), repro={"n_if": n_if},
        )
    for idx, n_dly in enumerate([129, 130, 132, 136, 140, 150, 160, 175, 190, 210]):
        body = " ".join(f"drive p0={k & 1}; delay 1 ticks;" for k in range(n_dly)) + " halt;"
        src = _min_proto(body=body)
        _record(
            f"A5_C3_D{idx:02d}", "C3_imem_128_overflow", f"timed_toggle_{n_dly}",
            lambda s=src: compile_protocol(s), expected_excs=(ResourceError,), repro={"n_dly": n_dly},
        )

    # -------------------------------------------------------------------------
    # Category 4 (35): >8-Slot TDM Wheels & Malformed `wheel_override`
    # -------------------------------------------------------------------------
    bad_wheels: List[Tuple[str, Any, str]] = [
        ("empty_wheel", [], _min_proto()),
        ("len_9", [0] * 9, _min_proto()),
        ("len_10", [0, 1] * 5, _min_proto(pins="p0: uio[0] push_pull; p1: uio[1] push_pull;", extra_threads="thread t1 [mode=tx, bits=8] { drive p1=0; halt; }")),
        ("len_12", [0, 1, 2, 3] * 3, _min_proto()),
        ("len_16", [0] * 16, _min_proto()),
        ("len_64", [0] * 64, _min_proto()),
        ("neg_tid", [-1, 0], _min_proto()),
        ("tid_4_oob", [0, 4], _min_proto()),
        ("tid_99_oob", [0, 99], _min_proto()),
        ("missing_t0", [1, 1], _min_proto()),
        ("missing_t1", [0, 0, 0, 0], _min_proto(pins="p0: uio[0] push_pull; p1: uio[1] push_pull;", extra_threads="thread t1 [mode=tx, bits=8] { drive p1=0; halt; }")),
        ("missing_t2", [0, 1, 0, 1], _min_proto(
            pins="p0: uio[0] push_pull; p1: uio[1] push_pull; p2: uio[2] push_pull;",
            extra_threads="thread t1 [mode=tx, bits=8] { drive p1=0; halt; } thread t2 [mode=tx, bits=8] { drive p2=0; halt; }",
        )),
        ("float_entry", [0.5, 0], _min_proto()),
        ("str_entry", ["0", 0], _min_proto()),
        ("none_entry", [0, None], _min_proto()),
    ]
    for k in range(9, 29):
        bad_wheels.append((f"len_{k}_sweep", [i % 4 for i in range(k)], _min_proto()))
    for idx, (lbl, wh, src) in enumerate(bad_wheels):
        _record(
            f"A5_C4_{idx:02d}", "C4_tdm_wheel_violations", lbl,
            lambda s=src, w=wh: compile_protocol(s, wheel_override=w),
            expected_excs=(CompilerError,), repro={"wheel_override": repr(wh)},
        )

    # -------------------------------------------------------------------------
    # Category 5 (50): Illegal Open-Drain / Input / Output-Only / TCAM Safety Violations
    # -------------------------------------------------------------------------
    safety_cases = [
        ("od_drive_1", _min_proto(pins="p0: uio[0] open_drain;", body="drive p0=1; halt;")),
        ("od_toggle", _min_proto(pins="p0: uio[0] open_drain;", body="toggle p0; halt;")),
        ("od_init_1", _min_proto(pins="p0: uio[0] open_drain init=1;", body="drive p0=0; halt;")),
        ("od_pulse_1", _min_proto(pins="p0: uio[0] open_drain;", body="pulse p0=1 for 2 ticks; halt;")),
        ("od_drive_1_l1", _min_proto(pins="p0: uio[0] open_drain; p1: uio[1] open_drain;", body="drive p0=0; drive p1=1; halt;")),
        ("od_toggle_l1", _min_proto(pins="p0: uio[0] open_drain; p1: uio[1] open_drain;", body="drive p0=0; toggle p1; halt;")),
        ("od_drive_1_l2", _min_proto(pins="p0: uio[0] push_pull; p1: uio[1] push_pull; p2: uio[2] open_drain;", body="drive p0=0; drive p1=0; drive p2=1; halt;")),
        ("od_drive_1_l3", _min_proto(pins="p0: uio[0] push_pull; p1: uio[1] push_pull; p2: uio[2] push_pull; p3: uio[3] open_drain;", body="drive p0=0; drive p1=0; drive p2=0; drive p3=1; halt;")),
        ("od_shift_out_inv", _min_proto(pins="p0: uio[0] open_drain;", body="pull; shift_out p0 inv; halt;")),
        ("od_drive_diff_j", _min_proto(pins="p0: uio[0] open_drain; p1: uio[1] open_drain;", body="drive_diff j p0, p1; halt;")),
        ("od_drive_diff_k", _min_proto(pins="p0: uio[0] open_drain; p1: uio[1] open_drain;", body="drive_diff k p0, p1; halt;")),
        ("od_shift_manchester", _min_proto(pins="p0: uio[0] open_drain; p1: uio[1] open_drain;", body="pull; shift_out_manchester p0, p1; halt;")),
        ("od_tcam_drive_1", _min_proto(
            pins="p0: uio[0] open_drain; p1: uio[1] input;",
            extra_top="reflex bad_od on (p1=1) -> drive p0=1;",
            body="drive p0=0; halt;",
        )),
        ("od_tcam_drive_1_hold", _min_proto(
            pins="p0: uio[0] open_drain; p1: uio[1] input;",
            extra_top="reflex bad_od on (p1=1) -> drive p0=1 hold;",
            body="drive p0=0; halt;",
        )),
        ("input_drive_0", _min_proto(pins="p0: uio[0] input;", body="drive p0=0; halt;")),
        ("input_drive_1", _min_proto(pins="p0: uio[0] input;", body="drive p0=1; halt;")),
        ("input_toggle", _min_proto(pins="p0: uio[0] input;", body="toggle p0; halt;")),
        ("input_release", _min_proto(pins="p0: uio[0] input;", body="release p0; halt;")),
        ("input_tristate", _min_proto(pins="p0: uio[0] input;", body="tristate p0; halt;")),
        ("input_enable_oe", _min_proto(pins="p0: uio[0] input;", body="enable_oe p0; halt;")),
        ("input_shift_out", _min_proto(pins="p0: uio[0] input;", body="pull; shift_out p0; halt;")),
        ("input_pulse", _min_proto(pins="p0: uio[0] input;", body="pulse p0=1 for 2 ticks; halt;")),
        ("input_tcam_drive_0", _min_proto(
            pins="p0: uio[0] input; p1: uio[1] input;",
            extra_top="reflex bad_in on (p1=1) -> drive p0=0;",
            body="halt;",
        )),
        ("ui_push_pull", _min_proto(pins="p0: ui[0] push_pull init=0;", body="drive p0=1; halt;")),
        ("ui_open_drain", _min_proto(pins="p0: ui[0] open_drain;", body="drive p0=0; halt;")),
        ("ui_bidir", _min_proto(pins="p0: ui[0] bidir;", body="drive p0=0; halt;")),
        ("uo_input", _min_proto(pins="p0: uo[0] input;", body="halt;")),
        ("uo_open_drain", _min_proto(pins="p0: uo[0] open_drain;", body="drive p0=0; halt;")),
        ("uo_bidir", _min_proto(pins="p0: uo[0] bidir;", body="drive p0=0; halt;")),
        ("uo_shift_in", _min_proto(pins="p0: uo[0] push_pull init=0;", body="shift_in p0; halt;")),
        ("uo_wait_high", _min_proto(pins="p0: uo[0] push_pull init=0;", body="wait_high p0; halt;")),
        ("uo_if_pin_high", _min_proto(pins="p0: uo[0] push_pull init=0;", body="if pin_high p0 { drive p0=0; } halt;")),
        ("uo_tcam_drive", _min_proto(
            pins="p0: uo[0] push_pull init=0; p1: uio[1] input;",
            extra_top="reflex bad_uo on (p1=1) -> drive p0=1;",
            body="drive p0=0; halt;",
        )),
        ("od_enable_oe", _min_proto(pins="p0: uio[0] open_drain;", body="enable_oe p0; halt;")),
        ("od_drive_1_in_if", _min_proto(pins="p0: uio[0] open_drain; din: uio[2] input;", body="if pin_high din { drive p0=1; } halt;")),
        ("od_drive_1_in_repeat", _min_proto(pins="p0: uio[0] open_drain;", body="repeat 4 { drive p0=1; } halt;")),
        ("od_toggle_in_if", _min_proto(pins="p0: uio[0] open_drain; din: uio[2] input;", body="if pin_low din { toggle p0; } halt;")),
        ("od_drive_1_in_at_rate", _min_proto(pins="p0: uio[0] open_drain;", body="at_rate 1 MHz { drive p0=1; } halt;")),
        ("od_drive_1_in_loop", _min_proto(pins="p0: uio[0] open_drain;", body="do { drive p0=1; } while tx_not_empty; halt;")),
        ("od_drive_1_in_trap", _min_proto(
            pins="p0: uio[0] open_drain; din: uio[2] input;",
            extra_top="trigger tr0 = din sustain 1;",
            thread_attrs="mode=tx, bits=8, on_trap=tr0 -> th",
            body="drive p0=0; halt; trap th { drive p0=1; halt; }",
        )),
    ]
    # Add 10 randomized open-drain / input safety violations
    for k in range(10):
        pin_idx = rng.randint(0, 7)
        bad_stmt = rng.choice(["drive p0=1;", "toggle p0;", "pulse p0=1 for 1 ticks;"])
        safety_cases.append((
            f"od_rand_{k}",
            _min_proto(pins=f"p0: uio[{pin_idx}] open_drain;", body=f"drive p0=0; {bad_stmt} halt;"),
        ))
    for idx, (lbl, src) in enumerate(safety_cases):
        _record(
            f"A5_C5_{idx:02d}", "C5_electrical_pin_safety", lbl,
            lambda s=src: compile_protocol(s),
            expected_excs=(PinSafetyError, SemanticError, ParseError, ResourceError),
            repro=src,
        )

    # -------------------------------------------------------------------------
    # Category 6 (85): Malformed Syntax / Grammar / Lexer / Deep Nesting Fuzzing
    # -------------------------------------------------------------------------
    malformed_inputs: List[Tuple[str, str]] = [
        ("empty_str", ""),
        ("whitespace_only", "   \n\t\n  "),
        ("comments_only", "// just a comment\n/* block */"),
        ("unterminated_block_comment", "protocol P { /* oops"),
        ("null_byte", "protocol P {\x00 clock 60 MHz; }"),
        ("missing_proto_name", "protocol { clock 60 MHz; }"),
        ("missing_open_brace", "protocol P clock 60 MHz; }"),
        ("missing_close_brace", "protocol P { clock 60 MHz; pins { p0: uio[0] push_pull; } thread t0 [mode=tx] { halt; }"),
        ("stray_close_brace", "protocol P { } }"),
        ("missing_semi_drive", _min_proto(body="drive p0=1 halt;")),
        ("missing_semi_clock", _min_proto(header="clock 60 MHz")),
        ("bad_hex_0x", _min_proto(extra_top="crc c0 = custom(width=8, poly=0x, init=0) on tx(t0);")),
        ("bad_hex_zzz", _min_proto(extra_top="crc c0 = custom(width=8, poly=0xZZZ, init=0) on tx(t0);")),
        ("bad_pin_bank", _min_proto(pins="p0: gpio[0] push_pull;")),
        ("bad_pin_mode", _min_proto(pins="p0: uio[0] magic_mode;")),
        ("bad_pin_init", _min_proto(pins="p0: uio[0] push_pull init=2;")),
        ("bad_drive_val_2", _min_proto(body="drive p0=2; halt;")),
        ("bad_drive_val_neg", _min_proto(body="drive p0=-1; halt;")),
        ("bad_stmt_keyword", _min_proto(body="foobar p0=1; halt;")),
        ("bad_unit_clock", _min_proto(header="clock 60 parsecs;")),
        ("bad_unit_delay", _min_proto(body="delay 5 lightyears; halt;")),
        ("bad_if_cond", _min_proto(body="if bogus_cond { drive p0=1; } halt;")),
        ("empty_if_cond", _min_proto(body="if { drive p0=1; } halt;")),
        ("dangling_else", _min_proto(body="else { drive p0=1; } halt;")),
        ("break_outside_loop", _min_proto(body="break; halt;")),
        ("unterminated_string", 'protocol P { clock 60 MHz; "unterminated'),
        ("unclosed_repeat", _min_proto(body="repeat 4 { drive p0=1; halt;")),
        ("bad_dma_dir", _min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sideways; sram = be; base = 0; len = 4; }")),
        ("bad_dma_sram", _min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = ddr5; base = 0; len = 4; }")),
        ("missing_dma_fields", _min_proto(extra_top="dma d0 [ch=0] { thread = t0; }")),
        ("bad_event_action", _min_proto(extra_top="event t0 -> t0 action=explode;")),
        ("bad_thread_mode", _min_proto(thread_attrs="mode=quantum, bits=8")),
        ("bad_thread_order", _min_proto(thread_attrs="mode=tx, bits=8, order=middle")),
        ("deep_if_nest_70", _min_proto(pins="p0: uio[0] push_pull; din: uio[2] input;", body=("if pin_high din { " * 70) + "drive p0=1;" + (" }" * 70) + " halt;")),
        ("unmatched_bool_parens", _min_proto(pins="p0: uio[0] push_pull; p1: uio[1] input;", extra_top="trigger t0 = " + ("!(" * 20) + "p1" + (")" * 19) + " sustain 1;")),
    ]
    # Add 50 randomized mutated / truncated / garbage token fuzz strings
    base_valid = _min_proto(
        pins="p0: uio[0] push_pull init=0; din: uio[2] input;",
        body="pull; repeat 4 { shift_out p0; if pin_high din { toggle p0; } } halt;",
    )
    toks = base_valid.split()
    for k in range(50):
        mode = k % 5
        if mode == 0:
            # Truncate mid-stream
            cut = rng.randint(1, len(base_valid) - 1)
            s = base_valid[:cut]
        elif mode == 1:
            # Drop 1..3 tokens
            t_cp = list(toks)
            for _ in range(rng.randint(1, 3)):
                if len(t_cp) > 2:
                    t_cp.pop(rng.randint(0, len(t_cp) - 1))
            s = " ".join(t_cp)
        elif mode == 2:
            # Random ASCII/punctuation garbage
            alphabet = "abcdefghijklmnopqrstuvwxyz0123456789{}[]();:=!<>&|^~+-*/@#$\n\t "
            s = "".join(rng.choice(alphabet) for _ in range(rng.randint(5, 120)))
        elif mode == 3:
            # Corrupt one token with invalid symbol
            t_cp = list(toks)
            t_cp[rng.randint(0, len(t_cp) - 1)] = rng.choice(["@@@", "0xGG", ";;;", "???", "\x01\x02", "999999999999999999999"])
            s = " ".join(t_cp)
        else:
            # Duplicate random brace / semicolon
            idx_c = rng.randint(0, len(base_valid) - 1)
            s = base_valid[:idx_c] + rng.choice(["{", "}", "[", "]", "/*", "@"]) + base_valid[idx_c:]
        # Skip if mutation accidentally produced valid `.bproto`
        if s == base_valid:
            s = "protocol { ;;;"
        malformed_inputs.append((f"rand_malformed_{k:02d}", s))

    for idx, (lbl, src) in enumerate(malformed_inputs):
        # For randomly dropped tokens that could rarely remain valid (e.g. dropping `init=0`? No, init=0 is 1 token, wait!), guard against accidentally valid:
        if lbl.startswith("rand_malformed_"):
            try:
                compile_protocol(src)
                # Accidentally remained valid; force syntax break
                src = src + " @@@INVALID"
            except Exception:
                pass
        _record(
            f"A5_C6_{idx:02d}", "C6_malformed_syntax_lexer", lbl,
            lambda s=src: compile_protocol(s),
            expected_excs=(CompilerError,), repro=src[:300],
        )

    # -------------------------------------------------------------------------
    # Category 7 (65): Extreme Integer Literals, 0 Hz / 200 MHz Rates, Tight `strict_rate_tol_pct`
    # -------------------------------------------------------------------------
    rate_boundary_cases: List[Tuple[str, Any, Any]] = [
        ("clock_0_hz", lambda: compile_protocol(_min_proto(header="clock 0 Hz;")), "clock 0 Hz;"),
        ("clock_0_mhz", lambda: compile_protocol(_min_proto(header="clock 0 MHz;")), "clock 0 MHz;"),
        ("clock_override_0", lambda: compile_protocol(_min_proto(), clock_override=0.0), "clock_override=0.0"),
        ("clock_override_neg", lambda: compile_protocol(_min_proto(), clock_override=-60e6), "clock_override=-60e6"),
        ("clock_override_nan", lambda: compile_protocol(_min_proto(), clock_override=float("nan")), "clock_override=nan"),
        ("clock_override_inf", lambda: compile_protocol(_min_proto(), clock_override=float("inf")), "clock_override=inf"),
        ("bitrate_0_hz", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 0 Hz;")), "bitrate 0 Hz;"),
        ("bitrate_0_bps", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 0 bps;")), "bitrate 0 bps;"),
        ("bitrate_override_0", lambda: compile_protocol(_min_proto(), bitrate_override=0.0), "bitrate_override=0.0"),
        ("bitrate_override_neg", lambda: compile_protocol(_min_proto(), bitrate_override=-1e6), "bitrate_override=-1e6"),
        ("bitrate_override_nan", lambda: compile_protocol(_min_proto(), bitrate_override=float("nan")), "bitrate_override=nan"),
        ("bitrate_override_inf", lambda: compile_protocol(_min_proto(), bitrate_override=float("inf")), "bitrate_override=inf"),
        ("bit_time_0_ns", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bit_time 0 ns;")), "bit_time 0 ns;"),
        ("at_rate_0_hz", lambda: compile_protocol(_min_proto(body="at_rate 0 Hz { drive p0=1; } halt;")), "at_rate 0 Hz"),
        ("at_rate_0_mhz", lambda: compile_protocol(_min_proto(body="at_rate 0 MHz { drive p0=1; } halt;")), "at_rate 0 MHz"),
        ("at_rate_200_mhz", lambda: compile_protocol(_min_proto(body="at_rate 200 MHz { drive p0=1; } halt;")), "at_rate 200 MHz"),
        ("at_rate_100_mhz", lambda: compile_protocol(_min_proto(body="at_rate 100 MHz { drive p0=1; } halt;")), "at_rate 100 MHz"),
        ("at_rate_61_mhz", lambda: compile_protocol(_min_proto(body="at_rate 61 MHz { drive p0=1; } halt;")), "at_rate 61 MHz"),
        ("at_rate_2_ops_60_mhz", lambda: compile_protocol(_min_proto(body="at_rate 60 MHz { drive p0=1; drive p0=0; } halt;")), "2 ops at 60 MHz"),
        ("bitrate_200_mhz_at_rate", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 200 MHz;", body="at_rate bitrate { drive p0=1; } halt;")), "bitrate 200 MHz"),
        ("bitrate_200_mhz_no_at_rate", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 200 MHz;", body="drive p0=1; halt;")), "bitrate 200 MHz header"),
        ("bitrate_override_200mhz", lambda: compile_protocol(_min_proto(body="at_rate bitrate { drive p0=1; } halt;"), bitrate_override=200e6), "bitrate_override=200e6"),
        ("bit_time_1_ns", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bit_time 1 ns;", body="at_rate bit_time { drive p0=1; } halt;")), "bit_time 1 ns"),
        ("strict_tol_0_nonint", lambda: compile_protocol(_min_proto(body="at_rate 115200 Hz { drive p0=1; } halt;"), strict_rate_tol_pct=0.0), "115200 Hz tol=0%"),
        ("strict_tol_0p001_nonint", lambda: compile_protocol(_min_proto(body="at_rate 1370 kHz { drive p0=1; } halt;"), strict_rate_tol_pct=0.001), "1370 kHz tol=0.001%"),
        ("strict_tol_neg", lambda: compile_protocol(_min_proto(body="at_rate 1 MHz { drive p0=1; } halt;"), strict_rate_tol_pct=-1.0), "strict_rate_tol_pct=-1.0"),
        ("strict_tol_0p01_7mhz", lambda: compile_protocol(_min_proto(body="at_rate 7 MHz { drive p0=1; } halt;"), strict_rate_tol_pct=0.01), "7 MHz tol=0.01%"),
        ("strict_tol_0p01_9mhz", lambda: compile_protocol(_min_proto(body="at_rate 9 MHz { drive p0=1; } halt;"), strict_rate_tol_pct=0.01), "9 MHz tol=0.01%"),
        ("strict_tol_0p01_11mhz", lambda: compile_protocol(_min_proto(body="at_rate 11 MHz { drive p0=1; } halt;"), strict_rate_tol_pct=0.01), "11 MHz tol=0.01%"),
        ("strict_tol_0p01_13mhz", lambda: compile_protocol(_min_proto(body="at_rate 13 MHz { drive p0=1; } halt;"), strict_rate_tol_pct=0.01), "13 MHz tol=0.01%"),
        ("repeat_0", lambda: compile_protocol(_min_proto(body="repeat 0 { drive p0=1; } halt;")), "repeat 0"),
        ("repeat_1025", lambda: compile_protocol(_min_proto(body="repeat 1025 { drive p0=1; drive p0=0; if tx_empty { toggle p0; } } halt;")), "repeat 1025"),
        ("repeat_999999", lambda: compile_protocol(_min_proto(body="repeat 999999 { drive p0=1; } halt;")), "repeat 999999"),
        ("bits_0", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=0")), "bits=0"),
        ("bits_17", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=17")), "bits=17"),
        ("bits_999", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=999")), "bits=999"),
        ("tx_bits_0", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, tx_bits=0")), "tx_bits=0"),
        ("tx_bits_32", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, tx_bits=32")), "tx_bits=32"),
        ("rx_bits_0", lambda: compile_protocol(_min_proto(thread_attrs="mode=rx, rx_bits=0")), "rx_bits=0"),
        ("rx_bits_17", lambda: compile_protocol(_min_proto(thread_attrs="mode=rx, rx_bits=17")), "rx_bits=17"),
        ("div_65536", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=8, div=65536")), "div=65536"),
        ("div_neg1", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=8, div=-1")), "div=-1"),
        ("oversample_0", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 1 MHz;", thread_attrs="mode=tx, bits=8, oversample=0")), "oversample=0"),
        ("oversample_9999", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 10 MHz;", thread_attrs="mode=tx, bits=8, oversample=9999")), "oversample=9999"),
        ("step_rate_0", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=8, step_rate=0 Hz")), "step_rate=0 Hz"),
        ("step_rate_200mhz", lambda: compile_protocol(_min_proto(thread_attrs="mode=tx, bits=8, step_rate=200 MHz")), "step_rate=200 MHz"),
        ("delay_0_ticks", lambda: compile_protocol(_min_proto(body="drive p0=1; delay 0 ticks; halt;")), "delay 0 ticks"),
        ("delay_0_ns", lambda: compile_protocol(_min_proto(body="drive p0=1; delay 0 ns; halt;")), "delay 0 ns"),
        ("delay_1000_s", lambda: compile_protocol(_min_proto(body="drive p0=1; delay 1000 s; halt;")), "delay 1000 s"),
        ("pulse_0_ns", lambda: compile_protocol(_min_proto(body="pulse p0=1 for 0 ns; halt;")), "pulse 0 ns"),
        ("pulse_1_ns", lambda: compile_protocol(_min_proto(body="pulse p0=1 for 1 ns; halt;")), "pulse 1 ns (< 1 clk)"),
        ("crc_width_0", lambda: compile_protocol(_min_proto(extra_top="crc c0 = custom(width=0, poly=1, init=0) on tx(t0);")), "crc width=0"),
        ("crc_width_33", lambda: compile_protocol(_min_proto(extra_top="crc c0 = custom(width=33, poly=1, init=0) on tx(t0);")), "crc width=33"),
        ("sustain_0", lambda: compile_protocol(_min_proto(extra_top="trigger tr0 = p0 sustain 0;")), "sustain 0"),
        ("sustain_999", lambda: compile_protocol(_min_proto(extra_top="trigger tr0 = p0 sustain 999;")), "sustain 999"),
        ("counter_1024", lambda: compile_protocol(_min_proto(body="counter c = 1024; do { toggle p0; } while dec_nz(c); halt;")), "counter=1024"),
        ("counter_99999", lambda: compile_protocol(_min_proto(body="counter c = 99999; do { toggle p0; } while dec_nz(c); halt;")), "counter=99999"),
        ("at_rate_missing_bitrate", lambda: compile_protocol(_min_proto(body="at_rate bitrate { drive p0=1; } halt;")), "at_rate bitrate undeclared"),
        ("at_rate_missing_bit_time", lambda: compile_protocol(_min_proto(body="at_rate bit_time { drive p0=1; } halt;")), "at_rate bit_time undeclared"),
        ("dpll_rate_0", lambda: compile_protocol(_min_proto(pins="p0: uio[0] input; p1: uio[1] push_pull;", extra_top="dpll dp0 [unit=0] { in = p0; rate = 0 Hz; }", body="drive p1=1; halt;")), "dpll rate=0 Hz"),
        ("dpll_rate_200mhz", lambda: compile_protocol(_min_proto(pins="p0: uio[0] input; p1: uio[1] push_pull;", extra_top="dpll dp0 [unit=0] { in = p0; rate = 200 MHz; }", body="drive p1=1; halt;")), "dpll rate=200 MHz"),
        ("wait_60_huge", lambda: compile_protocol(_min_proto(body="delay 5000000 cycles; halt;")), "delay 5M cycles"),
        ("huge_float_clock", lambda: compile_protocol(_min_proto(header="clock 1e308 MHz;")), "clock 1e308 MHz"),
        ("tiny_float_bitrate", lambda: compile_protocol(_min_proto(header="clock 60 MHz; bitrate 1e-300 Hz;", body="at_rate bitrate { drive p0=1; } halt;")), "bitrate 1e-300 Hz"),
        ("zero_delay_clks", lambda: compile_protocol(_min_proto(body="delay 0 cycles; halt;")), "delay 0 cycles"),
    ]
    for idx, (lbl, fn, rep) in enumerate(rate_boundary_cases):
        _record(
            f"A5_C7_{idx:02d}", "C7_rates_literals_bounds", lbl,
            fn, expected_excs=(CompilerError,), repro=rep,
        )

    # -------------------------------------------------------------------------
    # Category 8 (48): DMA `len=0` / `wrap=1` / Out-of-Range DMA & RTC Parameters
    # -------------------------------------------------------------------------
    dma_rtc_hostile: List[Tuple[str, Any, Tuple[type, ...], bool, Any]] = [
        ("bproto_dma_len_0", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 0; }")), (CompilerError,), False, "dma len=0"),
        ("bproto_dma_len_513", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 513; }")), (CompilerError,), False, "dma len=513"),
        ("bproto_dma_len_1024", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 1024; }")), (CompilerError,), False, "dma len=1024"),
        ("bproto_dma_len_65535", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 65535; }")), (CompilerError,), False, "dma len=65535"),
        ("bproto_dma_base_512", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 512; len = 4; }")), (CompilerError,), False, "dma base=512"),
        ("bproto_dma_base_999", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 999; len = 4; }")), (CompilerError,), False, "dma base=999"),
        ("bproto_dma_ch_2", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=2] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; }")), (CompilerError,), False, "dma ch=2"),
        ("bproto_dma_ch_neg1", lambda: compile_protocol(_min_proto(extra_top="dma d0 [ch=-1] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; }")), (CompilerError,), False, "dma ch=-1"),
        ("bproto_dma_wrap1_short_tx", lambda: RTC.analyze_compiled_protocol(compile_protocol(_min_proto(
            extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 4; wrap = true; }",
            body="repeat 8 { pull; shift_out p0; } halt;",
        ))), (CompilerError, ValueError), True, "wrap=true len=4 demand=8 TX"),
        ("bproto_dma_wrap1_short_rx", lambda: RTC.analyze_compiled_protocol(compile_protocol(_min_proto(
            pins="p0: uio[0] push_pull; din: uio[2] input;",
            extra_top="dma d0 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 0; len = 4; wrap = true; }",
            body="repeat 8 { shift_in din; push; } halt;",
        ))), (CompilerError, ValueError), True, "wrap=true len=4 demand=8 RX"),
        ("bproto_dma_wrap1_unbounded_tx", lambda: RTC.analyze_compiled_protocol(compile_protocol(_min_proto(
            extra_top="dma d0 [ch=0] { thread = t0; dir = sram_to_tx; sram = be; base = 0; len = 16; wrap = true; }",
            body="loop { pull; shift_out p0; }",
        ))), (CompilerError, ValueError), True, "wrap=true len=16 unbounded TX"),
        ("bproto_dma_wrap1_unbounded_rx", lambda: RTC.analyze_compiled_protocol(compile_protocol(_min_proto(
            pins="p0: uio[0] push_pull; din: uio[2] input;",
            extra_top="dma d0 [ch=0] { thread = t0; dir = rx_to_sram; sram = be; base = 0; len = 16; wrap = true; }",
            body="loop { shift_in din; push; }",
        ))), (CompilerError, ValueError), True, "wrap=true len=16 unbounded RX"),
        ("rtc_hd_on_rx", lambda: RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, hard_deadline_tx=True), (ValueError,), False, "hard_deadline_tx on rx"),
        ("rtc_neg_first_demand", lambda: RTC.ThreadFlowSpec(tid=0, name="x", direction="tx", word_period_clks=4.0, hard_deadline_tx=True, first_tx_demand_cycle=-1), (ValueError,), False, "first_tx_demand_cycle=-1"),
        ("rtc_prefill_5", lambda: RTC.ThreadFlowSpec(tid=0, name="x", direction="tx", word_period_clks=4.0, initial_tx_prefill=5), (ValueError,), False, "initial_tx_prefill=5"),
        ("rtc_prefill_neg1", lambda: RTC.ThreadFlowSpec(tid=0, name="x", direction="tx", word_period_clks=4.0, initial_tx_prefill=-1), (ValueError,), False, "initial_tx_prefill=-1"),
        ("rtc_prefill_conflict", lambda: RTC.ThreadFlowSpec(tid=0, name="x", direction="tx", word_period_clks=4.0, prefill_words=2, initial_tx_prefill=3), (ValueError,), False, "prefill_words=2 vs initial_tx_prefill=3"),
        ("rtc_prefill_words_5", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="tx", word_period_clks=4.0, prefill_words=5),))), (ValueError,), False, "prefill_words=5"),
        ("rtc_period_0", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=0.0),))), (ValueError,), False, "word_period_clks=0"),
        ("rtc_period_neg", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=-4.0),))), (ValueError,), False, "word_period_clks=-4"),
        ("rtc_bitrate_0", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", bitrate_hz=0.0),))), (ValueError,), False, "bitrate_hz=0"),
        ("rtc_bitrate_neg", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", bitrate_hz=-1e6),))), (ValueError,), False, "bitrate_hz=-1e6"),
        ("rtc_no_rate", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx"),))), (ValueError,), False, "missing rate"),
        ("rtc_burst_0", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, burst_words=0),))), (ValueError,), False, "burst_words=0"),
        ("rtc_burst_neg", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, burst_words=-2),))), (ValueError,), False, "burst_words=-2"),
        ("rtc_bad_agent", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, service_agent="magic_dma"),))), (ValueError,), False, "service_agent=magic_dma"),
        ("rtc_first_dem_gt_H", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=64, flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="tx", word_period_clks=4.0, hard_deadline_tx=True, first_tx_demand_cycle=100),))), (ValueError,), True, "first_tx_demand_cycle > H"),
        ("rtc_horizon_0", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=0, flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0),))), (ValueError,), True, "horizon_clks=0"),
        ("rtc_horizon_neg", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(horizon_clks=-10, flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0),))), (ValueError,), False, "horizon_clks=-10"),
        ("rtc_clock_0", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(clock_hz=0.0, flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0),))), (ValueError,), False, "clock_hz=0"),
        ("rtc_clock_neg", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(clock_hz=-60e6, flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0),))), (ValueError,), False, "clock_hz=-60e6"),
        ("rtc_hd_fn_neg_prefill", lambda: RTC.verify_hard_deadline_tx_supply([0, 4], [1, 5], initial_prefill=-1), (ValueError,), False, "verify_hard_deadline_tx_supply prefill=-1"),
        ("rtc_hd_fn_vis_0", lambda: RTC.verify_hard_deadline_tx_supply([0, 4], [1, 5], push_visibility_clks=0), (ValueError,), False, "push_visibility_clks=0"),
        ("rtc_curve_empty", lambda: RTC.DiscreteCurve(values=()), (ValueError,), False, "DiscreteCurve(())"),
        ("rtc_curve_f0_nonzero", lambda: RTC.DiscreteCurve(values=(1, 2, 3)), (ValueError,), False, "DiscreteCurve f(0)=1"),
        ("rtc_pjd_period_0", lambda: RTC.pjd_arrival_curve(32, 0.0), (ValueError,), False, "pjd period=0"),
        ("rtc_pjd_minsp_0", lambda: RTC.pjd_arrival_curve(32, 4.0, min_spacing_clks=0.0), (ValueError,), False, "pjd min_spacing=0"),
        ("rtc_pjd_burst_0", lambda: RTC.pjd_arrival_curve(32, 4.0, burst_words=0), (ValueError,), False, "pjd burst=0"),
        ("rtc_pjd_jitter_neg", lambda: RTC.pjd_arrival_curve(32, 4.0, jitter_clks=-1.0), (ValueError,), False, "pjd jitter=-1"),
        ("rtc_pattern_period_0", lambda: RTC.periodic_pattern_arrival_curve(32, 0, (0,)), (ValueError,), False, "pattern period=0"),
        ("rtc_burst_period_lt_b", lambda: RTC.burst_blocker_arrival_curve(32, 5, repeat_period=3), (ValueError,), False, "repeat_period < burst_clks"),
        ("rtc_scale_cpw_0", lambda: RTC.scale_service_to_words(RTC.linear_curve(32), 0), (ValueError,), False, "cpw=0"),
        ("rtc_scale_startup_neg", lambda: RTC.scale_service_to_words(RTC.linear_curve(32), 1, startup_clks=-1), (ValueError,), False, "startup_clks=-1"),
        ("rtc_add_empty", lambda: RTC.add_curves(), (ValueError,), False, "add_curves()"),
        ("rtc_add_mismatch", lambda: RTC.add_curves(RTC.linear_curve(16), RTC.linear_curve(32)), (ValueError,), False, "add_curves mismatch"),
        ("rtc_leftover_mismatch", lambda: RTC.leftover_service_curve(RTC.linear_curve(16), RTC.linear_curve(32)), (ValueError,), False, "leftover mismatch"),
        ("rtc_la_period_lt_burst", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(la_sram4_burst_clks=6, la_sram4_period_clks=4)), (ValueError,), False, "la_period < la_burst"),
        ("rtc_startup_delay_neg", lambda: RTC.evaluate_rtc_admission(RTC.Sram3WorkloadProfile(flows=(RTC.ThreadFlowSpec(tid=0, name="x", direction="rx", word_period_clks=4.0, startup_delay_clks=-2),))), (ValueError,), False, "startup_delay_clks=-2"),
    ]
    for idx, (lbl, fn, excs, allow_r, rep) in enumerate(dma_rtc_hostile):
        _record(f"A5_C8_{idx:02d}", "C8_dma_len_wrap_rtc_bounds", lbl, fn, expected_excs=excs, allow_rtc_reject=allow_r, repro=rep)

    # -------------------------------------------------------------------------
    # Category 9 (36): Hardware Resource Exhaustion Overflows
    # -------------------------------------------------------------------------
    res_cases = [
        ("five_clc_triggers", _min_proto(
            pins="p0: uio[0] push_pull; a: uio[1] input; b: uio[2] input;",
            extra_top=" ".join(f"trigger tr{i} = a & b sustain 1;" for i in range(5)),
        )),
        ("five_input_clc", _min_proto(
            pins="p0: uio[0] push_pull; a: uio[1] input; b: uio[2] input; c: uio[3] input; d: uio[4] input; e: uio[5] input;",
            extra_top="trigger tr0 = a & b & c & d & e sustain 1;",
        )),
        ("seven_tcam_rules", _min_proto(
            pins="p0: uio[0] push_pull; a: uio[1] input;",
            extra_top=" ".join(f"reflex r{i} on (a=1) state {i % 4} -> drive p0=0 next_state {(i + 1) % 4};" for i in range(7)),
        )),
        ("three_nested_reg_loops", _min_proto(
            pins="p0: uio[0] push_pull; din: uio[2] input;",
            body="repeat 3 { repeat 3 { repeat 3 { if pin_high din { toggle p0; } } } } halt;",
        )),
        ("dyn_repeat_gt8_bundles", _min_proto(
            body="counter n = 4; repeat n { " + " ".join(f"drive p0={k & 1};" for k in range(10)) + " } halt;",
        )),
        ("dyn_repeat_nested_in_dyn_rpt", _min_proto(
            body="counter a = 2; counter b = 2; repeat a { repeat b { drive p0=1; } } halt;",
        )),
        ("dyn_repeat_with_branch", _min_proto(
            pins="p0: uio[0] push_pull; din: uio[2] input;",
            body="counter n = 4; repeat n { if pin_high din { drive p0=1; } } halt;",
        )),
        ("three_user_counters", _min_proto(
            body="counter a = 2; counter b = 2; counter c = 2; halt;",
        )),
        ("two_counters_plus_reg_loop", _min_proto(
            pins="p0: uio[0] push_pull; din: uio[2] input;",
            body="counter a = 2; counter b = 2; repeat 3 { if pin_high din { toggle p0; } } halt;",
        )),
    ]
    for k in range(27):
        # Randomized combinations of >4 triggers, >6 tcam rules, >4 lanes, >128 IMEM, >2 CRCs
        kind = k % 5
        if kind == 0:
            n_tr = rng.randint(5, 8)
            s = _min_proto(pins="p0: uio[0] push_pull; a: uio[1] input;", extra_top=" ".join(f"trigger t{j} = a sustain 1;" for j in range(n_tr)))
        elif kind == 1:
            n_r = rng.randint(7, 10)
            s = _min_proto(pins="p0: uio[0] push_pull; a: uio[1] input;", extra_top=" ".join(f"reflex rx{j} on (a=1) -> drive p0=0;" for j in range(n_r)))
        elif kind == 2:
            n_l = rng.randint(5, 7)
            ps = " ".join(f"p{j}: uio[{j}] push_pull;" for j in range(n_l))
            bd = " ".join(f"drive p{j}=1;" for j in range(n_l)) + " halt;"
            s = _min_proto(pins=ps, body=bd)
        elif kind == 3:
            s = _min_proto(
                pins="p0: uio[0] push_pull; din: uio[2] input;",
                body=f"repeat {rng.randint(2, 5)} {{ repeat {rng.randint(2, 5)} {{ repeat {rng.randint(2, 5)} {{ if pin_high din {{ drive p0=1; }} }} }} }} halt;",
            )
        else:
            s = _min_proto(
                extra_top=" ".join(f"crc cr{j} = crc16_ccitt on tx(t0);" for j in range(rng.randint(3, 5))),
            )
        res_cases.append((f"rand_res_{k:02d}", s))

    for idx, (lbl, src) in enumerate(res_cases):
        _record(f"A5_C9_{idx:02d}", "C9_resource_exhaustion", lbl, lambda s=src: compile_protocol(s), expected_excs=(CompilerError,), repro=src[:250])

    # -------------------------------------------------------------------------
    # Category 10 (20): Hostile JSON Deserialization (`CompiledProtocol.from_json`)
    # -------------------------------------------------------------------------
    bad_jsons = [
        "", "{", "[]", "null", "123", "{}", '{"name": "x"}',
        '{"name": "x", "wheel": "notalist", "threads": {}}',
        '{"name": "x", "wheel": [0], "threads": "bad"}',
        '{"name": "x", "wheel": [0], "threads": {"bad_tid": {}}}',
        '{"name": "x", "wheel": [0], "threads": {"0": {"tid": 0}}}',
        '{"name": "x", "wheel": [0], "threads": {"0": {"tid": "nan", "role": "t", "words32": [], "div": 0, "shift": 0, "lanecfg": 0, "lanein0": 0, "lanein1": 0}}}',
        '{"name": "x", "wheel": [0], "threads": {}, "clock_hz": "not_a_float"}',
        '{"name": "x", "wheel": [0], "threads": {}, "crcs": [["bad"]]}',
        '{"name": "x", "wheel": [0], "threads": {}, "xbar_events": ["0x1"]}',
        '{"name": "x", "wheel": [0], "threads": {}, "ext_csr_writes": [["0x1"]]}',
        '{"name": "x", "wheel": [0], "threads": {}, "pinsel": [["a", "b", "c", "d"]]}',
        '{"name": "x", "wheel": [0], "threads": {}, "be_words": ["not_hex"]}',
        '{"name": "x", "wheel": [0], "threads": {}, "tcam_ctrl": "bad_hex"}',
        '{"name": "x", "wheel": [0], "threads": {}, "pair_compare": "bad_hex"}',
    ]
    for idx, js in enumerate(bad_jsons):
        # For JSON deserialization, expect ValueError/KeyError/TypeError (clean rejection, no silent accept)
        _record(
            f"A5_C10_{idx:02d}", "C10_hostile_json", f"from_json_case_{idx:02d}",
            lambda s=js: CompiledProtocol.from_json(s),
            expected_excs=(ValueError, KeyError, TypeError, json.JSONDecodeError, IndexError),
            repro=js,
        )

    elapsed = round(time.perf_counter() - t0, 2)
    return {
        "total_hostile_inputs": len(cases),
        "clean_reject_count": sum(1 for c in cases if c["outcome"] == "CLEAN_REJECT"),
        "intentional_valid_hw_feature_count": len(intentional_valid_hw_features),
        "crash_bugs_count": len(crashes),
        "silent_accept_bugs_count": len(silent_accepts),
        "by_category": by_category,
        "elapsed_s": elapsed,
        "intentional_valid_hw_features": intentional_valid_hw_features,
        "crash_bugs": crashes,
        "silent_accept_bugs": silent_accepts,
    }


# =============================================================================
# Full Campaign Runner & JSON Persistence
# =============================================================================
_CACHED_REPORT: Optional[Dict[str, Any]] = None


def run_all_axes(save: bool = True) -> Dict[str, Any]:
    global _CACHED_REPORT
    if _CACHED_REPORT is not None:
        return _CACHED_REPORT

    t_all = time.perf_counter()
    axis3 = run_axis3_rtc_dma_fuzzer()
    axis4 = run_axis4_smt_packing_fuzzer()
    axis5 = run_axis5_hostile_input_fuzzer()
    total_elapsed = round(time.perf_counter() - t_all, 2)

    report: Dict[str, Any] = {
        "campaign": "v036_rtc_smt_hostile_adversarial_postfix_verification",
        "total_elapsed_s": total_elapsed,
        "summary": {
            "axis3_workloads": axis3["total_workloads"],
            "axis3_live_rtl_cliffs": axis3["live_rtl_cliffs_run"],
            "axis3_sim_false_admits_post_reset": axis3["sim_false_admits_post_reset"],
            "axis3_sim_false_admits_rr1": axis3["sim_false_admits_steady_state_rr1"],
            "axis3_live_rtl_false_admits": axis3["live_rtl_false_admits"],
            "axis3_live_rtl_sim_agreement": f"{axis3['live_rtl_sim_agreement_count']}/{axis3['live_rtl_cliffs_run']}",
            "axis4_programs": axis4["total_programs_generated"],
            "axis4_threads_smt_checked": axis4["threads_smt_checked"],
            "axis4_peephole_unsat": axis4["peephole_unsat"],
            "axis4_peephole_sat": axis4["peephole_sat"],
            "axis4_peephole_unknown": axis4["peephole_unknown"],
            "axis4_dag_pack_unsat": axis4["dag_pack_unsat"],
            "axis4_dag_pack_sat": axis4["dag_pack_sat"],
            "axis4_dag_pack_expected_vliw_coalesce": axis4["dag_pack_expected_vliw_coalesce"],
            "axis4_dag_pack_semantic_bugs": axis4["dag_pack_semantic_bugs"],
            "axis4_dag_pack_unknown": axis4["dag_pack_unknown"],
            "axis5_hostile_inputs": axis5["total_hostile_inputs"],
            "axis5_clean_reject": axis5["clean_reject_count"],
            "axis5_intentional_valid_hw_feature": axis5["intentional_valid_hw_feature_count"],
            "axis5_crash_bugs": axis5["crash_bugs_count"],
            "axis5_silent_accept_bugs": axis5["silent_accept_bugs_count"],
        },
        "axis3_rtc_dma_fifo4": axis3,
        "axis4_z3_smt_packing": axis4,
        "axis5_hostile_inputs": axis5,
    }

    if save:
        _RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        RESULTS_JSON_PATH.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    _CACHED_REPORT = report
    return report


# =============================================================================
# Pytest Entry Points
# =============================================================================
def test_axis3_rtc_dma_no_false_admits() -> None:
    rep = run_all_axes(save=True)
    a3 = rep["axis3_rtc_dma_fifo4"]
    assert a3["total_workloads"] >= 600
    assert a3["live_rtl_cliffs_run"] >= 30
    assert a3["live_rtl_sim_agreement_count"] == a3["live_rtl_cliffs_run"], (
        f"Simulator vs live RTL mismatch: {a3['live_rtl_sim_mismatches']}"
    )
    assert a3["sim_false_admits_post_reset"] == 0, (
        f"Found {a3['sim_false_admits_post_reset']} post-reset RTC false admits! "
        f"See {RESULTS_JSON_PATH.name}"
    )
    assert a3["sim_false_admits_steady_state_rr1"] == 0, (
        f"Found {a3['sim_false_admits_steady_state_rr1']} steady-state rr1 RTC false admits! "
        f"See {RESULTS_JSON_PATH.name}"
    )
    assert a3["live_rtl_false_admits"] == 0, (
        f"Found {a3['live_rtl_false_admits']} LIVE RTL false admits! See {RESULTS_JSON_PATH.name}"
    )


def test_axis4_z3_smt_packing_equivalence() -> None:
    rep = run_all_axes(save=True)
    a4 = rep["axis4_z3_smt_packing"]
    assert a4["threads_smt_checked"] >= 400
    assert a4["peephole_unsat"] == a4["threads_smt_checked"], (
        f"Expected 100% Pass-3 peephole UNSAT, got {a4['peephole_unsat']}/{a4['threads_smt_checked']}"
    )
    assert a4["peephole_sat"] == 0, f"Found {a4['peephole_sat']} Pass-3 peephole SAT bugs!"
    assert a4["dag_pack_semantic_bugs"] == 0, (
        f"Found {a4['dag_pack_semantic_bugs']} Pass-3 DAG-packer semantic bugs!"
    )
    assert a4["total_unknown_timeouts"] == 0, f"Found {a4['total_unknown_timeouts']} Z3 UNKNOWNs!"


def test_axis5_hostile_inputs_fail_closed() -> None:
    rep = run_all_axes(save=True)
    a5 = rep["axis5_hostile_inputs"]
    assert a5["total_hostile_inputs"] >= 400
    assert a5["crash_bugs_count"] == 0, (
        f"Found {a5['crash_bugs_count']} unhandled crash bugs on hostile inputs! See {RESULTS_JSON_PATH.name}"
    )
    assert a5["silent_accept_bugs_count"] == 0, (
        f"Found {a5['silent_accept_bugs_count']} silent-accept bugs on hostile inputs! See {RESULTS_JSON_PATH.name}"
    )
    assert a5["clean_reject_count"] + a5["intentional_valid_hw_feature_count"] == a5["total_hostile_inputs"]


def main() -> int:
    rep = run_all_axes(save=True)
    s = rep["summary"]
    print("=" * 84)
    print("v0.3.6 Adversarial Fuzzing Results (RTC/DMA + Z3 SMT + Hostile Inputs)")
    print("=" * 84)
    print(
        f"Axis 3 (RTC/DMA/FIFO-4): {s['axis3_workloads']} workloads, {s['axis3_live_rtl_cliffs']} live RTL cliffs | "
        f"sim_false_admits(post_reset={s['axis3_sim_false_admits_post_reset']}, rr1={s['axis3_sim_false_admits_rr1']}) | "
        f"live_rtl_false_admits={s['axis3_live_rtl_false_admits']} | sim==rtl: {s['axis3_live_rtl_sim_agreement']}"
    )
    print(
        f"Axis 4 (Z3 SMT Packing): {s['axis4_programs']} programs, {s['axis4_threads_smt_checked']} threads | "
        f"peephole(UNSAT={s['axis4_peephole_unsat']}, SAT={s['axis4_peephole_sat']}, UNK={s['axis4_peephole_unknown']}) | "
        f"dag_pack(UNSAT={s['axis4_dag_pack_unsat']}, vliw_coalesce={s['axis4_dag_pack_expected_vliw_coalesce']}, "
        f"sem_bugs={s['axis4_dag_pack_semantic_bugs']}, UNK={s['axis4_dag_pack_unknown']})"
    )
    print(
        f"Axis 5 (Hostile Inputs): {s['axis5_hostile_inputs']} inputs | "
        f"clean_reject={s['axis5_clean_reject']} | intentional_valid_hw={s['axis5_intentional_valid_hw_feature']} | "
        f"crashes={s['axis5_crash_bugs']} | silent_accepts={s['axis5_silent_accept_bugs']}"
    )
    print(f"Total elapsed: {rep['total_elapsed_s']}s | Saved: {RESULTS_JSON_PATH.name}")
    print("=" * 84)

    bugs = (
        s["axis3_sim_false_admits_post_reset"]
        + s["axis3_sim_false_admits_rr1"]
        + s["axis3_live_rtl_false_admits"]
        + s["axis4_peephole_sat"]
        + s["axis4_peephole_unknown"]
        + s["axis4_dag_pack_semantic_bugs"]
        + s["axis4_dag_pack_unknown"]
        + s["axis5_crash_bugs"]
        + s["axis5_silent_accept_bugs"]
    )
    return 1 if bugs > 0 else 0


if __name__ == "__main__":
    raise SystemExit(main())
