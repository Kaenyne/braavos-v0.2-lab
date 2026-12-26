"""BRAAVOS v0.2 Track 8E — Live RTL Differential Verification for Targeted Adversarial Fuzzer.

Compiles all 140 targeted adversarial `.bproto` programs (Families A/B/C/D) through
the 5-pass VLIW compiler, executes EVERY compiled binary live on
`tt_um_lucasew0_braavos_v02` + real behavioral IHP SRAM macros in `iverilog` + `cocotb`,
and validates 100% bit-exact agreement against the independent sequential AST
reference interpreter (`v02/compiler/ref_interp.py`):

  - Per-pin 3-valued observable waveform transition sequences (`'0'`, `'1'`, `'Z'`)
  - Open-drain `!(oe & out)` electrical safety and zero bus contention
  - RX FIFO words, thread halt/IRQ status, and hardware CRC0/CRC1 registers
  - Hybrid 3-thread / 4-thread concurrent execution alongside Pin-CLC LUT4 triggers,
    Wildcard TCAM reflex FSMs, and 1-cycle hardware traps
  - 44 adversarial infeasible/malformed negative cases -> structured CompilerError

Writes structured results (including minimal reproducers for any discovered compiler
bug) to `ADV_FUZZ_OUT_JSON` (default `v02/verif/fuzz_adversarial_results.json`).
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_VERIF_DIR = Path(__file__).resolve().parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
_CMUT_SB = os.environ.get("CMUT_SANDBOX", "").strip()
if _CMUT_SB:
    # Mutation sandbox MUST stay first on sys.path so mutated v02.compiler is loaded!
    for _p in (_CMUT_SB, str(Path(_CMUT_SB) / "v02" / "verif"), str(_SW_DIR), str(_SPEC_DIR)):
        if _p not in sys.path:
            sys.path.insert(0, _p)
else:
    for _p in (str(_VERIF_DIR), str(_REPO_ROOT), str(_SW_DIR), str(_SPEC_DIR)):
        if _p not in sys.path:
            sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
import v02.compiler as _v02_comp  # noqa: E402
if _CMUT_SB:
    assert os.path.realpath(_v02_comp.__file__).startswith(os.path.realpath(_CMUT_SB)), (
        f"Mutation sandbox escape in RTL runner: loaded {_v02_comp.__file__} instead of {_CMUT_SB}"
    )
from v02.compiler import CompiledProtocol, compile_protocol, parse_bproto  # noqa: E402
from v02.compiler.ref_interp import (  # noqa: E402
    ProtocolRefResult,
    eval_triggers_and_reflexes,
)
from fuzz_compiler_adversarial import (  # noqa: E402
    AdversarialFuzzCase,
    build_ref_result,
    generate_adversarial_valid_suite,
    get_discovered_compiler_bugs,
    run_adversarial_negative_suite,
)

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class FastV02Host:
    """Spec-compliant Host SPI Master (`SCK = clk/8`, half=4) for batched adversarial fuzzing."""

    def __init__(self, dut, half: int = 4):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def set_ui_proto_pins(self, static_ui: Dict[int, int]) -> None:
        self.ui &= 0xE0
        for idx, val in static_ui.items():
            if 0 <= idx <= 4 and (val & 1):
                self.ui |= 1 << idx
        self.dut.ui_in.value = self.ui

    def _set(self, bit: int, val: int) -> None:
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data: bytes) -> List[int]:
        clk = self.dut.clk
        out: List[int] = []
        self._set(CSN, 0)
        await ClockCycles(clk, self.half)
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (byte >> i) & 1)
                await ClockCycles(clk, self.half)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 1)
                await ClockCycles(clk, self.half)
                self._set(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, self.half)
        self._set(CSN, 1)
        await ClockCycles(clk, self.half)
        return out

    async def write(self, addr: int, words) -> None:
        await self.xfer(L.encode_write_frame(addr, words))

    async def read(self, addr: int, n: int = 1):
        rx = await self.xfer(L.encode_read_frame(addr, n))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    async def load_compiled(self, proto: CompiledProtocol, start: bool = False) -> None:
        await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

        tdm_cfg, w0, w1 = D.pack_wheel(proto.wheel)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        for tid, tb in sorted(proto.threads.items()):
            await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
            pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
            await self.write(
                D.thr_csr(tid, D.T_PC_CFG),
                [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
            )

        for pin_idx, en, tid, lane in proto.pinsel:
            await self.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

        for crc_idx, cfg, poly, init in proto.crcs:
            base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            await self.write(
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

        for idx, lut, in_cfg, cfg in proto.clcs:
            await self.write(D.clc_csr(idx, 0), [lut, in_cfg, cfg])

        for rule, val, mask, act in proto.tcam_rules:
            await self.write(D.tcam_csr(rule, 0), [val, mask, act])

        if proto.tcam_ctrl is not None:
            await self.write(D.csr_addr(D.TCAM_CTRL), proto.tcam_ctrl)

        if start:
            await self.write(D.csr_addr(D.G_CTRL), proto.thread_mask)


async def hard_reset(dut, host: FastV02Host) -> None:
    dut.ena.value = 1
    host.ui = 1 << CSN
    dut.ui_in.value = host.ui
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)


def _compress_pin_trace(samples: List[str]) -> Tuple[List[str], List[Tuple[str, int]]]:
    if not samples:
        return [], []
    trans = [samples[0]]
    runs: List[Tuple[str, int]] = []
    cur = samples[0]
    cnt = 1
    for s in samples[1:]:
        if s == cur:
            cnt += 1
        else:
            runs.append((cur, cnt))
            cur = s
            cnt = 1
            trans.append(s)
    runs.append((cur, cnt))
    return trans, runs


def _extract_pin_sample(bank: str, idx: int, uio_out: int, uio_oe: int, uo_out: int) -> str:
    if bank == "uio":
        oe = (uio_oe >> idx) & 1
        out = (uio_out >> idx) & 1
        if not oe:
            return "Z"
        return "1" if out else "0"
    if bank == "uo":
        out = (uo_out >> idx) & 1
        return "1" if out else "0"
    return "Z"


async def _run_hybrid_concurrent_case(
    dut,
    host: FastV02Host,
    fc: AdversarialFuzzCase,
    ast,
    compiled: CompiledProtocol,
    ref: ProtocolRefResult,
) -> Optional[str]:
    """Run a 3- or 4-thread concurrent program WITH live Pin-CLC / TCAM / trap frontend stimulus."""
    assert fc.frontend_uio_timeline is not None

    # Hold uio[0..3] cleanly at 0 BEFORE loading CLC/TCAM so no spurious pull-up triggers fire
    dut.uio_ext_oe.value = 0x0F
    dut.uio_ext_val.value = 0x00
    dut.uio_ext_low.value = 0
    await ClockCycles(dut.clk, 4)

    await host.load_compiled(compiled, start=False)

    # Preload TX FIFOs
    for tid, words in sorted(fc.tx_fifos.items()):
        for w in words:
            await host.write(D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF)

    pins_by_name = {p.name: p for p in ast.pins}
    watch_pins: List[str] = []
    for tid, tr in sorted(ref.threads.items()):
        if tid == fc.trap_tid:
            continue
        for pn in tr.driven_pins:
            if pn not in watch_pins:
                watch_pins.append(pn)

    pin_traces: Dict[str, List[str]] = {pn: [] for pn in watch_pins}
    uo0 = int(dut.uo_out.value)
    uio_out0 = int(dut.uio_out.value)
    uio_oe0 = int(dut.uio_oe.value)
    for pn in watch_pins:
        p = pins_by_name[pn]
        pin_traces[pn].append(_extract_pin_sample(p.bank, p.index, uio_out0, uio_oe0, uo0))

    running_mon = [True]
    od_violations = [0]
    contention_cnt = [0]

    async def monitor_pins():
        while running_mon[0]:
            await RisingEdge(dut.clk)
            uio_out = int(dut.uio_out.value)
            uio_oe = int(dut.uio_oe.value)
            uo_out = int(dut.uo_out.value)
            for od_i in fc.od_uio_indices:
                if ((uio_oe >> od_i) & 1) and ((uio_out >> od_i) & 1):
                    od_violations[0] += 1
            if int(dut.uio_contention.value) != 0:
                contention_cnt[0] += 1
            for pn in watch_pins:
                p = pins_by_name[pn]
                pin_traces[pn].append(_extract_pin_sample(p.bank, p.index, uio_out, uio_oe, uo_out))

    mon_task = cocotb.start_soon(monitor_pins())
    # Start all threads concurrently
    await host.write(D.csr_addr(D.G_CTRL), compiled.thread_mask)
    await ClockCycles(dut.clk, 6)

    # Drive 60 MHz Pin-CLC / TCAM stimulus on uio[0..3] while threads execute!
    for pat in fc.frontend_uio_timeline:
        dut.uio_ext_val.value = pat & 0x0F
        await RisingEdge(dut.clk)
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 28)

    # Wait for all threads (including trap thread) to halt
    elapsed = len(fc.frontend_uio_timeline) + 34
    all_halted = False
    while True:
        all_halted = True
        for tid in sorted(compiled.threads.keys()):
            ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
            if (ctrl & 0x2) == 0:
                all_halted = False
                break
        if all_halted or elapsed >= fc.max_sim_clks:
            break
        step_w = min(200, fc.max_sim_clks - elapsed)
        await ClockCycles(dut.clk, step_w)
        elapsed += step_w

    running_mon[0] = False
    await mon_task

    if od_violations[0] > 0:
        return f"open-drain !(oe & out) violation on {od_violations[0]} clocks"
    if contention_cnt[0] > 0:
        return f"bus contention detected on {contention_cnt[0]} clocks"
    if fc.expect_halt and not all_halted:
        return f"threads did not halt within {fc.max_sim_clks} clocks"

    # 1. Verify non-trap threads bit-exact against ref_interp
    for tid, tr in sorted(ref.threads.items()):
        if tid == fc.trap_tid:
            continue
        for pn in tr.driven_pins:
            if pn not in pin_traces:
                continue
            rtl_trans, _ = _compress_pin_trace(pin_traces[pn])
            ref_trans = tr.per_pin_transitions[pn]
            if rtl_trans != ref_trans:
                return (
                    f"T{tid} pin '{pn}' transition mismatch: "
                    f"rtl({len(rtl_trans)})={rtl_trans[:20]} != ref({len(ref_trans)})={ref_trans[:20]}"
                )

    # 2. Verify Pin-CLC & Wildcard TCAM against direct AST frontend evaluator
    ref_timeline = [0x00] * 16 + [p & 0x0F for p in fc.frontend_uio_timeline] + [0x00] * 28
    ref_fe = eval_triggers_and_reflexes(ast, ref_timeline, init_prev_uio=0)

    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    rtl_clc_out = clc_stat & 0xF
    rtl_clc_latched = (clc_stat >> 4) & 0xF
    if rtl_clc_latched != ref_fe.clc_latched:
        return f"Pin-CLC latched mismatch: rtl=0x{rtl_clc_latched:X} != ref=0x{ref_fe.clc_latched:X}"
    ref_final_out = ref_fe.clc_out_trace[-1] if ref_fe.clc_out_trace else 0
    if rtl_clc_out != ref_final_out:
        return f"Pin-CLC final clc_out mismatch: rtl=0x{rtl_clc_out:X} != ref=0x{ref_final_out:X}"

    if ast.reflexes:
        tcam_stat = await host.read(D.csr_addr(D.TCAM_STAT))
        rtl_hit = tcam_stat & 0x3F
        rtl_state = (tcam_stat >> 14) & 0x3
        if rtl_hit != ref_fe.tcam_hit_mask:
            return f"TCAM hit_mask mismatch: rtl=0x{rtl_hit:02X} != ref=0x{ref_fe.tcam_hit_mask:02X}"
        if rtl_state != ref_fe.tcam_final_state:
            return f"TCAM final_state mismatch: rtl={rtl_state} != ref={ref_fe.tcam_final_state}"

    if fc.trap_tid is not None:
        t_ctrl = await host.read(D.thr_csr(fc.trap_tid, D.T_CTRL))
        rtl_trap = (t_ctrl >> 7) & 1
        rtl_irq = (t_ctrl >> 6) & 1
        rtl_halted = (t_ctrl >> 1) & 1
        if not (rtl_trap and rtl_irq and rtl_halted):
            return f"T{fc.trap_tid} hardware trap failed to trap/irq/halt: T_CTRL=0x{t_ctrl:04X}"
        if fc.trap_flag_uio is not None:
            if ((int(dut.uio_out.value) >> fc.trap_flag_uio) & 1) != 1:
                return f"T{fc.trap_tid} trap handler did not assert uio[{fc.trap_flag_uio}]=1"

    return None


async def _run_thread_case(
    dut,
    host: FastV02Host,
    fc: AdversarialFuzzCase,
    ast,
    compiled: CompiledProtocol,
    ref: ProtocolRefResult,
) -> Optional[str]:
    """Run a thread-execution adversarial fuzz case live on RTL and compare against `ref_interp`."""
    ext_oe = 0
    ext_val = 0
    ext_low = 0
    for idx, val in fc.static_uio_in.items():
        if idx in fc.od_uio_indices:
            if val == 0:
                ext_low |= 1 << idx
        else:
            ext_oe |= 1 << idx
            if val:
                ext_val |= 1 << idx

    if fc.clocked_peer is not None:
        _clk_idx, din_idx, bits = fc.clocked_peer
        if bits:
            ext_oe |= 1 << din_idx
            if bits[0]:
                ext_val |= 1 << din_idx

    if fc.timed_uio_stim is not None and fc.timed_uio_stim:
        t0, oe0, val0 = fc.timed_uio_stim[0]
        if t0 == 0:
            ext_oe = oe0
            ext_val = val0

    dut.uio_ext_low.value = ext_low
    dut.uio_ext_oe.value = ext_oe
    dut.uio_ext_val.value = ext_val
    host.set_ui_proto_pins(fc.static_ui_in)

    await host.load_compiled(compiled, start=False)

    for tid, words in sorted(fc.tx_fifos.items()):
        for w in words:
            await host.write(D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF)

    pins_by_name = {p.name: p for p in ast.pins}
    watch_pins: List[str] = []
    if fc.check_pins is not None:
        watch_pins = list(fc.check_pins)
    else:
        for tr in ref.threads.values():
            for pn in tr.driven_pins:
                if pn not in watch_pins:
                    watch_pins.append(pn)

    pin_traces: Dict[str, List[str]] = {pn: [] for pn in watch_pins}
    uo0 = int(dut.uo_out.value)
    uio_out0 = int(dut.uio_out.value)
    uio_oe0 = int(dut.uio_oe.value)
    for pn in watch_pins:
        p = pins_by_name[pn]
        pin_traces[pn].append(_extract_pin_sample(p.bank, p.index, uio_out0, uio_oe0, uo0))

    running_mon = [True]
    od_violations = [0]
    contention_cnt = [0]
    sim_cyc = [0]
    stim_start_cyc = [-1]

    async def monitor_and_peer():
        peer_bit_idx = 0
        prev_clk_pin = 0
        if fc.clocked_peer is not None:
            clk_idx, _din_idx, _bits = fc.clocked_peer
            prev_clk_pin = (int(dut.uio_out.value) >> clk_idx) & 1

        while running_mon[0]:
            await RisingEdge(dut.clk)
            c = sim_cyc[0]
            sim_cyc[0] = c + 1

            uio_out = int(dut.uio_out.value)
            uio_oe = int(dut.uio_oe.value)
            uo_out = int(dut.uo_out.value)

            for od_i in fc.od_uio_indices:
                if ((uio_oe >> od_i) & 1) and ((uio_out >> od_i) & 1):
                    od_violations[0] += 1

            if int(dut.uio_contention.value) != 0:
                contention_cnt[0] += 1

            for pn in watch_pins:
                p = pins_by_name[pn]
                pin_traces[pn].append(_extract_pin_sample(p.bank, p.index, uio_out, uio_oe, uo_out))

            if fc.clocked_peer is not None:
                clk_idx, din_idx, bits = fc.clocked_peer
                cur_clk = (uio_out >> clk_idx) & 1
                if prev_clk_pin == 1 and cur_clk == 0:
                    peer_bit_idx += 1
                    if peer_bit_idx < len(bits):
                        cur_val = int(dut.uio_ext_val.value)
                        if bits[peer_bit_idx]:
                            cur_val |= 1 << din_idx
                        else:
                            cur_val &= ~(1 << din_idx)
                        dut.uio_ext_val.value = cur_val
                prev_clk_pin = cur_clk

            if fc.timed_uio_stim is not None and stim_start_cyc[0] >= 0:
                rel_c = max(0, c - stim_start_cyc[0])
                cur_oe = ext_oe
                cur_val = ext_val
                for t_start, oe_m, val_m in fc.timed_uio_stim:
                    if rel_c >= t_start:
                        cur_oe = oe_m
                        cur_val = val_m
                dut.uio_ext_oe.value = cur_oe
                dut.uio_ext_val.value = cur_val

    mon_task = cocotb.start_soon(monitor_and_peer())
    await host.write(D.csr_addr(D.G_CTRL), compiled.thread_mask)
    stim_start_cyc[0] = sim_cyc[0]

    est_clks = max((int(tr.total_clks) for tr in ref.threads.values()), default=120)
    if fc.timed_uio_stim:
        est_clks = max(est_clks, fc.timed_uio_stim[-1][0] + 60)
    first_wait = min(fc.max_sim_clks, max(160, int(est_clks * 1.4) + 120))
    await ClockCycles(dut.clk, first_wait)

    elapsed = first_wait
    all_halted = False
    while True:
        all_halted = True
        for tid in sorted(compiled.threads.keys()):
            ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
            if (ctrl & 0x2) == 0:
                all_halted = False
                break
        if all_halted or elapsed >= fc.max_sim_clks:
            break
        step_w = min(250, fc.max_sim_clks - elapsed)
        await ClockCycles(dut.clk, step_w)
        elapsed += step_w

    running_mon[0] = False
    await mon_task

    if od_violations[0] > 0:
        return f"open-drain !(oe & out) violation on {od_violations[0]} clocks"
    if contention_cnt[0] > 0:
        return f"bus contention detected on {contention_cnt[0]} clocks"
    if fc.expect_halt and not all_halted:
        return f"threads did not halt within {fc.max_sim_clks} clocks"

    for tid, tr in sorted(ref.threads.items()):
        t_ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
        rtl_irq = bool((t_ctrl >> 6) & 1)
        if rtl_irq != tr.irq:
            return f"T{tid} IRQ mismatch: rtl={rtl_irq} != ref={tr.irq}"

        txrx_lvl = await host.read(D.thr_csr(tid, D.T_TXDATA))
        rtl_rx_lvl = txrx_lvl & 0x7
        rtl_rx_words: List[int] = []
        for _ in range(rtl_rx_lvl):
            rtl_rx_words.append(await host.read(D.thr_csr(tid, D.T_RXDATA)))
        if rtl_rx_words != tr.rx_fifo:
            return (
                f"T{tid} RX FIFO mismatch: rtl={[hex(x) for x in rtl_rx_words]} "
                f"!= ref={[hex(x) for x in tr.rx_fifo]}"
            )

        for pn in tr.driven_pins:
            if pn not in pin_traces:
                continue
            rtl_trans, rtl_runs = _compress_pin_trace(pin_traces[pn])
            ref_trans = tr.per_pin_transitions[pn]
            if rtl_trans != ref_trans:
                return (
                    f"T{tid} pin '{pn}' transition mismatch: "
                    f"rtl({len(rtl_trans)})={rtl_trans[:24]} != ref({len(ref_trans)})={ref_trans[:24]}"
                )

            if fc.pulse_tol_clks is not None and tr.timed_pulses:
                pin_pulses = [tp for tp in tr.timed_pulses if tp.pin == pn]
                if len(rtl_runs) >= len(pin_pulses) + 1:
                    interior = rtl_runs[1 : 1 + len(pin_pulses)]
                    for pk, ((r_st, r_dur), tp) in enumerate(zip(interior, pin_pulses)):
                        if pk == len(pin_pulses) - 1 and r_st == tr.pin_final_state[pn]:
                            if r_dur < int(round(tp.duration_clks)) - fc.pulse_tol_clks:
                                return f"T{tid} pin '{pn}' final pulse#{pk} too short: {r_dur} < {tp.duration_clks}"
                            continue
                        exp_c = int(round(tp.duration_clks))
                        if r_st != tp.state or abs(r_dur - exp_c) > fc.pulse_tol_clks:
                            return (
                                f"T{tid} pin '{pn}' pulse#{pk} mismatch: "
                                f"rtl=({r_st}, {r_dur} clks) != ref=({tp.state}, {exp_c} clks)"
                            )

        if fc.check_crc and compiled.crcs:
            for cidx, _cfg, _poly, _init in compiled.crcs:
                base = D.CRC0_BASE if cidx == 0 else D.CRC1_BASE
                lo, hi = await host.read(D.csr_addr(base + 5), 2)
                rtl_crc = ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)
                cdecl = ast.crcs[cidx]
                if cdecl.tap_thread == tr.thread_name:
                    ref_crc = tr.crc_values[cdecl.name]
                    if rtl_crc != ref_crc:
                        return f"T{tid} CRC{cidx} ({cdecl.name}) mismatch: rtl=0x{rtl_crc:08X} != ref=0x{ref_crc:08X}"

    return None


@cocotb.test()
async def test_adversarial_compiler_fuzz_rtl(dut):
    """Run all 140 targeted adversarial differential fuzz cases live on RTL + 44 negative cases."""
    t_start = time.monotonic()
    cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
    host = FastV02Host(dut, half=4)

    valid_cases = generate_adversarial_valid_suite()
    filt = os.environ.get("ADV_FUZZ_FILTER", "").strip()
    if filt:
        valid_cases = [c for c in valid_cases if filt in c.case_id or filt in c.family]
    neg_summary = run_adversarial_negative_suite()

    passed_cases = 0
    failed_cases: List[Dict[str, Any]] = []
    family_stats: Dict[str, Dict[str, Any]] = {}
    wheel_histogram: Dict[str, int] = {}

    total_micro_ops = 0
    total_vliw_insns = 0
    total_rpt_loops = 0
    total_reg_loops = 0
    total_dag_edges = 0
    per_case_ratios: List[float] = []

    for fc in valid_cases:
        fstat = family_stats.setdefault(
            fc.family,
            {"total": 0, "passed": 0, "failed": 0, "micro_ops": 0, "vliw_insns": 0, "dag_edges": 0},
        )
        fstat["total"] += 1

        try:
            ast = parse_bproto(fc.source, filename=f"{fc.case_id}.bproto")
            compiled = compile_protocol(
                fc.source,
                filename=f"{fc.case_id}.bproto",
                wheel_override=fc.wheel_override,
            )
            ref = build_ref_result(fc, ast, compiled)
        except Exception as exc:
            fstat["failed"] += 1
            failed_cases.append({
                "case_id": fc.case_id,
                "family": fc.family,
                "seed": fc.seed,
                "stage": "compile",
                "error": f"{type(exc).__name__}: {exc}",
                "notes": fc.notes,
                "wheel_override": fc.wheel_override,
                "source": fc.source,
            })
            cocotb.log.error(f"[FAIL-COMPILE] {fc.case_id}: {type(exc).__name__}: {exc}")
            continue

        total_micro_ops += compiled.total_micro_ops
        total_vliw_insns += compiled.total_vliw_insns
        fstat["micro_ops"] += compiled.total_micro_ops
        fstat["vliw_insns"] += compiled.total_vliw_insns
        per_case_ratios.append(compiled.packing_ratio)
        wkey = str(compiled.wheel)
        wheel_histogram[wkey] = wheel_histogram.get(wkey, 0) + 1
        for tb in compiled.threads.values():
            total_rpt_loops += tb.rpt_loops_used
            total_reg_loops += tb.reg_loops_used
            total_dag_edges += tb.dag_edges
            fstat["dag_edges"] += tb.dag_edges

        await hard_reset(dut, host)
        if fc.hybrid_frontend:
            err = await _run_hybrid_concurrent_case(dut, host, fc, ast, compiled, ref)
        else:
            err = await _run_thread_case(dut, host, fc, ast, compiled, ref)

        if err is None:
            passed_cases += 1
            fstat["passed"] += 1
        else:
            fstat["failed"] += 1
            failed_cases.append({
                "case_id": fc.case_id,
                "family": fc.family,
                "seed": fc.seed,
                "stage": "rtl_diff",
                "error": err,
                "notes": fc.notes,
                "wheel_override": fc.wheel_override,
                "source": fc.source,
            })
            cocotb.log.error(f"[FAIL-RTL] {fc.case_id} (seed={fc.seed}): {err}")

    # Live-verify all 5 discovered compiler bug reproducers (skipped during mutation sandbox runs)
    discovered_bugs_report: List[Dict[str, Any]] = []
    if not _CMUT_SB and not filt:
        for bspec in get_discovered_compiler_bugs():
            entry = dict(bspec)
            repro_src = bspec["minimal_reproducer"]
            w_ov = bspec.get("wheel_override")
            if bspec["repro_stage"] == "live_rtl_diff":
                try:
                    b_ast = parse_bproto(repro_src, filename=f"{bspec['bug_id']}.bproto")
                    b_comp = compile_protocol(repro_src, filename=f"{bspec['bug_id']}.bproto", wheel_override=w_ov)
                    b_fc = AdversarialFuzzCase(
                        case_id=bspec["bug_id"],
                        family="discovered_bug_repro",
                        seed=0,
                        source=repro_src,
                        wheel_override=w_ov,
                        tx_fifos=bspec.get("tx_fifos", {}),
                        static_uio_in=bspec.get("static_uio_in", {}),
                        max_sim_clks=1200,
                    )
                    b_ref = build_ref_result(b_fc, b_ast, b_comp)
                    await hard_reset(dut, host)
                    rtl_err = await _run_thread_case(dut, host, b_fc, b_ast, b_comp, b_ref)
                    entry["reproduced"] = rtl_err is not None
                    entry["observed_evidence"] = rtl_err or "FIXED (RTL matched ref_interp)"
                except Exception as exc:
                    entry["reproduced"] = True
                    entry["observed_evidence"] = f"{type(exc).__name__}: {exc}"
            else:
                try:
                    compile_protocol(repro_src, filename=f"{bspec['bug_id']}.bproto", wheel_override=w_ov)
                    entry["reproduced"] = False
                    entry["observed_evidence"] = "FIXED (compiled cleanly)"
                except Exception as exc:
                    entry["reproduced"] = True
                    entry["observed_evidence"] = f"{type(exc).__name__}: {str(exc).splitlines()[0]}"
            discovered_bugs_report.append(entry)

    elapsed_s = time.monotonic() - t_start
    overall_ratio = (total_micro_ops / total_vliw_insns) if total_vliw_insns else 1.0
    for st in family_stats.values():
        st["packing_ratio"] = round((st["micro_ops"] / st["vliw_insns"]) if st["vliw_insns"] else 1.0, 3)

    results_doc = {
        "suite": "BRAAVOS v0.2 Track 8E Targeted Adversarial Compiler Differential Fuzzing",
        "wall_time_s": round(elapsed_s, 2),
        "valid_programs": {
            "total": len(valid_cases),
            "passed": passed_cases,
            "failed": len(failed_cases),
            "pass_rate_pct": round(100.0 * passed_cases / max(1, len(valid_cases)), 2),
        },
        "negative_programs": neg_summary,
        "vliw_packing_stats": {
            "total_micro_ops": total_micro_ops,
            "total_vliw_insns": total_vliw_insns,
            "overall_packing_ratio": round(overall_ratio, 3),
            "min_case_packing_ratio": round(min(per_case_ratios), 3) if per_case_ratios else 1.0,
            "max_case_packing_ratio": round(max(per_case_ratios), 3) if per_case_ratios else 1.0,
            "total_rpt_loops": total_rpt_loops,
            "total_reg_loops": total_reg_loops,
            "total_dag_edges": total_dag_edges,
            "wheel_histogram": wheel_histogram,
        },
        "by_family": family_stats,
        "discovered_compiler_bugs": discovered_bugs_report,
        "failures": failed_cases,
    }

    out_path = Path(os.environ.get("ADV_FUZZ_OUT_JSON", str(_VERIF_DIR / "fuzz_adversarial_results.json")))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results_doc, indent=2) + "\n", encoding="utf-8")

    cocotb.log.info(
        f"Adversarial fuzz summary: valid={passed_cases}/{len(valid_cases)}, "
        f"negative={neg_summary['passed']}/{neg_summary['total']}, "
        f"packing={total_micro_ops}->{total_vliw_insns} ({overall_ratio:.2f}x), "
        f"elapsed={elapsed_s:.1f}s"
    )

    assert neg_summary["failed"] == 0, f"Adversarial negative fuzz failures: {neg_summary['failures']}"
    assert len(failed_cases) == 0, (
        f"{len(failed_cases)}/{len(valid_cases)} adversarial differential fuzz cases failed "
        f"(first 5: {[f['case_id'] + ': ' + f['error'] for f in failed_cases[:5]]})"
    )
