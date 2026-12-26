"""
BRAAVOS v0.2 VLIW Protocol Compiler — Live RTL Differential Translation Validation Suite.

Compiles all 145 deterministic seeded `.bproto` fuzz programs through the 5-pass
VLIW compiler, executes EVERY compiled binary live on `tt_um_lucasew0_braavos_v02`
+ real behavioral IHP SRAM macros (`RM_IHPSG13_1P_512x16_c2_bm_bist`) in a single
batched `iverilog` + `cocotb` simulation, and compares live RTL observable outputs
against the independent sequential AST interpreter (`ref_interp.py`):

  - Per-pin 3-valued observable waveform transition sequences (`'0'`, `'1'`, `'Z'`)
  - Dynamic tri-state OE toggling and open-drain `!(oe & out)` electrical safety
  - RX FIFO output word streams and halt/IRQ completion
  - Timed 60 MHz pulse widths for explicit `pulse` / `at_rate` specs
  - Hardware CRC-0/CRC-1 registers against direct bit-level CRC calculation
  - Pin-CLC LUT4 `clc_latched` / `clc_out` and Wildcard TCAM `tcam_hit_mask` /
    `tcam_state` / pin overrides / hardware traps against direct AST boolean evaluation
  - Negative/adversarial suite (30 malformed/infeasible specs -> 100% CompilerError)

Writes structured results and VLIW packing compression statistics to
`v02/compiler/fuzz_compiler_results.json`.
"""

from __future__ import annotations

import json
import os
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_COMP_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMP_DIR)
_REPO_ROOT = os.path.dirname(_V02_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
for _p in (_REPO_ROOT, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02.compiler import CompiledProtocol, compile_protocol, parse_bproto  # noqa: E402
from v02.compiler.fuzz_compiler import (  # noqa: E402
    FuzzCase,
    generate_valid_fuzz_suite,
    run_negative_fuzz_suite,
    run_reference_and_compile_check,
)
from v02.compiler.ref_interp import (  # noqa: E402
    ProtocolRefResult,
    eval_triggers_and_reflexes,
    interpret_protocol,
)

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class FastV02Host:
    """Fast spec-compliant Host SPI Master (`SCK = clk/4`, half=2) for batched fuzzing."""

    def __init__(self, dut, half: int = 2):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def set_ui_proto_pins(self, static_ui: Dict[int, int]) -> None:
        self.ui &= 0xE0  # keep SCK, CSN, MOSI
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
    """Compress per-cycle 3-valued states into deduplicated transitions and (state, dur_clks) runs."""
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


async def _run_frontend_case(dut, host: FastV02Host, fc: FuzzCase, ast, compiled: CompiledProtocol) -> Optional[str]:
    """Run a Pin-CLC / Wildcard TCAM frontend fuzz case live on RTL and compare to ref_interp."""
    assert fc.frontend_uio_timeline is not None
    # Hold uio[0..3] cleanly driven to 0 BEFORE enabling CLC/TCAM so no spurious pull-up triggers fire
    dut.uio_ext_oe.value = 0x0F
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 4)

    await host.load_compiled(compiled, start=False)
    # Start worker thread if it has a trap handler (so hardware traps can redirect it)
    has_trap_thread = any(td.on_trap_label is not None for td in ast.threads)
    if has_trap_thread:
        await host.write(D.csr_addr(D.G_CTRL), compiled.thread_mask)
        await ClockCycles(dut.clk, 8)

    od_violations = 0
    # Drive the 60 MHz stimulus timeline on uio[0..3]
    for pat in fc.frontend_uio_timeline:
        dut.uio_ext_val.value = pat & 0x0F
        await RisingEdge(dut.clk)
        oe = int(dut.uio_oe.value)
        out = int(dut.uio_out.value)
        for od_i in fc.od_uio_indices:
            if ((oe >> od_i) & 1) and ((out >> od_i) & 1):
                od_violations += 1

    # Flush 2-FF input synchronizer + 1-cycle CLC/TCAM + trap execution margin
    dut.uio_ext_val.value = 0
    for _ in range(24):
        await RisingEdge(dut.clk)
        oe = int(dut.uio_oe.value)
        out = int(dut.uio_out.value)
        for od_i in fc.od_uio_indices:
            if ((oe >> od_i) & 1) and ((out >> od_i) & 1):
                od_violations += 1

    if od_violations:
        return f"open-drain violation during TCAM/CLC execution: {od_violations} cycles"

    # Evaluate direct AST reference on same timeline (with 16-cycle 0x00 idle prefix + 24-cycle 0x00 tail)
    ref_timeline = [0x00] * 16 + [p & 0x0F for p in fc.frontend_uio_timeline] + [0x00] * 24
    ref_fe = eval_triggers_and_reflexes(ast, ref_timeline, init_prev_uio=0)

    # Compare Pin-CLC latched mask & live clc_out
    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    rtl_clc_out = clc_stat & 0xF
    rtl_clc_latched = (clc_stat >> 4) & 0xF
    if rtl_clc_latched != ref_fe.clc_latched:
        return f"Pin-CLC latched mismatch: rtl=0x{rtl_clc_latched:X} != ref=0x{ref_fe.clc_latched:X}"
    ref_final_out = ref_fe.clc_out_trace[-1] if ref_fe.clc_out_trace else 0
    if rtl_clc_out != ref_final_out:
        return f"Pin-CLC final clc_out mismatch: rtl=0x{rtl_clc_out:X} != ref=0x{ref_final_out:X}"

    # Compare Wildcard TCAM hit_mask & final state
    if ast.reflexes:
        tcam_stat = await host.read(D.csr_addr(D.TCAM_STAT))
        rtl_hit = tcam_stat & 0x3F
        rtl_state = (tcam_stat >> 14) & 0x3
        if rtl_hit != ref_fe.tcam_hit_mask:
            return f"TCAM hit_mask mismatch: rtl=0x{rtl_hit:02X} != ref=0x{ref_fe.tcam_hit_mask:02X}"
        if rtl_state != ref_fe.tcam_final_state:
            return f"TCAM final_state mismatch: rtl={rtl_state} != ref={ref_fe.tcam_final_state}"

    # Verify hardware trap fired & executed trap handler (if trap thread present)
    if has_trap_thread:
        t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        rtl_trap = (t0_ctrl >> 7) & 1
        rtl_irq = (t0_ctrl >> 6) & 1
        rtl_halted = (t0_ctrl >> 1) & 1
        expect_trap = (len(ref_fe.trap_events) > 0) or (
            any(td.on_trap_triggers for td in ast.threads) and (ref_fe.clc_latched != 0)
        )
        if expect_trap and not (rtl_trap and rtl_irq and rtl_halted):
            return f"hardware trap failed to halt/irq thread: T0_CTRL=0x{t0_ctrl:04X}"
        if expect_trap and ((int(dut.uio_out.value) >> 4) & 1) != 1:
            return f"trap handler did not set flag pin uio[4]=1 (uio_out=0x{int(dut.uio_out.value):02X})"

    return None


async def _run_thread_case(
    dut,
    host: FastV02Host,
    fc: FuzzCase,
    ast,
    compiled: CompiledProtocol,
    ref: ProtocolRefResult,
) -> Optional[str]:
    """Run a thread-execution fuzz case live on RTL and compare against `ref_interp`."""
    # Configure static external pin levels BEFORE starting
    ext_oe = 0
    ext_val = 0
    ext_low = 0
    for idx, val in fc.static_uio_in.items():
        if idx in fc.od_uio_indices:
            # Open-drain external pull-low only (never push-pull contention!)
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

    # Preload TX FIFOs
    for tid, words in sorted(fc.tx_fifos.items()):
        for w in words:
            await host.write(D.thr_csr(tid, D.T_TXDATA), w & 0xFFFF)

    # Capture initial idle pin state right before G_CTRL start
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

    # Start all threads simultaneously via Host SPI!
    # Start background monitor DURING G_CTRL write so we never miss the very first transition
    # (G_CTRL commits ~40 clocks before xfer() returns!).
    running_mon = [True]
    od_violations = [0]
    contention_cnt = [0]
    sim_cyc = [0]
    stim_start_cyc = [-1]

    async def monitor_and_peer():
        peer_bit_idx = 0
        prev_clk_pin = 0
        if fc.clocked_peer is not None:
            clk_idx, din_idx, bits = fc.clocked_peer
            prev_clk_pin = (int(dut.uio_out.value) >> clk_idx) & 1

        while running_mon[0]:
            await RisingEdge(dut.clk)
            c = sim_cyc[0]
            sim_cyc[0] = c + 1

            uio_out = int(dut.uio_out.value)
            uio_oe = int(dut.uio_oe.value)
            uo_out = int(dut.uo_out.value)

            # Check open-drain invariant on every 60 MHz clock
            for od_i in fc.od_uio_indices:
                if ((uio_oe >> od_i) & 1) and ((uio_out >> od_i) & 1):
                    od_violations[0] += 1

            # Check bus contention
            if int(dut.uio_contention.value) != 0:
                contention_cnt[0] += 1

            for pn in watch_pins:
                p = pins_by_name[pn]
                pin_traces[pn].append(_extract_pin_sample(p.bank, p.index, uio_out, uio_oe, uo_out))

            # Update clocked peer on falling edge of clk_pin (CPHA=0 style: bit 0 preloaded, advance after rising->falling)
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

            # Update timed stimulus events after G_CTRL has started the thread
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

    # Estimate run duration and wait until all threads halt
    est_clks = max(
        (int(tr.total_clks) for tr in ref.threads.values()),
        default=100,
    )
    first_wait = min(fc.max_sim_clks, max(160, int(est_clks * 1.5) + 120))
    await ClockCycles(dut.clk, first_wait)

    elapsed = first_wait
    all_halted = False
    while True:
        all_halted = True
        for tid in sorted(compiled.threads.keys()):
            ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
            if (ctrl & 0x2) == 0:  # not halted yet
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

    # Compare per-thread observables: RX FIFO, IRQ, per-pin transitions, timed pulses, CRC
    for tid, tr in sorted(ref.threads.items()):
        t_ctrl = await host.read(D.thr_csr(tid, D.T_CTRL))
        rtl_irq = bool((t_ctrl >> 6) & 1)
        if rtl_irq != tr.irq:
            return f"T{tid} IRQ mismatch: rtl={rtl_irq} != ref={tr.irq}"

        # Check RX FIFO level & contents
        txrx_lvl = await host.read(D.thr_csr(tid, D.T_TXDATA))
        rtl_rx_lvl = txrx_lvl & 0x7
        rtl_rx_words: List[int] = []
        for _ in range(rtl_rx_lvl):
            rtl_rx_words.append(await host.read(D.thr_csr(tid, D.T_RXDATA)))
        if rtl_rx_words != tr.rx_fifo:
            return f"T{tid} RX FIFO mismatch: rtl={[hex(x) for x in rtl_rx_words]} != ref={[hex(x) for x in tr.rx_fifo]}"

        # Check per-pin observable state transition sequences!
        for pn in tr.driven_pins:
            if pn not in pin_traces:
                continue
            rtl_trans, rtl_runs = _compress_pin_trace(pin_traces[pn])
            ref_trans = tr.per_pin_transitions[pn]
            if rtl_trans != ref_trans:
                return (
                    f"T{tid} pin '{pn}' transition mismatch: "
                    f"rtl({len(rtl_trans)})={rtl_trans[:20]} != ref({len(ref_trans)})={ref_trans[:20]}"
                )

            # Check exact 60 MHz pulse durations when requested
            if fc.pulse_tol_clks is not None and tr.timed_pulses:
                # Extract interior runs (skip initial idle before first transition & final idle after halt)
                pin_pulses = [tp for tp in tr.timed_pulses if tp.pin == pn]
                # Compare non-idle interior runs matching expected pulse sequence
                if len(rtl_runs) >= len(pin_pulses) + 1:
                    interior = rtl_runs[1 : 1 + len(pin_pulses)]
                    for pk, ((r_st, r_dur), tp) in enumerate(zip(interior, pin_pulses)):
                        # Last pulse merges with post-halt idle if same state; skip upper bound on last run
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

        # Check hardware CRC registers if requested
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
async def test_differential_compiler_fuzz_suite(dut):
    """Run all 145 valid differential fuzz cases live on RTL + 30 negative fuzz cases."""
    t_start = time.monotonic()
    cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
    host = FastV02Host(dut, half=4)

    valid_cases = generate_valid_fuzz_suite()
    neg_summary = run_negative_fuzz_suite()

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
            {"total": 0, "passed": 0, "failed": 0, "micro_ops": 0, "vliw_insns": 0},
        )
        fstat["total"] += 1

        # 1. Parse + compile
        try:
            ast = parse_bproto(fc.source, filename=f"{fc.case_id}.bproto")
            compiled = compile_protocol(fc.source, filename=f"{fc.case_id}.bproto")
        except Exception as exc:
            fstat["failed"] += 1
            failed_cases.append({
                "case_id": fc.case_id,
                "family": fc.family,
                "seed": fc.seed,
                "stage": "compile",
                "error": f"{type(exc).__name__}: {exc}",
            })
            cocotb.log.error(f"[FAIL-COMPILE] {fc.case_id}: {type(exc).__name__}: {exc}")
            continue

        # Record VLIW compression & wheel stats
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

        # 2. Run on live RTL and compare against ref_interp
        await hard_reset(dut, host)

        if fc.frontend_uio_timeline is not None:
            err = await _run_frontend_case(dut, host, fc, ast, compiled)
        else:
            # Build ref_interp run for this case
            _, _, _, ref = run_reference_and_compile_check([fc])[0]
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
            })
            cocotb.log.error(f"[FAIL-RTL] {fc.case_id} (seed={fc.seed}): {err}")

    elapsed_s = time.monotonic() - t_start

    # Compute packing compression statistics
    overall_ratio = (total_micro_ops / total_vliw_insns) if total_vliw_insns else 1.0
    max_ratio = max(per_case_ratios) if per_case_ratios else 1.0
    min_ratio = min(per_case_ratios) if per_case_ratios else 1.0

    for fam, st in family_stats.items():
        st["packing_ratio"] = round(
            (st["micro_ops"] / st["vliw_insns"]) if st["vliw_insns"] else 1.0, 3
        )

    bugs_found_and_fixed = [
        {
            "bug_id": "W6B-01",
            "file": "v02/compiler/scheduler.py",
            "function": "_peephole_merge_adjacent",
            "seeds": [20262607, 20263607, 20265614, 20266603, 20266604],
            "trigger_cases": [
                "shift_loop_05", "shift_loop_20", "branch_wait_05", "timed_rate_12",
                "multi_thr_01", "multi_thr_02",
            ],
            "minimal_reproducer": "protocol P { clock 60 MHz; pins { p: uio[0] push_pull init=0; } thread t0 { repeat 5 { drive p=1; drive p=0; } halt; } }",
            "root_cause": "_peephole_merge_adjacent blindly merged a trailing branch/halt bundle into the last bundle of an immediately preceding hardware FLOW_RPT body, causing the loop to halt or jump out on iteration 1 instead of executing all N iterations.",
            "fix": "Added VliwBundle.in_rpt_body metadata and active rpt_remaining span tracking in _peephole_merge_adjacent so bundles inside a FLOW_RPT body are never merged with adjacent bundles.",
        },
        {
            "bug_id": "W6B-02",
            "file": "v02/compiler/scheduler.py",
            "function": "_can_merge_trailing_branch",
            "seeds": [20264603, 20264608, 20264613, 20264618, 20264623],
            "trigger_cases": ["dag_stress_01", "dag_stress_06", "dag_stress_11", "dag_stress_16", "dag_stress_21"],
            "minimal_reproducer": "protocol P { clock 60 MHz; pins { tx: uio[0] push_pull; tag: uio[1] push_pull init=0; } thread t0 [mode=tx, bits=8] { pull; if tx_empty { drive tag=1; } halt; } }",
            "root_cause": "_can_merge_trailing_branch merged FLOW_JFLAG (JF_TX_EMPTY / JF_TX_NEMPTY) into a preceding TX_PULL bundle without checking RAW:TX_FIFO hazards. Hardware JF_TX_EMPTY evaluates ex_txf_emp before TX_PULL pops the FIFO, inverting the branch outcome on the final FIFO word.",
            "fix": "Added _has_merge_hazard() checking all non-forwarded RAW/WAW/WAR and barrier hazards (including explicit TX_FIFO pre-pop protection for JF_TX_EMPTY/JF_TX_NEMPTY) before merging any trailing branch.",
        },
        {
            "bug_id": "W6B-03",
            "file": "v02/compiler/scheduler.py",
            "function": "build_dep_graph",
            "seeds": [20261606, 20261611, 20261616, 20261621, 20261626],
            "trigger_cases": ["pin_oe_04", "pin_oe_09", "pin_oe_14", "pin_oe_19", "pin_oe_24"],
            "minimal_reproducer": "protocol P { clock 60 MHz; pins { a: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8] { pull; shift_out a; drive a=1; tristate a; halt; } }",
            "root_cause": "TX ops write PIN_OUT:k while OE ops write PIN_OE:k (disjoint resource names), so build_dep_graph created no dependency edges between them. This allowed tristate (OE_L0_HIZ) to hoist ahead of earlier drives or pack into the same cycle as a drive, erasing output pulses and allowing enable_oe to hoist before preceding drives.",
            "fix": "Added same-lane PIN_OUT:k <-> PIN_OE:k dependency rules in build_dep_graph: latency 1 for drive->HIZ and HIZ->drive; latency 0 for drive->OE_DRV and OE_DRV->drive (forbidding upward hoisting while preserving glitch-free single-cycle enable_oe packing).",
        },
        {
            "bug_id": "W6B-04",
            "file": "v02/compiler/ir.py",
            "function": "allocate_thread_lanes / _scan_pin_usage",
            "seeds": [20263605, 20263609, 20263613, 20263617, 20263621],
            "trigger_cases": ["branch_wait_03", "branch_wait_07", "branch_wait_11", "branch_wait_15", "branch_wait_19"],
            "minimal_reproducer": "protocol P { clock 60 MHz; pins { bus: uio[0] open_drain; stat: uio[1] push_pull init=0; } thread t0 { release bus; arb_check bus; if arb_lost { drive stat=1; } halt; } }",
            "root_cause": "Hardware RX_ARB_CHK always compares Lane 0 (ex_lin[0] != ex_out_cur[0]), but _scan_pin_usage only recorded arb_check pins as generic reads without constraining them to Lane 0. allocate_thread_lanes placed open-drain bus on Lane 1, causing RX_ARB_CHK to inspect unbound Lane 0.",
            "fix": "Tracked arb_pins in _PinUsage, bound arb_check pins to Lane 0 in allocate_thread_lanes (rejecting >1 distinct arb_check pin per thread with ResourceError), and enforced lane == 0 during lowering.",
        },
        {
            "bug_id": "W6B-05",
            "file": "v02/compiler/scheduler.py",
            "function": "_peephole_merge_adjacent",
            "seeds": [20265613, 20265616],
            "trigger_cases": ["timed_rate_11", "timed_rate_14"],
            "minimal_reproducer": "protocol P { clock 60 MHz; bit_time 1200 ns; pins { din: uio[0] push_pull init=0; } thread t0 [mode=tx, bits=8, order=msb, autopull] { pull; do { at_rate 1200 ns { pulse din=1 for 400 ns; shift_out din for 400 ns; pulse din=0 for 400 ns; } } while tsr_has; halt; } }",
            "root_cause": "When the final timed pulse in a `do { at_rate ... } while ...;` loop fit in a single bundle with dly >= 1 (e.g. 400 ns = 6 slots = dly=5 on d=4), the loop-back `jflag` added 1 extra unabsorbed slot (+4 clks), causing a spurious TimingError overshoot.",
            "fix": "On zero-bubble div==0 wheels (wheel_d >= 3), when a non-RPT FLOW_NEXT bundle with dly >= 1 is immediately followed by a pure-flow branch/halt bundle, decrement cur.dly by 1 so the branch executes during the final held slot with exact 0.00 ns timing error.",
        },
        {
            "bug_id": "W6B-06",
            "file": "v02/compiler/scheduler.py",
            "function": "schedule_thread / _get_last_bundle",
            "seeds": [20265102, 20265103, 20265104, 20265105, 20265106],
            "trigger_cases": ["rpt_bound_00", "rpt_bound_01", "rpt_bound_02", "rpt_bound_03", "rpt_bound_04"],
            "minimal_reproducer": "protocol P { clock 60 MHz; pins { a: uio[0] push_pull init=0; b: uio[1] push_pull init=0; } thread t0 { repeat 4 { drive a=1; drive a=0; } repeat 5 { drive b=1; drive b=0; } halt; } }",
            "root_cause": "_get_last_bundle returned the final bundle of a completed FLOW_RPT body, allowing a subsequent `repeat` (FLOW_RPT / FLOW_SET_Y) or `delay` to overwrite the FLOW or DLY slot inside the earlier FLOW_RPT body, corrupting its loop count/timing.",
            "fix": "Marked all bundles emitted inside a FLOW_RPT body with in_rpt_body=True and updated _get_last_bundle to return None when the trailing bundle has in_rpt_body=True.",
        },
    ]

    results_doc = {
        "suite": "BRAAVOS v0.2 Wave 6B Compiler Translation Validation (Differential Fuzzing)",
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
            "min_case_packing_ratio": round(min_ratio, 3),
            "max_case_packing_ratio": round(max_ratio, 3),
            "total_rpt_loops": total_rpt_loops,
            "total_reg_loops": total_reg_loops,
            "total_dag_edges": total_dag_edges,
            "wheel_histogram": wheel_histogram,
        },
        "by_family": family_stats,
        "bugs_found_and_fixed": bugs_found_and_fixed,
        "failures": failed_cases,
    }

    out_path = os.path.join(_COMP_DIR, "fuzz_compiler_results.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(results_doc, f, indent=2)
        f.write("\n")

    cocotb.log.info(
        f"Differential fuzz summary: valid={passed_cases}/{len(valid_cases)}, "
        f"negative={neg_summary['passed']}/{neg_summary['total']}, "
        f"packing={total_micro_ops}->{total_vliw_insns} ({overall_ratio:.2f}x), "
        f"elapsed={elapsed_s:.1f}s"
    )

    assert neg_summary["failed"] == 0, f"Negative fuzz failures: {neg_summary['failures']}"
    assert len(failed_cases) == 0, (
        f"{len(failed_cases)}/{len(valid_cases)} differential fuzz cases failed "
        f"(first 5: {failed_cases[:5]})"
    )
