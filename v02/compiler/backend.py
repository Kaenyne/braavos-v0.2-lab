"""
BRAAVOS v0.2 VLIW Protocol Compiler — Unified Image Backend & Top-Level Pipeline.

Emits a self-contained `CompiledProtocol` directly compatible with:
  - `v02/sw/rp2350_loader.py` (`BraavosV02Loader.load_protocol(compiled)`)
  - `v02/test/` cocotb loaders (`V02Host.load_bundle(compiled)`)
  - JSON load images (`to_json()` / `from_json()`)
  - Human-readable Compile & Static-Timing Schedule Reports (`format_report()`)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_COMPILER_DIR)
_SPEC_DIR = os.path.join(_V02_DIR, "spec")
_SW_DIR = os.path.join(_V02_DIR, "sw")
for _p in (_SPEC_DIR, _SW_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import isa_spec as S  # noqa: E402
import v02_defs as D  # noqa: E402

from .errors import ResourceError, SemanticError, TimingError
from .frontend import parse_bproto
from .ir import ProtocolIR, ThreadIR, lower_protocol, validate_pins
from .lut_synth import FrontEndSynthesis, synthesize_frontend
from .scheduler import ScheduledThread, VliwBundle, WheelSolution, schedule_thread, solve_tdm_wheel
from .timing_verifier import TimingReportEntry, verify_protocol


# Reverse lookup tables for crisp disassembly in the compile report
_JFLAG_REV = {v: k.replace("JF_", "") for k, v in S.JFLAG_COND.items()}
_WAIT_REV = {v: k.replace("WM_", "") for k, v in S.WAIT_MODE.items()}


def _format_bundle_disasm(pc: int, b: VliwBundle, labels_by_pc: Dict[int, List[str]]) -> str:
    """Format one scheduled 32-bit VLIW bundle into concise readable assembly."""
    parts: List[str] = []
    if b.flow != "FLOW_NEXT":
        fl = b.flow.replace("FLOW_", "").lower()
        if b.flow in ("FLOW_JMP", "FLOW_JNZ_X", "FLOW_JNZ_Y"):
            parts.append(f"{fl} {b.imm}")
        elif b.flow == "FLOW_JPIN":
            lane = b.imm_hi & 0x3
            pol = "high" if ((b.imm_hi >> 2) & 1) else "low"
            parts.append(f"jpin L{lane} {pol} {b.imm}")
        elif b.flow == "FLOW_JFLAG":
            parts.append(f"jflag {_JFLAG_REV.get(b.imm_hi, b.imm_hi)} {b.imm}")
        elif b.flow == "FLOW_RPT":
            blen = ((int(b.imm) >> 7) & 7) + 1
            cnt = int(b.imm) & 0x7F
            parts.append(f"rpt {blen}, {cnt}")
        elif b.flow == "FLOW_WAIT":
            mode = _WAIT_REV.get(b.imm_hi, str(b.imm_hi))
            parts.append(f"wait {mode} {b.imm}")
        elif b.flow in ("FLOW_SET_X", "FLOW_SET_Y", "FLOW_WAIT_60"):
            parts.append(f"{fl} {b.imm}")
        elif b.flow == "FLOW_WAIT_DPLL":
            iv = int(b.imm)
            u = iv & 1
            eof = (iv >> 1) & 1
            parts.append(f"wait_dpll {u} eof" if eof else f"wait_dpll {u}")
        elif b.flow == "FLOW_EVT":
            iv = int(b.imm)
            parts.append("wait_evt" if (iv & (1 << 9)) else "evt")
        elif b.flow == "FLOW_IRQ":
            parts.append("irq host=1" if b.imm else "irq")
        else:
            parts.append(fl)

    if b.tx != "TX_NOP":
        parts.append(f"tx={b.tx.replace('TX_', '')}")
    if b.rx != "RX_NOP":
        parts.append(f"rx={b.rx.replace('RX_', '')}")
    if b.oe != "OE_KEEP":
        parts.append(f"oe={b.oe.replace('OE_', '')}")
    if b.ss != "SS_NONE":
        parts.append(f"ss={b.ss.replace('SS_', '')}")
    if b.crc != "CRC_NONE":
        parts.append(f"crc={b.crc.replace('CRC_', '')}")
    if b.dly != 0:
        parts.append(f"dly={b.dly}")
    if not parts:
        parts.append("nop")

    lbl_prefix = ""
    if pc in labels_by_pc:
        lbl_prefix = " ".join(f"{lb}:" for lb in labels_by_pc[pc]) + " "
    return f"  {pc:3d}: {lbl_prefix}{' '.join(parts)}"


# =============================================================================
# Compiled Output Structures (100% Compatible with rp2350_loader & cocotb)
# =============================================================================
@dataclass
class CompiledThread:
    """Compiled VLIW image + CSR configuration for one hardware thread."""

    tid: int
    role: str
    words32: List[int]
    words_u16: List[int]
    labels: Dict[str, int]
    div: int
    shift: int
    lanecfg: int
    lanein0: int
    lanein1: int
    start_pc: int = 0
    trap_pc: int = 0
    # Compiler metrics
    wheel_period: int = 4
    step_clks: int = 4
    micro_ops_in: int = 0
    rpt_loops_used: int = 0
    reg_loops_used: int = 0
    dag_edges: int = 0
    lane_map: Dict[int, str] = field(default_factory=dict)
    disassembly: List[str] = field(default_factory=list)

    @property
    def insn_count(self) -> int:
        return len(self.words32)

    @property
    def packing_ratio(self) -> float:
        return (self.micro_ops_in / self.insn_count) if self.insn_count > 0 else 1.0

    @property
    def bundles_saved(self) -> int:
        return max(0, self.micro_ops_in - self.insn_count)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "tid": self.tid,
            "role": self.role,
            "words32": [f"0x{w:08X}" for w in self.words32],
            "labels": dict(self.labels),
            "div": self.div,
            "shift": self.shift,
            "lanecfg": self.lanecfg,
            "lanein0": self.lanein0,
            "lanein1": self.lanein1,
            "start_pc": self.start_pc,
            "trap_pc": self.trap_pc,
            "lane_map": {str(k): v for k, v in self.lane_map.items()},
            "stats": {
                "micro_ops_in": self.micro_ops_in,
                "vliw_bundles": self.insn_count,
                "packing_ratio": round(self.packing_ratio, 3),
                "rpt_loops": self.rpt_loops_used,
                "reg_loops": self.reg_loops_used,
                "sram_utilization_pct": round(100.0 * self.insn_count / D.THREAD_CODE, 2),
            },
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CompiledThread":
        if not isinstance(data, dict):
            raise ValueError(f"CompiledThread JSON must be an object, got {type(data).__name__}")
        raw_words = data.get("words32")
        if not isinstance(raw_words, list):
            raise ValueError(f"CompiledThread 'words32' must be a list, got {type(raw_words).__name__}")
        words32 = [int(w, 0) if isinstance(w, str) else int(w) for w in raw_words]
        words_u16: List[int] = []
        for w in words32:
            words_u16.append(w & 0xFFFF)
            words_u16.append((w >> 16) & 0xFFFF)
        stats = data.get("stats", {})
        if not isinstance(stats, dict):
            raise ValueError(f"CompiledThread 'stats' must be an object, got {type(stats).__name__}")
        labels_raw = data.get("labels", {})
        if not isinstance(labels_raw, dict):
            raise ValueError(f"CompiledThread 'labels' must be an object, got {type(labels_raw).__name__}")
        lane_map_raw = data.get("lane_map", {})
        if not isinstance(lane_map_raw, dict):
            raise ValueError(f"CompiledThread 'lane_map' must be an object, got {type(lane_map_raw).__name__}")
        return cls(
            tid=int(data["tid"]),
            role=str(data["role"]),
            words32=words32,
            words_u16=words_u16,
            labels={str(k): int(v) for k, v in labels_raw.items()},
            div=int(data["div"]),
            shift=int(data["shift"]),
            lanecfg=int(data["lanecfg"]),
            lanein0=int(data["lanein0"]),
            lanein1=int(data["lanein1"]),
            start_pc=int(data.get("start_pc", 0)),
            trap_pc=int(data.get("trap_pc", 0)),
            micro_ops_in=int(stats.get("micro_ops_in", len(words32))),
            rpt_loops_used=int(stats.get("rpt_loops", 0)),
            reg_loops_used=int(stats.get("reg_loops", 0)),
            lane_map={int(k): str(v) for k, v in lane_map_raw.items()},
        )


@dataclass
class CompiledProtocol:
    """Unified loadable BRAAVOS v0.2 image produced by the VLIW Protocol Compiler.

    Duck-type compatible with `v02/examples/protocols.py:ProtocolBundle`,
    `v02/sw/rp2350_loader.py:BraavosV02Loader.load_protocol`, and `v02/test/` cocotb loaders.
    """

    name: str
    description: str
    clock_hz: float
    wheel: List[int]
    threads: Dict[int, CompiledThread]
    pinsel: List[Tuple[int, int, int, int]]
    clcs: List[Tuple[int, int, int, int]] = field(default_factory=list)
    tcam_rules: List[Tuple[int, int, int, int]] = field(default_factory=list)
    tcam_ctrl: Optional[int] = None
    crcs: List[Tuple[int, int, int, int]] = field(default_factory=list)
    be_words: List[int] = field(default_factory=list)
    timing_reports: List[TimingReportEntry] = field(default_factory=list)
    clc_summaries: List[str] = field(default_factory=list)
    tcam_summaries: List[str] = field(default_factory=list)
    wheel_rationale: str = ""
    metadata: Dict[str, Any] = field(default_factory=dict)
    # Wave 5 & Wave 7 silicon peripherals + exact CSR write tables
    dplls: List[Dict[str, Any]] = field(default_factory=list)
    xbar_events: Optional[Tuple[int, int]] = None
    dmas: List[Dict[str, Any]] = field(default_factory=list)
    glitch_filter: Optional[Dict[str, Any]] = None
    pair_compare: Optional[int] = None
    auto_fuzzer: Optional[Dict[str, Any]] = None
    ext_csr_writes: List[Tuple[int, int]] = field(default_factory=list)
    csr_writes: List[Tuple[int, int]] = field(default_factory=list)
    ext_summaries: List[str] = field(default_factory=list)

    @property
    def total_vliw_insns(self) -> int:
        return sum(t.insn_count for t in self.threads.values())

    @property
    def total_micro_ops(self) -> int:
        return sum(t.micro_ops_in for t in self.threads.values())

    @property
    def packing_ratio(self) -> float:
        return (self.total_micro_ops / self.total_vliw_insns) if self.total_vliw_insns > 0 else 1.0

    @property
    def thread_mask(self) -> int:
        m = 0
        for tid in self.threads:
            m |= 1 << tid
        return m

    def to_dict(self) -> Dict[str, Any]:
        return {
            "format": "braavos-v0.2-compiled-protocol",
            "version": 2,
            "name": self.name,
            "description": self.description,
            "clock_hz": self.clock_hz,
            "wheel": list(self.wheel),
            "thread_mask": self.thread_mask,
            "threads": {str(tid): tb.to_dict() for tid, tb in sorted(self.threads.items())},
            "pinsel": [list(x) for x in self.pinsel],
            "clcs": [[idx, f"0x{lut:04X}", f"0x{inc:04X}", f"0x{cfg:04X}"] for idx, lut, inc, cfg in self.clcs],
            "tcam_rules": [[r, f"0x{v:04X}", f"0x{m:04X}", f"0x{a:04X}"] for r, v, m, a in self.tcam_rules],
            "tcam_ctrl": f"0x{self.tcam_ctrl:04X}" if self.tcam_ctrl is not None else None,
            "crcs": [[idx, f"0x{cfg:04X}", f"0x{poly:08X}", f"0x{ini:08X}"] for idx, cfg, poly, ini in self.crcs],
            "dplls": list(self.dplls),
            "xbar_events": [f"0x{self.xbar_events[0]:04X}", f"0x{self.xbar_events[1]:04X}"] if self.xbar_events is not None else None,
            "dmas": list(self.dmas),
            "glitch_filter": dict(self.glitch_filter) if self.glitch_filter is not None else None,
            "pair_compare": f"0x{self.pair_compare:04X}" if self.pair_compare is not None else None,
            "auto_fuzzer": dict(self.auto_fuzzer) if self.auto_fuzzer is not None else None,
            "ext_csr_writes": [[f"0x{off:03X}", f"0x{val:04X}"] for off, val in self.ext_csr_writes],
            "csr_writes": [[f"0x{off:03X}", f"0x{val:04X}"] for off, val in self.csr_writes],
            "be_words": list(self.be_words),
            "timing_reports": [
                {
                    "tid": r.tid,
                    "thread": r.thread_name,
                    "target": r.target_desc,
                    "target_hz": r.target_hz,
                    "achieved_hz": r.achieved_hz,
                    "achieved_cycles": r.achieved_cycles,
                    "achieved_ns": round(r.achieved_ns, 3),
                    "error_ns": round(r.error_ns, 3),
                    "error_pct": round(r.error_pct, 4),
                    "status": r.status,
                }
                for r in self.timing_reports
            ],
            "summary": {
                "total_micro_ops": self.total_micro_ops,
                "total_vliw_insns": self.total_vliw_insns,
                "packing_ratio": round(self.packing_ratio, 3),
            },
            "metadata": dict(self.metadata),
        }

    def to_json(self, indent: int = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    def save_json(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.to_json() + "\n")

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CompiledProtocol":
        if not isinstance(data, dict):
            raise ValueError(f"CompiledProtocol JSON must be an object, got {type(data).__name__}")
        raw_threads = data.get("threads")
        if not isinstance(raw_threads, dict):
            raise ValueError(f"CompiledProtocol 'threads' must be a JSON object, got {type(raw_threads).__name__}")
        raw_wheel = data.get("wheel")
        if not isinstance(raw_wheel, list):
            raise ValueError(f"CompiledProtocol 'wheel' must be a JSON list, got {type(raw_wheel).__name__}")
        if "name" not in data:
            raise ValueError("CompiledProtocol JSON missing required field 'name'")

        def _p(v: Any) -> int:
            return int(v, 0) if isinstance(v, str) else int(v)

        threads = {int(k): CompiledThread.from_dict(v) for k, v in raw_threads.items()}
        pinsel = [tuple(int(x) for x in row) for row in data.get("pinsel", [])]
        clcs = [tuple(_p(x) for x in row) for row in data.get("clcs", [])]
        tcam_rules = [tuple(_p(x) for x in row) for row in data.get("tcam_rules", [])]
        tcam_ctrl = _p(data["tcam_ctrl"]) if data.get("tcam_ctrl") is not None else None
        crcs = [tuple(_p(x) for x in row) for row in data.get("crcs", [])]
        be_words = [_p(x) for x in data.get("be_words", [])]
        xbar_raw = data.get("xbar_events")
        xbar_events = (_p(xbar_raw[0]), _p(xbar_raw[1])) if xbar_raw is not None else None
        pair_compare = _p(data["pair_compare"]) if data.get("pair_compare") is not None else None
        ext_csr_writes = [(_p(row[0]), _p(row[1])) for row in data.get("ext_csr_writes", [])]
        csr_writes = [(_p(row[0]), _p(row[1])) for row in data.get("csr_writes", [])]
        return cls(
            name=str(data["name"]),
            description=str(data.get("description", "")),
            clock_hz=float(data.get("clock_hz", 60_000_000.0)),
            wheel=[int(x) for x in data["wheel"]],
            threads=threads,
            pinsel=pinsel,  # type: ignore[arg-type]
            clcs=clcs,      # type: ignore[arg-type]
            tcam_rules=tcam_rules,  # type: ignore[arg-type]
            tcam_ctrl=tcam_ctrl,
            crcs=crcs,      # type: ignore[arg-type]
            be_words=be_words,
            metadata=dict(data.get("metadata", {})),
            dplls=list(data.get("dplls", [])),
            xbar_events=xbar_events,
            dmas=list(data.get("dmas", [])),
            glitch_filter=dict(data["glitch_filter"]) if data.get("glitch_filter") is not None else None,
            pair_compare=pair_compare,
            auto_fuzzer=dict(data["auto_fuzzer"]) if data.get("auto_fuzzer") is not None else None,
            ext_csr_writes=ext_csr_writes,
            csr_writes=csr_writes,
        )

    @classmethod
    def from_json(cls, text: str) -> "CompiledProtocol":
        return cls.from_dict(json.loads(text))

    def format_report(self) -> str:
        """Render a calm, structured Compile & Static-Timing Schedule Report."""
        lines: List[str] = []
        lines.append(f"BRAAVOS v0.2 Protocol Compile Report: {self.name}")
        lines.append("=" * 72)
        lines.append(f"System Clock : {self.clock_hz / 1e6:.3f} MHz ({1e9 / self.clock_hz:.3f} ns/cycle)")
        lines.append(f"TDM Wheel    : {self.wheel} (len={len(self.wheel)}, mask=0b{self.thread_mask:04b})")
        if self.wheel_rationale:
            lines.append(f"Wheel Solver : {self.wheel_rationale}")
        lines.append(
            f"Code Size    : {self.total_micro_ops} micro-ops -> {self.total_vliw_insns} VLIW words "
            f"(packing ratio {self.packing_ratio:.2f}x, {self.total_vliw_insns}/{D.CODE_DEPTH} total SRAM)"
        )
        lines.append("")

        lines.append("Threads:")
        for tid, tb in sorted(self.threads.items()):
            lanes_str = ", ".join(f"L{ln}={pn}" for ln, pn in sorted(tb.lane_map.items()))
            lines.append(
                f"  T{tid} ({tb.role}): {tb.micro_ops_in} micro-ops -> {tb.insn_count}/{D.THREAD_CODE} words "
                f"({tb.packing_ratio:.2f}x), div={tb.div}, step={tb.step_clks} clks "
                f"({tb.step_clks * 1e9 / self.clock_hz:.1f} ns), rpt={tb.rpt_loops_used}, reg_loops={tb.reg_loops_used}"
            )
            lines.append(
                f"      lanes: [{lanes_str}] | shift=0x{tb.shift:03X} lanecfg=0x{tb.lanecfg:04X} "
                f"lanein0=0x{tb.lanein0:04X} lanein1=0x{tb.lanein1:04X} trap_pc={tb.trap_pc}"
            )

        if self.timing_reports:
            lines.append("")
            lines.append("Static Timing Verification (at_rate regions):")
            for r in self.timing_reports:
                lines.append(
                    f"  [{r.status}] T{r.tid} ({r.thread_name}) region#{r.region_id} target={r.target_desc}: "
                    f"{r.achieved_cycles} clks ({r.achieved_ns:.2f} ns, {r.achieved_hz / 1e3:.3f} kHz), "
                    f"skew={r.error_ns:+.2f} ns ({r.error_pct:+.3f}%)"
                )

        if self.clc_summaries:
            lines.append("")
            lines.append("Synthesized Pin-CLC LUT4 Triggers:")
            for s in self.clc_summaries:
                lines.append(f"  {s}")

        if self.tcam_summaries:
            lines.append("")
            lines.append("Synthesized Wildcard TCAM Reflex Rules:")
            for s in self.tcam_summaries:
                lines.append(f"  {s}")

        if self.crcs:
            lines.append("")
            lines.append("Hardware CRC Units:")
            for cidx, cfg, poly, init in self.crcs:
                lines.append(f"  CRC{cidx}: cfg=0x{cfg:04X} poly=0x{poly:08X} init=0x{init:08X}")

        if self.ext_summaries:
            lines.append("")
            lines.append("Wave 5 / Wave 7 Peripherals (DPLL / Ext1 / Ext2 / Ext3 / Pair):")
            for s in self.ext_summaries:
                lines.append(f"  {s}")

        if self.ext_csr_writes:
            lines.append("")
            lines.append("Extension CSR Write Table (offset from 0x8000):")
            for off, val in self.ext_csr_writes:
                lines.append(f"  0x{D.CSR_BASE + off:04X} (+0x{off:03X}) <= 0x{val:04X}")

        lines.append("")
        lines.append("Scheduled VLIW Bundles:")
        for tid, tb in sorted(self.threads.items()):
            lines.append(f"  --- Thread {tid}: {tb.role} ---")
            lines.extend(tb.disassembly)

        if isinstance(self.metadata.get("superopt"), dict):
            so = self.metadata["superopt"]
            sel = so.get("selected_metrics", {})
            lines.append("")
            lines.append("Bounded Adversarial Superoptimizer (--superopt):")
            status = "IMPROVED" if so.get("improved") else "KEPT BASELINE (fail-closed)"
            if so.get("rescued_from_infeasible"):
                status += " [RESCUED FROM BASELINE TIMING ERROR]"
            lines.append(f"  Status     : {status}")
            lines.append(
                f"  Search     : {so.get('candidates_explored', 0)} explored, "
                f"{so.get('candidates_verified', 0)} verified in {so.get('elapsed_ms', 0.0):.1f} ms"
            )
            lines.append(
                f"  Minimax    : drift=+/-{sel.get('min_adversarial_drift_pct', 0.0):.2f}%, "
                f"edge_eye={sel.get('min_edge_jitter_pct_ui', 0.0):.1f}% UI, "
                f"poll_jitter={sel.get('max_polling_jitter_clks', 0)} clks, "
                f"max_err={sel.get('max_rate_err_pct', 0.0):.3f}%, "
                f"duty={sel.get('min_duty_balance', 1.0):.3f}"
            )
            if so.get("rationale"):
                lines.append(f"  Rationale  : {so['rationale']}")

        return "\n".join(lines)


# =============================================================================
# Backend Encoder (Resolve Labels -> 32-bit VLIW Words)
# =============================================================================
def _encode_thread(tir: ThreadIR, st: ScheduledThread, pir: ProtocolIR) -> CompiledThread:
    labels: Dict[str, int] = {}
    bundles: List[VliwBundle] = []

    pc = 0
    for it in st.items:
        if it.kind == "label" and it.label is not None:
            labels[it.label] = pc
        elif it.kind == "bundle" and it.bundle is not None:
            bundles.append(it.bundle)
            pc += 1

    if len(bundles) > D.THREAD_CODE:
        raise ResourceError(
            f"thread '{tir.decl.name}' exceeds {D.THREAD_CODE}-word code SRAM ({len(bundles)} words)",
            tir.decl.loc,
            pir.source,
        )

    words32: List[int] = []
    words_u16: List[int] = []
    labels_by_pc: Dict[int, List[str]] = {}
    for lname, lpc in labels.items():
        if not lname.startswith("__") or lpc == 0:
            labels_by_pc.setdefault(lpc, []).append(lname)

    disasm: List[str] = []
    for idx, b in enumerate(bundles):
        if isinstance(b.imm, str):
            if b.imm not in labels:
                raise SemanticError(f"undefined internal label '{b.imm}' in thread '{tir.decl.name}'", b.loc, pir.source)
            tgt_pc = labels[b.imm]
            if not (0 <= tgt_pc < D.THREAD_CODE):
                raise ResourceError(f"branch target PC {tgt_pc} >= {D.THREAD_CODE}", b.loc, pir.source)
            imm_val = ((b.imm_hi & 0x7) << 7) | (tgt_pc & 0x7F)
        else:
            if b.imm_hi:
                imm_val = ((b.imm_hi & 0x7) << 7) | (int(b.imm) & 0x7F)
            else:
                imm_val = int(b.imm) & 0x3FF

        w = S.encode_vliw(
            tx=S.TX_OP[b.tx],
            rx=S.RX_OP[b.rx],
            oe=S.OE_OP[b.oe],
            ss=S.SS_OP[b.ss],
            crc=S.CRC_OP[b.crc],
            flow=S.FLOW_OP[b.flow],
            dly=b.dly,
            imm=imm_val,
        )
        words32.append(w)
        words_u16.append(w & 0xFFFF)
        words_u16.append((w >> 16) & 0xFFFF)
        disasm.append(_format_bundle_disasm(idx, b, labels_by_pc))

    trap_pc = labels[tir.trap_label] if tir.trap_label is not None else 0
    lane_map = {ln: p.name for ln, p in tir.lanes.lane_to_pin.items()}

    return CompiledThread(
        tid=tir.tid,
        role=tir.decl.name,
        words32=words32,
        words_u16=words_u16,
        labels=labels,
        div=st.div,
        shift=tir.shift,
        lanecfg=tir.lanes.lanecfg,
        lanein0=tir.lanes.lanein0,
        lanein1=tir.lanes.lanein1,
        start_pc=0,
        trap_pc=trap_pc,
        wheel_period=st.wheel_period,
        step_clks=st.step_clks,
        micro_ops_in=st.micro_ops_in,
        rpt_loops_used=st.rpt_loops_used,
        reg_loops_used=st.reg_loops_used,
        dag_edges=st.dag_edges_total,
        lane_map=lane_map,
        disassembly=disasm,
    )


def _assemble_compiled_protocol(
    pir: ProtocolIR,
    filename: str,
    wheel_sol: WheelSolution,
    compiled_threads: Dict[int, CompiledThread],
    timing_reports: List[TimingReportEntry],
) -> CompiledProtocol:
    """Assemble final `CompiledProtocol` image, CSR write table, and summaries."""
    ast = pir.ast
    frontend_syn = pir.frontend
    pinsel: List[Tuple[int, int, int, int]] = []
    for tid in sorted(pir.threads.keys()):
        pinsel.extend(pir.threads[tid].lanes.pinsel)

    clc_tuples = [c.as_tuple() for c in frontend_syn.clcs]
    clc_summaries = [
        f"CLC{c.idx} ({c.name}): LUT=0x{c.lut:04X} IN=0x{c.in_cfg:04X} CFG=0x{c.cfg:04X} "
        f"inputs={list(c.input_names)} sustain={c.sustain}"
        for c in frontend_syn.clcs
    ]
    tcam_tuples = [r.as_tuple() for r in frontend_syn.tcam_rules]
    tcam_summaries = [
        f"Rule{r.rule} ({r.name}): VAL=0x{r.val:04X} MASK=0x{r.mask:04X} ACT=0x{r.act:04X} | {r.summary}"
        for r in frontend_syn.tcam_rules
    ]
    crc_tuples = [c.as_tuple() for c in pir.crcs]

    # Build complete ordered CSR write table (offsets relative to CSR_BASE = 0x8000)
    csr_writes: List[Tuple[int, int]] = []
    tdm_cfg, w0, w1 = D.pack_wheel(wheel_sol.wheel)
    csr_writes.append((D.TDM_WHEEL0, w0 & 0xFFFF))
    csr_writes.append((D.TDM_WHEEL1, w1 & 0xFFFF))
    csr_writes.append((D.TDM_CFG, tdm_cfg & 0xFFFF))

    for tid, tb in sorted(compiled_threads.items()):
        tbase = tid << 5
        pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
        csr_writes.append((tbase + D.T_PC_CFG, pc_cfg))
        csr_writes.append((tbase + D.T_DIV, tb.div & 0xFFFF))
        csr_writes.append((tbase + D.T_SHIFT, tb.shift & 0xFFFF))
        csr_writes.append((tbase + D.T_LANECFG, tb.lanecfg & 0xFFFF))
        csr_writes.append((tbase + D.T_LANEIN0, tb.lanein0 & 0xFFFF))
        csr_writes.append((tbase + D.T_LANEIN1, tb.lanein1 & 0xFFFF))

    for pin_idx, en, tid, lane in pinsel:
        csr_writes.append((D.PINSEL_BASE + pin_idx, D.pinsel_val(en, tid, lane)))

    for crc_idx, cfg, poly, init in crc_tuples:
        cbase = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
        csr_writes.extend(
            [
                (cbase + 0, cfg & 0xFFFF),
                (cbase + 1, poly & 0xFFFF),
                (cbase + 2, (poly >> 16) & 0xFFFF),
                (cbase + 3, init & 0xFFFF),
                (cbase + 4, (init >> 16) & 0xFFFF),
                (cbase + 5, init & 0xFFFF),
                (cbase + 6, (init >> 16) & 0xFFFF),
            ]
        )

    for idx, lut, in_cfg, cfg in clc_tuples:
        cbase = D.CLC_BASE + idx * D.CLC_STRIDE
        csr_writes.extend(
            [
                (cbase + 0, lut & 0xFFFF),
                (cbase + 1, in_cfg & 0xFFFF),
                (cbase + 2, cfg & 0xFFFF),
            ]
        )

    for rule, val, mask, act in tcam_tuples:
        tbase = D.TCAM_BASE + rule * D.TCAM_STRIDE
        csr_writes.extend(
            [
                (tbase + 0, val & 0xFFFF),
                (tbase + 1, mask & 0xFFFF),
                (tbase + 2, act & 0xFFFF),
            ]
        )
    if frontend_syn.tcam_ctrl is not None:
        csr_writes.append((D.TCAM_CTRL, frontend_syn.tcam_ctrl & 0xFFFF))

    csr_writes.extend(pir.ext_csr_writes)

    ext_summaries: List[str] = []
    if pir.glitch_filter is not None:
        ext_summaries.append(f"Ext1 Glitch Filter: {pir.glitch_filter.summary}")
    if pir.event_xbar is not None:
        ext_summaries.append(
            f"Ext2 Event Crossbar (ROUTE=0x{pir.event_xbar.route:04X}, CTRL=0x{pir.event_xbar.ctrl:04X}): "
            + "; ".join(pir.event_xbar.rules_summary)
        )
    for dm in pir.dmas:
        ext_summaries.append(dm.summary)
    if pir.auto_fuzzer is not None:
        ext_summaries.append(pir.auto_fuzzer.summary)
    for dp in pir.dplls:
        ext_summaries.append(dp.summary)
    if pir.pair_compare is not None:
        ext_summaries.append(pir.pair_compare.summary)

    meta: Dict[str, Any] = {
        "clock_hz": ast.clock_hz,
        "bitrate_hz": ast.bitrate_hz,
        "bit_time_ns": ast.bit_time_ns,
        "wheel_score_err_ns": wheel_sol.score_error_ns,
    }
    if timing_reports:
        meta["clocks_per_bit"] = timing_reports[0].achieved_cycles
        meta["achieved_hz"] = timing_reports[0].achieved_hz

    return CompiledProtocol(
        name=ast.name,
        description=f"Compiled from {filename} ({len(compiled_threads)} thread(s), wheel={wheel_sol.wheel})",
        clock_hz=ast.clock_hz,
        wheel=wheel_sol.wheel,
        threads=compiled_threads,
        pinsel=pinsel,
        clcs=clc_tuples,
        tcam_rules=tcam_tuples,
        tcam_ctrl=frontend_syn.tcam_ctrl,
        crcs=crc_tuples,
        be_words=[],
        timing_reports=timing_reports,
        clc_summaries=clc_summaries,
        tcam_summaries=tcam_summaries,
        wheel_rationale=wheel_sol.rationale,
        metadata=meta,
        dplls=[d.to_dict() for d in pir.dplls],
        xbar_events=(pir.event_xbar.route, pir.event_xbar.ctrl) if pir.event_xbar is not None else None,
        dmas=[dm.to_dict() for dm in pir.dmas],
        glitch_filter=pir.glitch_filter.to_dict() if pir.glitch_filter is not None else None,
        pair_compare=pir.pair_compare.ctrl if pir.pair_compare is not None else None,
        auto_fuzzer=pir.auto_fuzzer.to_dict() if pir.auto_fuzzer is not None else None,
        ext_csr_writes=list(pir.ext_csr_writes),
        csr_writes=csr_writes,
        ext_summaries=ext_summaries,
    )


# =============================================================================
# Top-Level Compiler Driver (All 5 Passes + Opt-In Bounded Superoptimizer)
# =============================================================================
def compile_protocol(
    source: str,
    filename: str = "<input>",
    bitrate_override: Optional[float] = None,
    clock_override: Optional[float] = None,
    wheel_override: Optional[List[int]] = None,
    strict_rate_tol_pct: Optional[float] = None,
    superopt: bool = False,
    superopt_config: Optional[Any] = None,
) -> CompiledProtocol:
    """Compile `.bproto` protocol source through all 5 passes into a verified `CompiledProtocol`.

    When `superopt=True` (opt-in `--superopt`), runs the Bounded Adversarial VLIW Superoptimizer
    to maximize worst-case adversarial timing robustness and multi-thread concurrency while
    guaranteeing exact functional equivalence, Dual-Bound/OD safety, Z3 formal verification,
    and whole-chip RTC admission. Default (`superopt=False`) is 100% unchanged.
    """
    # Frontend: Lex & Parse -> AST
    ast = parse_bproto(source, filename=filename)
    if clock_override is not None:
        if isinstance(clock_override, bool) or not isinstance(clock_override, (int, float)):
            raise SemanticError(
                f"invalid clock_override {clock_override!r}: expected positive finite number",
                ast.loc,
                source,
            )
        clk = float(clock_override)
        if not math.isfinite(clk) or clk <= 0.0:
            raise SemanticError(
                f"invalid clock_override {clock_override!r}: must be finite and > 0",
                ast.loc,
                source,
            )
        ast.clock_hz = clk
    if not math.isfinite(ast.clock_hz) or ast.clock_hz <= 0.0:
        raise SemanticError(
            f"invalid system clock {ast.clock_hz!r} Hz: must be finite and > 0",
            ast.loc,
            source,
        )
    if bitrate_override is not None:
        if isinstance(bitrate_override, bool) or not isinstance(bitrate_override, (int, float)):
            raise SemanticError(
                f"invalid bitrate_override {bitrate_override!r}: expected positive finite number",
                ast.loc,
                source,
            )
        br = float(bitrate_override)
        if not math.isfinite(br) or br <= 0.0:
            raise SemanticError(
                f"invalid bitrate_override {bitrate_override!r}: must be finite and > 0",
                ast.loc,
                source,
            )
        ast.bitrate_hz = br
        ast.bit_time_ns = 1e9 / ast.bitrate_hz
    if ast.bitrate_hz is not None:
        if not math.isfinite(ast.bitrate_hz) or ast.bitrate_hz <= 0.0:
            raise SemanticError(
                f"invalid bitrate {ast.bitrate_hz!r} Hz: must be finite and > 0",
                ast.loc,
                source,
            )
        if ast.bitrate_hz > ast.clock_hz + 1e-6:
            raise TimingError(
                f"protocol bitrate {ast.bitrate_hz:g} Hz exceeds system clock {ast.clock_hz:g} Hz",
                ast.loc,
                source,
            )

    # Validate pins & assign deterministic thread IDs 0..3
    pins = validate_pins(ast, source)
    thread_ids: Dict[str, int] = {}
    for idx, td in enumerate(ast.threads):
        if td.name in thread_ids:
            raise SemanticError(f"duplicate thread name '{td.name}'", td.loc, source)
        thread_ids[td.name] = idx

    # Pass 5: Synthesize Pin-CLC LUT4 triggers & Wildcard TCAM reflex rules
    frontend_syn: FrontEndSynthesis = synthesize_frontend(ast, pins, thread_ids, source)

    # Pass 1: Lower structured AST to Micro-Op Basic-Block IR & allocate lanes
    pir: ProtocolIR = lower_protocol(ast, frontend_syn, pins, thread_ids, source)

    def _run_baseline() -> Tuple[CompiledProtocol, Dict[int, ScheduledThread]]:
        wheel_sol: WheelSolution = solve_tdm_wheel(
            pir,
            wheel_override=wheel_override,
            strict_rate_tol_pct=strict_rate_tol_pct,
        )
        sched: Dict[int, ScheduledThread] = {}
        for tid, tir in sorted(pir.threads.items()):
            sched[tid] = schedule_thread(tir, wheel_sol, ast.clock_hz, ast.bitrate_hz)
        treps = verify_protocol(pir, sched, strict_rate_tol_pct=strict_rate_tol_pct)
        cthreads: Dict[int, CompiledThread] = {}
        for tid in sorted(pir.threads.keys()):
            cthreads[tid] = _encode_thread(pir.threads[tid], sched[tid], pir)
        comp = _assemble_compiled_protocol(pir, filename, wheel_sol, cthreads, treps)
        return comp, sched

    if not superopt:
        compiled, _ = _run_baseline()
        return compiled

    # Opt-in `--superopt`: run baseline first (catching TimingError so superopt can rescue
    # baseline-infeasible schedules), then invoke Bounded Adversarial VLIW Superoptimizer.
    from .superopt import superopt_protocol

    base_compiled: Optional[CompiledProtocol] = None
    base_sched: Optional[Dict[int, ScheduledThread]] = None
    base_err: Optional[str] = None
    try:
        base_compiled, base_sched = _run_baseline()
    except TimingError as exc:
        base_err = str(exc)

    chosen, _report = superopt_protocol(
        pir,
        filename=filename,
        wheel_override=wheel_override,
        strict_rate_tol_pct=strict_rate_tol_pct,
        baseline_compiled=base_compiled,
        baseline_scheduled=base_sched,
        baseline_error=base_err,
        config=superopt_config,
        build_compiled_fn=_assemble_compiled_protocol,
        encode_thread_fn=_encode_thread,
    )
    return chosen


def compile_file(
    path: str,
    bitrate_override: Optional[float] = None,
    clock_override: Optional[float] = None,
    wheel_override: Optional[List[int]] = None,
    strict_rate_tol_pct: Optional[float] = None,
    superopt: bool = False,
    superopt_config: Optional[Any] = None,
) -> CompiledProtocol:
    """Read and compile a `.bproto` file from disk."""
    with open(path, "r", encoding="utf-8") as f:
        source = f.read()
    return compile_protocol(
        source,
        filename=os.path.basename(path),
        bitrate_override=bitrate_override,
        clock_override=clock_override,
        wheel_override=wheel_override,
        strict_rate_tol_pct=strict_rate_tol_pct,
        superopt=superopt,
        superopt_config=superopt_config,
    )
