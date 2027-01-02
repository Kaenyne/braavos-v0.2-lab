"""
BRAAVOS v0.2 VLIW Protocol Compiler — Unified Image Backend & Top-Level Pipeline.

Emits a self-contained `CompiledProtocol` directly compatible with:
  - `v02/sw/rp2350_loader.py` (`BraavosV02Loader.load_protocol(compiled)`)
  - `v02/test/` cocotb loaders (`V02Host.load_bundle(compiled)`)
  - JSON load images (`to_json()` / `from_json()`)
  - Human-readable Compile & Static-Timing Schedule Reports (`format_report()`)
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
import json
import math
import os
import sys
import tempfile
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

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
from .frontend import (
    MAX_BIT_TIME_NS,
    MAX_CLOCK_HZ,
    MAX_CYCLE_COUNT,
    MIN_CLOCK_HZ,
    parse_bproto,
)
from .ir import (
    ProtocolIR,
    ThreadIR,
    compute_execution_image_digest,
    compute_hw_od_mask_from_csr_writes,
    lower_protocol,
    validate_pins,
)
from .lut_synth import FrontEndSynthesis, synthesize_frontend
from .scheduler import (
    ScheduledThread,
    VliwBundle,
    WheelSolution,
    schedule_thread,
    solve_tdm_wheel,
    validate_wheel,
    wheel_gap_stats,
)
from .timing_verifier import TimingReportEntry, verify_protocol


# Schema identity & strict validation constants
SCHEMA_FORMAT = "braavos-v0.2-compiled-protocol"
SCHEMA_VERSION = 2
RELEASE_PROFILE = "v0.4.1"
_MAX_CSR_OFFSET = 0x1FF

# H1: Strict extension/peripheral CSR allowlist and legal 16-bit write masks.
# Explicitly excludes G_CTRL (0x080), G_ID (0x081), PINSEL* (0x082..0x08F),
# CRC0/1 (0x090..0x0AF), MB/IRQ/BE/TDM/TMR/TCAP/PIN_OBS (0x0B0..0x0BF),
# CLC (0x0C0..0x0CF), TCAM (0x0D0..0x0E9), FIFO_DROP_STAT/HW_REV (0x0F8/0x0FA),
# all per-thread CSRs (0x000..0x07F), and all read-only status registers.
_ALLOWED_EXT_CSR_MASKS: Dict[int, int] = {
    D.PIN_OD_MASK: 0x00FF,
    D.LA_CTRL: 0x007F,
    D.LA_TRIG: 0xFFFF,
    D.EXT1_BYPASS: 0x1FFF,
    D.EXT1_MAJ3_EN: 0x1FFF,
    D.EXT1_DEGL_EN: 0x1FFF,
    D.EXT1_THRESH0: 0x7FFF,
    D.EXT1_THRESH1: 0x7FFF,
    D.EXT1_THRESH2: 0x01FF,
    D.EXT1_GLITCH_CNT: 0x0000,
    D.EXT1_GLITCH_FLG: 0x1FFF,
    D.EXT2_XBAR_ROUTE: 0xFFFF,
    D.EXT2_XBAR_CTRL: 0xFFFF,
    D.EXT2_DMA_CTRL: 0x0FFF,
    D.EXT2_DMA_BASE: 0x01FF,
    D.EXT2_DMA_LEN: 0x03FF,
    D.EXT2_DMA1_CTRL: 0x0FFF,
    D.EXT2_DMA1_BASE: 0x01FF,
    D.EXT2_DMA1_LEN: 0x03FF,
    D.EXT3_CTRL: 0xFFFF,
    D.EXT3_TRIG_MASK: 0x03FF,
    D.EXT3_PIN_MASK: 0xFFFF,
    D.EXT3_DELAY: 0xFFFF,
    D.EXT3_WIDTH: 0xFFFF,
    D.DPLL0_CTRL: 0xFFFF,
    D.DPLL0_STEP: 0xFFFF,
    D.DPLL0_PINS: 0xFFFF,
    D.DPLL0_PHASE: 0xFFFF,
    D.DPLL0_TRIM: 0xFFFF,
    D.DPLL0_NUDGE: 0xFFFF,
    D.DPLL1_CTRL: 0xFFFF,
    D.DPLL1_STEP: 0xFFFF,
    D.DPLL1_PINS: 0xFFFF,
    D.DPLL1_PHASE: 0xFFFF,
    D.DPLL1_TRIM: 0xFFFF,
    D.DPLL1_NUDGE: 0xFFFF,
    D.PAIR_CTRL: 0xFFFF,
}

# Reverse lookup tables for crisp disassembly in the compile report
_JFLAG_REV = {v: k.replace("JF_", "") for k, v in S.JFLAG_COND.items()}
_WAIT_REV = {v: k.replace("WM_", "") for k, v in S.WAIT_MODE.items()}


def _describe_forbidden_ext_csr(off: int) -> str:
    if 0x000 <= off <= 0x07F:
        return f"per-thread CSR 0x{off:03X} (0x000..0x07F reserved for typed thread configuration)"
    if off == D.G_CTRL:
        return f"G_CTRL (0x{off:03X}, reserved for execution control — forbidden in ext_csr_writes)"
    if off == D.G_ID:
        return f"G_ID (0x{off:03X}, read-only chip ID)"
    if D.PINSEL_BASE <= off < D.PINSEL_BASE + D.NUM_OUT_PINS:
        return f"PINSEL[{off - D.PINSEL_BASE}] (0x{off:03X}, reserved for typed pinsel table)"
    if off in (D.TDM_CFG, D.TDM_WHEEL0, D.TDM_WHEEL1):
        return f"TDM wheel CSR 0x{off:03X} (reserved for typed wheel configuration)"
    if 0x090 <= off <= 0x0AF:
        return f"CRC CSR 0x{off:03X} (reserved for typed crcs table)"
    if 0x0C0 <= off <= 0x0CF:
        return f"CLC CSR 0x{off:03X} (reserved for typed clcs table)"
    if 0x0D0 <= off <= 0x0E9:
        return f"TCAM CSR 0x{off:03X} (reserved for typed tcam_rules/tcam_ctrl)"
    return f"CSR 0x{off:03X} (not an allowed extension configuration register)"


def _validate_ext_csr_allowlist(ext_csr_writes: Sequence[Tuple[int, int]]) -> None:
    """Validate every write in `ext_csr_writes` against the H1 allowlist and legal bit masks."""
    for idx, (off, val) in enumerate(ext_csr_writes):
        if off not in _ALLOWED_EXT_CSR_MASKS:
            raise ValueError(
                f"ext_csr_writes[{idx}]: forbidden write to {_describe_forbidden_ext_csr(off)}"
            )
        mask = _ALLOWED_EXT_CSR_MASKS[off]
        if val & ~mask:
            raise ValueError(
                f"ext_csr_writes[{idx}]: value 0x{val:04X} at CSR 0x{off:03X} sets illegal bits "
                f"outside legal mask 0x{mask:04X}"
            )


def _derive_expected_la_ctrl_from_metadata(metadata: Dict[str, Any]) -> Optional[int]:
    """Return expected LA_CTRL arm word if `metadata` declares Lockstep Twins LA arming."""
    lt = metadata.get("lockstep_twins")
    if isinstance(lt, dict) and lt.get("enabled") and lt.get("arm_la"):
        la_mode_4ch = bool(lt.get("la_mode_4ch", False))
        return (1 << 0) | ((1 << 2) if la_mode_4ch else 0) | (1 << 3) | (1 << 4)
    return None


def _build_expected_ext_csr_writes(
    *,
    pin_od_mask: int,
    glitch_filter: Optional[Dict[str, Any]],
    xbar_events: Optional[Tuple[int, int]],
    dmas: Sequence[Dict[str, Any]],
    auto_fuzzer: Optional[Dict[str, Any]],
    dplls: Sequence[Dict[str, Any]],
    pair_compare: Optional[int],
    la_ctrl_word: Optional[int] = None,
) -> List[Tuple[int, int]]:
    """Deterministically derive required `ext_csr_writes` from typed peripheral descriptors (H2)."""
    expected: List[Tuple[int, int]] = []
    if pin_od_mask != 0:
        expected.append((D.PIN_OD_MASK, pin_od_mask & 0xFF))

    if glitch_filter is not None:
        for req in ("thresh0", "thresh1", "thresh2", "maj3_en", "degl_en", "bypass"):
            if req not in glitch_filter:
                raise ValueError(f"glitch_filter missing required field {req!r}")
        expected.extend(
            [
                (D.EXT1_THRESH0, _strict_int(glitch_filter["thresh0"], "glitch_filter.thresh0", allow_hex_str=True, min_val=0, max_val=0x7FFF)),
                (D.EXT1_THRESH1, _strict_int(glitch_filter["thresh1"], "glitch_filter.thresh1", allow_hex_str=True, min_val=0, max_val=0x7FFF)),
                (D.EXT1_THRESH2, _strict_int(glitch_filter["thresh2"], "glitch_filter.thresh2", allow_hex_str=True, min_val=0, max_val=0x01FF)),
                (D.EXT1_MAJ3_EN, _strict_int(glitch_filter["maj3_en"], "glitch_filter.maj3_en", allow_hex_str=True, min_val=0, max_val=0x1FFF)),
                (D.EXT1_DEGL_EN, _strict_int(glitch_filter["degl_en"], "glitch_filter.degl_en", allow_hex_str=True, min_val=0, max_val=0x1FFF)),
                (D.EXT1_BYPASS, _strict_int(glitch_filter["bypass"], "glitch_filter.bypass", allow_hex_str=True, min_val=0, max_val=0x1FFF)),
                (D.EXT1_GLITCH_CNT, 0),
                (D.EXT1_GLITCH_FLG, 0x1FFF),
            ]
        )

    if xbar_events is not None:
        expected.append((D.EXT2_XBAR_ROUTE, xbar_events[0] & 0xFFFF))
        expected.append((D.EXT2_XBAR_CTRL, xbar_events[1] & 0xFFFF))

    for idx, dm in enumerate(dmas):
        for req in ("channel", "base", "length", "ctrl"):
            if req not in dm:
                raise ValueError(f"dmas[{idx}] missing required field {req!r}")
        ch = _strict_int(dm["channel"], f"dmas[{idx}].channel", min_val=0, max_val=1)
        base = _strict_int(dm["base"], f"dmas[{idx}].base", min_val=0, max_val=511)
        length = _strict_int(dm["length"], f"dmas[{idx}].length", min_val=0, max_val=512)
        ctrl = _strict_int(dm["ctrl"], f"dmas[{idx}].ctrl", allow_hex_str=True, min_val=0, max_val=0x0FFF)
        if ch == 0:
            expected.extend([(D.EXT2_DMA_BASE, base & 0x1FF), (D.EXT2_DMA_LEN, length & 0x3FF), (D.EXT2_DMA_CTRL, ctrl)])
        else:
            expected.extend([(D.EXT2_DMA1_BASE, base & 0x1FF), (D.EXT2_DMA1_LEN, length & 0x3FF), (D.EXT2_DMA1_CTRL, ctrl)])

    if auto_fuzzer is not None:
        for req in ("trig_mask", "pin_mask", "delay", "width", "ctrl"):
            if req not in auto_fuzzer:
                raise ValueError(f"auto_fuzzer missing required field {req!r}")
        expected.extend(
            [
                (D.EXT3_TRIG_MASK, _strict_int(auto_fuzzer["trig_mask"], "auto_fuzzer.trig_mask", allow_hex_str=True, min_val=0, max_val=0x03FF)),
                (D.EXT3_PIN_MASK, _strict_int(auto_fuzzer["pin_mask"], "auto_fuzzer.pin_mask", allow_hex_str=True, min_val=0, max_val=0xFFFF)),
                (D.EXT3_DELAY, _strict_int(auto_fuzzer["delay"], "auto_fuzzer.delay", allow_hex_str=True, min_val=0, max_val=0xFFFF)),
                (D.EXT3_WIDTH, _strict_int(auto_fuzzer["width"], "auto_fuzzer.width", allow_hex_str=True, min_val=0, max_val=0xFFFF)),
                (D.EXT3_CTRL, _strict_int(auto_fuzzer["ctrl"], "auto_fuzzer.ctrl", allow_hex_str=True, min_val=0, max_val=0xFFFF)),
            ]
        )

    for idx, dp in enumerate(dplls):
        for req in ("unit", "step", "pins", "ctrl"):
            if req not in dp:
                raise ValueError(f"dplls[{idx}] missing required field {req!r}")
        u = _strict_int(dp["unit"], f"dplls[{idx}].unit", min_val=0, max_val=1)
        step = _strict_int(dp["step"], f"dplls[{idx}].step", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        pins = _strict_int(dp["pins"], f"dplls[{idx}].pins", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        ctrl = _strict_int(dp["ctrl"], f"dplls[{idx}].ctrl", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        phase = (
            _strict_int(dp["phase"], f"dplls[{idx}].phase", allow_hex_str=True, min_val=0, max_val=0xFFFF)
            if "phase" in dp
            else 0
        )
        dbase = D.DPLL_BASE + u * D.DPLL_STRIDE
        expected.append((dbase + 1, step))
        expected.append((dbase + 2, pins))
        if phase != 0:
            expected.append((dbase + 3, phase))
        expected.append((dbase + 0, ctrl))

    if pair_compare is not None:
        expected.append((D.PAIR_CTRL, pair_compare & 0xFFFF))

    if la_ctrl_word is not None:
        expected.append((D.LA_CTRL, la_ctrl_word & 0x007F))

    return expected


def _normalize_dpll_benign_writes(
    ext_csr_writes: Sequence[Tuple[int, int]],
    dplls: Sequence[Dict[str, Any]],
) -> List[Tuple[int, int]]:
    """Strip benign explicit DPLL phase=0 or leading ctrl=0 reset writes only for declared DPLL units."""
    zero_phase_bases: set[int] = set()
    declared_bases: set[int] = set()
    for dp in dplls:
        u = int(dp["unit"])
        dbase = D.DPLL_BASE + u * D.DPLL_STRIDE
        declared_bases.add(dbase)
        phase = _strict_int(dp.get("phase", 0), "dpll.phase", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        if phase == 0:
            zero_phase_bases.add(dbase)

    writes = list(ext_csr_writes)
    out: List[Tuple[int, int]] = []
    i = 0
    while i < len(writes):
        off, val = writes[i]
        # Allow explicit (DPLL_PHASE, 0) immediately after (DPLL_PINS, ...) when phase == 0
        if (off - 3) in zero_phase_bases and val == 0 and out and out[-1][0] == off - 1:
            i += 1
            continue
        # Allow leading (DPLL_CTRL, 0) reset immediately before (DPLL_STEP, ...)
        if off in declared_bases and val == 0 and (i + 1) < len(writes) and writes[i + 1][0] == off + 1:
            i += 1
            continue
        out.append((off, val))
        i += 1
    return out


def _compute_expected_thread_timing(wheel: Sequence[int], tid: int, div: int) -> Tuple[int, int]:
    """Return exact `(expected_wheel_period, expected_step_clks)` for thread `tid` on `wheel` (M14)."""
    d_min, d_max, gaps = wheel_gap_stats(wheel, tid)
    expected_wp = d_min if d_min == d_max else max(1, len(wheel) // len(gaps))
    if d_min == d_max:
        expected_step = d_min * (1 + div)
    else:
        d_avg = len(wheel) / float(len(gaps))
        expected_step = max(1, int(round(d_avg * (1 + div))))
    return expected_wp, expected_step


def _collect_trap_enabled_tids(
    threads: Dict[int, "CompiledThread"],
    tcam_rules: Sequence[Tuple[int, int, int, int]],
    xbar_events: Optional[Tuple[int, int]],
) -> set[int]:
    """Return all thread IDs whose `trap_pc` is armed by CLC, TCAM, or Ext2 XBAR (M13)."""
    armed: set[int] = set()
    for tid, tb in threads.items():
        if (tb.lanecfg >> 12) & 0xF:
            armed.add(tid)
    for _rule, _val, _mask, act in tcam_rules:
        en = (act >> 15) & 1
        trap_en = (act >> 11) & 1
        trap_tid = (act >> 12) & 0x3
        if en and trap_en:
            armed.add(trap_tid)
    if xbar_events is not None:
        route, ctrl = xbar_events
        for dst_tid in range(D.NUM_THREADS):
            if ((route >> (dst_tid * 4)) & 0xF) != 0 and ((ctrl >> (4 + dst_tid * 2)) & 0x3) == D.EXT2_ACT_TRAP:
                armed.add(dst_tid)
    return armed


def _validate_thread_pcs(
    threads: Dict[int, "CompiledThread"],
    tcam_rules: Sequence[Tuple[int, int, int, int]],
    xbar_events: Optional[Tuple[int, int]],
) -> None:
    """Validate that every `start_pc` and enabled/non-zero `trap_pc` points into initialized words (M13)."""
    armed_traps = _collect_trap_enabled_tids(threads, tcam_rules, xbar_events)
    for tid in sorted(armed_traps):
        if tid not in threads:
            raise ValueError(f"enabled trap targets undefined thread T{tid}")
    for tid, tb in sorted(threads.items()):
        n_words = len(tb.words32)
        if n_words == 0:
            if tb.start_pc != 0:
                raise ValueError(f"thread[{tid}].start_pc ({tb.start_pc}) invalid for empty program")
            if tb.trap_pc != 0 or tid in armed_traps:
                raise ValueError(f"thread[{tid}].trap_pc ({tb.trap_pc}) invalid for empty program")
            continue
        if not (0 <= tb.start_pc < n_words):
            raise ValueError(
                f"thread[{tid}].start_pc ({tb.start_pc}) outside initialized program range [0, {n_words})"
            )
        if (tb.trap_pc != 0 or tid in armed_traps) and not (0 <= tb.trap_pc < n_words):
            raise ValueError(
                f"thread[{tid}].trap_pc ({tb.trap_pc}) outside initialized program range [0, {n_words})"
            )


def _reject_json_constant(token: str) -> Any:
    raise ValueError(f"non-finite JSON numeric constant {token!r} is not allowed")


def _no_dup_json_keys(pairs: List[Tuple[str, Any]]) -> Dict[str, Any]:
    obj: Dict[str, Any] = {}
    for k, v in pairs:
        if k in obj:
            raise ValueError(f"duplicate JSON object key {k!r}")
        obj[k] = v
    return obj


def _validate_finite_json_tree(obj: Any, path: str = "$") -> None:
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise ValueError(f"non-finite float at {path}: {obj!r}")
    elif isinstance(obj, dict):
        for k, v in obj.items():
            _validate_finite_json_tree(v, f"{path}.{k}")
    elif isinstance(obj, (list, tuple)):
        for i, v in enumerate(obj):
            _validate_finite_json_tree(v, f"{path}[{i}]")


def _strict_int(
    v: Any,
    field_name: str,
    *,
    allow_hex_str: bool = False,
    min_val: Optional[int] = None,
    max_val: Optional[int] = None,
) -> int:
    if isinstance(v, bool):
        raise ValueError(f"{field_name}: expected integer, got bool ({v!r})")
    if isinstance(v, float):
        raise ValueError(f"{field_name}: expected integer, got float ({v!r})")
    if isinstance(v, int):
        out = v
    elif allow_hex_str and isinstance(v, str):
        s = v.strip()
        if not s:
            raise ValueError(f"{field_name}: expected integer string, got empty string")
        try:
            out = int(s, 0)
        except ValueError as exc:
            raise ValueError(f"{field_name}: invalid integer string {v!r}") from exc
    else:
        raise ValueError(f"{field_name}: expected integer, got {type(v).__name__} ({v!r})")
    if min_val is not None and out < min_val:
        raise ValueError(f"{field_name}: value {out} < minimum {min_val}")
    if max_val is not None and out > max_val:
        raise ValueError(f"{field_name}: value {out} > maximum {max_val}")
    return out


def _strict_float(
    v: Any,
    field_name: str,
    *,
    positive: bool = False,
    non_negative: bool = False,
) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise ValueError(f"{field_name}: expected finite number, got {type(v).__name__} ({v!r})")
    out = float(v)
    if not math.isfinite(out):
        raise ValueError(f"{field_name}: non-finite number {v!r} is not allowed")
    if positive and out <= 0.0:
        raise ValueError(f"{field_name}: must be > 0, got {out!r}")
    if non_negative and out < 0.0:
        raise ValueError(f"{field_name}: must be >= 0, got {out!r}")
    return out


def _strict_bool(v: Any, field_name: str) -> bool:
    if not isinstance(v, bool):
        raise ValueError(f"{field_name}: expected bool, got {type(v).__name__} ({v!r})")
    return v


def _strict_str(v: Any, field_name: str, *, non_empty: bool = False) -> str:
    if not isinstance(v, str):
        raise ValueError(f"{field_name}: expected str, got {type(v).__name__} ({v!r})")
    if non_empty and not v.strip():
        raise ValueError(f"{field_name}: must be a non-empty string")
    return v


def _parse_int_key(k: Any, field_name: str, min_val: int, max_val: int) -> int:
    if isinstance(k, bool):
        raise ValueError(f"{field_name}: key cannot be bool ({k!r})")
    if isinstance(k, int):
        out = k
    elif isinstance(k, str):
        if not k or not k.isdigit():
            raise ValueError(f"{field_name}: expected canonical base-10 integer key, got {k!r}")
        out = int(k, 10)
    else:
        raise ValueError(f"{field_name}: expected integer key, got {type(k).__name__} ({k!r})")
    if not (min_val <= out <= max_val):
        raise ValueError(f"{field_name}: key {out} out of range [{min_val}, {max_val}]")
    return out


def _timing_report_to_dict(r: TimingReportEntry) -> Dict[str, Any]:
    return {
        "tid": r.tid,
        "thread": r.thread_name,
        "region_id": r.region_id,
        "target": r.target_desc,
        "target_hz": r.target_hz,
        "target_ns": r.target_ns,
        "target_cycles": r.target_cycles,
        "achieved_cycles": r.achieved_cycles,
        "achieved_ns": r.achieved_ns,
        "achieved_hz": r.achieved_hz,
        "error_ns": r.error_ns,
        "error_pct": r.error_pct,
        "status": r.status,
        "d_min": r.d_min,
        "d_max": r.d_max,
        "min_path_cycles": r.min_path_cycles,
        "worst_case_cycles": r.worst_case_cycles,
        "edge_max_ns": r.edge_max_ns,
        "wheel_jitter_ns": r.wheel_jitter_ns,
        "two_sided_ok": r.two_sided_ok,
        "warning": r.warning,
    }


def _timing_report_from_dict(raw: Any, idx: int, clock_hz: float) -> TimingReportEntry:
    pfx = f"timing_reports[{idx}]"
    if not isinstance(raw, dict):
        raise ValueError(f"{pfx}: expected object, got {type(raw).__name__}")
    tid = _strict_int(raw.get("tid"), f"{pfx}.tid", min_val=0, max_val=D.NUM_THREADS - 1)
    thread_val = raw["thread"] if "thread" in raw else raw.get("thread_name")
    thread_name = _strict_str(thread_val, f"{pfx}.thread", non_empty=True)
    region_id = _strict_int(raw.get("region_id", 0), f"{pfx}.region_id", min_val=0)
    target_val = raw["target"] if "target" in raw else raw.get("target_desc")
    target_desc = _strict_str(target_val, f"{pfx}.target", non_empty=True)
    target_hz = _strict_float(raw.get("target_hz"), f"{pfx}.target_hz", positive=True)
    target_ns = (
        _strict_float(raw["target_ns"], f"{pfx}.target_ns", positive=True)
        if "target_ns" in raw
        else (1e9 / target_hz)
    )
    target_cycles = (
        _strict_float(raw["target_cycles"], f"{pfx}.target_cycles", non_negative=True)
        if "target_cycles" in raw
        else (clock_hz / target_hz)
    )
    achieved_cycles = _strict_int(raw.get("achieved_cycles"), f"{pfx}.achieved_cycles", min_val=0)
    achieved_ns = _strict_float(raw.get("achieved_ns"), f"{pfx}.achieved_ns", non_negative=True)
    achieved_hz = _strict_float(raw.get("achieved_hz"), f"{pfx}.achieved_hz", non_negative=True)
    error_ns = _strict_float(raw.get("error_ns"), f"{pfx}.error_ns")
    error_pct = _strict_float(raw.get("error_pct"), f"{pfx}.error_pct")
    status = _strict_str(raw.get("status", "PASS"), f"{pfx}.status", non_empty=True)
    d_min = _strict_int(raw.get("d_min", 0), f"{pfx}.d_min", min_val=0)
    d_max = _strict_int(raw.get("d_max", 0), f"{pfx}.d_max", min_val=0)
    min_path_cycles = _strict_int(raw.get("min_path_cycles", 0), f"{pfx}.min_path_cycles", min_val=0)
    worst_case_cycles = _strict_int(raw.get("worst_case_cycles", 0), f"{pfx}.worst_case_cycles", min_val=0)
    edge_max_ns = _strict_float(raw.get("edge_max_ns", 0.0), f"{pfx}.edge_max_ns", non_negative=True)
    wheel_jitter_ns = _strict_float(raw.get("wheel_jitter_ns", 0.0), f"{pfx}.wheel_jitter_ns", non_negative=True)
    two_sided_ok = _strict_bool(raw.get("two_sided_ok", True), f"{pfx}.two_sided_ok")
    warn_raw = raw.get("warning")
    warning = None if warn_raw is None else _strict_str(warn_raw, f"{pfx}.warning")
    return TimingReportEntry(
        tid=tid,
        thread_name=thread_name,
        region_id=region_id,
        target_desc=target_desc,
        target_hz=target_hz,
        target_ns=target_ns,
        target_cycles=target_cycles,
        achieved_cycles=achieved_cycles,
        achieved_ns=achieved_ns,
        achieved_hz=achieved_hz,
        error_ns=error_ns,
        error_pct=error_pct,
        status=status,
        d_min=d_min,
        d_max=d_max,
        min_path_cycles=min_path_cycles,
        worst_case_cycles=worst_case_cycles,
        edge_max_ns=edge_max_ns,
        wheel_jitter_ns=wheel_jitter_ns,
        two_sided_ok=two_sided_ok,
        warning=warning,
    )


def _build_expected_csr_writes(
    wheel: Sequence[int],
    threads: Dict[int, "CompiledThread"],
    pinsel: Sequence[Tuple[int, int, int, int]],
    crcs: Sequence[Tuple[int, int, int, int]],
    clcs: Sequence[Tuple[int, int, int, int]],
    tcam_rules: Sequence[Tuple[int, int, int, int]],
    tcam_ctrl: Optional[int],
    ext_csr_writes: Sequence[Tuple[int, int]],
) -> List[Tuple[int, int]]:
    """Build deterministic ordered CSR write table matching typed protocol configuration."""
    csr_writes: List[Tuple[int, int]] = []
    tdm_cfg, w0, w1 = D.pack_wheel(list(wheel))
    csr_writes.append((D.TDM_WHEEL0, w0 & 0xFFFF))
    csr_writes.append((D.TDM_WHEEL1, w1 & 0xFFFF))
    csr_writes.append((D.TDM_CFG, tdm_cfg & 0xFFFF))

    for tid, tb in sorted(threads.items()):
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

    for crc_idx, cfg, poly, init in crcs:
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

    for idx, lut, in_cfg, cfg in clcs:
        cbase = D.CLC_BASE + idx * D.CLC_STRIDE
        csr_writes.extend(
            [
                (cbase + 0, lut & 0xFFFF),
                (cbase + 1, in_cfg & 0xFFFF),
                (cbase + 2, cfg & 0xFFFF),
            ]
        )

    for rule, val, mask, act in tcam_rules:
        tbase = D.TCAM_BASE + rule * D.TCAM_STRIDE
        csr_writes.extend(
            [
                (tbase + 0, val & 0xFFFF),
                (tbase + 1, mask & 0xFFFF),
                (tbase + 2, act & 0xFFFF),
            ]
        )
    if tcam_ctrl is not None:
        csr_writes.append((D.TCAM_CTRL, tcam_ctrl & 0xFFFF))

    csr_writes.extend(ext_csr_writes)
    return csr_writes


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
            "wheel_period": self.wheel_period,
            "step_clks": self.step_clks,
            "dag_edges": self.dag_edges,
            "lane_map": {str(k): v for k, v in sorted(self.lane_map.items())},
            "disassembly": list(self.disassembly),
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
    def from_dict(
        cls,
        data: Dict[str, Any],
        *,
        expected_wheel_period: Optional[int] = None,
        expected_step_clks: Optional[int] = None,
    ) -> "CompiledThread":
        if not isinstance(data, dict):
            raise ValueError(f"CompiledThread JSON must be an object, got {type(data).__name__}")
        for req in ("tid", "role", "words32", "div", "shift", "lanecfg", "lanein0", "lanein1"):
            if req not in data:
                raise ValueError(f"CompiledThread JSON missing required field {req!r}")

        tid = _strict_int(data["tid"], "thread.tid", min_val=0, max_val=D.NUM_THREADS - 1)
        role = _strict_str(data["role"], "thread.role", non_empty=True)
        raw_words = data["words32"]
        if not isinstance(raw_words, list):
            raise ValueError(f"CompiledThread 'words32' must be a list, got {type(raw_words).__name__}")
        if len(raw_words) > D.THREAD_CODE:
            raise ValueError(
                f"CompiledThread 'words32' length {len(raw_words)} exceeds {D.THREAD_CODE}-word SRAM limit"
            )
        words32 = [
            _strict_int(w, f"thread[{tid}].words32[{i}]", allow_hex_str=True, min_val=0, max_val=0xFFFFFFFF)
            for i, w in enumerate(raw_words)
        ]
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
        labels: Dict[str, int] = {}
        for lk, lv in labels_raw.items():
            lkey = _strict_str(lk, f"thread[{tid}].labels key", non_empty=True)
            labels[lkey] = _strict_int(lv, f"thread[{tid}].labels[{lkey!r}]", min_val=0, max_val=D.THREAD_CODE)

        lane_map_raw = data.get("lane_map", {})
        if not isinstance(lane_map_raw, dict):
            raise ValueError(f"CompiledThread 'lane_map' must be an object, got {type(lane_map_raw).__name__}")
        lane_map: Dict[int, str] = {}
        for mk, mv in lane_map_raw.items():
            ln = _parse_int_key(mk, f"thread[{tid}].lane_map", 0, 3)
            if ln in lane_map:
                raise ValueError(f"thread[{tid}].lane_map: duplicate normalized lane key {ln}")
            lane_map[ln] = _strict_str(mv, f"thread[{tid}].lane_map[{ln}]", non_empty=True)

        disasm_raw = data.get("disassembly", [])
        if not isinstance(disasm_raw, list):
            raise ValueError(f"CompiledThread 'disassembly' must be a list, got {type(disasm_raw).__name__}")
        disassembly = [_strict_str(ln, f"thread[{tid}].disassembly[{i}]") for i, ln in enumerate(disasm_raw)]

        div = _strict_int(data["div"], f"thread[{tid}].div", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        shift = _strict_int(data["shift"], f"thread[{tid}].shift", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        lanecfg = _strict_int(data["lanecfg"], f"thread[{tid}].lanecfg", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        lanein0 = _strict_int(data["lanein0"], f"thread[{tid}].lanein0", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        lanein1 = _strict_int(data["lanein1"], f"thread[{tid}].lanein1", allow_hex_str=True, min_val=0, max_val=0xFFFF)
        start_pc = _strict_int(
            data.get("start_pc", 0), f"thread[{tid}].start_pc", min_val=0, max_val=D.THREAD_CODE - 1
        )
        trap_pc = _strict_int(
            data.get("trap_pc", 0), f"thread[{tid}].trap_pc", min_val=0, max_val=D.THREAD_CODE - 1
        )
        # M13: Enforce initialized program bounds on entry and non-zero/CLC-armed trap addresses
        if len(words32) > 0:
            if not (0 <= start_pc < len(words32)):
                raise ValueError(
                    f"thread[{tid}].start_pc ({start_pc}) outside initialized program range [0, {len(words32)})"
                )
            if (trap_pc != 0 or ((lanecfg >> 12) & 0xF) != 0) and not (0 <= trap_pc < len(words32)):
                raise ValueError(
                    f"thread[{tid}].trap_pc ({trap_pc}) outside initialized program range [0, {len(words32)})"
                )
        elif start_pc != 0 or trap_pc != 0:
            raise ValueError(
                f"thread[{tid}] has non-zero PC (start_pc={start_pc}, trap_pc={trap_pc}) with empty program"
            )

        # M14: Verify or derive wheel_period and step_clks against effective wheel and divider
        if "wheel_period" in data:
            wheel_period = _strict_int(
                data["wheel_period"], f"thread[{tid}].wheel_period", min_val=1, max_val=D.WHEEL_MAX
            )
            if expected_wheel_period is not None and wheel_period != expected_wheel_period:
                raise ValueError(
                    f"thread[{tid}].wheel_period ({wheel_period}) mismatches effective wheel "
                    f"(expected {expected_wheel_period})"
                )
        else:
            wheel_period = expected_wheel_period if expected_wheel_period is not None else 4

        if "step_clks" in data:
            step_clks = _strict_int(data["step_clks"], f"thread[{tid}].step_clks", min_val=1)
            if expected_step_clks is not None and step_clks != expected_step_clks:
                raise ValueError(
                    f"thread[{tid}].step_clks ({step_clks}) mismatches effective wheel and div={div} "
                    f"(expected {expected_step_clks})"
                )
        else:
            step_clks = expected_step_clks if expected_step_clks is not None else (wheel_period * (1 + div))

        dag_edges = _strict_int(data.get("dag_edges", 0), f"thread[{tid}].dag_edges", min_val=0)
        micro_ops_in = _strict_int(
            stats.get("micro_ops_in", len(words32)), f"thread[{tid}].stats.micro_ops_in", min_val=0
        )
        rpt_loops_used = _strict_int(stats.get("rpt_loops", 0), f"thread[{tid}].stats.rpt_loops", min_val=0)
        reg_loops_used = _strict_int(stats.get("reg_loops", 0), f"thread[{tid}].stats.reg_loops", min_val=0)

        return cls(
            tid=tid,
            role=role,
            words32=words32,
            words_u16=words_u16,
            labels=labels,
            div=div,
            shift=shift,
            lanecfg=lanecfg,
            lanein0=lanein0,
            lanein1=lanein1,
            start_pc=start_pc,
            trap_pc=trap_pc,
            wheel_period=wheel_period,
            step_clks=step_clks,
            micro_ops_in=micro_ops_in,
            rpt_loops_used=rpt_loops_used,
            reg_loops_used=reg_loops_used,
            dag_edges=dag_edges,
            lane_map=lane_map,
            disassembly=disassembly,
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
    pin_od_mask: int = 0

    def __post_init__(self) -> None:
        if self.pin_od_mask == 0 and self.ext_csr_writes:
            self.pin_od_mask = compute_hw_od_mask_from_csr_writes(self.ext_csr_writes)

    def validate(self) -> None:
        """Validate execution invariants on this CompiledProtocol (H1/H2/H9/M13/M14)."""
        validate_wheel(self.wheel, active_tids=sorted(self.threads.keys()), field_name="wheel")
        _validate_thread_pcs(self.threads, self.tcam_rules, self.xbar_events)
        for tid, tb in sorted(self.threads.items()):
            exp_wp, exp_step = _compute_expected_thread_timing(self.wheel, tid, tb.div)
            if tb.wheel_period != exp_wp:
                raise ValueError(
                    f"thread[{tid}].wheel_period ({tb.wheel_period}) mismatches wheel {self.wheel} (expected {exp_wp})"
                )
            if tb.step_clks != exp_step:
                raise ValueError(
                    f"thread[{tid}].step_clks ({tb.step_clks}) mismatches wheel {self.wheel} and div={tb.div} "
                    f"(expected {exp_step})"
                )
        _validate_ext_csr_allowlist(self.ext_csr_writes)
        la_word = _derive_expected_la_ctrl_from_metadata(self.metadata)
        expected_ext = _build_expected_ext_csr_writes(
            pin_od_mask=self.pin_od_mask & 0xFF,
            glitch_filter=self.glitch_filter,
            xbar_events=self.xbar_events,
            dmas=self.dmas,
            auto_fuzzer=self.auto_fuzzer,
            dplls=self.dplls,
            pair_compare=self.pair_compare,
            la_ctrl_word=la_word,
        )
        norm_ext = _normalize_dpll_benign_writes(self.ext_csr_writes, self.dplls)
        if list(self.ext_csr_writes) != expected_ext and norm_ext != expected_ext:
            raise ValueError(
                f"CompiledProtocol 'ext_csr_writes' inconsistent with typed peripheral descriptors "
                f"(got {len(self.ext_csr_writes)} entries, expected {len(expected_ext)})"
            )
        expected_csr = _build_expected_csr_writes(
            wheel=self.wheel,
            threads=self.threads,
            pinsel=self.pinsel,
            crcs=self.crcs,
            clcs=self.clcs,
            tcam_rules=self.tcam_rules,
            tcam_ctrl=self.tcam_ctrl,
            ext_csr_writes=self.ext_csr_writes,
        )
        if self.csr_writes and list(self.csr_writes) != expected_csr:
            raise ValueError(
                f"CompiledProtocol 'csr_writes' inconsistent with typed hardware fields "
                f"(got {len(self.csr_writes)} entries, expected {len(expected_csr)})"
            )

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
        meta_copy = copy.deepcopy(self.metadata)
        warnings_list: List[str] = list(meta_copy.get("warnings", []))
        for r in self.timing_reports:
            if r.warning and r.warning not in warnings_list:
                warnings_list.append(r.warning)
        release_profile = meta_copy.get("release_profile", RELEASE_PROFILE)
        checked_properties = copy.deepcopy(
            meta_copy.get(
                "checked_properties",
                {
                    "static_timing_regions_verified": len(self.timing_reports),
                    "static_timing_all_pass": all(r.status == "PASS" for r in self.timing_reports),
                    "two_sided_timing_all_ok": all(r.two_sided_ok for r in self.timing_reports),
                },
            )
        )
        rtc_admission = copy.deepcopy(meta_copy.get("rtc_admission"))
        source_locations = copy.deepcopy(meta_copy.get("source_locations"))

        out: Dict[str, Any] = {
            "format": SCHEMA_FORMAT,
            "version": SCHEMA_VERSION,
            "release_profile": release_profile,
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
            "dplls": copy.deepcopy(self.dplls),
            "xbar_events": [f"0x{self.xbar_events[0]:04X}", f"0x{self.xbar_events[1]:04X}"] if self.xbar_events is not None else None,
            "dmas": copy.deepcopy(self.dmas),
            "glitch_filter": copy.deepcopy(self.glitch_filter) if self.glitch_filter is not None else None,
            "pair_compare": f"0x{self.pair_compare:04X}" if self.pair_compare is not None else None,
            "auto_fuzzer": copy.deepcopy(self.auto_fuzzer) if self.auto_fuzzer is not None else None,
            "pin_od_mask": f"0x{self.pin_od_mask & 0xFF:02X}",
            "ext_csr_writes": [[f"0x{off:03X}", f"0x{val:04X}"] for off, val in self.ext_csr_writes],
            "csr_writes": [[f"0x{off:03X}", f"0x{val:04X}"] for off, val in self.csr_writes],
            "be_words": list(self.be_words),
            "timing_reports": [_timing_report_to_dict(r) for r in self.timing_reports],
            "warnings": warnings_list,
            "checked_properties": checked_properties,
            "rtc_admission": rtc_admission,
            "source_locations": source_locations,
            "clc_summaries": list(self.clc_summaries),
            "tcam_summaries": list(self.tcam_summaries),
            "wheel_rationale": self.wheel_rationale,
            "ext_summaries": list(self.ext_summaries),
            "summary": {
                "total_micro_ops": self.total_micro_ops,
                "total_vliw_insns": self.total_vliw_insns,
                "packing_ratio": round(self.packing_ratio, 3),
            },
            "metadata": meta_copy,
        }
        return out

    def serialize(self) -> Dict[str, Any]:
        """Serialize this compiled protocol image to a validated JSON-ready dictionary."""
        return self.to_dict()

    def to_json(self, indent: int = 2) -> str:
        payload = self.to_dict()
        _validate_finite_json_tree(payload)
        return json.dumps(payload, indent=indent, allow_nan=False)

    def save_json(self, path: str) -> None:
        """Atomically validate and write JSON image (temp file in same dir + os.replace)."""
        serialized = self.to_json() + "\n"
        # Validate schema/CSR consistency before modifying or creating any file on disk.
        self.__class__.from_json(serialized)

        target = os.fspath(path)
        parent = os.path.dirname(os.path.abspath(target))
        if parent:
            os.makedirs(parent, exist_ok=True)
        base = os.path.basename(target) or "compiled_protocol.json"
        tmp_path: Optional[str] = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                dir=parent,
                prefix=f".{base}.",
                suffix=".tmp",
                delete=False,
            ) as tmp_f:
                tmp_path = tmp_f.name
                tmp_f.write(serialized)
                tmp_f.flush()
                os.fsync(tmp_f.fileno())
            os.replace(tmp_path, target)
            tmp_path = None
        finally:
            if tmp_path is not None and os.path.exists(tmp_path):
                try:
                    os.unlink(tmp_path)
                except OSError:
                    pass

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "CompiledProtocol":
        if not isinstance(data, dict):
            raise ValueError(f"CompiledProtocol JSON must be an object, got {type(data).__name__}")
        _validate_finite_json_tree(data)

        # 1. Exact schema format & version check
        fmt = data.get("format")
        if not isinstance(fmt, str) or fmt != SCHEMA_FORMAT:
            raise ValueError(
                f"CompiledProtocol JSON invalid or missing 'format': expected {SCHEMA_FORMAT!r}, got {fmt!r}"
            )
        ver = data.get("version")
        if isinstance(ver, bool) or not isinstance(ver, int) or ver != SCHEMA_VERSION:
            raise ValueError(
                f"CompiledProtocol JSON invalid or missing 'version': expected {SCHEMA_VERSION}, got {ver!r}"
            )

        # 2. Required top-level fields & numeric types
        if "name" not in data:
            raise ValueError("CompiledProtocol JSON missing required field 'name'")
        name = _strict_str(data["name"], "name", non_empty=True)
        description = _strict_str(data.get("description", ""), "description")
        if "clock_hz" not in data:
            raise ValueError("CompiledProtocol JSON missing required field 'clock_hz'")
        clock_hz = _strict_float(data["clock_hz"], "clock_hz", positive=True)

        raw_wheel = data.get("wheel")
        wheel = validate_wheel(raw_wheel, field_name="CompiledProtocol 'wheel'")

        raw_threads = data.get("threads")
        if not isinstance(raw_threads, dict):
            raise ValueError(f"CompiledProtocol 'threads' must be a JSON object, got {type(raw_threads).__name__}")
        if not raw_threads:
            raise ValueError("CompiledProtocol 'threads' must contain at least one thread")
        threads: Dict[int, CompiledThread] = {}
        for rk, rv in raw_threads.items():
            tid = _parse_int_key(rk, "threads", 0, D.NUM_THREADS - 1)
            if tid in threads:
                raise ValueError(f"CompiledProtocol 'threads': duplicate normalized thread key {tid} (raw key {rk!r})")
            if tid not in wheel:
                raise ValueError(f"CompiledProtocol 'threads[{tid}]': thread {tid} is not scheduled in wheel {wheel}")
            if not isinstance(rv, dict):
                raise ValueError(f"CompiledThread JSON must be an object, got {type(rv).__name__}")
            if "div" not in rv:
                raise ValueError("CompiledThread JSON missing required field 'div'")
            div_preview = _strict_int(rv["div"], f"thread[{tid}].div", allow_hex_str=True, min_val=0, max_val=0xFFFF)
            exp_wp, exp_step = _compute_expected_thread_timing(wheel, tid, div_preview)
            tb = CompiledThread.from_dict(
                rv,
                expected_wheel_period=exp_wp,
                expected_step_clks=exp_step,
            )
            if tb.tid != tid:
                raise ValueError(
                    f"CompiledProtocol 'threads[{rk!r}]': inner tid {tb.tid} does not match key {tid}"
                )
            threads[tid] = tb
        validate_wheel(wheel, active_tids=sorted(threads.keys()), field_name="CompiledProtocol 'wheel'")

        computed_mask = 0
        for tid in threads:
            computed_mask |= 1 << tid
        if "thread_mask" in data:
            tmask = _strict_int(data["thread_mask"], "thread_mask", min_val=0, max_val=0xF)
            if tmask != computed_mask:
                raise ValueError(
                    f"CompiledProtocol 'thread_mask' 0x{tmask:X} mismatches defined threads mask 0x{computed_mask:X}"
                )

        # 3. Validate typed hardware tables, tuple arities, and hardware bounds
        def _parse_tuple_list(
            raw: Any,
            field_name: str,
            arity: int,
            specs: Sequence[Tuple[str, bool, int, int]],
            max_len: Optional[int] = None,
        ) -> List[Tuple[int, ...]]:
            if not isinstance(raw, list):
                raise ValueError(f"{field_name}: expected list, got {type(raw).__name__}")
            if max_len is not None and len(raw) > max_len:
                raise ValueError(f"{field_name}: length {len(raw)} exceeds hardware limit {max_len}")
            out: List[Tuple[int, ...]] = []
            for idx, row in enumerate(raw):
                if not isinstance(row, (list, tuple)) or len(row) != arity:
                    raise ValueError(
                        f"{field_name}[{idx}]: expected {arity}-element tuple/list, got {row!r}"
                    )
                parsed = tuple(
                    _strict_int(
                        row[j],
                        f"{field_name}[{idx}].{specs[j][0]}",
                        allow_hex_str=specs[j][1],
                        min_val=specs[j][2],
                        max_val=specs[j][3],
                    )
                    for j in range(arity)
                )
                out.append(parsed)
            return out

        pinsel = _parse_tuple_list(
            data.get("pinsel", []),
            "pinsel",
            4,
            [
                ("pin_idx", False, 0, D.NUM_OUT_PINS - 1),
                ("en", False, 0, 1),
                ("tid", False, 0, D.NUM_THREADS - 1),
                ("lane", False, 0, 3),
            ],
            max_len=D.NUM_OUT_PINS,
        )
        clcs = _parse_tuple_list(
            data.get("clcs", []),
            "clcs",
            4,
            [
                ("idx", False, 0, D.NUM_CLCS - 1),
                ("lut", True, 0, 0xFFFF),
                ("in_cfg", True, 0, 0xFFFF),
                ("cfg", True, 0, 0xFFFF),
            ],
            max_len=D.NUM_CLCS,
        )
        tcam_rules = _parse_tuple_list(
            data.get("tcam_rules", []),
            "tcam_rules",
            4,
            [
                ("rule", False, 0, D.NUM_TCAM_RULES - 1),
                ("val", True, 0, 0xFFFF),
                ("mask", True, 0, 0xFFFF),
                ("act", True, 0, 0xFFFF),
            ],
            max_len=D.NUM_TCAM_RULES,
        )
        tcam_ctrl_raw = data.get("tcam_ctrl")
        tcam_ctrl = (
            _strict_int(tcam_ctrl_raw, "tcam_ctrl", allow_hex_str=True, min_val=0, max_val=0xFFFF)
            if tcam_ctrl_raw is not None
            else None
        )
        crcs = _parse_tuple_list(
            data.get("crcs", []),
            "crcs",
            4,
            [
                ("idx", False, 0, 1),
                ("cfg", True, 0, 0xFFFF),
                ("poly", True, 0, 0xFFFFFFFF),
                ("init", True, 0, 0xFFFFFFFF),
            ],
            max_len=2,
        )

        be_raw = data.get("be_words", [])
        if not isinstance(be_raw, list):
            raise ValueError(f"be_words: expected list, got {type(be_raw).__name__}")
        if len(be_raw) > 512:
            raise ValueError(f"be_words: length {len(be_raw)} exceeds 512-word BE SRAM limit")
        be_words = [
            _strict_int(x, f"be_words[{i}]", allow_hex_str=True, min_val=0, max_val=0xFFFF)
            for i, x in enumerate(be_raw)
        ]

        xbar_raw = data.get("xbar_events")
        if xbar_raw is None:
            xbar_events = None
        else:
            if not isinstance(xbar_raw, (list, tuple)) or len(xbar_raw) != 2:
                raise ValueError(f"xbar_events: expected 2-element list/tuple, got {xbar_raw!r}")
            xbar_events = (
                _strict_int(xbar_raw[0], "xbar_events[0]", allow_hex_str=True, min_val=0, max_val=0xFFFF),
                _strict_int(xbar_raw[1], "xbar_events[1]", allow_hex_str=True, min_val=0, max_val=0xFFFF),
            )

        # M13: Cross-check entry & TCAM/XBAR/CLC-enabled trap PCs against initialized words32
        _validate_thread_pcs(threads, tcam_rules, xbar_events)  # type: ignore[arg-type]

        pair_raw = data.get("pair_compare")
        pair_compare = (
            _strict_int(pair_raw, "pair_compare", allow_hex_str=True, min_val=0, max_val=0xFFFF)
            if pair_raw is not None
            else None
        )

        dplls_raw = data.get("dplls", [])
        if not isinstance(dplls_raw, list) or len(dplls_raw) > 2:
            raise ValueError(f"dplls: expected list of <= 2 objects, got {dplls_raw!r}")
        dplls: List[Dict[str, Any]] = []
        seen_dpll_units: set[int] = set()
        for i, dp in enumerate(dplls_raw):
            if not isinstance(dp, dict):
                raise ValueError(f"dplls[{i}]: expected object, got {type(dp).__name__}")
            if "unit" in dp:
                u = _strict_int(dp["unit"], f"dplls[{i}].unit", min_val=0, max_val=1)
                if u in seen_dpll_units:
                    raise ValueError(f"dplls[{i}]: duplicate DPLL unit {u}")
                seen_dpll_units.add(u)
            for hex_k in ("ctrl", "step", "pins", "phase"):
                if hex_k in dp:
                    _strict_int(dp[hex_k], f"dplls[{i}].{hex_k}", allow_hex_str=True, min_val=0, max_val=0xFFFF)
            dplls.append(copy.deepcopy(dp))

        dmas_raw = data.get("dmas", [])
        if not isinstance(dmas_raw, list) or len(dmas_raw) > 2:
            raise ValueError(f"dmas: expected list of <= 2 objects, got {dmas_raw!r}")
        dmas: List[Dict[str, Any]] = []
        seen_dma_ch: set[int] = set()
        for i, dm in enumerate(dmas_raw):
            if not isinstance(dm, dict):
                raise ValueError(f"dmas[{i}]: expected object, got {type(dm).__name__}")
            if "channel" in dm:
                ch = _strict_int(dm["channel"], f"dmas[{i}].channel", min_val=0, max_val=1)
                if ch in seen_dma_ch:
                    raise ValueError(f"dmas[{i}]: duplicate DMA channel {ch}")
                seen_dma_ch.add(ch)
            if "base" in dm:
                _strict_int(dm["base"], f"dmas[{i}].base", min_val=0, max_val=511)
            if "length" in dm:
                _strict_int(dm["length"], f"dmas[{i}].length", min_val=0, max_val=512)
            if "ctrl" in dm:
                _strict_int(dm["ctrl"], f"dmas[{i}].ctrl", allow_hex_str=True, min_val=0, max_val=0x0FFF)
            dmas.append(copy.deepcopy(dm))

        gf_raw = data.get("glitch_filter")
        if gf_raw is not None and not isinstance(gf_raw, dict):
            raise ValueError(f"glitch_filter: expected object or null, got {type(gf_raw).__name__}")
        glitch_filter = copy.deepcopy(gf_raw) if gf_raw is not None else None

        af_raw = data.get("auto_fuzzer")
        if af_raw is not None and not isinstance(af_raw, dict):
            raise ValueError(f"auto_fuzzer: expected object or null, got {type(af_raw).__name__}")
        auto_fuzzer = copy.deepcopy(af_raw) if af_raw is not None else None

        # Parse metadata early so lockstep LA arming & legacy v0.3 OD omission markers are visible
        meta_raw = data.get("metadata", {})
        if not isinstance(meta_raw, dict):
            raise ValueError(f"metadata: expected object, got {type(meta_raw).__name__}")
        metadata = copy.deepcopy(meta_raw)

        # Derive open-drain uio[0..7] mask from per-thread T_LANECFG.od_mask + pinsel
        derived_lane_od_mask = 0
        for row in pinsel:
            pin_idx, en, tid, lane = row[0], row[1], row[2], row[3]
            if en == 1 and 0 <= pin_idx <= 7 and tid in threads:
                if (threads[tid].lanecfg >> lane) & 1:
                    derived_lane_od_mask |= 1 << pin_idx

        v03_od_omitted = bool(metadata.get("v03_od_clamp_omitted", False))
        if "pin_od_mask" in data and data["pin_od_mask"] is not None:
            pin_od_mask = _strict_int(data["pin_od_mask"], "pin_od_mask", allow_hex_str=True, min_val=0, max_val=0xFF)
            if not v03_od_omitted and derived_lane_od_mask != 0 and (pin_od_mask & derived_lane_od_mask) != derived_lane_od_mask:
                raise ValueError(
                    f"CompiledProtocol 'pin_od_mask' (0x{pin_od_mask:02X}) omits open-drain pin(s) "
                    f"declared by T_LANECFG/pinsel (0x{derived_lane_od_mask:02X})"
                )
        else:
            cp_od = 0
            cp_src = data.get("checked_properties") or metadata.get("checked_properties")
            if isinstance(cp_src, dict) and "hw_od_mask" in cp_src and cp_src["hw_od_mask"] is not None:
                cp_od = _strict_int(cp_src["hw_od_mask"], "checked_properties.hw_od_mask", allow_hex_str=True, min_val=0, max_val=0xFF)
            pin_od_mask = 0 if v03_od_omitted else (derived_lane_od_mask | cp_od)

        raw_ext_present = "ext_csr_writes" in data
        ext_csr_writes = _parse_tuple_list(
            data.get("ext_csr_writes", []),
            "ext_csr_writes",
            2,
            [
                ("offset", True, 0, _MAX_CSR_OFFSET),
                ("value", True, 0, 0xFFFF),
            ],
        )
        raw_csr_present = "csr_writes" in data
        csr_writes = _parse_tuple_list(
            data.get("csr_writes", []),
            "csr_writes",
            2,
            [
                ("offset", True, 0, _MAX_CSR_OFFSET),
                ("value", True, 0, 0xFFFF),
            ],
        )

        # 4. H1: Enforce strict extension CSR allowlist & legal bit masks before any reconciliation
        if raw_ext_present:
            _validate_ext_csr_allowlist(ext_csr_writes)  # type: ignore[arg-type]

        # H2: Always derive required ext_csr_writes from typed descriptors (even if csr_writes is absent!)
        la_ctrl_word = _derive_expected_la_ctrl_from_metadata(metadata)
        expected_ext = _build_expected_ext_csr_writes(
            pin_od_mask=pin_od_mask,
            glitch_filter=glitch_filter,
            xbar_events=xbar_events,
            dmas=dmas,
            auto_fuzzer=auto_fuzzer,
            dplls=dplls,
            pair_compare=pair_compare,
            la_ctrl_word=la_ctrl_word,
        )
        if raw_ext_present:
            norm_ext = _normalize_dpll_benign_writes(ext_csr_writes, dplls)  # type: ignore[arg-type]
            if list(ext_csr_writes) != expected_ext and norm_ext != expected_ext:
                missing = [w for w in expected_ext if w not in ext_csr_writes]
                extra = [w for w in norm_ext if w not in expected_ext]
                raise ValueError(
                    "CompiledProtocol 'ext_csr_writes' is inconsistent with typed peripheral descriptors "
                    f"(got {len(ext_csr_writes)} entries, expected {len(expected_ext)}; "
                    f"missing={[(hex(o), hex(v)) for o, v in missing]}, "
                    f"extra={[(hex(o), hex(v)) for o, v in extra]})"
                )
        else:
            ext_csr_writes = expected_ext  # type: ignore[assignment]

        # Validate or deterministically reconstruct full csr_writes table
        expected_csr = _build_expected_csr_writes(
            wheel=wheel,
            threads=threads,
            pinsel=pinsel,  # type: ignore[arg-type]
            crcs=crcs,      # type: ignore[arg-type]
            clcs=clcs,      # type: ignore[arg-type]
            tcam_rules=tcam_rules,  # type: ignore[arg-type]
            tcam_ctrl=tcam_ctrl,
            ext_csr_writes=ext_csr_writes,  # type: ignore[arg-type]
        )
        if raw_csr_present:
            if csr_writes != expected_csr:
                raise ValueError(
                    "CompiledProtocol 'csr_writes' is inconsistent with typed hardware fields "
                    f"(got {len(csr_writes)} entries, expected {len(expected_csr)} matching wheel/threads/pinsel/peripherals)"
                )
        else:
            csr_writes = expected_csr  # type: ignore[assignment]

        # 5. Reconstruct timing_reports, summaries, and metadata losslessly
        tr_raw = data.get("timing_reports", [])
        if not isinstance(tr_raw, list):
            raise ValueError(f"timing_reports: expected list, got {type(tr_raw).__name__}")
        timing_reports = [_timing_report_from_dict(item, i, clock_hz) for i, item in enumerate(tr_raw)]

        def _str_list(key: str) -> List[str]:
            val = data.get(key, [])
            if not isinstance(val, list):
                raise ValueError(f"{key}: expected list, got {type(val).__name__}")
            return [_strict_str(s, f"{key}[{i}]") for i, s in enumerate(val)]

        clc_summaries = _str_list("clc_summaries")
        tcam_summaries = _str_list("tcam_summaries")
        ext_summaries = _str_list("ext_summaries")
        wheel_rationale = _strict_str(data.get("wheel_rationale", ""), "wheel_rationale")

        # Preserve top-level audit metadata fields cleanly into metadata if present
        if "warnings" in data:
            top_warns = _str_list("warnings")
            if "warnings" not in metadata:
                metadata["warnings"] = top_warns
        if "release_profile" in data and data["release_profile"] is not None:
            rp_raw = data["release_profile"]
            if isinstance(rp_raw, dict):
                metadata.setdefault("release_profile", copy.deepcopy(rp_raw))
            elif isinstance(rp_raw, str) and rp_raw.strip():
                metadata.setdefault("release_profile", rp_raw)
            else:
                raise ValueError(
                    f"release_profile: expected object or non-empty str, got {type(rp_raw).__name__} ({rp_raw!r})"
                )
        if "checked_properties" in data and data["checked_properties"] is not None:
            cp_raw = data["checked_properties"]
            if not isinstance(cp_raw, (dict, list)):
                raise ValueError(f"checked_properties: expected object or list, got {type(cp_raw).__name__}")
            metadata.setdefault("checked_properties", copy.deepcopy(cp_raw))
        if "rtc_admission" in data and data["rtc_admission"] is not None:
            ra_raw = data["rtc_admission"]
            if not isinstance(ra_raw, dict):
                raise ValueError(f"rtc_admission: expected object or null, got {type(ra_raw).__name__}")
            metadata.setdefault("rtc_admission", copy.deepcopy(ra_raw))
        if "source_locations" in data and data["source_locations"] is not None:
            sl_raw = data["source_locations"]
            if not isinstance(sl_raw, dict):
                raise ValueError(f"source_locations: expected object or null, got {type(sl_raw).__name__}")
            metadata.setdefault("source_locations", copy.deepcopy(sl_raw))

        proto = cls(
            name=name,
            description=description,
            clock_hz=clock_hz,
            wheel=wheel,
            threads=threads,
            pinsel=pinsel,          # type: ignore[arg-type]
            clcs=clcs,              # type: ignore[arg-type]
            tcam_rules=tcam_rules,  # type: ignore[arg-type]
            tcam_ctrl=tcam_ctrl,
            crcs=crcs,              # type: ignore[arg-type]
            be_words=be_words,
            timing_reports=timing_reports,
            clc_summaries=clc_summaries,
            tcam_summaries=tcam_summaries,
            wheel_rationale=wheel_rationale,
            metadata=metadata,
            dplls=dplls,
            xbar_events=xbar_events,
            dmas=dmas,
            glitch_filter=glitch_filter,
            pair_compare=pair_compare,
            auto_fuzzer=auto_fuzzer,
            ext_csr_writes=ext_csr_writes,  # type: ignore[arg-type]
            csr_writes=csr_writes,          # type: ignore[arg-type]
            ext_summaries=ext_summaries,
            pin_od_mask=pin_od_mask,
        )

        # M14: Invalidate cached proof metadata if executable fields do not match recorded image digest
        cp_meta = proto.metadata.get("checked_properties")
        if isinstance(cp_meta, dict) and isinstance(cp_meta.get("execution_image_sha256"), str):
            actual_digest = compute_execution_image_digest(proto)
            recorded_digest = cp_meta["execution_image_sha256"]
            if recorded_digest != actual_digest:
                cp_meta["valid"] = False
                cp_meta["invalidated"] = True
                cp_meta["expected_image_sha256"] = recorded_digest
                cp_meta["actual_image_sha256"] = actual_digest
                cp_meta["invalidation_reason"] = (
                    "cached proof invalidated: executable image fields changed since verification"
                )
                cp_meta["pin_safety_checked"] = False
                cp_meta["edge_windows_checked"] = False
                cp_meta["rtc_admitted"] = None
                if isinstance(cp_meta.get("checks"), dict):
                    for chk in cp_meta["checks"].values():
                        if isinstance(chk, dict):
                            chk["status"] = "skipped"
                            chk["reason"] = "invalidated: executable image digest mismatch"

        return proto

    @classmethod
    def from_json(cls, text: str) -> "CompiledProtocol":
        if not isinstance(text, str):
            raise ValueError(f"CompiledProtocol.from_json expected str, got {type(text).__name__}")
        parsed = json.loads(
            text,
            parse_constant=_reject_json_constant,
            object_pairs_hook=_no_dup_json_keys,
        )
        return cls.from_dict(parsed)

    @classmethod
    def load_json(cls, path: str) -> "CompiledProtocol":
        """Read and strictly deserialize a compiled protocol JSON image from disk."""
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_json(f.read())

    @classmethod
    def deserialize(cls, data: Union[str, Dict[str, Any]]) -> "CompiledProtocol":
        """Strictly deserialize a compiled protocol image from a JSON string or dict."""
        if isinstance(data, str):
            return cls.from_json(data)
        return cls.from_dict(data)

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
    csr_writes = _build_expected_csr_writes(
        wheel=wheel_sol.wheel,
        threads=compiled_threads,
        pinsel=pinsel,
        crcs=crc_tuples,
        clcs=clc_tuples,
        tcam_rules=tcam_tuples,
        tcam_ctrl=frontend_syn.tcam_ctrl,
        ext_csr_writes=pir.ext_csr_writes,
    )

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

    safe_filename = os.path.basename(filename) if filename not in ("<input>", "") else filename
    source_locations: Dict[str, Any] = {
        "filename": safe_filename,
        "protocol": {"line": ast.loc.line, "col": ast.loc.col} if ast.loc is not None else None,
        "declarations": {
            k: {"line": v.line, "col": v.col}
            for k, v in sorted(getattr(ast, "decl_locs", {}).items())
        },
        "threads": {
            td.name: {"line": td.loc.line, "col": td.loc.col}
            for td in ast.threads
            if td.loc is not None
        },
        "pins": {
            p.name: {"line": p.loc.line, "col": p.loc.col}
            for p in ast.pins
            if p.loc is not None
        },
    }
    warnings_list = [r.warning for r in timing_reports if r.warning]
    checked_properties: Dict[str, Any] = {
        "syntax_singleton_decls": True,
        "pin_electrical_safety": True,
        "hardware_resource_limits": True,
        "csr_table_consistent": True,
        "static_timing_regions_verified": len(timing_reports),
        "static_timing_all_pass": all(r.status == "PASS" for r in timing_reports),
        "two_sided_timing_all_ok": all(r.two_sided_ok for r in timing_reports),
    }

    meta: Dict[str, Any] = {
        "release_profile": RELEASE_PROFILE,
        "clock_hz": ast.clock_hz,
        "bitrate_hz": ast.bitrate_hz,
        "bit_time_ns": ast.bit_time_ns,
        "wheel_score_err_ns": wheel_sol.score_error_ns,
        "warnings": warnings_list,
        "checked_properties": checked_properties,
        "source_locations": source_locations,
    }
    if timing_reports:
        meta["clocks_per_bit"] = timing_reports[0].achieved_cycles
        meta["achieved_hz"] = timing_reports[0].achieved_hz

    comp = CompiledProtocol(
        name=ast.name,
        description=f"Compiled from {safe_filename} ({len(compiled_threads)} thread(s), wheel={wheel_sol.wheel})",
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
        pin_od_mask=pir.hw_od_mask & 0xFF,
    )
    comp.metadata["checked_properties"]["execution_image_sha256"] = compute_execution_image_digest(comp)
    return comp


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
        if not (MIN_CLOCK_HZ <= clk <= MAX_CLOCK_HZ):
            raise SemanticError(
                f"invalid clock_override {clk:g} Hz: out of supported range [{MIN_CLOCK_HZ:g}, {MAX_CLOCK_HZ:g}] Hz",
                ast.loc,
                source,
            )
        ast.clock_hz = clk
    if not math.isfinite(ast.clock_hz) or not (MIN_CLOCK_HZ <= ast.clock_hz <= MAX_CLOCK_HZ):
        raise SemanticError(
            f"invalid system clock {ast.clock_hz!r} Hz: must be finite and in [{MIN_CLOCK_HZ:g}, {MAX_CLOCK_HZ:g}] Hz",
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
        bt_ns = 1e9 / br
        if not math.isfinite(bt_ns) or bt_ns <= 0.0 or bt_ns > MAX_BIT_TIME_NS:
            raise SemanticError(
                f"invalid bitrate_override {br:g} Hz: derived bit time {bt_ns!r} ns out of finite range",
                ast.loc,
                source,
            )
        ast.bitrate_hz = br
        ast.bit_time_ns = bt_ns
    if ast.bitrate_hz is not None:
        if not math.isfinite(ast.bitrate_hz) or ast.bitrate_hz <= 0.0:
            raise SemanticError(
                f"invalid bitrate {ast.bitrate_hz!r} Hz: must be finite and > 0",
                ast.loc,
                source,
            )
        bt_ns = 1e9 / ast.bitrate_hz
        if not math.isfinite(bt_ns) or bt_ns <= 0.0 or bt_ns > MAX_BIT_TIME_NS:
            raise SemanticError(
                f"invalid bitrate {ast.bitrate_hz:g} Hz: derived bit time {bt_ns!r} ns out of finite range",
                ast.loc,
                source,
            )
        clks_per_bit = ast.clock_hz / ast.bitrate_hz
        if not math.isfinite(clks_per_bit) or clks_per_bit > MAX_CYCLE_COUNT:
            raise TimingError(
                f"protocol bitrate {ast.bitrate_hz:g} Hz at clock {ast.clock_hz:g} Hz yields out-of-range "
                f"bit period ({clks_per_bit:g} cycles > {MAX_CYCLE_COUNT:g})",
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
