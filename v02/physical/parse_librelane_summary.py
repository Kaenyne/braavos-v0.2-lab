#!/usr/bin/env python3
"""
Compact LibreLane / OpenROAD Physical Summary Parser (<= 25 lines output).

Parses either:
  (A) A LibreLane run directory (e.g. `runs/wokwi` or archived diagnostic dir)
      containing `final/metrics.json` (or `metrics.json`), OpenSTA corner reports
      (`max.rpt`/`*max*.rpt`, `min.rpt`/`*min*.rpt`), `irdrop.rpt`, and
      `extendpowerstripes` logs, OR
  (B) A single LibreLane / OpenROAD stdout log file.

Prints a concise <= 25-line physical closure summary (die utilization, 3-corner
setup/hold slacks, DRV slew/fanout/cap counts, top-3 worst setup + top-2 worst
hold paths, DRC/KLayout/antenna/LVS/Magic-overlap/PDN/IR-drop sign-off status).

Status semantics:
  - [FAIL]       : Flow/synthesis check errors, negative setup or hold slack,
                   Route/KLayout DRC > 0, antenna > 0, LVS > 0, IR-drop
                   connectivity failure/error, or malformed metric values.
  - [INCOMPLETE] : Missing, empty, or null mandatory schema fields (expected
                   slow/typ/fast corners with setup & hold slacks, flow/route/
                   antenna/LVS counts, or non-empty IR-drop evidence).
  - [WARN]       : Complete schema with clean timing, DRC, LVS, and IR-drop,
                   but DRV violations (max-slew / max-fanout / max-cap > 0)
                   remain or KLayout DRC was skipped.
  - [PASS]       : Complete schema with all timing, DRV, KLayout/Route DRC,
                   antenna, LVS, and IR-drop checks present and cleanly met.
"""
import argparse
import json
import math
import re
import sys
from pathlib import Path


def _fmt_ns(val):
    if val is None:
        return "n/a"
    return f"{val:+.3f} ns"


def parse_sta_report_text(text: str, default_corner: str = "unknown"):
    """Extract timing paths from OpenSTA report_checks text."""
    paths = []
    blocks = re.split(r"(?=^\s*Startpoint:\s+)", text, flags=re.M)
    for blk in blocks:
        ms = re.search(r"^\s*Startpoint:\s+(\S+)", blk, flags=re.M)
        me = re.search(r"^\s*Endpoint:\s+(\S+)", blk, flags=re.M)
        mk = re.search(r"^\s*([-\d.]+)\s+slack\s+\((MET|VIOLATED)\)", blk, flags=re.M)
        if not (ms and me and mk):
            continue
        mg = re.search(r"^\s*Path Group:\s+(\S+)", blk, flags=re.M)
        mt = re.search(r"^\s*Path Type:\s+(\S+)", blk, flags=re.M)
        paths.append({
            "start": ms.group(1),
            "end": me.group(1),
            "slack_ns": float(mk.group(1)),
            "status": mk.group(2),
            "group": mg.group(1) if mg else "clk",
            "type": mt.group(1) if mt else "max",
            "corner": default_corner,
        })
    return paths


def parse_irdrop_text(text: str):
    """Extract worst IR-drop (mV) and connectivity/short flags from OpenROAD PSM report."""
    info = {"vdd_mv": None, "gnd_mv": None, "connected": None, "errors": 0}
    cur_net = None
    for line in text.splitlines():
        mn = re.search(r"Net\s*:\s*(\S+)|analyze_power_grid.*-net\s+(\S+)", line)
        if mn:
            cur_net = (mn.group(1) or mn.group(2)).upper()
        md = re.search(r"Worstcase voltage\s*:\s*([\d.eE+-]+)\s*V.*drop.*:\s*([\d.eE+-]+)\s*V", line, flags=re.I)
        if not md:
            md2 = re.search(r"Worstcase\s+(?:IR\s+)?drop\s*:\s*([\d.eE+-]+)\s*(m?V)", line, flags=re.I)
            if md2:
                val = float(md2.group(1))
                mv = val if md2.group(2).lower() == "mv" else val * 1000.0
                if cur_net in ("VGND", "VSS", "GND"):
                    info["gnd_mv"] = max(info["gnd_mv"] or 0.0, mv)
                else:
                    info["vdd_mv"] = max(info["vdd_mv"] or 0.0, mv)
        else:
            mv = float(md.group(2)) * 1000.0
            if cur_net in ("VGND", "VSS", "GND"):
                info["gnd_mv"] = max(info["gnd_mv"] or 0.0, mv)
            else:
                info["vdd_mv"] = max(info["vdd_mv"] or 0.0, mv)
        if re.search(r"All shapes on net .* are connected|PSM-0040|0 unconnected", line, flags=re.I):
            if info["connected"] is None:
                info["connected"] = True
        if re.search(r"PSM-0043|PSM-0069|unconnected|short", line, flags=re.I) and "0 unconnected" not in line.lower():
            info["errors"] += 1
            info["connected"] = False
    return info


def _split_top_paths(all_paths):
    """Return (top_setup_paths[:3], top_hold_paths[:2], combined[:5]) deduplicated by endpoint."""
    key_fn = lambda p: (0 if p["status"] == "VIOLATED" else 1, p["slack_ns"])

    def _dedup(paths):
        ordered = sorted(paths, key=key_fn)
        seen = set()
        unique = []
        for p in ordered:
            sig = (p.get("corner"), p.get("type"), p.get("start"), p.get("end"))
            if sig in seen:
                continue
            seen.add(sig)
            unique.append(p)
        return unique

    setup = _dedup([p for p in all_paths if p["type"] == "max"])
    hold = _dedup([p for p in all_paths if p["type"] == "min"])
    top_setup = setup[:3]
    top_hold = hold[:2]
    # Fill remaining slots up to 5 if one bucket is empty
    combined = list(top_setup) + list(top_hold)
    if len(combined) < 5:
        extra = setup[3:] if len(top_hold) < 2 else hold[2:]
        combined.extend(extra[: 5 - len(combined)])
    return top_setup, top_hold, combined[:5]


def _corner_from_rpt_path(rpt: Path, sta_dir: Path) -> str:
    m = re.match(r"(nom_(?:slow|typ|fast)_[^.]+)\.", rpt.name)
    if m:
        return m.group(1)
    if rpt.parent != sta_dir:
        return rpt.parent.name
    return "default"


def _empty_summary(source: str, design: str):
    return {
        "source": source,
        "design": design,
        "has_metrics": False,
        "flow_errors": None,
        "synth_check_errors": None,
        "util_pct": None,
        "stdcell_util_pct": None,
        "inst_count": None,
        "wirelength_um": None,
        "corners": {},
        "top_setup_paths": [],
        "top_hold_paths": [],
        "top_paths": [],
        "max_slew_vios": None,
        "max_fanout_vios": None,
        "max_cap_vios": None,
        "magic_overlaps": None,
        "drc_route": None,
        "drc_klayout": None,
        "antenna_vios": None,
        "lvs_errors": None,
        "sram_stripes": None,
        "irdrop": {"vdd_mv": None, "gnd_mv": None, "connected": None, "errors": 0},
    }


def parse_run_dir(run_dir: Path):
    summary = _empty_summary(str(run_dir), run_dir.name)

    # 1. Load final/metrics.json (or newest metrics.json)
    mfile = run_dir / "final" / "metrics.json"
    if not mfile.exists():
        cands = sorted(run_dir.glob("**/metrics.json"))
        mfile = cands[-1] if cands else None
    if mfile and mfile.exists():
        summary["has_metrics"] = True
        m = json.loads(mfile.read_text(encoding="utf8"))
        summary["design"] = m.get("design__name", summary["design"])
        summary["flow_errors"] = m.get("flow__errors__count")
        summary["synth_check_errors"] = m.get("synthesis__check_error__count")
        summary["util_pct"] = m.get("design__instance__utilization")
        if summary["util_pct"] is not None and summary["util_pct"] <= 1.0:
            summary["util_pct"] *= 100.0
        summary["stdcell_util_pct"] = m.get("design__instance__utilization__stdcell")
        if summary["stdcell_util_pct"] is not None and summary["stdcell_util_pct"] <= 1.0:
            summary["stdcell_util_pct"] *= 100.0
        summary["inst_count"] = m.get("design__instance__count")
        summary["wirelength_um"] = m.get("route__wirelength")
        summary["drc_route"] = m.get("route__drc_errors")
        summary["drc_klayout"] = m.get("klayout__drc_error__count")
        summary["antenna_vios"] = m.get("route__antenna_violation__count", m.get("antenna__violating__nets"))
        summary["lvs_errors"] = m.get("design__lvs_error__count")
        summary["max_slew_vios"] = m.get("design__max_slew_violation__count")
        summary["max_fanout_vios"] = m.get("design__max_fanout_violation__count")
        summary["max_cap_vios"] = m.get("design__max_cap_violation__count")
        summary["magic_overlaps"] = m.get("magic__illegal_overlap__count")

        for k, v in m.items():
            if not isinstance(v, (int, float)):
                continue
            mc = re.match(r"timing__(setup|hold)__(ws|tns)__corner:(.+)$", k)
            if mc:
                kind, stat, corner = mc.groups()
                cdict = summary["corners"].setdefault(corner, {})
                cdict[f"{kind}_{'wns' if stat == 'ws' else 'tns'}"] = float(v)

        if not summary["corners"] and ("timing__setup__ws" in m or "timing__hold__ws" in m):
            summary["corners"]["default"] = {
                "setup_wns": m.get("timing__setup__ws"),
                "setup_tns": m.get("timing__setup__tns"),
                "hold_wns": m.get("timing__hold__ws"),
                "hold_tns": m.get("timing__hold__tns"),
            }
    else:
        # Check for early failure logs (e.g., pre_synth_chk.rpt, chk.rpt, harden_tail.log)
        for chk in sorted(run_dir.glob("*chk*.rpt")):
            txt = chk.read_text(encoding="utf8", errors="ignore")
            mp = re.search(r"Found and reported (\d+) problems", txt)
            if mp and int(mp.group(1)) > 0:
                summary["synth_check_errors"] = max(summary["synth_check_errors"] or 0, int(mp.group(1)))
        for tail in sorted(run_dir.glob("*harden*.log")):
            txt = tail.read_text(encoding="utf8", errors="ignore")
            if re.search(r"ERROR|failed|Traceback", txt):
                summary["flow_errors"] = max(summary["flow_errors"] or 0, 1)

    # 2. Scan post-PNR STA reports (supports full LibreLane trees and trimmed sta/*.rpt dirs)
    sta_dirs = sorted(run_dir.glob("*stapostpnr*")) or sorted(run_dir.glob("*sta*"))
    all_paths = []
    if sta_dirs:
        sta_dir = sta_dirs[-1]
        for rpt in sorted(sta_dir.glob("**/*.rpt")):
            if not re.search(r"(^|\.)(max|min|checks)(\.top\d+)?\.rpt$", rpt.name):
                continue
            corner = _corner_from_rpt_path(rpt, sta_dir)
            all_paths.extend(parse_sta_report_text(rpt.read_text(encoding="utf8", errors="ignore"), corner))
    top_setup, top_hold, combined = _split_top_paths(all_paths)
    summary["top_setup_paths"] = top_setup
    summary["top_hold_paths"] = top_hold
    summary["top_paths"] = combined

    # 3. Scan IR-drop reports (supports both full run subdirs and flat archived dirs)
    ir_files = (
        sorted(run_dir.glob("*irdropreport*/**/irdrop*.rpt"))
        + sorted(run_dir.glob("*irdropreport*/*.log"))
        + sorted(run_dir.glob("irdrop*.rpt"))
    )
    if ir_files:
        combined_ir = "\n".join(f.read_text(encoding="utf8", errors="ignore") for f in ir_files)
        summary["irdrop"] = parse_irdrop_text(combined_ir)

    # 4. Scan ExtendPowerStripes log
    pdn_logs = sorted(run_dir.glob("*extendpowerstripes*/*.log")) + sorted(run_dir.glob("*extendpowerstripes*.log"))
    if pdn_logs:
        txt = pdn_logs[-1].read_text(encoding="utf8", errors="ignore")
        vp = re.search(r"VPWR:\s*tidy:.*?(\d+)\s+stripes remain", txt)
        vg = re.search(r"VGND:\s*tidy:.*?(\d+)\s+stripes remain", txt)
        if vp or vg:
            summary["sram_stripes"] = f"VPWR={vp.group(1) if vp else '?'} / VGND={vg.group(1) if vg else '?'}"

    return summary


def parse_log_file(log_path: Path):
    txt = log_path.read_text(encoding="utf8", errors="ignore")
    summary = _empty_summary(str(log_path), log_path.stem)
    summary["irdrop"] = parse_irdrop_text(txt)

    md = re.search(r"Design(?:\s+name)?:\s*(\S+)", txt)
    if md:
        summary["design"] = md.group(1)

    mu = re.findall(r"(?:Design\s+utilization|design__instance__utilization)[^0-9]*([\d.]+)\s*%?", txt, flags=re.I)
    if mu:
        val = float(mu[-1])
        summary["util_pct"] = val * 100.0 if val <= 1.0 else val
        summary["has_metrics"] = True

    mi = re.findall(r"design__instance__count[^0-9]*(\d+)", txt)
    if mi:
        summary["inst_count"] = int(mi[-1])

    mw = re.findall(r"(?:Total wire length|route__wirelength)[^0-9]*([\d.]+)", txt, flags=re.I)
    if mw:
        summary["wirelength_um"] = float(mw[-1])

    for m in re.finditer(
        r"(nom_(?:slow|typ|fast)_\S+)\s+.*?(?:setup|max)[^-\d+]*([-\d.+]+).*?(?:hold|min)[^-\d+]*([-\d.+]+)",
        txt,
        flags=re.I,
    ):
        c = summary["corners"].setdefault(m.group(1), {})
        c["setup_wns"] = float(m.group(2))
        c["hold_wns"] = float(m.group(3))

    for m in re.finditer(r"timing__(setup|hold)__(ws|tns)__corner:(\S+)\s*[:=]\s*([-\d.+]+)", txt):
        kind, stat, corner, val = m.groups()
        c = summary["corners"].setdefault(corner, {})
        c[f"{kind}_{'wns' if stat == 'ws' else 'tns'}"] = float(val)

    if not summary["corners"]:
        wns = re.findall(r"wns\s+(?:max\s+)?([-\d.]+)", txt, flags=re.I)
        tns = re.findall(r"tns\s+(?:max\s+)?([-\d.]+)", txt, flags=re.I)
        hwns = re.findall(r"(?:hold\s+wns|wns\s+min)\s+([-\d.]+)", txt, flags=re.I)
        if wns or hwns:
            summary["corners"]["default"] = {
                "setup_wns": float(wns[-1]) if wns else None,
                "setup_tns": float(tns[-1]) if tns else None,
                "hold_wns": float(hwns[-1]) if hwns else None,
            }

    if summary["corners"]:
        summary["has_metrics"] = True

    paths = parse_sta_report_text(txt, default_corner="log")
    top_setup, top_hold, combined = _split_top_paths(paths)
    summary["top_setup_paths"] = top_setup
    summary["top_hold_paths"] = top_hold
    summary["top_paths"] = combined

    for pat, key in [
        (r"(?:Number of violations|route__drc_errors)[^0-9]*(\d+)", "drc_route"),
        (r"klayout__drc_error__count[^0-9]*(\d+)", "drc_klayout"),
        (r"(?:Found\s+(\d+)\s+pin\s+violations|route__antenna_violation__count[^0-9]*(\d+))", "antenna_vios"),
        (r"(?:design__lvs_error__count|Total errors)[^0-9]*(\d+)", "lvs_errors"),
        (r"design__max_slew_violation__count[^0-9]*(\d+)", "max_slew_vios"),
        (r"design__max_fanout_violation__count[^0-9]*(\d+)", "max_fanout_vios"),
        (r"design__max_cap_violation__count[^0-9]*(\d+)", "max_cap_vios"),
        (r"magic__illegal_overlap__count[^0-9]*(\d+)", "magic_overlaps"),
        (r"flow__errors__count[^0-9]*(\d+)", "flow_errors"),
        (r"synthesis__check_error__count[^0-9]*(\d+)", "synth_check_errors"),
    ]:
        matches = re.findall(pat, txt, flags=re.I)
        if matches:
            last = matches[-1]
            val = next(x for x in last if x) if isinstance(last, tuple) else last
            summary[key] = int(val)

    vp = re.search(r"VPWR:\s*tidy:.*?(\d+)\s+stripes remain", txt)
    vg = re.search(r"VGND:\s*tidy:.*?(\d+)\s+stripes remain", txt)
    if vp or vg:
        summary["sram_stripes"] = f"VPWR={vp.group(1) if vp else '?'} / VGND={vg.group(1) if vg else '?'}"

    return summary


EXPECTED_CORNER_GROUPS = ("slow", "typ", "fast")


def _parse_nonneg_int_state(val):
    """Return ('missing', None), ('ok', int), or ('malformed', None)."""
    if val is None:
        return "missing", None
    if isinstance(val, bool):
        return "malformed", None
    if isinstance(val, int):
        return ("ok", val) if val >= 0 else ("malformed", None)
    if isinstance(val, float):
        if math.isfinite(val) and val >= 0.0 and val.is_integer():
            return "ok", int(val)
        return "malformed", None
    return "malformed", None


def _parse_finite_float_state(val):
    """Return ('missing', None), ('ok', float), or ('malformed', None)."""
    if val is None:
        return "missing", None
    if isinstance(val, bool):
        return "malformed", None
    if isinstance(val, (int, float)):
        fval = float(val)
        return ("ok", fval) if math.isfinite(fval) else ("malformed", None)
    return "malformed", None


def _corner_matches_group(corner_name: str, group: str) -> bool:
    low = str(corner_name).strip().lower()
    return (
        low == group
        or f"_{group}_" in low
        or low.startswith(f"{group}_")
        or low.endswith(f"_{group}")
    )


def evaluate_status(s: dict) -> str:
    """Return 'FAIL', 'INCOMPLETE', 'WARN', or 'PASS' with strict schema completeness checks."""
    if not isinstance(s, dict):
        return "INCOMPLETE"

    malformed = False
    incomplete = False

    # 1. Explicit flow / synthesis failure checks
    flow_st, flow_val = _parse_nonneg_int_state(s.get("flow_errors"))
    synth_st, synth_val = _parse_nonneg_int_state(s.get("synth_check_errors"))
    if flow_st == "malformed" or synth_st == "malformed":
        malformed = True
    if (flow_val is not None and flow_val > 0) or (synth_val is not None and synth_val > 0):
        return "FAIL"

    # 2. Corner timing checks (explicit negative slacks fail; missing corners/slacks are incomplete)
    corners = s.get("corners")
    if corners is None:
        incomplete = True
        corners_dict = {}
    elif not isinstance(corners, dict):
        return "FAIL"
    else:
        corners_dict = corners

    matched_groups = {g: False for g in EXPECTED_CORNER_GROUPS}
    for cname, cdata in corners_dict.items():
        if not isinstance(cdata, dict):
            malformed = True
            continue
        sw_st, sw_val = _parse_finite_float_state(cdata.get("setup_wns"))
        hw_st, hw_val = _parse_finite_float_state(cdata.get("hold_wns"))
        if sw_st == "malformed" or hw_st == "malformed":
            malformed = True
        if (sw_val is not None and sw_val < 0.0) or (hw_val is not None and hw_val < 0.0):
            return "FAIL"
        if sw_st == "missing" or hw_st == "missing":
            incomplete = True
        else:
            for g in EXPECTED_CORNER_GROUPS:
                if _corner_matches_group(cname, g):
                    matched_groups[g] = True

    # 3. Sign-off & DRV numeric counts
    mandatory_counts = ("flow_errors", "drc_route", "antenna_vios", "lvs_errors")
    parsed_counts = {}
    for k in ("drc_route", "drc_klayout", "antenna_vios", "lvs_errors"):
        st, val = _parse_nonneg_int_state(s.get(k))
        if st == "malformed":
            malformed = True
        elif val is not None and val > 0:
            return "FAIL"
        parsed_counts[k] = (st, val)
    parsed_counts["flow_errors"] = (flow_st, flow_val)

    drv_values = {}
    for k in ("max_slew_vios", "max_fanout_vios", "max_cap_vios"):
        st, val = _parse_nonneg_int_state(s.get(k))
        if st == "malformed":
            malformed = True
        drv_values[k] = val

    # 4. IR-drop checks
    ir = s.get("irdrop")
    if ir is None:
        incomplete = True
        ir_dict = {}
    elif not isinstance(ir, dict):
        return "FAIL"
    else:
        ir_dict = ir

    if ir_dict:
        ir_err_st, ir_err_val = _parse_nonneg_int_state(ir_dict.get("errors"))
        if ir_err_st == "malformed":
            malformed = True
        elif ir_err_val is not None and ir_err_val > 0:
            return "FAIL"
        conn = ir_dict.get("connected")
        if conn is False:
            return "FAIL"
        if conn is not None and not isinstance(conn, bool):
            malformed = True
        vdd_st, vdd_val = _parse_finite_float_state(ir_dict.get("vdd_mv"))
        gnd_st, gnd_val = _parse_finite_float_state(ir_dict.get("gnd_mv"))
        if (
            vdd_st == "malformed"
            or gnd_st == "malformed"
            or (vdd_val is not None and vdd_val < 0.0)
            or (gnd_val is not None and gnd_val < 0.0)
        ):
            malformed = True
    else:
        ir_err_st, ir_err_val = "missing", None
        conn = None
        vdd_st, gnd_st = "missing", "missing"

    if malformed:
        return "FAIL"

    # 5. Complete schema enforcement: absent, empty, or null mandatory evidence -> INCOMPLETE
    has_metrics = s.get("has_metrics") is True
    all_expected_corners = bool(corners_dict) and all(matched_groups.values())
    all_mandatory_counts = all(parsed_counts[k][0] == "ok" for k in mandatory_counts)
    irdrop_complete = (
        bool(ir_dict)
        and conn is True
        and ir_err_st == "ok"
        and ir_err_val == 0
        and vdd_st == "ok"
        and gnd_st == "ok"
    )
    if (
        incomplete
        or not has_metrics
        or not all_expected_corners
        or not all_mandatory_counts
        or not irdrop_complete
    ):
        return "INCOMPLETE"

    drv_warn = any((drv_values[k] or 0) > 0 for k in ("max_slew_vios", "max_fanout_vios", "max_cap_vios"))
    klayout_skipped = parsed_counts["drc_klayout"][0] == "missing"
    if drv_warn or klayout_skipped:
        return "WARN"

    return "PASS"


def format_compact_report(s: dict) -> str:
    """Format strictly <= 25 lines of dense physical sign-off signal."""
    lines = []
    overall = evaluate_status(s)

    lines.append(f"=== LIBRELANE PHYSICAL SUMMARY [{overall}] :: {s.get('design', 'unknown')} ===")
    util_s = f"{s['util_pct']:.1f}%" if s.get("util_pct") is not None else "n/a"
    std_s = f"{s['stdcell_util_pct']:.1f}%" if s.get("stdcell_util_pct") is not None else "n/a"
    inst_s = f"{s['inst_count']:,}" if s.get("inst_count") is not None else "n/a"
    wl_s = f"{s['wirelength_um']:.0f} um" if s.get("wirelength_um") is not None else "n/a"
    lines.append(f"Area/Route : util={util_s} (stdcell={std_s}) | insts={inst_s} | WL={wl_s}")

    # Corner timing table (up to 4 corners)
    lines.append("Timing (STA):")
    corners = s.get("corners") or {}
    if corners:
        for cname in sorted(corners.keys())[:4]:
            c = corners[cname] or {}
            sw_v = c.get("setup_wns")
            hw_v = c.get("hold_wns")
            sw = _fmt_ns(sw_v)
            st = _fmt_ns(c.get("setup_tns"))
            hw = _fmt_ns(hw_v)
            ht = _fmt_ns(c.get("hold_tns"))
            if (isinstance(sw_v, (int, float)) and sw_v < 0) or (isinstance(hw_v, (int, float)) and hw_v < 0):
                tag = "VIO"
            elif sw_v is None or hw_v is None:
                tag = "INC"
            else:
                tag = "MET"
            lines.append(f"  [{tag}] {cname:<22} setup WNS={sw} TNS={st} | hold WNS={hw} TNS={ht}")
    else:
        lines.append("  (no STA corner metrics found — run incomplete or failed early)")

    # Top-5 timing paths split across worst setup (max, up to 3) + worst hold (min, up to 2)
    lines.append("Top-5 Timing Paths (Setup + Hold):")
    top_paths = s.get("top_paths") or []
    if top_paths:
        for i, p in enumerate(top_paths[:5], 1):
            lines.append(
                f"  {i}. [{p['status']:<8}] {p['slack_ns']:+.3f}ns ({p['corner']}/{p['type']}) "
                f"{p['start']} -> {p['end']}"
            )
    else:
        lines.append("  (no detailed path reports found)")

    def _cnt(v):
        return "n/a" if v is None else str(v)

    kl_s = "SKIPPED" if s.get("drc_klayout") is None else str(s.get("drc_klayout"))
    ir = s.get("irdrop") or {}
    vdd_s = f"{ir['vdd_mv']:.2f}mV" if ir.get("vdd_mv") is not None else "n/a"
    gnd_s = f"{ir['gnd_mv']:.2f}mV" if ir.get("gnd_mv") is not None else "n/a"
    conn_s = "OK" if ir.get("connected") is True else ("FAIL" if ir.get("connected") is False else "n/a")

    lines.append(
        f"DRV/Checks : FlowErr={_cnt(s.get('flow_errors'))} | SynthChk={_cnt(s.get('synth_check_errors'))} | "
        f"MaxSlew={_cnt(s.get('max_slew_vios'))} | MaxFanout={_cnt(s.get('max_fanout_vios'))} | "
        f"MaxCap={_cnt(s.get('max_cap_vios'))}"
    )
    lines.append(
        f"Sign-Off   : RouteDRC={_cnt(s.get('drc_route'))} | KLayoutDRC={kl_s} | "
        f"Antenna={_cnt(s.get('antenna_vios'))} | LVS={_cnt(s.get('lvs_errors'))} | "
        f"MagicOvlp={_cnt(s.get('magic_overlaps'))}"
    )
    lines.append(
        f"PDN/IR-Drop: Stripes={s.get('sram_stripes') or 'n/a'} | "
        f"VDD={vdd_s} GND={gnd_s} | Conn={conn_s} (errs={_cnt(ir.get('errors'))})"
    )

    assert len(lines) <= 25, f"Summary exceeded 25 lines ({len(lines)})"
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description="Compact <=25-line LibreLane/OpenROAD run summary parser.")
    ap.add_argument("target", type=Path, help="LibreLane run directory OR OpenROAD/LibreLane log file")
    ap.add_argument("--json", action="store_true", help="Emit JSON instead of compact text")
    args = ap.parse_args()

    if not args.target.exists():
        print(f"ERROR: path not found: {args.target}", file=sys.stderr)
        sys.exit(2)

    summary = parse_run_dir(args.target) if args.target.is_dir() else parse_log_file(args.target)
    if args.json:
        print(json.dumps(summary, indent=2))
    else:
        print(format_compact_report(summary))


if __name__ == "__main__":
    main()
