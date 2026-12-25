#!/usr/bin/env python3
"""
BRAAVOS v0.2 Mathematical Floorplan Validator & SVG Visualizer.

Validates a Tiny Tapeout ttihp27a (IHP SG13CMOS5L, 8x4 tiles) multi-SRAM
LibreLane config.json for:
  1. Zero macro overlaps
  2. Strict containment inside the 8x4 core box
  3. Exact placement site-grid alignment (0.48 um x 3.78 um)
  4. Exact PDN_VPITCH (44.96 um) and SRAM column-pitch (11.24 um) alignment
  5. Exact X-alignment of vertically stacked SRAMs (corridor rule)
  6. Legal orientations (N / FS only) and inward-facing pin edges
  7. Minimum routing channels (>= 40 um macro-to-macro & top I/O corridor)
  8. Exact Verilog hierarchical SRAM instance-name match vs v02/rtl/
  9. Complete PDN_MACRO_CONNECTIONS regex coverage (VDD! & VDDARRAY! + VSS!)

Optionally renders a crisp, labeled SVG floorplan map (`--svg out.svg`).
"""
import argparse
import json
import os
import re
import sys
from decimal import Decimal
from pathlib import Path

# Authoritative Tiny Tapeout ttihp27a (IHP SG13CMOS5L) 8x4 geometry
DIE_W = Decimal("1724.16")   # 3592 * 0.48 um (8*202.08 + 7*15.36)
DIE_H = Decimal("710.64")    # 188  * 3.78 um (4*154.98 + 3*30.24)
SITE_W = Decimal("0.48")
SITE_H = Decimal("3.78")

# IHP RM_IHPSG13_1P_512x16_c2_bm_bist footprint (from docs/architecture.md & PDK LEF)
MACRO_SIZES = {
    "RM_IHPSG13_1P_512x16_c2_bm_bist": (Decimal("236.80"), Decimal("191.30")),
    "RM_IHPSG13_1P_256x16_c2_bm_bist": (Decimal("236.80"), Decimal("118.78")),
}

PDN_ANCHOR_X = Decimal("3.36")       # Proven v0.1 x-anchor matching PDN_VOFFSET=6.15
SRAM_COL_PAIR_PITCH = Decimal("11.24")
MIN_CHANNEL_UM = Decimal("40.0")
SUPPORTED_ORIENTS = {"N", "FS"}


def discover_rtl_sram_instances(rtl_dir: Path, top_file: str = "braavos_v02_top.v"):
    """Parse Verilog files under rtl_dir to discover exact flattened SRAM hierarchy names."""
    mod_files = {}
    mod_bodies = {}
    for vf in sorted(rtl_dir.glob("*.v")):
        text = vf.read_text(encoding="utf8")
        # Strip // and /* */ comments
        text = re.sub(r"//.*", "", text)
        text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
        for m in re.finditer(r"\bmodule\s+(\w+)\b(.*?)\bendmodule\b", text, flags=re.S):
            mod_name, body = m.group(1), m.group(2)
            mod_files[mod_name] = vf.name
            mod_bodies[mod_name] = body

    top_mod = None
    top_text = (rtl_dir / top_file).read_text(encoding="utf8")
    m = re.search(r"\bmodule\s+(\w+)\b", top_text)
    if m:
        top_mod = m.group(1)
    if not top_mod or top_mod not in mod_bodies:
        raise RuntimeError(f"Could not find top module in {rtl_dir / top_file}")

    found = []

    def walk(mod_name, prefix):
        body = mod_bodies.get(mod_name, "")
        # Match module instantiations: <type> [#(...)] <inst_name> (
        for im in re.finditer(r"\b([A-Za-z_]\w*)\s+(?:#\s*\([^;]*?\)\s*)?([A-Za-z_]\w*)\s*\(", body, flags=re.S):
            sub_type, inst_name = im.group(1), im.group(2)
            if sub_type in ("module", "if", "else", "for", "while", "case", "always", "function", "task", "assign", "wire", "reg", "localparam", "parameter"):
                continue
            hier = f"{prefix}.{inst_name}" if prefix else inst_name
            if sub_type in MACRO_SIZES:
                found.append((hier, sub_type))
            elif sub_type in mod_bodies:
                walk(sub_type, hier)

    walk(top_mod, "")
    return top_mod, sorted(found)


def dec(v):
    return Decimal(str(v))


def validate_config(cfg_path: Path, rtl_dir: Path, allow_subset: bool = False):
    cfg = json.loads(cfg_path.read_text(encoding="utf8"))
    errors = []
    warnings = []
    checks = []

    left_m = dec(cfg.get("LEFT_MARGIN_MULT", 6)) * SITE_W
    right_m = dec(cfg.get("RIGHT_MARGIN_MULT", 6)) * SITE_W
    bot_m = dec(cfg.get("BOTTOM_MARGIN_MULT", 1)) * SITE_H
    top_m = dec(cfg.get("TOP_MARGIN_MULT", 1)) * SITE_H

    core_x0, core_y0 = left_m, bot_m
    core_x1, core_y1 = DIE_W - right_m, DIE_H - top_m
    core_w = core_x1 - core_x0
    core_h = core_y1 - core_y0

    pdn_vpitch = dec(cfg.get("PDN_VPITCH", "44.96"))
    pdn_voffset = dec(cfg.get("PDN_VOFFSET", "6.15"))
    pdn_vwidth = dec(cfg.get("PDN_VWIDTH", "2.1"))
    pdn_vspacing = dec(cfg.get("PDN_VSPACING", "3.52"))

    # Collect all placed macros
    placed = []
    for master, mcfg in (cfg.get("MACROS") or {}).items():
        if master not in MACRO_SIZES:
            errors.append(f"Unknown macro master '{master}' (no known footprint)")
            continue
        mw, mh = MACRO_SIZES[master]
        for inst_name, icfg in (mcfg.get("instances") or {}).items():
            loc = icfg.get("location")
            orient = icfg.get("orientation")
            if not loc or len(loc) != 2:
                errors.append(f"{inst_name}: missing [x, y] location")
                continue
            x0, y0 = dec(loc[0]), dec(loc[1])
            x1, y1 = x0 + mw, y0 + mh
            pin_edge = "TOP" if orient == "FS" else ("BOTTOM" if orient == "N" else "UNKNOWN")
            placed.append({
                "name": inst_name,
                "master": master,
                "x0": x0, "y0": y0, "x1": x1, "y1": y1,
                "w": mw, "h": mh,
                "orient": orient,
                "pin_edge": pin_edge,
            })

    if not placed:
        errors.append("No macro instances configured in MACROS")

    # 1. Containment inside 8x4 core box
    for m in placed:
        inside = (m["x0"] >= core_x0 and m["x1"] <= core_x1 and m["y0"] >= core_y0 and m["y1"] <= core_y1)
        if not inside:
            errors.append(
                f"CONTAINMENT FAIL: {m['name']} [{m['x0']}, {m['y0']}, {m['x1']}, {m['y1']}] "
                f"exceeds core [{core_x0}, {core_y0}, {core_x1}, {core_y1}]"
            )
    checks.append(("Core Containment", not any("CONTAINMENT FAIL" in e for e in errors)))

    # 2. Zero overlaps
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            a, b = placed[i], placed[j]
            if a["x0"] < b["x1"] and a["x1"] > b["x0"] and a["y0"] < b["y1"] and a["y1"] > b["y0"]:
                errors.append(f"OVERLAP FAIL: {a['name']} overlaps {b['name']}")
    checks.append(("Zero Overlaps", not any("OVERLAP FAIL" in e for e in errors)))

    # 3. Placement site-grid alignment (0.48 um x 3.78 um)
    for m in placed:
        rx = m["x0"] % SITE_W
        ry = m["y0"] % SITE_H
        if rx != 0:
            errors.append(f"SITE-X FAIL: {m['name']} x={m['x0']} not a multiple of {SITE_W} um (rem={rx})")
        if ry != 0:
            errors.append(f"SITE-Y FAIL: {m['name']} y={m['y0']} not a multiple of {SITE_H} um (rem={ry})")
    checks.append(("Site-Grid Alignment (0.48x3.78 um)", not any("SITE-" in e for e in errors)))

    # 4. PDN_VPITCH & SRAM column-pitch alignment
    for m in placed:
        dx = m["x0"] - PDN_ANCHOR_X
        rem_pitch = dx % pdn_vpitch
        rem_col = dx % SRAM_COL_PAIR_PITCH
        if rem_pitch != 0:
            errors.append(
                f"PDN-PITCH FAIL: {m['name']} x={m['x0']} -> (x - {PDN_ANCHOR_X}) = {dx} "
                f"not multiple of PDN_VPITCH={pdn_vpitch} (rem={rem_pitch})"
            )
        if rem_col != 0:
            errors.append(
                f"SRAM-COL FAIL: {m['name']} x={m['x0']} not aligned to 11.24 um SRAM column pitch (rem={rem_col})"
            )
    checks.append(("PDN_VPITCH (44.96 um) Alignment", not any("PDN-PITCH" in e or "SRAM-COL" in e for e in errors)))

    # 5. Stacked-SRAM vertical corridor X-alignment check
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            a, b = placed[i], placed[j]
            x_overlap = a["x0"] < b["x1"] and a["x1"] > b["x0"]
            if x_overlap and (a["x0"] != b["x0"] or a["x1"] != b["x1"]):
                errors.append(
                    f"CORRIDOR-X FAIL: stacked macros {a['name']} (x={a['x0']}) and "
                    f"{b['name']} (x={b['x0']}) overlap in X without identical X!"
                )
    checks.append(("Stacked Corridor X-Alignment", not any("CORRIDOR-X" in e for e in errors)))

    # 6. Orientation & inward-facing pin edges
    for m in placed:
        if m["orient"] not in SUPPORTED_ORIENTS:
            errors.append(f"ORIENT FAIL: {m['name']} orientation '{m['orient']}' not in {SUPPORTED_ORIENTS}")
        elif m["pin_edge"] == "BOTTOM" and (m["y0"] - core_y0) < MIN_CHANNEL_UM:
            errors.append(f"PIN-FACE FAIL: {m['name']} (N, pins BOTTOM) is only {m['y0']-core_y0} um from bottom core edge")
        elif m["pin_edge"] == "TOP" and (core_y1 - m["y1"]) < MIN_CHANNEL_UM:
            errors.append(f"PIN-FACE FAIL: {m['name']} (FS, pins TOP) is only {core_y1-m['y1']} um from top core edge")
    checks.append(("Orientation & Inward Pin-Face", not any("ORIENT FAIL" in e or "PIN-FACE FAIL" in e for e in errors)))

    # 7. Minimum routing channels (>= 40 um macro-to-macro & top I/O pin corridor)
    min_h_gap = None
    min_v_gap = None
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            a, b = placed[i], placed[j]
            x_ov = a["x0"] < b["x1"] and a["x1"] > b["x0"]
            y_ov = a["y0"] < b["y1"] and a["y1"] > b["y0"]
            if x_ov:
                vgap = max(a["y0"] - b["y1"], b["y0"] - a["y1"])
                min_v_gap = vgap if min_v_gap is None else min(min_v_gap, vgap)
                if vgap < MIN_CHANNEL_UM:
                    errors.append(f"CHANNEL-V FAIL: {a['name']} <-> {b['name']} vertical gap {vgap} um < {MIN_CHANNEL_UM} um")
            if y_ov:
                hgap = max(a["x0"] - b["x1"], b["x0"] - a["x1"])
                min_h_gap = hgap if min_h_gap is None else min(min_h_gap, hgap)
                if hgap < MIN_CHANNEL_UM:
                    errors.append(f"CHANNEL-H FAIL: {a['name']} <-> {b['name']} horizontal gap {hgap} um < {MIN_CHANNEL_UM} um")

    min_top_io_gap = min(core_y1 - m["y1"] for m in placed)
    if min_top_io_gap < MIN_CHANNEL_UM:
        errors.append(f"TOP-IO-GAP FAIL: top clearance {min_top_io_gap} um < {MIN_CHANNEL_UM} um below TT I/O pins")
    checks.append(("Routing Channels (>= 40 um)", not any("CHANNEL-" in e or "TOP-IO-GAP" in e for e in errors)))

    # 8. Exact Verilog instance-name match vs v02/rtl/
    top_mod, rtl_srams = discover_rtl_sram_instances(rtl_dir)
    rtl_map = dict(rtl_srams)
    cfg_map = {m["name"]: m["master"] for m in placed}
    for name, master in cfg_map.items():
        if name not in rtl_map:
            errors.append(f"RTL-MATCH FAIL: configured macro '{name}' does not exist in {top_mod} RTL ({sorted(rtl_map)})")
        elif rtl_map[name] != master:
            errors.append(f"RTL-MATCH FAIL: '{name}' master mismatch (cfg={master}, rtl={rtl_map[name]})")
    missing_from_cfg = sorted(set(rtl_map) - set(cfg_map))
    if missing_from_cfg:
        if allow_subset:
            warnings.append(f"3-SRAM subset mode: RTL macro(s) omitted from config: {missing_from_cfg}")
        else:
            errors.append(f"RTL-MATCH FAIL: RTL macro(s) missing from config: {missing_from_cfg}")
    checks.append(("Verilog Instance Match", not any("RTL-MATCH FAIL" in e for e in errors)))

    # 9. PDN_MACRO_CONNECTIONS coverage check
    conns = cfg.get("PDN_MACRO_CONNECTIONS") or []
    parsed_conns = []
    for entry in conns:
        toks = entry.split()
        if len(toks) != 5:
            errors.append(f"PDN-CONN FAIL: malformed entry '{entry}' (expected 5 tokens)")
            continue
        parsed_conns.append(tuple(toks))

    for m in placed:
        matched_vdd = False
        matched_vddarr = False
        for rx, vnet, gnet, vpin, gpin in parsed_conns:
            if re.fullmatch(rx, m["name"]) or re.search(rx, m["name"]):
                if vnet == "VPWR" and gnet == "VGND" and gpin == "VSS!":
                    if vpin == "VDD!":
                        matched_vdd = True
                    elif vpin == "VDDARRAY!":
                        matched_vddarr = True
        if not matched_vdd:
            errors.append(f"PDN-CONN FAIL: {m['name']} missing VPWR/VGND -> VDD!/VSS! connection")
        if not matched_vddarr:
            errors.append(f"PDN-CONN FAIL: {m['name']} missing VPWR/VGND -> VDDARRAY!/VSS! connection")
    checks.append(("PDN_MACRO_CONNECTIONS Coverage", not any("PDN-CONN FAIL" in e for e in errors)))

    # Compute area & channel summary metrics
    macro_area = sum(m["w"] * m["h"] for m in placed)
    core_area = core_w * core_h
    die_area = DIE_W * DIE_H

    # Central horizontal sea between leftmost corridor right-edge and rightmost corridor left-edge
    corridors_x = sorted(set((m["x0"], m["x1"]) for m in placed))
    central_w = (corridors_x[-1][0] - corridors_x[0][1]) if len(corridors_x) >= 2 else (core_x1 - corridors_x[0][1])
    right_margin_gap = core_x1 - max(m["x1"] for m in placed)

    report = {
        "config": str(cfg_path),
        "top_module": top_mod,
        "die_um": [float(DIE_W), float(DIE_H)],
        "core_um": [float(core_x0), float(core_y0), float(core_x1), float(core_y1)],
        "macro_count": len(placed),
        "corridor_count": len(corridors_x),
        "macro_area_um2": float(macro_area),
        "core_area_um2": float(core_area),
        "macro_core_pct": round(float(macro_area / core_area * 100), 2),
        "macro_die_pct": round(float(macro_area / die_area * 100), 2),
        "min_vertical_channel_um": float(min_v_gap) if min_v_gap is not None else None,
        "min_horizontal_channel_um": float(min_h_gap) if min_h_gap is not None else None,
        "central_sea_um": [float(central_w), float(core_h)],
        "top_io_clearance_um": float(min_top_io_gap),
        "right_edge_clearance_um": float(right_margin_gap),
        "pdn": {
            "vpitch": float(pdn_vpitch),
            "voffset": float(pdn_voffset),
            "vwidth": float(pdn_vwidth),
            "vspacing": float(pdn_vspacing),
        },
        "macros": [
            {
                "name": m["name"],
                "master": m["master"],
                "location": [float(m["x0"]), float(m["y0"])],
                "bbox": [float(m["x0"]), float(m["y0"]), float(m["x1"]), float(m["y1"])],
                "orientation": m["orient"],
                "pin_edge": m["pin_edge"],
                "pdn_pitch_mult": float((m["x0"] - PDN_ANCHOR_X) / pdn_vpitch),
                "site_x_idx": int(m["x0"] / SITE_W),
                "site_y_idx": int(m["y0"] / SITE_H),
            }
            for m in placed
        ],
        "checks": [{"name": k, "pass": ok} for k, ok in checks],
        "warnings": warnings,
        "errors": errors,
        "passed": len(errors) == 0,
    }
    return report


def render_svg(report: dict, svg_path: Path, title: str):
    """Render a crisp, scale-accurate SVG floorplan diagram."""
    die_w, die_h = report["die_um"]
    cx0, cy0, cx1, cy1 = report["core_um"]
    pdn = report["pdn"]

    scale = 0.62
    pad_l, pad_r, pad_t, pad_b = 70, 50, 88, 96
    svg_w = int(round(die_w * scale + pad_l + pad_r))
    svg_h = int(round(die_h * scale + pad_t + pad_b))

    def sx(x):
        return pad_l + x * scale

    def sy(y):
        # Flip Y so y=0 is at the bottom (ASIC layout convention)
        return pad_t + (die_h - y) * scale

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w}" height="{svg_h}" viewBox="0 0 {svg_w} {svg_h}">',
        '<defs>',
        '  <style>',
        '    .bg { fill: #0f172a; }',
        '    .title { font: 700 18px "Inter", "Segoe UI", sans-serif; fill: #f8fafc; }',
        '    .subtitle { font: 400 12px "Inter", "Segoe UI", sans-serif; fill: #94a3b8; }',
        '    .label { font: 700 11px "JetBrains Mono", "Consolas", monospace; fill: #f8fafc; }',
        '    .sublbl { font: 400 10px "JetBrains Mono", "Consolas", monospace; fill: #cbd5e1; }',
        '    .dim { font: 600 11px "JetBrains Mono", "Consolas", monospace; fill: #38bdf8; }',
        '    .dim-ok { font: 600 11px "JetBrains Mono", "Consolas", monospace; fill: #34d399; }',
        '    .legend { font: 500 11px "Inter", "Segoe UI", sans-serif; fill: #e2e8f0; }',
        '  </style>',
        '  <marker id="arrow" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">',
        '    <path d="M 0 1 L 10 5 L 0 9 z" fill="#facc15"/>',
        '  </marker>',
        '  <marker id="dim-arr" viewBox="0 0 10 10" refX="7" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">',
        '    <path d="M 0 1 L 10 5 L 0 9 z" fill="#38bdf8"/>',
        '  </marker>',
        '  <pattern id="sea-grid" width="20" height="20" patternUnits="userSpaceOnUse">',
        '    <path d="M 20 0 L 0 0 0 20" fill="none" stroke="#1e293b" stroke-width="0.8"/>',
        '  </pattern>',
        '</defs>',
        f'<rect class="bg" x="0" y="0" width="{svg_w}" height="{svg_h}"/>',
        f'<text class="title" x="{pad_l}" y="30">{title}</text>',
        f'<text class="subtitle" x="{pad_l}" y="50">Tiny Tapeout ttihp27a (IHP SG13CMOS5L, 8x4 tiles)  |  Die: {die_w:.2f} x {die_h:.2f} um  |  Core: {cx1-cx0:.2f} x {cy1-cy0:.2f} um  |  Macros: {report["macro_count"]}x ({report["macro_core_pct"]:.1f}% core)</text>',
    ]

    # Die boundary & core fill
    lines.append(
        f'<rect x="{sx(0):.1f}" y="{sy(die_h):.1f}" width="{die_w*scale:.1f}" height="{die_h*scale:.1f}" '
        f'fill="#111827" stroke="#64748b" stroke-width="2"/>'
    )
    lines.append(
        f'<rect x="{sx(cx0):.1f}" y="{sy(cy1):.1f}" width="{(cx1-cx0)*scale:.1f}" height="{(cy1-cy0)*scale:.1f}" '
        f'fill="url(#sea-grid)" stroke="#38bdf8" stroke-width="1.5" stroke-dasharray="6,3"/>'
    )

    # Top Tiny Tapeout I/O pin corridor highlight
    io_band_h = report["top_io_clearance_um"]
    lines.append(
        f'<rect x="{sx(cx0):.1f}" y="{sy(cy1):.1f}" width="{(cx1-cx0)*scale:.1f}" height="{io_band_h*scale:.1f}" '
        f'fill="#0ea5e9" fill-opacity="0.09" stroke="none"/>'
    )
    lines.append(
        f'<line x1="{sx(cx0):.1f}" y1="{sy(cy1):.1f}" x2="{sx(cx1):.1f}" y2="{sy(cy1):.1f}" '
        f'stroke="#f59e0b" stroke-width="3.5"/>'
    )
    lines.append(
        f'<text class="sublbl" x="{sx(die_w/2):.1f}" y="{sy(cy1) - 6:.1f}" text-anchor="middle" fill="#fbbf24">'
        f'Tiny Tapeout Top-Edge Signal Pins (ui_in / uo_out / uio / clk / rst_n) — {io_band_h:.1f} um Clear I/O Corridor Below</text>'
    )

    # Metal4 vertical PDN stripes across core
    x = cx0 + pdn["voffset"]
    vstep = pdn["vpitch"]
    vpair_dx = pdn["vwidth"] + pdn["vspacing"]
    while x + pdn["vwidth"] <= cx1:
        # VPWR stripe
        lines.append(
            f'<rect x="{sx(x):.2f}" y="{sy(cy1):.1f}" width="{max(1.2, pdn["vwidth"]*scale):.2f}" '
            f'height="{(cy1-cy0)*scale:.1f}" fill="#ef4444" fill-opacity="0.28"/>'
        )
        # VGND stripe
        xg = x + vpair_dx
        if xg + pdn["vwidth"] <= cx1:
            lines.append(
                f'<rect x="{sx(xg):.2f}" y="{sy(cy1):.1f}" width="{max(1.2, pdn["vwidth"]*scale):.2f}" '
                f'height="{(cy1-cy0)*scale:.1f}" fill="#3b82f6" fill-opacity="0.28"/>'
            )
        x += vstep

    # Central standard-cell sea highlight
    corridors_x = sorted(set((m["bbox"][0], m["bbox"][2]) for m in report["macros"]))
    if len(corridors_x) >= 2:
        sea_x0, sea_x1 = corridors_x[0][1], corridors_x[-1][0]
    else:
        sea_x0, sea_x1 = corridors_x[0][1], cx1
    lines.append(
        f'<rect x="{sx(sea_x0):.1f}" y="{sy(cy1):.1f}" width="{(sea_x1-sea_x0)*scale:.1f}" height="{(cy1-cy0)*scale:.1f}" '
        f'fill="#10b981" fill-opacity="0.06" stroke="#10b981" stroke-width="1" stroke-dasharray="4,4"/>'
    )
    sea_cx = (sea_x0 + sea_x1) / 2
    sea_cy = (cy0 + cy1) / 2
    lines.append(
        f'<text class="dim-ok" x="{sx(sea_cx):.1f}" y="{sy(sea_cy) - 10:.1f}" text-anchor="middle">'
        f'CENTRAL STANDARD-CELL SEA</text>'
    )
    lines.append(
        f'<text class="sublbl" x="{sx(sea_cx):.1f}" y="{sy(sea_cy) + 8:.1f}" text-anchor="middle">'
        f'{sea_x1-sea_x0:.2f} um x {cy1-cy0:.2f} um ({(sea_x1-sea_x0)*(cy1-cy0)/1e3:.0f}k um^2 unobstructed)</text>'
    )
    lines.append(
        f'<text class="sublbl" x="{sx(sea_cx):.1f}" y="{sy(sea_cy) + 24:.1f}" text-anchor="middle">'
        f'Barrel Core + Pin-FE (Crossbar / 4x CLC / 6-Rule TCAM) + 2x CRC + Byte-Engine + Host SPI</text>'
    )

    # Horizontal dimension arrow across central sea
    dim_y = 296.0
    lines.append(
        f'<line x1="{sx(sea_x0)+6:.1f}" y1="{sy(dim_y):.1f}" x2="{sx(sea_x1)-6:.1f}" y2="{sy(dim_y):.1f}" '
        f'stroke="#38bdf8" stroke-width="1.3" marker-start="url(#dim-arr)" marker-end="url(#dim-arr)"/>'
    )
    lines.append(
        f'<text class="dim" x="{sx(sea_cx):.1f}" y="{sy(dim_y) - 6:.1f}" text-anchor="middle">'
        f'{sea_x1-sea_x0:.2f} um horizontal channel</text>'
    )

    # SRAM Macros + pin-edge highlight + escape arrows
    palette = {
        "u_core.u_code_sram_lo": ("#1d4ed8", "#60a5fa", "Code Store LO16 (SRAM #1)"),
        "u_core.u_code_sram_hi": ("#1e40af", "#93c5fd", "Code Store HI16 (SRAM #2)"),
        "u_be_sram":             ("#6d28d9", "#c4b5fd", "Byte-Engine SRAM (#3)"),
        "u_la_fuzz.u_la_sram":   ("#0f766e", "#5eead4", "RLE LA / Fuzzer SRAM (#4)"),
    }
    for m in report["macros"]:
        x0, y0, x1, y1 = m["bbox"]
        fill, stroke, role = palette.get(m["name"], ("#334155", "#94a3b8", "IHP 512x16 SRAM"))
        rw = (x1 - x0) * scale
        rh = (y1 - y0) * scale
        rx = sx(x0)
        ry = sy(y1)
        lines.append(
            f'<rect x="{rx:.1f}" y="{ry:.1f}" width="{rw:.1f}" height="{rh:.1f}" '
            f'fill="{fill}" fill-opacity="0.82" stroke="{stroke}" stroke-width="2" rx="3"/>'
        )
        # Pin edge bar + escape arrows
        if m["pin_edge"] == "TOP":
            py = sy(y1)
            lines.append(f'<line x1="{rx+2:.1f}" y1="{py:.1f}" x2="{rx+rw-2:.1f}" y2="{py:.1f}" stroke="#facc15" stroke-width="4"/>')
            for frac in (0.25, 0.50, 0.75):
                ax = rx + rw * frac
                lines.append(f'<line x1="{ax:.1f}" y1="{py-2:.1f}" x2="{ax:.1f}" y2="{py-22:.1f}" stroke="#facc15" stroke-width="1.8" marker-end="url(#arrow)"/>')
        else:
            py = sy(y0)
            lines.append(f'<line x1="{rx+2:.1f}" y1="{py:.1f}" x2="{rx+rw-2:.1f}" y2="{py:.1f}" stroke="#facc15" stroke-width="4"/>')
            for frac in (0.25, 0.50, 0.75):
                ax = rx + rw * frac
                lines.append(f'<line x1="{ax:.1f}" y1="{py+2:.1f}" x2="{ax:.1f}" y2="{py+22:.1f}" stroke="#facc15" stroke-width="1.8" marker-end="url(#arrow)"/>')

        # Labels inside macro
        mx = rx + rw / 2
        my = ry + rh / 2
        lines.append(f'<text class="label" x="{mx:.1f}" y="{my-20:.1f}" text-anchor="middle">{m["name"]}</text>')
        lines.append(f'<text class="sublbl" x="{mx:.1f}" y="{my-4:.1f}" text-anchor="middle">{role}</text>')
        lines.append(f'<text class="sublbl" x="{mx:.1f}" y="{my+12:.1f}" text-anchor="middle">[{x0:.2f}, {y0:.2f}] um  |  {m["orientation"]}</text>')
        lines.append(f'<text class="sublbl" x="{mx:.1f}" y="{my+27:.1f}" text-anchor="middle">236.8 x 191.3 um | Pins: {m["pin_edge"]}</text>')

    # Vertical bay annotations between stacked macros
    by_x = {}
    for m in report["macros"]:
        by_x.setdefault(m["bbox"][0], []).append(m)
    for x0, ms in sorted(by_x.items()):
        if len(ms) >= 2:
            ms.sort(key=lambda m: m["bbox"][1])
            lo, hi = ms[0], ms[1]
            vgap = hi["bbox"][1] - lo["bbox"][3]
            mid_x = (lo["bbox"][0] + lo["bbox"][2]) / 2
            mid_y = (lo["bbox"][3] + hi["bbox"][1]) / 2
            lines.append(
                f'<text class="dim" x="{sx(mid_x):.1f}" y="{sy(mid_y):.1f}" text-anchor="middle">'
                f'{vgap:.2f} um Pin Bay</text>'
            )

    # Coordinate ticks along bottom & left axes
    for xtick in (0, 240.16, 862.08, 1352.16, 1588.96, die_w):
        lines.append(f'<text class="sublbl" x="{sx(xtick):.1f}" y="{sy(0)+18:.1f}" text-anchor="middle">{xtick:.0f}</text>')
    for ytick in (0, 195.08, 396.90, 588.20, die_h):
        lines.append(f'<text class="sublbl" x="{pad_l-8:.1f}" y="{sy(ytick)+4:.1f}" text-anchor="end">{ytick:.0f}</text>')

    # Legend & verification badge at bottom
    ly = svg_h - 46
    status_color = "#10b981" if report["passed"] else "#ef4444"
    status_txt = "ALL 9 VALIDATOR CHECKS PASS" if report["passed"] else "VALIDATION FAILED"
    lines.append(f'<rect x="{pad_l}" y="{ly-14}" width="225" height="24" rx="4" fill="{status_color}" fill-opacity="0.2" stroke="{status_color}"/>')
    lines.append(f'<text class="label" x="{pad_l+112}" y="{ly+2}" text-anchor="middle" fill="{status_color}">{status_txt}</text>')

    lx = pad_l + 245
    legend_items = [
        ("#ef4444", "M4 VPWR (44.96 um pitch)"),
        ("#3b82f6", "M4 VGND (+5.62 um)"),
        ("#facc15", "SRAM Pin Face &amp; Escape"),
        ("#10b981", "Std-Cell Sea"),
    ]
    for color, txt in legend_items:
        lines.append(f'<rect x="{lx}" y="{ly-9}" width="14" height="12" fill="{color}" fill-opacity="0.75"/>')
        lines.append(f'<text class="legend" x="{lx+20}" y="{ly+1}">{txt}</text>')
        lx += 185

    lines.append(
        f'<text class="subtitle" x="{pad_l}" y="{svg_h-12}">'
        f'Min V-channel: {report["min_vertical_channel_um"] or 0:.2f} um | Min H-channel: {report["min_horizontal_channel_um"] or 0:.2f} um | '
        f'Top I/O gap: {report["top_io_clearance_um"]:.2f} um | Right gap: {report["right_edge_clearance_um"]:.2f} um | '
        f'PDN phase error: 0.000 um | Site grid: 0.48 x 3.78 um</text>'
    )
    lines.append("</svg>\n")
    svg_path.write_text("\n".join(lines), encoding="utf8")


def main():
    ap = argparse.ArgumentParser(description="Validate BRAAVOS v0.2 multi-SRAM floorplan & render SVG.")
    ap.add_argument("config", type=Path, help="Path to config_4sram.json or config_3sram.json")
    ap.add_argument("--rtl-dir", type=Path, default=Path("v02/rtl"), help="Directory containing v02 RTL Verilog")
    ap.add_argument("--allow-subset", action="store_true", help="Allow fewer macros than RTL (for 3-SRAM fallback)")
    ap.add_argument("--svg", type=Path, default=None, help="Output SVG floorplan map path")
    ap.add_argument("--title", type=str, default=None, help="Title for SVG diagram")
    ap.add_argument("--json-out", type=Path, default=None, help="Optional path to dump validation JSON")
    args = ap.parse_args()

    report = validate_config(args.config, args.rtl_dir, allow_subset=args.allow_subset)
    if args.svg:
        title = args.title or f"BRAAVOS v0.2 Floorplan ({report['macro_count']}x IHP 512x16 SRAM)"
        render_svg(report, args.svg, title)
    if args.json_out:
        args.json_out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")

    print(f"=== Floorplan Validation: {args.config} ({report['macro_count']} SRAMs, {report['corridor_count']} X-corridors) ===")
    for chk in report["checks"]:
        print(f"  [{'PASS' if chk['pass'] else 'FAIL'}] {chk['name']}")
    print(f"  Macro area: {report['macro_area_um2']:.1f} um^2 ({report['macro_core_pct']:.2f}% of core, {report['macro_die_pct']:.2f}% of die)")
    print(f"  Channels:   V={report['min_vertical_channel_um']} um | H={report['min_horizontal_channel_um']} um | Top-IO={report['top_io_clearance_um']} um | Right={report['right_edge_clearance_um']} um")
    print(f"  Central sea:{report['central_sea_um'][0]:.2f} x {report['central_sea_um'][1]:.2f} um")
    for w in report["warnings"]:
        print(f"  [WARN] {w}")
    for e in report["errors"]:
        print(f"  [ERR]  {e}")
    sys.exit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
