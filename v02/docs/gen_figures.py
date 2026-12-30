#!/usr/bin/env python3
"""BRAAVOS Publication-Grade Figures & Interactive Visual Showcase Generator.

Generates all 6 high-resolution technical figures into docs/figures/ from
verified RTL/physical/verification data (zero hardcoded user home paths):
  1. die_gds_v03_annotated.png   — Real Tiny Tapeout v0.3 (5c15dbb) GDS render
  2. die_gds_v04_annotated.png   — Real Tiny Tapeout v0.4-exp (faf8f4d) GDS render
  3. architecture_overview.{svg,png}
  4. vliw_isa_and_tdm_wheel.{svg,png}
  5. live_waveforms_showcase.png
  6. verification_and_sdf_dashboard.png

Optionally builds a self-contained interactive HTML visual gallery (--html-out)
with embedded base64 assets and a live v0.3 <-> v0.4-exp die comparison slider.
"""

from __future__ import annotations

import argparse
import base64
import html as html_mod
import io
import math
import os
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from PIL import Image

Image.MAX_IMAGE_PIXELS = None

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT_DIR = REPO_ROOT / "docs" / "figures"

FONT_SANS = "'Lato', 'Liberation Sans', 'DejaVu Sans', sans-serif"
FONT_MONO = "'DejaVu Sans Mono', 'Liberation Mono', monospace"


# ---------------------------------------------------------------------------
# SVG -> High-DPI PNG Rasterizer (Chrome headless primary, rsvg/cairo fallback)
# ---------------------------------------------------------------------------

def _find_chrome() -> Optional[str]:
    for cand in ("google-chrome", "chromium", "chromium-browser"):
        p = shutil.which(cand)
        if p:
            return p
    return None


def rasterize_svg_to_png(
    svg_text: str,
    out_png: Path,
    css_w: int,
    css_h: int,
    scale: int = 2,
    bg_hex: str = "#0B1120",
) -> None:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    chrome = _find_chrome()
    if chrome:
        with tempfile.TemporaryDirectory(prefix="braavos_fig_") as td:
            html_path = Path(td) / "fig.html"
            html_doc = (
                "<!DOCTYPE html><html><head><meta charset='utf-8'><style>"
                f"*{{margin:0;padding:0;box-sizing:border-box;}}"
                f"html,body{{width:{css_w}px;height:{css_h}px;overflow:hidden;background:{bg_hex};}}"
                f"svg{{display:block;width:{css_w}px;height:{css_h}px;}}"
                "</style></head><body>"
                f"{svg_text}"
                "</body></html>"
            )
            html_path.write_text(html_doc, encoding="utf-8")
            cmd = [
                chrome,
                "--headless=new",
                "--disable-gpu",
                "--no-sandbox",
                "--disable-dev-shm-usage",
                "--hide-scrollbars",
                f"--force-device-scale-factor={scale}",
                f"--window-size={css_w},{css_h}",
                f"--screenshot={out_png}",
                html_path.as_uri(),
            ]
            res = subprocess.run(cmd, capture_output=True, text=True)
            if res.returncode != 0 or not out_png.exists():
                raise RuntimeError(f"Chrome screenshot failed: {res.stderr}")
            return

    rsvg = shutil.which("rsvg-convert")
    if rsvg:
        with tempfile.TemporaryDirectory(prefix="braavos_fig_") as td:
            svg_path = Path(td) / "fig.svg"
            svg_path.write_text(svg_text, encoding="utf-8")
            subprocess.run(
                [rsvg, "-w", str(css_w * scale), "-h", str(css_h * scale), "-o", str(out_png), str(svg_path)],
                check=True,
            )
            return

    raise RuntimeError("No SVG rasterizer found (need google-chrome, chromium, or rsvg-convert).")


def _b64_png_resized(src_png: Path, target_w: int) -> Tuple[str, int, int]:
    im = Image.open(src_png).convert("RGB")
    w, h = im.size
    th = int(round(h * target_w / w))
    im_s = im.resize((target_w, th), Image.Resampling.LANCZOS)
    buf = io.BytesIO()
    im_s.save(buf, format="PNG", optimize=True)
    return base64.b64encode(buf.getvalue()).decode("ascii"), target_w, th


def _esc(s: str) -> str:
    return html_mod.escape(s, quote=True)


# ---------------------------------------------------------------------------
# Figure 1A & 1B: Annotated Routed Layout GDS Floorplan (v0.3 & v0.4-exp)
# ---------------------------------------------------------------------------

DIE_SPECS: Dict[str, dict] = {
    "v03": {
        "tag": "v0.3",
        "badge": "FROZEN ROUTED LAYOUT",
        "badge_bg": "#1D4ED8",
        "title": "BRAAVOS Frozen Routed Layout — v0.3 (5c15dbb)",
        "subtitle": "tt_um_lucasew0_braavos_v02 · IHP sg13cmos5l (130 nm, 5-Metal) · Tiny Tapeout 8×4 Tiles · CI Run 52581332797",
        "stdcells": "45,854",
        "total_inst": "91,027",
        "seq_ffs": "4,210",
        "util_tot": "70.6%",
        "util_std": "65.5%",
        "wirelen": "2.24 m",
        "vias": "299,474",
        "diodes": "75",
        "sta": [
            ("Slow", "1.08V 125°C", "64.82 MHz", "+1.24 ns", "+0.73 ns", "0"),
            ("Typ",  "1.20V  25°C", "102.25 MHz", "+6.89 ns", "+0.33 ns", "0"),
            ("Fast", "1.32V -40°C", "152.67 MHz", "+9.68 ns", "+0.12 ns", "0"),
        ],
        "slew_slow": "48 total (5 SRAM)",
        "slew_fast": "1 (0 stdcell)",
        "equiv_cells": "9,405 $equiv",
        "sdf_note": "42/42 PASS · 0 X/Z · MISO/UIO/SRAM strictly monotonic",
        "accent": "#38BDF8",
    },
    "v04": {
        "tag": "v0.4-exp",
        "badge": "EXPERIMENTAL ROUTED LAYOUT (v0.4-exp)",
        "badge_bg": "#059669",
        "title": "BRAAVOS Experimental Routed Layout — v0.4-exp (faf8f4d)",
        "subtitle": "tt_um_lucasew0_braavos_v02 · IHP sg13cmos5l (130 nm, 5-Metal) · 2.17× Fetch-Ahead BE + Transactional DMA · CI Run 52480192823",
        "stdcells": "48,198",
        "total_inst": "91,861",
        "seq_ffs": "4,281",
        "util_tot": "73.0%",
        "util_std": "68.3%",
        "wirelen": "2.44 m",
        "vias": "328,445",
        "diodes": "50",
        "sta": [
            ("Slow", "1.08V 125°C", "63.63 MHz", "+0.95 ns", "+0.57 ns", "0"),
            ("Typ",  "1.20V  25°C", "100.02 MHz", "+6.67 ns", "+0.29 ns", "0"),
            ("Fast", "1.32V -40°C", "146.11 MHz", "+9.52 ns", "+0.09 ns", "0"),
        ],
        "slew_slow": "27 total (2 SRAM)",
        "slew_fast": "0 (clean!)",
        "equiv_cells": "9,552 $equiv",
        "sdf_note": "42/42 PASS · 0 X/Z · 16/16 Routed 2-FF CDC Clean",
        "accent": "#10B981",
    },
}


def build_die_gds_svg(spec_key: str, gds_png_path: Path) -> Tuple[str, int, int]:
    sp = DIE_SPECS[spec_key]
    W, H = 1200, 560

    # Embed sharp downsampled GDS PNG (2400px wide for crisp 2x rendering)
    gds_b64, _, _ = _b64_png_resized(gds_png_path, target_w=2400)

    # Exact die & macro geometry from DEF / src/config.json (um)
    die_w, die_h = 1724.16, 710.64
    sram_w, sram_h = 236.80, 191.30

    # GDS viewport placement in SVG coordinate space
    gds_x = 46.0
    gds_y = 118.0
    gds_w = 816.0
    gds_h = gds_w * (die_h / die_w)  # 336.32 px -> exact aspect ratio!
    sx = gds_w / die_w
    sy = gds_h / die_h

    def um_to_svg_rect(mx: float, my: float, mw: float, mh: float) -> Tuple[float, float, float, float]:
        x = gds_x + mx * sx
        y = gds_y + (die_h - (my + mh)) * sy
        return x, y, mw * sx, mh * sy

    macros = [
        # (title, inst, meta, mx, my, color, pin_dir)
        ("SRAM #2 · Code Hi", "u_core.u_code_sram_hi", "512×16 (1 KiB) · N", 3.36, 396.90, "#60A5FA", "down"),
        ("SRAM #1 · Code Lo", "u_core.u_code_sram_lo", "512×16 (1 KiB) · FS", 3.36, 3.78, "#818CF8", "up"),
        ("SRAM #4 · RLE Trace", "u_la_fuzz.u_la_sram", "512×16 (1 KiB) · N", 1352.16, 396.90, "#C084FC", "down"),
        ("SRAM #3 · Byte-Engine", "u_be_sram", "512×16 (1 KiB) · FS", 1352.16, 3.78, "#34D399", "up"),
    ]

    macro_svg_parts: List[str] = []
    for title, inst, meta, mx, my, color, pin_dir in macros:
        rx, ry, rw, rh = um_to_svg_rect(mx, my, sram_w, sram_h)
        cx = rx + rw / 2.0
        cy = ry + rh / 2.0
        # Translucent highlight box aligned pixel-accurately to DEF macro bbox
        macro_svg_parts.append(
            f'<rect x="{rx:.2f}" y="{ry:.2f}" width="{rw:.2f}" height="{rh:.2f}" '
            f'fill="{color}" fill-opacity="0.16" stroke="{color}" stroke-width="2.0"/>'
        )
        # Corner ticks for precision metrology feel
        tlen = 7.0
        for (px, py, dx, dy) in [
            (rx, ry, 1, 1), (rx + rw, ry, -1, 1),
            (rx, ry + rh, 1, -1), (rx + rw, ry + rh, -1, -1),
        ]:
            macro_svg_parts.append(
                f'<path d="M {px:.2f} {py + dy*tlen:.2f} L {px:.2f} {py:.2f} L {px + dx*tlen:.2f} {py:.2f}" '
                f'fill="none" stroke="#FFFFFF" stroke-width="1.6"/>'
            )
        # Glass label pill centered inside macro
        pw, ph = rw - 8.0, 44.0
        px0 = cx - pw / 2.0
        py0 = cy - ph / 2.0 - (4.0 if pin_dir == "down" else -4.0)
        macro_svg_parts.append(
            f'<rect x="{px0:.2f}" y="{py0:.2f}" width="{pw:.2f}" height="{ph:.2f}" rx="5" '
            f'fill="#090F1E" fill-opacity="0.86" stroke="{color}" stroke-width="1.1"/>'
        )
        macro_svg_parts.append(
            f'<text x="{cx:.2f}" y="{py0 + 13.5:.2f}" text-anchor="middle" font-family="{FONT_SANS}" '
            f'font-size="8.7" font-weight="800" fill="{color}">{_esc(title)}</text>'
        )
        macro_svg_parts.append(
            f'<text x="{cx:.2f}" y="{py0 + 25.5:.2f}" text-anchor="middle" font-family="{FONT_MONO}" '
            f'font-size="6.8" fill="#E2E8F0">{_esc(inst)}</text>'
        )
        macro_svg_parts.append(
            f'<text x="{cx:.2f}" y="{py0 + 36.5:.2f}" text-anchor="middle" font-family="{FONT_SANS}" '
            f'font-size="7.1" font-weight="600" fill="#94A3B8">{_esc(meta)}</text>'
        )
        # Pin-edge indicator strip
        if pin_dir == "down":
            py_bar = ry + rh - 10.5
            lbl = "▼ PIN EDGE (INTO BAY)"
        else:
            py_bar = ry + 3.0
            lbl = "▲ PIN EDGE (INTO BAY)"
        macro_svg_parts.append(
            f'<rect x="{cx - 42:.2f}" y="{py_bar:.2f}" width="84" height="9.5" rx="3" '
            f'fill="{color}" fill-opacity="0.90"/>'
            f'<text x="{cx:.2f}" y="{py_bar + 7.2:.2f}" text-anchor="middle" font-family="{FONT_SANS}" '
            f'font-size="6.1" font-weight="900" fill="#0B1120">{lbl}</text>'
        )

    # Central Stdcell Logic Sea badge (centered in the 1112 um sea)
    sea_x0 = gds_x + (3.36 + sram_w) * sx
    sea_x1 = gds_x + 1352.16 * sx
    sea_cx = (sea_x0 + sea_x1) / 2.0
    sea_cy = gds_y + gds_h / 2.0 + 4.0
    sea_bw, sea_bh = 374.0, 62.0
    central_sea_svg = f"""
    <rect x="{sea_cx - sea_bw/2:.2f}" y="{sea_cy - sea_bh/2:.2f}" width="{sea_bw:.2f}" height="{sea_bh:.2f}" rx="8"
          fill="#090F1E" fill-opacity="0.86" stroke="#F59E0B" stroke-width="1.3"/>
    <text x="{sea_cx:.2f}" y="{sea_cy - 12:.2f}" text-anchor="middle" font-family="{FONT_SANS}"
          font-size="10.2" font-weight="800" fill="#FBBF24">CENTRAL STDCELL LOGIC SEA  (1,112 µm × 703 µm)</text>
    <text x="{sea_cx:.2f}" y="{sea_cy + 3:.2f}" text-anchor="middle" font-family="{FONT_SANS}"
          font-size="8.4" font-weight="600" fill="#F1F5F9">4-Ctx 32b VLIW Barrel Core · 60 MHz Pin FE · 4×CLC · 6-Rule TCAM</text>
    <text x="{sea_cx:.2f}" y="{sea_cy + 16:.2f}" text-anchor="middle" font-family="{FONT_SANS}"
          font-size="8.4" font-weight="600" fill="#CBD5E1">2× Fractional PI-DPLL · 16b Byte Engine · 2× HW CRC · Dual-Ch DMA</text>
    """

    # Top I/O Corridor subtle dashed callout (top 118.66 um above top SRAMs)
    io_h = (die_h - (396.90 + sram_h)) * sy  # ~58 px
    io_callout = f"""
    <line x1="{gds_x + 120:.1f}" y1="{gds_y + io_h:.1f}" x2="{gds_x + gds_w - 120:.1f}" y2="{gds_y + io_h:.1f}"
          stroke="#38BDF8" stroke-width="0.9" stroke-dasharray="4,3" stroke-opacity="0.65"/>
    <rect x="{sea_cx - 108:.1f}" y="{gds_y + 8:.1f}" width="216" height="16" rx="4"
          fill="#090F1E" fill-opacity="0.82" stroke="#38BDF8" stroke-width="0.8"/>
    <text x="{sea_cx:.1f}" y="{gds_y + 19.2:.1f}" text-anchor="middle" font-family="{FONT_SANS}"
          font-size="7.6" font-weight="700" fill="#7DD3FC">118.7 µm Clear Top I/O &amp; Pin Routing Corridor</text>
    """

    # Left bay callout between SRAM #2 and SRAM #1
    bay_y0 = gds_y + (die_h - 396.90) * sy
    bay_y1 = gds_y + (die_h - (3.78 + sram_h)) * sy
    bay_mid = (bay_y0 + bay_y1) / 2.0
    bay_x = gds_x + 58.0
    bay_callout = f"""
    <line x1="{gds_x + 8:.1f}" y1="{bay_y0 + 3:.1f}" x2="{gds_x + 8:.1f}" y2="{bay_y1 - 3:.1f}"
          stroke="#F59E0B" stroke-width="1.2"/>
    <rect x="{bay_x - 42:.1f}" y="{bay_mid - 11:.1f}" width="92" height="22" rx="4"
          fill="#090F1E" fill-opacity="0.86" stroke="#F59E0B" stroke-width="0.9"/>
    <text x="{bay_x + 4:.1f}" y="{bay_mid - 1:.1f}" text-anchor="middle" font-family="{FONT_SANS}"
          font-size="7.1" font-weight="800" fill="#FBBF24">201.8 µm Bay</text>
    <text x="{bay_x + 4:.1f}" y="{bay_mid + 8:.1f}" text-anchor="middle" font-family="{FONT_SANS}"
          font-size="6.4" fill="#CBD5E1">Pin-Facing PDN</text>
    """

    # Dimension Rulers (top horizontal & left vertical)
    dim_y = gds_y - 14.0
    dim_x = gds_x - 14.0
    rulers_svg = f"""
    <!-- Top width ruler -->
    <line x1="{gds_x:.1f}" y1="{dim_y:.1f}" x2="{gds_x + gds_w:.1f}" y2="{dim_y:.1f}" stroke="#64748B" stroke-width="1.1"/>
    <line x1="{gds_x:.1f}" y1="{dim_y - 5:.1f}" x2="{gds_x:.1f}" y2="{dim_y + 5:.1f}" stroke="#94A3B8" stroke-width="1.2"/>
    <line x1="{gds_x + gds_w:.1f}" y1="{dim_y - 5:.1f}" x2="{gds_x + gds_w:.1f}" y2="{dim_y + 5:.1f}" stroke="#94A3B8" stroke-width="1.2"/>
    <line x1="{sea_x0:.1f}" y1="{dim_y - 4:.1f}" x2="{sea_x0:.1f}" y2="{dim_y + 4:.1f}" stroke="#64748B" stroke-width="1.0"/>
    <line x1="{sea_x1:.1f}" y1="{dim_y - 4:.1f}" x2="{sea_x1:.1f}" y2="{dim_y + 4:.1f}" stroke="#64748B" stroke-width="1.0"/>
    <rect x="{gds_x + gds_w/2 - 122:.1f}" y="{dim_y - 9:.1f}" width="244" height="17" rx="4" fill="#0F172A" stroke="#334155" stroke-width="0.8"/>
    <text x="{gds_x + gds_w/2:.1f}" y="{dim_y + 3:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.2" font-weight="700" fill="#E2E8F0">DIE WIDTH: 1,724.16 µm (8×4 Tiles)</text>
    <text x="{gds_x + 58:.1f}" y="{dim_y - 6:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.2" fill="#94A3B8">x=3.36 µm</text>
    <text x="{sea_x1 + 56:.1f}" y="{dim_y - 6:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.2" fill="#94A3B8">x=1,352.16 µm</text>

    <!-- Left height ruler -->
    <line x1="{dim_x:.1f}" y1="{gds_y:.1f}" x2="{dim_x:.1f}" y2="{gds_y + gds_h:.1f}" stroke="#64748B" stroke-width="1.1"/>
    <line x1="{dim_x - 4:.1f}" y1="{gds_y:.1f}" x2="{dim_x + 4:.1f}" y2="{gds_y:.1f}" stroke="#94A3B8" stroke-width="1.2"/>
    <line x1="{dim_x - 4:.1f}" y1="{gds_y + gds_h:.1f}" x2="{dim_x + 4:.1f}" y2="{gds_y + gds_h:.1f}" stroke="#94A3B8" stroke-width="1.2"/>
    <text x="{dim_x - 6:.1f}" y="{gds_y + gds_h/2:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#CBD5E1"
          transform="rotate(-90 {dim_x - 6:.1f} {gds_y + gds_h/2:.1f})">710.64 µm (1.225 mm²)</text>
    """

    # Build STA rows for right sidebar
    sta_rows_svg = []
    for idx, (cname, pvt, fmax, sws, hws, vios) in enumerate(sp["sta"]):
        ry = 246 + idx * 22
        bg = "#162238" if idx % 2 == 0 else "#111A2E"
        c_col = "#F59E0B" if cname == "Slow" else ("#38BDF8" if cname == "Typ" else "#10B981")
        sta_rows_svg.append(f"""
        <rect x="902" y="{ry - 13}" width="274" height="20" rx="3" fill="{bg}"/>
        <text x="908" y="{ry}" font-family="{FONT_SANS}" font-size="8.5" font-weight="800" fill="{c_col}">{cname}</text>
        <text x="938" y="{ry}" font-family="{FONT_MONO}" font-size="7.2" fill="#94A3B8">{pvt}</text>
        <text x="1044" y="{ry}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.4" font-weight="700" fill="#F8FAFC">{fmax}</text>
        <text x="1098" y="{ry}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" fill="#34D399">{sws}</text>
        <text x="1146" y="{ry}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" fill="#34D399">{hws}</text>
        <text x="1170" y="{ry}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.2" font-weight="800" fill="#10B981">{vios}</text>
        """)

    # Footer bar under GDS render
    foot_y = gds_y + gds_h + 14.0
    footer_cards = [
        ("MACRO CORRIDORS", "2 symmetric columns (3.36 & 1,352.16 µm)", "#60A5FA"),
        ("METAL4 PDN PITCH", "44.96 µm exact (0.000 µm phase error)", "#F59E0B"),
        ("SRAM CAPACITY", "4× RM_IHPSG13_1P_512x16 = 4 KiB", "#34D399"),
    ]
    foot_svg = []
    fw = 266.0
    for i, (ft, fv, fc) in enumerate(footer_cards):
        fx = gds_x + i * (fw + 9.0)
        foot_svg.append(f"""
        <rect x="{fx:.1f}" y="{foot_y:.1f}" width="{fw:.1f}" height="48" rx="6" fill="#111A2E" stroke="#1E2D4A" stroke-width="1"/>
        <rect x="{fx:.1f}" y="{foot_y:.1f}" width="3.5" height="48" rx="1.5" fill="{fc}"/>
        <text x="{fx + 12:.1f}" y="{foot_y + 18:.1f}" font-family="{FONT_SANS}" font-size="7.6" font-weight="800" letter-spacing="0.6" fill="{fc}">{ft}</text>
        <text x="{fx + 12:.1f}" y="{foot_y + 35:.1f}" font-family="{FONT_SANS}" font-size="8.8" font-weight="600" fill="#E2E8F0">{_esc(fv)}</text>
        """)

    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">
  <defs>
    <linearGradient id="hdrGrad" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0%" stop-color="#0F172A"/>
      <stop offset="100%" stop-color="#172554"/>
    </linearGradient>
    <clipPath id="gdsClip">
      <rect x="{gds_x:.2f}" y="{gds_y:.2f}" width="{gds_w:.2f}" height="{gds_h:.2f}" rx="4"/>
    </clipPath>
  </defs>

  <!-- Canvas -->
  <rect width="{W}" height="{H}" fill="#0B1120"/>

  <!-- Top Header Banner -->
  <rect x="0" y="0" width="{W}" height="56" fill="url(#hdrGrad)"/>
  <line x1="0" y1="56" x2="{W}" y2="56" stroke="#1E3A5F" stroke-width="1.2"/>

  <rect x="16" y="13" width="166" height="24" rx="12" fill="{sp['badge_bg']}"/>
  <text x="99" y="28.0" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.0" font-weight="900" letter-spacing="0.4" fill="#FFFFFF">{_esc(sp['badge'])}</text>

  <text x="194" y="27" font-family="{FONT_SANS}" font-size="16.0" font-weight="800" fill="#F8FAFC">{_esc(sp['title'])}</text>
  <text x="194" y="44" font-family="{FONT_SANS}" font-size="8.7" font-weight="500" fill="#94A3B8">{_esc(sp['subtitle'])}</text>

  <!-- Top-Right Signoff Status Pills -->
  <rect x="822" y="14" width="114" height="26" rx="13" fill="#064E3B" stroke="#10B981" stroke-width="1"/>
  <text x="879" y="30.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#A7F3D0">0 DRC · LVS · ANT</text>

  <rect x="944" y="14" width="118" height="26" rx="13" fill="#1E1B4B" stroke="#818CF8" stroke-width="1"/>
  <text x="1003" y="30.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#C7D2FE">0 LATCH · NEGEDGE</text>

  <rect x="1070" y="14" width="114" height="26" rx="13" fill="#0C4A6E" stroke="#38BDF8" stroke-width="1"/>
  <text x="1127" y="30.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#BAE6FD">42/42 3-CORNER SDF</text>

  <!-- Left Routed Layout Viewport Frame -->
  <rect x="16" y="68" width="862" height="476" rx="10" fill="#0F172A" stroke="#1E2D4A" stroke-width="1.2"/>
  <text x="30" y="86" font-family="{FONT_SANS}" font-size="9.4" font-weight="800" letter-spacing="0.8" fill="#94A3B8">ROUTED LAYOUT GDS RENDER  (PIXEL-ACCURATE DEF MACRO OVERLAY)</text>
  <text x="862" y="86" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" fill="{sp['accent']}">1:1 isotropic · ihp-sg13cmos5l</text>

  {rulers_svg}

  <!-- Routed Layout GDS Render Image -->
  <image href="data:image/png;base64,{gds_b64}" x="{gds_x:.2f}" y="{gds_y:.2f}" width="{gds_w:.2f}" height="{gds_h:.2f}" preserveAspectRatio="none" clip-path="url(#gdsClip)"/>
  <rect x="{gds_x:.2f}" y="{gds_y:.2f}" width="{gds_w:.2f}" height="{gds_h:.2f}" rx="4" fill="none" stroke="#475569" stroke-width="1.2"/>

  <!-- Pixel-Accurate Macro Overlays & Annotations -->
  {''.join(macro_svg_parts)}
  {io_callout}
  {bay_callout}
  {central_sea_svg}
  {''.join(foot_svg)}

  <!-- Right Executive Spec Sidebar -->
  <!-- Card 1: Geometry & Density -->
  <rect x="892" y="68" width="292" height="120" rx="10" fill="#0F172A" stroke="#1E2D4A" stroke-width="1.2"/>
  <text x="904" y="87" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" letter-spacing="0.8" fill="{sp['accent']}">ROUTED LAYOUT GEOMETRY &amp; DENSITY</text>
  <line x1="904" y1="93" x2="1172" y2="93" stroke="#1E2D4A" stroke-width="1"/>

  <text x="906" y="110" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Die / Tiles</text>
  <text x="1170" y="110" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="700" fill="#F1F5F9">1.225 mm² (8×4 TT)</text>

  <text x="906" y="128" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Stdcells / Seq FFs</text>
  <text x="1170" y="128" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="700" fill="#F1F5F9">{sp['stdcells']} / {sp['seq_ffs']}</text>

  <text x="906" y="146" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Utilization (Tot / Std)</text>
  <text x="1170" y="146" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="700" fill="#F1F5F9">{sp['util_tot']} / {sp['util_std']}</text>

  <text x="906" y="164" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Wirelength / Vias</text>
  <text x="1170" y="164" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="700" fill="#F1F5F9">{sp['wirelen']} / {sp['vias']}</text>

  <text x="906" y="180" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Hard SRAM / Diodes</text>
  <text x="1170" y="180" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="700" fill="#F1F5F9">4× 512×16 (4 KiB) · {sp['diodes']}</text>

  <!-- Card 2: 3-Corner STA -->
  <rect x="892" y="196" width="292" height="114" rx="10" fill="#0F172A" stroke="#1E2D4A" stroke-width="1.2"/>
  <text x="904" y="214" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" letter-spacing="0.8" fill="#F59E0B">3-CORNER STA  (60 MHz / 16.667 ns)</text>
  <line x1="904" y1="220" x2="1172" y2="220" stroke="#1E2D4A" stroke-width="1"/>
  <text x="908" y="231" font-family="{FONT_SANS}" font-size="7.3" font-weight="700" fill="#64748B">CORNER</text>
  <text x="1044" y="231" text-anchor="end" font-family="{FONT_SANS}" font-size="7.3" font-weight="700" fill="#64748B">FMAX</text>
  <text x="1098" y="231" text-anchor="end" font-family="{FONT_SANS}" font-size="7.3" font-weight="700" fill="#64748B">SETUP</text>
  <text x="1146" y="231" text-anchor="end" font-family="{FONT_SANS}" font-size="7.3" font-weight="700" fill="#64748B">HOLD</text>
  <text x="1170" y="231" text-anchor="end" font-family="{FONT_SANS}" font-size="7.3" font-weight="700" fill="#64748B">VIO</text>
  {''.join(sta_rows_svg)}

  <!-- Card 3: Signoff & Slew Audit -->
  <rect x="892" y="318" width="292" height="118" rx="10" fill="#0F172A" stroke="#1E2D4A" stroke-width="1.2"/>
  <text x="904" y="336" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" letter-spacing="0.8" fill="#A78BFA">PHYSICAL SIGNOFF &amp; SLEW AUDIT</text>
  <line x1="904" y1="342" x2="1172" y2="342" stroke="#1E2D4A" stroke-width="1"/>

  <text x="906" y="359" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">KLayout DRC / Netgen LVS</text>
  <text x="1170" y="359" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="800" fill="#10B981">0 / 0 (CLEAN)</text>

  <text x="906" y="377" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Antenna / Max-Cap Vios</text>
  <text x="1170" y="377" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="800" fill="#10B981">0 / 0</text>

  <text x="906" y="395" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Latches / Negedge FFs</text>
  <text x="1170" y="395" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="800" fill="#10B981">0 / 0 (Single-Edge)</text>

  <text x="906" y="413" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Slow Max-Slew Violators</text>
  <text x="1170" y="413" text-anchor="end" font-family="{FONT_MONO}" font-size="8.4" font-weight="700" fill="#FBBF24">{_esc(sp['slew_slow'])}</text>

  <text x="906" y="429" font-family="{FONT_SANS}" font-size="8.4" fill="#94A3B8">Fast Max-Slew Violators</text>
  <text x="1170" y="429" text-anchor="end" font-family="{FONT_MONO}" font-size="8.4" font-weight="700" fill="#34D399">{_esc(sp['slew_fast'])}</text>

  <!-- Card 4: Gate-Level & Formal Signoff -->
  <rect x="892" y="444" width="292" height="100" rx="10" fill="#06281E" stroke="#10B981" stroke-width="1.2"/>
  <text x="904" y="463" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" letter-spacing="0.8" fill="#34D399">GATE-LEVEL SDF &amp; FORMAL PROOFS</text>
  <line x1="904" y1="469" x2="1172" y2="469" stroke="#065F46" stroke-width="1"/>
  <text x="906" y="486" font-family="{FONT_SANS}" font-size="8.5" font-weight="700" fill="#ECFDF5">• {_esc(sp['sdf_note'])}</text>
  <text x="906" y="504" font-family="{FONT_SANS}" font-size="8.5" font-weight="700" fill="#ECFDF5">• 13/13 Formal RTL === GL ({_esc(sp['equiv_cells'])})</text>
  <text x="906" y="522" font-family="{FONT_SANS}" font-size="8.5" font-weight="700" fill="#A7F3D0">• 10/10 TT Precheck · 8/8 CI Gate-Level Tests</text>
</svg>"""
    return svg, W, H


# ---------------------------------------------------------------------------
# Figure 2: Clean Vector Architecture Overview (SVG + PNG)
# ---------------------------------------------------------------------------

def build_architecture_overview_svg() -> Tuple[str, int, int]:
    W, H = 1160, 660

    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">
  <defs>
    <linearGradient id="archHdr" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0%" stop-color="#0F172A"/>
      <stop offset="100%" stop-color="#1E293B"/>
    </linearGradient>
    <filter id="cardShadow" x="-4%" y="-4%" width="108%" height="112%">
      <feDropShadow dx="0" dy="2" stdDeviation="3" flood-color="#0F172A" flood-opacity="0.08"/>
    </filter>
    <marker id="arrIndigo" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#4F46E5"/>
    </marker>
    <marker id="arrCyan" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#0284C7"/>
    </marker>
    <marker id="arrEmerald" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#059669"/>
    </marker>
    <marker id="arrAmber" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#D97706"/>
    </marker>
    <marker id="arrRose" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#E11D48"/>
    </marker>
    <marker id="arrViolet" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#7C3AED"/>
    </marker>
  </defs>

  <!-- Crisp Light Background -->
  <rect width="{W}" height="{H}" fill="#F8FAFC"/>

  <!-- Executive Header -->
  <rect x="0" y="0" width="{W}" height="62" fill="url(#archHdr)"/>
  <rect x="24" y="16" width="96" height="28" rx="6" fill="#4F46E5"/>
  <text x="72" y="34.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="13" font-weight="900" letter-spacing="1.2" fill="#FFFFFF">BRAAVOS</text>
  <text x="136" y="29" font-family="{FONT_SANS}" font-size="17" font-weight="800" fill="#F8FAFC">Hybrid Programmable Protocol ASIC — System Architecture</text>
  <text x="136" y="47" font-family="{FONT_SANS}" font-size="10" font-weight="500" fill="#94A3B8">Single-Clock 60 MHz Domain · 4× IHP 512×16 Hard SRAM (4 KiB) · 4-Ctx 32-bit VLIW + 60 MHz Pin Front-End + 16-bit Byte Engine</text>

  <rect x="978" y="16" width="160" height="28" rx="14" fill="#064E3B" stroke="#10B981" stroke-width="1"/>
  <text x="1058" y="34" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#A7F3D0">ZERO HOST SPI AT RUNTIME</text>

  <!-- ================= COLUMN 1: HOST LOADER & 4x1 KiB HARD SRAMS ================= -->
  <!-- Host SPI Loader -->
  <g filter="url(#cardShadow)">
    <rect x="24" y="84" width="218" height="114" rx="10" fill="#FFFFFF" stroke="#7C3AED" stroke-width="1.8"/>
    <rect x="24" y="84" width="218" height="26" rx="10" fill="#7C3AED"/>
    <rect x="24" y="98" width="218" height="12" fill="#7C3AED"/>
    <text x="133" y="101.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="800" fill="#FFFFFF">HOST SPI LOADER &amp; CSR BUS</text>
    <text x="36" y="128" font-family="{FONT_SANS}" font-size="9.5" font-weight="700" fill="#1E293B">SPI Mode 0 Slave (2-FF CDC)</text>
    <text x="36" y="144" font-family="{FONT_MONO}" font-size="8.2" fill="#475569">ui_in[0:2]: CS_N, SCK, MOSI</text>
    <text x="36" y="158" font-family="{FONT_MONO}" font-size="8.2" fill="#475569">uo_out[0]: MISO · [1]: IRQ</text>
    <rect x="36" y="168" width="194" height="20" rx="5" fill="#F5F3FF" stroke="#DDD6FE"/>
    <text x="133" y="181.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.2" font-weight="700" fill="#6D28D9">Boot-Only Load → 0 Txns Autonomous</text>
  </g>

  <!-- 4x 1 KiB IHP Hard SRAM Bank -->
  <g filter="url(#cardShadow)">
    <rect x="24" y="232" width="218" height="394" rx="10" fill="#FFFFFF" stroke="#D97706" stroke-width="1.8"/>
    <rect x="24" y="232" width="218" height="28" rx="10" fill="#D97706"/>
    <rect x="24" y="246" width="218" height="14" fill="#D97706"/>
    <text x="133" y="250.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="800" fill="#FFFFFF">4× IHP 512×16 HARD SRAMs (4 KiB)</text>

    <!-- SRAM #1 -->
    <rect x="36" y="272" width="194" height="72" rx="7" fill="#EEF2FF" stroke="#6366F1" stroke-width="1.3"/>
    <text x="46" y="289" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#3730A3">SRAM #1 · Code Lo [15:0]</text>
    <text x="46" y="303" font-family="{FONT_MONO}" font-size="7.8" fill="#4338CA">u_core.u_code_sram_lo (1 KiB)</text>
    <text x="46" y="318" font-family="{FONT_SANS}" font-size="8.3" fill="#475569">FLOW / DLY / IMM half-word</text>
    <text x="46" y="332" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#4F46E5">512 × 32-bit VLIW (128 × 4 Ctx)</text>

    <!-- SRAM #2 -->
    <rect x="36" y="354" width="194" height="72" rx="7" fill="#EFF6FF" stroke="#3B82F6" stroke-width="1.3"/>
    <text x="46" y="371" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#1E40AF">SRAM #2 · Code Hi [31:16]</text>
    <text x="46" y="385" font-family="{FONT_MONO}" font-size="7.8" fill="#1D4ED8">u_core.u_code_sram_hi (1 KiB)</text>
    <text x="46" y="400" font-family="{FONT_SANS}" font-size="8.3" fill="#475569">TX / RX / OE / SS / CRC half-word</text>
    <text x="46" y="414" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#2563EB">1-Cycle Speculative Parallel Fetch</text>

    <!-- SRAM #3 -->
    <rect x="36" y="436" width="194" height="82" rx="7" fill="#ECFDF5" stroke="#10B981" stroke-width="1.3"/>
    <text x="46" y="453" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#065F46">SRAM #3 · Byte-Engine &amp; DMA</text>
    <text x="46" y="467" font-family="{FONT_MONO}" font-size="7.8" fill="#047857">u_be_sram (512×16 · 1 KiB)</text>
    <text x="46" y="482" font-family="{FONT_SANS}" font-size="8.3" fill="#475569">Shared Protocol Code, Packet</text>
    <text x="46" y="495" font-family="{FONT_SANS}" font-size="8.3" fill="#475569">Buffers, Telemetry &amp; Dual-DMA</text>
    <text x="46" y="509" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#059669">Fair Arbitrated (BE + DMA + Host)</text>

    <!-- SRAM #4 -->
    <rect x="36" y="528" width="194" height="84" rx="7" fill="#F5F3FF" stroke="#8B5CF6" stroke-width="1.3"/>
    <text x="46" y="545" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#5B21B6">SRAM #4 · RLE Logic Analyzer</text>
    <text x="46" y="559" font-family="{FONT_MONO}" font-size="7.8" fill="#6D28D9">u_la_fuzz.u_la_sram (1 KiB)</text>
    <text x="46" y="574" font-family="{FONT_SANS}" font-size="8.3" fill="#475569">60 MHz Pin Capture (512 RLE</text>
    <text x="46" y="587" font-family="{FONT_SANS}" font-size="8.3" fill="#475569">entries) + Ext3 Glitch Trigger</text>
    <text x="46" y="601" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#7C3AED">On-Chip Wire Forensics &amp; Debug</text>
  </g>

  <!-- ================= COLUMN 2: 4-CONTEXT 32-BIT VLIW BARREL CORE ================= -->
  <g filter="url(#cardShadow)">
    <rect x="296" y="84" width="332" height="316" rx="10" fill="#FFFFFF" stroke="#4F46E5" stroke-width="2.0"/>
    <rect x="296" y="84" width="332" height="28" rx="10" fill="#4F46E5"/>
    <rect x="296" y="98" width="332" height="14" fill="#4F46E5"/>
    <text x="462" y="102.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.6" font-weight="800" fill="#FFFFFF">4-CONTEXT 32-BIT VLIW BARREL CORE (60 MHz)</text>

    <!-- TDM Wheel Box -->
    <rect x="310" y="122" width="304" height="58" rx="7" fill="#EEF2FF" stroke="#818CF8" stroke-width="1.2"/>
    <text x="322" y="139" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#312E81">Programmable L ≤ 8 TDM Schedule Wheel</text>
    <text x="322" y="154" font-family="{FONT_MONO}" font-size="8.1" fill="#3730A3">[0,1,2,3] 15M · [0,1,2] 20M · [C,D,A,C,D,B] · [0] 60M Turbo</text>
    <text x="322" y="169" font-family="{FONT_SANS}" font-size="8.2" fill="#4338CA">Zero-overhead context switch every cycle · 287 canonical L=4..8 wheels</text>

    <!-- 4-Stage Pipeline Strip -->
    <text x="312" y="196" font-family="{FONT_SANS}" font-size="8.4" font-weight="800" letter-spacing="0.5" fill="#64748B">4-STAGE PIPELINE (SINGLE-EDGE POSEDGE FF ONLY)</text>
    <rect x="310" y="203" width="66" height="44" rx="6" fill="#4F46E5"/>
    <text x="343" y="220" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="900" fill="#FFFFFF">IF</text>
    <text x="343" y="234" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.3" fill="#E0E7FF">0-Bubble RPT</text>

    <path d="M 378 225 L 389 225" stroke="#4F46E5" stroke-width="1.6" marker-end="url(#arrIndigo)"/>

    <rect x="391" y="203" width="62" height="44" rx="6" fill="#6366F1"/>
    <text x="422" y="220" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="900" fill="#FFFFFF">ID</text>
    <text x="422" y="234" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.3" fill="#E0E7FF">32b Capture</text>

    <path d="M 455 225 L 466 225" stroke="#4F46E5" stroke-width="1.6" marker-end="url(#arrIndigo)"/>

    <rect x="468" y="203" width="76" height="44" rx="6" fill="#4338CA"/>
    <text x="506" y="220" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="900" fill="#FFFFFF">EX</text>
    <text x="506" y="234" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#E0E7FF">TX·RX·OE·FLOW</text>

    <path d="M 546 225 L 557 225" stroke="#4F46E5" stroke-width="1.6" marker-end="url(#arrIndigo)"/>

    <rect x="559" y="203" width="55" height="44" rx="6" fill="#312E81"/>
    <text x="586.5" y="220" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="900" fill="#FFFFFF">WB</text>
    <text x="586.5" y="234" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.3" fill="#E0E7FF">CRC &amp; IRQ</text>

    <!-- 4 Hardware Contexts -->
    <text x="312" y="266" font-family="{FONT_SANS}" font-size="8.4" font-weight="800" letter-spacing="0.5" fill="#64748B">4 ISOLATED HARDWARE THREAD CONTEXTS (T0–T3)</text>
    <rect x="310" y="273" width="70" height="58" rx="6" fill="#F8FAFC" stroke="#6366F1" stroke-width="1.2"/>
    <text x="345" y="289" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="#3730A3">Thread 0</text>
    <text x="345" y="303" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">PC·DIV·X/Y</text>
    <text x="345" y="315" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">TSR / RSR</text>
    <text x="345" y="326" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" font-weight="700" fill="#4F46E5">4 Lanes</text>

    <rect x="388" y="273" width="70" height="58" rx="6" fill="#F8FAFC" stroke="#6366F1" stroke-width="1.2"/>
    <text x="423" y="289" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="#3730A3">Thread 1</text>
    <text x="423" y="303" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">PC·DIV·X/Y</text>
    <text x="423" y="315" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">TSR / RSR</text>
    <text x="423" y="326" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" font-weight="700" fill="#4F46E5">4 Lanes</text>

    <rect x="466" y="273" width="70" height="58" rx="6" fill="#F8FAFC" stroke="#6366F1" stroke-width="1.2"/>
    <text x="501" y="289" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="#3730A3">Thread 2</text>
    <text x="501" y="303" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">PC·DIV·X/Y</text>
    <text x="501" y="315" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">TSR / RSR</text>
    <text x="501" y="326" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" font-weight="700" fill="#4F46E5">4 Lanes</text>

    <rect x="544" y="273" width="70" height="58" rx="6" fill="#F8FAFC" stroke="#6366F1" stroke-width="1.2"/>
    <text x="579" y="289" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="#3730A3">Thread 3</text>
    <text x="579" y="303" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">PC·DIV·X/Y</text>
    <text x="579" y="315" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#475569">TSR / RSR</text>
    <text x="579" y="326" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" font-weight="700" fill="#4F46E5">4 Lanes</text>

    <!-- Bottom HW Safety Strip inside Barrel Core -->
    <rect x="310" y="342" width="304" height="46" rx="6" fill="#FEF2F2" stroke="#FCA5A5" stroke-width="1.1"/>
    <text x="462" y="358" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" fill="#991B1B">Hardware Open-Drain Enforcement + 1-Cycle Traps</text>
    <text x="462" y="374" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" fill="#B91C1C">od_oe = oe &amp; ~out (0 OD vios proved) · CLC/TCAM/Xbar Traps</text>
  </g>

  <!-- ================= COLUMN 3: 60 MHz PIN FRONT-END ================= -->
  <g filter="url(#cardShadow)">
    <rect x="688" y="84" width="342" height="316" rx="10" fill="#FFFFFF" stroke="#0284C7" stroke-width="2.0"/>
    <rect x="688" y="84" width="342" height="28" rx="10" fill="#0284C7"/>
    <rect x="688" y="98" width="342" height="14" fill="#0284C7"/>
    <text x="859" y="102.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.6" font-weight="800" fill="#FFFFFF">60 MHz PIN FRONT-END &amp; AUTONOMOUS REFLEX</text>

    <!-- Subblock 1: Crossbar & Ext1 Glitch Filter -->
    <rect x="702" y="122" width="314" height="52" rx="7" fill="#F0F9FF" stroke="#38BDF8" stroke-width="1.2"/>
    <text x="714" y="139" font-family="{FONT_SANS}" font-size="9.4" font-weight="800" fill="#0369A1">Pin Crossbar + Ext1 Glitch Filter</text>
    <text x="714" y="153" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">14 Out / 16 In Muxes · Per-Pin 2-FF Sync, Maj-3 &amp; Deglitch</text>
    <text x="714" y="166" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#0284C7">16/16 Routed 2-FF CDC Clean · 24-bit Free-Run Timer &amp; TCAP</text>

    <!-- Subblock 2: 4x Pin-CLC & 6-Rule TCAM (side by side) -->
    <rect x="702" y="182" width="152" height="72" rx="7" fill="#F0F9FF" stroke="#0EA5E9" stroke-width="1.2"/>
    <text x="712" y="199" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="#0369A1">4× Pin-CLC</text>
    <text x="712" y="213" font-family="{FONT_SANS}" font-size="8.0" fill="#334155">3-In LUT + Edge Detect</text>
    <text x="712" y="226" font-family="{FONT_SANS}" font-size="8.0" fill="#334155">Chained Combinational</text>
    <text x="712" y="241" font-family="{FONT_SANS}" font-size="7.9" font-weight="700" fill="#0284C7">1-Cycle Thread Trap</text>

    <rect x="862" y="182" width="154" height="72" rx="7" fill="#FFF1F2" stroke="#F43F5E" stroke-width="1.3"/>
    <text x="872" y="199" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="#BE123C">6-Rule Wildcard TCAM</text>
    <text x="872" y="213" font-family="{FONT_SANS}" font-size="8.0" fill="#334155">Mask + Pattern Match</text>
    <text x="872" y="226" font-family="{FONT_SANS}" font-size="8.0" fill="#334155">Pin Override / HW Trap</text>
    <text x="872" y="241" font-family="{FONT_SANS}" font-size="7.9" font-weight="800" fill="#E11D48">50.0 ns (3-Cyc) Kill Reflex</text>

    <!-- Subblock 3: 2x Fractional PI-DPLL -->
    <rect x="702" y="262" width="314" height="62" rx="7" fill="#ECFEFF" stroke="#06B6D4" stroke-width="1.3"/>
    <text x="714" y="279" font-family="{FONT_SANS}" font-size="9.4" font-weight="800" fill="#0E7490">2× Fractional PI-DPLL Clock Recovery (DPLL0 &amp; DPLL1)</text>
    <text x="714" y="294" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">0-Clock Start-Edge Quantization @ 60 MHz · Adaptive Phase Trim</text>
    <text x="714" y="309" font-family="{FONT_MONO}" font-size="7.8" font-weight="700" fill="#0891B2">FLOW_WAIT_DPLL · UART / Manchester / USB · 24/24 @ 45% Jitter</text>

    <!-- Subblock 4: Pair-Compare & Ext3 Fuzzer -->
    <rect x="702" y="332" width="152" height="56" rx="7" fill="#F8FAFC" stroke="#64748B" stroke-width="1.2"/>
    <text x="712" y="348" font-family="{FONT_SANS}" font-size="9.0" font-weight="800" fill="#1E293B">Pair-Compare</text>
    <text x="712" y="362" font-family="{FONT_SANS}" font-size="7.9" fill="#475569">Diff-Pair / Dual-Lane</text>
    <text x="712" y="375" font-family="{FONT_SANS}" font-size="7.9" fill="#475569">10BASE-T / USB / CAN</text>

    <rect x="862" y="332" width="154" height="56" rx="7" fill="#F5F3FF" stroke="#8B5CF6" stroke-width="1.2"/>
    <text x="872" y="348" font-family="{FONT_SANS}" font-size="9.0" font-weight="800" fill="#5B21B6">Ext3 Glitch Fuzzer</text>
    <text x="872" y="362" font-family="{FONT_SANS}" font-size="7.9" fill="#475569">TCAM/CLC Triggered</text>
    <text x="872" y="375" font-family="{FONT_SANS}" font-size="7.9" fill="#475569">Bitflip / Stretch / Hi-Z</text>
  </g>

  <!-- ================= RIGHT EDGE: CHIP PAD RING ================= -->
  <g filter="url(#cardShadow)">
    <rect x="1064" y="84" width="76" height="316" rx="10" fill="#0F172A" stroke="#334155" stroke-width="1.6"/>
    <text x="1102" y="106" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="900" fill="#38BDF8">CHIP PADS</text>
    <line x1="1074" y1="114" x2="1130" y2="114" stroke="#334155"/>

    <rect x="1072" y="128" width="60" height="72" rx="6" fill="#1E293B" stroke="#38BDF8" stroke-width="1"/>
    <text x="1102" y="148" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.8" font-weight="700" fill="#7DD3FC">uio[7:0]</text>
    <text x="1102" y="164" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.5" fill="#CBD5E1">8× Bidir</text>
    <text x="1102" y="177" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#94A3B8">OD / Diff</text>
    <text x="1102" y="190" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#94A3B8">Prot Wires</text>

    <rect x="1072" y="212" width="60" height="72" rx="6" fill="#1E293B" stroke="#818CF8" stroke-width="1"/>
    <text x="1102" y="232" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.5" font-weight="700" fill="#C7D2FE">ui_in[7:0]</text>
    <text x="1102" y="248" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.5" fill="#CBD5E1">8× Inputs</text>
    <text x="1102" y="261" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#94A3B8">Host SPI</text>
    <text x="1102" y="274" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#94A3B8">+ RX Aux</text>

    <rect x="1072" y="296" width="60" height="72" rx="6" fill="#1E293B" stroke="#34D399" stroke-width="1"/>
    <text x="1102" y="316" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#6EE7B7">uo_out[7:0]</text>
    <text x="1102" y="332" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.5" fill="#CBD5E1">8× Outputs</text>
    <text x="1102" y="345" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#94A3B8">MISO / IRQ</text>
    <text x="1102" y="358" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" fill="#94A3B8">+ TX Aux</text>
  </g>

  <!-- ================= BOTTOM DATA PLANE: BYTE ENGINE, CRC, FIFOS, EXT2 DMA, RLE LA ================= -->
  <g filter="url(#cardShadow)">
    <rect x="296" y="446" width="844" height="180" rx="10" fill="#FFFFFF" stroke="#059669" stroke-width="2.0"/>
    <rect x="296" y="446" width="844" height="28" rx="10" fill="#059669"/>
    <rect x="296" y="460" width="844" height="14" fill="#059669"/>
    <text x="718" y="464.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.6" font-weight="800" fill="#FFFFFF">16-BIT BYTE ENGINE · HARDWARE ACCELERATION · EXT2 EVENT CROSSBAR &amp; DUAL-CH TRANSACTIONAL DMA</text>

    <!-- Box 1: 16-bit Byte Engine -->
    <rect x="310" y="486" width="204" height="126" rx="8" fill="#ECFDF5" stroke="#10B981" stroke-width="1.3"/>
    <text x="322" y="504" font-family="{FONT_SANS}" font-size="9.8" font-weight="800" fill="#065F46">16-bit Byte Engine</text>
    <text x="322" y="520" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• Protocol State, ARP/ICMP, HFT</text>
    <text x="322" y="534" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">  Risk Checks &amp; Recovery Control</text>
    <text x="322" y="549" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• Executes out of SRAM #3</text>
    <rect x="320" y="560" width="184" height="42" rx="5" fill="#065F46"/>
    <text x="412" y="576" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.2" font-weight="800" fill="#A7F3D0">v0.4-exp: 1-Deep Fetch-Ahead</text>
    <text x="412" y="591" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.8" fill="#ECFDF5">2.17× ALU · DMA-Aware Holdoff</text>

    <!-- Box 2: 2x HW CRC + 10x FIFOs -->
    <rect x="526" y="486" width="196" height="126" rx="8" fill="#F0FDF4" stroke="#22C55E" stroke-width="1.2"/>
    <text x="538" y="504" font-family="{FONT_SANS}" font-size="9.6" font-weight="800" fill="#166534">2× HW CRC + 10× FIFOs</text>
    <text x="538" y="520" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• CRC0 &amp; CRC1 (WB Tap):</text>
    <text x="538" y="534" font-family="{FONT_MONO}" font-size="7.7" fill="#15803D">  CRC-32, CRC-16, CRC-15,</text>
    <text x="538" y="546" font-family="{FONT_MONO}" font-size="7.7" fill="#15803D">  CRC-8, CRC-5 (Live Verify)</text>
    <text x="538" y="564" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• 8× Thread 4×16 TX/RX FIFOs</text>
    <text x="538" y="579" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• 2× Host/BE Mailbox FIFOs</text>
    <text x="538" y="596" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#16A34A">1-Cyc Atomic Flush on UNDO</text>

    <!-- Box 3: Ext2 Event Xbar & Dual-Ch DMA -->
    <rect x="734" y="486" width="222" height="126" rx="8" fill="#ECFDF5" stroke="#059669" stroke-width="1.3"/>
    <text x="746" y="504" font-family="{FONT_SANS}" font-size="9.6" font-weight="800" fill="#065F46">Ext2 Event Xbar &amp; Dual-Ch DMA</text>
    <text x="746" y="520" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• 1-Cycle Inter-Thread Crossbar:</text>
    <text x="746" y="533" font-family="{FONT_MONO}" font-size="7.8" fill="#047857">  WAKE · START · TRAP · WAKE_DMA</text>
    <text x="746" y="549" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• CH0 &amp; CH1 SRAM #3 ↔ FIFOs</text>
    <rect x="744" y="560" width="202" height="42" rx="5" fill="#047857"/>
    <text x="845" y="576" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.1" font-weight="800" fill="#D1FAE5">v0.4-exp Transactional DMA</text>
    <text x="845" y="591" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.5" fill="#FFFFFF">HOLD·KEEP·UNDO·RESUME + Fair RR</text>

    <!-- Box 4: RLE Logic Analyzer -->
    <rect x="968" y="486" width="158" height="126" rx="8" fill="#F5F3FF" stroke="#8B5CF6" stroke-width="1.2"/>
    <text x="980" y="504" font-family="{FONT_SANS}" font-size="9.5" font-weight="800" fill="#5B21B6">RLE Logic Analyzer</text>
    <text x="980" y="521" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• 60 MHz Pin Capture</text>
    <text x="980" y="536" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• RLE Packed to SRAM #4</text>
    <text x="980" y="551" font-family="{FONT_SANS}" font-size="8.2" fill="#334155">• TCAM / Ext3 Triggers</text>
    <text x="980" y="572" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#6D28D9">Zero External Probe</text>
    <text x="980" y="586" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#6D28D9">Silicon Observability</text>
  </g>

  <!-- ================= CLEAN ORTHOGONAL INTERCONNECT ARROWS (DEDICATED CHANNELS) ================= -->
  <!-- 1. Host SPI -> 4x SRAM Bank (vertical channel) -->
  <line x1="133" y1="198" x2="133" y2="229" stroke="#7C3AED" stroke-width="2.0" marker-end="url(#arrViolet)"/>
  <rect x="75" y="204" width="116" height="16" rx="4" fill="#F5F3FF" stroke="#C4B5FD" stroke-width="0.8"/>
  <text x="133" y="215" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.6" font-weight="800" fill="#6D28D9">Boot Load / CSR Bus</text>

  <!-- 2. Host SPI -> Barrel Core CSRs -->
  <line x1="242" y1="134" x2="292" y2="134" stroke="#7C3AED" stroke-width="1.8" marker-end="url(#arrViolet)"/>

  <!-- 3. SRAM #1+#2 -> Barrel Core (32b VLIW IF) -->
  <path d="M 242 336 L 268 336 L 268 232 L 292 232" fill="none" stroke="#4F46E5" stroke-width="2.2" marker-end="url(#arrIndigo)"/>
  <rect x="247" y="274" width="43" height="24" rx="4" fill="#EEF2FF" stroke="#818CF8" stroke-width="0.9"/>
  <text x="268.5" y="284.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" font-weight="800" fill="#3730A3">32-bit</text>
  <text x="268.5" y="294.0" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.2" font-weight="800" fill="#3730A3">VLIW IF</text>

  <!-- 4. SRAM #3 <-> Byte Engine & DMA (bidirectional) -->
  <path d="M 242 478 L 292 478" fill="none" stroke="#059669" stroke-width="2.2" marker-start="url(#arrEmerald)" marker-end="url(#arrEmerald)"/>
  <rect x="246" y="485" width="45" height="22" rx="4" fill="#ECFDF5" stroke="#34D399" stroke-width="0.9"/>
  <text x="268.5" y="494.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.0" font-weight="800" fill="#065F46">SRAM3</text>
  <text x="268.5" y="503.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.0" font-weight="800" fill="#065F46">16b Bus</text>

  <!-- 5. SRAM #4 <- RLE LA (routed cleanly underneath at y=636) -->
  <path d="M 1047 612 L 1047 640 L 133 640 L 133 628" fill="none" stroke="#7C3AED" stroke-width="1.8" stroke-dasharray="5,3" marker-end="url(#arrViolet)"/>
  <rect x="520" y="631" width="166" height="16" rx="4" fill="#F5F3FF" stroke="#C4B5FD" stroke-width="0.8"/>
  <text x="603" y="642" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.6" font-weight="800" fill="#6D28D9">60 MHz RLE Pin Capture → SRAM #4</text>

  <!-- 6. Barrel Core <-> Pin Front-End (3 clean parallel horizontal channels) -->
  <!-- Lane Out / OE -->
  <line x1="628" y1="154" x2="684" y2="154" stroke="#0284C7" stroke-width="2.0" marker-start="url(#arrCyan)" marker-end="url(#arrCyan)"/>
  <rect x="633" y="135" width="49" height="15" rx="3" fill="#F0F9FF" stroke="#7DD3FC" stroke-width="0.8"/>
  <text x="657.5" y="145.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.1" font-weight="800" fill="#0369A1">16b Lanes</text>

  <!-- 1-cyc Traps (CLC/TCAM) -->
  <line x1="684" y1="224" x2="631" y2="224" stroke="#E11D48" stroke-width="2.0" marker-end="url(#arrRose)"/>
  <rect x="633" y="205" width="49" height="15" rx="3" fill="#FFF1F2" stroke="#FDA4AF" stroke-width="0.8"/>
  <text x="657.5" y="215.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.1" font-weight="800" fill="#BE123C">1-cyc Trap</text>

  <!-- DPLL Bits / Pop -->
  <line x1="628" y1="292" x2="684" y2="292" stroke="#0891B2" stroke-width="2.0" marker-start="url(#arrCyan)" marker-end="url(#arrCyan)"/>
  <rect x="633" y="273" width="49" height="15" rx="3" fill="#ECFEFF" stroke="#67E8F9" stroke-width="0.8"/>
  <text x="657.5" y="283.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.1" font-weight="800" fill="#0E7490">2× DPLL</text>

  <!-- 7. Pin Front-End <-> Chip Pads -->
  <line x1="1030" y1="242" x2="1060" y2="242" stroke="#0284C7" stroke-width="2.4" marker-start="url(#arrCyan)" marker-end="url(#arrCyan)"/>

  <!-- 8. Barrel Core <-> Data Plane (2 clean vertical channels between y=400 and y=446) -->
  <!-- Channel A: CRC Taps & Thread FIFOs -->
  <line x1="564" y1="402" x2="564" y2="443" stroke="#059669" stroke-width="2.0" marker-start="url(#arrEmerald)" marker-end="url(#arrEmerald)"/>
  <rect x="466" y="413" width="144" height="18" rx="4" fill="#ECFDF5" stroke="#6EE7B7" stroke-width="0.9"/>
  <text x="538" y="425" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.7" font-weight="800" fill="#065F46">WB CRC Taps &amp; 8× Thread FIFOs</text>

  <!-- Channel B: Ext2 Event Xbar & DMA Burst -->
  <path d="M 610 402 L 610 422 L 812 422 L 812 443" fill="none" stroke="#4F46E5" stroke-width="1.9" marker-start="url(#arrIndigo)" marker-end="url(#arrIndigo)"/>
  <rect x="656" y="413" width="136" height="18" rx="4" fill="#EEF2FF" stroke="#A5B4FC" stroke-width="0.9"/>
  <text x="724" y="425" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.7" font-weight="800" fill="#3730A3">Ext2 1-cyc Events &amp; DMA</text>

  <!-- Channel C: Pin FE -> RLE LA Tap -->
  <path d="M 962 400 L 962 422 L 1047 422 L 1047 443" fill="none" stroke="#7C3AED" stroke-width="1.8" marker-end="url(#arrViolet)"/>
  <rect x="928" y="413" width="96" height="18" rx="4" fill="#F5F3FF" stroke="#C4B5FD" stroke-width="0.9"/>
  <text x="976" y="425" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.6" font-weight="800" fill="#6D28D9">Pin &amp; TCAM Tap</text>
</svg>"""
    return svg, W, H


# ---------------------------------------------------------------------------
# Figure 3: 32-bit VLIW ISA Bitfield Layout + Asymmetric TDM Wheel & 2x DPLL
# ---------------------------------------------------------------------------

def build_vliw_isa_and_tdm_svg() -> Tuple[str, int, int]:
    W, H = 1160, 690

    # Exact RTL bitfields from v02/rtl/braavos_v02_barrel_core.v lines 326-333:
    # [31:28] TX (4b), [27:25] RX (3b), [24:22] OE (3b), [21:19] SS (3b),
    # [18:17] CRC (2b), [16:13] FLOW (4b), [12:10] DLY (3b), [9:0] IMM (10b)
    fields = [
        # (hi, lo, name, color, bg, ops_line1, ops_line2)
        (31, 28, "TX", "#4F46E5", "#EEF2FF",
         "16 ops: TX_NOP, TX_TSR, TX_DIFF_SHIFT",
         "TX_C0/C1, TX_TOG, TX_SE0, J/K, TX_PULL"),
        (27, 25, "RX", "#0284C7", "#F0F9FF",
         "8 ops: RX_NOP, RX_SAMP_L0/L2/DIFF",
         "RX_PUSH, RX_SAMP_L0_INV, CLR, ARB_CHK"),
        (24, 22, "OE", "#0D9488", "#F0FDFA",
         "8 ops: OE_KEEP, OE_L0/L1/DIFF_DRV",
         "OE_L0/L1/DIFF_HIZ, OE_ALL_HIZ (HW OD)"),
        (21, 19, "SS", "#059669", "#ECFDF5",
         "8 ops: SS_NONE, SS_L1_0/1/TOG/HIZ",
         "SS_L1_OD0 (Open-Drain), SS_L3_0/1"),
        (18, 17, "CRC", "#D97706", "#FFFBEB",
         "4 ops (WB stage): CRC_NONE, CRC_TX",
         "CRC_RX, CRC_INIT (Zero EX Critical Path)"),
        (16, 13, "FLOW", "#E11D48", "#FFF1F2",
         "16 ops: NEXT, JMP, JNZ_X/Y, JPIN, JFLAG",
         "RPT, WAIT, WAIT_60, WAIT_DPLL, EVT, HALT"),
        (12, 10, "DLY", "#7C3AED", "#F5F3FF",
         "3-bit Extra TDM Slot Delay (0..7 slots)",
         "Zero-bubble cycle pacing per VLIW bundle"),
        (9,  0,  "IMM", "#334155", "#F1F5F9",
         "10-bit Immediate: 7b PC target / loop count",
         "WAIT mode[9:7]+lane, WAIT_60[9:0], DPLL[0]"),
    ]

    bar_x0 = 40.0
    bit_w = 33.75  # 32 * 33.75 = 1080 px (x=40..1120)
    bar_y = 128.0
    bar_h = 54.0

    # Bit ruler + field blocks
    bitfield_svg: List[str] = []
    # Top SRAM split indicator ([31:16] SRAM #2 Hi vs [15:0] SRAM #1 Lo)
    mid_x = bar_x0 + 16 * bit_w
    bitfield_svg.append(
        f'<rect x="{bar_x0:.1f}" y="94" width="{16*bit_w - 2:.1f}" height="18" rx="4" fill="#DBEAFE" stroke="#60A5FA" stroke-width="0.9"/>'
        f'<text x="{bar_x0 + 8*bit_w:.1f}" y="106.2" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.3" font-weight="800" fill="#1E40AF">SRAM #2 · Code Hi [31:16]  (16 bits)</text>'
        f'<rect x="{mid_x + 2:.1f}" y="94" width="{16*bit_w - 2:.1f}" height="18" rx="4" fill="#E0E7FF" stroke="#818CF8" stroke-width="0.9"/>'
        f'<text x="{mid_x + 8*bit_w:.1f}" y="106.2" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.3" font-weight="800" fill="#3730A3">SRAM #1 · Code Lo [15:0]  (16 bits)</text>'
    )

    # Individual bit index labels 31..0
    for b in range(31, -1, -1):
        idx = 31 - b
        bx = bar_x0 + idx * bit_w
        bitfield_svg.append(
            f'<text x="{bx + bit_w/2:.1f}" y="123" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="700" fill="#64748B">{b}</text>'
        )

    for hi, lo, name, color, bg, _, _ in fields:
        x0 = bar_x0 + (31 - hi) * bit_w
        nb = hi - lo + 1
        fw = nb * bit_w
        bitfield_svg.append(
            f'<rect x="{x0 + 1:.1f}" y="{bar_y:.1f}" width="{fw - 2:.1f}" height="{bar_h:.1f}" rx="6" '
            f'fill="{color}" stroke="#FFFFFF" stroke-width="1.2"/>'
        )
        # Subtle internal bit ticks
        for k in range(1, nb):
            tx = x0 + k * bit_w
            bitfield_svg.append(
                f'<line x1="{tx:.1f}" y1="{bar_y + bar_h - 8:.1f}" x2="{tx:.1f}" y2="{bar_y + bar_h:.1f}" stroke="#FFFFFF" stroke-opacity="0.4" stroke-width="0.9"/>'
            )
        cx = x0 + fw / 2.0
        bitfield_svg.append(
            f'<text x="{cx:.1f}" y="{bar_y + 23:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="11.5" font-weight="900" fill="#FFFFFF">{name}</text>'
            f'<text x="{cx:.1f}" y="{bar_y + 39:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.0" fill="#F1F5F9">[{hi}:{lo}] · {nb}b</text>'
        )

    # 8 Clean Opcode Summary Cards (2 rows × 4 columns)
    cards_svg: List[str] = []
    cw, ch = 260.0, 56.0
    for i, (hi, lo, name, color, bg, l1, l2) in enumerate(fields):
        row = i // 4
        col = i % 4
        cx0 = 40.0 + col * (cw + 13.33)
        cy0 = 196.0 + row * (ch + 10.0)
        cards_svg.append(f"""
        <rect x="{cx0:.1f}" y="{cy0:.1f}" width="{cw:.1f}" height="{ch:.1f}" rx="7" fill="{bg}" stroke="{color}" stroke-width="1.2"/>
        <rect x="{cx0:.1f}" y="{cy0:.1f}" width="4.5" height="{ch:.1f}" rx="2" fill="{color}"/>
        <text x="{cx0 + 12:.1f}" y="{cy0 + 16:.1f}" font-family="{FONT_SANS}" font-size="9.4" font-weight="800" fill="{color}">{name}  [{hi}:{lo}] ({hi-lo+1}-bit)</text>
        <text x="{cx0 + 12:.1f}" y="{cy0 + 32:.1f}" font-family="{FONT_SANS}" font-size="8.1" font-weight="600" fill="#1E293B">{_esc(l1)}</text>
        <text x="{cx0 + 12:.1f}" y="{cy0 + 46:.1f}" font-family="{FONT_SANS}" font-size="8.0" fill="#475569">{_esc(l2)}</text>
        """)

    # ================= BOTTOM PANEL: ASYMMETRIC TDM WHEEL [C,D,A,C,D,B] + 2x DPLL =================
    # Wheel diagram on left (center 182, 505, r_out=92, r_in=44)
    wcx, wcy = 182.0, 502.0
    r_out, r_in = 88.0, 42.0
    wheel_slots = [
        ("0", "C", "T1", "#059669"),
        ("1", "D", "T3", "#0284C7"),
        ("2", "A", "T0·DPLL0", "#D97706"),
        ("3", "C", "T1", "#059669"),
        ("4", "D", "T3", "#0284C7"),
        ("5", "B", "T2·DPLL1", "#7C3AED"),
    ]
    wheel_svg: List[str] = []
    for idx, (snum, lbl, tid, col) in enumerate(wheel_slots):
        a0 = math.radians(-90 + idx * 60 + 2)
        a1 = math.radians(-90 + (idx + 1) * 60 - 2)
        am = (a0 + a1) / 2.0
        x0_o, y0_o = wcx + r_out * math.cos(a0), wcy + r_out * math.sin(a0)
        x1_o, y1_o = wcx + r_out * math.cos(a1), wcy + r_out * math.sin(a1)
        x1_i, y1_i = wcx + r_in * math.cos(a1), wcy + r_in * math.sin(a1)
        x0_i, y0_i = wcx + r_in * math.cos(a0), wcy + r_in * math.sin(a0)
        d = (
            f"M {x0_o:.2f} {y0_o:.2f} "
            f"A {r_out:.1f} {r_out:.1f} 0 0 1 {x1_o:.2f} {y1_o:.2f} "
            f"L {x1_i:.2f} {y1_i:.2f} "
            f"A {r_in:.1f} {r_in:.1f} 0 0 0 {x0_i:.2f} {y0_i:.2f} Z"
        )
        wheel_svg.append(f'<path d="{d}" fill="{col}" stroke="#FFFFFF" stroke-width="1.4"/>')
        rm = (r_out + r_in) / 2.0
        tx, ty = wcx + rm * math.cos(am), wcy + rm * math.sin(am)
        wheel_svg.append(
            f'<text x="{tx:.1f}" y="{ty - 2:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="11.5" font-weight="900" fill="#FFFFFF">{lbl}</text>'
            f'<text x="{tx:.1f}" y="{ty + 10:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="6.8" fill="#F8FAFC">S{snum}</text>'
        )
    wheel_svg.append(
        f'<circle cx="{wcx:.1f}" cy="{wcy:.1f}" r="{r_in - 3:.1f}" fill="#0F172A"/>'
        f'<text x="{wcx:.1f}" y="{wcy - 5:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="10.2" font-weight="900" fill="#FFFFFF">L = 6</text>'
        f'<text x="{wcx:.1f}" y="{wcy + 9:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" fill="#94A3B8">60 MHz</text>'
        f'<text x="{wcx:.1f}" y="{wcy + 20:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="6.8" font-weight="700" fill="#38BDF8">[C,D,A,C,D,B]</text>'
    )

    # Timeline on right (x=378..1122, 18 clock cycles)
    tl_x0 = 492.0
    n_clks = 18
    clk_w = 34.0  # 18 * 34 = 612 px -> ends at 1104

    lane_colors = {"A": "#D97706", "B": "#7C3AED", "C": "#059669", "D": "#0284C7"}

    tl_svg: List[str] = []
    # Clock header ticks 0..17
    for c in range(n_clks):
        cx = tl_x0 + c * clk_w
        tl_svg.append(
            f'<text x="{cx + clk_w/2:.1f}" y="410" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="700" fill="#64748B">{c}</text>'
            f'<line x1="{cx:.1f}" y1="414" x2="{cx:.1f}" y2="626" stroke="#E2E8F0" stroke-width="0.8"/>'
        )
    tl_svg.append(f'<line x1="{tl_x0 + n_clks*clk_w:.1f}" y1="414" x2="{tl_x0 + n_clks*clk_w:.1f}" y2="626" stroke="#E2E8F0" stroke-width="0.8"/>')

    # Row 1: Uniform [A, B, C, D] (d=4 for all)
    r1_y = 420.0
    tl_svg.append(
        f'<text x="366" y="{r1_y + 13:.1f}" font-family="{FONT_SANS}" font-size="9.0" font-weight="800" fill="#334155">Uniform [A,B,C,D]</text>'
        f'<text x="366" y="{r1_y + 25:.1f}" font-family="{FONT_SANS}" font-size="7.8" fill="#DC2626">d=4 all · 9/24 @45% jit</text>'
    )
    unif = ["A", "B", "C", "D"]
    for c in range(n_clks):
        lane = unif[c % 4]
        col = lane_colors[lane]
        bx = tl_x0 + c * clk_w + 1.5
        tl_svg.append(
            f'<rect x="{bx:.1f}" y="{r1_y:.1f}" width="{clk_w - 3:.1f}" height="28" rx="4" fill="{col}" fill-opacity="0.24" stroke="{col}" stroke-width="1.1"/>'
            f'<text x="{bx + (clk_w-3)/2:.1f}" y="{r1_y + 17.5:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.2" font-weight="800" fill="{col}">{lane}</text>'
        )
    # Gap annotation for uniform C -> C (d=4)
    tl_svg.append(
        f'<path d="M {tl_x0 + 2*clk_w + 17:.1f} {r1_y + 32:.1f} L {tl_x0 + 6*clk_w + 17:.1f} {r1_y + 32:.1f}" stroke="#DC2626" stroke-width="1.3"/>'
        f'<text x="{tl_x0 + 4*clk_w + 17:.1f}" y="{r1_y + 42:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="700" fill="#DC2626">d = 4 clks (all 4 lanes contend!)</text>'
    )

    # Row 2: Asymmetric [C, D, A, C, D, B]
    r2_y = 478.0
    tl_svg.append(
        f'<text x="366" y="{r2_y + 13:.1f}" font-family="{FONT_SANS}" font-size="9.0" font-weight="800" fill="#0F172A">Asym [C,D,A,C,D,B]</text>'
        f'<text x="366" y="{r2_y + 25:.1f}" font-family="{FONT_SANS}" font-size="7.8" font-weight="700" fill="#059669">C,D: d=3 · 24/24 @45%</text>'
    )
    asym = ["C", "D", "A", "C", "D", "B"]
    for c in range(n_clks):
        lane = asym[c % 6]
        col = lane_colors[lane]
        bx = tl_x0 + c * clk_w + 1.5
        tl_svg.append(
            f'<rect x="{bx:.1f}" y="{r2_y:.1f}" width="{clk_w - 3:.1f}" height="30" rx="4" fill="{col}"/>'
            f'<text x="{bx + (clk_w-3)/2:.1f}" y="{r2_y + 18.5:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="9.8" font-weight="900" fill="#FFFFFF">{lane}</text>'
        )
    # Row 3: DPLL0 (Lane A) @ 60 MHz continuous (draw drop lines first so gap labels sit cleanly on top)
    r3_y = 540.0
    for pop_c in (2, 8, 14):
        px = tl_x0 + pop_c * clk_w + clk_w / 2.0
        tl_svg.append(
            f'<line x1="{px:.1f}" y1="{r3_y:.1f}" x2="{px:.1f}" y2="{r2_y + 30:.1f}" stroke="#D97706" stroke-width="1.3" stroke-dasharray="2,2"/>'
        )
    # Tight d=3 gap bracket on C (slot 0 -> slot 3) and D (slot 1 -> slot 4)
    tl_svg.append(
        f'<path d="M {tl_x0 + 0*clk_w + 17:.1f} {r2_y + 35:.1f} L {tl_x0 + 3*clk_w + 17:.1f} {r2_y + 35:.1f}" stroke="#059669" stroke-width="1.6"/>'
        f'<rect x="{tl_x0 + 1.5*clk_w - 17:.1f}" y="{r2_y + 37:.1f}" width="68" height="12" rx="3" fill="#F8FAFC"/>'
        f'<text x="{tl_x0 + 1.5*clk_w + 17:.1f}" y="{r2_y + 46:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.8" font-weight="800" fill="#059669">C: d=3 clks</text>'
        f'<path d="M {tl_x0 + 4*clk_w + 17:.1f} {r2_y + 35:.1f} L {tl_x0 + 7*clk_w + 17:.1f} {r2_y + 35:.1f}" stroke="#0284C7" stroke-width="1.6"/>'
        f'<rect x="{tl_x0 + 5.5*clk_w - 17:.1f}" y="{r2_y + 37:.1f}" width="68" height="12" rx="3" fill="#F8FAFC"/>'
        f'<text x="{tl_x0 + 5.5*clk_w + 17:.1f}" y="{r2_y + 46:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.8" font-weight="800" fill="#0284C7">D: d=3 clks</text>'
        f'<path d="M {tl_x0 + 8*clk_w + 17:.1f} {r2_y + 35:.1f} L {tl_x0 + 14*clk_w + 17:.1f} {r2_y + 35:.1f}" stroke="#D97706" stroke-width="1.4" stroke-dasharray="3,2"/>'
        f'<rect x="{tl_x0 + 11*clk_w - 40:.1f}" y="{r2_y + 37:.1f}" width="114" height="12" rx="3" fill="#F8FAFC"/>'
        f'<text x="{tl_x0 + 11*clk_w + 17:.1f}" y="{r2_y + 46:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.8" font-weight="700" fill="#B45309">A: d=6 (DPLL0 drains)</text>'
    )

    tl_svg.append(
        f'<text x="366" y="{r3_y + 12:.1f}" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" fill="#B45309">HW DPLL0 (Lane A)</text>'
        f'<text x="366" y="{r3_y + 24:.1f}" font-family="{FONT_SANS}" font-size="7.6" fill="#78350F">60 MHz · 0-clk start lock</text>'
        f'<rect x="{tl_x0 + 1:.1f}" y="{r3_y:.1f}" width="{n_clks*clk_w - 2:.1f}" height="28" rx="5" fill="#FEF3C7" stroke="#F59E0B" stroke-width="1.2"/>'
    )
    # Show exact 60 MHz edge lock markers
    for lock_c, label in [(0.4, "Start Lock (0-clk err)"), (5.2, "Bit0 Sample"), (10.2, "Bit1 Sample"), (15.2, "Bit2 Sample")]:
        lx = tl_x0 + lock_c * clk_w
        tl_svg.append(
            f'<line x1="{lx:.1f}" y1="{r3_y + 3:.1f}" x2="{lx:.1f}" y2="{r3_y + 25:.1f}" stroke="#D97706" stroke-width="1.8"/>'
            f'<circle cx="{lx:.1f}" cy="{r3_y + 14:.1f}" r="3.2" fill="#D97706"/>'
            f'<text x="{lx + 6:.1f}" y="{r3_y + 17:.1f}" font-family="{FONT_SANS}" font-size="7.6" font-weight="700" fill="#92400E">{label}</text>'
        )

    # Row 4: DPLL1 (Lane B) @ 60 MHz continuous
    r4_y = 582.0
    tl_svg.append(
        f'<text x="366" y="{r4_y + 12:.1f}" font-family="{FONT_SANS}" font-size="8.8" font-weight="800" fill="#6D28D9">HW DPLL1 (Lane B)</text>'
        f'<text x="366" y="{r4_y + 24:.1f}" font-family="{FONT_SANS}" font-size="7.6" fill="#4C1D95">60 MHz · 0-clk start lock</text>'
        f'<rect x="{tl_x0 + 1:.1f}" y="{r4_y:.1f}" width="{n_clks*clk_w - 2:.1f}" height="28" rx="5" fill="#EDE9FE" stroke="#8B5CF6" stroke-width="1.2"/>'
    )
    for lock_c, label in [(1.8, "Start Lock (0-clk err)"), (7.5, "Bit0 Sample"), (13.0, "Bit1 Sample")]:
        lx = tl_x0 + lock_c * clk_w
        tl_svg.append(
            f'<line x1="{lx:.1f}" y1="{r4_y + 3:.1f}" x2="{lx:.1f}" y2="{r4_y + 25:.1f}" stroke="#7C3AED" stroke-width="1.8"/>'
            f'<circle cx="{lx:.1f}" cy="{r4_y + 14:.1f}" r="3.2" fill="#7C3AED"/>'
            f'<text x="{lx + 6:.1f}" y="{r4_y + 17:.1f}" font-family="{FONT_SANS}" font-size="7.6" font-weight="700" fill="#5B21B6">{label}</text>'
        )

    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">
  <defs>
    <linearGradient id="isaHdr" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0%" stop-color="#0F172A"/>
      <stop offset="100%" stop-color="#1E1B4B"/>
    </linearGradient>
    <filter id="sh2" x="-3%" y="-3%" width="106%" height="110%">
      <feDropShadow dx="0" dy="2" stdDeviation="2.5" flood-color="#0F172A" flood-opacity="0.07"/>
    </filter>
  </defs>

  <rect width="{W}" height="{H}" fill="#F8FAFC"/>

  <!-- Header -->
  <rect x="0" y="0" width="{W}" height="60" fill="url(#isaHdr)"/>
  <text x="28" y="28" font-family="{FONT_SANS}" font-size="17" font-weight="800" fill="#F8FAFC">32-Bit VLIW Instruction Bundle &amp; Asymmetric TDM Wheel + 2× Hardware DPLL</text>
  <text x="28" y="46" font-family="{FONT_SANS}" font-size="9.8" fill="#94A3B8">Exact RTL Bitfields (braavos_v02_barrel_core.v L326–333) · Joint L≤8 Wheel Catalog (1,544 entries) + 60 MHz DPLL0/1 Clock Recovery</text>

  <!-- TOP PANEL: 32-bit VLIW Bitfield Layout -->
  <g filter="url(#sh2)">
    <rect x="20" y="72" width="1120" height="264" rx="10" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1.2"/>
  </g>
  <text x="40" y="88" font-family="{FONT_SANS}" font-size="9.6" font-weight="800" letter-spacing="0.7" fill="#312E81">A.  32-BIT PARALLEL VLIW INSTRUCTION WORD  (EXECUTED ATOMICALLY IN EX STAGE; CRC STROBED IN WB)</text>
  {''.join(bitfield_svg)}
  {''.join(cards_svg)}

  <!-- BOTTOM PANEL: Asymmetric TDM Wheel & DPLL Timeline -->
  <g filter="url(#sh2)">
    <rect x="20" y="352" width="1120" height="320" rx="10" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1.2"/>
  </g>
  <text x="40" y="374" font-family="{FONT_SANS}" font-size="9.6" font-weight="800" letter-spacing="0.7" fill="#0F172A">B.  ASYMMETRIC TDM WHEEL [C, D, A, C, D, B]  +  2× HARDWARE PI-DPLL  (4-PORT 45%-JITTER UART STRESS PROOF)</text>
  <text x="1120" y="374" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="700" fill="#059669">Live RTL: 9/24 (Uniform) → 24/24 (100% Pass)</text>

  <!-- Left Wheel Box -->
  <rect x="38" y="388" width="298" height="268" rx="8" fill="#F8FAFC" stroke="#E2E8F0" stroke-width="1.1"/>
  {''.join(wheel_svg)}
  <!-- Legend under wheel -->
  <rect x="50" y="598" width="274" height="48" rx="6" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="0.9"/>
  <circle cx="64" cy="613" r="4.5" fill="#059669"/>
  <circle cx="76" cy="613" r="4.5" fill="#0284C7"/>
  <text x="86" y="616.5" font-family="{FONT_SANS}" font-size="8.3" font-weight="700" fill="#1E293B">C (T1), D (T3): d = 3 clks (20 MHz, 2× tighter)</text>
  <circle cx="64" cy="632" r="4.5" fill="#D97706"/>
  <circle cx="76" cy="632" r="4.5" fill="#7C3AED"/>
  <text x="86" y="635.5" font-family="{FONT_SANS}" font-size="8.3" font-weight="700" fill="#1E293B">A (T0), B (T2): d = 6 + HW DPLL0/1 (0-clk lock)</text>

  <!-- Right Timeline Box -->
  <rect x="352" y="388" width="770" height="268" rx="8" fill="#F8FAFC" stroke="#E2E8F0" stroke-width="1.1"/>
  <text x="492" y="399" font-family="{FONT_SANS}" font-size="8.0" font-weight="800" fill="#475569">60 MHz SYSTEM CLOCK CYCLES →</text>
  {''.join(tl_svg)}

  <!-- Bottom Result Callout Pill inside Timeline -->
  <rect x="366" y="624" width="740" height="24" rx="5" fill="#ECFDF5" stroke="#10B981" stroke-width="1"/>
  <text x="736" y="639.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#065F46">Joint Wheel + DPLL Synthesizer (461 ms): 2 tightest UART lanes offloaded to DPLL0/1 (0-clk start quantization) → remaining 2 lanes get d=3 slots → 96/96 lanes PASS @ 45% jitter</text>
</svg>"""
    return svg, W, H


# ---------------------------------------------------------------------------
# Figure 4: 4-Panel Live Waveforms Showcase (Real Verified Timing & Traces)
# ---------------------------------------------------------------------------

def _square_wave_path(x0: float, y_hi: float, y_lo: float, n_pulses: int, width: float) -> str:
    step = width / (n_pulses * 2.0)
    pts = [f"M {x0:.1f} {y_hi:.1f}"]
    x = x0
    for _ in range(n_pulses):
        pts.append(f"L {x:.1f} {y_lo:.1f}")
        x += step
        pts.append(f"L {x:.1f} {y_lo:.1f}")
        pts.append(f"L {x:.1f} {y_hi:.1f}")
        x += step
        pts.append(f"L {x:.1f} {y_hi:.1f}")
    return " ".join(pts)


def build_live_waveforms_svg() -> Tuple[str, int, int]:
    W, H = 1200, 760

    # Helper for burst waveform (Manchester / data activity envelope)
    def burst_box(x: float, y: float, w: float, h: float, color: str, label: str, sub: str = "") -> str:
        # Draw internal hatch/transition ticks so it looks like a crisp digital logic analyzer packet
        ticks = []
        n = max(4, int(w / 6))
        for i in range(1, n):
            tx = x + i * (w / n)
            ticks.append(f'<line x1="{tx:.1f}" y1="{y+2:.1f}" x2="{tx:.1f}" y2="{y+h-2:.1f}" stroke="{color}" stroke-opacity="0.22" stroke-width="0.8"/>')
        sub_svg = (
            f'<text x="{x + w/2:.1f}" y="{y + h - 4:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="6.8" fill="#CBD5E1">{_esc(sub)}</text>'
            if sub else ""
        )
        ly = y + (11.5 if sub else h / 2 + 3.2)
        return (
            f'<polygon points="{x:.1f},{y+h/2:.1f} {x+4:.1f},{y:.1f} {x+w-4:.1f},{y:.1f} {x+w:.1f},{y+h/2:.1f} {x+w-4:.1f},{y+h:.1f} {x+4:.1f},{y+h:.1f}" '
            f'fill="{color}" fill-opacity="0.24" stroke="{color}" stroke-width="1.3"/>'
            + "".join(ticks)
            + f'<text x="{x + w/2:.1f}" y="{ly:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.8" font-weight="800" fill="#F8FAFC">{_esc(label)}</text>'
            + sub_svg
        )

    # Panel A: 10BASE-T ARP & ICMP
    pa_x, pa_y, pa_w, pa_h = 20, 72, 572, 326
    # Panel B: HFT Risk Gate + 50.0 ns TCAM Kill-Switch
    pb_x, pb_y, pb_w, pb_h = 608, 72, 572, 326
    # Panel C: Hung-I2C 9-SCL UM10204 Recovery
    pc_x, pc_y, pc_w, pc_h = 20, 414, 572, 326
    # Panel D: 2 Mbaud UART Adversarial Eye & Boundary Witness
    pd_x, pd_y, pd_w, pd_h = 608, 414, 572, 326

    # I2C 9-SCL clock pulse path inside Panel C
    i2c_scl_9 = _square_wave_path(254, 520, 536, 9, 114)
    i2c_scl_a2 = _square_wave_path(418, 520, 536, 12, 124)

    # Panel D eye diagram coordinates (T_bit = 30.0 clks, centered on Bit 1: nominal edges at 60 & 90 clks, sample at 72.0 clks!)
    # Dedicated label lane on left (x=642..730); map clk [45..95] (50 clks) -> x = [740..1130] (390 px => 7.8 px/clk)
    d_x0 = 740.0
    d_scale = 7.8
    def clk_to_dx(c: float) -> float:
        return d_x0 + (c - 45.0) * d_scale

    # Nominal edge at 60.0, Sample at 72.0 (right edge of Bit 1 at 90.0)
    x_nom_l = clk_to_dx(60.0)     # 857.0
    x_samp = clk_to_dx(72.0)      # 950.6
    x_nom_r = clk_to_dx(90.0)     # 1091.0
    x_b_pass = clk_to_dx(48.0)    # 763.4  (disp = 12.0 -> PASS 0x01)
    x_b_fail = clk_to_dx(47.875)  # 762.4  (disp = 12.125 -> FAIL 0x00)

    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">
  <defs>
    <linearGradient id="wfHdr" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0%" stop-color="#0F172A"/>
      <stop offset="100%" stop-color="#1E293B"/>
    </linearGradient>
    <marker id="arrW" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5.5" markerHeight="5.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#F8FAFC"/>
    </marker>
    <marker id="arrR" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5.5" markerHeight="5.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#F43F5E"/>
    </marker>
    <marker id="arrG" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5.5" markerHeight="5.5" orient="auto-start-reverse">
      <path d="M 0 1 L 10 5 L 0 9 z" fill="#34D399"/>
    </marker>
  </defs>

  <rect width="{W}" height="{H}" fill="#0B1120"/>

  <!-- Header -->
  <rect x="0" y="0" width="{W}" height="58" fill="url(#wfHdr)"/>
  <line x1="0" y1="58" x2="{W}" y2="58" stroke="#1E3A5F" stroke-width="1.2"/>
  <text x="24" y="27" font-family="{FONT_SANS}" font-size="17" font-weight="800" fill="#F8FAFC">Post-Layout &amp; RTL Simulation Waveforms — Autonomous Timing Showcase</text>
  <text x="24" y="45" font-family="{FONT_SANS}" font-size="9.5" fill="#94A3B8">Drawn from Verified Live RTL VCD Traces &amp; JSON Artifacts (eth10_onchip_responder_v035 · hft_risk_bridge_v039 · autonomous_demos_v037 · adv_superopt_v0313)</text>
  <rect x="974" y="15" width="204" height="26" rx="13" fill="#064E3B" stroke="#10B981" stroke-width="1"/>
  <text x="1076" y="31.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#A7F3D0">60 MHz LIVE RTL · 0 HOST SPI · 0 OD VIO</text>

  <!-- ==================== PANEL A: 10BASE-T ARP & ICMP ==================== -->
  <rect x="{pa_x}" y="{pa_y}" width="{pa_w}" height="{pa_h}" rx="10" fill="#111A2E" stroke="#1E2D4A" stroke-width="1.3"/>
  <rect x="{pa_x}" y="{pa_y}" width="{pa_w}" height="30" rx="10" fill="#172554"/>
  <rect x="{pa_x}" y="{pa_y + 16}" width="{pa_w}" height="14" fill="#172554"/>
  <text x="{pa_x + 14}" y="{pa_y + 19.5}" font-family="{FONT_SANS}" font-size="10.2" font-weight="800" fill="#93C5FD">A.  Zero-Host 10BASE-T ARP &amp; ICMP Responder</text>
  <text x="{pa_x + pa_w - 14}" y="{pa_y + 19.5}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#34D399">tshark 4.2.2 PASS · 0 Contention</text>

  <!-- Subtle scope grid -->
  <line x1="120" y1="112" x2="120" y2="252" stroke="#1E293B" stroke-width="0.9"/>
  <line x1="230" y1="112" x2="230" y2="252" stroke="#1E293B" stroke-width="0.9"/>
  <line x1="340" y1="112" x2="340" y2="252" stroke="#1E293B" stroke-width="0.9"/>
  <line x1="450" y1="112" x2="450" y2="252" stroke="#1E293B" stroke-width="0.9"/>
  <line x1="560" y1="112" x2="560" y2="252" stroke="#1E293B" stroke-width="0.9"/>

  <!-- Trace 1: HOST_SPI_CSN -->
  <text x="34" y="130" font-family="{FONT_MONO}" font-size="8.2" font-weight="700" fill="#94A3B8">HOST_CSN</text>
  <line x1="114" y1="124" x2="574" y2="124" stroke="#64748B" stroke-width="1.8"/>
  <rect x="266" y="115" width="174" height="16" rx="4" fill="#064E3B" stroke="#10B981" stroke-width="0.8"/>
  <text x="353" y="126.2" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="700" fill="#A7F3D0">IDLE HIGH (0 Host SPI Txns)</text>

  <!-- Trace 2: ETH_RX_DIFF -->
  <text x="34" y="170" font-family="{FONT_MONO}" font-size="8.2" font-weight="700" fill="#38BDF8">ETH_RX±</text>
  <line x1="114" y1="168" x2="574" y2="168" stroke="#334155" stroke-width="1.1"/>
  <!-- 5x NLP pulses -->
  <path d="M 122 168 L 122 154 L 126 154 L 126 168 L 136 168 L 136 154 L 140 154 L 140 168 L 150 168 L 150 154 L 154 154 L 154 168"
        fill="none" stroke="#64748B" stroke-width="1.5"/>
  <text x="138" y="150" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.0" fill="#94A3B8">5× NLP</text>
  {burst_box(164, 155, 102, 26, "#0284C7", "ARP Req 64B", "192.168.10.1")}
  {burst_box(282, 155, 86, 26, "#E11D48", "Bad FCS", "1-bit flip")}
  {burst_box(384, 155, 110, 26, "#0284C7", "ICMP Echo 74B", "id=0x1337")}

  <!-- Trace 3: ETH_TX_DIFF -->
  <text x="34" y="218" font-family="{FONT_MONO}" font-size="8.2" font-weight="700" fill="#34D399">ETH_TX±</text>
  <line x1="114" y1="216" x2="574" y2="216" stroke="#334155" stroke-width="1.1"/>
  {burst_box(274, 203, 98, 26, "#10B981", "ARP Reply 64B", "FCS=0xF2D3 OK")}
  <!-- Silent marker under bad FCS -->
  <text x="436" y="211" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.4" font-weight="700" fill="#F43F5E">DROPPED (0 TX)</text>
  {burst_box(500, 203, 74, 26, "#10B981", "ICMP Reply", "74B FCS OK")}

  <!-- Turnaround arrows -->
  <line x1="266" y1="184" x2="274" y2="201" stroke="#FBBF24" stroke-width="1.2" stroke-dasharray="2,2"/>
  <line x1="494" y1="184" x2="500" y2="201" stroke="#FBBF24" stroke-width="1.2" stroke-dasharray="2,2"/>

  <!-- Embedded Timing Comparison Card (v0.3 vs v0.4-exp) -->
  <rect x="34" y="264" width="544" height="120" rx="8" fill="#0B1120" stroke="#1E2D4A" stroke-width="1"/>
  <text x="48" y="282" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#E2E8F0">MEASURED WIRE-TO-WIRE TURNAROUND LATENCY (FROZEN v0.3 vs v0.4-exp)</text>

  <!-- ARP Bars -->
  <text x="48" y="305" font-family="{FONT_SANS}" font-size="8.4" font-weight="700" fill="#94A3B8">ARP Reply</text>
  <rect x="132" y="294" width="218" height="13" rx="3" fill="#3B82F6"/>
  <text x="356" y="304" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#93C5FD">v0.3: 65.1 µs (3,905 clks)</text>
  <rect x="132" y="310" width="153" height="13" rx="3" fill="#10B981"/>
  <text x="291" y="320" font-family="{FONT_MONO}" font-size="8.0" font-weight="800" fill="#34D399">v0.4-exp: 45.8 µs (2,750 clks · 1.42×)</text>

  <!-- ICMP Bars -->
  <text x="48" y="349" font-family="{FONT_SANS}" font-size="8.4" font-weight="700" fill="#94A3B8">ICMP Ping</text>
  <rect x="132" y="338" width="298" height="13" rx="3" fill="#3B82F6"/>
  <text x="436" y="348" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#93C5FD">v0.3: 89.3 µs (5,355 clks)</text>
  <rect x="132" y="354" width="206" height="13" rx="3" fill="#10B981"/>
  <text x="344" y="364" font-family="{FONT_MONO}" font-size="8.0" font-weight="800" fill="#34D399">v0.4-exp: 61.8 µs (3,705 clks · 1.45×)</text>

  <!-- ==================== PANEL B: HFT RISK GATE & 50.0 ns KILL-SWITCH ==================== -->
  <rect x="{pb_x}" y="{pb_y}" width="{pb_w}" height="{pb_h}" rx="10" fill="#111A2E" stroke="#1E2D4A" stroke-width="1.3"/>
  <rect x="{pb_x}" y="{pb_y}" width="{pb_w}" height="30" rx="10" fill="#4C0519"/>
  <rect x="{pb_x}" y="{pb_y + 16}" width="{pb_w}" height="14" fill="#4C0519"/>
  <text x="{pb_x + 14}" y="{pb_y + 19.5}" font-family="{FONT_SANS}" font-size="10.2" font-weight="800" fill="#FDA4AF">B.  Zero-Host HFT Pre-Trade Risk Gate &amp; 50.0 ns TCAM Kill-Switch</text>
  <text x="{pb_x + pb_w - 14}" y="{pb_y + 19.5}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#34D399">10/10 sigrok PASS · 0.0 ns Jitter</text>

  <!-- Trace 1: UART_RX (1.5 Mbps) -->
  <text x="622" y="132" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#38BDF8">UART_RX</text>
  <line x1="702" y1="128" x2="1162" y2="128" stroke="#334155" stroke-width="1.1"/>
  {burst_box(708, 115, 100, 25, "#0284C7", "Order #1 OK", "AAPL 250")}
  {burst_box(822, 115, 92, 25, "#E11D48", "Bad CRC", "Dropped")}
  {burst_box(928, 115, 96, 25, "#F59E0B", "Fat-Finger", "Risk Drop")}
  {burst_box(1042, 115, 104, 25, "#0284C7", "Order #2 OK", "12b Resync")}

  <!-- Trace 2: SYM_CLK / DATA (TCAM Trigger at cyc 28,447) -->
  <text x="622" y="172" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#FBBF24">TCAM_IN</text>
  <line x1="702" y1="174" x2="942" y2="174" stroke="#475569" stroke-width="1.3"/>
  <path d="M 942 174 L 946 158 L 952 158 L 956 174 L 962 174 L 966 158 L 976 158 L 980 174 L 1162 174"
        fill="none" stroke="#FBBF24" stroke-width="1.8"/>
  <circle cx="966" cy="158" r="3.5" fill="#FBBF24"/>
  <text x="938" y="153" text-anchor="end" font-family="{FONT_MONO}" font-size="7.4" font-weight="700" fill="#FDE68A">cyc 28,447 (Rule Match)</text>

  <!-- Trace 3: KILL_ALERT_N (Open-Drain, falls at cyc 28,450 -> Δ=3 clks = 50.0 ns!) -->
  <text x="622" y="212" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#F43F5E">KILL_N</text>
  <path d="M 702 199 L 978 199 L 978 219 L 1034 219 L 1034 199 L 1162 199" fill="none" stroke="#F43F5E" stroke-width="2.2"/>
  <rect x="978" y="199" width="56" height="20" fill="#F43F5E" fill-opacity="0.22"/>
  <!-- 50.0 ns Reflex Callout Box -->
  <line x1="966" y1="162" x2="966" y2="232" stroke="#FBBF24" stroke-width="1.1" stroke-dasharray="2,2"/>
  <line x1="978" y1="199" x2="978" y2="232" stroke="#F43F5E" stroke-width="1.1" stroke-dasharray="2,2"/>
  <rect x="782" y="226" width="194" height="22" rx="5" fill="#881337" stroke="#F43F5E" stroke-width="1.2"/>
  <text x="879" y="240.5" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.2" font-weight="800" fill="#FFE4E6">Δ = 3 clks = 50.0 ns HW REFLEX!</text>
  <text x="1038" y="238" font-family="{FONT_MONO}" font-size="7.2" fill="#FDA4AF">cyc 28,450 (OD LOW)</text>

  <!-- Trace 4: SPI Egress (2.5 MHz Mode 0) -->
  <text x="622" y="274" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#34D399">SPI_OUT</text>
  <line x1="702" y1="270" x2="1162" y2="270" stroke="#334155" stroke-width="1.1"/>
  {burst_box(768, 257, 94, 25, "#10B981", "SPI Tx #1", "12B 0x56..14")}
  <text x="954" y="273" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.8" font-weight="700" fill="#94A3B8">0 Leaked Bytes (CRC / Risk / Kill)</text>
  {burst_box(1078, 257, 84, 25, "#10B981", "SPI Tx #2", "12B 0x56..B2")}

  <!-- Wire-to-wire comparison card -->
  <rect x="622" y="298" width="544" height="86" rx="8" fill="#0B1120" stroke="#1E2D4A" stroke-width="1"/>
  <text x="636" y="316" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#E2E8F0">WIRE-TO-WIRE TRANSLATION LATENCY (UART DATA END → SPI CS_N FALL)</text>

  <text x="636" y="340" font-family="{FONT_SANS}" font-size="8.4" font-weight="700" fill="#94A3B8">Frozen v0.3</text>
  <rect x="726" y="329" width="248" height="14" rx="3" fill="#3B82F6"/>
  <text x="980" y="339.5" font-family="{FONT_MONO}" font-size="8.2" font-weight="700" fill="#93C5FD">14.33 µs (860 clks · 0.0 ns jitter)</text>

  <text x="636" y="366" font-family="{FONT_SANS}" font-size="8.4" font-weight="700" fill="#34D399">v0.4-exp</text>
  <rect x="726" y="355" width="165" height="14" rx="3" fill="#10B981"/>
  <text x="897" y="365.5" font-family="{FONT_MONO}" font-size="8.2" font-weight="800" fill="#34D399">9.53 µs (572 clks · 1.50× faster!)</text>

  <!-- ==================== PANEL C: HUNG-I2C 9-SCL UM10204 RECOVERY ==================== -->
  <rect x="{pc_x}" y="{pc_y}" width="{pc_w}" height="{pc_h}" rx="10" fill="#111A2E" stroke="#1E2D4A" stroke-width="1.3"/>
  <rect x="{pc_x}" y="{pc_y}" width="{pc_w}" height="30" rx="10" fill="#064E3B"/>
  <rect x="{pc_x}" y="{pc_y + 16}" width="{pc_w}" height="14" fill="#064E3B"/>
  <text x="{pc_x + 14}" y="{pc_y + 19.5}" font-family="{FONT_SANS}" font-size="10.2" font-weight="800" fill="#A7F3D0">C.  Autonomous Hung-I2C 9-SCL UM10204 Recovery &amp; NACK Retry</text>
  <text x="{pc_x + pc_w - 14}" y="{pc_y + 19.5}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#FDE68A">0 OD Violations · 0 Host SPI</text>

  <!-- Phase Banner Strip -->
  <rect x="114" y="454" width="98" height="18" rx="3" fill="#7F1D1D" stroke="#EF4444" stroke-width="0.8"/>
  <text x="163" y="466" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.4" font-weight="800" fill="#FECACA">1. Hung Bus (SDA=0)</text>

  <rect x="218" y="454" width="184" height="18" rx="3" fill="#78350F" stroke="#F59E0B" stroke-width="0.8"/>
  <text x="310" y="466" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.4" font-weight="800" fill="#FDE68A">2. 9-SCL UM10204 Recovery (34.8 µs)</text>

  <rect x="408" y="454" width="166" height="18" rx="3" fill="#064E3B" stroke="#10B981" stroke-width="0.8"/>
  <text x="491" y="466" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.4" font-weight="800" fill="#A7F3D0">3. Retry: 0x50 → 0xA5, 0x3C</text>

  <!-- Trace 1: HOST_CSN -->
  <text x="34" y="494" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#94A3B8">HOST_CSN</text>
  <line x1="114" y1="490" x2="574" y2="490" stroke="#64748B" stroke-width="1.6"/>
  <text x="344" y="486" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.2" fill="#94A3B8">IDLE HIGH — 11,195 cycles (186.6 µs) autonomous session</text>

  <!-- Trace 2: I2C_SCL (uio[0]) -->
  <text x="34" y="532" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#FBBF24">I2C_SCL</text>
  <line x1="114" y1="520" x2="254" y2="520" stroke="#FBBF24" stroke-width="1.6"/>
  <path d="{i2c_scl_9}" fill="none" stroke="#FBBF24" stroke-width="1.7"/>
  <line x1="368" y1="520" x2="418" y2="520" stroke="#FBBF24" stroke-width="1.6"/>
  <path d="{i2c_scl_a2}" fill="none" stroke="#34D399" stroke-width="1.6"/>
  <line x1="542" y1="520" x2="574" y2="520" stroke="#34D399" stroke-width="1.6"/>
  <text x="311" y="514" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="800" fill="#FDE68A">9 Exact Recovery Clocks</text>

  <!-- Trace 3: I2C_SDA (uio[1]) -->
  <text x="34" y="574" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#38BDF8">I2C_SDA</text>
  <!-- Stuck low until 9th SCL clock (x=362), then releases HIGH, then STOP, then clean Attempt 2 -->
  <path d="M 114 580 L 362 580 L 362 560 L 386 560 L 386 580 L 396 580 L 396 560 L 418 560"
        fill="none" stroke="#38BDF8" stroke-width="1.9"/>
  <rect x="114" y="566" width="248" height="14" fill="#EF4444" fill-opacity="0.18"/>
  <text x="234" y="576" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.4" font-weight="800" fill="#FCA5A5">Target Stuck SDA LOW → Released on 9th SCL</text>
  <text x="391" y="556" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.0" font-weight="800" fill="#FBBF24">STOP</text>
  {burst_box(418, 558, 134, 24, "#10B981", "0x50 · A5 · 3C (ACK)", "sigrok-cli PASS")}
  <line x1="552" y1="560" x2="574" y2="560" stroke="#34D399" stroke-width="1.8"/>

  <!-- Exact Cycle Timeline Ruler -->
  <line x1="114" y1="600" x2="574" y2="600" stroke="#334155" stroke-width="1.1"/>
  <text x="122" y="613" font-family="{FONT_MONO}" font-size="7.2" fill="#94A3B8">cyc 217</text>
  <text x="218" y="613" font-family="{FONT_MONO}" font-size="7.2" fill="#FBBF24">2,217 Detect</text>
  <text x="342" y="613" font-family="{FONT_MONO}" font-size="7.2" fill="#FBBF24">4,305 STOP</text>
  <text x="456" y="613" font-family="{FONT_MONO}" font-size="7.2" fill="#34D399">4,849 Retry</text>
  <text x="536" y="613" font-family="{FONT_MONO}" font-size="7.2" fill="#38BDF8">11,195 IRQ</text>

  <!-- Companion Demo 1b Card: NACK Flush & Clean Retry -->
  <rect x="34" y="628" width="544" height="98" rx="8" fill="#0B1120" stroke="#1E2D4A" stroke-width="1"/>
  <text x="48" y="646" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#A7F3D0">DEMO 1A &amp; 1B VERIFIED TELEMETRY (autonomous_demos_v037.json)</text>
  <rect x="48" y="656" width="252" height="58" rx="6" fill="#111A2E" stroke="#F59E0B" stroke-width="1"/>
  <text x="58" y="672" font-family="{FONT_SANS}" font-size="8.3" font-weight="800" fill="#FBBF24">Demo 1a: Hung-I2C 9-SCL Auto-Recovery</text>
  <text x="58" y="687" font-family="{FONT_MONO}" font-size="7.6" fill="#E2E8F0">Recovery: 2,088 clks (34.8 µs v0.3 / 34.2 µs v0.4)</text>
  <text x="58" y="702" font-family="{FONT_MONO}" font-size="7.6" fill="#34D399">sigrok: Start→0x50 ACK→A5 ACK→3C ACK→Stop</text>

  <rect x="312" y="656" width="252" height="58" rx="6" fill="#111A2E" stroke="#38BDF8" stroke-width="1"/>
  <text x="322" y="672" font-family="{FONT_SANS}" font-size="8.3" font-weight="800" fill="#7DD3FC">Demo 1b: First-Attempt NACK Flush &amp; Retry</text>
  <text x="322" y="687" font-family="{FONT_MONO}" font-size="7.6" fill="#E2E8F0">Session: 9,608 clks (160.1 µs) · Status 0xACED</text>
  <text x="322" y="702" font-family="{FONT_MONO}" font-size="7.6" fill="#34D399">0x50 NACK→Stop→Clean Retry→0xA5,0x3C ACK</text>

  <!-- ==================== PANEL D: 2 MBAUD UART ADVERSARIAL EYE & WITNESS ==================== -->
  <rect x="{pd_x}" y="{pd_y}" width="{pd_w}" height="{pd_h}" rx="10" fill="#111A2E" stroke="#1E2D4A" stroke-width="1.3"/>
  <rect x="{pd_x}" y="{pd_y}" width="{pd_w}" height="30" rx="10" fill="#3B0764"/>
  <rect x="{pd_x}" y="{pd_y + 16}" width="{pd_w}" height="14" fill="#3B0764"/>
  <text x="{pd_x + 14}" y="{pd_y + 19.5}" font-family="{FONT_SANS}" font-size="10.2" font-weight="800" fill="#E9D5FF">D.  2 Mbaud UART Adversarial Eye &amp; Live RTL Failure Witness</text>
  <text x="{pd_x + pd_w - 14}" y="{pd_y + 19.5}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" font-weight="700" fill="#34D399">Z3 UNSAT (83.3 ms) · 0.125-clk Sharp</text>

  <!-- Eye Axis & Bit Cell Background -->
  <rect x="632" y="456" width="526" height="146" rx="8" fill="#0B1120" stroke="#1E2D4A" stroke-width="1"/>
  <text x="646" y="472" font-family="{FONT_SANS}" font-size="8.2" font-weight="800" fill="#CBD5E1">BIT-1 EYE MARGIN AT 2.0 MBAUD (T_bit = 30.0 clks @ 60 MHz · Nominal Edge = 60.0 · Sample = 72.0)</text>

  <!-- Safe sample vertical line at clk=72.0 -->
  <line x1="{x_samp:.1f}" y1="496" x2="{x_samp:.1f}" y2="594" stroke="#38BDF8" stroke-width="1.8" stroke-dasharray="4,2"/>
  <rect x="{x_samp - 34:.1f}" y="480" width="68" height="15" rx="3" fill="#0C4A6E" stroke="#38BDF8" stroke-width="0.9"/>
  <text x="{x_samp:.1f}" y="490.5" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" font-weight="800" fill="#BAE6FD">SAMP 72.0</text>

  <!-- Nominal left edge line at clk=60.0 -->
  <line x1="{x_nom_l:.1f}" y1="496" x2="{x_nom_l:.1f}" y2="594" stroke="#94A3B8" stroke-width="1.2" stroke-dasharray="2,2"/>
  <text x="{x_nom_l:.1f}" y="490" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" font-weight="700" fill="#CBD5E1">NOM 60.0</text>

  <!-- Nominal right edge line at clk=90.0 -->
  <line x1="{x_nom_r:.1f}" y1="496" x2="{x_nom_r:.1f}" y2="594" stroke="#94A3B8" stroke-width="1.0" stroke-dasharray="2,2"/>
  <text x="{x_nom_r:.1f}" y="490" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" font-weight="700" fill="#CBD5E1">EDGE 90.0</text>

  <!-- Bar 1: Tuned Loop (±6.0 clks around nominal edge -> 54..66 left) -->
  <text x="644" y="514" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#94A3B8">Tuned Loop</text>
  <rect x="{clk_to_dx(60.0 - 6.0):.1f}" y="503" width="{12.0 * d_scale:.1f}" height="15" rx="3" fill="#64748B" fill-opacity="0.48" stroke="#94A3B8" stroke-width="1"/>
  <text x="{clk_to_dx(60.0):.1f}" y="513.5" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" font-weight="700" fill="#F1F5F9">±6.0 clks (20%)</text>

  <!-- Bar 2: Nominal Unrolled (±10.0 clks) -->
  <text x="644" y="542" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#93C5FD">Nominal Unroll</text>
  <rect x="{clk_to_dx(60.0 - 10.0):.1f}" y="531" width="{20.0 * d_scale:.1f}" height="15" rx="3" fill="#2563EB" fill-opacity="0.48" stroke="#60A5FA" stroke-width="1"/>
  <text x="{clk_to_dx(60.0):.1f}" y="541.5" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" font-weight="700" fill="#DBEAFE">±10.0 clks (33% UI)</text>

  <!-- Bar 3: Adversarial Unrolled (--adv-superopt, ±12.0 clks Z3 UNSAT!) -->
  <text x="644" y="570" font-family="{FONT_SANS}" font-size="8.0" font-weight="800" fill="#34D399">Adv-Superopt</text>
  <rect x="{clk_to_dx(60.0 - 12.0):.1f}" y="559" width="{24.0 * d_scale:.1f}" height="17" rx="3" fill="#059669" fill-opacity="0.58" stroke="#34D399" stroke-width="1.4"/>
  <text x="{clk_to_dx(60.0):.1f}" y="570.5" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="800" fill="#ECFDF5">±12.0 clks (40% · Z3 UNSAT)</text>

  <!-- Cliff boundary marker at clk=48.0 / 47.875 -->
  <line x1="{x_b_pass:.1f}" y1="554" x2="{x_b_pass:.1f}" y2="594" stroke="#F43F5E" stroke-width="2.0"/>
  <circle cx="{x_b_pass:.1f}" cy="567.5" r="3.8" fill="#F43F5E"/>
  <text x="{x_b_pass + 58:.1f}" y="592" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.4" font-weight="800" fill="#FDA4AF">◄ CLIFF: 48.0 PASS / 47.875 FAIL</text>

  <!-- Live RTL Boundary Witness Card -->
  <rect x="632" y="612" width="526" height="114" rx="8" fill="#0B1120" stroke="#1E2D4A" stroke-width="1"/>
  <text x="646" y="630" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#E9D5FF">EXACT BOUNDARY PROOF &amp; LIVE FROZEN-RTL FAILURE WITNESS (test1_2mbaud_boundary_witness)</text>

  <!-- Left box: PASS boundary -->
  <rect x="646" y="640" width="242" height="74" rx="6" fill="#06281E" stroke="#10B981" stroke-width="1.2"/>
  <text x="658" y="657" font-family="{FONT_SANS}" font-size="8.4" font-weight="800" fill="#34D399">CERTIFIED BOUNDARY  (disp = 12.000 clks)</text>
  <text x="658" y="673" font-family="{FONT_MONO}" font-size="7.8" fill="#ECFDF5">• Z3 QF_BV: UNSAT (0 failures ≤ 12.0 clks)</text>
  <text x="658" y="688" font-family="{FONT_MONO}" font-size="7.8" fill="#ECFDF5">• Live RTL @ edge 60.0 clks → RX = 0x01 ✓</text>
  <text x="658" y="703" font-family="{FONT_MONO}" font-size="7.8" fill="#A7F3D0">• Live RTL @ edge 48.0 clks → RX = 0x01 ✓</text>

  <!-- Right box: FAIL witness 0.125 clks beyond! -->
  <rect x="902" y="640" width="242" height="74" rx="6" fill="#3B0816" stroke="#F43F5E" stroke-width="1.2"/>
  <text x="914" y="657" font-family="{FONT_SANS}" font-size="8.4" font-weight="800" fill="#FDA4AF">LIVE RTL FAIL WITNESS (+0.125 clk beyond!)</text>
  <text x="914" y="673" font-family="{FONT_MONO}" font-size="7.8" fill="#FFE4E6">• Edge = 47.875 clks (disp = 12.125 clks)</text>
  <text x="914" y="688" font-family="{FONT_MONO}" font-size="7.8" fill="#FFE4E6">• Live RTL RX = 0x00 (exact bit-flip cliff!)</text>
  <text x="914" y="703" font-family="{FONT_MONO}" font-size="7.8" fill="#FECDD3">• 4 Mbaud prog: 1.0 → 2.0 → 4.0 clks</text>
</svg>"""
    return svg, W, H


# ---------------------------------------------------------------------------
# Figure 5: 2x2 Verification, Compiler & SDF Executive Dashboard
# ---------------------------------------------------------------------------

def build_verification_dashboard_svg() -> Tuple[str, int, int]:
    W, H = 1200, 760

    # --- TOP-LEFT: 3-Corner SDF Delay Monotonicity (v0.3 & v0.4-exp) ---
    # Exact verified values (ns) from gl_sdf_family_matrix_v0312.json & sdf_family_matrix_52480192823.json
    sdf_groups = [
        ("MISO\nv0.3", [2.55, 1.63, 1.11]),
        ("MISO\nv0.4", [2.79, 1.86, 1.33]),
        ("UIO\nv0.3",  [4.55, 2.81, 1.83]),
        ("UIO\nv0.4",  [5.33, 3.34, 2.20]),
        ("SRAM\nv0.3", [6.36, 3.80, 2.32]),
        ("SRAM\nv0.4", [6.35, 3.79, 2.30]),
    ]
    c_colors = ["#EF4444", "#3B82F6", "#10B981"]  # Slow, Typ, Fast
    chart_x0, chart_y0 = 66.0, 152.0
    chart_w, chart_h = 502.0, 178.0
    max_ns = 7.2

    sdf_svg: List[str] = []
    # Horizontal gridlines 0..7 ns
    for gv in range(0, 8):
        gy = chart_y0 + chart_h - (gv / max_ns) * chart_h
        sdf_svg.append(
            f'<line x1="{chart_x0:.1f}" y1="{gy:.1f}" x2="{chart_x0 + chart_w:.1f}" y2="{gy:.1f}" stroke="#E2E8F0" stroke-width="0.9"/>'
            f'<text x="{chart_x0 - 8:.1f}" y="{gy + 3:.1f}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.0" fill="#64748B">{gv} ns</text>'
        )

    grp_w = chart_w / len(sdf_groups)
    bw = 18.0
    for gi, (glabel, vals) in enumerate(sdf_groups):
        gx_center = chart_x0 + (gi + 0.5) * grp_w
        # Slight visual grouping divider between MISO/UIO/SRAM pairs
        if gi in (2, 4):
            dx = chart_x0 + gi * grp_w
            sdf_svg.append(f'<line x1="{dx:.1f}" y1="{chart_y0:.1f}" x2="{dx:.1f}" y2="{chart_y0 + chart_h:.1f}" stroke="#CBD5E1" stroke-width="1" stroke-dasharray="3,3"/>')
        start_x = gx_center - 1.5 * bw - 2.0
        for ci, val in enumerate(vals):
            bh = (val / max_ns) * chart_h
            bx = start_x + ci * (bw + 2.0)
            by = chart_y0 + chart_h - bh
            sdf_svg.append(
                f'<rect x="{bx:.1f}" y="{by:.1f}" width="{bw:.1f}" height="{bh:.1f}" rx="3" fill="{c_colors[ci]}"/>'
                f'<text x="{bx + bw/2:.1f}" y="{by - 3.5:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="6.8" font-weight="700" fill="#1E293B">{val:.2f}</text>'
            )
        l_top, l_bot = glabel.split("\n")
        sdf_svg.append(
            f'<text x="{gx_center:.1f}" y="{chart_y0 + chart_h + 14:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.4" font-weight="800" fill="#0F172A">{l_top}</text>'
            f'<text x="{gx_center:.1f}" y="{chart_y0 + chart_h + 25:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.6" font-weight="700" fill="{"#4F46E5" if l_bot=="v0.3" else "#059669"}">{l_bot}</text>'
        )

    # --- TOP-RIGHT: Compiler & Superoptimizer Progression ---
    comp_items = [
        ("120-Bundle Multi-Port (strict 2%)", 63.3, 99.2, "76/120 → 119/120", "--superopt", "#4F46E5"),
        ("49-Period Native 8N1 UART", 12.2, 100.0, "6/49 → 49/49", "--uart-abs-edge", "#0284C7"),
        ("45%-Jitter 4-Port UART RX", 37.5, 100.0, "9/24 → 24/24", "--adv-superopt+DPLL", "#059669"),
        ("80-Group Slow Mixed (320 lanes)", 69.7, 90.9, "223/320 → 291/320", "--abs-edge", "#7C3AED"),
    ]
    comp_svg: List[str] = []
    cb_x0 = 636.0
    cb_w = 408.0  # 100% bar width -> ends at 1044
    for idx, (title, p_base, p_opt, frac, flag, col) in enumerate(comp_items):
        cy = 148.0 + idx * 54.0
        w_base = (p_base / 100.0) * cb_w
        w_opt = (p_opt / 100.0) * cb_w
        comp_svg.append(f"""
        <text x="{cb_x0:.1f}" y="{cy:.1f}" font-family="{FONT_SANS}" font-size="9.0" font-weight="800" fill="#0F172A">{_esc(title)}</text>
        <text x="{cb_x0 + cb_w + 114:.1f}" y="{cy:.1f}" text-anchor="end" font-family="{FONT_MONO}" font-size="7.8" font-weight="700" fill="{col}">{_esc(flag)}</text>
        <!-- Track -->
        <rect x="{cb_x0:.1f}" y="{cy + 7:.1f}" width="{cb_w:.1f}" height="24" rx="5" fill="#E2E8F0"/>
        <!-- Optimized full bar -->
        <rect x="{cb_x0:.1f}" y="{cy + 7:.1f}" width="{w_opt:.1f}" height="24" rx="5" fill="{col}"/>
        <!-- Baseline inner overlay bar -->
        <rect x="{cb_x0:.1f}" y="{cy + 7:.1f}" width="{w_base:.1f}" height="24" rx="5" fill="#64748B"/>
        <!-- Baseline pct label -->
        <text x="{cb_x0 + max(w_base/2, 24):.1f}" y="{cy + 22.5:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="8.0" font-weight="800" fill="#FFFFFF">{p_base:.1f}%</text>
        <!-- Optimized pct label -->
        <text x="{cb_x0 + w_opt - 6:.1f}" y="{cy + 22.5:.1f}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="900" fill="#FFFFFF">{p_opt:.1f}%</text>
        <!-- Exact fraction right column -->
        <text x="{cb_x0 + cb_w + 12:.1f}" y="{cy + 22.5:.1f}" font-family="{FONT_MONO}" font-size="8.2" font-weight="800" fill="#1E293B">{_esc(frac)}</text>
        """)

    # --- BOTTOM-LEFT: Verification Depth Matrix (8 Crisp Tiles, 2 cols × 4 rows) ---
    verif_tiles = [
        ("External Decoders", "59 / 59", "55 sigrok + tshark · 249/249 1b flips", "#059669"),
        ("Invented Unseen Peers", "12 / 12", "+ 12/12 neg controls · 0 OD/cont", "#0284C7"),
        ("Clean-Room Predictor", "12,160 / 12,160", "12,122 exact · 0 unexplained", "#4F46E5"),
        ("4-Way Isolation Proof", "40 / 40", "160/160 lanes · 0 host SPI", "#0D9488"),
        ("Formal RTL === GL", "13 / 13", "equiv_induct (9,405 / 9,552 $equiv)", "#7C3AED"),
        ("RTL Mutation Killing", "97 / 97", "86 v0.3 + 11 v0.4 · 100% killed", "#E11D48"),
        ("Hostile Compiler Fuzz", "3,070 / 3,070", "6 clean-room axes · 0 failures", "#D97706"),
        ("Whole-Chip Hostile Fuzz", "450 / 450", "8.78M cycles · 0 X/Z · 0 OD", "#059669"),
    ]
    verif_svg: List[str] = []
    tw, th = 262.0, 58.0
    for i, (tname, tval, tsub, tcol) in enumerate(verif_tiles):
        r = i // 2
        c = i % 2
        tx = 36.0 + c * (tw + 14.0)
        ty = 462.0 + r * (th + 10.0)
        verif_svg.append(f"""
        <rect x="{tx:.1f}" y="{ty:.1f}" width="{tw:.1f}" height="{th:.1f}" rx="7" fill="#F8FAFC" stroke="#CBD5E1" stroke-width="1.1"/>
        <rect x="{tx:.1f}" y="{ty:.1f}" width="4.5" height="{th:.1f}" rx="2" fill="{tcol}"/>
        <text x="{tx + 12:.1f}" y="{ty + 18:.1f}" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#334155">{_esc(tname)}</text>
        <text x="{tx + tw - 10:.1f}" y="{ty + 21:.1f}" text-anchor="end" font-family="{FONT_MONO}" font-size="11.2" font-weight="900" fill="{tcol}">{_esc(tval)}</text>
        <text x="{tx + 12:.1f}" y="{ty + 36:.1f}" font-family="{FONT_SANS}" font-size="7.7" fill="#64748B">{_esc(tsub)}</text>
        <rect x="{tx + 12:.1f}" y="{ty + 44:.1f}" width="{tw - 22:.1f}" height="6" rx="3" fill="{tcol}" fill-opacity="0.20"/>
        <rect x="{tx + 12:.1f}" y="{ty + 44:.1f}" width="{tw - 22:.1f}" height="6" rx="3" fill="{tcol}"/>
        """)

    # --- BOTTOM-RIGHT: Frozen v0.3 vs v0.4-exp Physical & Speedup Scorecard ---
    speedups = [
        ("Byte Engine 36-Insn ALU", 2.17, "182 → 84 clks", "#059669"),
        ("Crossbar Auto-Discovery", 1.71, "7,431 → 4,354 clks", "#0D9488"),
        ("HFT Wire-to-Wire Bridge", 1.50, "14.33 → 9.53 µs", "#0284C7"),
        ("10BASE-T ICMP Turnaround", 1.45, "89.3 → 61.8 µs", "#4F46E5"),
        ("10BASE-T ARP Turnaround", 1.42, "65.1 → 45.8 µs", "#6366F1"),
    ]
    sp_svg: List[str] = []
    sb_x0 = 786.0
    sb_max_w = 248.0  # maps 2.3x -> 248 px
    for i, (sname, mult, detail, col) in enumerate(speedups):
        sy = 472.0 + i * 28.0
        bw_s = (mult / 2.35) * sb_max_w
        sp_svg.append(f"""
        <text x="626" y="{sy + 12:.1f}" font-family="{FONT_SANS}" font-size="8.5" font-weight="700" fill="#1E293B">{_esc(sname)}</text>
        <rect x="{sb_x0:.1f}" y="{sy:.1f}" width="{sb_max_w:.1f}" height="17" rx="4" fill="#E2E8F0"/>
        <rect x="{sb_x0:.1f}" y="{sy:.1f}" width="{bw_s:.1f}" height="17" rx="4" fill="{col}"/>
        <text x="{sb_x0 + bw_s - 6:.1f}" y="{sy + 11.8:.1f}" text-anchor="end" font-family="{FONT_MONO}" font-size="8.6" font-weight="900" fill="#FFFFFF">{mult:.2f}×</text>
        <text x="{sb_x0 + sb_max_w + 10:.1f}" y="{sy + 11.8:.1f}" font-family="{FONT_MONO}" font-size="7.8" font-weight="700" fill="#475569">{_esc(detail)}</text>
        """)

    # Physical comparison strip at bottom of Bottom-Right card
    phys_cards = [
        ("Slow Slew Vios", "48 → 27", "-44% fewer", "#059669"),
        ("SRAM Slew Pins", "5 → 2", "0 fast vios", "#0284C7"),
        ("Latches / Negedge", "0 / 0", "Both revs", "#4F46E5"),
        ("DRC / LVS / ANT", "0 / 0 / 0", "42/42 SDF", "#7C3AED"),
    ]
    phys_svg: List[str] = []
    pw_c = 128.0
    for i, (pn, pv, ps, pc) in enumerate(phys_cards):
        px = 626.0 + i * (pw_c + 8.0)
        py = 636.0
        phys_svg.append(f"""
        <rect x="{px:.1f}" y="{py:.1f}" width="{pw_c:.1f}" height="74" rx="7" fill="#F8FAFC" stroke="{pc}" stroke-width="1.3"/>
        <text x="{px + pw_c/2:.1f}" y="{py + 18:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.8" font-weight="800" fill="#475569">{_esc(pn)}</text>
        <text x="{px + pw_c/2:.1f}" y="{py + 42:.1f}" text-anchor="middle" font-family="{FONT_MONO}" font-size="13.2" font-weight="900" fill="{pc}">{_esc(pv)}</text>
        <text x="{px + pw_c/2:.1f}" y="{py + 60:.1f}" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.8" font-weight="700" fill="#1E293B">{_esc(ps)}</text>
        """)

    svg = f"""<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">
  <defs>
    <linearGradient id="dashHdr" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0%" stop-color="#0F172A"/>
      <stop offset="100%" stop-color="#1E293B"/>
    </linearGradient>
    <filter id="shDash" x="-3%" y="-3%" width="106%" height="110%">
      <feDropShadow dx="0" dy="2" stdDeviation="2.5" flood-color="#0F172A" flood-opacity="0.06"/>
    </filter>
  </defs>

  <rect width="{W}" height="{H}" fill="#F8FAFC"/>

  <!-- Header -->
  <rect x="0" y="0" width="{W}" height="58" fill="url(#dashHdr)"/>
  <text x="24" y="27" font-family="{FONT_SANS}" font-size="17" font-weight="800" fill="#F8FAFC">BRAAVOS Verification Depth, Compiler Superoptimization &amp; 3-Corner SDF Dashboard</text>
  <text x="24" y="45" font-family="{FONT_SANS}" font-size="9.5" fill="#94A3B8">Frozen v0.3 (5c15dbb) &amp; Experimental v0.4-exp (faf8f4d) · IHP sg13cmos5l 60 MHz Post-Layout Sign-Off Evidence Summary</text>
  <rect x="964" y="15" width="214" height="26" rx="13" fill="#064E3B" stroke="#10B981" stroke-width="1"/>
  <text x="1071" y="31.5" text-anchor="middle" font-family="{FONT_SANS}" font-size="8.6" font-weight="800" fill="#A7F3D0">ALL GATES PASS · 0 UNEXPLAINED DIFFS</text>

  <!-- ==================== Q1 TOP-LEFT: 3-CORNER SDF MONOTONICITY ==================== -->
  <g filter="url(#shDash)">
    <rect x="20" y="72" width="572" height="326" rx="10" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1.2"/>
  </g>
  <text x="36" y="95" font-family="{FONT_SANS}" font-size="10.8" font-weight="800" fill="#0F172A">1.  3-Corner Back-Annotated SDF Delay Monotonicity (slow &gt; typ &gt; fast)</text>
  <text x="36" y="111" font-family="{FONT_SANS}" font-size="8.4" fill="#64748B">Measured average propagation delays across 14×3 = 42 corner simulations (0 X/Z on both revisions)</text>

  <!-- Legend -->
  <rect x="36" y="122" width="10" height="10" rx="2" fill="#EF4444"/>
  <text x="50" y="130.5" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#334155">Slow (1.08V 125°C)</text>
  <rect x="148" y="122" width="10" height="10" rx="2" fill="#3B82F6"/>
  <text x="162" y="130.5" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#334155">Typ (1.20V 25°C)</text>
  <rect x="248" y="122" width="10" height="10" rx="2" fill="#10B981"/>
  <text x="262" y="130.5" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#334155">Fast (1.32V -40°C)</text>

  <rect x="424" y="119" width="152" height="18" rx="9" fill="#ECFDF5" stroke="#10B981" stroke-width="0.9"/>
  <text x="500" y="131" text-anchor="middle" font-family="{FONT_SANS}" font-size="7.8" font-weight="800" fill="#065F46">42/42 PASS · STRICT MONOTONIC</text>

  {''.join(sdf_svg)}

  <rect x="36" y="366" width="540" height="22" rx="5" fill="#F1F5F9"/>
  <text x="306" y="380" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.3" font-weight="700" fill="#334155">v0.3 (5c15dbb) &amp; v0.4-exp (faf8f4d) both prove slow &gt; typ &gt; fast across MISO, UIO &amp; SRAM + 100 MHz overclock contrast</text>

  <!-- ==================== Q2 TOP-RIGHT: COMPILER & SUPEROPT PROGRESSION ==================== -->
  <g filter="url(#shDash)">
    <rect x="608" y="72" width="572" height="326" rx="10" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1.2"/>
  </g>
  <text x="624" y="95" font-family="{FONT_SANS}" font-size="10.8" font-weight="800" fill="#0F172A">2.  Compiler &amp; Superoptimizer Progression (Default → Advanced)</text>
  <text x="624" y="111" font-family="{FONT_SANS}" font-size="8.4" fill="#64748B">Zero-RTL-change compiler lifts across blinded multi-port, UART, high-jitter &amp; mixed-rate suites</text>

  <!-- Legend -->
  <rect x="624" y="120" width="10" height="10" rx="2" fill="#64748B"/>
  <text x="638" y="128.5" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#334155">Baseline (default)</text>
  <rect x="738" y="120" width="10" height="10" rx="2" fill="#4F46E5"/>
  <text x="752" y="128.5" font-family="{FONT_SANS}" font-size="8.0" font-weight="700" fill="#334155">Superoptimized (--superopt / --abs-edge / --adv-superopt)</text>

  {''.join(comp_svg)}

  <rect x="624" y="366" width="540" height="22" rx="5" fill="#EEF2FF"/>
  <text x="894" y="380" text-anchor="middle" font-family="{FONT_MONO}" font-size="7.7" font-weight="700" fill="#3730A3">Plus: 248/248 Manchester audit · 80/80 SPI Modes 0–3 @ 5 clks · 488/500 startup align · 0 pin-safety regressions</text>

  <!-- ==================== Q3 BOTTOM-LEFT: VERIFICATION DEPTH MATRIX ==================== -->
  <g filter="url(#shDash)">
    <rect x="20" y="414" width="572" height="326" rx="10" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1.2"/>
  </g>
  <text x="36" y="437" font-family="{FONT_SANS}" font-size="10.8" font-weight="800" fill="#0F172A">3.  Independent Verification, Formal &amp; Adversarial Fuzz Depth Matrix</text>
  <text x="36" y="452" font-family="{FONT_SANS}" font-size="8.4" fill="#64748B">Unmodified external decoders, independent models, Yosys MiniSAT/Z3 proofs &amp; hostile fuzzers</text>

  {''.join(verif_svg)}

  <!-- ==================== Q4 BOTTOM-RIGHT: v0.3 vs v0.4-exp SCORECARD ==================== -->
  <g filter="url(#shDash)">
    <rect x="608" y="414" width="572" height="326" rx="10" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="1.2"/>
  </g>
  <text x="624" y="437" font-family="{FONT_SANS}" font-size="10.8" font-weight="800" fill="#0F172A">4.  Frozen v0.3 (5c15dbb) vs v0.4-exp (faf8f4d) Speedup &amp; Physical Scorecard</text>
  <text x="624" y="452" font-family="{FONT_SANS}" font-size="8.4" fill="#64748B">Measured RTL speedups from 1-deep fetch-ahead Byte Engine &amp; post-GRT slew polish (64 extra FFs)</text>

  {''.join(sp_svg)}

  <text x="626" y="625" font-family="{FONT_SANS}" font-size="8.4" font-weight="800" letter-spacing="0.6" fill="#475569">PHYSICAL SIGNOFF COMPARISON (v0.3 → v0.4-exp)</text>
  {''.join(phys_svg)}
</svg>"""
    return svg, W, H


# ---------------------------------------------------------------------------
# Standalone Interactive HTML Visual Showcase Artifact
# ---------------------------------------------------------------------------

def build_interactive_html_showcase(fig_dir: Path, out_html: Path) -> None:
    def b64_file(p: Path) -> str:
        return base64.b64encode(p.read_bytes()).decode("ascii")

    entries = [
        ("die_v03", "die_gds_v03_annotated.png", "Frozen v0.3 (5c15dbb) Routed Layout GDS",
         "Routed Tiny Tapeout IHP sg13cmos5l GDS render with pixel-accurate DEF overlays for all 4× 1 KiB SRAM macros, central stdcell logic sea, 3-corner STA (64.8 / 102.3 / 152.7 MHz), and 42/42 SDF post-layout simulation."),
        ("die_v04", "die_gds_v04_annotated.png", "Experimental v0.4-exp (faf8f4d) Routed Layout GDS",
         "Routed Tiny Tapeout v0.4-exp GDS render featuring the 2.17× fetch-ahead Byte Engine, Transactional HOLD/KEEP/UNDO/RESUME DMA, and slew polish (48→27 slow, 5→2 SRAM, 0 fast)."),
        ("arch", "architecture_overview.png", "System Architecture Overview",
         "Clean vector signal-flow diagram connecting Host SPI Loader, 4×1 KiB Hard SRAMs, 4-Context 32-bit VLIW Barrel Core, 60 MHz Pin Front-End (CLC/TCAM/2×DPLL), and 16-bit Byte Engine + Ext2 Dual-DMA."),
        ("isa", "vliw_isa_and_tdm_wheel.png", "32-bit VLIW ISA & Asymmetric TDM Wheel + 2× DPLL",
         "Exact RTL 32-bit VLIW bundle layout ([31:28] TX .. [9:0] IMM) paired with the asymmetric [C,D,A,C,D,B] wheel + 2× hardware PI-DPLL timeline proving 24/24 (100%) 4-port UART pass at 45% jitter."),
        ("wave", "live_waveforms_showcase.png", "Post-Layout & RTL Simulation Waveforms Showcase",
         "Four verified waveform panels: Zero-Host 10BASE-T ARP/ICMP, HFT Pre-Trade Risk Gate with 50.0 ns (3-cycle) TCAM kill-switch, Hung-I2C 9-SCL UM10204 recovery, and 2 Mbaud UART adversarial eye + 47.875-clk live RTL fail witness."),
        ("dash", "verification_and_sdf_dashboard.png", "Verification Depth, Superoptimizer & 3-Corner SDF Dashboard",
         "2×2 executive metrics dashboard covering 3-corner SDF monotonicity (42/42 PASS), compiler superoptimization jumps (63%→99.2%, 6→49/49, 9→24/24, 223→291/320), verification matrix, and v0.3 vs v0.4-exp speedups."),
    ]

    imgs_b64: Dict[str, str] = {}
    for key, fname, _, _ in entries:
        p = fig_dir / fname
        if p.exists():
            imgs_b64[key] = b64_file(p)

    cards_html = []
    for key, fname, title, desc in entries:
        if key not in imgs_b64:
            continue
        cards_html.append(f"""
        <article class="fig-card" data-key="{key}">
          <div class="fig-head">
            <div>
              <h3>{_esc(title)}</h3>
              <p>{_esc(desc)}</p>
            </div>
            <span class="fname-pill">{_esc(fname)}</span>
          </div>
          <div class="fig-img-wrap" onclick="openLightbox('{key}', '{_esc(title)}', '{_esc(fname)}')">
            <img id="img-{key}" src="data:image/png;base64,{imgs_b64[key]}" alt="{_esc(title)}" loading="lazy"/>
            <span class="zoom-hint">Click to Zoom</span>
          </div>
        </article>
        """)

    compare_section = ""
    if "die_v03" in imgs_b64 and "die_v04" in imgs_b64:
        compare_section = f"""
        <section class="compare-panel" id="tab-compare">
          <div class="compare-head">
            <div>
              <h2>Interactive Routed Layout Curtain — Frozen v0.3 (5c15dbb) ↔ v0.4-exp (faf8f4d)</h2>
              <p>Drag the slider to compare post-route layout density, macro alignment, STA margins, and slew reduction side-by-side.</p>
            </div>
            <div class="compare-badges">
              <span class="badge blue">LEFT: Frozen v0.3 (5c15dbb)</span>
              <span class="badge green">RIGHT: v0.4-exp (faf8f4d)</span>
            </div>
          </div>
          <div class="curtain-wrap" id="curtainWrap">
            <img src="data:image/png;base64,{imgs_b64['die_v04']}" class="curtain-base" alt="v0.4-exp routed layout"/>
            <div class="curtain-top" id="curtainTop">
              <img src="data:image/png;base64,{imgs_b64['die_v03']}" alt="v0.3 routed layout"/>
            </div>
            <div class="curtain-line" id="curtainLine"><div class="curtain-knob">↔</div></div>
            <input type="range" min="0" max="100" value="50" class="curtain-range" id="curtainRange" aria-label="Compare v0.3 and v0.4-exp routed layout"/>
          </div>
        </section>
        """

    html_doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1"/>
<title>BRAAVOS — Publication-Grade Visuals Gallery</title>
<style>
  :root {{
    --bg: #070C18; --surf: #0F172A; --card: #111A2E; --border: #1E2D4A;
    --ink: #F1F5F9; --muted: #94A3B8; --accent: #38BDF8; --green: #10B981;
  }}
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    font-family: -apple-system, BlinkMacSystemFont, 'Lato', 'Segoe UI', Roboto, sans-serif;
    background: var(--bg); color: var(--ink); line-height: 1.5; padding-bottom: 64px;
  }}
  header {{
    background: linear-gradient(120deg, #0B1120 0%, #172554 60%, #0F172A 100%);
    border-bottom: 1px solid #1E3A5F; padding: 24px 32px;
  }}
  .hdr-inner {{ max-width: 1440px; margin: 0 auto; display: flex; flex-wrap: wrap; gap: 16px; align-items: center; justify-content: space-between; }}
  .brand {{ display: flex; align-items: center; gap: 14px; }}
  .logo {{
    background: #4F46E5; color: #FFF; font-weight: 900; letter-spacing: 1.4px;
    padding: 7px 14px; border-radius: 8px; font-size: 14px;
  }}
  header h1 {{ font-size: 22px; font-weight: 800; color: #F8FAFC; }}
  header p {{ font-size: 13px; color: #94A3B8; margin-top: 2px; }}
  .kpis {{ display: flex; flex-wrap: wrap; gap: 10px; }}
  .kpi {{
    background: rgba(15,23,42,0.75); border: 1px solid #283A5E; border-radius: 10px;
    padding: 8px 14px; text-align: center; min-width: 112px;
  }}
  .kpi .v {{ font-size: 16px; font-weight: 900; color: #34D399; font-family: ui-monospace, monospace; }}
  .kpi .l {{ font-size: 11px; color: #94A3B8; }}

  .toolbar {{
    max-width: 1440px; margin: 20px auto 0; padding: 0 24px;
    display: flex; flex-wrap: wrap; gap: 8px; align-items: center;
  }}
  .tab-btn {{
    background: var(--card); color: #CBD5E1; border: 1px solid var(--border);
    padding: 8px 15px; border-radius: 999px; font-size: 13px; font-weight: 700;
    cursor: pointer; transition: all 0.15s ease;
  }}
  .tab-btn:hover {{ border-color: var(--accent); color: #FFF; }}
  .tab-btn.active {{ background: #4F46E5; border-color: #6366F1; color: #FFF; }}

  main {{ max-width: 1440px; margin: 20px auto 0; padding: 0 24px; }}
  .compare-panel {{
    background: var(--card); border: 1px solid var(--border); border-radius: 14px;
    padding: 20px; margin-bottom: 24px;
  }}
  .compare-head {{ display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 12px; margin-bottom: 14px; }}
  .compare-head h2 {{ font-size: 17px; font-weight: 800; }}
  .compare-head p {{ font-size: 13px; color: var(--muted); }}
  .compare-badges {{ display: flex; gap: 8px; }}
  .badge {{ font-size: 11px; font-weight: 800; padding: 5px 10px; border-radius: 999px; }}
  .badge.blue {{ background: #1E3A8A; color: #BFDBFE; }}
  .badge.green {{ background: #064E3B; color: #A7F3D0; }}

  .curtain-wrap {{
    position: relative; width: 100%; overflow: hidden; border-radius: 10px;
    border: 1px solid #334155; user-select: none; background: #0B1120;
  }}
  .curtain-base {{ display: block; width: 100%; height: auto; }}
  .curtain-top {{
    position: absolute; inset: 0; width: 50%; overflow: hidden;
  }}
  .curtain-top img {{ display: block; width: 100%; max-width: none; height: 100%; object-fit: cover; object-position: left top; }}
  .curtain-line {{
    position: absolute; top: 0; bottom: 0; left: 50%; width: 3px; background: #38BDF8;
    box-shadow: 0 0 12px rgba(56,189,248,0.85); pointer-events: none; transform: translateX(-50%);
  }}
  .curtain-knob {{
    position: absolute; top: 50%; left: 50%; transform: translate(-50%,-50%);
    width: 34px; height: 34px; border-radius: 50%; background: #0F172A;
    border: 2px solid #38BDF8; color: #F8FAFC; display: grid; place-items: center;
    font-weight: 900; font-size: 14px;
  }}
  .curtain-range {{
    position: absolute; inset: 0; width: 100%; height: 100%; opacity: 0; cursor: ew-resize;
  }}

  .gallery {{ display: grid; grid-template-columns: 1fr; gap: 22px; }}
  .fig-card {{
    background: var(--card); border: 1px solid var(--border); border-radius: 14px;
    overflow: hidden; transition: border-color 0.15s ease;
  }}
  .fig-card:hover {{ border-color: #38BDF8; }}
  .fig-head {{
    padding: 16px 20px; border-bottom: 1px solid var(--border);
    display: flex; justify-content: space-between; align-items: flex-start; gap: 14px;
  }}
  .fig-head h3 {{ font-size: 16px; font-weight: 800; color: #F8FAFC; }}
  .fig-head p {{ font-size: 13px; color: var(--muted); margin-top: 3px; max-width: 960px; }}
  .fname-pill {{
    font-family: ui-monospace, monospace; font-size: 11px; color: #7DD3FC;
    background: #0C4A6E; border: 1px solid #0284C7; padding: 4px 10px;
    border-radius: 6px; white-space: nowrap;
  }}
  .fig-img-wrap {{ position: relative; cursor: zoom-in; background: #0B1120; }}
  .fig-img-wrap img {{ display: block; width: 100%; height: auto; }}
  .zoom-hint {{
    position: absolute; right: 14px; bottom: 14px; background: rgba(15,23,42,0.86);
    color: #E2E8F0; border: 1px solid #334155; font-size: 11px; font-weight: 700;
    padding: 4px 10px; border-radius: 999px; opacity: 0.85;
  }}

  .lightbox {{
    position: fixed; inset: 0; background: rgba(2,6,23,0.94); z-index: 999;
    display: none; flex-direction: column; padding: 18px;
  }}
  .lightbox.open {{ display: flex; }}
  .lb-bar {{
    display: flex; justify-content: space-between; align-items: center;
    max-width: 1600px; width: 100%; margin: 0 auto 12px;
  }}
  .lb-bar h4 {{ font-size: 16px; font-weight: 800; }}
  .lb-close {{
    background: #1E293B; color: #FFF; border: 1px solid #475569; padding: 6px 14px;
    border-radius: 8px; cursor: pointer; font-weight: 700;
  }}
  .lb-body {{ flex: 1; overflow: auto; display: grid; place-items: center; }}
  .lb-body img {{ max-width: 98%; max-height: 92vh; border-radius: 8px; border: 1px solid #334155; }}
</style>
</head>
<body>
<header>
  <div class="hdr-inner">
    <div class="brand">
      <div class="logo">BRAAVOS</div>
      <div>
        <h1>Publication-Grade Routed Layout &amp; Verification Visuals Gallery</h1>
        <p>Frozen v0.3 (5c15dbb) &amp; Experimental v0.4-exp (faf8f4d) · IHP sg13cmos5l · 8×4 Tiles · 60 MHz</p>
      </div>
    </div>
    <div class="kpis">
      <div class="kpi"><div class="v">42 / 42</div><div class="l">3-Corner SDF</div></div>
      <div class="kpi"><div class="v">59 / 59</div><div class="l">sigrok / tshark</div></div>
      <div class="kpi"><div class="v">50.0 ns</div><div class="l">TCAM Kill Reflex</div></div>
      <div class="kpi"><div class="v">2.17×</div><div class="l">v0.4 ALU Speedup</div></div>
      <div class="kpi"><div class="v">0 / 0 / 0</div><div class="l">DRC · LVS · ANT</div></div>
    </div>
  </div>
</header>

<div class="toolbar">
  <button class="tab-btn active" onclick="filterView('all', this)">All Figures (6)</button>
  <button class="tab-btn" onclick="filterView('compare', this)">v0.3 ↔ v0.4 Layout Slider</button>
  <button class="tab-btn" onclick="filterView('die_v03', this)">v0.3 Routed GDS</button>
  <button class="tab-btn" onclick="filterView('die_v04', this)">v0.4-exp Routed GDS</button>
  <button class="tab-btn" onclick="filterView('arch', this)">Architecture</button>
  <button class="tab-btn" onclick="filterView('isa', this)">VLIW ISA &amp; TDM</button>
  <button class="tab-btn" onclick="filterView('wave', this)">Sim Waveforms</button>
  <button class="tab-btn" onclick="filterView('dash', this)">Verification &amp; SDF</button>
</div>

<main>
  {compare_section}
  <section class="gallery" id="gallery">
    {''.join(cards_html)}
  </section>
</main>

<div class="lightbox" id="lightbox" onclick="if(event.target===this) closeLightbox()">
  <div class="lb-bar">
    <h4 id="lbTitle"></h4>
    <button class="lb-close" onclick="closeLightbox()">Close (Esc)</button>
  </div>
  <div class="lb-body">
    <img id="lbImg" src="" alt=""/>
  </div>
</div>

<script>
  const range = document.getElementById('curtainRange');
  const topBox = document.getElementById('curtainTop');
  const line = document.getElementById('curtainLine');
  const wrap = document.getElementById('curtainWrap');
  function syncCurtain() {{
    if (!range || !topBox || !line || !wrap) return;
    const pct = range.value;
    topBox.style.width = pct + '%';
    line.style.left = pct + '%';
    const topImg = topBox.querySelector('img');
    if (topImg) topImg.style.width = wrap.clientWidth + 'px';
  }}
  if (range) {{
    range.addEventListener('input', syncCurtain);
    window.addEventListener('resize', syncCurtain);
    window.addEventListener('load', syncCurtain);
    setTimeout(syncCurtain, 100);
  }}

  function filterView(key, btn) {{
    document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    const cmp = document.getElementById('tab-compare');
    const cards = document.querySelectorAll('.fig-card');
    if (key === 'all') {{
      if (cmp) cmp.style.display = 'block';
      cards.forEach(c => c.style.display = 'block');
    }} else if (key === 'compare') {{
      if (cmp) cmp.style.display = 'block';
      cards.forEach(c => c.style.display = 'none');
    }} else {{
      if (cmp) cmp.style.display = 'none';
      cards.forEach(c => c.style.display = (c.dataset.key === key) ? 'block' : 'none');
    }}
    setTimeout(syncCurtain, 50);
  }}

  function openLightbox(key, title, fname) {{
    const src = document.getElementById('img-' + key).src;
    document.getElementById('lbImg').src = src;
    document.getElementById('lbTitle').textContent = title + '  —  ' + fname;
    document.getElementById('lightbox').classList.add('open');
  }}
  function closeLightbox() {{
    document.getElementById('lightbox').classList.remove('open');
  }}
  window.addEventListener('keydown', e => {{ if (e.key === 'Escape') closeLightbox(); }});
</script>
</body>
</html>"""

    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")


# ---------------------------------------------------------------------------
# Main CLI Entrypoint
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(description="Generate BRAAVOS publication-grade figures.")
    ap.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="Output directory for figures")
    ap.add_argument("--v03-gds", type=Path, default=Path("/tmp/gds_renders/v03/gds_render.png"),
                    help="Raw v0.3 GDS PNG from Tiny Tapeout CI gds_render artifact")
    ap.add_argument("--v04-gds", type=Path, default=Path("/tmp/gds_renders/v04/gds_render.png"),
                    help="Raw v0.4-exp GDS PNG from Tiny Tapeout CI gds_render artifact")
    ap.add_argument("--html-out", type=Path, default=None,
                    help="Optional path to emit self-contained interactive HTML visual showcase")
    args = ap.parse_args()

    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Annotated Routed Layout GDS Renders (v0.3 & v0.4-exp)
    for key, gds_path, fname in [
        ("v03", args.v03_gds, "die_gds_v03_annotated.png"),
        ("v04", args.v04_gds, "die_gds_v04_annotated.png"),
    ]:
        if gds_path.exists():
            svg, w, h = build_die_gds_svg(key, gds_path)
            out_png = out_dir / fname
            rasterize_svg_to_png(svg, out_png, w, h, scale=2, bg_hex="#0B1120")
            print(f"[OK] {out_png} ({w*2}x{h*2})")
        else:
            print(f"[SKIP] {fname}: raw GDS PNG not found at {gds_path}")

    # 2. Architecture Overview (SVG + PNG)
    svg, w, h = build_architecture_overview_svg()
    (out_dir / "architecture_overview.svg").write_text(svg, encoding="utf-8")
    rasterize_svg_to_png(svg, out_dir / "architecture_overview.png", w, h, scale=2, bg_hex="#F8FAFC")
    print(f"[OK] {out_dir / 'architecture_overview.svg'} & .png ({w*2}x{h*2})")

    # 3. 32-bit VLIW ISA & Asymmetric TDM Wheel (SVG + PNG)
    svg, w, h = build_vliw_isa_and_tdm_svg()
    (out_dir / "vliw_isa_and_tdm_wheel.svg").write_text(svg, encoding="utf-8")
    rasterize_svg_to_png(svg, out_dir / "vliw_isa_and_tdm_wheel.png", w, h, scale=2, bg_hex="#F8FAFC")
    print(f"[OK] {out_dir / 'vliw_isa_and_tdm_wheel.svg'} & .png ({w*2}x{h*2})")

    # 4. 4-Panel Live Waveforms Showcase (PNG)
    svg, w, h = build_live_waveforms_svg()
    rasterize_svg_to_png(svg, out_dir / "live_waveforms_showcase.png", w, h, scale=2, bg_hex="#0B1120")
    print(f"[OK] {out_dir / 'live_waveforms_showcase.png'} ({w*2}x{h*2})")

    # 5. 2x2 Verification & SDF Dashboard (PNG)
    svg, w, h = build_verification_dashboard_svg()
    rasterize_svg_to_png(svg, out_dir / "verification_and_sdf_dashboard.png", w, h, scale=2, bg_hex="#F8FAFC")
    print(f"[OK] {out_dir / 'verification_and_sdf_dashboard.png'} ({w*2}x{h*2})")

    # 6. Optional Interactive HTML Visual Showcase
    if args.html_out is not None:
        build_interactive_html_showcase(out_dir, args.html_out)
        print(f"[OK] {args.html_out} ({args.html_out.stat().st_size // 1024} KiB)")


if __name__ == "__main__":
    main()
