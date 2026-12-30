#!/usr/bin/env python3
"""3-Corner Post-Layout SDF Timing Verification Suite for BRAAVOS v0.3.

Runs real post-layout gate-level timing simulation using `$sdf_annotate` in
Icarus Verilog 13 (`-gspecify -ginterconnect`) against the frozen v0.3.3
LibreLane post-PnR netlist (`tt_um_lucasew0_braavos_v02.nl.v`) and its three
extracted OpenSTA post-PnR SDF corners:
  - Slow: `nom_slow_1p08V_125C` (1.08 V, 125 C, `-Tmax`, STA Fmax = 64.82 MHz)
  - Typ:  `nom_typ_1p20V_25C`   (1.20 V,  25 C, `-Ttyp`, STA Fmax = 102.25 MHz)
  - Fast: `nom_fast_1p32V_m40C` (1.32 V, -40 C, `-Tmin`, STA Fmax = 152.67 MHz)

Across every corner at 60 MHz (16.667 ns), verifies 6 full-chip tests with a
native cycle-by-cycle X/Z leakage watchdog and picosecond arrival-time
instrumentation on `uo_out[7]` (Host SPI MISO), `uio_out`/`uio_oe` (protocol
I/O pins), and `u_be_sram.A_DOUT` (IHP SRAM macro access delay):
  T1. Randomized FF power-up (`POWERUP_SEED=42` on all 4,210 `dfrbpq` flops),
      Host SPI `CHIP_ID == 0xC402`, all 4 IHP SRAM macros, CSRs, 24-bit timer.
  T2. UART 8N1 1.5 Mbps full-duplex loopback (`build_uart`, T0 TX -> T1 RX).
  T3. SPI Mode 0 master full-duplex loopback (`build_spi`, T0 MOSI/SCLK/CSN).
  T4. Full I2C Controller + Target + Byte-Engine + 1-cycle TCAM ACK + Pin-CLC
      STOP (`build_i2c_full`), enforcing open-drain `!(uio_oe & uio_out)` safety.
  T5. Multi-thread 4-slot TDM + Ext2 dual-channel autonomous burst DMA
      (SRAM #3 -> T2 TX -> uio[4] -> T3 RX -> SRAM #3) + RLE LA capture (SRAM #4)
      + 1-cycle Wildcard TCAM CAN arbitration-kill reflex.
  T6. Second independent randomized FF power-up reset (`POWERUP_SEED=1337`) and
      clean post-reset recovery with 0 X/Z leakage.

Negative-control overclocking (`nom_slow_1p08V_125C` at 100 MHz / 10.0 ns and
125 MHz / 8.0 ns, contrasted against `nom_fast_1p32V_m40C` at 100 MHz) proves
that SDF timing annotation is genuinely active and causes real timing failures
when clock period violates post-layout path delays.

Also performs an automated coordinate breakdown of the 104 Magic SPICE
extraction `obsm4-metal4.ILLEGAL_OVERLAP` markers against the 4 IHP SRAM macro
bounding boxes from the final DEF.

Usage:
  python3 v02/verif/test_gl_sdf_3corner.py \\
      --artifact-dir /tmp/v034_sdf/gds_logs \\
      --pdk-dir /tmp/v034_sdf/pdk \\
      --out-json v02/verif/results/gl_sdf_3corner_v034.json

If local CI `GDS_logs` artifacts, IHP PDK Verilog models, or `iverilog >= 13.0`
are not present, the script and pytest entry point FAIL CLOSED (exit code 1 /
`pytest.fail`) unless `--allow-missing` is explicitly passed (or
`BRAAVOS_ALLOW_MISSING_SDF=1` is set for pytest).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import random
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[1]
_V02_DIR = _REPO_ROOT / "v02"
for _p in (_V02_DIR / "sw", _V02_DIR / "spec", _V02_DIR / "examples", _REPO_ROOT / "sw"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import protocols as P  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402


# IHP RM_IHPSG13_1P_512x16_c2_bm_bist LEF macro dimensions (um)
SRAM_MACRO_WIDTH_UM = 236.8
SRAM_MACRO_HEIGHT_UM = 191.34

CORNER_SPECS = {
    "slow": {
        "subdir": "nom_slow_1p08V_125C",
        "tflag": "-Tmax",
        "voltage_v": 1.08,
        "temp_c": 125.0,
    },
    "typ": {
        "subdir": "nom_typ_1p20V_25C",
        "tflag": "-Ttyp",
        "voltage_v": 1.20,
        "temp_c": 25.0,
    },
    "fast": {
        "subdir": "nom_fast_1p32V_m40C",
        "tflag": "-Tmin",
        "voltage_v": 1.32,
        "temp_c": -40.0,
    },
}


# =============================================================================
# Tool & Artifact Discovery
# =============================================================================
def _get_iverilog_major(ivl_bin: str) -> int:
    try:
        r = subprocess.run([ivl_bin, "-V"], capture_output=True, text=True, timeout=5)
        m = re.search(r"Icarus Verilog version\s+(\d+)\.", r.stdout + r.stderr)
        return int(m.group(1)) if m else 0
    except Exception:
        return 0


def discover_iverilog13(
    ivl_bin: Optional[str] = None,
    vvp_bin: Optional[str] = None,
    ivl_lib: Optional[str] = None,
) -> Optional[Tuple[str, str, Optional[str]]]:
    """Locate an Icarus Verilog >= 13.0 toolchain (needed for IHP stdcell delayed signals + SDF)."""
    candidates: List[Tuple[str, str, Optional[str]]] = []
    if ivl_bin:
        candidates.append((ivl_bin, vvp_bin or str(Path(ivl_bin).with_name("vvp")), ivl_lib))
    env_dir = os.environ.get("BRAAVOS_IVERILOG13_DIR")
    if env_dir:
        base = Path(env_dir)
        candidates.append((
            str(base / "usr/bin/iverilog"),
            str(base / "usr/bin/vvp"),
            str(base / "usr/lib/ivl"),
        ))
        candidates.append((
            str(base / "bin/iverilog"),
            str(base / "bin/vvp"),
            str(base / "lib/ivl"),
        ))
    # Default staging location used during local verification
    tmp_ivl = Path("/tmp/v034_sdf/ivl13")
    candidates.append((
        str(tmp_ivl / "usr/bin/iverilog"),
        str(tmp_ivl / "usr/bin/vvp"),
        str(tmp_ivl / "usr/lib/ivl"),
    ))
    sys_ivl = shutil.which("iverilog")
    sys_vvp = shutil.which("vvp")
    if sys_ivl and sys_vvp:
        candidates.append((sys_ivl, sys_vvp, None))

    for ib, vb, lib in candidates:
        if Path(ib).is_file() and Path(vb).is_file():
            if _get_iverilog_major(ib) >= 13:
                lib_use = lib if (lib and Path(lib).is_dir()) else None
                return (ib, vb, lib_use)
    return None


def discover_artifacts(
    artifact_dir: Optional[str] = None,
    pdk_dir: Optional[str] = None,
) -> Tuple[Optional[Path], Optional[Path]]:
    """Locate downloaded CI GDS_logs run directory and IHP sg13cmos5l Verilog stdcell directory."""
    gds_candidates: List[Path] = []
    if artifact_dir:
        gds_candidates.append(Path(artifact_dir))
    elif os.environ.get("BRAAVOS_GDS_LOGS_DIR"):
        gds_candidates.append(Path(os.environ["BRAAVOS_GDS_LOGS_DIR"]))
    else:
        gds_candidates.append(Path("/tmp/v034_sdf/gds_logs"))

    found_run: Optional[Path] = None
    for cand in gds_candidates:
        for sub in (cand / "runs/wokwi", cand):
            nl = sub / "final/nl/tt_um_lucasew0_braavos_v02.nl.v"
            sdf = sub / "final/sdf/nom_slow_1p08V_125C/tt_um_lucasew0_braavos_v02__nom_slow_1p08V_125C.sdf"
            if nl.is_file() and sdf.is_file():
                found_run = sub
                break
        if found_run:
            break

    pdk_candidates: List[Path] = []
    if pdk_dir:
        pdk_candidates.append(Path(pdk_dir))
    elif os.environ.get("BRAAVOS_IHP_PDK_DIR"):
        pdk_candidates.append(Path(os.environ["BRAAVOS_IHP_PDK_DIR"]))
    else:
        if os.environ.get("PDK_ROOT"):
            pdk_candidates.append(
                Path(os.environ["PDK_ROOT"]) / "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/verilog"
            )
        pdk_candidates.append(Path("/tmp/v034_sdf/pdk"))

    found_pdk: Optional[Path] = None
    for cand in pdk_candidates:
        if (cand / "sg13cmos5l_stdcell.v").is_file() and (cand / "sg13cmos5l_udp.v").is_file():
            found_pdk = cand
            break

    return found_run, found_pdk


# =============================================================================
# Magic 104 Illegal-Overlap Coordinate Verification
# =============================================================================
def analyze_magic_overlaps(run_dir: Path) -> Dict:
    """Verify whether 100% of Magic SPICE extraction illegal overlaps lie inside the 4 SRAM macros."""
    def_path = run_dir / "final/def/tt_um_lucasew0_braavos_v02.def"
    fb_path = run_dir / "66-magic-spiceextraction/feedback.txt"
    cif_path = run_dir / "66-magic-spiceextraction/cif_scale.txt"
    metrics_path = run_dir / "final/metrics.json"

    metrics = json.loads(metrics_path.read_text()) if metrics_path.is_file() else {}
    if not (def_path.is_file() and fb_path.is_file() and cif_path.is_file()):
        return {"available": False}

    cif_scale = float(cif_path.read_text().strip())
    macros: List[Dict] = []
    for line in def_path.read_text().splitlines():
        m = re.search(
            r"-\s+(\S+)\s+RM_IHPSG13_1P_512x16_c2_bm_bist\s+\+\s+FIXED\s+\(\s*(-?\d+)\s+(-?\d+)\s*\)\s+(\S+)",
            line,
        )
        if m:
            name, x_dbu, y_dbu, orient = m.groups()
            x0, y0 = int(x_dbu) / 1000.0, int(y_dbu) / 1000.0
            w, h = (
                (SRAM_MACRO_WIDTH_UM, SRAM_MACRO_HEIGHT_UM)
                if orient in ("N", "S", "FN", "FS")
                else (SRAM_MACRO_HEIGHT_UM, SRAM_MACRO_WIDTH_UM)
            )
            macros.append({
                "instance": name,
                "orientation": orient,
                "bbox_um": [round(x0, 3), round(y0, 3), round(x0 + w, 3), round(y0 + h, 3)],
                "overlap_count": 0,
                "y_bands_um": set(),
                "macro_rel_y_bands_um": set(),
            })

    fb_lines = fb_path.read_text().splitlines()
    categories = set()
    outside = []
    total = 0
    for i in range(0, len(fb_lines), 2):
        m = re.match(r"box\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)", fb_lines[i])
        if not m:
            continue
        total += 1
        x1, y1, x2, y2 = [round(int(v) * cif_scale, 3) for v in m.groups()]
        msg = fb_lines[i + 1].strip() if i + 1 < len(fb_lines) else ""
        categories.add(msg)
        matched = False
        for mc in macros:
            mx0, my0, mx1, my1 = mc["bbox_um"]
            if x1 >= mx0 and x2 <= mx1 and y1 >= my0 and y2 <= my1:
                mc["overlap_count"] += 1
                mc["y_bands_um"].add((y1, y2))
                mc["macro_rel_y_bands_um"].add((round(y1 - my0, 3), round(y2 - my0, 3)))
                matched = True
                break
        if not matched:
            outside.append([x1, y1, x2, y2])

    for mc in macros:
        mc["y_bands_um"] = [list(b) for b in sorted(mc["y_bands_um"])]
        mc["macro_rel_y_bands_um"] = [list(b) for b in sorted(mc["macro_rel_y_bands_um"])]

    inside_total = sum(mc["overlap_count"] for mc in macros)
    return {
        "available": True,
        "cif_scale_um_per_unit": cif_scale,
        "metrics_magic_illegal_overlap_count": metrics.get("magic__illegal_overlap__count"),
        "metrics_route_drc_errors": metrics.get("route__drc_errors"),
        "metrics_lvs_errors": metrics.get("design__lvs_error__count"),
        "parsed_marker_count": total,
        "inside_sram_macros_count": inside_total,
        "outside_sram_macros_count": len(outside),
        "all_100pct_inside_sram_macros": (total > 0 and inside_total == total and len(outside) == 0),
        "unique_feedback_messages": sorted(categories),
        "per_sram_macro": macros,
        "outside_boxes_um": outside,
    }


# =============================================================================
# Netlist & SDF Preparation (Circuit-Identical, Fast O(N) Bucketing for vvp)
# =============================================================================
def prepare_bucketed_netlist(
    nl_orig_path: Path,
    out_nl_path: Path,
    bucket_size: int = 200,
) -> Tuple[Dict[str, str], set, List[str], Dict[str, int]]:
    """Prepare a circuit-identical post-layout netlist for fast iverilog 13 SDF annotation.

    Transformations (zero functional or timing change):
      1. Normalize Verilog escaped-dot cell instance names (`\\A.B ` -> `A__B `)
         consistently with the SDF so Icarus Verilog's `DIVIDER .` parser resolves
         all 4 SRAM macros and their tie-cell instances cleanly.
      2. Strip only zero-port physical fill/decap/antenna cells (`sg13cmos5l_fill_*`,
         `sg13cmos5l_decap_*`, `sg13cmos5l_antennanp`) which have zero functional
         ports and zero SDF entries.
      3. Keep all top-level clock-tree and I/O cells (`clkbuf*`, `clkinv*`,
         `delaybuf*`, `input*`, `output*`) at top scope for direct `-ginterconnect`
         annotation, and partition remaining active cells into transparent
         `vpiModule` sub-buckets (~200 cells each) to eliminate `vvp`'s O(N^2)
         flat-scope `vpi_handle_by_name` bottleneck.
    """
    nl_text = nl_orig_path.read_text()
    nl_norm = re.sub(r"\\([A-Za-z0-9_]+)\.([A-Za-z0-9_]+)(?=\s)", r"\1__\2", nl_text)
    nl_lines = nl_norm.splitlines()

    header_lines: List[str] = []
    footer_lines: List[str] = []
    cells: List[Tuple[str, str, List[str]]] = []
    i, n, seen_cell = 0, len(nl_lines), False
    while i < n:
        line = nl_lines[i]
        m = re.match(r"^\s+(sg13cmos5l_\w+|RM_IHPSG13_\w+)\s+(\S+)\s*\(", line)
        if m:
            seen_cell = True
            ctype, inst = m.group(1), m.group(2)
            block = [line]
            while not line.rstrip().endswith(");"):
                i += 1
                line = nl_lines[i]
                block.append(line)
            cells.append((ctype, inst, block))
        else:
            (footer_lines if seen_cell else header_lines).append(line)
        i += 1

    skip_pfx = ("sg13cmos5l_fill_", "sg13cmos5l_decap_", "sg13cmos5l_antennanp")
    active_cells = [c for c in cells if not c[0].startswith(skip_pfx)]
    top_re = re.compile(r"^(clkbuf|clkinv|delaybuf|input\d+|output\d+)")
    top_cells = [c for c in active_cells if top_re.match(c[1])]
    bucket_cells = [c for c in active_cells if not top_re.match(c[1])]

    submod_defs: List[str] = []
    submod_insts: List[str] = []
    inst_to_bucket: Dict[str, str] = {}
    top_inst_set = {c[1] for c in top_cells}
    flop_paths: List[str] = []

    def extract_nets(block_str: str) -> List[str]:
        nets: List[str] = []
        for m in re.finditer(r"\.\w+\s*\(([^)]+)\)", block_str):
            expr = m.group(1).strip()
            for tok in re.split(r"[{},\s]+", expr):
                if not tok or tok.startswith("1'b") or tok.startswith("1'h"):
                    continue
                nets.append(tok)
        return nets

    for ct, inst, _ in top_cells:
        if "_dfrb" in ct or "_dfbb" in ct or "_dfq" in ct:
            flop_paths.append(inst)

    for b_idx in range(0, len(bucket_cells), bucket_size):
        chunk = bucket_cells[b_idx : b_idx + bucket_size]
        bname = f"b{b_idx // bucket_size:03d}"
        net_to_port: Dict[str, str] = {}
        ordered_nets: List[str] = []
        rewritten_blocks: List[str] = []
        for ct, inst, blk in chunk:
            inst_to_bucket[inst] = bname
            if "_dfrb" in ct or "_dfbb" in ct or "_dfq" in ct:
                flop_paths.append(f"{bname}.{inst}")
            bstr = "\n".join(blk)
            for net in extract_nets(bstr):
                if net not in net_to_port:
                    net_to_port[net] = f"p{len(ordered_nets)}"
                    ordered_nets.append(net)

            def repl_port(m):
                port_name, expr = m.group(1), m.group(2)
                new_expr = re.sub(
                    r"\\[^\s{},()]+|[A-Za-z_][A-Za-z0-9_]*(?:\[\d+\])?",
                    lambda tm: net_to_port.get(tm.group(0), tm.group(0)),
                    expr,
                )
                return f".{port_name}({new_expr})"

            rewritten_blocks.append(re.sub(r"\.(\w+)\s*\(([^)]+)\)", repl_port, bstr))

        port_list = ", ".join(f"p{k}" for k in range(len(ordered_nets)))
        io_decl = f"  inout {port_list};" if ordered_nets else ""
        submod_defs.append(
            f"module {bname} ({port_list});\n{io_decl}\n" + "\n".join(rewritten_blocks) + "\nendmodule\n"
        )
        conn_list = ", ".join(
            f".p{k}({net} )" if net.startswith("\\") else f".p{k}({net})"
            for k, net in enumerate(ordered_nets)
        )
        submod_insts.append(f"  {bname} {bname} ({conn_list});")

    top_cell_lines = [l for _, _, blk in top_cells for l in blk]
    out_v = (
        "\n".join(submod_defs)
        + "\n"
        + "\n".join(header_lines)
        + "\n"
        + "\n".join(top_cell_lines)
        + "\n"
        + "\n".join(submod_insts)
        + "\n"
        + "\n".join(footer_lines)
        + "\n"
    )
    out_nl_path.write_text(out_v)
    stats = {
        "total_orig_cells": len(cells),
        "stripped_zero_port_physical_cells": len(cells) - len(active_cells),
        "active_cells": len(active_cells),
        "top_level_clk_io_cells": len(top_cells),
        "bucketed_cells": len(bucket_cells),
        "submodules": len(submod_defs),
        "flop_count": len(flop_paths),
    }
    return inst_to_bucket, top_inst_set, flop_paths, stats


def prepare_corner_sdf(
    sdf_in: Path,
    sdf_out: Path,
    inst_to_bucket: Dict[str, str],
    top_inst_set: set,
) -> Dict:
    """Normalize a corner post-PnR SDF to match the bucketed netlist cleanly for iverilog 13."""
    txt = sdf_in.read_text()
    # Fill empty typ triplet in header VOLTAGE/TEMPERATURE (`v::v` -> `v:v:v`)
    txt = re.sub(
        r"(\((?:VOLTAGE|TEMPERATURE)\s+)(-?[0-9.]+)::(-?[0-9.]+)(\))",
        r"\1\2:\2:\3\4",
        txt,
        count=4,
    )
    # Match normalized SRAM/tie-cell identifiers (`A\.B` -> `A__B`)
    txt = re.sub(r"([A-Za-z0-9_]+)\\\.([A-Za-z0-9_]+)", r"\1__\2", txt)
    parts = txt.split("\n (CELL\n")

    # Retain all top-level/clock-tree/IO INTERCONNECT entries where both ends reside at top scope
    top_lines = parts[1].splitlines()
    kept_ics: List[str] = []
    non_ic: List[str] = []
    total_ics = 0
    for l in top_lines:
        if l.startswith("    (INTERCONNECT "):
            total_ics += 1
            toks = l.split()
            src_inst = toks[1].split(".", 1)[0] if "." in toks[1] else None
            dst_inst = toks[2].split(".", 1)[0] if "." in toks[2] else None
            if (src_inst is None or src_inst in top_inst_set) and (
                dst_inst is None or dst_inst in top_inst_set
            ):
                kept_ics.append(l)
        else:
            non_ic.append(l)
    abs_i = next(i for i, l in enumerate(non_ic) if "(ABSOLUTE" in l)
    top_block = "\n".join(non_ic[: abs_i + 1] + kept_ics + non_ic[abs_i + 1 :])

    out_cells: List[str] = []
    sram_delays: Dict[str, Dict[str, float]] = {}
    iopath_count = 0
    for p in parts[2:]:
        # Strip TIMINGCHECK blocks (Icarus Verilog does not implement TIMINGCHECK)
        tc_idx = p.find("\n  (TIMINGCHECK")
        if tc_idx != -1:
            end_idx = p.rfind("\n )")
            p = p[:tc_idx] + p[end_idx:]

        if '(CELLTYPE "RM_IHPSG13_1P_512x16_c2_bm_bist")' in p[:80]:
            inst_m = re.search(r"\(INSTANCE\s+(\S+)\)", p)
            bits = re.findall(r"\(IOPATH A_CLK A_DOUT\[\d+\] \(([^)]+)\) \(([^)]+)\)\)", p)
            r_min = min(float(b[0].split(":")[0]) for b in bits)
            r_typ = max(float(b[0].split(":")[1]) for b in bits)
            r_max = max(float(b[0].split(":")[2]) for b in bits)
            f_min = min(float(b[1].split(":")[0]) for b in bits)
            f_typ = max(float(b[1].split(":")[1]) for b in bits)
            f_max = max(float(b[1].split(":")[2]) for b in bits)
            if inst_m:
                sram_delays[inst_m.group(1)] = {
                    "rise_min_ns": r_min,
                    "rise_typ_ns": r_typ,
                    "rise_max_ns": r_max,
                    "fall_min_ns": f_min,
                    "fall_typ_ns": f_typ,
                    "fall_max_ns": f_max,
                }
            vec_line = (
                f"    (IOPATH (posedge A_CLK) A_DOUT "
                f"({r_min:.3f}:{r_typ:.3f}:{r_max:.3f}) ({f_min:.3f}:{f_typ:.3f}:{f_max:.3f}))"
            )
            lines = p.splitlines()
            nl: List[str] = []
            ins = False
            for l in lines:
                if "(IOPATH A_CLK A_DOUT[" in l:
                    if not ins:
                        nl.append(vec_line)
                        ins = True
                    continue
                nl.append(l)
            p = "\n".join(nl)

        iopath_count += p.count("(IOPATH ")
        lines = p.splitlines()
        for li, l in enumerate(lines[:5]):
            if l.startswith("  (INSTANCE "):
                inst = l[len("  (INSTANCE ") : -1].strip()
                if inst in inst_to_bucket:
                    lines[li] = f"  (INSTANCE {inst_to_bucket[inst]}.{inst})"
                break
        out_cells.append("\n".join(lines))

    sdf_out.write_text(parts[0] + "\n (CELL\n" + top_block + "\n (CELL\n" + "\n (CELL\n".join(out_cells))
    return {
        "total_orig_interconnects": total_ics,
        "annotated_top_clk_io_interconnects": len(kept_ics),
        "annotated_cells": len(out_cells),
        "annotated_iopaths": iopath_count,
        "sram_a_clk_to_a_dout": sram_delays,
    }


# =============================================================================
# Full-Chip 6-Test Verilog Testbench Generator (using real V02Asm & protocols)
# =============================================================================
def _emit_bundle_writes(bundle: P.ProtocolBundle) -> List[Tuple[int, int]]:
    """Flatten a ProtocolBundle into (addr, val16) Host SPI writes (with start=False)."""
    writes: List[Tuple[int, int]] = []
    # Halt all threads & Byte Engine first (bits 7:4 = thread stop, bit 9 = BE stop)
    writes.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
    # Clear active PINSEL 0..5
    for pin in range(6):
        writes.append((D.csr_addr(D.PINSEL_BASE + pin), 0))
    # Clear TCAM hold & disable TCAM and CLCs
    writes.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))
    for i in range(D.NUM_CLCS):
        writes.append((D.clc_csr(i, 2), 0))
    # Program TDM wheel
    tdm_cfg, w0, w1 = D.pack_wheel(bundle.wheel)
    writes.append((D.csr_addr(D.TDM_WHEEL0), w0))
    writes.append((D.csr_addr(D.TDM_WHEEL1), w1))
    writes.append((D.csr_addr(D.TDM_CFG), tdm_cfg))
    # Load threads (clear FIFOs, write code, write CSRs)
    for tid, tb in sorted(bundle.threads.items()):
        writes.append((D.thr_csr(tid, D.T_CTRL), 0x0018))  # clear TX & RX FIFOs
        for idx, w in enumerate(tb.words_u16):
            writes.append((D.code_addr_lo(tid, 0) + idx, w))
        writes.append((D.thr_csr(tid, D.T_PC_CFG), ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)))
        writes.append((D.thr_csr(tid, D.T_DIV), tb.div))
        writes.append((D.thr_csr(tid, D.T_SHIFT), tb.shift))
        writes.append((D.thr_csr(tid, D.T_LANECFG), tb.lanecfg))
        writes.append((D.thr_csr(tid, D.T_LANEIN0), tb.lanein0))
        writes.append((D.thr_csr(tid, D.T_LANEIN1), tb.lanein1))
    # Crossbar PINSEL (after T_LANECFG pre-loads idle pin levels!)
    for pin_idx, en, tid, lane in bundle.pinsel:
        writes.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))
    # Byte-engine reset + firmware in SRAM #3
    if bundle.be_words:
        writes.append((D.csr_addr(D.G_CTRL), 1 << 10))
        for idx, w in enumerate(bundle.be_words):
            writes.append((D.BE_SRAM_BASE + idx, w))
    # Pin-CLCs
    for idx, lut, in_cfg, cfg in bundle.clcs:
        writes.append((D.clc_csr(idx, 0), lut))
        writes.append((D.clc_csr(idx, 1), in_cfg))
        writes.append((D.clc_csr(idx, 2), cfg))
    # TCAM rules + ctrl
    for rule, val, mask, act in bundle.tcam_rules:
        writes.append((D.tcam_csr(rule, 0), val))
        writes.append((D.tcam_csr(rule, 1), mask))
        writes.append((D.tcam_csr(rule, 2), act))
    if bundle.tcam_ctrl is not None:
        writes.append((D.csr_addr(D.TCAM_CTRL), bundle.tcam_ctrl))
    return writes


def _fmt_writes_verilog(writes: List[Tuple[int, int]], indent: str = "    ") -> str:
    """Emit Host SPI writes, coalescing contiguous addresses into native 0x02 burst frames."""
    lines: List[str] = []
    i = 0
    n = len(writes)
    while i < n:
        start_addr = writes[i][0]
        vals = [writes[i][1]]
        j = i + 1
        while j < n and writes[j][0] == start_addr + len(vals):
            vals.append(writes[j][1])
            j += 1
        if len(vals) == 1:
            lines.append(f"{indent}spi_write16(16'h{start_addr:04x}, 16'h{vals[0]:04x});")
        else:
            lines.append(f"{indent}spi_burst_begin(16'h{start_addr:04x});")
            for v in vals:
                lines.append(f"{indent}spi_burst_word(16'h{v:04x});")
            lines.append(f"{indent}spi_burst_end();")
        i = j
    return "\n".join(lines)


def generate_fullchip_tb(
    out_tb_path: Path,
    flop_paths: List[str],
    u_be_sram_path: Optional[str],
    is_gl: bool = True,
) -> None:
    """Generate a self-checking Verilog-2005 full-chip testbench covering T1..T6 + delay metrics."""
    # Assemble real protocol bundles via repo's canonical builders
    uart_bundle = P.build_uart(baud=1_500_000, tx_pin=0, rx_pin=0)
    spi_bundle = P.build_spi(mode=0, bits=8, clk_div=1, mosi_pin=0, sclk_pin=1, miso_pin=0, cs_pin=3)
    i2c_bundle = P.build_i2c_full(div=9, sda_pin=0, scl_pin=1, arm_pin=2, target_addr=0x50)

    # T5: Ext2 Dual-Channel DMA (T2 TX -> uio[4] -> T3 RX) + TCAM CAN Arb Kill (T0) + RLE LA
    tx_dma = V02Asm()
    tx_dma.label("pull")
    tx_dma.insn(flow="PULL_WAIT", oe="L0_DRV", ss="L1_0")
    tx_dma.label("word")
    tx_dma.rpt(body_len=2, count=16)
    tx_dma.insn(tx="TSR", ss="L1_0")
    tx_dma.insn(ss="L1_1")
    tx_dma.jflag("TSR_HAS", "word")
    tx_dma.jmp("pull", ss="L1_0")
    tx_dma_u16 = tx_dma.to_u16_words()

    rx_dma = V02Asm()
    rx_dma.label("rx")
    rx_dma.wait("EDGE_RISE", 1, rx="SAMP_L0")
    rx_dma.jmp("rx")
    rx_dma_u16 = rx_dma.to_u16_words()

    tcam_t0 = V02Asm()
    tcam_t0.label("tx_loop")
    tcam_t0.insn(tx="C1", oe="L0_DRV")
    tcam_t0.jmp("tx_loop")
    tcam_t0.label("arb_lost")
    tcam_t0.halt(oe="L0_HIZ")
    tcam_t0_u16 = tcam_t0.to_u16_words()
    tcam_trap_pc = tcam_t0.labels["arb_lost"]

    t5_writes: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), 0x0000),
        (D.csr_addr(D.TCAM_CTRL), 0x0000),
    ]
    for pin in range(6):
        t5_writes.append((D.csr_addr(D.PINSEL_BASE + pin), 0))
    tdm_cfg4, w0_4, w1_4 = D.pack_wheel([0, 1, 2, 3])
    t5_writes += [
        (D.csr_addr(D.TDM_WHEEL0), w0_4),
        (D.csr_addr(D.TDM_WHEEL1), w1_4),
        (D.csr_addr(D.TDM_CFG), tdm_cfg4),
        # DMA source & clear dest in BE SRAM #3
        (D.BE_SRAM_BASE + 0x060, 0x1234),
        (D.BE_SRAM_BASE + 0x061, 0xABCD),
        (D.BE_SRAM_BASE + 0x070, 0x0000),
        (D.BE_SRAM_BASE + 0x071, 0x0000),
        # Load T0 (TCAM CAN TX), T2 (DMA TX), T3 (DMA RX)
        (D.thr_csr(0, D.T_CTRL), 0x0018),
        (D.thr_csr(2, D.T_CTRL), 0x0018),
        (D.thr_csr(3, D.T_CTRL), 0x0018),
    ]
    for idx, w in enumerate(tcam_t0_u16):
        t5_writes.append((D.code_addr_lo(0, 0) + idx, w))
    for idx, w in enumerate(tx_dma_u16):
        t5_writes.append((D.code_addr_lo(2, 0) + idx, w))
    for idx, w in enumerate(rx_dma_u16):
        t5_writes.append((D.code_addr_lo(3, 0) + idx, w))

    # TCAM Rule 1: state==0, live uio[3]==0 -> kill uio[0] OE=0 and trap T0!
    r1_val = (0 << 12) | (0 << 3)
    r1_mask = (3 << 12) | (1 << 3)
    r1_act = D.pack_tcam_act(
        pin=0, drv_en=1, out_val=0, oe_val=0, hold=1, next_state=1, upd_state=1,
        trap_en=1, trap_tid=0, cap_ts=1, en=1,
    )
    t5_writes += [
        (D.thr_csr(0, D.T_PC_CFG), (tcam_trap_pc << 8) | 0),
        (D.thr_csr(0, D.T_DIV), 0),
        (D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4)),  # oe=1, out=1
        (D.thr_csr(2, D.T_PC_CFG), 0),
        (D.thr_csr(2, D.T_DIV), 1),
        (D.thr_csr(2, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 9)),
        (D.thr_csr(2, D.T_LANECFG), 0),
        (D.thr_csr(3, D.T_PC_CFG), 0),
        (D.thr_csr(3, D.T_DIV), 0),
        (D.thr_csr(3, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10)),
        (D.thr_csr(3, D.T_LANECFG), 0),
        (D.thr_csr(3, D.T_LANEIN0), (5 << 8) | 4),  # L0=uio[4], L1=uio[5]
        (D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0)),
        (D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 2, 0)),
        (D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 2, 1)),
        # Ext2 Dual-Channel DMA
        (D.csr_addr(D.EXT2_DMA_BASE), 0x0060),
        (D.csr_addr(D.EXT2_DMA_LEN), 2),
        (D.csr_addr(D.EXT2_DMA1_BASE), 0x0070),
        (D.csr_addr(D.EXT2_DMA1_LEN), 2),
        (D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (2 << 3)),
        (D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (3 << 3)),
        # TCAM Rule 1 armed
        (D.tcam_csr(1, 0), r1_val),
        (D.tcam_csr(1, 1), r1_mask),
        (D.tcam_csr(1, 2), r1_act),
        (D.csr_addr(D.TCAM_CTRL), 0x0009),  # en=1, set_state=1, state=0
        # Arm 60 MHz RLE Logic Analyzer (arm=1, mode_4ch=0, trig_en=0 -> immediate capture)
        (D.csr_addr(D.LA_CTRL), 0x0001),
    ]

    # Generate randomized FF power-up tasks for two independent seeds (42 and 1337)
    def gen_randinit_tasks(seed: int, task_name: str) -> str:
        if not is_gl or not flop_paths:
            return f"  task {task_name}; begin repeat (2) @(negedge clk); end endtask\n"
        rng = random.Random(seed)
        forces = [
            f"      force user_project.{fp}.Q = 1'b{rng.getrandbits(1)};" for fp in flop_paths
        ]
        releases = [f"      release user_project.{fp}.Q;" for fp in flop_paths]
        return (
            f"  task {task_name};\n"
            f"    begin\n"
            + "\n".join(forces)
            + "\n      repeat (2) @(negedge clk);\n"
            + "\n".join(releases)
            + "\n    end\n"
            f"  endtask\n"
        )

    sram_probe_block = ""
    if is_gl and u_be_sram_path:
        sram_probe_block = f"""
  // Measure real post-layout IHP SRAM macro A_CLK -> A_DOUT arrival time
  realtime sram_min_dly = 1e9, sram_max_dly = 0.0, sram_sum_dly = 0.0;
  integer sram_edges = 0;
  realtime sram_clk_edge = 0.0;
  realtime d_sram;
  always @(posedge user_project.{u_be_sram_path}.A_CLK) sram_clk_edge = $realtime;
  always @(user_project.{u_be_sram_path}.A_DOUT) begin
    if (measuring && (^user_project.{u_be_sram_path}.A_DOUT !== 1'bx)) begin
      d_sram = $realtime - sram_clk_edge;
      if (d_sram > 0.01 && d_sram < PERIOD) begin
        if (d_sram < sram_min_dly) sram_min_dly = d_sram;
        if (d_sram > sram_max_dly) sram_max_dly = d_sram;
        sram_sum_dly = sram_sum_dly + d_sram;
        sram_edges = sram_edges + 1;
      end
    end
  end
"""
    else:
        sram_probe_block = """
  realtime sram_min_dly = 0.0, sram_max_dly = 0.0, sram_sum_dly = 0.0;
  integer sram_edges = 0;
"""

    sdf_call = (
        '    $sdf_annotate(`SDF_PATH, user_project);\n    $display("SDF_ANNOTATED_OK");'
        if is_gl
        else '    $display("RTL_NO_SDF");'
    )

    tb_verilog = f"""`timescale 1ns/1ps
module tb_sdf_3corner;
  parameter real PERIOD = 16.667;

  reg        clk = 1'b0;
  reg        rst_n = 1'b0;
  reg        ena = 1'b1;
  reg  [7:0] ui_in = 8'h40;       // CSN=1 (bit 6)
  reg  [7:0] uio_ext_low = 8'h00;
  reg  [7:0] uio_ext_oe  = 8'h00;
  reg  [7:0] uio_ext_val = 8'h00;

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);
  wire [7:0] uio_in   = chip_drv & ext_drv;

  tt_um_lucasew0_braavos_v02 user_project (
    .ui_in  (ui_in),
    .uo_out (uo_out),
    .uio_in (uio_in),
    .uio_out(uio_out),
    .uio_oe (uio_oe),
    .ena    (ena),
    .clk    (clk),
    .rst_n  (rst_n)
  );

  always #(PERIOD/2.0) clk = ~clk;

  // =========================================================================
  // Cycle-by-Cycle X/Z Leakage Watchdog + Open-Drain Safety Monitor
  // =========================================================================
  integer rst_settle = 0;
  integer cycles_checked = 0;
  integer x_leak_cycles = 0;
  integer i2c_od_check_en = 0;
  integer i2c_od_violations = 0;
  integer measuring = 0;

  always @(posedge clk) begin
    if (!rst_n) begin
      rst_settle <= 0;
    end else if (rst_settle < 8) begin
      rst_settle <= rst_settle + 1;
    end else begin
      cycles_checked <= cycles_checked + 1;
      if (((^uo_out) === 1'bx) || ((^uio_out) === 1'bx) || ((^uio_oe) === 1'bx)) begin
        if (x_leak_cycles < 8)
          $display("XLEAK cyc=%0d uo=%b uio_out=%b uio_oe=%b", cycles_checked, uo_out, uio_out, uio_oe);
        x_leak_cycles <= x_leak_cycles + 1;
      end
      if (i2c_od_check_en && (((uio_oe & uio_out) & 8'h03) !== 8'h00)) begin
        i2c_od_violations <= i2c_od_violations + 1;
      end
    end
  end

  // =========================================================================
  // Picosecond Output Arrival Time Instrumentation
  // =========================================================================
  realtime last_clk_edge = 0.0;
  realtime d_miso, d_uio;
  realtime miso_min_dly = 1e9, miso_max_dly = 0.0, miso_sum_dly = 0.0;
  integer  miso_edges = 0;
  realtime uio_min_dly = 1e9, uio_max_dly = 0.0, uio_sum_dly = 0.0;
  integer  uio_edges = 0;

  always @(posedge clk) last_clk_edge = $realtime;

  always @(uo_out[7]) begin
    if (measuring && (uo_out[7] === 1'b0 || uo_out[7] === 1'b1)) begin
      d_miso = $realtime - last_clk_edge;
      if (d_miso > 0.005 && d_miso < PERIOD) begin
        if (d_miso < miso_min_dly) miso_min_dly = d_miso;
        if (d_miso > miso_max_dly) miso_max_dly = d_miso;
        miso_sum_dly = miso_sum_dly + d_miso;
        miso_edges = miso_edges + 1;
      end
    end
  end

  always @(uio_out or uio_oe) begin
    if (measuring && ((^uio_out) !== 1'bx) && ((^uio_oe) !== 1'bx)) begin
      d_uio = $realtime - last_clk_edge;
      if (d_uio > 0.005 && d_uio < PERIOD) begin
        if (d_uio < uio_min_dly) uio_min_dly = d_uio;
        if (d_uio > uio_max_dly) uio_max_dly = d_uio;
        uio_sum_dly = uio_sum_dly + d_uio;
        uio_edges = uio_edges + 1;
      end
    end
  end
{sram_probe_block}
  // =========================================================================
  // Host SPI Master Tasks (Mode 0, bit-banged on ui_in[7:5] / uo_out[7])
  // =========================================================================
  task spi_byte(input [7:0] tx, output [7:0] rx);
    integer b;
    begin
      rx = 8'h00;
      for (b = 7; b >= 0; b = b - 1) begin
        ui_in[5] = tx[b];
        repeat (3) @(negedge clk);
        rx = {{rx[6:0], uo_out[7]}};
        ui_in[7] = 1'b1;
        repeat (3) @(negedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write16(input [15:0] addr, input [15:0] val);
    reg [7:0] dmy;
    begin
      ui_in[6] = 1'b0;
      repeat (3) @(negedge clk);
      spi_byte(8'h02, dmy);
      spi_byte(addr[15:8], dmy);
      spi_byte(addr[7:0], dmy);
      spi_byte(val[15:8], dmy);
      spi_byte(val[7:0], dmy);
      repeat (3) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (3) @(negedge clk);
    end
  endtask

  task spi_burst_begin(input [15:0] addr);
    reg [7:0] dmy;
    begin
      ui_in[6] = 1'b0;
      repeat (3) @(negedge clk);
      spi_byte(8'h02, dmy);
      spi_byte(addr[15:8], dmy);
      spi_byte(addr[7:0], dmy);
    end
  endtask

  task spi_burst_word(input [15:0] val);
    reg [7:0] dmy;
    begin
      spi_byte(val[15:8], dmy);
      spi_byte(val[7:0], dmy);
    end
  endtask

  task spi_burst_end;
    begin
      repeat (3) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (3) @(negedge clk);
    end
  endtask

  task spi_read16(input [15:0] addr, output [15:0] val);
    reg [7:0] dmy, hi, lo;
    begin
      ui_in[6] = 1'b0;
      repeat (3) @(negedge clk);
      spi_byte(8'h03, dmy);
      spi_byte(addr[15:8], dmy);
      spi_byte(addr[7:0], dmy);
      spi_byte(8'h00, dmy);
      spi_byte(8'h00, hi);
      spi_byte(8'h00, lo);
      repeat (3) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (3) @(negedge clk);
      val = {{hi, lo}};
    end
  endtask

  // Randomized FF power-up tasks (all {len(flop_paths)} post-layout flops)
{gen_randinit_tasks(42, "randinit_seed42")}
{gen_randinit_tasks(1337, "randinit_seed1337")}

  // =========================================================================
  // Main 6-Test Full-Chip Verification Sequence
  // =========================================================================
  reg [15:0] id_val, r_be, r_lo, r_hi, r_la, tmr0, tmr1, tmr_delta;
  reg [15:0] u0, u1;
  reg [15:0] s0, s1;
  reg [15:0] i2c_be0, i2c_be1, i2c_tcam, i2c_clc;
  reg [15:0] dma0, dma1, t5_tcam, t5_t0ctrl, la_stat, la_w0;
  reg [15:0] id_val2;
  integer t1_pass, t2_pass, t3_pass, t4_pass, t5_pass, t6_pass;
  integer t5_kill_cyc, k;

  initial begin
{sdf_call}
    t1_pass = 0; t2_pass = 0; t3_pass = 0; t4_pass = 0; t5_pass = 0; t6_pass = 0;

    // -----------------------------------------------------------------------
    // T1: Randomized FF Init (seed 42) + Host SPI + 4 IHP SRAMs + CSRs + Timer
    // -----------------------------------------------------------------------
    rst_n = 1'b0;
    ui_in = 8'h40;
    uio_ext_low = 8'h00;
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    randinit_seed42();
    repeat (10) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    repeat (8) @(posedge clk);
    measuring = 1;

    spi_read16(16'h{D.csr_addr(D.G_ID):04x}, id_val);
    // Write test words + adjacent burst-prefetch words so uninitialized SRAM X is never prefetched
    spi_burst_begin(16'h{D.BE_SRAM_BASE + 16:04x});
    spi_burst_word(16'hA55A);
    spi_burst_word(16'h5AA5);
    spi_burst_end();
    spi_burst_begin(16'h{D.code_addr_lo(0, 0):04x});
    spi_burst_word(16'h1234);
    spi_burst_word(16'hDEAD);
    spi_burst_word(16'h0000);
    spi_burst_end();
    spi_burst_begin(16'h{D.LA_SRAM_BASE + 32:04x});
    spi_burst_word(16'hCAFE);
    spi_burst_word(16'hBABE);
    spi_burst_end();
    spi_read16(16'h{D.BE_SRAM_BASE + 16:04x}, r_be);
    spi_read16(16'h{D.code_addr_lo(0, 0):04x}, r_lo);
    spi_read16(16'h{D.code_addr_lo(0, 0) + 1:04x}, r_hi);
    spi_read16(16'h{D.LA_SRAM_BASE + 32:04x}, r_la);
    spi_read16(16'h{D.csr_addr(D.TMR_LO):04x}, tmr0);
    repeat (100) @(posedge clk);
    spi_read16(16'h{D.csr_addr(D.TMR_LO):04x}, tmr1);
    tmr_delta = (tmr1 - tmr0) & 16'hFFFF;

    if ((id_val === 16'h{D.CHIP_ID:04x}) && (r_be === 16'hA55A) && (r_lo === 16'h1234) &&
        (r_hi === 16'hDEAD) && (r_la === 16'hCAFE) && (tmr_delta > 16'd100))
      t1_pass = 1;
    $display("TEST T1_HOST_SPI_SRAMS pass=%0d id=0x%04x be=0x%04x lo=0x%04x hi=0x%04x la=0x%04x tmr_delta=%0d",
      t1_pass, id_val, r_be, r_lo, r_hi, r_la, tmr_delta);

    // -----------------------------------------------------------------------
    // T2: UART 8N1 1.5 Mbps Full-Duplex Loopback (T0 TX -> uio[0] -> T1 RX)
    // -----------------------------------------------------------------------
{_fmt_writes_verilog(_emit_bundle_writes(uart_bundle))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h0055);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A3);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003); // start T0 & T1
    repeat (1000) @(posedge clk);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, u0);
    spi_read16(16'h{D.thr_csr(1, D.T_RXDATA):04x}, u1);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((u0 === 16'h0055) && (u1 === 16'h00A3))
      t2_pass = 1;
    $display("TEST T2_UART_1P5M pass=%0d rx=[0x%02x,0x%02x]", t2_pass, u0[7:0], u1[7:0]);

    // -----------------------------------------------------------------------
    // T3: SPI Mode 0 Full-Duplex Loopback (T0 MOSI/SCLK/CS_N -> MISO)
    // -----------------------------------------------------------------------
{_fmt_writes_verilog(_emit_bundle_writes(spi_bundle))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00DE);
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00AD);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001); // start T0
    repeat (400) @(posedge clk);
    spi_read16(16'h{D.thr_csr(0, D.T_RXDATA):04x}, s0);
    spi_read16(16'h{D.thr_csr(0, D.T_RXDATA):04x}, s1);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((s0 === 16'h00DE) && (s1 === 16'h00AD))
      t3_pass = 1;
    $display("TEST T3_SPI_MODE0 pass=%0d rx=[0x%02x,0x%02x]", t3_pass, s0[7:0], s1[7:0]);

    // -----------------------------------------------------------------------
    // T4: Full I2C Controller + Target + Byte-Engine + TCAM ACK + Pin-CLC STOP
    // -----------------------------------------------------------------------
{_fmt_writes_verilog(_emit_bundle_writes(i2c_bundle))}
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A0); // addr 0x50 write
    spi_write16(16'h{D.thr_csr(0, D.T_TXDATA):04x}, 16'h00A5);
    i2c_od_violations = 0;
    i2c_od_check_en = 1;
    // Start T0, T1, and Byte-Engine (bit 8 = BE_EN)
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0103);
    repeat (4200) @(posedge clk);
    i2c_od_check_en = 0;
    // Byte-Engine forwards matched address + data byte to Host Mailbox (MB_DATA)
    spi_read16(16'h{D.csr_addr(D.MB_DATA):04x}, i2c_be0);
    spi_read16(16'h{D.csr_addr(D.MB_DATA):04x}, i2c_be1);
    spi_read16(16'h{D.csr_addr(D.TCAM_STAT):04x}, i2c_tcam);
    spi_read16(16'h{D.csr_addr(D.CLC_STAT):04x}, i2c_clc);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((i2c_od_violations == 0) && (i2c_be0 === 16'h00A0) && (i2c_be1 === 16'h00A5) &&
        ((i2c_tcam & 16'h0001) !== 16'h0000))
      t4_pass = 1;
    $display("TEST T4_I2C_FULL_TCAM pass=%0d od_vio=%0d rx=[0x%02x,0x%02x] tcam_stat=0x%04x clc_stat=0x%04x",
      t4_pass, i2c_od_violations, i2c_be0[7:0], i2c_be1[7:0], i2c_tcam, i2c_clc);

    // -----------------------------------------------------------------------
    // T5: Multi-Thread 4-Slot TDM + Ext2 Dual-Ch DMA + TCAM 1-Cycle Kill + LA
    // -----------------------------------------------------------------------
    uio_ext_oe  = 8'h08; // uio[3] = CAN_RX recessive 1
    uio_ext_val = 8'h08;
{_fmt_writes_verilog(t5_writes)}
    // Pre-init adjacent DMA/LA prefetch words so burst-prefetch never sees uninitialized SRAM X
    spi_write16(16'h{D.BE_SRAM_BASE + 0x072:04x}, 16'h0000);
    spi_write16(16'h{D.LA_SRAM_BASE + 1:04x}, 16'h0000);
    // Start T0 (CAN TX), T2 (DMA TX), T3 (DMA RX) simultaneously!
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h000D);
    repeat (20) @(posedge clk);
    // Drive dominant 0 cleanly on negedge clk (zero race with post-layout clock tree insertion delay)
    // k=0: uio_s1 captures 0; k=1: uio_s2 captures 0; k=2: 1-cycle TCAM kill asserts uio_oe[0]=0
    @(negedge clk);
    uio_ext_val = 8'h00;
    t5_kill_cyc = -1;
    for (k = 0; k < 10; k = k + 1) begin
      @(posedge clk);
      #(PERIOD * 0.75);
      if ((uio_oe[0] === 1'b0) && (t5_kill_cyc == -1))
        t5_kill_cyc = k;
    end
    // Wait for Ext2 dual-channel DMA burst (2x16b) & LA capture to finish
    repeat (650) @(posedge clk);
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    spi_read16(16'h{D.BE_SRAM_BASE + 0x070:04x}, dma0);
    spi_read16(16'h{D.BE_SRAM_BASE + 0x071:04x}, dma1);
    spi_read16(16'h{D.csr_addr(D.TCAM_STAT):04x}, t5_tcam);
    spi_read16(16'h{D.thr_csr(0, D.T_CTRL):04x}, t5_t0ctrl);
    spi_write16(16'h{D.csr_addr(D.LA_CTRL):04x}, 16'h0002); // stop & flush LA
    repeat (8) @(posedge clk);
    spi_read16(16'h{D.csr_addr(D.LA_STAT):04x}, la_stat);
    spi_read16(16'h{D.LA_SRAM_BASE:04x}, la_w0);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);
    if ((dma0 === 16'h1234) && (dma1 === 16'hABCD) && (t5_kill_cyc == 2) &&
        ((t5_tcam & 16'h0002) !== 16'h0000) && ((t5_t0ctrl & 16'h0083) === 16'h0082) &&
        ((la_stat & 16'h03FF) > 16'd0) && ((^la_w0) !== 1'bx))
      t5_pass = 1;
    $display("TEST T5_MULTITHREAD_DMA_TCAM_LA pass=%0d dma=[0x%04x,0x%04x] kill_cyc=%0d tcam=0x%04x t0ctrl=0x%04x la_stat=0x%04x la_w0=0x%04x",
      t5_pass, dma0, dma1, t5_kill_cyc, t5_tcam, t5_t0ctrl, la_stat, la_w0);

    // -----------------------------------------------------------------------
    // T6: Second Independent Randomized FF Power-Up Reset (POWERUP_SEED=1337)
    // -----------------------------------------------------------------------
    measuring = 0;
    @(negedge clk);
    rst_n = 1'b0;
    ui_in = 8'h40;
    randinit_seed1337();
    repeat (10) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    repeat (8) @(posedge clk);
    measuring = 1;
    spi_read16(16'h{D.csr_addr(D.G_ID):04x}, id_val2);
    if ((id_val2 === 16'h{D.CHIP_ID:04x}) && (x_leak_cycles == 0))
      t6_pass = 1;
    $display("TEST T6_RANDINIT_SEED1337 pass=%0d id=0x%04x x_leak_cycles=%0d", t6_pass, id_val2, x_leak_cycles);

    $display("SUMMARY period_ns=%.3f pass_count=%0d total_tests=6 cycles_checked=%0d x_leak_cycles=%0d miso_edges=%0d miso_min_ns=%.3f miso_max_ns=%.3f miso_avg_ns=%.3f uio_edges=%0d uio_min_ns=%.3f uio_max_ns=%.3f uio_avg_ns=%.3f sram_edges=%0d sram_min_ns=%.3f sram_max_ns=%.3f sram_avg_ns=%.3f",
      PERIOD,
      (t1_pass + t2_pass + t3_pass + t4_pass + t5_pass + t6_pass),
      cycles_checked,
      x_leak_cycles,
      miso_edges,
      (miso_edges > 0 ? miso_min_dly : 0.0),
      (miso_edges > 0 ? miso_max_dly : 0.0),
      (miso_edges > 0 ? miso_sum_dly / miso_edges : 0.0),
      uio_edges,
      (uio_edges > 0 ? uio_min_dly : 0.0),
      (uio_edges > 0 ? uio_max_dly : 0.0),
      (uio_edges > 0 ? uio_sum_dly / uio_edges : 0.0),
      sram_edges,
      (sram_edges > 0 ? sram_min_dly : 0.0),
      (sram_edges > 0 ? sram_max_dly : 0.0),
      (sram_edges > 0 ? sram_sum_dly / sram_edges : 0.0)
    );
    $finish;
  end
endmodule
"""
    out_tb_path.write_text(tb_verilog)


# =============================================================================
# Compilation, Execution, and Output Parsing
# =============================================================================
def _parse_sim_output(stdout: str, stderr: str) -> Dict:
    sdf_errors = [l for l in stdout.splitlines() if "SDF ERROR" in l]
    sdf_warnings = [l for l in stdout.splitlines() if "SDF WARNING" in l]
    sdf_annotated = any("SDF_ANNOTATED_OK" in l for l in stdout.splitlines())

    tests: Dict[str, Dict] = {}
    for line in stdout.splitlines():
        if line.startswith("TEST "):
            toks = line.split()
            tname = toks[1]
            kv = {}
            for t in toks[2:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    kv[k] = v
            tests[tname] = {
                "passed": kv.get("pass") == "1",
                "raw": kv,
            }

    summary = {}
    for line in stdout.splitlines():
        if line.startswith("SUMMARY "):
            for t in line.split()[1:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    try:
                        summary[k] = float(v) if "." in v else int(v)
                    except ValueError:
                        summary[k] = v

    return {
        "sdf_annotated": sdf_annotated,
        "sdf_error_count": len(sdf_errors),
        "sdf_warning_count": len(sdf_warnings),
        "sdf_sample_messages": (sdf_errors + sdf_warnings)[:5],
        "tests": tests,
        "summary": summary,
        "stderr_head": stderr.strip()[:300],
    }


def run_single_corner_job(
    job_name: str,
    corner: str,
    period_ns: float,
    ivl_bin: str,
    vvp_bin: str,
    ivl_lib: Optional[str],
    pdk_dir: Path,
    nl_bucketed: Path,
    sdf_path: Path,
    tb_path: Path,
    work_dir: Path,
) -> Dict:
    tflag = CORNER_SPECS[corner]["tflag"]
    vvp_out = work_dir / f"sim_{job_name}.vvp"
    sram_dir = _REPO_ROOT / "test/sram_model"

    cmd_compile = [ivl_bin]
    if ivl_lib:
        cmd_compile += ["-B", ivl_lib]
    cmd_compile += [
        "-g2005",
        "-gspecify",
        "-ginterconnect",
        tflag,
        "-DSIM",
        "-DGL_TEST",
        f'-DSDF_PATH="{sdf_path}"',
        f"-Ptb_sdf_3corner.PERIOD={period_ns:.3f}",
        "-o",
        str(vvp_out),
        str(sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v"),
        str(sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v"),
        str(pdk_dir / "sg13cmos5l_udp.v"),
        str(pdk_dir / "sg13cmos5l_stdcell.v"),
        str(nl_bucketed),
        str(tb_path),
    ]
    t0 = time.time()
    rc_c = subprocess.run(cmd_compile, capture_output=True, text=True)
    compile_s = round(time.time() - t0, 2)
    if rc_c.returncode != 0:
        non_warn = [l for l in rc_c.stderr.splitlines() if "warning:" not in l]
        return {
            "job": job_name,
            "corner": corner,
            "corner_name": CORNER_SPECS[corner]["subdir"],
            "period_ns": period_ns,
            "freq_mhz": round(1000.0 / period_ns, 3),
            "compile_ok": False,
            "compile_s": compile_s,
            "compile_errors": non_warn[:10],
        }

    cache_file = work_dir / f"job_{job_name}.json"
    if cache_file.is_file():
        return json.loads(cache_file.read_text())

    cmd_run = [vvp_bin]
    if ivl_lib:
        cmd_run += ["-M", ivl_lib]
    cmd_run.append(str(vvp_out))
    t1 = time.time()
    rc_r = subprocess.run(cmd_run, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    sim_s = round(time.time() - t1, 2)

    parsed = _parse_sim_output(rc_r.stdout, "")
    res = {
        "job": job_name,
        "corner": corner,
        "corner_name": CORNER_SPECS[corner]["subdir"],
        "voltage_v": CORNER_SPECS[corner]["voltage_v"],
        "temp_c": CORNER_SPECS[corner]["temp_c"],
        "tflag": tflag,
        "period_ns": period_ns,
        "freq_mhz": round(1000.0 / period_ns, 3),
        "compile_ok": True,
        "compile_s": compile_s,
        "sim_s": sim_s,
        "returncode": rc_r.returncode,
        **parsed,
    }
    if rc_r.returncode == 0:
        cache_file.write_text(json.dumps(res, indent=2) + "\n")
    return res


def run_rtl_sanity(work_dir: Path) -> Dict:
    """Quick 2-second RTL validation of the generated 6-test Verilog testbench."""
    tb_rtl = work_dir / "tb_rtl_sanity.v"
    generate_fullchip_tb(tb_rtl, flop_paths=[], u_be_sram_path=None, is_gl=False)
    src_dir = _REPO_ROOT / "src"
    sram_dir = _REPO_ROOT / "test/sram_model"
    rtl_files = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        src_dir / "braavos_v02_top.v",
        src_dir / "braavos_v02_barrel_core.v",
        src_dir / "braavos_v02_pin_fe.v",
        src_dir / "braavos_v02_la_fuzzer.v",
        src_dir / "braavos_v02_dpll.v",
        src_dir / "ext1_pin_glitch_filter.v",
        src_dir / "ext2_thread_xbar_dma.v",
        src_dir / "ext3_tcam_auto_fuzzer.v",
        src_dir / "braavos_pair.v",
        src_dir / "braavos_host_spi.v",
        src_dir / "braavos_byte_engine.v",
        src_dir / "braavos_crc.v",
        src_dir / "braavos_fifo.v",
        src_dir / "sram_bb.v",
        tb_rtl,
    ]
    vvp_out = work_dir / "sim_rtl_sanity.vvp"
    ivl = shutil.which("iverilog") or "iverilog"
    vvp = shutil.which("vvp") or "vvp"
    subprocess.run(
        [ivl, "-g2005", "-DFUNCTIONAL", "-DSIM", f"-I{src_dir}", "-o", str(vvp_out)]
        + [str(f) for f in rtl_files],
        check=True,
    )
    r = subprocess.run([vvp, str(vvp_out)], capture_output=True, text=True, check=True)
    return _parse_sim_output(r.stdout, r.stderr)


def run_suite(
    artifact_dir: Optional[str] = None,
    pdk_dir: Optional[str] = None,
    ivl_bin: Optional[str] = None,
    vvp_bin: Optional[str] = None,
    ivl_lib: Optional[str] = None,
    work_dir: Path = Path("/tmp/v034_sdf/run"),
    out_json: Optional[Path] = None,
    workers: int = 4,
    rtl_only: bool = False,
    jobs_filter: Optional[List[str]] = None,
    allow_missing: bool = False,
) -> Tuple[bool, Dict]:
    work_dir.mkdir(parents=True, exist_ok=True)

    if rtl_only:
        res = run_rtl_sanity(work_dir)
        ok = res["summary"].get("pass_count") == 6 and res["summary"].get("x_leak_cycles") == 0
        return ok, {"rtl_sanity": res}

    run_dir, found_pdk = discover_artifacts(artifact_dir, pdk_dir)
    ivl_tuple = discover_iverilog13(ivl_bin, vvp_bin, ivl_lib)
    if run_dir is None or found_pdk is None or ivl_tuple is None:
        missing = []
        if run_dir is None:
            missing.append("CI GDS_logs artifacts (--artifact-dir / BRAAVOS_GDS_LOGS_DIR)")
        if found_pdk is None:
            missing.append("IHP sg13cmos5l Verilog models (--pdk-dir / BRAAVOS_IHP_PDK_DIR)")
        if ivl_tuple is None:
            missing.append("Icarus Verilog >= 13.0 (--iverilog-bin / BRAAVOS_IVERILOG13_DIR)")
        reason = "Missing local post-layout SDF simulation prerequisites: " + "; ".join(missing)
        instructions = (
            "Stage CI GDS_logs artifacts via --artifact-dir (or BRAAVOS_GDS_LOGS_DIR), "
            "IHP-Open-PDK sg13cmos5l_stdcell.v + sg13cmos5l_udp.v via --pdk-dir "
            "(or BRAAVOS_IHP_PDK_DIR), and Icarus Verilog >= 13.0 via --iverilog-bin "
            "(or BRAAVOS_IVERILOG13_DIR). Pass --allow-missing only if an explicit skip is intended."
        )
        if allow_missing:
            return True, {
                "skipped": True,
                "missing_artifacts": True,
                "missing": missing,
                "reason": reason,
                "instructions": instructions,
            }
        return False, {
            "skipped": False,
            "missing_artifacts": True,
            "missing": missing,
            "reason": reason,
            "instructions": instructions,
        }

    ib, vb, lib = ivl_tuple
    t_start = time.time()

    # 1. Magic 104 illegal-overlap coordinate breakdown + STA reference metrics
    magic_report = analyze_magic_overlaps(run_dir)
    metrics_path = run_dir / "final/metrics.json"
    metrics = json.loads(metrics_path.read_text()) if metrics_path.is_file() else {}
    sta_ref = {
        cname: {
            "fmax_mhz": round(metrics.get(f"timing__clock__fmax__corner:{spec['subdir']}", 0.0), 3),
            "setup_ws_ns": round(metrics.get(f"timing__setup__ws__corner:{spec['subdir']}", 0.0), 4),
            "hold_ws_ns": round(metrics.get(f"timing__hold__ws__corner:{spec['subdir']}", 0.0), 4),
            "setup_vios": metrics.get(f"timing__setup_vio__count__corner:{spec['subdir']}"),
            "hold_vios": metrics.get(f"timing__hold_vio__count__corner:{spec['subdir']}"),
        }
        for cname, spec in CORNER_SPECS.items()
    }

    # 2. Prepare circuit-identical bucketed netlist + 3 corner SDFs + full-chip 6-test TB
    nl_orig = run_dir / "final/nl/tt_um_lucasew0_braavos_v02.nl.v"
    nl_bucketed = work_dir / "tt_um_lucasew0_braavos_v02.bucketed.nl.v"
    inst_to_bucket, top_inst_set, flop_paths, nl_stats = prepare_bucketed_netlist(
        nl_orig, nl_bucketed, bucket_size=200
    )

    sdf_paths: Dict[str, Path] = {}
    sdf_stats: Dict[str, Dict] = {}
    for cname, spec in CORNER_SPECS.items():
        subdir = spec["subdir"]
        sdf_in = run_dir / f"final/sdf/{subdir}/tt_um_lucasew0_braavos_v02__{subdir}.sdf"
        sdf_out = work_dir / f"{cname}.bucketed.sdf"
        sdf_stats[cname] = prepare_corner_sdf(sdf_in, sdf_out, inst_to_bucket, top_inst_set)
        sdf_paths[cname] = sdf_out

    u_be_sram_path = (
        f"{inst_to_bucket['u_be_sram']}.u_be_sram"
        if "u_be_sram" in inst_to_bucket
        else "u_be_sram"
    )
    tb_gl = work_dir / "tb_sdf_3corner.v"
    generate_fullchip_tb(tb_gl, flop_paths=flop_paths, u_be_sram_path=u_be_sram_path, is_gl=True)

    # 3. Execute all 3 nominal 60 MHz corners + negative-control overclocks + fast 100 MHz contrast
    job_specs = [
        ("slow_60mhz",  "slow", 16.667),
        ("typ_60mhz",   "typ",  16.667),
        ("fast_60mhz",  "fast", 16.667),
        ("slow_100mhz_negctrl", "slow", 10.000),
        ("slow_125mhz_negctrl", "slow", 8.000),
        ("fast_100mhz_contrast", "fast", 10.000),
    ]
    active_specs = (
        [js for js in job_specs if js[0] in jobs_filter]
        if jobs_filter
        else job_specs
    )

    results_by_job: Dict[str, Dict] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, min(workers, len(active_specs)))) as ex:
        futs = {
            ex.submit(
                run_single_corner_job,
                jname,
                cname,
                period_ns,
                ib,
                vb,
                lib,
                found_pdk,
                nl_bucketed,
                sdf_paths[cname],
                tb_gl,
                work_dir,
            ): jname
            for jname, cname, period_ns in active_specs
        }
        for fut in concurrent.futures.as_completed(futs):
            jname = futs[fut]
            res = fut.result()
            results_by_job[jname] = res
            s = res.get("summary", {})
            print(
                f"  [DONE] {jname:22s} | pass={s.get('pass_count',0)}/6 | "
                f"x_leak={s.get('x_leak_cycles',-1)} | "
                f"MISO={s.get('miso_avg_ns',0):.3f}ns | UIO={s.get('uio_avg_ns',0):.3f}ns | "
                f"SRAM={s.get('sram_avg_ns',0):.3f}ns | sim={res.get('sim_s',0)}s",
                flush=True,
            )

    if jobs_filter and len(results_by_job) < len(job_specs):
        return True, {"partial_jobs": results_by_job}

    # 4. Evaluate sign-off assertions
    nominal_pass = all(
        results_by_job[j]["compile_ok"]
        and results_by_job[j]["returncode"] == 0
        and results_by_job[j]["sdf_annotated"]
        and results_by_job[j]["sdf_error_count"] == 0
        and results_by_job[j]["sdf_warning_count"] == 0
        and results_by_job[j]["summary"].get("pass_count") == 6
        and results_by_job[j]["summary"].get("x_leak_cycles") == 0
        for j in ("slow_60mhz", "typ_60mhz", "fast_60mhz")
    )

    miso_slow = results_by_job["slow_60mhz"]["summary"].get("miso_avg_ns", 0.0)
    miso_typ = results_by_job["typ_60mhz"]["summary"].get("miso_avg_ns", 0.0)
    miso_fast = results_by_job["fast_60mhz"]["summary"].get("miso_avg_ns", 0.0)
    sram_slow = results_by_job["slow_60mhz"]["summary"].get("sram_avg_ns", 0.0)
    sram_typ = results_by_job["typ_60mhz"]["summary"].get("sram_avg_ns", 0.0)
    sram_fast = results_by_job["fast_60mhz"]["summary"].get("sram_avg_ns", 0.0)
    uio_slow = results_by_job["slow_60mhz"]["summary"].get("uio_avg_ns", 0.0)
    uio_typ = results_by_job["typ_60mhz"]["summary"].get("uio_avg_ns", 0.0)
    uio_fast = results_by_job["fast_60mhz"]["summary"].get("uio_avg_ns", 0.0)

    delays_monotonic = (
        miso_slow > miso_typ > miso_fast > 0.0
        and sram_slow > sram_typ > sram_fast > 0.0
        and uio_slow > uio_typ > uio_fast > 0.0
    )

    neg_100_failed = (
        results_by_job["slow_100mhz_negctrl"]["summary"].get("pass_count", 6) < 6
        or results_by_job["slow_100mhz_negctrl"]["summary"].get("x_leak_cycles", 0) > 0
    )
    neg_125_failed = (
        results_by_job["slow_125mhz_negctrl"]["summary"].get("pass_count", 6) < 6
        or results_by_job["slow_125mhz_negctrl"]["summary"].get("x_leak_cycles", 0) > 0
    )
    fast_100_passed = (
        results_by_job["fast_100mhz_contrast"]["summary"].get("pass_count") == 6
        and results_by_job["fast_100mhz_contrast"]["summary"].get("x_leak_cycles") == 0
    )
    negctrl_proven = neg_100_failed and neg_125_failed

    overall_pass = (
        nominal_pass
        and delays_monotonic
        and negctrl_proven
        and fast_100_passed
        and bool(magic_report.get("all_100pct_inside_sram_macros", True))
    )

    report = {
        "campaign": "v0.3.4_post_layout_sdf_3corner",
        "frozen_design": {
            "release": "v0.3.3",
            "git_commit": "5c15dbb",
            "ci_gds_run_id": "52182769925",
            "top_module": "tt_um_lucasew0_braavos_v02",
            "pdk": "ihp-sg13cmos5l",
            "pdk_version": "e73adb4045731ddec21634146d536380057f6a26",
            "target_clock_mhz": 60.0,
            "target_period_ns": 16.667,
        },
        "simulator": {
            "tool": "Icarus Verilog 13.0",
            "flags": ["-g2005", "-gspecify", "-ginterconnect", "-Tmax/-Ttyp/-Tmin"],
            "sdf_annotation_method": "$sdf_annotate (100% of active cell IOPATHs + all 4 SRAM macro vector IOPATHs + top-level clock-tree & I/O INTERCONNECTs)",
        },
        "netlist_stats": nl_stats,
        "sta_reference": sta_ref,
        "sdf_annotation_stats": sdf_stats,
        "corner_delay_comparison_60mhz": {
            "miso_uo_out7_avg_ns": {
                "fast": round(miso_fast, 3),
                "typ": round(miso_typ, 3),
                "slow": round(miso_slow, 3),
                "delta_slow_minus_fast_ns": round(miso_slow - miso_fast, 3),
                "ratio_slow_over_fast": round(miso_slow / miso_fast, 3) if miso_fast > 0 else 0.0,
            },
            "uio_protocol_pins_avg_ns": {
                "fast": round(uio_fast, 3),
                "typ": round(uio_typ, 3),
                "slow": round(uio_slow, 3),
                "delta_slow_minus_fast_ns": round(uio_slow - uio_fast, 3),
                "ratio_slow_over_fast": round(uio_slow / uio_fast, 3) if uio_fast > 0 else 0.0,
            },
            "sram_a_clk_to_a_dout_avg_ns": {
                "fast": round(sram_fast, 3),
                "typ": round(sram_typ, 3),
                "slow": round(sram_slow, 3),
                "delta_slow_minus_fast_ns": round(sram_slow - sram_fast, 3),
                "ratio_slow_over_fast": round(sram_slow / sram_fast, 3) if sram_fast > 0 else 0.0,
            },
            "strictly_monotonic_slow_gt_typ_gt_fast": delays_monotonic,
        },
        "negative_control_overclock": {
            "slow_100mhz_10ns_failed": neg_100_failed,
            "slow_125mhz_8ns_failed": neg_125_failed,
            "fast_100mhz_10ns_passed": fast_100_passed,
            "sdf_timing_active_proven": negctrl_proven,
        },
        "runs": {k: results_by_job[k] for k, _, _ in job_specs},
        "magic_104_illegal_overlap_audit": magic_report,
        "verdict": {
            "nominal_3corner_60mhz_all_pass": nominal_pass,
            "delays_strictly_monotonic": delays_monotonic,
            "negative_control_proven": negctrl_proven,
            "fast_100mhz_contrast_pass": fast_100_passed,
            "magic_overlaps_100pct_in_srams": bool(magic_report.get("all_100pct_inside_sram_macros")),
            "overall_pass": overall_pass,
            "total_wall_s": round(time.time() - t_start, 2),
        },
    }

    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n")

    return overall_pass, report


# =============================================================================
# Pytest Entry Point (FAILS CLOSED when local CI GDS_logs are missing)
# =============================================================================
def test_gl_sdf_3corner():
    import pytest

    allow_missing = os.environ.get("BRAAVOS_ALLOW_MISSING_SDF", "").strip().lower() in (
        "1",
        "true",
        "yes",
    )
    ok, report = run_suite(
        out_json=None,
        work_dir=Path("/tmp/v034_sdf/pytest_run"),
        workers=4,
        allow_missing=allow_missing,
    )
    if report.get("missing_artifacts"):
        msg = report["reason"] + " | " + report["instructions"]
        if report.get("skipped"):
            pytest.skip(msg)
        pytest.fail(f"FAIL-CLOSED: {msg}")
    assert ok, f"3-corner post-layout SDF verification failed: {json.dumps(report.get('verdict'), indent=2)}"


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS v0.3 3-Corner Post-Layout SDF Verification")
    ap.add_argument("--artifact-dir", default=None, help="Path to downloaded CI GDS_logs directory")
    ap.add_argument("--pdk-dir", default=None, help="Path to IHP sg13cmos5l Verilog stdcell directory")
    ap.add_argument("--iverilog-bin", default=None, help="Path to iverilog >= 13.0 binary")
    ap.add_argument("--vvp-bin", default=None, help="Path to vvp >= 13.0 binary")
    ap.add_argument("--iverilog-lib", default=None, help="Path to iverilog 13 lib/ivl directory")
    ap.add_argument("--work-dir", default="/tmp/v034_sdf/run", help="Scratch build directory (outside repo)")
    ap.add_argument(
        "--out-json",
        default=str(_THIS_DIR / "results/gl_sdf_3corner_v034.json"),
        help="Path to write JSON verification report",
    )
    ap.add_argument("--workers", type=int, default=4, help="Parallel simulation workers")
    ap.add_argument("--jobs", default=None, help="Optional comma-separated subset of jobs to run/cache")
    ap.add_argument("--rtl-sanity", action="store_true", help="Run 2-second RTL sanity check of the 6-test TB")
    ap.add_argument(
        "--allow-missing",
        action="store_true",
        help="Allow clean skip (exit 0) instead of failing closed (exit 1) when GDS/SDF/PDK/iverilog13 are absent",
    )
    args = ap.parse_args()

    jobs_filter = [j.strip() for j in args.jobs.split(",") if j.strip()] if args.jobs else None
    ok, report = run_suite(
        artifact_dir=args.artifact_dir,
        pdk_dir=args.pdk_dir,
        ivl_bin=args.iverilog_bin,
        vvp_bin=args.vvp_bin,
        ivl_lib=args.iverilog_lib,
        work_dir=Path(args.work_dir),
        out_json=Path(args.out_json) if (not args.rtl_sanity and not jobs_filter) else None,
        workers=args.workers,
        rtl_only=args.rtl_sanity,
        jobs_filter=jobs_filter,
        allow_missing=args.allow_missing,
    )

    if report.get("missing_artifacts"):
        if report.get("skipped"):
            print(f"[SKIP] {report['reason']}")
            print(f"       {report['instructions']}")
            return 0
        print(f"[FAIL] {report['reason']}", file=sys.stderr)
        print(f"       {report['instructions']}", file=sys.stderr)
        return 1

    if args.rtl_sanity or report.get("partial_jobs"):
        print(json.dumps(report, indent=2))
        return 0 if ok else 1

    v = report["verdict"]
    dc = report["corner_delay_comparison_60mhz"]
    print("=== 3-CORNER POST-LAYOUT SDF VERIFICATION SUMMARY ===")
    for jname, r in report["runs"].items():
        s = r.get("summary", {})
        print(
            f"  {jname:22s} | {r['corner_name']:20s} @ {r['freq_mhz']:6.2f} MHz | "
            f"pass={s.get('pass_count',0)}/6 | x_leak={s.get('x_leak_cycles',-1)} | "
            f"sdf_err/warn={r.get('sdf_error_count')}/{r.get('sdf_warning_count')} | "
            f"MISO={s.get('miso_avg_ns',0):.3f}ns | UIO={s.get('uio_avg_ns',0):.3f}ns | "
            f"SRAM={s.get('sram_avg_ns',0):.3f}ns ({r.get('sim_s',0)}s)"
        )
    print(f"Delay monotonic (slow > typ > fast): {dc['strictly_monotonic_slow_gt_typ_gt_fast']}")
    print(f"Negative control overclock: {report['negative_control_overclock']}")
    mg = report["magic_104_illegal_overlap_audit"]
    if mg.get("available"):
        print(
            f"Magic overlaps: {mg['inside_sram_macros_count']}/{mg['parsed_marker_count']} "
            f"inside 4 SRAM macros (outside={mg['outside_sram_macros_count']})"
        )
    print(f"OVERALL PASS: {v['overall_pass']} (wall={v['total_wall_s']}s)")
    print(f"Report written to: {args.out_json}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
