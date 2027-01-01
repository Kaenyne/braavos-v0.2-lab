#!/usr/bin/env python3
"""Full-Interconnect (100%) + Per-Bit SRAM 3-Corner Post-Layout SDF Verification Suite.

Runs real post-layout gate-level timing simulation via `$sdf_annotate` in
Icarus Verilog >= 13.0 (`-g2005 -gspecify -ginterconnect`) against the routed
LibreLane netlist (`tt_um_lucasew0_braavos_v02.nl.v`) and its three extracted
OpenSTA post-PnR SDF corners:
  - Slow: `nom_slow_1p08V_125C` (1.08 V, 125 C, `-Tmax`)
  - Typ:  `nom_typ_1p20V_25C`   (1.20 V,  25 C, `-Ttyp`)
  - Fast: `nom_fast_1p32V_m40C` (1.32 V, -40 C, `-Tmin`)

Key advances over legacy top-level-only SDF harnesses:
  1. 100.00% Extracted INTERCONNECT Preservation:
     Keeps all cells directly attached to top-level I/O ports plus the 4 SRAM
     macros at top scope, keeps `sg13cmos5l_antennanp` cells (stripping only
     zero-port `fill_*` and `decap_*` physical fillers), buckets remaining
     standard cells into transparent 200-cell submodules to avoid `vvp`'s
     O(N^2) flat-scope VPI lookup bottleneck, and rewrites EVERY extracted
     `(INTERCONNECT src dst ...)` arc with hierarchical bucket paths.
  2. True Per-Bit SRAM `A_DOUT[0..15]` SDF Timing (Zero Vector Collapsing):
     Instantiates a clean behavioral wrapper for `RM_IHPSG13_1P_512x16_c2_bm_bist`
     exposing 16 scalar outputs (`A_DOUT_0..A_DOUT_15`) and 16 separate
     `specify` paths `(posedge A_CLK => (A_DOUT_k : A_DIN[k]))`, annotating
     all 64 per-bit SRAM arcs (4 macros x 16 bits) directly from the extracted
     SDF and measuring every bit's live arrival time at 1 ps resolution.
  3. Four High-Value Critical Scenarios Across All 3 Corners + Overclock Control:
     - S1_COLD_BOOT_RANDINIT: Randomize all 4,283 real IHP `dfrbpq` flops,
       release synchronous `rst_n`, verify 0 X/Z leakage, `G_ID == 0xC402`,
       all 4 SRAM macros R/W bit-exact, and 64/64 per-bit `A_DOUT[0..15]`
       distinct rise/fall timing vs SDF.
     - S2_SRAM_TO_PIN_BURST: Active VLIW code (SRAM #1 & #2) + Byte Engine / DMA
       data (SRAM #3) + Logic Analyzer capture (SRAM #4), streaming SRAM #3 ->
       TX FIFO -> `uio[4:5]` pin burst via DMA with live wire-level capture and
       RX DMA loopback verification.
     - S3_TX_TXN_UNDO_FIFO_BOUNDARY: Live transactional DMA `TXN_HOLD` ->
       4-word TX FIFO boundary fill -> SRAM payload update -> 1-cycle `TXN_UNDO`
       rollback & synchronous FIFO flush -> `START|TXN_RESUME` replay, proving
       zero stale-FIFO leakage and bit-exact wire + RX SRAM recovery.
     - S4_TCAM_6RULE_REFLEX: All 6 wildcard TCAM rules armed (Rule 5 exercising
       the full 6-deep priority encoder on external `uio[3]` falling edge),
       measuring exact corner-dependent pin-to-pin reflex delay (`slow > typ > fast`).
  4. Fail-Closed Default:
     Missing GDS/SDF artifacts, IHP PDK models, or `iverilog >= 13.0` fail
     closed (exit code 1 / `pytest.fail`) unless `--allow-missing` is passed.

Usage:
  python3 v02/verif/test_gl_sdf_full_interconnect.py \\
      --artifact-dir /tmp/v04_ci_52624177553/GDS_logs \\
      --pdk-dir /tmp/v034_sdf/pdk \\
      --out-json v02/verif/results/gl_sdf_full_interconnect_v041.json
"""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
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

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402


CORNER_SPECS = {
    "slow": {
        "subdir": "nom_slow_1p08V_125C",
        "tflag": "-Tmax",
        "triplet_idx": 2,
        "voltage_v": 1.08,
        "temp_c": 125.0,
    },
    "typ": {
        "subdir": "nom_typ_1p20V_25C",
        "tflag": "-Ttyp",
        "triplet_idx": 1,
        "voltage_v": 1.20,
        "temp_c": 25.0,
    },
    "fast": {
        "subdir": "nom_fast_1p32V_m40C",
        "tflag": "-Tmin",
        "triplet_idx": 0,
        "voltage_v": 1.32,
        "temp_c": -40.0,
    },
}

SRAM_MACROS = (
    "u_be_sram",
    "u_core__u_code_sram_lo",
    "u_core__u_code_sram_hi",
    "u_la_fuzz__u_la_sram",
)

TIMINGCHECKS_STRIPPED_REASON = (
    "Icarus Verilog 13.0 does not implement SDF (TIMINGCHECK ...) setup/hold/width "
    "annotation (ivl emits warning 'Timing checks are not supported' and copies "
    "delayed signals). Therefore TIMINGCHECK blocks are stripped before $sdf_annotate "
    "while 100% of active cell IOPATHs, 100% of extracted INTERCONNECTs, and 64/64 "
    "per-bit SRAM A_DOUT[0..15] IOPATHs are simulated; formal setup/hold timing "
    "checks across all 3 PVT corners are signed off by OpenSTA (see sta_reference)."
)


# =============================================================================
# Tool & Artifact Discovery
# =============================================================================
def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _get_iverilog_version(ivl_bin: str) -> Tuple[int, str]:
    try:
        r = subprocess.run([ivl_bin, "-V"], capture_output=True, text=True, timeout=5)
        txt = r.stdout + r.stderr
        m = re.search(r"Icarus Verilog version\s+(\d+)\.(\d+[^\n]*)", txt)
        if m:
            return int(m.group(1)), f"{m.group(1)}.{m.group(2).strip()}"
        return 0, ""
    except Exception:
        return 0, ""


def discover_iverilog13(
    ivl_bin: Optional[str] = None,
    vvp_bin: Optional[str] = None,
    ivl_lib: Optional[str] = None,
) -> Optional[Tuple[str, str, Optional[str], str]]:
    """Locate an Icarus Verilog >= 13.0 toolchain."""
    candidates: List[Tuple[str, str, Optional[str]]] = []
    if ivl_bin:
        candidates.append((ivl_bin, vvp_bin or str(Path(ivl_bin).with_name("vvp")), ivl_lib))
    env_dir = os.environ.get("BRAAVOS_IVERILOG13_DIR")
    if env_dir:
        base = Path(env_dir)
        candidates.append((str(base / "usr/bin/iverilog"), str(base / "usr/bin/vvp"), str(base / "usr/lib/ivl")))
        candidates.append((str(base / "bin/iverilog"), str(base / "bin/vvp"), str(base / "lib/ivl")))
    for base in (Path("/tmp/v034_sdf/ivl13"), Path("/usr/local")):
        candidates.append((str(base / "usr/bin/iverilog"), str(base / "usr/bin/vvp"), str(base / "usr/lib/ivl")))
        candidates.append((str(base / "bin/iverilog"), str(base / "bin/vvp"), str(base / "lib/ivl")))
    sys_ivl = shutil.which("iverilog")
    sys_vvp = shutil.which("vvp")
    if sys_ivl and sys_vvp:
        candidates.append((sys_ivl, sys_vvp, None))

    for ib, vb, lib in candidates:
        if Path(ib).is_file() and Path(vb).is_file():
            major, ver_str = _get_iverilog_version(ib)
            if major >= 13:
                lib_use = lib if (lib and Path(lib).is_dir()) else None
                return (ib, vb, lib_use, ver_str)
    return None


def discover_artifacts(
    artifact_dir: Optional[str] = None,
    pdk_dir: Optional[str] = None,
) -> Tuple[Optional[Path], Optional[Path]]:
    """Locate routed CI GDS_logs run directory and IHP sg13cmos5l Verilog stdcell directory."""
    gds_candidates: List[Path] = []
    if artifact_dir:
        gds_candidates.append(Path(artifact_dir))
    elif os.environ.get("BRAAVOS_GDS_LOGS_DIR"):
        gds_candidates.append(Path(os.environ["BRAAVOS_GDS_LOGS_DIR"]))
    else:
        gds_candidates.append(Path("/tmp/v04_ci_52624177553/GDS_logs"))

    found_run: Optional[Path] = None
    for cand in gds_candidates:
        for sub in (cand / "runs/wokwi", cand / "GDS_logs/runs/wokwi", cand):
            nl = sub / "final/nl/tt_um_lucasew0_braavos_v02.nl.v"
            sdfs_ok = all(
                (sub / f"final/sdf/{spec['subdir']}/tt_um_lucasew0_braavos_v02__{spec['subdir']}.sdf").is_file()
                for spec in CORNER_SPECS.values()
            )
            if nl.is_file() and sdfs_ok:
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
# Per-Bit SRAM Behavioral Wrapper (16 Scalar Outputs A_DOUT_0..A_DOUT_15)
# =============================================================================
def write_per_bit_sram_wrapper(out_path: Path) -> None:
    """Emit a 1ps-resolution behavioral wrapper for RM_IHPSG13_1P_512x16_c2_bm_bist
    with 16 individual scalar output ports (`A_DOUT_0..A_DOUT_15`) and 16 separate
    `specify` paths so Icarus Verilog 13 annotates every single bit's exact SDF
    rise/fall delay with zero vector collapsing.
    """
    dout_ports = ",\n    ".join(
        ", ".join(f"A_DOUT_{b}" for b in range(r, r + 4)) for r in range(0, 16, 4)
    )
    dout_decls = "\n".join(
        "    output " + ", ".join(f"A_DOUT_{b}" for b in range(r, r + 4)) + ";"
        for r in range(0, 16, 4)
    )
    buf_lines = "\n".join(f"    buf (A_DOUT_{b:d}, core_dout[{b:d}]);" for b in range(16))
    spec_lines = "\n".join(
        f"        (posedge A_CLK => (A_DOUT_{b:d} : A_DIN[{b:d}])) = (1.0, 1.0);" for b in range(16)
    )
    bist_spec_lines = "\n".join(
        f"        (posedge A_BIST_CLK => (A_DOUT_{b:d} : A_BIST_DIN[{b:d}])) = (1.0, 1.0);" for b in range(16)
    )

    wrapper_v = f"""`timescale 1ns/1ps
`celldefine
module RM_IHPSG13_1P_512x16_c2_bm_bist (
    A_CLK,
    A_MEN,
    A_WEN,
    A_REN,
    A_ADDR,
    A_DIN,
    A_DLY,
    {dout_ports},
    A_BM,
    A_BIST_CLK,
    A_BIST_EN,
    A_BIST_MEN,
    A_BIST_WEN,
    A_BIST_REN,
    A_BIST_ADDR,
    A_BIST_DIN,
    A_BIST_BM
);
    input A_CLK;
    input A_MEN;
    input A_WEN;
    input A_REN;
    input [8:0] A_ADDR;
    input [15:0] A_DIN;
    input A_DLY;
{dout_decls}
    input [15:0] A_BM;
    input A_BIST_CLK;
    input A_BIST_EN;
    input A_BIST_MEN;
    input A_BIST_WEN;
    input A_BIST_REN;
    input [8:0] A_BIST_ADDR;
    input [15:0] A_BIST_DIN;
    input [15:0] A_BIST_BM;

    wire [15:0] core_dout;

    SRAM_1P_behavioral_bm_bist #(
        .P_DATA_WIDTH(16),
        .P_ADDR_WIDTH(9)
    ) i_SRAM_1P_behavioral_bm_bist (
        .A_CLK(A_CLK),
        .A_MEN(A_MEN),
        .A_WEN(A_WEN),
        .A_REN(A_REN),
        .A_ADDR(A_ADDR),
        .A_DLY(A_DLY),
        .A_DIN(A_DIN),
        .A_DOUT(core_dout),
        .A_BM(A_BM),
        .A_BIST_CLK(A_BIST_CLK),
        .A_BIST_EN(A_BIST_EN),
        .A_BIST_MEN(A_BIST_MEN),
        .A_BIST_WEN(A_BIST_WEN),
        .A_BIST_REN(A_BIST_REN),
        .A_BIST_ADDR(A_BIST_ADDR),
        .A_BIST_DIN(A_BIST_DIN),
        .A_BIST_BM(A_BIST_BM)
    );

{buf_lines}

    specify
{spec_lines}
{bist_spec_lines}
    endspecify
endmodule
`endcelldefine
"""
    out_path.write_text(wrapper_v)


# =============================================================================
# Full-Interconnect Bucketed Netlist & Per-Bit SRAM SDF Preparation
# =============================================================================
def _expand_sram_adout(block_str: str) -> str:
    """Rewrite `.A_DOUT({w15, ..., w0})` on an SRAM macro into `.A_DOUT_15(w15), ..., .A_DOUT_0(w0)`."""
    def repl(m: re.Match) -> str:
        inner = m.group(1).strip()
        if inner.startswith("{") and inner.endswith("}"):
            inner = inner[1:-1]
        nets = [t.strip() for t in inner.split(",") if t.strip()]
        if len(nets) != 16:
            raise ValueError(f"Expected 16 scalar nets in SRAM .A_DOUT(...), found {len(nets)}: {nets}")
        conns = []
        for idx, net in enumerate(nets):
            bit = 15 - idx
            if net.startswith("\\"):
                conns.append(f".A_DOUT_{bit}({net} )")
            else:
                conns.append(f".A_DOUT_{bit}({net})")
        return ",\n    ".join(conns)

    return re.sub(r"\.A_DOUT\s*\(([^)]+)\)", repl, block_str)


def _find_top_port_connected_instances(sdf_path: Path) -> set:
    """Identify all cell instances directly connected to top-level module ports in the SDF."""
    raw = sdf_path.read_text()
    norm = re.sub(r"([A-Za-z0-9_]+)\\\.([A-Za-z0-9_]+)", r"\1__\2", raw)
    parts = norm.split("\n (CELL\n")
    connected = set()
    for line in parts[1].splitlines():
        if "(INTERCONNECT " in line:
            toks = line.split()
            src, dst = toks[1], toks[2]
            if "." not in src and "." in dst:
                connected.add(dst.split(".", 1)[0])
            if "." not in dst and "." in src:
                connected.add(src.split(".", 1)[0])
    return connected


def prepare_full_interconnect_netlist(
    nl_orig_path: Path,
    ref_sdf_path: Path,
    out_nl_path: Path,
    bucket_size: int = 200,
) -> Tuple[Dict[str, str], set, List[str], Dict[str, int]]:
    """Build a circuit-identical netlist achieving 100% SDF INTERCONNECT + per-bit SRAM annotation.

    Transformations (zero functional or timing change):
      1. Normalize escaped-dot instance names (`\\A.B ` -> `A__B `) consistently with SDF.
      2. Expand `.A_DOUT({...})` on all 4 `RM_IHPSG13_1P_512x16_c2_bm_bist` SRAM macros
         into 16 individual scalar ports `.A_DOUT_0(...)` .. `.A_DOUT_15(...)`.
      3. Strip ONLY zero-port physical `sg13cmos5l_fill_*` and `sg13cmos5l_decap_*` cells.
         KEEP `sg13cmos5l_antennanp` cells so every antenna-diode INTERCONNECT resolves.
      4. Keep all cells directly connected to top-level I/O ports plus the 4 SRAM macros
         at top scope; partition remaining active cells into 200-cell `vpiModule` buckets
         so `vvp` resolves all ~94k hierarchical INTERCONNECTs in O(N) time.
    """
    top_port_insts = _find_top_port_connected_instances(ref_sdf_path)

    nl_raw = nl_orig_path.read_text()
    nl_norm = re.sub(r"\\([A-Za-z0-9_]+)\.([A-Za-z0-9_]+)(?=\s)", r"\1__\2", nl_raw)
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
            if ctype == "RM_IHPSG13_1P_512x16_c2_bm_bist":
                block = _expand_sram_adout("\n".join(block)).splitlines()
            cells.append((ctype, inst, block))
        else:
            (footer_lines if seen_cell else header_lines).append(line)
        i += 1

    # Strip ONLY zero-port physical fillers/decaps; keep antennanp (has port A in SDF INTERCONNECTs)
    skip_pfx = ("sg13cmos5l_fill_", "sg13cmos5l_decap_")
    active_cells = [c for c in cells if not c[0].startswith(skip_pfx)]
    antenna_count = sum(1 for c in active_cells if c[0] == "sg13cmos5l_antennanp")

    def extract_nets(block_str: str) -> List[str]:
        nets: List[str] = []
        for m in re.finditer(r"\.\w+\s*\(([^)]+)\)", block_str):
            expr = m.group(1).strip()
            for tok in re.split(r"[{},\s]+", expr):
                if not tok or tok.startswith("1'b") or tok.startswith("1'h"):
                    continue
                nets.append(tok)
        return nets

    top_port_bases = {"clk", "rst_n", "ena", "ui_in", "uo_out", "uio_in", "uio_out", "uio_oe"}

    def _touches_top_port(block: List[str]) -> bool:
        for net in extract_nets("\n".join(block)):
            base = net.split("[", 1)[0]
            if base in top_port_bases:
                return True
        return False

    top_cells = [
        c for c in active_cells
        if (
            c[1] in top_port_insts
            or c[0] == "RM_IHPSG13_1P_512x16_c2_bm_bist"
            or _touches_top_port(c[2])
        )
    ]
    top_inst_set = {c[1] for c in top_cells}
    bucket_cells = [c for c in active_cells if c[1] not in top_inst_set]

    submod_defs: List[str] = []
    submod_insts: List[str] = []
    inst_to_bucket: Dict[str, str] = {}
    flop_paths: List[str] = []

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

            def repl_port(m: re.Match) -> str:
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
        "stripped_zero_port_fill_decap_cells": len(cells) - len(active_cells),
        "kept_antenna_cells": antenna_count,
        "active_cells": len(active_cells),
        "top_level_io_and_sram_cells": len(top_cells),
        "bucketed_cells": len(bucket_cells),
        "submodules": len(submod_defs),
        "bucket_size": bucket_size,
        "flop_count": len(flop_paths),
    }
    return inst_to_bucket, top_inst_set, flop_paths, stats


def prepare_full_interconnect_sdf(
    sdf_in: Path,
    sdf_out: Path,
    inst_to_bucket: Dict[str, str],
    corner: str,
) -> Dict:
    """Rewrite a corner post-PnR SDF preserving 100% of INTERCONNECTs and 64/64 per-bit SRAM IOPATHs."""
    t_idx = CORNER_SPECS[corner]["triplet_idx"]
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

    def rewrite_endpoint(ep: str) -> str:
        # Map SRAM vector output bit-selects to scalar wrapper ports (`A_DOUT[k]` -> `A_DOUT_k`)
        ep = re.sub(r"\.A_DOUT\[(\d+)\]$", r".A_DOUT_\1", ep)
        if "." in ep:
            inst, port = ep.split(".", 1)
            if inst in inst_to_bucket:
                return f"{inst_to_bucket[inst]}.{inst}.{port}"
        return ep

    top_lines = parts[1].splitlines()
    new_top_lines: List[str] = []
    total_ics = 0
    retained_ics = 0
    for line in top_lines:
        if line.lstrip().startswith("(INTERCONNECT "):
            total_ics += 1
            m = re.match(r"^(\s*\(INTERCONNECT\s+)(\S+)(\s+)(\S+)(.*)$", line)
            if not m:
                raise ValueError(f"Unexpected INTERCONNECT syntax: {line}")
            pfx, src, sp, dst, rest = m.groups()
            new_top_lines.append(f"{pfx}{rewrite_endpoint(src)}{sp}{rewrite_endpoint(dst)}{rest}")
            retained_ics += 1
        else:
            new_top_lines.append(line)

    out_cells: List[str] = []
    sram_per_bit_sdf: Dict[str, Dict[str, List[float]]] = {}
    iopath_count = 0
    sram_per_bit_arcs = 0
    timingchecks_stripped = 0

    for p in parts[2:]:
        tc_idx = p.find("\n  (TIMINGCHECK")
        if tc_idx != -1:
            timingchecks_stripped += 1
            end_idx = p.rfind("\n )")
            p = p[:tc_idx] + p[end_idx:]

        if '(CELLTYPE "RM_IHPSG13_1P_512x16_c2_bm_bist")' in p[:100]:
            inst_m = re.search(r"\(INSTANCE\s+(\S+)\)", p)
            inst_name = inst_m.group(1) if inst_m else "unknown_sram"
            rise_bits = [0.0] * 16
            fall_bits = [0.0] * 16
            for bm in re.finditer(
                r"\(IOPATH A_CLK A_DOUT\[(\d+)\] \(([^)]+)\) \(([^)]+)\)\)", p
            ):
                b = int(bm.group(1))
                r_trip = [float(x) for x in bm.group(2).split(":")]
                f_trip = [float(x) for x in bm.group(3).split(":")]
                rise_bits[b] = r_trip[t_idx]
                fall_bits[b] = f_trip[t_idx]
                sram_per_bit_arcs += 1
            sram_per_bit_sdf[inst_name] = {
                "rise_ns": rise_bits,
                "fall_ns": fall_bits,
                "rise_min_ns": min(rise_bits),
                "rise_max_ns": max(rise_bits),
                "rise_skew_ps": round((max(rise_bits) - min(rise_bits)) * 1000.0, 2),
                "fall_min_ns": min(fall_bits),
                "fall_max_ns": max(fall_bits),
                "fall_skew_ps": round((max(fall_bits) - min(fall_bits)) * 1000.0, 2),
                "distinct_rise_values": len(set(rise_bits)),
                "distinct_fall_values": len(set(fall_bits)),
            }
            # Rewrite each bit's IOPATH individually — ZERO vector collapsing!
            p = re.sub(
                r"\(IOPATH A_CLK A_DOUT\[(\d+)\]",
                r"(IOPATH (posedge A_CLK) A_DOUT_\1",
                p,
            )

        iopath_count += p.count("(IOPATH ")
        lines = p.splitlines()
        for li, l in enumerate(lines[:5]):
            if l.startswith("  (INSTANCE "):
                inst = l[len("  (INSTANCE ") : -1].strip()
                if inst in inst_to_bucket:
                    lines[li] = f"  (INSTANCE {inst_to_bucket[inst]}.{inst})"
                break
        out_cells.append("\n".join(lines))

    sdf_out.write_text(
        parts[0] + "\n (CELL\n" + "\n".join(new_top_lines) + "\n (CELL\n" + "\n (CELL\n".join(out_cells)
    )

    return {
        "total_extracted_interconnects": total_ics,
        "retained_interconnects": retained_ics,
        "retained_interconnect_pct": round(100.0 * retained_ics / total_ics, 4) if total_ics else 0.0,
        "annotated_cells": len(out_cells),
        "iopath_count": iopath_count,
        "sram_per_bit_arcs_annotated": sram_per_bit_arcs,
        "timingchecks_stripped_count": timingchecks_stripped,
        "timingchecks_stripped_reason": TIMINGCHECKS_STRIPPED_REASON,
        "sram_per_bit_sdf": sram_per_bit_sdf,
    }


# =============================================================================
# VLIW Program Builders & Verilog Write Emitter
# =============================================================================
def _build_tx_pull_clocked_vliw(n_words: int, origin: int = 0, dly: int = 2) -> V02Asm:
    """Explicit TX_PULL + 16-bit MSB-first self-clocked TX (lane0=data, lane1=clk)."""
    p = V02Asm(origin=origin)
    p.set_y(n_words - 1)
    p.label("wloop")
    p.wait("WM_TX_NEMPTY")
    p.insn(tx="PULL", ss="L1_0")
    p.rpt(body_len=2, count=16)
    p.insn(tx="TSR", ss="L1_0", dly=dly)
    p.insn(ss="L1_1", dly=dly)
    p.jnz_y("wloop", ss="L1_0", dly=1)
    p.halt(ss="L1_0")
    return p


def _build_rx_clocked_vliw(origin: int = 0) -> V02Asm:
    """Continuous 16-bit autopush RX sampling lane0 on lane1 rising edge."""
    p = V02Asm(origin=origin)
    p.label("rx")
    p.wait("EDGE_RISE", 1, rx="SAMP_L0")
    p.jmp("rx")
    return p


def _fmt_writes_verilog(writes: List[Tuple[int, int]], indent: str = "    ") -> str:
    """Emit Host SPI writes, coalescing contiguous addresses into native 0x02 bursts."""
    lines: List[str] = []
    i, n = 0, len(writes)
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


# =============================================================================
# 4-Scenario Full-Interconnect + Per-Bit SRAM Verilog Testbench Generator
# =============================================================================
def generate_full_interconnect_tb(
    out_tb_path: Path,
    flop_paths: List[str],
    is_gl: bool = True,
) -> None:
    """Generate a self-checking Verilog-2005 testbench covering S1..S4 with 64-bit
    per-bit SRAM timing probes, live wire capture, and TCAM pin-to-pin delay measurement.
    """
    # S2: SRAM-to-Pin Burst (4 words exercising all 16 bits 0->1 and 1->0 twice)
    s2_payload = [0x0000, 0xFFFF, 0xA55A, 0x5AA5]
    s2_tx_vliw = _build_tx_pull_clocked_vliw(len(s2_payload), origin=0, dly=1).to_u16_words()
    s2_rx_vliw = _build_rx_clocked_vliw(origin=0).to_u16_words()

    tdm_cfg2, w0_2, w1_2 = D.pack_wheel([0, 1])

    s2_writes: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)),
        (D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)),
        (D.csr_addr(D.EXT2_DMA_CTRL), 0x0002),
        (D.csr_addr(D.EXT2_DMA1_CTRL), 0x0002),
    ]
    for pin in range(6):
        s2_writes.append((D.csr_addr(D.PINSEL_BASE + pin), 0))
    s2_writes += [
        (D.csr_addr(D.TDM_WHEEL0), w0_2),
        (D.csr_addr(D.TDM_WHEEL1), w1_2),
        (D.csr_addr(D.TDM_CFG), tdm_cfg2),
        (D.thr_csr(0, D.T_CTRL), 0x0018),
        (D.thr_csr(1, D.T_CTRL), 0x0018),
    ]
    for idx, w in enumerate(s2_tx_vliw):
        s2_writes.append((D.code_addr_lo(0, 0) + idx, w))
    for idx, w in enumerate(s2_rx_vliw):
        s2_writes.append((D.code_addr_lo(1, 0) + idx, w))
    # Source payload at SRAM #3 0x040..0x043 (+ adjacent 0x044) and cleared RX dest 0x050..0x054
    for idx, w in enumerate(s2_payload):
        s2_writes.append((D.BE_SRAM_BASE + 0x040 + idx, w))
    s2_writes.append((D.BE_SRAM_BASE + 0x040 + len(s2_payload), 0x0000))
    for idx in range(len(s2_payload) + 1):
        s2_writes.append((D.BE_SRAM_BASE + 0x050 + idx, 0x0000))
    # Pre-init LA SRAM #4 prefetch words
    for idx in range(4):
        s2_writes.append((D.LA_SRAM_BASE + idx, 0x0000))
    s2_writes += [
        # T0 TX: 16-bit MSB-first, explicit PULL (autopull=0), lane0/1 OE=1
        (D.thr_csr(0, D.T_PC_CFG), 0x0000),
        (D.thr_csr(0, D.T_DIV), 0x0000),
        (D.thr_csr(0, D.T_SHIFT), 0x000F),
        (D.thr_csr(0, D.T_LANECFG), 0x0300),
        (D.thr_csr(0, D.T_LANEIN0), 0x0000),
        (D.thr_csr(0, D.T_LANEIN1), 0x0000),
        # T1 RX: 16-bit MSB-first, autopush=1, L0=uio[4], L1=uio[5]
        (D.thr_csr(1, D.T_PC_CFG), 0x0000),
        (D.thr_csr(1, D.T_DIV), 0x0000),
        (D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10)),
        (D.thr_csr(1, D.T_LANECFG), 0x0000),
        (D.thr_csr(1, D.T_LANEIN0), (5 << 8) | 4),
        (D.thr_csr(1, D.T_LANEIN1), 0x0000),
        # Crossbar PINSEL: uio[4]=T0 L0 (data), uio[5]=T0 L1 (clk)
        (D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 0, 0)),
        (D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 0, 1)),
        # DMA CH0 (SRAM #3 -> T0 TX) & CH1 (T1 RX -> SRAM #3)
        (D.csr_addr(D.EXT2_DMA_BASE), 0x0040),
        (D.csr_addr(D.EXT2_DMA_LEN), len(s2_payload)),
        (D.csr_addr(D.EXT2_DMA1_BASE), 0x0050),
        (D.csr_addr(D.EXT2_DMA1_LEN), len(s2_payload)),
        # Arm RLE Logic Analyzer in SRAM #4
        (D.csr_addr(D.LA_CTRL), 0x0001),
        (D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (0 << 3)),
        (D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3)),
    ]

    # S3: TX TXN_UNDO at the exact 4-word FIFO boundary
    # 8 words total: 2 pre-HOLD words + 6 post-HOLD words.
    # After 2 pre-HOLD words finish and T0 halts, DMA CH0 autonomously fills the
    # 4-word TX FIFO (words 2,3,4,5) + 1 skid word (word 6), putting cur_addr at 0x087
    # and TX FIFO full (4 words, exact 4-word boundary!).
    # We issue TXN_HOLD, overwrite SRAM words 2 & 3 with fresh values (0x33A5, 0x445A)
    # while stale (0x3333, 0x4444) sit in the TX FIFO, issue TXN_UNDO (1-cycle rollback +
    # synchronous FIFO flush), verify cur_addr==0x082 & txf_empty==1, then START|TXN_RESUME!
    s3_init_payload = [0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666, 0x7777, 0x8888]
    s3_tx_pre = _build_tx_pull_clocked_vliw(2, origin=0, dly=1).to_u16_words()
    s3_tx_post = _build_tx_pull_clocked_vliw(6, origin=32, dly=1).to_u16_words()

    s3_writes: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)),
        (D.csr_addr(D.EXT2_DMA_CTRL), 0x0002),
        (D.csr_addr(D.EXT2_DMA1_CTRL), 0x0002),
        (D.thr_csr(0, D.T_CTRL), 0x0018),
        (D.thr_csr(1, D.T_CTRL), 0x0018),
    ]
    for idx, w in enumerate(s3_tx_pre):
        s3_writes.append((D.code_addr_lo(0, 0) + idx, w))
    for idx, w in enumerate(s3_tx_post):
        s3_writes.append((D.code_addr_lo(0, 32) + idx, w))
    for idx, w in enumerate(s3_init_payload):
        s3_writes.append((D.BE_SRAM_BASE + 0x080 + idx, w))
    s3_writes.append((D.BE_SRAM_BASE + 0x080 + len(s3_init_payload), 0x0000))
    for idx in range(len(s3_init_payload) + 1):
        s3_writes.append((D.BE_SRAM_BASE + 0x090 + idx, 0x0000))
    s3_writes += [
        (D.thr_csr(0, D.T_PC_CFG), 0x0000),
        (D.thr_csr(1, D.T_PC_CFG), 0x0000),
        (D.csr_addr(D.EXT2_DMA_BASE), 0x0080),
        (D.csr_addr(D.EXT2_DMA_LEN), len(s3_init_payload)),
        (D.csr_addr(D.EXT2_DMA1_BASE), 0x0090),
        (D.csr_addr(D.EXT2_DMA1_LEN), len(s3_init_payload)),
        # Start RX DMA + TX DMA (T1 RX code & PINSEL 4..5 already configured from S2!)
        (D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3)),
        (D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (0 << 3)),
    ]

    # S4: 6-Rule TCAM Hardware Reflex Override (all 6 rules armed; Rule 5 fires on uio[3] falling edge!)
    tcam_t0 = V02Asm()
    tcam_t0.label("tx_loop")
    tcam_t0.insn(tx="C1", oe="L0_DRV")
    tcam_t0.jmp("tx_loop")
    tcam_t0.label("arb_lost")
    tcam_t0.halt(oe="L0_HIZ")
    tcam_t0_u16 = tcam_t0.to_u16_words()
    tcam_trap_pc = tcam_t0.labels["arb_lost"]

    s4_writes: List[Tuple[int, int]] = [
        (D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)),
        (D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)),
        (D.csr_addr(D.PINSEL_BASE + 4), 0),
        (D.csr_addr(D.PINSEL_BASE + 5), 0),
        (D.thr_csr(0, D.T_CTRL), 0x0018),
    ]
    for idx, w in enumerate(tcam_t0_u16):
        s4_writes.append((D.code_addr_lo(0, 0) + idx, w))
    s4_writes += [
        (D.thr_csr(0, D.T_PC_CFG), (tcam_trap_pc << 8) | 0),
        (D.thr_csr(0, D.T_DIV), 0),
        (D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4)),  # L0 OE=1, OUT=1
        (D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0)),
    ]
    # Arm all 6 TCAM rules (0..4 non-matching guards in states 1..3 / other pins; Rule 5 matches state==0 & prev_uio[3]==1 & uio_s2[3]==0!)
    guard_rules = [
        (0, (1 << 12) | (0 << 3), (3 << 12) | (1 << 3), D.pack_tcam_act(pin=1, drv_en=1, out_val=0, oe_val=1, en=1)),
        (1, (2 << 12) | (0 << 3), (3 << 12) | (1 << 3), D.pack_tcam_act(pin=1, drv_en=1, out_val=0, oe_val=1, en=1)),
        (2, (3 << 12) | (0 << 3), (3 << 12) | (1 << 3), D.pack_tcam_act(pin=1, drv_en=1, out_val=0, oe_val=1, en=1)),
        (3, (0 << 12) | (0 << 2), (3 << 12) | (1 << 2), D.pack_tcam_act(pin=2, drv_en=1, out_val=0, oe_val=1, en=1)),
        (4, (0 << 12) | (0 << 1), (3 << 12) | (1 << 1), D.pack_tcam_act(pin=2, drv_en=1, out_val=0, oe_val=1, en=1)),
        (
            5,
            (0 << 12) | (1 << (6 + 3)) | (0 << 3),
            (3 << 12) | (1 << (6 + 3)) | (1 << 3),
            D.pack_tcam_act(
                pin=0, drv_en=1, out_val=0, oe_val=0, hold=1, next_state=1, upd_state=1,
                trap_en=1, trap_tid=0, cap_ts=1, en=1,
            ),
        ),
    ]
    for r_idx, r_val, r_mask, r_act in guard_rules:
        s4_writes.append((D.tcam_csr(r_idx, 0), r_val))
        s4_writes.append((D.tcam_csr(r_idx, 1), r_mask))
        s4_writes.append((D.tcam_csr(r_idx, 2), r_act))
    s4_writes.append((D.csr_addr(D.TCAM_CTRL), 0x0009))  # en=1, set_state=1, state=0

    # Randomized FF power-up task for ALL 4,283 real IHP dfrbpq flops
    def gen_randinit_task(seed: int, task_name: str) -> str:
        if not is_gl or not flop_paths:
            return f"  task {task_name}; begin repeat (2) @(negedge clk); end endtask\n"
        rng = random.Random(seed)
        forces = [f"      force user_project.{fp}.Q = 1'b{rng.getrandbits(1)};" for fp in flop_paths]
        releases = [f"      release user_project.{fp}.Q;" for fp in flop_paths]
        return (
            f"  task {task_name};\n    begin\n"
            + "\n".join(forces)
            + "\n      repeat (2) @(negedge clk);\n"
            + "\n".join(releases)
            + "\n    end\n  endtask\n"
        )

    # 64-bit Per-Bit SRAM A_DOUT_0..A_DOUT_15 timing probes across all 4 SRAM macros!
    sram_probe_decls: List[str] = []
    sram_probe_prints: List[str] = []
    if is_gl:
        sram_probe_decls.append("  integer sram_probe_en = 0;")
        for m_idx, mname in enumerate(SRAM_MACROS):
            sram_probe_decls.append(f"  realtime sram_clk_t_{m_idx} = 0.0;")
            sram_probe_decls.append(f"  realtime sram_rise_{m_idx} [0:15];")
            sram_probe_decls.append(f"  realtime sram_fall_{m_idx} [0:15];")
            sram_probe_decls.append(f"  integer  sram_rcnt_{m_idx} [0:15];")
            sram_probe_decls.append(f"  integer  sram_fcnt_{m_idx} [0:15];")
            sram_probe_decls.append(
                f"  always @(posedge user_project.{mname}.A_CLK) sram_clk_t_{m_idx} = $realtime;"
            )
            for b in range(16):
                sram_probe_decls.append(
                    f"  always @(posedge user_project.{mname}.A_DOUT_{b}) begin : p_r_{m_idx}_{b}\n"
                    f"    realtime dt;\n"
                    f"    if (sram_probe_en && (user_project.{mname}.A_DOUT_{b} === 1'b1)) begin\n"
                    f"      dt = $realtime - sram_clk_t_{m_idx};\n"
                    f"      if (dt > 0.1 && dt < PERIOD) begin\n"
                    f"        sram_rise_{m_idx}[{b}] = dt;\n"
                    f"        sram_rcnt_{m_idx}[{b}] = sram_rcnt_{m_idx}[{b}] + 1;\n"
                    f"      end\n"
                    f"    end\n"
                    f"  end"
                )
                sram_probe_decls.append(
                    f"  always @(negedge user_project.{mname}.A_DOUT_{b}) begin : p_f_{m_idx}_{b}\n"
                    f"    realtime dt;\n"
                    f"    if (sram_probe_en && (user_project.{mname}.A_DOUT_{b} === 1'b0)) begin\n"
                    f"      dt = $realtime - sram_clk_t_{m_idx};\n"
                    f"      if (dt > 0.1 && dt < PERIOD) begin\n"
                    f"        sram_fall_{m_idx}[{b}] = dt;\n"
                    f"        sram_fcnt_{m_idx}[{b}] = sram_fcnt_{m_idx}[{b}] + 1;\n"
                    f"      end\n"
                    f"    end\n"
                    f"  end"
                )
            for b in range(16):
                sram_probe_prints.append(
                    f'    $display("SRAM_BIT macro={mname} bit={b} rise_ns=%.3f fall_ns=%.3f rcnt=%0d fcnt=%0d", '
                    f"sram_rise_{m_idx}[{b}], sram_fall_{m_idx}[{b}], sram_rcnt_{m_idx}[{b}], sram_fcnt_{m_idx}[{b}]);"
                )
        sram_init_loop = "\n".join(
            f"    for (bi = 0; bi < 16; bi = bi + 1) begin "
            f"sram_rise_{m_idx}[bi] = 0.0; sram_fall_{m_idx}[bi] = 0.0; "
            f"sram_rcnt_{m_idx}[bi] = 0; sram_fcnt_{m_idx}[bi] = 0; end"
            for m_idx in range(len(SRAM_MACROS))
        )
    else:
        sram_probe_decls.append("  integer sram_probe_en = 0;")
        sram_init_loop = ""

    sdf_call = (
        '    $sdf_annotate(`SDF_PATH, user_project);\n    $display("SDF_ANNOTATED_OK");\n    $fflush;'
        if is_gl
        else '    $display("RTL_NO_SDF");\n    $fflush;'
    )

    tb_v = f"""`timescale 1ns/1ps
module tb_sdf_full_ic;
  parameter real PERIOD = 16.667;

  reg        clk = 1'b0;
  reg        rst_n = 1'b0;
  reg        ena = 1'b1;
  reg  [7:0] ui_in = 8'h40;       // Host SPI CSN=1 (bit 6)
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
  // Cycle-by-Cycle X/Z Leakage Watchdog
  // =========================================================================
  integer rst_settle = 0;
  integer cycles_checked = 0;
  integer x_leak_cycles = 0;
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
    end
  end

  // =========================================================================
  // Picosecond Arrival-Time Probes (MISO, UIO, 64 Per-Bit SRAM A_DOUT_0..15)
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

{chr(10).join(sram_probe_decls)}

  // =========================================================================
  // Live External Wire Serial Monitor on uio[4] (DATA) / uio[5] (CLK)
  // =========================================================================
  integer wire_mon_en = 0;
  integer wire_bit_cnt = 0;
  integer wire_word_cnt = 0;
  reg [15:0] wire_shift = 16'h0000;
  reg [15:0] wire_words [0:15];

  always @(posedge uio_in[5]) begin
    if (wire_mon_en) begin
      wire_shift = {{wire_shift[14:0], uio_in[4]}};
      wire_bit_cnt = wire_bit_cnt + 1;
      if (wire_bit_cnt == 16) begin
        if (wire_word_cnt < 16)
          wire_words[wire_word_cnt] = wire_shift;
        wire_word_cnt = wire_word_cnt + 1;
        wire_bit_cnt = 0;
      end
    end
  end

  // =========================================================================
  // Host SPI Master Tasks (Mode 0, 12 MHz SCLK = 3 low / 2 high clk, 0x02/0x03 burst)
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
        repeat (2) @(negedge clk);
        ui_in[7] = 1'b0;
      end
    end
  endtask

  task spi_write16(input [15:0] addr, input [15:0] val);
    reg [7:0] dmy;
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(negedge clk);
      spi_byte(8'h02, dmy);
      spi_byte(addr[15:8], dmy);
      spi_byte(addr[7:0], dmy);
      spi_byte(val[15:8], dmy);
      spi_byte(val[7:0], dmy);
      repeat (2) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(negedge clk);
    end
  endtask

  task spi_burst_begin(input [15:0] addr);
    reg [7:0] dmy;
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(negedge clk);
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
      repeat (2) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(negedge clk);
    end
  endtask

  task spi_read_burst_begin(input [15:0] addr);
    reg [7:0] dmy;
    begin
      ui_in[6] = 1'b0;
      repeat (2) @(negedge clk);
      spi_byte(8'h03, dmy);
      spi_byte(addr[15:8], dmy);
      spi_byte(addr[7:0], dmy);
      spi_byte(8'h00, dmy);
    end
  endtask

  task spi_read_burst_word(output [15:0] val);
    reg [7:0] hi, lo;
    begin
      spi_byte(8'h00, hi);
      spi_byte(8'h00, lo);
      val = {{hi, lo}};
    end
  endtask

  task spi_read_burst_end;
    begin
      repeat (2) @(negedge clk);
      ui_in[6] = 1'b1;
      repeat (2) @(negedge clk);
    end
  endtask

  task spi_read16(input [15:0] addr, output [15:0] val);
    begin
      spi_read_burst_begin(addr);
      spi_read_burst_word(val);
      spi_read_burst_end();
    end
  endtask

  // Randomized FF power-up task (all {len(flop_paths)} post-layout dfrbpq flops)
{gen_randinit_task(42, "randinit_seed42")}

  // =========================================================================
  // Main 4-Scenario Full-Interconnect Verification Sequence
  // =========================================================================
  integer bi, k;
  integer s1_pass, s2_pass, s3_pass, s4_pass;
  reg [15:0] id_val, r_be0, r_be1, r_be2, r_be3;
  reg [15:0] r_lo0, r_lo1, r_lo2, r_lo3;
  reg [15:0] r_hi0, r_hi1, r_hi2, r_hi3;
  reg [15:0] r_la0, r_la1, r_la2, r_la3;
  reg [15:0] s2_rx [0:3];
  reg [15:0] s2_la_stat, s2_la_w0;
  integer    s2_wire_ok, s2_rx_ok;
  reg [15:0] s3_t0_ctrl, s3_dma_cur_pre, s3_dma_stat_pre;
  reg [15:0] s3_dma_stat_hold, s3_dma_stat_undo, s3_dma_cur_undo, s3_t0_stat_undo;
  reg [15:0] s3_dma_stat_end, s3_rx [0:7];
  integer    s3_wire_ok, s3_rx_ok, s3_boundary_ok;
  reg [15:0] s4_tcam_stat, s4_t0_ctrl;
  realtime   t_tcam_stim, t_tcam_resp, tcam_pin_to_pin_ns, tcam_clk_to_pin_ns;
  integer    s4_reflex_seen;

  initial begin
{sdf_call}
{sram_init_loop}
    s1_pass = 0; s2_pass = 0; s3_pass = 0; s4_pass = 0;
    tcam_pin_to_pin_ns = 0.0;
    tcam_clk_to_pin_ns = 0.0;

    // -----------------------------------------------------------------------
    // S1: Synchronous rst_n Release & Clean Cold-Boot (4,283 Flops Randomized)
    //     + All 4 SRAM Macros Full 16-Bit 0->1 & 1->0 Per-Bit Delay Capture
    // -----------------------------------------------------------------------
    rst_n = 1'b0;
    ui_in = 8'h40;
    uio_ext_low = 8'h00;
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    randinit_seed42();
    repeat (12) @(posedge clk);
    @(negedge clk);
    rst_n = 1'b1;
    repeat (10) @(posedge clk);
    measuring = 1;

    spi_read16(16'h{D.csr_addr(D.G_ID):04x}, id_val);

    // Pre-write 0x0000, 0xFFFF, 0x0000, pattern, 0x0000 to all 4 SRAM macros
    spi_burst_begin(16'h{D.BE_SRAM_BASE + 0x010:04x});
    spi_burst_word(16'h0000);
    spi_burst_word(16'hFFFF);
    spi_burst_word(16'h0000);
    spi_burst_word(16'hA55A);
    spi_burst_word(16'h0000);
    spi_burst_end();

    spi_burst_begin(16'h{D.code_addr_lo(0, 0):04x});
    spi_burst_word(16'h0000); // lo[0]
    spi_burst_word(16'h0000); // hi[0]
    spi_burst_word(16'hFFFF); // lo[1]
    spi_burst_word(16'hFFFF); // hi[1]
    spi_burst_word(16'h0000); // lo[2]
    spi_burst_word(16'h0000); // hi[2]
    spi_burst_word(16'h1234); // lo[3]
    spi_burst_word(16'hDEAD); // hi[3]
    spi_burst_word(16'h0000); // lo[4]
    spi_burst_word(16'h0000); // hi[4]
    spi_burst_end();

    spi_burst_begin(16'h{D.LA_SRAM_BASE + 0x010:04x});
    spi_burst_word(16'h0000);
    spi_burst_word(16'hFFFF);
    spi_burst_word(16'h0000);
    spi_burst_word(16'hCAFE);
    spi_burst_word(16'h0000);
    spi_burst_end();

    // Native 0x03 burst reads: burst_begin primes 0x0000 onto A_DOUT during the dummy byte;
    // enabling sram_probe_en right before reading word 0 captures the prefetch of 0xFFFF (all 16
    // bits 0->1) and 0x0000 (all 16 bits 1->0) across all 4 SRAM macros (64/64 bits)!
    spi_read_burst_begin(16'h{D.BE_SRAM_BASE + 0x010:04x});
    sram_probe_en = 1;
    spi_read_burst_word(r_be0);
    spi_read_burst_word(r_be1);
    spi_read_burst_word(r_be2);
    spi_read_burst_word(r_be3);
    spi_read_burst_end();
    sram_probe_en = 0;

    spi_read_burst_begin(16'h{D.code_addr_lo(0, 0):04x});
    spi_read_burst_word(r_lo0); // primes hi[0]=0x0000 during r_lo0; lo[0]=0x0000 already primed in burst_begin
    sram_probe_en = 1;
    spi_read_burst_word(r_hi0); // prefetches lo[1]=0xFFFF (all 16 bits 0->1 on code_sram_lo!)
    spi_read_burst_word(r_lo1); // prefetches hi[1]=0xFFFF (all 16 bits 0->1 on code_sram_hi!)
    spi_read_burst_word(r_hi1); // prefetches lo[2]=0x0000 (all 16 bits 1->0 on code_sram_lo!)
    spi_read_burst_word(r_lo2); // prefetches hi[2]=0x0000 (all 16 bits 1->0 on code_sram_hi!)
    spi_read_burst_word(r_hi2);
    spi_read_burst_word(r_lo3);
    spi_read_burst_word(r_hi3);
    spi_read_burst_end();
    sram_probe_en = 0;

    spi_read_burst_begin(16'h{D.LA_SRAM_BASE + 0x010:04x});
    sram_probe_en = 1;
    spi_read_burst_word(r_la0);
    spi_read_burst_word(r_la1);
    spi_read_burst_word(r_la2);
    spi_read_burst_word(r_la3);
    spi_read_burst_end();
    sram_probe_en = 0;

    if ((id_val === 16'h{D.CHIP_ID:04x}) &&
        (r_be0 === 16'h0000) && (r_be1 === 16'hFFFF) && (r_be2 === 16'h0000) && (r_be3 === 16'hA55A) &&
        (r_lo0 === 16'h0000) && (r_lo1 === 16'hFFFF) && (r_lo2 === 16'h0000) && (r_lo3 === 16'h1234) &&
        (r_hi0 === 16'h0000) && (r_hi1 === 16'hFFFF) && (r_hi2 === 16'h0000) && (r_hi3 === 16'hDEAD) &&
        (r_la0 === 16'h0000) && (r_la1 === 16'hFFFF) && (r_la2 === 16'h0000) && (r_la3 === 16'hCAFE) &&
        (x_leak_cycles == 0))
      s1_pass = 1;
    $display("TEST S1_COLD_BOOT_RANDINIT pass=%0d id=0x%04x be=0x%04x lo=0x%04x hi=0x%04x la=0x%04x x_leak=%0d",
      s1_pass, id_val, r_be3, r_lo3, r_hi3, r_la3, x_leak_cycles);
    $fflush;

    // -----------------------------------------------------------------------
    // S2: SRAM-to-Pin Burst (All 4 SRAMs Active + DMA SRAM #3 -> TX FIFO -> uio)
    // -----------------------------------------------------------------------
{_fmt_writes_verilog(s2_writes)}
    wire_bit_cnt = 0;
    wire_word_cnt = 0;
    wire_shift = 16'h0000;
    wire_mon_en = 1;
    // Start T0 (TX) & T1 (RX) simultaneously while DMA CH0/CH1 & LA SRAM #4 run
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    repeat (900) @(posedge clk);
    wire_mon_en = 0;

    spi_write16(16'h{D.csr_addr(D.LA_CTRL):04x}, 16'h0002); // stop & flush LA
    repeat (8) @(posedge clk);
    spi_read16(16'h{D.csr_addr(D.LA_STAT):04x}, s2_la_stat);
    spi_read16(16'h{D.LA_SRAM_BASE:04x}, s2_la_w0);
    spi_read_burst_begin(16'h{D.BE_SRAM_BASE + 0x050:04x});
    for (k = 0; k < 4; k = k + 1)
      spi_read_burst_word(s2_rx[k]);
    spi_read_burst_end();
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);

    s2_wire_ok = (wire_word_cnt == 4) &&
      (wire_words[0] === 16'h0000) && (wire_words[1] === 16'hFFFF) &&
      (wire_words[2] === 16'hA55A) && (wire_words[3] === 16'h5AA5);
    s2_rx_ok =
      (s2_rx[0] === 16'h0000) && (s2_rx[1] === 16'hFFFF) &&
      (s2_rx[2] === 16'hA55A) && (s2_rx[3] === 16'h5AA5);
    if (s2_wire_ok && s2_rx_ok && ((s2_la_stat & 16'h03FF) > 16'd0) && ((^s2_la_w0) !== 1'bx))
      s2_pass = 1;
    $display("TEST S2_SRAM_TO_PIN_BURST pass=%0d wire_cnt=%0d wire_ok=%0d rx_ok=%0d la_stat=0x%04x w0=0x%04x w2=0x%04x w3=0x%04x",
      s2_pass, wire_word_cnt, s2_wire_ok, s2_rx_ok, s2_la_stat, wire_words[0], wire_words[2], wire_words[3]);
    $fflush;

    // -----------------------------------------------------------------------
    // S3: Live TX TXN_UNDO at 4-Word FIFO Boundary (HOLD -> SRAM Mutate -> UNDO -> RESUME)
    // -----------------------------------------------------------------------
{_fmt_writes_verilog(s3_writes)}
    wire_bit_cnt = 0;
    wire_word_cnt = 0;
    wire_shift = 16'h0000;
    wire_mon_en = 1;
    // Start T1 (RX) and T0 (TX pre-chunk: 2 words then HALT)
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0003);
    // Wait for T0 to transmit 2 pre-HOLD words and halt while DMA CH0 fills TX FIFO to 4 words + skid!
    repeat (500) @(posedge clk);

    spi_read16(16'h{D.thr_csr(0, D.T_CTRL):04x}, s3_t0_ctrl);
    spi_read_burst_begin(16'h{D.csr_addr(D.EXT2_DMA_STAT):04x});
    spi_read_burst_word(s3_dma_stat_pre);
    spi_read_burst_word(s3_dma_cur_pre);
    spi_read_burst_end();

    // 1. Issue TXN_HOLD at exact 4-word TX FIFO boundary (txf_full=1, words_done=6, cur_addr=0x087)
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_CTRL):04x}, 16'h{D.EXT2_DMA_TXN_HOLD:04x});
    spi_read16(16'h{D.csr_addr(D.EXT2_DMA_STAT):04x}, s3_dma_stat_hold);

    // 2. Overwrite SRAM #3 words 0x082 & 0x083 while stale 0x3333 & 0x4444 sit inside TX FIFO!
    spi_burst_begin(16'h{D.BE_SRAM_BASE + 0x082:04x});
    spi_burst_word(16'h33A5);
    spi_burst_word(16'h445A);
    spi_burst_end();

    // 3. Issue TXN_UNDO -> atomic 1-cycle rollback of cur_addr to 0x082 + synchronous TX FIFO flush!
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_CTRL):04x}, 16'h{D.EXT2_DMA_TXN_UNDO:04x});
    spi_read_burst_begin(16'h{D.csr_addr(D.EXT2_DMA_STAT):04x});
    spi_read_burst_word(s3_dma_stat_undo);
    spi_read_burst_word(s3_dma_cur_undo);
    spi_read_burst_end();
    spi_read16(16'h{D.thr_csr(0, D.T_CTRL):04x}, s3_t0_stat_undo);

    // 4. Issue START | TXN_RESUME and start T0 at origin=32 (6 post-HOLD words)!
    spi_write16(16'h{D.csr_addr(D.EXT2_DMA_CTRL):04x}, 16'h{(1 << 0) | D.EXT2_DMA_TXN_RESUME:04x});
    spi_write16(16'h{D.thr_csr(0, D.T_PC_CFG):04x}, 16'h0020);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001);
    repeat (1300) @(posedge clk);
    wire_mon_en = 0;

    spi_read16(16'h{D.csr_addr(D.EXT2_DMA_STAT):04x}, s3_dma_stat_end);
    spi_read_burst_begin(16'h{D.BE_SRAM_BASE + 0x090:04x});
    for (k = 0; k < 8; k = k + 1)
      spi_read_burst_word(s3_rx[k]);
    spi_read_burst_end();
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);

    s3_boundary_ok =
      ((s3_t0_ctrl & 16'h000E) === 16'h000A) &&          // T0 halted=1, txf_empty=0, txf_full=1 (exact 4-word boundary!)
      ((s3_dma_stat_pre & 16'h03FF) === 16'd6) &&        // 2 sent + 4 queued in TX FIFO = 6 words_done
      (s3_dma_cur_pre === 16'h0087) &&                   // + 1 word in skid = 7 issued (0x080 + 7)
      ((s3_dma_stat_hold & 16'h1000) !== 16'h0000) &&    // TXN_HELD asserted
      ((s3_dma_stat_undo & 16'h0800) !== 16'h0000) &&    // TXN_UNDONE asserted
      ((s3_dma_stat_undo & 16'h03FF) === 16'd2) &&       // words_done rolled back from 6 -> 2!
      (s3_dma_cur_undo === 16'h0082) &&                  // cur_addr rolled back across 4-word FIFO + skid to 0x082!
      ((s3_t0_stat_undo & 16'h000E) === 16'h0006) &&     // halted=1, txf_empty=1, txf_full=0 (1-cycle FIFO flush!)
      ((s3_dma_stat_end & 16'h43FF) === 16'h4008);       // done=1, words_done=8
    s3_wire_ok = (wire_word_cnt == 8) &&
      (wire_words[0] === 16'h1111) && (wire_words[1] === 16'h2222) &&
      (wire_words[2] === 16'h33A5) && (wire_words[3] === 16'h445A) &&
      (wire_words[4] === 16'h5555) && (wire_words[5] === 16'h6666) &&
      (wire_words[6] === 16'h7777) && (wire_words[7] === 16'h8888);
    s3_rx_ok =
      (s3_rx[0] === 16'h1111) && (s3_rx[1] === 16'h2222) &&
      (s3_rx[2] === 16'h33A5) && (s3_rx[3] === 16'h445A) &&
      (s3_rx[4] === 16'h5555) && (s3_rx[5] === 16'h6666) &&
      (s3_rx[6] === 16'h7777) && (s3_rx[7] === 16'h8888);
    if (s3_boundary_ok && s3_wire_ok && s3_rx_ok)
      s3_pass = 1;
    $display("TEST S3_TX_TXN_UNDO_FIFO_BOUNDARY pass=%0d boundary_ok=%0d wire_ok=%0d rx_ok=%0d pre_txf_full=%0d pre_wdone=%0d pre_cur=0x%04x undo_cur=0x%04x undo_wdone=%0d undo_txf_empty=%0d end_stat=0x%04x w2=0x%04x w3=0x%04x",
      s3_pass, s3_boundary_ok, s3_wire_ok, s3_rx_ok,
      ((s3_t0_ctrl >> 3) & 16'h1), (s3_dma_stat_pre & 16'h03FF), s3_dma_cur_pre,
      s3_dma_cur_undo, (s3_dma_stat_undo & 16'h03FF), ((s3_t0_stat_undo >> 2) & 16'h1),
      s3_dma_stat_end, s3_rx[2], s3_rx[3]);
    $fflush;

    // -----------------------------------------------------------------------
    // S4: 6-Rule TCAM Hardware Reflex Override + Exact Pin-to-Pin Delay
    // -----------------------------------------------------------------------
    uio_ext_oe  = 8'h08; // Drive uio[3] = 1 (recessive)
    uio_ext_val = 8'h08;
{_fmt_writes_verilog(s4_writes)}
    // Start T0 driving uio[0] = 1 (OE=1)
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h0001);
    repeat (25) @(posedge clk);

    // Trigger external falling edge on uio[3] cleanly on negedge clk and measure exact pin-to-pin delay!
    s4_reflex_seen = 0;
    @(negedge clk);
    t_tcam_stim = $realtime;
    uio_ext_val = 8'h00;

    fork : tcam_wait_blk
      begin
        @(negedge uio_oe[0]);
        t_tcam_resp = $realtime;
        tcam_pin_to_pin_ns = t_tcam_resp - t_tcam_stim;
        tcam_clk_to_pin_ns = t_tcam_resp - last_clk_edge;
        s4_reflex_seen = 1;
        disable tcam_wait_blk;
      end
      begin
        repeat (16) @(posedge clk);
        disable tcam_wait_blk;
      end
    join

    repeat (10) @(posedge clk);
    uio_ext_oe  = 8'h00;
    uio_ext_val = 8'h00;
    spi_read16(16'h{D.csr_addr(D.TCAM_STAT):04x}, s4_tcam_stat);
    spi_read16(16'h{D.thr_csr(0, D.T_CTRL):04x}, s4_t0_ctrl);
    spi_write16(16'h{D.csr_addr(D.G_CTRL):04x}, 16'h02F0);

    // Rule 5 hit bit = 1<<5 (0x0020), T0 trapped+halted (0x0082)
    if (s4_reflex_seen && ((s4_tcam_stat & 16'h0020) !== 16'h0000) &&
        ((s4_t0_ctrl & 16'h0083) === 16'h0082) && (uio_oe[0] === 1'b0))
      s4_pass = 1;
    $display("TEST S4_TCAM_6RULE_REFLEX pass=%0d seen=%0d pin_to_pin_ns=%.3f clk_to_pin_ns=%.3f tcam_stat=0x%04x t0_ctrl=0x%04x",
      s4_pass, s4_reflex_seen, tcam_pin_to_pin_ns, tcam_clk_to_pin_ns, s4_tcam_stat, s4_t0_ctrl);
    $fflush;

    // Emit all 64 per-bit SRAM measurements (4 macros x 16 bits)
{chr(10).join(sram_probe_prints)}

    $display("SUMMARY period_ns=%.3f pass_count=%0d total_tests=4 cycles_checked=%0d x_leak_cycles=%0d miso_edges=%0d miso_min_ns=%.3f miso_max_ns=%.3f miso_avg_ns=%.3f uio_edges=%0d uio_min_ns=%.3f uio_max_ns=%.3f uio_avg_ns=%.3f tcam_pin_to_pin_ns=%.3f tcam_clk_to_pin_ns=%.3f",
      PERIOD,
      (s1_pass + s2_pass + s3_pass + s4_pass),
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
      tcam_pin_to_pin_ns,
      tcam_clk_to_pin_ns
    );
    $fflush;
    $finish;
  end
endmodule
"""
    out_tb_path.write_text(tb_v)


# =============================================================================
# Compilation, Execution, and Output Parsing
# =============================================================================
def _parse_sim_output(stdout: str, stderr: str) -> Dict:
    sdf_errors = [l for l in stdout.splitlines() if "SDF ERROR" in l]
    sdf_warnings = [l for l in stdout.splitlines() if "SDF WARNING" in l]
    vpi_errors = [l for l in stderr.splitlines() if "VPI error" in l]
    sdf_annotated = any("SDF_ANNOTATED_OK" in l for l in stdout.splitlines())

    tests: Dict[str, Dict] = {}
    sram_bits: Dict[str, Dict[str, List[float]]] = {}
    for line in stdout.splitlines():
        if line.startswith("TEST "):
            toks = line.split()
            tname = toks[1]
            kv = {}
            for t in toks[2:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    kv[k] = v
            tests[tname] = {"passed": kv.get("pass") == "1", "raw": kv}
        elif line.startswith("SRAM_BIT "):
            kv = dict(t.split("=", 1) for t in line.split()[1:] if "=" in t)
            macro = kv["macro"]
            bit = int(kv["bit"])
            entry = sram_bits.setdefault(
                macro,
                {
                    "sim_measured_rise_ns": [0.0] * 16,
                    "sim_measured_fall_ns": [0.0] * 16,
                    "rise_edge_counts": [0] * 16,
                    "fall_edge_counts": [0] * 16,
                },
            )
            entry["sim_measured_rise_ns"][bit] = round(float(kv["rise_ns"]), 3)
            entry["sim_measured_fall_ns"][bit] = round(float(kv["fall_ns"]), 3)
            entry["rise_edge_counts"][bit] = int(kv["rcnt"])
            entry["fall_edge_counts"][bit] = int(kv["fcnt"])

    summary: Dict = {}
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
        "vpi_error_count": len(vpi_errors),
        "sdf_sample_messages": (sdf_errors + sdf_warnings + vpi_errors)[:5],
        "tests": tests,
        "sram_per_bit_measured": sram_bits,
        "summary": summary,
    }


def _verify_sram_per_bit(measured: Dict, sdf_expected: Dict) -> Dict:
    """Compare live simulated per-bit A_DOUT_0..15 delays against extracted SDF across all 4 macros."""
    per_macro: Dict[str, Dict] = {}
    all_distinct = True
    all_matched = True
    all_rise_vals: List[float] = []
    all_fall_vals: List[float] = []

    for macro in SRAM_MACROS:
        sim_m = measured.get(macro, {})
        sdf_m = sdf_expected.get(macro, {})
        sim_r = sim_m.get("sim_measured_rise_ns", [0.0] * 16)
        sim_f = sim_m.get("sim_measured_fall_ns", [0.0] * 16)
        rcnt = sim_m.get("rise_edge_counts", [0] * 16)
        fcnt = sim_m.get("fall_edge_counts", [0] * 16)
        sdf_r = sdf_m.get("rise_ns", [0.0] * 16)
        sdf_f = sdf_m.get("fall_ns", [0.0] * 16)

        all_16_captured = all(c > 0 for c in rcnt) and all(c > 0 for c in fcnt)
        rise_errs_ps = [round(abs(sim_r[b] - sdf_r[b]) * 1000.0, 2) for b in range(16)]
        fall_errs_ps = [round(abs(sim_f[b] - sdf_f[b]) * 1000.0, 2) for b in range(16)]
        max_err_ps = max(rise_errs_ps + fall_errs_ps) if (rise_errs_ps and fall_errs_ps) else 9999.0

        nz_r = [v for v in sim_r if v > 0.0]
        nz_f = [v for v in sim_f if v > 0.0]
        distinct_r = len(set(nz_r))
        distinct_f = len(set(nz_f))
        rise_skew_ps = round((max(nz_r) - min(nz_r)) * 1000.0, 2) if nz_r else 0.0
        fall_skew_ps = round((max(nz_f) - min(nz_f)) * 1000.0, 2) if nz_f else 0.0

        macro_distinct_ok = all_16_captured and distinct_r > 1 and distinct_f > 1 and rise_skew_ps > 0.0
        # 2 ps tolerance accounts for 1ps integer rounding in SDF timescale
        macro_match_ok = all_16_captured and max_err_ps <= 2.5
        if not macro_distinct_ok:
            all_distinct = False
        if not macro_match_ok:
            all_matched = False

        all_rise_vals.extend(nz_r)
        all_fall_vals.extend(nz_f)

        per_macro[macro] = {
            "all_16_bits_captured": all_16_captured,
            "sdf_rise_ns": sdf_r,
            "sim_measured_rise_ns": sim_r,
            "sdf_fall_ns": sdf_f,
            "sim_measured_fall_ns": sim_f,
            "distinct_per_bit_rise_count": distinct_r,
            "distinct_per_bit_fall_count": distinct_f,
            "sim_rise_min_ns": min(nz_r) if nz_r else 0.0,
            "sim_rise_max_ns": max(nz_r) if nz_r else 0.0,
            "sim_rise_skew_ps": rise_skew_ps,
            "sim_fall_min_ns": min(nz_f) if nz_f else 0.0,
            "sim_fall_max_ns": max(nz_f) if nz_f else 0.0,
            "sim_fall_skew_ps": fall_skew_ps,
            "max_sdf_vs_sim_abs_err_ps": max_err_ps,
            "per_bit_distinct_verified": macro_distinct_ok,
            "sdf_to_sim_bit_exact_match": macro_match_ok,
        }

    return {
        "per_macro": per_macro,
        "global_rise_min_ns": min(all_rise_vals) if all_rise_vals else 0.0,
        "global_rise_max_ns": max(all_rise_vals) if all_rise_vals else 0.0,
        "global_rise_mean_ns": round(sum(all_rise_vals) / len(all_rise_vals), 3) if all_rise_vals else 0.0,
        "global_rise_skew_ps": round((max(all_rise_vals) - min(all_rise_vals)) * 1000.0, 2) if all_rise_vals else 0.0,
        "global_fall_min_ns": min(all_fall_vals) if all_fall_vals else 0.0,
        "global_fall_max_ns": max(all_fall_vals) if all_fall_vals else 0.0,
        "global_fall_mean_ns": round(sum(all_fall_vals) / len(all_fall_vals), 3) if all_fall_vals else 0.0,
        "global_fall_skew_ps": round((max(all_fall_vals) - min(all_fall_vals)) * 1000.0, 2) if all_fall_vals else 0.0,
        "all_4_macros_per_bit_distinct_verified": all_distinct,
        "all_64_bits_match_sdf_within_2ps": all_matched,
    }


def run_single_job(
    job_name: str,
    corner: str,
    period_ns: float,
    ivl_bin: str,
    vvp_bin: str,
    ivl_lib: Optional[str],
    pdk_dir: Path,
    sram_wrapper: Path,
    nl_bucketed: Path,
    sdf_path: Path,
    tb_path: Path,
    work_dir: Path,
    sdf_expected: Dict,
    use_cache: bool = False,
) -> Dict:
    tflag = CORNER_SPECS[corner]["tflag"]
    vvp_out = work_dir / f"sim_{job_name}.vvp"
    sram_core = _REPO_ROOT / "test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v"
    cache_file = work_dir / f"job_{job_name}.json"

    if use_cache and cache_file.is_file():
        return json.loads(cache_file.read_text())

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
        f"-Ptb_sdf_full_ic.PERIOD={period_ns:.3f}",
        "-o",
        str(vvp_out),
        str(sram_wrapper),
        str(sram_core),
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

    cmd_run = [vvp_bin]
    if ivl_lib:
        cmd_run += ["-M", ivl_lib]
    cmd_run.append(str(vvp_out))
    t1 = time.time()
    rc_r = subprocess.run(cmd_run, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    sim_s = round(time.time() - t1, 2)

    parsed = _parse_sim_output(rc_r.stdout, rc_r.stderr)
    sram_verif = _verify_sram_per_bit(parsed["sram_per_bit_measured"], sdf_expected)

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
        "sdf_annotated": parsed["sdf_annotated"],
        "sdf_error_count": parsed["sdf_error_count"],
        "sdf_warning_count": parsed["sdf_warning_count"],
        "vpi_error_count": parsed["vpi_error_count"],
        "sdf_sample_messages": parsed["sdf_sample_messages"],
        "tests": parsed["tests"],
        "summary": parsed["summary"],
        "sram_per_bit_verification": sram_verif,
    }
    if rc_r.returncode == 0:
        cache_file.write_text(json.dumps(res, indent=2) + "\n")
    return res


def run_rtl_sanity(work_dir: Path) -> Dict:
    """Fast 2-second RTL validation of all 4 scenarios in the Verilog testbench."""
    work_dir.mkdir(parents=True, exist_ok=True)
    tb_rtl = work_dir / "tb_full_ic_rtl_sanity.v"
    generate_full_interconnect_tb(tb_rtl, flop_paths=[], is_gl=False)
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
    vvp_out = work_dir / "sim_full_ic_rtl.vvp"
    ivl = shutil.which("iverilog") or "iverilog"
    vvp = shutil.which("vvp") or "vvp"
    subprocess.run(
        [ivl, "-g2005", "-DFUNCTIONAL", "-DSIM", f"-I{src_dir}", "-o", str(vvp_out)]
        + [str(f) for f in rtl_files],
        check=True,
    )
    r = subprocess.run([vvp, str(vvp_out)], capture_output=True, text=True, check=True)
    return _parse_sim_output(r.stdout, r.stderr)


# =============================================================================
# Main Suite Orchestrator
# =============================================================================
def run_suite(
    artifact_dir: Optional[str] = None,
    pdk_dir: Optional[str] = None,
    ivl_bin: Optional[str] = None,
    vvp_bin: Optional[str] = None,
    ivl_lib: Optional[str] = None,
    work_dir: Path = Path("/tmp/braavos_sdf_full_ic/run"),
    out_json: Optional[Path] = None,
    workers: int = 2,
    rtl_only: bool = False,
    allow_missing: bool = False,
    use_cache: bool = False,
    jobs_filter: Optional[List[str]] = None,
) -> Tuple[bool, Dict]:
    work_dir.mkdir(parents=True, exist_ok=True)

    if rtl_only:
        res = run_rtl_sanity(work_dir)
        ok = res["summary"].get("pass_count") == 4 and res["summary"].get("x_leak_cycles") == 0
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
        reason = "Missing local full-interconnect SDF prerequisites: " + "; ".join(missing)
        instructions = (
            "Pass --artifact-dir pointing to downloaded CI GDS_logs (containing final/nl and 3-corner final/sdf), "
            "--pdk-dir pointing to IHP sg13cmos5l Verilog stdcell models, and ensure Icarus Verilog >= 13.0 "
            "is available. Pass --allow-missing only if an explicit skip is intended."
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

    ib, vb, lib, ivl_ver = ivl_tuple
    t_start = time.time()

    nl_orig = run_dir / "final/nl/tt_um_lucasew0_braavos_v02.nl.v"
    nl_sha256 = _sha256_file(nl_orig)
    metrics_path = run_dir / "final/metrics.json"
    metrics = json.loads(metrics_path.read_text()) if metrics_path.is_file() else {}
    commit_path = run_dir / "final/commit_id.json"
    commit_meta = json.loads(commit_path.read_text()) if commit_path.is_file() else {}

    sta_ref = {
        cname: {
            "corner_name": spec["subdir"],
            "fmax_mhz": round(metrics.get(f"timing__clock__fmax__corner:{spec['subdir']}", 0.0), 3),
            "setup_ws_ns": round(metrics.get(f"timing__setup__ws__corner:{spec['subdir']}", 0.0), 4),
            "hold_ws_ns": round(metrics.get(f"timing__hold__ws__corner:{spec['subdir']}", 0.0), 4),
            "setup_vios": metrics.get(f"timing__setup_vio__count__corner:{spec['subdir']}"),
            "hold_vios": metrics.get(f"timing__hold_vio__count__corner:{spec['subdir']}"),
        }
        for cname, spec in CORNER_SPECS.items()
    }

    # 1. Emit per-bit SRAM wrapper + 100%-interconnect bucketed netlist + 3 corner SDFs
    sram_wrapper = work_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist_perbit.v"
    write_per_bit_sram_wrapper(sram_wrapper)

    ref_slow_sdf = (
        run_dir / "final/sdf/nom_slow_1p08V_125C/tt_um_lucasew0_braavos_v02__nom_slow_1p08V_125C.sdf"
    )
    nl_bucketed = work_dir / "tt_um_lucasew0_braavos_v02.full_ic.nl.v"
    inst_to_bucket, _top_set, flop_paths, nl_stats = prepare_full_interconnect_netlist(
        nl_orig, ref_slow_sdf, nl_bucketed, bucket_size=200
    )

    sdf_paths: Dict[str, Path] = {}
    sdf_stats: Dict[str, Dict] = {}
    corner_sdf_sha256: Dict[str, str] = {}
    for cname, spec in CORNER_SPECS.items():
        subdir = spec["subdir"]
        sdf_in = run_dir / f"final/sdf/{subdir}/tt_um_lucasew0_braavos_v02__{subdir}.sdf"
        corner_sdf_sha256[subdir] = _sha256_file(sdf_in)
        sdf_out = work_dir / f"{cname}.full_ic.sdf"
        sdf_stats[cname] = prepare_full_interconnect_sdf(sdf_in, sdf_out, inst_to_bucket, cname)
        sdf_paths[cname] = sdf_out

    tb_gl = work_dir / "tb_sdf_full_ic.v"
    generate_full_interconnect_tb(tb_gl, flop_paths=flop_paths, is_gl=True)

    # 2. Execute all 3 nominal 60 MHz corners + slow 125 MHz overclock negative control
    job_specs = [
        ("slow_60mhz", "slow", 16.667),
        ("typ_60mhz", "typ", 16.667),
        ("fast_60mhz", "fast", 16.667),
        ("slow_125mhz_negctrl", "slow", 8.000),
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
                run_single_job,
                jname,
                cname,
                period_ns,
                ib,
                vb,
                lib,
                found_pdk,
                sram_wrapper,
                nl_bucketed,
                sdf_paths[cname],
                tb_gl,
                work_dir,
                sdf_stats[cname]["sram_per_bit_sdf"],
                use_cache,
            ): jname
            for jname, cname, period_ns in active_specs
        }
        for fut in concurrent.futures.as_completed(futs):
            jname = futs[fut]
            res = fut.result()
            results_by_job[jname] = res
            s = res.get("summary", {})
            sv = res.get("sram_per_bit_verification", {})
            print(
                f"  [DONE] {jname:20s} | pass={s.get('pass_count',0)}/4 | "
                f"x_leak={s.get('x_leak_cycles',-1)} | "
                f"sdf_err/warn/vpi={res.get('sdf_error_count')}/{res.get('sdf_warning_count')}/{res.get('vpi_error_count')} | "
                f"TCAM={s.get('tcam_pin_to_pin_ns',0):.3f}ns | "
                f"SRAM_mean={sv.get('global_rise_mean_ns',0):.3f}ns (skew={sv.get('global_rise_skew_ps',0):.1f}ps) | "
                f"sim={res.get('sim_s',0)}s",
                flush=True,
            )

    if jobs_filter and len(results_by_job) < len(job_specs):
        return True, {"partial_jobs": results_by_job}

    # 3. Evaluate sign-off assertions
    nominal_jobs = ("slow_60mhz", "typ_60mhz", "fast_60mhz")
    nominal_pass = all(
        results_by_job[j].get("compile_ok")
        and results_by_job[j].get("returncode") == 0
        and results_by_job[j].get("sdf_annotated")
        and results_by_job[j].get("sdf_error_count") == 0
        and results_by_job[j].get("sdf_warning_count") == 0
        and results_by_job[j].get("vpi_error_count") == 0
        and results_by_job[j]["summary"].get("pass_count") == 4
        and results_by_job[j]["summary"].get("x_leak_cycles") == 0
        for j in nominal_jobs
    )

    sram_per_bit_all_corners_ok = all(
        results_by_job[j]["sram_per_bit_verification"].get("all_4_macros_per_bit_distinct_verified")
        and results_by_job[j]["sram_per_bit_verification"].get("all_64_bits_match_sdf_within_2ps")
        for j in nominal_jobs
    )

    tcam_p2p_slow = results_by_job["slow_60mhz"]["summary"].get("tcam_pin_to_pin_ns", 0.0)
    tcam_p2p_typ = results_by_job["typ_60mhz"]["summary"].get("tcam_pin_to_pin_ns", 0.0)
    tcam_p2p_fast = results_by_job["fast_60mhz"]["summary"].get("tcam_pin_to_pin_ns", 0.0)

    tcam_c2p_slow = results_by_job["slow_60mhz"]["summary"].get("tcam_clk_to_pin_ns", 0.0)
    tcam_c2p_typ = results_by_job["typ_60mhz"]["summary"].get("tcam_clk_to_pin_ns", 0.0)
    tcam_c2p_fast = results_by_job["fast_60mhz"]["summary"].get("tcam_clk_to_pin_ns", 0.0)

    miso_slow = results_by_job["slow_60mhz"]["summary"].get("miso_avg_ns", 0.0)
    miso_typ = results_by_job["typ_60mhz"]["summary"].get("miso_avg_ns", 0.0)
    miso_fast = results_by_job["fast_60mhz"]["summary"].get("miso_avg_ns", 0.0)

    uio_slow = results_by_job["slow_60mhz"]["summary"].get("uio_avg_ns", 0.0)
    uio_typ = results_by_job["typ_60mhz"]["summary"].get("uio_avg_ns", 0.0)
    uio_fast = results_by_job["fast_60mhz"]["summary"].get("uio_avg_ns", 0.0)

    sram_slow = results_by_job["slow_60mhz"]["sram_per_bit_verification"].get("global_rise_mean_ns", 0.0)
    sram_typ = results_by_job["typ_60mhz"]["sram_per_bit_verification"].get("global_rise_mean_ns", 0.0)
    sram_fast = results_by_job["fast_60mhz"]["sram_per_bit_verification"].get("global_rise_mean_ns", 0.0)

    delays_monotonic = (
        tcam_p2p_slow > tcam_p2p_typ > tcam_p2p_fast > 0.0
        and tcam_c2p_slow > tcam_c2p_typ > tcam_c2p_fast > 0.0
        and miso_slow > miso_typ > miso_fast > 0.0
        and uio_slow > uio_typ > uio_fast > 0.0
        and sram_slow > sram_typ > sram_fast > 0.0
    )

    neg_125 = results_by_job["slow_125mhz_negctrl"]
    neg_125_failed = (
        neg_125.get("summary", {}).get("pass_count", 4) < 4
        or neg_125.get("summary", {}).get("x_leak_cycles", 0) > 0
    )

    slow_sdf_meta = sdf_stats["slow"]
    full_ic_100pct = (
        slow_sdf_meta["total_extracted_interconnects"] > 0
        and slow_sdf_meta["retained_interconnects"] == slow_sdf_meta["total_extracted_interconnects"]
        and slow_sdf_meta["sram_per_bit_arcs_annotated"] == 64
    )

    overall_pass = (
        nominal_pass
        and sram_per_bit_all_corners_ok
        and delays_monotonic
        and neg_125_failed
        and full_ic_100pct
    )

    report = {
        "campaign": "v0.4_post_layout_sdf_full_interconnect_per_bit_sram",
        "artifacts": {
            "top_module": "tt_um_lucasew0_braavos_v02",
            "pdk": "ihp-sg13cmos5l",
            "commit_id": commit_meta,
            "routed_netlist_filename": nl_orig.name,
            "routed_netlist_sha256": nl_sha256,
            "corner_sdf_sha256": corner_sdf_sha256,
            "target_clock_mhz": 60.0,
            "target_period_ns": 16.667,
        },
        "simulator": {
            "tool": f"Icarus Verilog {ivl_ver}",
            "flags": ["-g2005", "-gspecify", "-ginterconnect", "-Tmax/-Ttyp/-Tmin"],
            "interconnect_approach": (
                "Bucketed hierarchical netlist (200 cells/bucket, top-port cells & 4 SRAM macros "
                "kept at top scope, antennanp kept, only zero-port fill/decap stripped) + 100.00% "
                "hierarchical (INTERCONNECT src dst ...) path rewriting; avoids vvp flat-scope "
                "O(N^2) vpi_handle_by_name bottleneck while annotating 100% of extracted arcs."
            ),
            "sram_per_bit_approach": (
                "1ps-resolution RM_IHPSG13_1P_512x16_c2_bm_bist wrapper with 16 scalar output "
                "ports (A_DOUT_0..A_DOUT_15) and 16 separate specify paths (posedge A_CLK => "
                "(A_DOUT_k : A_DIN[k])), annotating all 64 per-bit arcs with zero vector collapsing."
            ),
        },
        "transparency_metrics": {
            "total_extracted_interconnects": slow_sdf_meta["total_extracted_interconnects"],
            "retained_interconnects": slow_sdf_meta["retained_interconnects"],
            "retained_interconnect_pct": slow_sdf_meta["retained_interconnect_pct"],
            "iopath_count": slow_sdf_meta["iopath_count"],
            "sram_per_bit_arcs_annotated": slow_sdf_meta["sram_per_bit_arcs_annotated"],
            "annotated_sdf_cells": slow_sdf_meta["annotated_cells"],
            "timingchecks_stripped_count": slow_sdf_meta["timingchecks_stripped_count"],
            "timingchecks_stripped_reason": TIMINGCHECKS_STRIPPED_REASON,
            "randomized_dfrbpq_flop_count": nl_stats["flop_count"],
        },
        "netlist_stats": nl_stats,
        "sta_reference": sta_ref,
        "corner_delay_comparison_60mhz": {
            "tcam_pin_to_pin_reflex_ns": {
                "fast": round(tcam_p2p_fast, 3),
                "typ": round(tcam_p2p_typ, 3),
                "slow": round(tcam_p2p_slow, 3),
                "delta_slow_minus_fast_ns": round(tcam_p2p_slow - tcam_p2p_fast, 3),
            },
            "tcam_clk_to_pin_reflex_ns": {
                "fast": round(tcam_c2p_fast, 3),
                "typ": round(tcam_c2p_typ, 3),
                "slow": round(tcam_c2p_slow, 3),
                "delta_slow_minus_fast_ns": round(tcam_c2p_slow - tcam_c2p_fast, 3),
                "ratio_slow_over_fast": round(tcam_c2p_slow / tcam_c2p_fast, 3) if tcam_c2p_fast > 0 else 0.0,
            },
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
            "sram_per_bit_mean_rise_ns": {
                "fast": round(sram_fast, 3),
                "typ": round(sram_typ, 3),
                "slow": round(sram_slow, 3),
                "delta_slow_minus_fast_ns": round(sram_slow - sram_fast, 3),
                "ratio_slow_over_fast": round(sram_slow / sram_fast, 3) if sram_fast > 0 else 0.0,
            },
            "strictly_monotonic_slow_gt_typ_gt_fast": delays_monotonic,
        },
        "negative_control_overclock": {
            "job": "slow_125mhz_negctrl",
            "period_ns": 8.0,
            "freq_mhz": 125.0,
            "pass_count": neg_125.get("summary", {}).get("pass_count", -1),
            "x_leak_cycles": neg_125.get("summary", {}).get("x_leak_cycles", -1),
            "overclock_failure_proven": neg_125_failed,
        },
        "runs": {k: results_by_job[k] for k, _, _ in job_specs},
        "verdict": {
            "interconnect_100pct_annotated": full_ic_100pct,
            "nominal_3corner_60mhz_all_pass": nominal_pass,
            "sram_64bit_per_bit_distinct_and_matched": sram_per_bit_all_corners_ok,
            "delays_strictly_monotonic": delays_monotonic,
            "negative_control_overclock_proven": neg_125_failed,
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
def test_gl_sdf_full_interconnect():
    import pytest

    allow_missing = os.environ.get("BRAAVOS_ALLOW_MISSING_SDF", "").strip().lower() in (
        "1",
        "true",
        "yes",
    )
    ok, report = run_suite(
        out_json=None,
        work_dir=Path("/tmp/braavos_sdf_full_ic/pytest_run"),
        workers=2,
        allow_missing=allow_missing,
    )
    if report.get("missing_artifacts"):
        msg = report["reason"] + " | " + report["instructions"]
        if report.get("skipped"):
            pytest.skip(msg)
        pytest.fail(f"FAIL-CLOSED: {msg}")
    assert ok, f"Full-interconnect 3-corner SDF verification failed: {json.dumps(report.get('verdict'), indent=2)}"


def main() -> int:
    ap = argparse.ArgumentParser(
        description="BRAAVOS Full-Interconnect (100%) + Per-Bit SRAM 3-Corner Post-Layout SDF Verification"
    )
    ap.add_argument("--artifact-dir", default=None, help="Path to downloaded CI GDS_logs directory")
    ap.add_argument("--pdk-dir", default=None, help="Path to IHP sg13cmos5l Verilog stdcell directory")
    ap.add_argument("--iverilog-bin", default=None, help="Path to iverilog >= 13.0 binary")
    ap.add_argument("--vvp-bin", default=None, help="Path to vvp >= 13.0 binary")
    ap.add_argument("--iverilog-lib", default=None, help="Path to iverilog 13 lib/ivl directory")
    ap.add_argument("--work-dir", default="/tmp/braavos_sdf_full_ic/run", help="Scratch build directory (outside repo)")
    ap.add_argument(
        "--out-json",
        default=str(_THIS_DIR / "results/gl_sdf_full_interconnect_v041.json"),
        help="Path to write JSON verification report",
    )
    ap.add_argument("--workers", type=int, default=2, help="Parallel simulation workers (default: 2)")
    ap.add_argument("--jobs", default=None, help="Optional comma-separated subset of jobs to run/cache")
    ap.add_argument("--rtl-sanity", action="store_true", help="Run 2-second RTL sanity check of S1..S4")
    ap.add_argument("--use-cache", action="store_true", help="Reuse cached per-job JSON results in work-dir")
    ap.add_argument(
        "--allow-missing",
        action="store_true",
        help="Allow clean skip (exit 0) instead of failing closed (exit 1) when prerequisites are absent",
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
        allow_missing=args.allow_missing,
        use_cache=args.use_cache,
        jobs_filter=jobs_filter,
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

    tm = report["transparency_metrics"]
    dc = report["corner_delay_comparison_60mhz"]
    v = report["verdict"]
    print("=== FULL-INTERCONNECT + PER-BIT SRAM 3-CORNER SDF SUMMARY ===")
    print(
        f"  INTERCONNECT: {tm['retained_interconnects']}/{tm['total_extracted_interconnects']} "
        f"({tm['retained_interconnect_pct']:.2f}%) | IOPATHs: {tm['iopath_count']} | "
        f"Per-Bit SRAM arcs: {tm['sram_per_bit_arcs_annotated']}/64 | "
        f"Randomized dfrbpq flops: {tm['randomized_dfrbpq_flop_count']}"
    )
    for jname, r in report["runs"].items():
        s = r.get("summary", {})
        sv = r.get("sram_per_bit_verification", {})
        print(
            f"  {jname:20s} | {r['corner_name']:20s} @ {r['freq_mhz']:6.2f} MHz | "
            f"pass={s.get('pass_count',0)}/4 | x_leak={s.get('x_leak_cycles',-1)} | "
            f"sdf_err/warn/vpi={r.get('sdf_error_count')}/{r.get('sdf_warning_count')}/{r.get('vpi_error_count')} | "
            f"TCAM_p2p={s.get('tcam_pin_to_pin_ns',0):.3f}ns (c2p={s.get('tcam_clk_to_pin_ns',0):.3f}ns) | "
            f"SRAM_mean={sv.get('global_rise_mean_ns',0):.3f}ns (skew={sv.get('global_rise_skew_ps',0):.1f}ps)"
        )
    print(f"  Delays strictly monotonic (slow > typ > fast): {dc['strictly_monotonic_slow_gt_typ_gt_fast']}")
    print(f"  Overclock negative control (slow @ 125 MHz):   {report['negative_control_overclock']}")
    print(f"  OVERALL PASS: {v['overall_pass']} (wall={v['total_wall_s']}s)")
    print(f"  Report written to: {args.out_json}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
