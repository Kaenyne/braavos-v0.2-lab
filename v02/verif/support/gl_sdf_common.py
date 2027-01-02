"""Shared gate-level netlist, SDF preparation, discovery, and simulator diagnostics (ECR T3).

Consolidates common infrastructure shared across:
  - ``v02/verif/test_gl_sdf_3corner.py``
  - ``v02/verif/test_gl_sdf_family_matrix_v0312.py``
  - ``v02/verif/test_gl_sdf_full_interconnect.py``

All corner-specific expectations, independent golden traces, and test assertions
remain in their respective verification suites.
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

_SUPPORT_DIR = Path(__file__).resolve().parent
_VERIF_DIR = _SUPPORT_DIR.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"

for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402

CORNER_SPECS: Dict[str, Dict[str, Any]] = {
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


def sha256_file(path: Path) -> str:
    """Return the hex SHA-256 digest of ``path``."""
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def get_iverilog_version(ivl_bin: str) -> Tuple[int, str]:
    """Return ``(major_version, version_string)`` for an ``iverilog`` binary."""
    try:
        r = subprocess.run([ivl_bin, "-V"], capture_output=True, text=True, timeout=5)
        txt = r.stdout + r.stderr
        m = re.search(r"Icarus Verilog version\s+(\d+)\.(\d+[^\n]*)", txt)
        if m:
            return int(m.group(1)), f"{m.group(1)}.{m.group(2).strip()}"
        return 0, ""
    except Exception:
        return 0, ""


def get_iverilog_major(ivl_bin: str) -> int:
    """Return the major version number of an ``iverilog`` binary (0 if unknown)."""
    major, _ = get_iverilog_version(ivl_bin)
    return major


def discover_iverilog13(
    ivl_bin: Optional[str] = None,
    vvp_bin: Optional[str] = None,
    ivl_lib: Optional[str] = None,
    *,
    include_version: bool = False,
    extra_bases: Sequence[Path] = (),
) -> Optional[Tuple[Any, ...]]:
    """Locate an Icarus Verilog >= 13.0 toolchain (needed for IHP stdcell delayed signals + SDF)."""
    candidates: List[Tuple[str, str, Optional[str]]] = []
    if ivl_bin:
        candidates.append((ivl_bin, vvp_bin or str(Path(ivl_bin).with_name("vvp")), ivl_lib))

    env_dir = os.environ.get("BRAAVOS_IVERILOG13_DIR")
    if env_dir:
        base = Path(env_dir)
        candidates.append((str(base / "usr/bin/iverilog"), str(base / "usr/bin/vvp"), str(base / "usr/lib/ivl")))
        candidates.append((str(base / "bin/iverilog"), str(base / "bin/vvp"), str(base / "lib/ivl")))

    for base in (Path("/tmp/v034_sdf/ivl13"), *(Path(b) for b in extra_bases)):
        candidates.append((str(base / "usr/bin/iverilog"), str(base / "usr/bin/vvp"), str(base / "usr/lib/ivl")))
        candidates.append((str(base / "bin/iverilog"), str(base / "bin/vvp"), str(base / "lib/ivl")))

    sys_ivl = shutil.which("iverilog")
    sys_vvp = shutil.which("vvp")
    if sys_ivl and sys_vvp:
        candidates.append((sys_ivl, sys_vvp, None))

    for ib, vb, lib in candidates:
        if Path(ib).is_file() and Path(vb).is_file():
            major, ver_str = get_iverilog_version(ib)
            if major >= 13:
                lib_use = lib if (lib and Path(lib).is_dir()) else None
                if include_version:
                    return (ib, vb, lib_use, ver_str)
                return (ib, vb, lib_use)
    return None


def validate_gl_run_dir(
    run_dir: Path,
    *,
    require_all_corners: bool = False,
    corner_specs: Dict[str, Dict[str, Any]] = CORNER_SPECS,
) -> Optional[Dict[str, Path]]:
    """Validate that a routed GDS run directory contains netlist and required corner SDF(s)."""
    sub = Path(run_dir)
    nl = sub / "final/nl/tt_um_lucasew0_braavos_v02.nl.v"
    if not nl.is_file():
        return None
    paths: Dict[str, Path] = {"run_dir": sub, "netlist": nl}
    corners_to_check = list(corner_specs.keys()) if require_all_corners else ["slow"]
    for cname in corners_to_check:
        subdir = corner_specs[cname]["subdir"]
        sdf = sub / f"final/sdf/{subdir}/tt_um_lucasew0_braavos_v02__{subdir}.sdf"
        if not sdf.is_file():
            return None
        paths[f"sdf_{cname}"] = sdf
    return paths


def discover_gl_artifacts(
    artifact_dir: Optional[str] = None,
    pdk_dir: Optional[str] = None,
    *,
    default_gds_dirs: Sequence[Path] = (Path("/tmp/v034_sdf/gds_logs"),),
    require_all_corners: bool = False,
    corner_specs: Dict[str, Dict[str, Any]] = CORNER_SPECS,
) -> Tuple[Optional[Path], Optional[Path]]:
    """Locate downloaded CI GDS_logs run directory and IHP sg13cmos5l Verilog stdcell directory."""
    gds_candidates: List[Path] = []
    if artifact_dir:
        gds_candidates.append(Path(artifact_dir))
    elif os.environ.get("BRAAVOS_GDS_LOGS_DIR"):
        gds_candidates.append(Path(os.environ["BRAAVOS_GDS_LOGS_DIR"]))
    else:
        gds_candidates.extend(Path(d) for d in default_gds_dirs)

    found_run: Optional[Path] = None
    for cand in gds_candidates:
        for sub in (cand / "runs/wokwi", cand / "GDS_logs/runs/wokwi", cand):
            if validate_gl_run_dir(sub, require_all_corners=require_all_corners, corner_specs=corner_specs):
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


def normalize_escaped_dot_identifiers(nl_text: str) -> str:
    """Normalize Verilog escaped-dot cell instance names (`\\A.B ` -> `A__B `)."""
    return re.sub(r"\\([A-Za-z0-9_]+)\.([A-Za-z0-9_]+)(?=\s)", r"\1__\2", nl_text)


def normalize_sdf_header_and_names(sdf_text: str) -> str:
    """Fill empty typ triplets in SDF headers and normalize escaped dots (`A\\.B` -> `A__B`)."""
    txt = re.sub(
        r"(\((?:VOLTAGE|TEMPERATURE)\s+)(-?[0-9.]+)::(-?[0-9.]+)(\))",
        r"\1\2:\2:\3\4",
        sdf_text,
        count=4,
    )
    txt = re.sub(r"([A-Za-z0-9_]+)\\\.([A-Za-z0-9_]+)", r"\1__\2", txt)
    return txt


def prepare_bucketed_netlist(
    nl_orig_path: Path,
    out_nl_path: Path,
    bucket_size: int = 200,
) -> Tuple[Dict[str, str], set, List[str], Dict[str, int]]:
    """Prepare a circuit-identical post-layout netlist for fast iverilog 13 SDF annotation."""
    nl_norm = normalize_escaped_dot_identifiers(Path(nl_orig_path).read_text(encoding="utf-8"))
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

            def repl_port(match: re.Match) -> str:
                port_name, expr = match.group(1), match.group(2)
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
    Path(out_nl_path).write_text(out_v, encoding="utf-8")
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
) -> Dict[str, Any]:
    """Normalize a corner post-PnR SDF to match the bucketed netlist cleanly for iverilog 13."""
    txt = normalize_sdf_header_and_names(Path(sdf_in).read_text(encoding="utf-8"))
    parts = txt.split("\n (CELL\n")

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
        tc_idx = p.find("\n  (TIMINGCHECK")
        if tc_idx != -1:
            end_idx = p.rfind("\n )")
            p = p[:tc_idx] + p[end_idx:]

        if '(CELLTYPE "RM_IHPSG13_1P_512x16_c2_bm_bist")' in p[:80]:
            inst_m = re.search(r"\(INSTANCE\s+(\S+)\)", p)
            bits = re.findall(r"\(IOPATH A_CLK A_DOUT\[\d+\] \(([^)]+)\) \(([^)]+)\)\)", p)
            if bits:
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

    Path(sdf_out).write_text(
        parts[0] + "\n (CELL\n" + top_block + "\n (CELL\n" + "\n (CELL\n".join(out_cells),
        encoding="utf-8",
    )
    return {
        "total_orig_interconnects": total_ics,
        "annotated_top_clk_io_interconnects": len(kept_ics),
        "annotated_cells": len(out_cells),
        "annotated_iopaths": iopath_count,
        "sram_a_clk_to_a_dout": sram_delays,
    }


def emit_bundle_writes(bundle: Any) -> List[Tuple[int, int]]:
    """Flatten a ProtocolBundle / CompiledProtocol into ``(addr, val16)`` Host SPI writes."""
    writes: List[Tuple[int, int]] = []
    writes.append((D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9)))
    for pin in range(6):
        writes.append((D.csr_addr(D.PINSEL_BASE + pin), 0))
    writes.append((D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5)))
    for i in range(D.NUM_CLCS):
        writes.append((D.clc_csr(i, 2), 0))

    tdm_cfg, w0, w1 = D.pack_wheel(bundle.wheel)
    writes.append((D.csr_addr(D.TDM_WHEEL0), w0))
    writes.append((D.csr_addr(D.TDM_WHEEL1), w1))
    writes.append((D.csr_addr(D.TDM_CFG), tdm_cfg))

    for tid, tb in sorted(bundle.threads.items()):
        writes.append((D.thr_csr(tid, D.T_CTRL), 0x0018))
        for idx, w in enumerate(tb.words_u16):
            writes.append((D.code_addr_lo(tid, 0) + idx, w))
        writes.append((D.thr_csr(tid, D.T_PC_CFG), ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)))
        writes.append((D.thr_csr(tid, D.T_DIV), tb.div))
        writes.append((D.thr_csr(tid, D.T_SHIFT), tb.shift))
        writes.append((D.thr_csr(tid, D.T_LANECFG), tb.lanecfg))
        writes.append((D.thr_csr(tid, D.T_LANEIN0), tb.lanein0))
        writes.append((D.thr_csr(tid, D.T_LANEIN1), tb.lanein1))

    for pin_idx, en, tid, lane in bundle.pinsel:
        writes.append((D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane)))

    for crc_idx, cfg, poly, init in getattr(bundle, "crcs", ()):
        base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
        writes.append((D.csr_addr(base + 0), cfg & 0xFFFF))
        writes.append((D.csr_addr(base + 1), poly & 0xFFFF))
        writes.append((D.csr_addr(base + 2), (poly >> 16) & 0xFFFF))
        writes.append((D.csr_addr(base + 3), init & 0xFFFF))
        writes.append((D.csr_addr(base + 4), (init >> 16) & 0xFFFF))
        writes.append((D.csr_addr(base + 5), init & 0xFFFF))
        writes.append((D.csr_addr(base + 6), (init >> 16) & 0xFFFF))

    be_words = getattr(bundle, "be_words", ())
    if be_words:
        writes.append((D.csr_addr(D.G_CTRL), 1 << 10))
        for idx, w in enumerate(be_words):
            writes.append((D.BE_SRAM_BASE + idx, w))

    for idx, lut, in_cfg, cfg in getattr(bundle, "clcs", ()):
        writes.append((D.clc_csr(idx, 0), lut))
        writes.append((D.clc_csr(idx, 1), in_cfg))
        writes.append((D.clc_csr(idx, 2), cfg))

    for rule, val, mask, act in getattr(bundle, "tcam_rules", ()):
        writes.append((D.tcam_csr(rule, 0), val))
        writes.append((D.tcam_csr(rule, 1), mask))
        writes.append((D.tcam_csr(rule, 2), act))

    if getattr(bundle, "tcam_ctrl", None) is not None:
        writes.append((D.csr_addr(D.TCAM_CTRL), bundle.tcam_ctrl))

    for csr_off, csr_val in getattr(bundle, "ext_csr_writes", ()):
        writes.append((D.csr_addr(csr_off), csr_val & 0xFFFF))

    return writes


def fmt_writes_verilog(writes: Sequence[Tuple[int, int]], indent: str = "    ") -> str:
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


def parse_sim_output(
    stdout: str,
    stderr: str,
    *,
    parse_sram_bits: bool = False,
    include_vpi_errors: bool = False,
) -> Dict[str, Any]:
    """Parse standard GL/SDF simulator diagnostics, ``TEST`` rows, and ``SUMMARY`` tokens."""
    out_lines = stdout.splitlines()
    err_lines = stderr.splitlines()
    sdf_errors = [l for l in out_lines if "SDF ERROR" in l]
    sdf_warnings = [l for l in out_lines if "SDF WARNING" in l]
    vpi_errors = [l for l in err_lines if "VPI error" in l]
    sdf_annotated = any("SDF_ANNOTATED_OK" in l for l in out_lines)

    tests: Dict[str, Dict[str, Any]] = {}
    sram_bits: Dict[str, Dict[str, List[float]]] = {}
    summary: Dict[str, Any] = {}

    for line in out_lines:
        if line.startswith("TEST "):
            toks = line.split()
            tname = toks[1]
            kv: Dict[str, str] = {}
            for t in toks[2:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    kv[k] = v
            tests[tname] = {
                "passed": kv.get("pass") == "1",
                "raw": kv,
            }
        elif parse_sram_bits and line.startswith("SRAM_BIT "):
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
        elif line.startswith("SUMMARY "):
            for t in line.split()[1:]:
                if "=" in t:
                    k, v = t.split("=", 1)
                    try:
                        summary[k] = float(v) if "." in v else int(v)
                    except ValueError:
                        summary[k] = v

    sample_msgs = sdf_errors + sdf_warnings + (vpi_errors if include_vpi_errors else [])
    res: Dict[str, Any] = {
        "sdf_annotated": sdf_annotated,
        "sdf_error_count": len(sdf_errors),
        "sdf_warning_count": len(sdf_warnings),
        "sdf_sample_messages": sample_msgs[:5],
        "tests": tests,
        "summary": summary,
        "stderr_head": stderr.strip()[:300],
    }
    if include_vpi_errors:
        res["vpi_error_count"] = len(vpi_errors)
    if parse_sram_bits:
        res["sram_per_bit_measured"] = sram_bits
    return res
