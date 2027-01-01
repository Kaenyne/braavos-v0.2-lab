#!/usr/bin/env python3
"""Formal RTL === Gate-Level Equivalence Checker for BRAAVOS v0.3.

Uses Yosys `equiv_make` + `equiv_simple` + `equiv_induct` + `equiv_status -assert`
to mathematically prove functional equivalence (`RTL === Gate-Level`) across:
  - All 12 RTL submodules:
      braavos_v02_barrel_core, braavos_v02_pin_fe, braavos_v02_la_fuzzer,
      braavos_v02_dpll, ext1_pin_glitch_filter, ext2_thread_xbar_dma,
      ext3_tcam_auto_fuzzer, braavos_pair, braavos_host_spi,
      braavos_fifo, braavos_crc, braavos_byte_engine
  - Full flattened chip top-level:
      tt_um_lucasew0_braavos_v02 (with all 4 IHP `RM_IHPSG13_1P_512x16_c2_bm_bist`
      SRAM macros treated as identical blackboxes in both gold and gate)

Supports two modes:
  1. Default mode: Synthesizes each target to an isolated `/tmp` gate-level
     netlist using Yosys + ABC (`synth -nofsm -top <M> -flatten;
     abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX; opt_clean;`) and formally proves
     100% equivalence (`0 unproven $equiv cells`) against unmodified RTL.
  2. External routed PDK netlist mode (`--gl-netlist <path>` [+ `--cell-lib <pdk.v>`]):
     Proves functional equivalence of Run 4's routed PDK gate-level netlist
     against the golden RTL top-level `tt_um_lucasew0_braavos_v02`.

Emits structured results to `v02/verif/formal/equiv_gl_results.json`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# Hierarchical instance prefixes inside tt_um_lucasew0_braavos_v02 for
# cone-of-influence (COI) staged induction inside the single flattened `equiv` module.
# Ordered to close fast independent/core slices first, then Byte Engine, then the
# coupled bus/DMA-holdoff/BE-events feedback kernel, pruning proven cones via
# `equiv_remove; opt_clean` before the final global induction & assertion.
TOP_COI_SLICES: List[Tuple[str, int]] = [
    ("rst*", 1),
    ("ui_s*", 1),
    ("uio_s*", 1),
    ("u_host.*", 2),
    ("u_h2b.*", 1),
    ("u_b2h.*", 1),
    ("u_ext1.*", 2),
    ("u_la_fuzz.*", 2),
    ("u_ext2.*", 2),
    ("u_core.g_fifo*", 2),
    ("u_core.*", 4),
    ("u_be.*", 3),
]

TOP_KERNEL_WIRES: List[str] = [
    "be_run*", "be_rst_req*", "be_sram_*", "rd1*", "rd2*", "rd_by_be*", "rd_src*", "rd_q*",
    "dma_*", "b_*", "csr_*", "host_*", "g_start*", "g_stop*", "tmr_rst_req*", "t_running*",
    "fifo_drop_stat*", "pin_od_mask*", "sel_*",
    "u_h2b.*", "u_b2h.*",
    "u_ext2.*", "u_pair.enabled*", "u_dpll.sel_u1*",
    "u_pin_fe.timer*", "u_pin_fe.tmr_*", "u_pin_fe.tcap_*", "u_pin_fe.clc_*",
    "u_core.t_irq*", "u_core.t_running*",
]

# Post-kernel COI slices: once the bus/CSR/DMA kernel is proven & pruned via
# `equiv_remove; opt_clean`, each peripheral and core slice closes in seconds
# instead of solving all remaining cones in a single monolithic SAT instance.
TOP_POST_KERNEL_SLICES: List[Tuple[str, int]] = [
    ("u_pair.*", 2),
    ("u_ext1.*", 2),
    ("u_ext3.*", 2),
    ("u_crc0.*", 2),
    ("u_crc1.*", 2),
    ("u_la_fuzz.*", 2),
    ("u_dpll.*", 2),
    ("u_pin_fe.*", 2),
    ("u_core.*", 4),
]

SRAM_CUT_POINTS: Dict[str, List[str]] = {
    "braavos_v02_la_fuzzer": ["u_la_sram"],
    "braavos_v02_barrel_core": ["u_code_sram_lo", "u_code_sram_hi"],
    "tt_um_lucasew0_braavos_v02": [
        "u_core.u_code_sram_lo",
        "u_core.u_code_sram_hi",
        "u_be_sram",
        "u_la_fuzz.u_la_sram",
    ],
}


def _yosys_glob_wire(w: str) -> str:
    """Convert an RTLIL wire name (e.g. '\\u_core.t_pc[0][1]') to a Yosys select pattern."""
    s = w.strip()
    if s.startswith("\\"):
        s = s[1:]
    # Yosys select glob treats [ and ] as character classes; escape with '?'
    return "w:" + s.replace("[", "?").replace("]", "?")


def extract_fsm_recodings(
    *,
    top_mod: str,
    synth_log: Optional[Path],
    encfile: Optional[Path],
    tmp_dir: Path,
) -> Tuple[Optional[Path], List[Tuple[str, int]], List[Dict[str, object]]]:
    """Return (encfile_path, [(wire_name, gate_width), ...], metadata_list).

    Supports either an explicit Yosys ``-encfile`` or automatic extraction from
    LibreLane's ``06-yosys-synthesis/yosys-synthesis.log`` ``Recoding FSM`` blocks.
    """
    recodings: List[Dict[str, object]] = []
    fsm_vecs: List[Tuple[str, int]] = []

    if encfile is not None and encfile.exists():
        cur_wire: Optional[str] = None
        cur_maps: List[Tuple[str, str]] = []
        for raw in encfile.read_text(encoding="utf-8", errors="replace").splitlines():
            ln = raw.strip()
            if ln.startswith(".fsm "):
                if cur_wire and cur_maps:
                    w = len(cur_maps[0][1])
                    fsm_vecs.append((cur_wire, w))
                    recodings.append({"wire": cur_wire, "gate_width": w, "states": len(cur_maps), "source": encfile.name})
                parts = ln.split()
                cur_wire = parts[2] if len(parts) >= 3 else None
                cur_maps = []
            elif ln.startswith(".map ") and cur_wire:
                parts = ln.split()
                if len(parts) >= 3:
                    cur_maps.append((parts[1], parts[2]))
        if cur_wire and cur_maps:
            w = len(cur_maps[0][1])
            fsm_vecs.append((cur_wire, w))
            recodings.append({"wire": cur_wire, "gate_width": w, "states": len(cur_maps), "source": encfile.name})
        return encfile, fsm_vecs, recodings

    if synth_log is None or not synth_log.exists():
        return None, [], []

    log_txt = synth_log.read_text(encoding="utf-8", errors="replace")
    lines = log_txt.splitlines()
    enc_lines: List[str] = []
    i = 0
    hdr_re = re.compile(
        r"Recoding FSM `\$fsm\$(\\[^$]+)\$\d+' from module `\\?([^']+)' using"
    )
    map_re = re.compile(r"^\s+([01-]+)\s*->\s*([01-]+)\s*$")
    while i < len(lines):
        m = hdr_re.search(lines[i])
        if m and m.group(2) == top_mod:
            wire_name = m.group(1)
            maps: List[Tuple[str, str]] = []
            j = i + 1
            while j < len(lines):
                ln = lines[j]
                mm = map_re.match(ln)
                if mm:
                    maps.append((mm.group(1), mm.group(2)))
                elif "mapping auto encoding" in ln:
                    pass
                else:
                    break
                j += 1
            if maps:
                gate_w = len(maps[0][1])
                gold_w = len(maps[0][0])
                enc_lines.append(f".fsm {top_mod} {wire_name}")
                for old_bits, new_bits in maps:
                    enc_lines.append(f".map {old_bits} {new_bits}")
                fsm_vecs.append((wire_name, gate_w))
                recodings.append({
                    "wire": wire_name,
                    "gold_width": gold_w,
                    "gate_width": gate_w,
                    "states": len(maps),
                    "source": synth_log.name,
                })
            i = j
        else:
            i += 1

    if not enc_lines:
        return None, [], []

    auto_enc = tmp_dir / f"{top_mod}_auto_fsm.enc"
    auto_enc.write_text("\n".join(enc_lines) + "\n", encoding="utf-8")
    return auto_enc, fsm_vecs, recodings


def prepare_routed_netlist_and_dff_wires(
    gl_path: Path,
    fsm_vecs: List[Tuple[str, int]],
    tmp_dir: Path,
) -> Tuple[Path, set]:
    """Extract all routed DFF .Q wire names and append vector aliases for recoded FSMs."""
    nl_text = gl_path.read_text(encoding="utf-8", errors="replace")

    # Collect every public wire name driven by a PDK flip-flop .Q(...) output.
    dff_q_wires: set = set()
    for m in re.finditer(r"sg13cmos5l_df\w+\s+\S+\s*\([^;]+\);", nl_text):
        mq = re.search(r"\.Q\s*\(\s*([^)\s]+)\s*\)", m.group(0))
        if not mq:
            continue
        q = mq.group(1).strip()
        if q.startswith("\\"):
            q = q[1:]
        dff_q_wires.add(q)

    # Also collect any vector declarations or assign aliases needed for recoded FSMs.
    alias_lines: List[str] = []
    for wire_name, width in fsm_vecs:
        bare = wire_name[1:] if wire_name.startswith("\\") else wire_name
        esc = f"\\{bare} "
        # Check if vector wire is already declared; if not, assemble from scalar bits
        if f"wire [{width - 1}:0] {esc}" not in nl_text:
            bits = ", ".join(f"\\{bare}[{k}] " for k in range(width - 1, -1, -1))
            alias_lines.append(f"wire [{width - 1}:0] {esc};")
            alias_lines.append(f"assign {esc} = {{ {bits} }};")

    if not alias_lines:
        return gl_path, dff_q_wires

    idx = nl_text.rfind("endmodule")
    if idx < 0:
        return gl_path, dff_q_wires

    wrapped_path = tmp_dir / f"{gl_path.stem}_fsmvec.nl.v"
    wrapped_text = nl_text[:idx] + "\n".join(alias_lines) + "\n" + nl_text[idx:]
    wrapped_path.write_text(wrapped_text, encoding="utf-8")
    return wrapped_path, dff_q_wires


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_yosys_stat(output: str) -> Dict[str, object]:
    cells: Dict[str, int] = {}
    in_cells = False
    for line in output.splitlines():
        if "Number of cells:" in line:
            in_cells = True
            continue
        if in_cells:
            m = re.match(r"^\s+(\S+)\s+(\d+)\s*$", line)
            if m:
                cells[m.group(1)] = int(m.group(2))
            elif line.strip() == "":
                in_cells = False

    dff_cells = {k: v for k, v in cells.items() if "DFF" in k or "dff" in k or "dfr" in k}
    sram_cells = {k: v for k, v in cells.items() if "RM_IHPSG13" in k}
    comb_cells = {k: v for k, v in cells.items() if k not in dff_cells and k not in sram_cells}
    return {
        "total_cells": sum(cells.values()),
        "total_flops": sum(dff_cells.values()),
        "total_comb_gates": sum(comb_cells.values()),
        "total_sram_macros": sum(sram_cells.values()),
    }


def parse_equiv_log(log_text: str) -> Tuple[int, int, int]:
    total_m = re.findall(r"Found (\d+) \$equiv cells in equiv:", log_text)
    total = max((int(x) for x in total_m), default=0)

    # Inspect the final EQUIV_STATUS block: when every $equiv cell was proven and
    # pruned by `equiv_remove`, Yosys prints "No $equiv cells found in equiv."
    status_blocks = log_text.split("Executing EQUIV_STATUS pass.")
    if len(status_blocks) > 1:
        last_block = status_blocks[-1]
        if "No $equiv cells found in equiv." in last_block and "ERROR:" not in last_block:
            return total, total, 0
        m_last = re.search(r"Of those cells (\d+) are proven and (\d+) are unproven", last_block)
        if m_last:
            last_p, last_u = int(m_last.group(1)), int(m_last.group(2))
            if total == 0:
                total = last_p + last_u
            return total, max(0, total - last_u), last_u

    unp_m = re.findall(r"Found a total of (\d+) unproven \$equiv cells", log_text)
    if unp_m:
        unproven = int(unp_m[-1])
    else:
        err_m = re.findall(r"Found (\d+) unproven \$equiv cells in 'equiv_status", log_text)
        unproven = int(err_m[-1]) if err_m else 0

    proven_m = re.findall(r"Of those cells (\d+) are proven and (\d+) are unproven", log_text)
    if proven_m:
        last_p, last_u = int(proven_m[-1][0]), int(proven_m[-1][1])
        unproven = last_u
        if total == 0:
            total = last_p + last_u
        proven = max(0, total - unproven)
    else:
        proven = max(0, total - unproven)
    return total, proven, unproven


def build_module_table(rtl_dir: Path, v01_dir: Path) -> List[Tuple[str, List[Path], bool, int]]:
    """Return list of (module_name, rtl_files, is_top, expected_sram_blackboxes)."""
    sram_bb = v01_dir / "sram_bb.v"
    all_top_sources = [
        sram_bb,
        v01_dir / "braavos_host_spi.v",
        v01_dir / "braavos_fifo.v",
        v01_dir / "braavos_crc.v",
        v01_dir / "braavos_byte_engine.v",
        rtl_dir / "braavos_v02_barrel_core.v",
        rtl_dir / "braavos_v02_pin_fe.v",
        rtl_dir / "braavos_v02_la_fuzzer.v",
        rtl_dir / "braavos_v02_dpll.v",
        rtl_dir / "ext1_pin_glitch_filter.v",
        rtl_dir / "ext2_thread_xbar_dma.v",
        rtl_dir / "ext3_tcam_auto_fuzzer.v",
        rtl_dir / "braavos_pair.v",
        rtl_dir / "braavos_v02_top.v",
    ]
    return [
        # 12 RTL submodules (ordered light -> heavy for smooth worker scheduling)
        ("braavos_fifo",            [v01_dir / "braavos_fifo.v"], False, 0),
        ("braavos_pair",            [rtl_dir / "braavos_pair.v"], False, 0),
        ("braavos_host_spi",        [v01_dir / "braavos_host_spi.v"], False, 0),
        ("braavos_crc",             [v01_dir / "braavos_crc.v"], False, 0),
        ("ext3_tcam_auto_fuzzer",   [rtl_dir / "ext3_tcam_auto_fuzzer.v"], False, 0),
        ("ext1_pin_glitch_filter",  [rtl_dir / "ext1_pin_glitch_filter.v"], False, 0),
        ("braavos_v02_la_fuzzer",   [sram_bb, rtl_dir / "braavos_v02_la_fuzzer.v"], False, 1),
        ("ext2_thread_xbar_dma",    [rtl_dir / "ext2_thread_xbar_dma.v"], False, 0),
        ("braavos_v02_dpll",        [rtl_dir / "braavos_v02_dpll.v"], False, 0),
        ("braavos_byte_engine",     [v01_dir / "braavos_byte_engine.v"], False, 0),
        ("braavos_v02_pin_fe",      [rtl_dir / "braavos_v02_pin_fe.v"], False, 0),
        ("braavos_v02_barrel_core", [sram_bb, v01_dir / "braavos_fifo.v", rtl_dir / "braavos_v02_barrel_core.v"], False, 2),
        # Full flattened chip top-level
        ("tt_um_lucasew0_braavos_v02", all_top_sources, True, 4),
    ]


def verify_target(
    mod: str,
    rtl_files: List[Path],
    is_top: bool,
    sram_count: int,
    rtl_dir: Path,
    sram_bb: Path,
    tmp_dir: Path,
    external_gl: Optional[Path] = None,
    cell_libs: Optional[List[Path]] = None,
    encfile: Optional[Path] = None,
    synth_log: Optional[Path] = None,
    extra_defines: str = "",
    timeout_s: int = 480,
) -> Dict[str, object]:
    t_all = time.monotonic()
    fl = " ".join(str(f) for f in rtl_files)
    has_sram = sram_count > 0 or any(f.name == "sram_bb.v" for f in rtl_files)
    sram_rd = f"read_verilog {sram_bb}; " if has_sram else ""

    synth_elapsed = 0.0
    synth_stats: Dict[str, object] = {}
    fsm_recodings_meta: List[Dict[str, object]] = []

    if external_gl is not None:
        gl_path = external_gl
    else:
        gl_path = tmp_dir / f"{mod}_gl.v"
        t_syn = time.monotonic()
        synth_script = (
            f"read_verilog -I{rtl_dir} {fl}; "
            f"synth -nofsm -top {mod} -flatten; "
            "abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX; "
            "opt_clean; "
            "stat; "
            f"write_verilog -noattr -noexpr {gl_path}"
        )
        p_syn = subprocess.run(["yosys", "-p", synth_script], capture_output=True, text=True, timeout=timeout_s)
        synth_elapsed = round(time.monotonic() - t_syn, 2)
        if p_syn.returncode != 0:
            return {
                "module": mod,
                "is_top": is_top,
                "sram_blackboxes": sram_count,
                "synth_elapsed_s": synth_elapsed,
                "equiv_elapsed_s": 0.0,
                "total_elapsed_s": round(time.monotonic() - t_all, 2),
                "synth_stats": {},
                "equiv_cells_total": 0,
                "equiv_cells_proven": 0,
                "equiv_cells_unproven": 0,
                "proven_pct": 0.0,
                "proven": False,
                "rc": p_syn.returncode,
                "error": f"Synthesis failed: {p_syn.stderr[-400:]}",
            }
        synth_stats = parse_yosys_stat(p_syn.stdout + "\n" + p_syn.stderr)

    # Routed PDK netlist path: auto-extract FSM recodings, align scalar/vector names
    # between golden RTL and routed PDK netlist, deduplicate ABC-cloned flops via
    # `opt_merge`, and run staged COI induction with combinational-cone bounding.
    if cell_libs and external_gl is not None and is_top:
        eff_encfile, fsm_vecs, fsm_recodings_meta = extract_fsm_recodings(
            top_mod=mod,
            synth_log=synth_log,
            encfile=encfile,
            tmp_dir=tmp_dir,
        )
        wrapped_gl, nl_dff_q_wires = prepare_routed_netlist_and_dff_wires(
            gl_path, fsm_vecs, tmp_dir
        )
        fsm_bare = {w[1:] if w.startswith("\\") else w for w, _ in fsm_vecs}
        fsm_exc = " ".join(f"{_yosys_glob_wire(w)} %d" for w, _ in fsm_vecs)
        split_cmd = f"splitnets w:* {fsm_exc}".strip()

        # Pass 1 (~2s): list all non-port public wire names in flattened split gold
        # so any gold wire absent from routed DFF .Q wires (e.g. unrewired bit-slice
        # aliases like u_core.ex_ir[0..18]) is hidden before `equiv_make`.
        gold_wires_file = tmp_dir / f"{mod}_gold_wires.txt"
        gold_list_script = (
            f"read_verilog -I{rtl_dir} {fl}\n"
            f"hierarchy -check -top {mod}\n"
            "proc\n"
            f"rename -hide */i:* */o:* {mod}/i:* %d {mod}/o:* %d\n"
            "flatten\n"
            "memory_map\n"
            f"{split_cmd}\n"
            f"select -write {gold_wires_file} w:* i:* %d o:* %d\n"
        )
        subprocess.run(
            ["yosys", "-q", "-p", gold_list_script],
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=True,
        )
        gold_hide: List[str] = []
        prefix = f"{mod}/"
        for ln in gold_wires_file.read_text(encoding="utf-8", errors="replace").splitlines():
            s = ln.strip()
            if not s.startswith(prefix):
                continue
            w = s[len(prefix):]
            if w.startswith("$"):
                continue
            if w not in nl_dff_q_wires and w not in fsm_bare:
                gold_hide.append(_yosys_glob_wire(w))

        hide_cmds = []
        for idx in range(0, len(gold_hide), 250):
            hide_cmds.append("rename -hide " + " ".join(gold_hide[idx:idx + 250]))

        lib_defs = f"-DFUNCTIONAL -DUNIT_DELAY {extra_defines}".strip()
        libs_lines = [f"read_verilog {lib_defs} {lib}" for lib in cell_libs]
        enc_opt = f"-encfile {eff_encfile} " if eff_encfile else ""
        gate_hide_fsm = (" " + fsm_exc) if fsm_exc else ""

        ci_full = "%ci1 t:$equiv %i %ci1:+$equiv[A,B] %ci*:-$equiv"
        ci_comb = "%ci1 t:$equiv %i %ci1:+$equiv[A,B] %ci2 %cie*:-$equiv"
        ci_comb2 = "%ci1 t:$equiv %i %ci1:+$equiv[A,B] %ci2 %cie*:-$equiv %ci2 %cie*:-$equiv"
        routed_stages = [
            "equiv_status",
            # Stage 1: fast independent peripherals
            f"equiv_induct -seq 1 w:u_h2b.* w:h2b_lvl* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_b2h.* w:b2h_lvl* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_ext1.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_pair.* w:pair_* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_host.* w:h_* %u {ci_comb}",
            "equiv_remove",
            "opt_clean",
            # Stage 2: CRC, TCAM/ext3, DPLL, LA, Pin-FE (chunked into ~100-cell slices)
            f"equiv_induct -seq 1 w:u_crc0.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_crc1.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_ext3.* w:ext3_* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_dpll.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_la_fuzz.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_pin_fe.tcam_mask* {ci_comb}",
            f"equiv_induct -seq 1 w:u_pin_fe.tcam_val* {ci_comb}",
            f"equiv_induct -seq 1 w:u_pin_fe.tcam_act* {ci_comb}",
            f"equiv_induct -seq 1 w:u_pin_fe.pinsel* w:u_pin_fe.lane_* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_pin_fe.* w:timer24* %u w:clc_* %u w:tcam_* %u {ci_comb}",
            "equiv_remove",
            "opt_clean",
            # Stage 3: DMA + top bus/arbiter kernel
            f"equiv_induct -seq 1 w:u_ext2.* w:dma_* %u {ci_comb}",
            (
                "equiv_induct -seq 1 w:rd1* w:rd2* %u w:bus_rvalid* %u w:rd_by_be* %u "
                "w:rd_src* %u w:rd_q* %u w:rd_code_hi2* %u w:be_run* %u w:be_rst_req* %u "
                "w:be_sram_* %u w:dma_rd_sram_sel_q* %u w:dma_sram3_holdoff* %u "
                "w:host_code_* %u w:host_la_* %u w:host_irq* %u w:g_start* %u w:g_stop* %u "
                "w:tmr_rst_req* %u w:t_running* %u w:fifo_drop_stat* %u w:pin_od_mask* %u "
                f"w:sel_* %u w:t_irq* %u w:core_host_irq* %u {ci_comb}"
            ),
            "equiv_remove",
            "opt_clean",
            # Stage 4: Byte Engine (recoded one-hot FSM closes cleanly at -seq 2)
            f"equiv_induct -seq 2 w:u_be.* w:be_* %u {ci_comb2}",
            "equiv_remove",
            "opt_clean",
            # Stage 5: Barrel Core pipeline, 4x TX/RX FIFOs, and register-family slices
            f"equiv_induct -seq 1 w:u_core.ex_* w:u_core.id_* %u w:u_core.wheel* %u w:u_core.t_running* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.g_fifo?0?.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.g_fifo?1?.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.g_fifo?2?.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.g_fifo?3?.* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.t_x* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.t_y* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.t_rsr* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.t_tsr* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.t_div_cnt* {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.t_pc* w:u_core.t_rpt* %u {ci_comb}",
            f"equiv_induct -seq 1 w:u_core.* {ci_comb}",
            "equiv_remove",
            "opt_clean",
            # Stage 6: Close remaining combinational outputs, SRAM ports, and multi-cycle cells
            "equiv_simple -short",
            "equiv_induct -seq 1 t:$equiv %ci1:+$equiv[A,B] %ci2 %cie*:-$equiv",
            "equiv_remove",
            "opt_clean",
            "equiv_induct -seq 2 t:$equiv %ci1:+$equiv[A,B] %ci2 %cie*:-$equiv %ci2 %cie*:-$equiv",
            "equiv_remove",
            "opt_clean",
            "equiv_induct -seq 2 t:$equiv %ci1:+$equiv[A,B] %ci*:-$equiv",
            "equiv_remove",
            "opt_clean",
            "equiv_status -assert",
        ]

        ys_lines = [
            f"read_verilog -I{rtl_dir} {fl}",
            f"hierarchy -check -top {mod}",
            "proc",
            f"rename -hide */i:* */o:* {mod}/i:* %d {mod}/o:* %d",
            "flatten",
            "memory_map",
            split_cmd,
            *hide_cmds,
            "opt_expr",
            "opt_clean",
            "opt_dff",
            "opt_clean",
            split_cmd,
            "design -stash gold",
            *( [f"read_verilog {sram_bb}"] if has_sram else [] ),
            *libs_lines,
            f"read_verilog {extra_defines} {wrapped_gl}".strip(),
            f"hierarchy -check -top {mod}",
            "proc",
            "rename -hide c:* t:RM_IHPSG13* %d",
            (
                "rename -hide w:net* w:wire* w:hold* w:fanout* w:rebuffer* w:max_cap* "
                "w:input* w:output* w:sram_slew_* w:clknet* w:clkbuf* w:delaynet* "
                "w:delaybuf* w:place* w:clone* w:load_slew* w:split* w:_*"
                + ("".join(f" w:{b}?*?" for b in sorted(fsm_bare)))
            ),
            "flatten",
            "opt_clean",
            "opt_expr",
            "opt_dff",
            "opt_merge",
            "opt_clean",
            split_cmd,
            f"rename -hide w:* c:* %ci1 %d t:*DFF* %co1 %d t:*dff* %co1 %d i:* %d o:* %d{gate_hide_fsm}",
            "design -stash gate",
            *( [f"read_verilog {sram_bb}"] if has_sram else [] ),
            f"design -copy-from gold -as gold {mod}",
            f"design -copy-from gate -as gate {mod}",
            f"equiv_make {enc_opt}gold gate equiv",
            "hierarchy -top equiv",
            "opt_clean",
            *routed_stages,
        ]
        ys_file = tmp_dir / f"{mod}_routed_equiv.ys"
        eq_log = tmp_dir / f"{mod}_routed_equiv.log"
        ys_file.write_text("\n".join(ys_lines) + "\n", encoding="utf-8")

        t_eq = time.monotonic()
        p_eq = subprocess.run(
            ["yosys", "-q", "-l", str(eq_log), "-s", str(ys_file)],
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
        equiv_elapsed = round(time.monotonic() - t_eq, 2)
        log_text = eq_log.read_text(encoding="utf-8", errors="replace") if eq_log.exists() else (p_eq.stdout + "\n" + p_eq.stderr)
        n_total, n_proven, n_unproven = parse_equiv_log(log_text)
        rc = p_eq.returncode
    else:
        # Gate-netlist reader (supports Yosys internal $_* gate netlists and standalone PDK modules)
        if cell_libs:
            lib_defs = f"-DFUNCTIONAL -DUNIT_DELAY {extra_defines}".strip()
            libs_rd = " ".join(f"read_verilog {lib_defs} {lib};" for lib in cell_libs)
            gate_rd = f"{sram_rd}{libs_rd} read_verilog {extra_defines} {gl_path}; "
        else:
            gate_rd = f"{sram_rd}read_verilog -icells {extra_defines} {gl_path}; "

        enc_opt = f"-encfile {encfile} " if encfile else ""

        if is_top:
            # Cone-of-influence (COI) staged proof inside the single flattened `equiv` module:
            # Prove fast independent/core slices, Byte Engine, and the coupled bus/DMA-holdoff/
            # BE-events feedback kernel, then prune proven duplicate gate cones via
            # `equiv_remove; opt_clean` before the final full-module induction & assertion.
            stage_cmds: List[str] = []
            for sl, seq in TOP_COI_SLICES:
                sel = f"w:{sl} %ci1 t:$equiv %i %ci1:+$equiv[A,B] %ci*:-$equiv"
                stage_cmds.append(f"equiv_simple -short {sel}")
                stage_cmds.append(f"equiv_induct -seq {seq} {sel}")
            stage_cmds.append("equiv_simple -short")
            kwspec = " ".join(f"w:{k}" + (" %u" if i > 0 else "") for i, k in enumerate(TOP_KERNEL_WIRES))
            ksel = f"{kwspec} %ci1 t:$equiv %i %ci1:+$equiv[A,B] %ci*:-$equiv"
            stage_cmds.append(f"equiv_simple -short {ksel}")
            stage_cmds.append(f"equiv_induct {ksel}")
            stage_cmds.append("equiv_simple -short")
            stage_cmds.append("equiv_status")
            stage_cmds.append("equiv_remove")
            stage_cmds.append("opt_clean")
            for sl, seq in TOP_POST_KERNEL_SLICES:
                sel = f"w:{sl} %ci1 t:$equiv %i %ci1:+$equiv[A,B] %ci*:-$equiv"
                stage_cmds.append(f"equiv_simple -short {sel}")
                stage_cmds.append(f"equiv_induct -seq {seq} {sel}")
            stage_cmds.append("equiv_simple -short")
            stage_cmds.append("equiv_remove")
            stage_cmds.append("opt_clean")
            stage_cmds.append("equiv_simple")
            stage_cmds.append("equiv_induct t:$equiv %ci1:+$equiv[A,B] %ci*:-$equiv")
            stage_cmds.append("equiv_status -assert")
            prove_cmds = "; ".join(stage_cmds)
        else:
            prove_cmds = "equiv_simple -short; equiv_induct; equiv_status -assert"

        def _run_equiv_pass(use_splitnets: bool) -> Tuple[int, float, int, int, int, str]:
            sp = "splitnets; " if use_splitnets else ""
            eq_log = tmp_dir / f"{mod}_equiv{'_sp' if use_splitnets else ''}.log"
            if cell_libs:
                gold_prep = (
                    f"prep -top {mod} -flatten; memory_map; opt_expr; opt_clean; opt_dff; opt_clean; {sp}"
                )
                gate_prep = (
                    f"hierarchy -check -top {mod}; proc; "
                    "rename -hide c:* t:RM_IHPSG13* %d; "
                    "flatten; "
                    f"opt_clean; opt_expr; opt_dff; opt_merge; opt_clean; {sp}"
                )
            else:
                gold_prep = (
                    f"prep -top {mod} -flatten; memory_map; opt_expr; opt_clean; opt_dff; opt_clean; {sp}"
                )
                gate_prep = (
                    f"hierarchy -check -top {mod}; proc; flatten; opt_clean; {sp}"
                    "rename -hide w:* c:* %ci1 %d t:*DFF* %co1 %d t:*dff* %co1 %d i:* %d o:* %d; "
                )
            eq_script = (
                f"read_verilog -I{rtl_dir} {fl}; "
                f"{gold_prep}"
                "design -stash gold; "
                f"{gate_rd}"
                f"{gate_prep}"
                "design -stash gate; "
                f"{sram_rd}"
                f"design -copy-from gold -as gold {mod}; "
                f"design -copy-from gate -as gate {mod}; "
                f"equiv_make {enc_opt}gold gate equiv; "
                "hierarchy -top equiv; opt_clean; "
                f"{prove_cmds}"
            )
            t_eq = time.monotonic()
            p_eq = subprocess.run(
                ["yosys", "-l", str(eq_log), "-q", "-p", eq_script],
                capture_output=True,
                text=True,
                timeout=timeout_s,
            )
            el = round(time.monotonic() - t_eq, 2)
            txt = eq_log.read_text(encoding="utf-8", errors="replace") if eq_log.exists() else (p_eq.stdout + "\n" + p_eq.stderr)
            nt, np_, nu = parse_equiv_log(txt)
            return p_eq.returncode, el, nt, np_, nu, txt

        # For submodules: run word-grouped pass first (faster & preserves vector aliases like dpll lock_cnt);
        # automatically retry with bit-level `splitnets` if any width-trimmed vector wire (e.g. host_spi) leaves unproven cells.
        # For full-chip top: use `splitnets` directly so all embedded submodule width-trimmed wires match cleanly.
        if is_top:
            rc, equiv_elapsed, n_total, n_proven, n_unproven, log_text = _run_equiv_pass(use_splitnets=True)
        else:
            rc, equiv_elapsed, n_total, n_proven, n_unproven, log_text = _run_equiv_pass(use_splitnets=False)
            if not ((rc == 0) and (n_total > 0) and (n_unproven == 0)):
                rc2, el2, nt2, np2, nu2, txt2 = _run_equiv_pass(use_splitnets=True)
                equiv_elapsed = round(equiv_elapsed + el2, 2)
                if (rc2 == 0 and nt2 > 0 and nu2 == 0) or (nu2 < n_unproven):
                    rc, n_total, n_proven, n_unproven, log_text = rc2, nt2, np2, nu2, txt2

    proven = (rc == 0) and (n_total > 0) and (n_unproven == 0)
    pct = round(100.0 * n_proven / n_total, 2) if n_total > 0 else 0.0

    err_msg = ""
    if not proven:
        err_lines = [ln.strip() for ln in log_text.splitlines() if "ERROR:" in ln or "Unproven $equiv" in ln]
        err_msg = "\n".join(err_lines[-10:]) if err_lines else "Equivalence check failed"

    netlist_sha256 = sha256_file(gl_path) if gl_path.exists() else ""

    return {
        "module": mod,
        "is_top": is_top,
        "sram_blackboxes": sram_count,
        "sram_blackbox_cut_points": SRAM_CUT_POINTS.get(mod, []),
        "netlist_sha256": netlist_sha256,
        "fsm_recodings": fsm_recodings_meta,
        "synth_elapsed_s": synth_elapsed,
        "equiv_elapsed_s": equiv_elapsed,
        "total_elapsed_s": round(time.monotonic() - t_all, 2),
        "synth_stats": synth_stats,
        "equiv_cells_total": n_total,
        "equiv_cells_proven": n_proven,
        "equiv_cells_unproven": n_unproven,
        "proven_pct": pct,
        "proven": proven,
        "rc": rc,
        "error": err_msg,
    }


def _rel_display(path: Path, repo_root: Path) -> str:
    try:
        return str(path.resolve().relative_to(repo_root.resolve()))
    except ValueError:
        return path.name


def main() -> int:
    formal_dir = Path(__file__).resolve().parent
    verif_dir = formal_dir.parent
    v02_dir = verif_dir.parent
    repo_root = v02_dir.parent

    ap = argparse.ArgumentParser(description="Formal RTL === Gate-Level Equivalence Checker (Yosys equiv_induct)")
    ap.add_argument("--v02-rtl", type=Path, default=v02_dir / "rtl")
    ap.add_argument("--v01-src", type=Path, default=repo_root / "src")
    ap.add_argument("--gl-netlist", type=Path, default=None, help="External gate-level / routed PDK Verilog netlist to verify against golden RTL")
    ap.add_argument("--cell-lib", type=Path, action="append", default=[], help="Behavioral standard-cell library Verilog file(s) for external PDK netlist (repeatable)")
    ap.add_argument("--top", type=str, default="tt_um_lucasew0_braavos_v02", help="Top module name when verifying --gl-netlist")
    ap.add_argument("--encfile", type=Path, default=None, help="Optional FSM encoding file for equiv_make -encfile")
    ap.add_argument("--synth-log", type=Path, default=None, help="Optional LibreLane yosys-synthesis.log to auto-extract FSM recodings (auto-detected alongside --gl-netlist if omitted)")
    ap.add_argument("--extra-defines", type=str, default="", help="Extra Verilog defines for external GL netlist (e.g. '-DUSE_POWER_PINS')")
    ap.add_argument("--only", type=str, default="", help="Comma-separated subset of module names to verify")
    ap.add_argument("--workers", type=int, default=min(4, os.cpu_count() or 2), help="Parallel workers for equivalence checks")
    ap.add_argument("--timeout", type=int, default=1200, help="Per-target Yosys timeout in seconds")
    ap.add_argument("--json-out", type=Path, default=formal_dir / "equiv_gl_results.json")
    args = ap.parse_args()

    yosys_ver = subprocess.check_output(["yosys", "--version"], text=True).strip()
    sram_bb = args.v01_src / "sram_bb.v"
    all_targets = build_module_table(args.v02_rtl, args.v01_src)

    eff_synth_log = args.synth_log
    if args.gl_netlist is not None:
        if not args.gl_netlist.exists():
            raise SystemExit(f"ERROR: --gl-netlist not found: {args.gl_netlist}")
        if eff_synth_log is None and args.encfile is None:
            # Auto-detect sibling LibreLane 06-yosys-synthesis/yosys-synthesis.log
            # from standard <run>/final/nl/<top>.nl.v layout.
            cand = args.gl_netlist.resolve().parents[2] / "06-yosys-synthesis" / "yosys-synthesis.log"
            if cand.exists():
                eff_synth_log = cand
        matched = [t for t in all_targets if t[0] == args.top]
        if not matched:
            raise SystemExit(f"ERROR: --top '{args.top}' not in known module table")
        targets = matched
        mode = "routed_pdk_gl"
        gl_netlist_label = _rel_display(args.gl_netlist, repo_root)
        gl_netlist_sha256 = sha256_file(args.gl_netlist)
        cell_models = [
            {"path": _rel_display(c, repo_root), "sha256": sha256_file(c)}
            for c in args.cell_lib if c.exists()
        ]
    else:
        only_set = {x.strip() for x in args.only.split(",") if x.strip()} if args.only else set()
        targets = [t for t in all_targets if (not only_set or t[0] in only_set)]
        mode = "yosys_synth_gl"
        gl_netlist_label = "yosys_synth_abc_cmos_gates"
        gl_netlist_sha256 = ""
        cell_models = [{"path": "yosys_internal_$_cells", "gates": "AND,NAND,OR,NOR,XOR,XNOR,MUX,DFF"}]

    sanitized_argv = [_rel_display(Path(sys.argv[0]), repo_root)] + [
        _rel_display(Path(a), repo_root) if os.path.exists(a) else a
        for a in sys.argv[1:]
    ]
    exact_command = "python3 " + " ".join(sanitized_argv)

    tmp_dir = Path(tempfile.mkdtemp(prefix="braavos_equiv_gl_"))
    t_suite = time.monotonic()
    try:
        sub_targets = [t for t in targets if not t[2]]
        top_targets = [t for t in targets if t[2]]

        results_map: Dict[str, Dict[str, object]] = {}

        # Launch longest-job-first (top-level & heavy submodules first) across worker pool
        # so the 12 submodules finish in parallel while full-chip top runs.
        ordered_submit = list(reversed(targets))
        print(
            f"[Equiv/{mode}] Running {len(sub_targets)} RTL submodules + {len(top_targets)} full-chip top "
            f"equivalence checks ({args.workers} workers)...",
            flush=True,
        )
        with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.workers)) as ex:
            fut_map = {
                ex.submit(
                    verify_target,
                    mod, files, is_top, srams,
                    args.v02_rtl, sram_bb, tmp_dir,
                    args.gl_netlist, args.cell_lib or None, args.encfile, eff_synth_log, args.extra_defines, args.timeout,
                ): mod
                for mod, files, is_top, srams in ordered_submit
            }
            for fut in concurrent.futures.as_completed(fut_map):
                r = fut.result()
                results_map[str(r["module"])] = r
                tag = "EQUIV (100%)" if r["proven"] else "FAIL"
                kind = "TOP  " if r["is_top"] else "EQUIV"
                print(
                    f"  [{kind}] {r['module']:<28s} {tag:<14s} "
                    f"cells={r['equiv_cells_proven']:,}/{r['equiv_cells_total']:,} "
                    f"unproven={r['equiv_cells_unproven']} "
                    f"(syn={r['synth_elapsed_s']}s eq={r['equiv_elapsed_s']}s)",
                    flush=True,
                )
                if not r["proven"] and r["error"]:
                    print(f"          {r['error']}", flush=True)

        ordered_modules = [results_map[t[0]] for t in targets]
        sub_res = [r for r in ordered_modules if not r["is_top"]]
        top_res = [r for r in ordered_modules if r["is_top"]]

        n_sub_ok = sum(1 for r in sub_res if r["proven"])
        n_top_ok = sum(1 for r in top_res if r["proven"])
        n_ok = n_sub_ok + n_top_ok
        n_tot = len(ordered_modules)
        tot_eq_proven = sum(int(r["equiv_cells_proven"]) for r in ordered_modules)
        tot_eq_unproven = sum(int(r["equiv_cells_unproven"]) for r in ordered_modules)
        suite_elapsed = round(time.monotonic() - t_suite, 2)

        top_netlist_sha256 = (
            gl_netlist_sha256
            if mode == "routed_pdk_gl"
            else (str(top_res[0].get("netlist_sha256", "")) if top_res else "")
        )
        verdict_label = (
            "ROUTED PDK GL EQUIVALENT"
            if mode == "routed_pdk_gl"
            else "SYNTHESIZED GL EQUIVALENT (yosys_synth_gl, not routed PDK netlist)"
        )
        fsm_recodings = [rec for r in ordered_modules for rec in (r.get("fsm_recodings") or [])]

        payload = {
            "target": "BRAAVOS v0.4.1 RTL === Gate-Level Formal Equivalence (equiv_make + equiv_simple + equiv_induct)",
            "mode": mode,
            "is_routed_pdk_netlist": (mode == "routed_pdk_gl"),
            "command": exact_command,
            "yosys_version": yosys_ver,
            "gl_netlist": gl_netlist_label,
            "gl_netlist_sha256": top_netlist_sha256,
            "cell_libs": [_rel_display(c, repo_root) for c in args.cell_lib],
            "cell_models": cell_models,
            "fsm_recodings": fsm_recodings,
            "gate_clone_dedup": "opt_merge applied on behavioral gate netlist before equiv_make" if mode == "routed_pdk_gl" else "none",
            "reset_premises": (
                "Unconstrained inductive equivalence (equiv_simple + equiv_induct): "
                "all $equiv cells proven across arbitrary reachable and unreachable states "
                "without assuming reset or initial-state constraints."
            ),
            "sram_blackbox_module": "RM_IHPSG13_1P_512x16_c2_bm_bist",
            "sram_blackbox_def": _rel_display(sram_bb, repo_root),
            "sram_blackbox_def_sha256": sha256_file(sram_bb) if sram_bb.exists() else "",
            "sram_blackbox_cut_points": SRAM_CUT_POINTS["tt_um_lucasew0_braavos_v02"],
            "modules": ordered_modules,
            "summary": {
                "mode": mode,
                "verdict": verdict_label,
                "submodules_proven": n_sub_ok,
                "submodules_total": len(sub_res),
                "top_proven": (n_top_ok == len(top_res) and len(top_res) > 0),
                "targets_proven": n_ok,
                "targets_total": n_tot,
                "total_equiv_cells_proven": tot_eq_proven,
                "total_equiv_cells_unproven": tot_eq_unproven,
                "total_elapsed_s": suite_elapsed,
                "all_equivalent": (n_ok == n_tot and n_tot > 0 and tot_eq_unproven == 0),
            },
        }

        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(
            f"\nFormal Equivalence Summary [{mode}]: {n_sub_ok}/{len(sub_res)} submodules + "
            f"{n_top_ok}/{len(top_res)} full-chip top {verdict_label} "
            f"({tot_eq_proven:,} $equiv cells proven, {tot_eq_unproven} unproven, {suite_elapsed}s)"
        )
        return 0 if payload["summary"]["all_equivalent"] else 1
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
