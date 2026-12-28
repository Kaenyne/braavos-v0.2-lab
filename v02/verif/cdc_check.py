#!/usr/bin/env python3
"""
Structural 2-FF Clock-Domain Crossing (CDC) Netlist Auditor for BRAAVOS v0.3.x.

Elaborates frozen BRAAVOS RTL (`v02/rtl/*.v` + shared `src/` primitives) or an
optional post-layout gate-level Verilog netlist into a Yosys bit-level JSON
netlist graph, then structurally traces every asynchronous external input port
(`ui_in[7:0]`, `uio_in[7:0]`, `rst_n`, `ena`) through gates and flip-flops.

Verification invariants:
  1. Every used external data pin (`ui_in[7:0]`, `uio_in[7:0]`) MUST enter a
     pure 2-FF synchronizer chain clocked by `clk`:
       - Zero combinational logic before Stage-1 FF (`D`) in RTL mode
         (in post-layout gate-level mode, only physical 1-input non-inverting
         buffers / hold delay cells and passive antenna diodes are permitted
         and explicitly counted).
       - Zero bypass fanout from the raw input pin (no combinational tap,
         no direct output feedthrough, no parallel FF sampling the same raw pin).
       - Zero combinational logic and zero bypass fanout between Stage-1 FF
         (`Q`) and Stage-2 FF (`D`) — Stage-1 `Q` MUST feed ONLY Stage-2 `D`
         (exact fanout = 1 logical sink).
       - Both Stage-1 and Stage-2 FFs MUST be clocked by the top-level `clk`
         domain (traced directly or through non-gating clock tree buffers).
  2. Reset input (`rst_n`) MUST enter a 2-FF synchronizer chain with zero
     bypass fanout. The single-input unate inversion `rst_a <= ~rst_n` before
     Stage-1 FF is explicitly detected, verified to be strictly 1-input unate
     (glitch-free), and reported as an advisory note rather than hidden.
  3. Unused enable port (`ena`) is explicitly audited and verified to have zero
     unsynchronized logical sinks.

Usage:
  python3 v02/verif/cdc_check.py --out v02/verif/results/cdc_audit_v034.json
  python3 v02/verif/cdc_check.py --netlist path/to/routed.v --out out.json
  python3 v02/verif/cdc_check.py --self-test
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple


REPO_ROOT = Path(__file__).resolve().parents[2]
TOP_MODULE = "tt_um_lucasew0_braavos_v02"

RTL_SOURCES_SHARED = [
    "src/sram_bb.v",
    "src/braavos_host_spi.v",
    "src/braavos_fifo.v",
    "src/braavos_crc.v",
    "src/braavos_byte_engine.v",
]

RTL_SOURCES_V02 = [
    "v02/rtl/braavos_v02_barrel_core.v",
    "v02/rtl/braavos_v02_pin_fe.v",
    "v02/rtl/braavos_v02_la_fuzzer.v",
    "v02/rtl/braavos_v02_dpll.v",
    "v02/rtl/ext1_pin_glitch_filter.v",
    "v02/rtl/ext2_thread_xbar_dma.v",
    "v02/rtl/ext3_tcam_auto_fuzzer.v",
    "v02/rtl/braavos_pair.v",
    "v02/rtl/braavos_v02_top.v",
]

# Yosys internal / RTL cell classification
YOSYS_FF_TYPES = {
    "$dff", "$dffe", "$sdff", "$sdffe", "$sdffce",
    "$adff", "$adffe", "$aldff", "$aldffe", "$dffsr", "$dffsre",
}
YOSYS_BUF_TYPES = {"$buf", "$_BUF_", "$pos"}
YOSYS_INV_TYPES = {"$not", "$_NOT_", "$logic_not"}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def git_head_sha(repo_root: Path) -> str:
    try:
        out = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=repo_root, text=True
        ).strip()
        return out
    except Exception:
        return "unknown"


def yosys_version() -> str:
    try:
        return subprocess.check_output(["yosys", "-V"], text=True).strip()
    except Exception:
        return "unknown"


def is_ff_cell(ctype: str) -> bool:
    if ctype in YOSYS_FF_TYPES or ctype.startswith("$_DFF_") or ctype.startswith("$_SDFF_") or ctype.startswith("$_DFFE_"):
        return True
    # IHP SG13CMOS5L / standard PDK DFF naming
    if re.match(r"^sg13cmos5l_df[a-z0-9_]+$", ctype):
        return True
    return False


def is_pure_buffer_cell(ctype: str) -> bool:
    if ctype in YOSYS_BUF_TYPES:
        return True
    if re.match(r"^sg13cmos5l_(buf|dlygate)[a-z0-9_]*$", ctype):
        return True
    return False


def is_single_inverter_cell(ctype: str) -> bool:
    if ctype in YOSYS_INV_TYPES:
        return True
    if re.match(r"^sg13cmos5l_inv_[a-z0-9_]+$", ctype):
        return True
    return False


def is_passive_diode_cell(ctype: str) -> bool:
    return ctype.startswith("sg13cmos5l_antenna")


def is_tie_cell(ctype: str) -> bool:
    return ctype in ("sg13cmos5l_tiehi", "sg13cmos5l_tielo")


def ff_clock_port(ctype: str, conns: Dict[str, Any]) -> Optional[str]:
    for cand in ("CLK", "C", "CP", "CK"):
        if cand in conns:
            return cand
    return None


def ff_data_port(ctype: str, conns: Dict[str, Any]) -> Optional[str]:
    if "D" in conns:
        return "D"
    return None


def ff_q_ports(ctype: str, conns: Dict[str, Any]) -> List[str]:
    return [p for p in ("Q", "Q_N", "QN") if p in conns]


def generate_pdk_blackbox_stubs(netlist_path: Path, stub_path: Path) -> None:
    """
    Scan a post-layout Verilog netlist for instantiated PDK/macro modules and emit
    minimal (* blackbox *) Verilog module declarations with accurate input/output
    port directions so Yosys can elaborate into JSON without external PDK libs.
    """
    text = netlist_path.read_text(encoding="utf-8", errors="replace")
    defined_modules = set(re.findall(r"\bmodule\s+(\w+)\b", text))

    # Collect referenced cells and their connected port names
    inst_re = re.compile(
        r"^\s*([A-Za-z_]\w*)\s+(?:\\[^\s]+|[A-Za-z_]\w*)\s*\((.*?)\)\s*;",
        re.M | re.S,
    )
    cell_ports: Dict[str, Set[str]] = {}
    for m in inst_re.finditer(text):
        ctype = m.group(1)
        if ctype in ("module", "endmodule", "assign", "wire", "reg", "input", "output", "inout"):
            continue
        if ctype in defined_modules:
            continue
        body = m.group(2)
        pnames = set(re.findall(r"\.(\w+)\s*\(", body))
        cell_ports.setdefault(ctype, set()).update(pnames)

    # Infer bit widths for bus ports (only SRAM macros have bus ports; stdcells are 1-bit)
    sram_bus_widths = {
        "A_ADDR": 9, "A_DIN": 16, "A_DOUT": 16, "A_BM": 16,
        "A_BIST_ADDR": 9, "A_BIST_DIN": 16, "A_BIST_BM": 16,
    }
    output_port_names = {"X", "Y", "Q", "Q_N", "QN", "S", "CO_N", "SUM", "L_HI", "L_LO", "A_DOUT"}

    lines = ["// Auto-generated blackbox stubs for Yosys structural CDC JSON elaboration"]
    for ctype, pnames in sorted(cell_ports.items()):
        sorted_ports = sorted(pnames)
        if sorted_ports:
            lines.append(f"(* blackbox *) module {ctype} ({', '.join(sorted_ports)});")
            for p in sorted_ports:
                direction = "output" if p in output_port_names else "input"
                if ctype.startswith("RM_IHPSG13_") and p in sram_bus_widths:
                    w = sram_bus_widths[p]
                    lines.append(f"  {direction} [{w-1}:0] {p};")
                else:
                    lines.append(f"  {direction} {p};")
            lines.append("endmodule")
        else:
            lines.append(f"(* blackbox *) module {ctype} (); endmodule")
    stub_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def elaborate_rtl_to_json(
    repo_root: Path,
    top_module: str,
    json_out: Path,
    extra_rtl_files: Optional[List[Path]] = None,
) -> None:
    if extra_rtl_files is not None:
        files = [str(p) for p in extra_rtl_files]
        inc_flag = "-Iv02/rtl"
    else:
        files = list(RTL_SOURCES_SHARED + RTL_SOURCES_V02)
        inc_flag = "-Iv02/rtl"

    cmd_lines = [f"read_verilog {inc_flag} " + " ".join(files)]
    cmd_lines.extend([
        f"hierarchy -check -top {top_module}",
        "proc",
        "flatten",
        "opt_clean",
        f"write_json {json_out}",
    ])
    yosys_script = "; ".join(cmd_lines)
    res = subprocess.run(
        ["yosys", "-q", "-p", yosys_script],
        cwd=repo_root,
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        raise RuntimeError(f"Yosys RTL elaboration failed:\n{res.stderr}\n{res.stdout}")


def elaborate_netlist_to_json(
    netlist_path: Path,
    top_module: str,
    json_out: Path,
) -> None:
    with tempfile.TemporaryDirectory(prefix="cdc_stub_") as td:
        stub_path = Path(td) / "pdk_stubs.v"
        generate_pdk_blackbox_stubs(netlist_path, stub_path)
        yosys_script = "; ".join([
            f"read_verilog {stub_path}",
            f"read_verilog {netlist_path}",
            f"hierarchy -check -top {top_module}",
            f"write_json {json_out}",
        ])
        res = subprocess.run(
            ["yosys", "-q", "-p", yosys_script],
            capture_output=True,
            text=True,
        )
        if res.returncode != 0:
            raise RuntimeError(f"Yosys netlist elaboration failed:\n{res.stderr}\n{res.stdout}")


class NetlistGraph:
    """Bit-level structural graph built from Yosys JSON."""

    def __init__(self, module_json: Dict[str, Any], mode: str):
        self.mode = mode  # "rtl" or "gatelevel"
        self.ports: Dict[str, Dict[str, Any]] = module_json["ports"]
        self.cells: Dict[str, Dict[str, Any]] = module_json["cells"]
        self.netnames: Dict[str, Dict[str, Any]] = module_json.get("netnames", {})

        # Map each integer net bit -> human-readable net names
        self.bit_names: Dict[int, List[str]] = {}
        for nname, ndata in self.netnames.items():
            bits = ndata.get("bits", [])
            hide = ndata.get("hide_name", 0)
            for idx, b in enumerate(bits):
                if isinstance(b, int):
                    label = nname if len(bits) == 1 else f"{nname}[{idx}]"
                    self.bit_names.setdefault(b, []).append((hide, label))
        for b in list(self.bit_names.keys()):
            # Sort non-hidden names first, shortest first
            self.bit_names[b] = [lbl for _, lbl in sorted(self.bit_names[b], key=lambda x: (x[0], len(x[1]), x[1]))]

        # Output port bits (to catch direct combinational feedthrough to top outputs)
        self.output_port_bits: Dict[int, List[str]] = {}
        for pname, pdata in self.ports.items():
            if pdata["direction"] == "output":
                bits = pdata["bits"]
                for idx, b in enumerate(bits):
                    if isinstance(b, int):
                        label = pname if len(bits) == 1 else f"{pname}[{idx}]"
                        self.output_port_bits.setdefault(b, []).append(label)

        # Build bit -> list of sink (cell_name, port_name, bit_index)
        self.bit_sinks: Dict[int, List[Tuple[str, str, int]]] = {}
        # Build bit -> list of drivers (cell_name, port_name, bit_index)
        self.bit_drivers: Dict[int, List[Tuple[str, str, int]]] = {}

        for cname, cdata in self.cells.items():
            pdirs = cdata.get("port_directions", {})
            for pname, bits in cdata.get("connections", {}).items():
                pdir = pdirs.get(pname, "input")
                for idx, b in enumerate(bits):
                    if not isinstance(b, int):
                        continue
                    if pdir in ("input", "inout"):
                        self.bit_sinks.setdefault(b, []).append((cname, pname, idx))
                    if pdir in ("output", "inout"):
                        self.bit_drivers.setdefault(b, []).append((cname, pname, idx))

        # Compute full `clk` clock-tree bit set (top clk port + buffers/inverters on clock tree)
        self.clk_tree_bits: Set[int] = self._trace_clock_tree("clk")

    def best_net_name(self, bit: int) -> str:
        names = self.bit_names.get(bit)
        if not names:
            return f"bit_{bit}"
        return names[0]

    def _trace_clock_tree(self, clk_port: str) -> Set[int]:
        if clk_port not in self.ports:
            return set()
        visited: Set[int] = set()
        q: deque[int] = deque()
        for b in self.ports[clk_port]["bits"]:
            if isinstance(b, int):
                visited.add(b)
                q.append(b)
        while q:
            b = q.popleft()
            for cname, pname, idx in self.bit_sinks.get(b, []):
                c = self.cells[cname]
                ctype = c["type"]
                if is_pure_buffer_cell(ctype) or is_single_inverter_cell(ctype):
                    pdirs = c.get("port_directions", {})
                    for op, obits in c["connections"].items():
                        if pdirs.get(op) == "output" and idx < len(obits):
                            ob = obits[idx]
                            if isinstance(ob, int) and ob not in visited:
                                visited.add(ob)
                                q.append(ob)
        return visited

    def _cell_output_bit_for_1to1(self, cname: str, in_idx: int) -> Optional[int]:
        c = self.cells[cname]
        pdirs = c.get("port_directions", {})
        for pname, bits in c["connections"].items():
            if pdirs.get(pname) == "output":
                if in_idx < len(bits) and isinstance(bits[in_idx], int):
                    return bits[in_idx]
        return None

    def _trace_to_next_ff_endpoints(
        self,
        start_bit: int,
        allow_single_inverter: bool,
        allow_gl_buffers: bool,
    ) -> Dict[str, Any]:
        """
        Traverse forward from `start_bit` across allowed transparent 1-input elements
        (buffers/delay cells in GL mode; optionally a single 1-input inverter for rst_n),
        recording every terminal endpoint reached:
          - FF data pins (`D`)
          - FF control pins (e.g., `ARST`, `SRST`, `EN`, `CLK`) -> violation!
          - Combinational logic gates (anything not allowed transparent) -> violation!
          - Top-level output port feedthrough -> violation!
          - Passive antenna diodes -> counted separately (harmless physical sink)
        """
        ff_d_endpoints: List[Dict[str, Any]] = []
        violations: List[Dict[str, Any]] = []
        traversed_buffers: List[str] = []
        traversed_inverters: List[str] = []
        antenna_diodes: List[str] = []

        # BFS state: (bit, inv_count, buf_chain, inv_chain)
        visited_bits: Set[int] = {start_bit}
        queue: deque[Tuple[int, int, List[str], List[str]]] = deque([(start_bit, 0, [], [])])

        while queue:
            bit, inv_cnt, bchain, ichain = queue.popleft()

            # Check direct feedthrough to any top-level output port
            if bit in self.output_port_bits:
                violations.append({
                    "kind": "output_port_feedthrough",
                    "net": self.best_net_name(bit),
                    "output_ports": self.output_port_bits[bit],
                })

            sinks = self.bit_sinks.get(bit, [])
            for cname, pname, idx in sinks:
                c = self.cells[cname]
                ctype = c["type"]

                # Passive antenna protection diode (0 logical fanout)
                if is_passive_diode_cell(ctype):
                    antenna_diodes.append(f"{cname}({ctype})")
                    continue

                # Flip-flop sink
                if is_ff_cell(ctype):
                    d_port = ff_data_port(ctype, c["connections"])
                    clk_port = ff_clock_port(ctype, c["connections"])
                    clk_bits = c["connections"].get(clk_port, []) if clk_port else []
                    clk_bit = clk_bits[0] if clk_bits and isinstance(clk_bits[0], int) else None
                    on_clk_tree = (clk_bit in self.clk_tree_bits) if clk_bit is not None else False

                    if pname == d_port:
                        # Find Q output bit for this bit slice
                        q_bit = None
                        q_port_used = None
                        for qp in ff_q_ports(ctype, c["connections"]):
                            qbits = c["connections"][qp]
                            if idx < len(qbits) and isinstance(qbits[idx], int):
                                q_bit = qbits[idx]
                                q_port_used = qp
                                break
                        # Check async reset pin if present
                        arst_info = None
                        for rp in ("ARST", "RESET_B", "SET_B", "SRST"):
                            if rp in c["connections"]:
                                rbits = c["connections"][rp]
                                arst_info = {
                                    "port": rp,
                                    "bits": [
                                        (self.best_net_name(rb) if isinstance(rb, int) else rb)
                                        for rb in rbits
                                    ],
                                }
                        ff_d_endpoints.append({
                            "cell": cname,
                            "type": ctype,
                            "d_port": pname,
                            "bit_index": idx,
                            "q_port": q_port_used,
                            "q_bit": q_bit,
                            "q_net": self.best_net_name(q_bit) if q_bit is not None else None,
                            "clk_on_top_clk_tree": on_clk_tree,
                            "clk_net": self.best_net_name(clk_bit) if clk_bit is not None else None,
                            "reset_pin": arst_info,
                            "buffers_before": list(bchain),
                            "inverters_before": list(ichain),
                        })
                    else:
                        violations.append({
                            "kind": "ff_non_data_pin_sink",
                            "cell": cname,
                            "type": ctype,
                            "port": pname,
                            "net": self.best_net_name(bit),
                        })
                    continue

                # Pure buffer / hold delay cell (allowed only in gate-level mode)
                if is_pure_buffer_cell(ctype) and allow_gl_buffers:
                    out_bit = self._cell_output_bit_for_1to1(cname, idx)
                    traversed_buffers.append(f"{cname}({ctype})")
                    if out_bit is not None and out_bit not in visited_bits:
                        visited_bits.add(out_bit)
                        queue.append((out_bit, inv_cnt, bchain + [f"{cname}({ctype})"], ichain))
                    continue

                # Single 1-input inverter (only allowed when explicitly checking rst_n)
                if is_single_inverter_cell(ctype) and allow_single_inverter and inv_cnt == 0:
                    out_bit = self._cell_output_bit_for_1to1(cname, idx)
                    traversed_inverters.append(f"{cname}({ctype})")
                    if out_bit is not None and out_bit not in visited_bits:
                        visited_bits.add(out_bit)
                        queue.append((out_bit, inv_cnt + 1, bchain, ichain + [f"{cname}({ctype})"]))
                    continue

                # Anything else is a combinational gate or unexpected cell -> CDC violation!
                violations.append({
                    "kind": "combinational_logic_in_sync_path",
                    "cell": cname,
                    "type": ctype,
                    "port": pname,
                    "net": self.best_net_name(bit),
                })

        return {
            "ff_d_endpoints": ff_d_endpoints,
            "violations": violations,
            "buffers_traversed": traversed_buffers,
            "inverters_traversed": traversed_inverters,
            "antenna_diodes": antenna_diodes,
        }

    def audit_async_pin(
        self,
        port_name: str,
        bit_idx: int,
        bit_id: int,
        role: str,  # "data", "reset", "unused_enable"
    ) -> Dict[str, Any]:
        pin_label = f"{port_name}[{bit_idx}]" if len(self.ports[port_name]["bits"]) > 1 else port_name
        allow_gl_buffers = (self.mode == "gatelevel")
        allow_inv_s1 = (role == "reset")

        # Check unused enable port
        direct_sinks = self.bit_sinks.get(bit_id, [])
        if role == "unused_enable":
            if len(direct_sinks) == 0 and bit_id not in self.output_port_bits:
                return {
                    "pin": pin_label,
                    "role": role,
                    "status": "PASS_UNUSED",
                    "direct_sinks": 0,
                    "note": "Port has zero logical sinks in elaborated netlist (intentionally unused Tiny Tapeout enable).",
                }
            # If it IS used, audit it as a strict data pin!

        # Stage 1 trace: port -> FF1
        s1 = self._trace_to_next_ff_endpoints(
            start_bit=bit_id,
            allow_single_inverter=allow_inv_s1,
            allow_gl_buffers=allow_gl_buffers,
        )

        issues: List[str] = []
        advisories: List[str] = []

        if s1["violations"]:
            for v in s1["violations"]:
                issues.append(f"Pre-stage-1 violation ({v['kind']}): {v.get('cell', v.get('output_ports'))} [{v.get('type', '')}]")

        if len(s1["ff_d_endpoints"]) == 0:
            issues.append("No Stage-1 flip-flop reached from external input pin.")
            return {
                "pin": pin_label,
                "role": role,
                "status": "FAIL",
                "stage1": s1,
                "stage2": None,
                "issues": issues,
                "advisories": advisories,
            }

        if len(s1["ff_d_endpoints"]) > 1:
            issues.append(
                f"Bypass/parallel fanout before Stage-1 FF: pin fans out to {len(s1['ff_d_endpoints'])} FFs "
                f"({[e['cell'] for e in s1['ff_d_endpoints']]})."
            )

        ff1 = s1["ff_d_endpoints"][0]
        if not ff1["clk_on_top_clk_tree"]:
            issues.append(f"Stage-1 FF {ff1['cell']} is NOT clocked by top-level `clk` tree (clk_net={ff1['clk_net']}).")

        if role == "reset" and len(s1["inverters_traversed"]) == 1:
            advisories.append(
                f"Benign single-input unate inverter ({s1['inverters_traversed'][0]}) before Stage-1 FF "
                f"(implements active-high `rst_a <= ~rst_n`). Physically glitch-free (1-input unate function), "
                f"zero bypass fanout; synchronous reset requires >=2 clock cycles of `rst_n == 0` to assert `rst`."
            )
        elif role == "data" and len(s1["inverters_traversed"]) > 0:
            issues.append(f"Unexpected inverter(s) before Stage-1 FF on data pin: {s1['inverters_traversed']}")

        # Stage 2 trace: FF1.Q -> FF2.D (NEVER allow inverter between FF1 and FF2!)
        if ff1["q_bit"] is None:
            issues.append(f"Stage-1 FF {ff1['cell']} has no connected Q output.")
            return {
                "pin": pin_label,
                "role": role,
                "status": "FAIL",
                "stage1": s1,
                "stage2": None,
                "issues": issues,
                "advisories": advisories,
            }

        s2 = self._trace_to_next_ff_endpoints(
            start_bit=ff1["q_bit"],
            allow_single_inverter=False,
            allow_gl_buffers=allow_gl_buffers,
        )

        if s2["violations"]:
            for v in s2["violations"]:
                issues.append(f"Inter-stage (FF1->FF2) violation ({v['kind']}): {v.get('cell', v.get('output_ports'))} [{v.get('type', '')}]")

        if len(s2["ff_d_endpoints"]) == 0:
            issues.append("Stage-1 FF Q does NOT feed a Stage-2 synchronizer FF (single-FF CDC!).")
        elif len(s2["ff_d_endpoints"]) > 1:
            issues.append(
                f"Inter-stage bypass fanout from Stage-1 FF Q: fans out to {len(s2['ff_d_endpoints'])} FFs "
                f"({[e['cell'] for e in s2['ff_d_endpoints']]})."
            )

        ff2 = s2["ff_d_endpoints"][0] if s2["ff_d_endpoints"] else None
        if ff2 is not None and not ff2["clk_on_top_clk_tree"]:
            issues.append(f"Stage-2 FF {ff2['cell']} is NOT clocked by top-level `clk` tree (clk_net={ff2['clk_net']}).")

        # Count downstream sinks after Stage-2 FF (informational)
        s2_downstream_sinks = len(self.bit_sinks.get(ff2["q_bit"], [])) if (ff2 and ff2["q_bit"] is not None) else 0

        if issues:
            status = "FAIL"
        elif advisories:
            status = "PASS_WITH_ADVISORY"
        else:
            status = "PASS"

        return {
            "pin": pin_label,
            "role": role,
            "status": status,
            "stage1_ff": {
                "cell": ff1["cell"],
                "type": ff1["type"],
                "q_net": ff1["q_net"],
                "clk_on_top_clk_tree": ff1["clk_on_top_clk_tree"],
                "buffers_before": ff1["buffers_before"],
                "inverters_before": ff1["inverters_before"],
                "antenna_diodes": s1["antenna_diodes"],
                "reset_pin": ff1["reset_pin"],
            },
            "stage2_ff": (
                {
                    "cell": ff2["cell"],
                    "type": ff2["type"],
                    "q_net": ff2["q_net"],
                    "clk_on_top_clk_tree": ff2["clk_on_top_clk_tree"],
                    "buffers_before": ff2["buffers_before"],
                    "inverters_before": ff2["inverters_before"],
                    "antenna_diodes": s2["antenna_diodes"],
                    "reset_pin": ff2["reset_pin"],
                    "downstream_sink_count": s2_downstream_sinks,
                }
                if ff2 is not None
                else None
            ),
            "combinational_gates_before_s1": len(s1["violations"]) + len(s1["inverters_traversed"]),
            "combinational_gates_between_s1_s2": len(s2["violations"]) + len(s2["inverters_traversed"]),
            "bypass_fanout_detected": (
                len(s1["ff_d_endpoints"]) != 1
                or len(s1["violations"]) > 0
                or len(s2["ff_d_endpoints"]) != 1
                or len(s2["violations"]) > 0
            ),
            "issues": issues,
            "advisories": advisories,
        }


def run_cdc_audit(
    mode: str,
    repo_root: Path,
    top_module: str = TOP_MODULE,
    netlist_path: Optional[Path] = None,
    extra_rtl_files: Optional[List[Path]] = None,
) -> Dict[str, Any]:
    with tempfile.TemporaryDirectory(prefix="braavos_cdc_") as td:
        json_path = Path(td) / "design.json"
        if mode == "rtl":
            elaborate_rtl_to_json(repo_root, top_module, json_path, extra_rtl_files=extra_rtl_files)
            input_desc = "v02/rtl/*.v + shared src/ primitives"
            input_sha = None
        elif mode == "gatelevel":
            assert netlist_path is not None
            elaborate_netlist_to_json(netlist_path, top_module, json_path)
            input_desc = netlist_path.name
            input_sha = sha256_file(netlist_path)
        else:
            raise ValueError(f"Unsupported mode: {mode}")

        data = json.loads(json_path.read_text(encoding="utf-8"))

    if top_module not in data.get("modules", {}):
        raise RuntimeError(f"Top module `{top_module}` not found in Yosys JSON.")

    mod = data["modules"][top_module]
    graph = NetlistGraph(mod, mode=mode)

    pin_results: List[Dict[str, Any]] = []

    # Audit every async input port in canonical order
    port_plan = [
        ("ui_in", "data"),
        ("uio_in", "data"),
        ("rst_n", "reset"),
        ("ena", "unused_enable"),
    ]
    for pname, role in port_plan:
        if pname not in graph.ports:
            pin_results.append({
                "pin": pname,
                "role": role,
                "status": "FAIL",
                "issues": [f"Expected input port `{pname}` missing from module `{top_module}`."],
                "advisories": [],
            })
            continue
        bits = graph.ports[pname]["bits"]
        for idx, b in enumerate(bits):
            if not isinstance(b, int):
                pin_results.append({
                    "pin": f"{pname}[{idx}]",
                    "role": role,
                    "status": "FAIL",
                    "issues": [f"Port bit is constant `{b}` instead of a signal net."],
                    "advisories": [],
                })
                continue
            pin_results.append(graph.audit_async_pin(pname, idx, b, role))

    # Also verify no unexpected extra input ports exist besides clk + audited set
    expected_inputs = {"clk", "ui_in", "uio_in", "rst_n", "ena"}
    actual_inputs = {p for p, d in graph.ports.items() if d["direction"] == "input"}
    extra_inputs = sorted(actual_inputs - expected_inputs)
    for ep in extra_inputs:
        for idx, b in enumerate(graph.ports[ep]["bits"]):
            if isinstance(b, int):
                pin_results.append(graph.audit_async_pin(ep, idx, b, "data"))

    data_pins = [r for r in pin_results if r["role"] == "data"]
    reset_pins = [r for r in pin_results if r["role"] == "reset"]
    unused_pins = [r for r in pin_results if r["role"] == "unused_enable"]

    fail_count = sum(1 for r in pin_results if r["status"] == "FAIL")
    advisory_count = sum(1 for r in pin_results if r["status"] == "PASS_WITH_ADVISORY")
    data_pass_count = sum(1 for r in data_pins if r["status"] == "PASS")

    rtl_hashes = {}
    if mode == "rtl" and extra_rtl_files is None:
        for rel in RTL_SOURCES_SHARED + RTL_SOURCES_V02:
            rtl_hashes[rel] = sha256_file(repo_root / rel)

    verdict = "PASS" if fail_count == 0 else "FAIL"

    return {
        "schema": "braavos.cdc_audit.v1",
        "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "git_head": git_head_sha(repo_root),
        "yosys_version": yosys_version(),
        "mode": mode,
        "top_module": top_module,
        "input_source": input_desc,
        "netlist_sha256": input_sha,
        "rtl_sha256": rtl_hashes if rtl_hashes else None,
        "summary": {
            "verdict": verdict,
            "total_async_pins_audited": len(pin_results),
            "data_pins_total": len(data_pins),
            "data_pins_pure_2ff_pass": data_pass_count,
            "reset_pins_total": len(reset_pins),
            "reset_pins_pass_with_advisory": sum(1 for r in reset_pins if r["status"] == "PASS_WITH_ADVISORY"),
            "unused_pins_total": len(unused_pins),
            "unused_pins_zero_sinks": sum(1 for r in unused_pins if r["status"] == "PASS_UNUSED"),
            "failures": fail_count,
            "advisories": advisory_count,
            "clk_tree_net_count": len(graph.clk_tree_bits),
            "total_cells_in_module": len(graph.cells),
        },
        "pins": pin_results,
    }


def run_negative_self_tests() -> Tuple[bool, List[Dict[str, Any]]]:
    """
    Prove the CDC checker detects real CDC bugs by running it on 3 synthetic
    buggy top modules in a temporary directory (never touching repository files):
      1. Combinational gate before Stage-1 FF on `ui_in[0]` -> MUST FAIL
      2. Bypass fanout from Stage-1 FF `ui_s1[3]` to logic -> MUST FAIL
      3. Single-FF synchronizer (missing Stage-2 FF) on `uio_in[2]` -> MUST FAIL
    """
    cases = [
        (
            "comb_before_s1",
            """
            module tt_um_lucasew0_braavos_v02 (
              input wire [7:0] ui_in, output wire [7:0] uo_out,
              input wire [7:0] uio_in, output wire [7:0] uio_out, output wire [7:0] uio_oe,
              input wire ena, input wire clk, input wire rst_n
            );
              reg rst_a, rst;
              reg [7:0] ui_s1, ui_s2, uio_s1, uio_s2;
              always @(posedge clk) begin
                rst_a <= ~rst_n; rst <= rst_a;
                ui_s1 <= {ui_in[7:1], ui_in[0] & rst};
                ui_s2 <= ui_s1;
                uio_s1 <= uio_in; uio_s2 <= uio_s1;
              end
              assign uo_out = ui_s2; assign uio_out = uio_s2; assign uio_oe = 8'h00;
            endmodule
            """,
            "ui_in[0]",
        ),
        (
            "bypass_from_s1",
            """
            module tt_um_lucasew0_braavos_v02 (
              input wire [7:0] ui_in, output wire [7:0] uo_out,
              input wire [7:0] uio_in, output wire [7:0] uio_out, output wire [7:0] uio_oe,
              input wire ena, input wire clk, input wire rst_n
            );
              reg rst_a, rst;
              reg [7:0] ui_s1, ui_s2, uio_s1, uio_s2;
              always @(posedge clk) begin
                rst_a <= ~rst_n; rst <= rst_a;
                ui_s1 <= ui_in; ui_s2 <= ui_s1;
                uio_s1 <= uio_in; uio_s2 <= uio_s1;
              end
              assign uo_out = {ui_s2[7:4], ui_s1[3], ui_s2[2:0]};
              assign uio_out = uio_s2; assign uio_oe = 8'h00;
            endmodule
            """,
            "ui_in[3]",
        ),
        (
            "single_ff_only",
            """
            module tt_um_lucasew0_braavos_v02 (
              input wire [7:0] ui_in, output wire [7:0] uo_out,
              input wire [7:0] uio_in, output wire [7:0] uio_out, output wire [7:0] uio_oe,
              input wire ena, input wire clk, input wire rst_n
            );
              reg rst_a, rst;
              reg [7:0] ui_s1, ui_s2, uio_s1, uio_s2;
              always @(posedge clk) begin
                rst_a <= ~rst_n; rst <= rst_a;
                ui_s1 <= ui_in; ui_s2 <= ui_s1;
                uio_s1 <= uio_in;
                uio_s2 <= {uio_s1[7:3], uio_s1[2] ^ rst, uio_s1[1:0]};
              end
              assign uo_out = ui_s2; assign uio_out = uio_s2; assign uio_oe = 8'h00;
            endmodule
            """,
            "uio_in[2]",
        ),
    ]
    results = []
    all_caught = True
    with tempfile.TemporaryDirectory(prefix="cdc_selftest_") as td:
        for name, vsrc, expected_fail_pin in cases:
            vp = Path(td) / f"{name}.v"
            vp.write_text(vsrc, encoding="utf-8")
            rep = run_cdc_audit("rtl", REPO_ROOT, TOP_MODULE, extra_rtl_files=[vp])
            pin_map = {p["pin"]: p["status"] for p in rep["pins"]}
            caught = (rep["summary"]["verdict"] == "FAIL" and pin_map.get(expected_fail_pin) == "FAIL")
            if not caught:
                all_caught = False
            results.append({
                "case": name,
                "expected_fail_pin": expected_fail_pin,
                "observed_verdict": rep["summary"]["verdict"],
                "observed_pin_status": pin_map.get(expected_fail_pin),
                "caught": caught,
            })
    return all_caught, results


def print_human_summary(report: Dict[str, Any]) -> None:
    s = report["summary"]
    print(f"=== BRAAVOS Structural 2-FF CDC Audit ({report['mode'].upper()}) ===")
    print(f"Top module   : {report['top_module']}")
    print(f"Input source : {report['input_source']}")
    print(f"Yosys        : {report['yosys_version']}")
    print(f"Verdict      : {s['verdict']}")
    print(f"Data pins    : {s['data_pins_pure_2ff_pass']}/{s['data_pins_total']} PURE 2-FF PASS")
    print(f"Reset pins   : {s['reset_pins_pass_with_advisory']}/{s['reset_pins_total']} 2-FF PASS (with advisory)")
    print(f"Unused pins  : {s['unused_pins_zero_sinks']}/{s['unused_pins_total']} ZERO SINKS")
    print(f"Failures     : {s['failures']} | Advisories: {s['advisories']}")
    print("")
    for p in report["pins"]:
        s1 = p.get("stage1_ff")
        s2 = p.get("stage2_ff")
        chain = ""
        if s1 and s2:
            chain = f"  {s1['q_net']} ({s1['type']}) -> {s2['q_net']} ({s2['type']}) [sinks={s2['downstream_sink_count']}]"
        print(f"  [{p['status']:18s}] {p['pin']:10s}{chain}")
        for adv in p.get("advisories", []):
            print(f"      ADVISORY: {adv}")
        for iss in p.get("issues", []):
            print(f"      ISSUE:    {iss}")


def main() -> int:
    ap = argparse.ArgumentParser(description="BRAAVOS structural 2-FF CDC netlist auditor")
    ap.add_argument("--netlist", type=Path, default=None, help="Optional post-layout gate-level Verilog netlist")
    ap.add_argument("--top", default=TOP_MODULE, help=f"Top module name (default: {TOP_MODULE})")
    ap.add_argument("--out", type=Path, default=None, help="Path to write JSON audit report")
    ap.add_argument("--self-test", action="store_true", help="Run synthetic negative self-tests (proves detector catches CDC bugs)")
    args = ap.parse_args()

    mode = "gatelevel" if args.netlist is not None else "rtl"
    report = run_cdc_audit(mode=mode, repo_root=REPO_ROOT, top_module=args.top, netlist_path=args.netlist)

    if args.self_test:
        ok, st_res = run_negative_self_tests()
        report["negative_self_tests"] = {"all_caught": ok, "cases": st_res}
        if not ok:
            print("ERROR: Negative self-test failed to catch a synthetic CDC bug!", file=sys.stderr)
            return 2

    print_human_summary(report)
    if args.self_test:
        print("\nNegative self-tests:")
        for c in report["negative_self_tests"]["cases"]:
            print(f"  [{'CAUGHT' if c['caught'] else 'MISSED'}] {c['case']} ({c['expected_fail_pin']} -> {c['observed_pin_status']})")

    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"\nWrote CDC audit JSON to {args.out}")

    return 0 if report["summary"]["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
