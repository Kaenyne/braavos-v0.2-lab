"""Live RTL Cocotb Worker for Track 8E Expanded Adversarial Protocol-Space Stress.

Reuses the wire-level peer simulators and passive waveform decoders from
`v02/verif/test_proto_space_rtl.py` (without modifying it) to verify:
  - Shards of 500+ unseen blinded synthetic 7D protocols in parallel `vvp` workers
  - N-way (2-way, 3-way, and 4-way) concurrent multi-protocol tuples running
    simultaneously on the same 60 MHz clock edge on `tt_um_lucasew0_braavos_v02`
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import traceback
from typing import Any, Dict, List

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
for _p in (str(_THIS_DIR), str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02.compiler.backend import CompiledProtocol  # noqa: E402
from test_proto_space_rtl import (  # noqa: E402
    _crc_map_for_tids,
    preload_tx_fifos,
    reset_dut,
    run_protocol_peer,
    verify_protocol_post_run,
)


@cocotb.test()
async def test_wave8e_proto_space_adversarial_rtl(dut):
    """Execute one shard of blinded 7D protocols and N-way concurrent tuples live on RTL."""
    manifest_path = Path(os.environ["W8E_MANIFEST_JSON"])
    out_path = Path(os.environ["W8E_RTL_OUT_JSON"])
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())

    interior_out: List[Dict[str, Any]] = []
    tuples_out: List[Dict[str, Any]] = []
    failures: List[str] = []

    # -------------------------------------------------------------------------
    # Part 1: Blinded Unseen Interior Protocols (shard)
    # -------------------------------------------------------------------------
    for entry in manifest.get("interior", []):
        pid = entry["proto_id"]
        spec = entry["spec"]
        proto = CompiledProtocol.from_dict(entry["compiled"])
        tids = sorted(proto.threads.keys())
        step_map = entry["step_clks"]
        timing_cycles = entry["timing_cycles"]

        try:
            host, bus = await reset_dut(dut)
            await host.load_compiled(proto, start=False)
            await preload_tx_fifos(host, spec, tids)
            await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

            wire_res = await run_protocol_peer(dut, bus, spec, proto, tids, step_map, timing_cycles)
            await ClockCycles(dut.clk, 10)
            post_res = await verify_protocol_post_run(host, spec, tids, _crc_map_for_tids(proto, tids))
            bus.release_bank(0, 8)
            interior_out.append({
                "proto_id": pid,
                "passed": True,
                "wire": wire_res,
                "post": post_res,
            })
        except Exception as exc:
            err_msg = f"{type(exc).__name__}: {exc}"
            failures.append(f"{pid}: {err_msg}")
            interior_out.append({
                "proto_id": pid,
                "passed": False,
                "error": err_msg,
                "traceback": traceback.format_exc()[-600:],
            })

    # -------------------------------------------------------------------------
    # Part 2: N-Way Concurrent Multi-Protocol Tuples (2-way, 3-way, 4-way)
    # -------------------------------------------------------------------------
    for tentry in manifest.get("tuples", []):
        tid_str = tentry["tuple_id"]
        arity = int(tentry["arity"])
        members = tentry["members"]
        proto = CompiledProtocol.from_dict(tentry["compiled"])
        step_map = tentry["step_clks"]
        t_by_tid = tentry["timing_by_tid"]

        bus = None
        tasks = []
        try:
            host, bus = await reset_dut(dut)
            await host.load_compiled(proto, start=False)
            for m in members:
                await preload_tx_fifos(host, m["spec"], m["tids"])
            # Start ALL threads of ALL N protocols simultaneously on the exact same 60 MHz edge
            await host.write(D.csr_addr(D.G_CTRL), proto.thread_mask)

            for m in members:
                tc_m = [t_by_tid[str(t)] for t in m["tids"] if str(t) in t_by_tid]
                tasks.append(
                    cocotb.start_soon(
                        run_protocol_peer(dut, bus, m["spec"], proto, m["tids"], step_map, tc_m)
                    )
                )
            wire_results = []
            first_exc = None
            for tk in tasks:
                try:
                    wire_results.append(await tk)
                except Exception as tk_exc:
                    if first_exc is None:
                        first_exc = tk_exc
            if first_exc is not None:
                raise first_exc
            await ClockCycles(dut.clk, 10)

            member_reports = []
            for m, wres in zip(members, wire_results):
                pres = await verify_protocol_post_run(
                    host, m["spec"], m["tids"], _crc_map_for_tids(proto, m["tids"])
                )
                member_reports.append({"wire": wres, "post": pres})

            tuples_out.append({
                "tuple_id": tid_str,
                "arity": arity,
                "passed": True,
                "members": member_reports,
            })
        except Exception as exc:
            err_msg = f"{type(exc).__name__}: {exc}"
            failures.append(f"{tid_str}: {err_msg}")
            tuples_out.append({
                "tuple_id": tid_str,
                "arity": arity,
                "passed": False,
                "error": err_msg,
                "traceback": traceback.format_exc()[-600:],
            })
        finally:
            for tk in tasks:
                if not tk.done():
                    tk.cancel()
            if bus is not None:
                bus.release_bank(0, 8)

    out_path.write_text(
        json.dumps({"interior": interior_out, "tuples": tuples_out}, indent=2) + "\n",
        encoding="utf-8",
    )

    if failures:
        summary = "\n".join(failures[:15])
        raise AssertionError(f"{len(failures)} live RTL failure(s) in shard:\n{summary}")
