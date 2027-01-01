"""
BRAAVOS v0.2/v0.4 VLIW Protocol Compiler — Command-Line Interface.

Usage:
  python3 -m v02.compiler.cli path/to/proto.bproto [--report] [--json out.json] [--bitrate 1500000]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from typing import Any, Dict, Optional

from .backend import compile_protocol
from .errors import CompilerError
from .frontend import parse_bproto
from .ir import (
    build_checked_properties,
    build_release_profile,
    count_unchecked_wait_delay_loops,
)


def _format_checked_properties_block(
    release_profile: Dict[str, Any],
    checked_properties: Dict[str, Any],
) -> str:
    """Format human-readable Release Profile & Checked Properties summary block."""
    rtc_val = checked_properties.get("rtc_admitted")
    if rtc_val is True:
        rtc_str = "ADMITTED"
    elif rtc_val is False:
        rtc_str = "REJECTED"
    else:
        rtc_str = "SKIPPED (--no-rtc)"
    od_mask = int(checked_properties.get("hw_od_mask", 0)) & 0xFF
    od_str = f"0x{od_mask:02X} (HW clamp active)" if od_mask else "0x00 (none)"
    min_rev = int(release_profile.get("min_hw_rev_code", 0))
    chip_id = int(release_profile.get("chip_id", 0xC402))
    lines = [
        "Release Profile:",
        (
            f"  hw_rev={release_profile.get('hw_rev')} "
            f"min_hw_rev_code=0x{min_rev:04X} "
            f"chip_id=0x{chip_id:04X} "
            f"sys_clk_hz={release_profile.get('sys_clk_hz')}"
        ),
        "Checked Properties:",
        f"  rate_checked_regions       : {checked_properties.get('rate_checked_regions', 0)}",
        f"  unchecked_wait_delay_loops : {checked_properties.get('unchecked_wait_delay_loops', 0)}",
        (
            f"  edge_windows_checked       : {checked_properties.get('edge_windows_checked', False)} "
            f"(edge_mode={checked_properties.get('edge_mode', 'rate_tol')})"
        ),
        f"  rtc_admitted               : {rtc_str}",
        f"  pin_safety_checked         : {checked_properties.get('pin_safety_checked', True)}",
        f"  hw_od_mask                 : {od_str}",
    ]
    return "\n".join(lines)


def _format_cli_report(
    compiled,
    hw_rev: str,
    rtc_report=None,
    release_profile: Optional[Dict[str, Any]] = None,
    checked_properties: Optional[Dict[str, Any]] = None,
) -> str:
    """Format compile report with Hardware Rev header, Checked Properties, and optional RTC report."""
    rep_lines = compiled.format_report().splitlines()
    out_lines = []
    inserted = False
    for line in rep_lines:
        out_lines.append(line)
        if not inserted and line.startswith("System Clock :"):
            out_lines.append(f"Hardware Rev : {hw_rev}")
            inserted = True
    if not inserted:
        out_lines.append(f"Hardware Rev : {hw_rev}")
    if release_profile is not None and checked_properties is not None:
        out_lines.append("")
        out_lines.append(_format_checked_properties_block(release_profile, checked_properties))
    if rtc_report is not None:
        out_lines.append("")
        out_lines.append(rtc_report.format_report())
    return "\n".join(out_lines)


def _resolve_edge_mode(args: argparse.Namespace) -> str:
    if args.uart_abs_edge or args.uart_4rx_dpll:
        return "uart_abs_edge"
    if args.abs_edge or args.adv_superopt:
        return "abs_edge"
    if args.superopt:
        return "superopt"
    return "rate_tol"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        prog="braavos-bproto",
        description="Compile BRAAVOS v0.2/v0.4 .bproto protocol specifications to unified VLIW images.",
    )
    ap.add_argument("input", help="Path to .bproto source file")
    ap.add_argument("--json", dest="json_out", default=None, help="Write unified JSON load image to file")
    ap.add_argument("--report", action="store_true", help="Print compile and static-timing schedule report")
    ap.add_argument("--bitrate", type=float, default=None, help="Override protocol bitrate in bps")
    ap.add_argument("--clock", type=float, default=None, help="Override system clock in Hz")
    ap.add_argument(
        "--strict-rate-tol",
        dest="strict_rate_tol",
        type=float,
        default=None,
        metavar="PCT",
        help="Enforce strict two-sided rate tolerance in percent (e.g. 2.0) across all at_rate regions",
    )
    rtc_group = ap.add_mutually_exclusive_group()
    rtc_group.add_argument(
        "--rtc",
        dest="rtc",
        action="store_true",
        default=True,
        help="Run whole-chip Real-Time Calculus (RTC) resource admission verification (enabled by default)",
    )
    rtc_group.add_argument(
        "--no-rtc",
        dest="rtc",
        action="store_false",
        help="Skip whole-chip Real-Time Calculus (RTC) resource admission verification",
    )
    ap.add_argument(
        "--superopt",
        action="store_true",
        help="Run bounded adversarial VLIW superoptimizer (maximizes timing robustness & concurrency)",
    )
    ap.add_argument(
        "--uart-abs-edge",
        dest="uart_abs_edge",
        action="store_true",
        help="Opt-in canonical 8N1 UART absolute-edge scheduler (implies --superopt)",
    )
    ap.add_argument(
        "--uart-4rx-dpll",
        dest="uart_4rx_dpll",
        action="store_true",
        help="Opt-in 2x hardware-DPLL + fast-wheel 4-way 8N1 UART RX scheduler (implies --superopt)",
    )
    ap.add_argument(
        "--abs-edge",
        dest="abs_edge",
        action="store_true",
        help="Opt-in generalized Bresenham absolute-edge loop unroller (implies --superopt)",
    )
    ap.add_argument(
        "--adv-superopt",
        dest="adv_superopt",
        action="store_true",
        help="Opt-in adversarial instruction-structure superoptimizer + abs-edge (implies --superopt)",
    )
    ap.add_argument(
        "--hw-rev",
        dest="hw_rev",
        choices=("v0.3", "v0.4"),
        default="v0.4",
        help="Target silicon revision for RTC admission & superoptimizer (default: v0.4)",
    )
    ap.add_argument(
        "--lockstep-twins",
        dest="lockstep_twins",
        action="store_true",
        help=(
            "Transform a 1-thread (1- or 2-wire uio[0..5]) protocol into a hardware-monitored "
            "Lockstep Twin image (T0+T1 on [0,1,0,1] + 60 MHz Pin-CLC 0 XOR + TCAM 1-clk Hi-Z release)"
        ),
    )
    args = ap.parse_args(argv)

    if args.strict_rate_tol is not None and (
        not math.isfinite(args.strict_rate_tol) or args.strict_rate_tol < 0.0
    ):
        print(
            f"error: invalid --strict-rate-tol {args.strict_rate_tol!r}: must be a finite number >= 0",
            file=sys.stderr,
        )
        return 1

    # Read input file cleanly (never dump a raw Python traceback on missing/unreadable input)
    input_path = str(args.input)
    try:
        with open(input_path, "r", encoding="utf-8") as f:
            source = f.read()
    except FileNotFoundError:
        print(
            f"error: input .bproto file not found: {input_path!r} "
            f"(check the path and try again)",
            file=sys.stderr,
        )
        return 1
    except IsADirectoryError:
        print(
            f"error: input path is a directory, expected a .bproto source file: {input_path!r}",
            file=sys.stderr,
        )
        return 1
    except PermissionError:
        print(
            f"error: permission denied reading input .bproto file: {input_path!r}",
            file=sys.stderr,
        )
        return 1
    except UnicodeDecodeError as exc:
        print(
            f"error: input file {input_path!r} is not valid UTF-8 text ({exc})",
            file=sys.stderr,
        )
        return 1
    except OSError as exc:
        print(
            f"error: failed to read input file {input_path!r}: {exc}",
            file=sys.stderr,
        )
        return 1

    hw_rev = str(args.hw_rev)
    use_superopt = bool(
        args.superopt
        or args.uart_abs_edge
        or args.uart_4rx_dpll
        or args.abs_edge
        or args.adv_superopt
    )
    so_cfg = None
    if use_superopt and (
        args.uart_abs_edge
        or args.uart_4rx_dpll
        or args.abs_edge
        or args.adv_superopt
        or hw_rev != "v0.3"
    ):
        from .superopt import SuperoptConfig
        so_cfg = SuperoptConfig(
            uart_abs_edge=bool(args.uart_abs_edge),
            uart_4rx_dpll=bool(args.uart_4rx_dpll),
            abs_edge=bool(args.abs_edge),
            adv_superopt=bool(args.adv_superopt),
            hw_rev=hw_rev,
        )

    filename = os.path.basename(input_path)
    try:
        ast = parse_bproto(source, filename=filename)
        unchecked_wait_delay_loops = count_unchecked_wait_delay_loops(ast)
        compiled = compile_protocol(
            source,
            filename=filename,
            bitrate_override=args.bitrate,
            clock_override=args.clock,
            strict_rate_tol_pct=args.strict_rate_tol,
            superopt=use_superopt,
            superopt_config=so_cfg,
        )
    except CompilerError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    if args.lockstep_twins:
        _sw_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sw")
        if _sw_dir not in sys.path:
            sys.path.insert(0, _sw_dir)
        from lockstep_twins import build_twin_bundle  # type: ignore[import-not-found]

        try:
            if len(compiled.threads) != 1:
                raise ValueError(
                    f"--lockstep-twins requires a single-thread protocol, got {len(compiled.threads)} threads "
                    f"({sorted(compiled.threads)})"
                )
            twin_bundle = build_twin_bundle(compiled)
            compiled = twin_bundle.to_compiled_protocol(clock_hz=compiled.clock_hz)
        except ValueError as exc:
            print(f"error: --lockstep-twins: {exc}", file=sys.stderr)
            return 1

    compiled.metadata["hw_rev"] = hw_rev

    rtc_report = None
    if args.rtc:
        from .rtc_admission import HostSpiTrafficProfile, analyze_compiled_protocol

        try:
            rtc_report = analyze_compiled_protocol(compiled, hw_rev=hw_rev)
            if (
                not rtc_report.admitted
                and not compiled.dmas
                and rtc_report.violations
                and all("with no configured reader/feeder" in v for v in rtc_report.violations)
            ):
                # DMA-less streaming protocol relies on the Host SPI MCU to feed/drain FIFOs.
                # Re-evaluate honestly against the exact RP2350 Host SPI service curve (0.938 Mw/s).
                rtc_report = analyze_compiled_protocol(
                    compiled,
                    hw_rev=hw_rev,
                    host_profile=HostSpiTrafficProfile(active=True),
                )
                compiled.metadata["rtc_service_assumption"] = "host_spi_default"
        except ValueError as exc:
            print(f"error: RTC admission error ({hw_rev}): {exc}", file=sys.stderr)
            return 1
        compiled.metadata["rtc_admission"] = rtc_report.to_dict()

    edge_mode = _resolve_edge_mode(args)
    rtc_admitted: Optional[bool] = (bool(rtc_report.admitted) if rtc_report is not None else None)
    release_profile = build_release_profile(compiled, hw_rev=hw_rev)
    checked_properties = build_checked_properties(
        compiled,
        hw_rev=hw_rev,
        unchecked_wait_delay_loops=unchecked_wait_delay_loops,
        edge_mode=edge_mode,
        rtc_admitted=rtc_admitted,
    )
    compiled.metadata["release_profile"] = release_profile
    compiled.metadata["checked_properties"] = checked_properties

    if rtc_report is not None and not rtc_report.admitted:
        if args.report or not args.json_out:
            print(
                _format_cli_report(
                    compiled,
                    hw_rev,
                    rtc_report=rtc_report,
                    release_profile=release_profile,
                    checked_properties=checked_properties,
                )
            )
        if args.json_out:
            out_note = (
                f" Output image {args.json_out!r} was NOT written or modified "
                f"(any existing file was left untouched)."
            )
        else:
            out_note = " No output image was written or modified."
        print(
            f"error: RTC admission rejected ({hw_rev}): {'; '.join(rtc_report.violations)}.{out_note}",
            file=sys.stderr,
        )
        return 1

    if args.json_out:
        try:
            compiled.save_json(args.json_out)
        except (OSError, ValueError, TypeError) as exc:
            print(f"error: failed to write output JSON {args.json_out!r}: {exc}", file=sys.stderr)
            return 1

    if args.report or not args.json_out:
        print(
            _format_cli_report(
                compiled,
                hw_rev,
                rtc_report=rtc_report,
                release_profile=release_profile,
                checked_properties=checked_properties,
            )
        )

    for r in compiled.timing_reports:
        if r.warning:
            print(
                f"warning: T{r.tid} ({r.thread_name}) region#{r.region_id}: {r.warning}",
                file=sys.stderr,
            )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
