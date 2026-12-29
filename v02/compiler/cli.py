"""
BRAAVOS v0.2 VLIW Protocol Compiler — Command-Line Interface.

Usage:
  python3 -m v02.compiler.cli path/to/proto.bproto [--report] [--json out.json] [--bitrate 1500000]
"""

from __future__ import annotations

import argparse
import math
import sys

from .backend import compile_file
from .errors import CompilerError


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        prog="braavos-bproto",
        description="Compile BRAAVOS v0.2 .bproto protocol specifications to unified VLIW images.",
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
        default="v0.3",
        help="Target silicon revision for superoptimizer RTC admission gate (default: v0.3)",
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
        or args.hw_rev != "v0.3"
    ):
        from .superopt import SuperoptConfig
        so_cfg = SuperoptConfig(
            uart_abs_edge=bool(args.uart_abs_edge),
            uart_4rx_dpll=bool(args.uart_4rx_dpll),
            abs_edge=bool(args.abs_edge),
            adv_superopt=bool(args.adv_superopt),
            hw_rev=str(args.hw_rev),
        )

    try:
        compiled = compile_file(
            args.input,
            bitrate_override=args.bitrate,
            clock_override=args.clock,
            strict_rate_tol_pct=args.strict_rate_tol,
            superopt=use_superopt,
            superopt_config=so_cfg,
        )
    except CompilerError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    if args.json_out:
        compiled.save_json(args.json_out)

    if args.report or not args.json_out:
        print(compiled.format_report())

    for r in compiled.timing_reports:
        if r.warning:
            print(
                f"warning: T{r.tid} ({r.thread_name}) region#{r.region_id}: {r.warning}",
                file=sys.stderr,
            )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
