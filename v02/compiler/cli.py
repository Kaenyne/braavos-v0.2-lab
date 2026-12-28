"""
BRAAVOS v0.2 VLIW Protocol Compiler — Command-Line Interface.

Usage:
  python3 -m v02.compiler.cli path/to/proto.bproto [--report] [--json out.json] [--bitrate 1500000]
"""

from __future__ import annotations

import argparse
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
        "--superopt",
        action="store_true",
        help="Run bounded adversarial VLIW superoptimizer (maximizes timing robustness & concurrency)",
    )
    args = ap.parse_args(argv)

    try:
        compiled = compile_file(
            args.input,
            bitrate_override=args.bitrate,
            clock_override=args.clock,
            superopt=args.superopt,
        )
    except CompilerError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    if args.json_out:
        compiled.save_json(args.json_out)

    if args.report or not args.json_out:
        print(compiled.format_report())

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
