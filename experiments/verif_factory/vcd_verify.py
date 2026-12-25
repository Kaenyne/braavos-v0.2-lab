#!/usr/bin/env python3
"""Independent Wire-Level VCD/FST Waveform Verifier for BRAAVOS (v0.1 & v0.2).

Parses standard IEEE 1364 VCD dumps (and FST files via `fst2vcd` when installed),
samples pin waveforms synchronously on rising edges of the system clock (or at a
fixed time step), runs any of the 6 independent wire-level protocol checkers:
  - spi       (Pair 3 SPI checker)
  - i2c       (Pair 3 I2C checker, including pad open-drain rule I6)
  - uart      (independent UART 8N1/parity/framing/jitter checker)
  - can20a    (independent CAN 2.0A 5-bit stuff + CRC-15 + pulse-width checker)
  - usb_ls    (independent USB 1.1 LS NRZI + 6-ones + SE0 + PID/CRC checker)
  - eth10baset (independent 10BASE-T Manchester + differential + duty + FCS checker)

Also exports sampled pin waveforms to `.csv` and sigrok-compatible CSV/CLI format.
"""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from checkers import (  # noqa: E402
    Can20aChecker, Can20aConfig, Can20aPins,
    Eth10BaseTChecker, Eth10BaseTConfig, Eth10BaseTPins,
    I2cChecker, I2cConfig, I2cPins,
    SpiChecker, SpiConfig, SpiPins,
    UartChecker, UartConfig, UartPins,
    UsbLsChecker, UsbLsConfig, UsbLsPins,
    run_checker,
)


@dataclass
class VcdSignal:
    id_code: str
    full_name: str
    width: int


class VcdTrace:
    """Lightweight zero-dependency IEEE 1364 VCD parser supporting scalars & vectors."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.timescale: str = "1ps"
        self.signals_by_name: Dict[str, VcdSignal] = {}
        self.signals_by_id: Dict[str, List[VcdSignal]] = {}
        self._header_end_offset: int = 0
        self._parse_header()

    def _parse_header(self) -> None:
        scope_stack: List[str] = []
        with self.path.open("r", encoding="utf-8", errors="replace") as f:
            in_timescale = False
            while True:
                line = f.readline()
                if not line:
                    break
                s = line.strip()
                if in_timescale:
                    if "$end" in s:
                        self.timescale = s.replace("$end", "").strip() or self.timescale
                        in_timescale = False
                    else:
                        self.timescale = s
                    continue
                if s.startswith("$timescale"):
                    rest = s[len("$timescale"):].strip()
                    if "$end" in rest:
                        self.timescale = rest.replace("$end", "").strip()
                    elif rest:
                        self.timescale = rest
                        in_timescale = True
                    else:
                        in_timescale = True
                elif s.startswith("$scope"):
                    parts = s.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif s.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif s.startswith("$var"):
                    # $var wire 8 ! uo_out [7:0] $end
                    parts = s.split()
                    if len(parts) >= 5:
                        width = int(parts[2])
                        id_code = parts[3]
                        ref = parts[4]
                        full_name = ".".join(scope_stack + [ref])
                        sig = VcdSignal(id_code=id_code, full_name=full_name, width=width)
                        self.signals_by_name[full_name] = sig
                        self.signals_by_id.setdefault(id_code, []).append(sig)
                elif s.startswith("$enddefinitions"):
                    self._header_end_offset = f.tell()
                    break

    def resolve_signal(self, spec: str) -> Tuple[VcdSignal, Optional[int]]:
        """Resolve a signal specification like `tb.uo_out[0]` or `uo_out[0]` or `tb.clk`."""
        bit_idx: Optional[int] = None
        name = spec
        if "[" in spec and spec.endswith("]"):
            base, idx_str = spec.rsplit("[", 1)
            name = base
            bit_idx = int(idx_str[:-1])
        if name in self.signals_by_name:
            return self.signals_by_name[name], bit_idx
        # Suffix match (e.g. "uo_out" matches "tb.uo_out")
        matches = [
            sig for full, sig in self.signals_by_name.items()
            if full == name or full.endswith("." + name)
        ]
        if not matches:
            raise KeyError(f"Signal {name!r} not found in {self.path}. Available top-level: "
                           f"{sorted(k for k in self.signals_by_name if k.count('.') <= 1)[:20]}")
        # Prefer shallowest hierarchy match
        matches.sort(key=lambda s: (s.full_name.count("."), len(s.full_name)))
        return matches[0], bit_idx

    @staticmethod
    def _extract_bit(val_str: str, width: int, bit_idx: Optional[int]) -> str:
        if bit_idx is None:
            return val_str[-1] if val_str else "x"
        # VCD vector strings are MSB-first and may be shorter than `width` (left-extended)
        s = val_str.lower()
        if not s:
            return "x"
        pad_char = "0" if s[0] in ("0", "1") else s[0]
        if len(s) < width:
            s = (pad_char * (width - len(s))) + s
        pos = len(s) - 1 - bit_idx
        if pos < 0 or pos >= len(s):
            return "0"
        return s[pos]

    def sample_on_clock(
        self,
        clock_spec: str,
        pin_map: Mapping[str, str],
        start_time: int = 0,
        end_time: Optional[int] = None,
        sample_edge: str = "rising",
    ) -> Tuple[List[int], List[Dict[str, str]]]:
        """Stream VCD and capture `pin_map` values at every clock edge in [start_time, end_time].

        Returns `(timestamps, trace)` where `trace[i]` is `{pin_name: '0'|'1'|'x'|'z'}`.
        """
        clk_sig, clk_bit = self.resolve_signal(clock_spec)
        resolved: Dict[str, Tuple[VcdSignal, Optional[int]]] = {
            pin: self.resolve_signal(spec) for pin, spec in pin_map.items()
        }
        watched_ids = {clk_sig.id_code} | {sig.id_code for sig, _ in resolved.values()}
        cur: Dict[str, str] = {wid: "x" for wid in watched_ids}

        timestamps: List[int] = []
        samples: List[Dict[str, str]] = []
        cur_time = 0
        prev_clk = "x"
        want_prev, want_now = ("0", "1") if sample_edge == "rising" else ("1", "0")

        def flush_time(t: int) -> None:
            nonlocal prev_clk
            now_clk = self._extract_bit(cur[clk_sig.id_code], clk_sig.width, clk_bit)
            if prev_clk == want_prev and now_clk == want_now:
                if t >= start_time and (end_time is None or t <= end_time):
                    row = {
                        pin: self._extract_bit(cur[sig.id_code], sig.width, bit_idx)
                        for pin, (sig, bit_idx) in resolved.items()
                    }
                    timestamps.append(t)
                    samples.append(row)
            prev_clk = now_clk

        have_time = False
        with self.path.open("r", encoding="utf-8", errors="replace") as f:
            f.seek(self._header_end_offset)
            for raw in f:
                s = raw.strip()
                if not s:
                    continue
                c0 = s[0]
                if c0 == "#":
                    if have_time:
                        flush_time(cur_time)
                        if end_time is not None and cur_time > end_time:
                            break
                    cur_time = int(s[1:])
                    have_time = True
                elif c0 in ("0", "1", "x", "X", "z", "Z"):
                    code = s[1:]
                    if code in watched_ids:
                        cur[code] = c0.lower()
                elif c0 in ("b", "B"):
                    sp = s.find(" ")
                    if sp != -1:
                        code = s[sp + 1:].strip()
                        if code in watched_ids:
                            cur[code] = s[1:sp].lower()
                elif c0 == "$":
                    continue
            if have_time and (end_time is None or cur_time <= end_time):
                flush_time(cur_time)

        return timestamps, samples


def load_waveform(path: Path) -> Tuple[VcdTrace, Optional[Path]]:
    """Load a VCD file directly, or convert FST -> temporary VCD via `fst2vcd`."""
    # Check magic bytes: FST files begin with binary header (0x00..), VCD is ASCII text.
    with path.open("rb") as f:
        head = f.read(64)
    is_ascii_vcd = any(tok in head for tok in (b"$date", b"$version", b"$timescale", b"$scope", b"$var"))
    if is_ascii_vcd:
        return VcdTrace(path), None

    fst2vcd = shutil.which("fst2vcd")
    if not fst2vcd:
        raise RuntimeError(
            f"{path} appears to be binary FST, and `fst2vcd` is not installed. "
            "Run iverilog/cocotb with `FST=\"\"` (no -fst flag to vvp) to dump standard VCD."
        )
    tmp = Path(tempfile.mkdtemp(prefix="vcd_verify_")) / (path.stem + ".vcd")
    subprocess.run([fst2vcd, str(path), "-o", str(tmp)], check=True)
    return VcdTrace(tmp), tmp.parent


def export_csv(out_path: Path, pin_names: Sequence[str], timestamps: Sequence[int],
               samples: Sequence[Mapping[str, str]], sigrok_header: bool = False) -> None:
    """Export sampled pin waveforms to standard CSV (or sigrok-ready CSV with comment header)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", newline="", encoding="utf-8") as f:
        if sigrok_header:
            f.write("# sigrok-cli compatible logic CSV (import with: sigrok-cli -I csv:header=yes:column_formats=t,"
                    + ",".join(["l"] * len(pin_names)) + ")\n")
        w = csv.writer(f)
        w.writerow(["cycle", "timestamp"] + list(pin_names))
        for idx, (ts, row) in enumerate(zip(timestamps, samples)):
            w.writerow([idx, ts] + [row[p] for p in pin_names])


def verify_protocol(
    protocol: str,
    samples: Sequence[Mapping[str, str]],
    params: Optional[Mapping[str, object]] = None,
) -> Dict[str, object]:
    """Run an independent wire-level protocol checker on a sampled trace."""
    p = dict(params or {})
    proto = protocol.lower()
    if proto == "uart":
        checker = UartChecker(
            UartConfig(
                bit_cycles=int(p.get("bit_cycles", 16)),
                data_bits=int(p.get("data_bits", 8)),
                stop_bits=int(p.get("stop_bits", 1)),
                parity=str(p.get("parity", "none")),
                msb_first=bool(p.get("msb_first", False)),
                max_edge_jitter=int(p["max_edge_jitter"]) if "max_edge_jitter" in p else None,
            ),
            UartPins(line=str(p.get("line", "tx"))),
        )
    elif proto == "spi":
        mode = int(p["mode"]) if "mode" in p else ((int(p.get("cpol", 0)) << 1) | int(p.get("cpha", 0)))
        checker = SpiChecker(
            SpiConfig(
                mode=mode,
                nbits=int(p.get("word_bits", p.get("nbits", 8))),
                msb_first=bool(p.get("msb_first", True)),
                cs_active_low=bool(p.get("cs_active_low", True)),
                cs_setup_cycles=int(p.get("cs_setup_cycles", 1)),
                cs_hold_cycles=int(p.get("cs_hold_cycles", 1)),
                data_setup_cycles=int(p.get("data_setup_cycles", 1)),
                data_hold_cycles=int(p.get("data_hold_cycles", 1)),
                pins=SpiPins(),
            )
        )
    elif proto == "i2c":
        sample0 = samples[0] if samples else {}
        pins = I2cPins(
            scl="scl",
            sda="sda",
            dut_sda_out="sda_out" if "sda_out" in sample0 else ("dut_sda_out" if "dut_sda_out" in sample0 else None),
            dut_sda_oe="sda_oe" if "sda_oe" in sample0 else ("dut_sda_oe" if "dut_sda_oe" in sample0 else None),
            dut_scl_out="scl_out" if "scl_out" in sample0 else ("dut_scl_out" if "dut_scl_out" in sample0 else None),
            dut_scl_oe="scl_oe" if "scl_oe" in sample0 else ("dut_scl_oe" if "dut_scl_oe" in sample0 else None),
        )
        speed = str(p.get("speed", "none" if p.get("check_timing") is False else "standard"))
        checker = I2cChecker(
            I2cConfig(
                clk_hz=float(p.get("clk_hz", 50e6)),
                speed=speed,
                strict_nack_end=bool(p.get("strict_nack_end", True)),
                allow_misplaced_start_stop=bool(p.get("allow_misplaced_start_stop", False)),
                pins=pins,
            )
        )
    elif proto == "can20a":
        checker = Can20aChecker(
            Can20aConfig(
                bit_cycles=int(p.get("bit_cycles", 16)),
                timing_tol=int(p.get("timing_tol", 2)),
                require_ack=bool(p.get("require_ack", False)),
            ),
            Can20aPins(),
        )
    elif proto == "usb_ls":
        checker = UsbLsChecker(
            UsbLsConfig(
                bit_cycles=int(p.get("bit_cycles", 16)),
                timing_tol=int(p.get("timing_tol", 2)),
                low_speed=bool(p.get("low_speed", True)),
            ),
            UsbLsPins(),
        )
    elif proto == "eth10baset":
        has_n = bool(samples and "td_n" in samples[0])
        checker = Eth10BaseTChecker(
            Eth10BaseTConfig(
                half_bit_cycles=int(p.get("half_bit_cycles", 3)),
                timing_tol=int(p.get("timing_tol", 0)),
                thomas=bool(p.get("thomas", False)),
                check_sfd=bool(p.get("check_sfd", False)),
                check_fcs=bool(p.get("check_fcs", False)),
                require_idle_end=bool(p.get("require_idle_end", True)),
            ),
            Eth10BaseTPins(td_p="td_p", td_n="td_n" if has_n else None),
        )
    else:
        raise ValueError(f"Unknown protocol {protocol!r}")

    run_checker(checker, samples)

    def _ser_tx(tx: object) -> object:
        if hasattr(tx, "__dict__"):
            out = {}
            for k, v in tx.__dict__.items():
                if isinstance(v, list) and len(v) > 32:
                    out[k] = f"<{len(v)} items>"
                else:
                    out[k] = v
            return out
        return str(tx)

    return {
        "protocol": proto,
        "samples": len(samples),
        "ok": checker.ok,
        "violation_count": len(checker.violations),
        "rules_hit": sorted(checker.rules_hit()),
        "violations": [str(v) for v in checker.violations[:20]],
        "transaction_count": len(checker.transactions),
        "transactions": [_ser_tx(t) for t in checker.transactions],
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Independent VCD/FST wire-level protocol verifier")
    ap.add_argument("waveform", type=Path, help="Path to VCD (or FST) waveform dump")
    ap.add_argument("--protocol", required=True,
                    choices=["spi", "i2c", "uart", "can20a", "usb_ls", "eth10baset"],
                    help="Wire-level protocol checker to run")
    ap.add_argument("--clock", default="tb.clk", help="Clock signal in VCD (default: tb.clk)")
    ap.add_argument("--pin", action="append", default=[],
                    help="Pin mapping name=vcd_signal (repeatable, e.g. --pin tx=tb.uo_out[0])")
    ap.add_argument("--param", action="append", default=[],
                    help="Checker parameter key=value (repeatable, e.g. --param bit_cycles=16)")
    ap.add_argument("--start-time", type=int, default=0, help="Start VCD timestamp")
    ap.add_argument("--end-time", type=int, default=None, help="End VCD timestamp")
    ap.add_argument("--start-cycle", type=int, default=0, help="Skip first N sampled clock cycles")
    ap.add_argument("--reset-signal", default=None,
                    help="Optional reset signal to filter out reset cycles (e.g. tb.rst_n)")
    ap.add_argument("--reset-active-high", action="store_true",
                    help="Treat --reset-signal as active-high (default: active-low rst_n)")
    ap.add_argument("--export-csv", type=Path, default=None, help="Export sampled pins to CSV")
    ap.add_argument("--sigrok", action="store_true", help="Include sigrok-cli header in exported CSV")
    ap.add_argument("--json-out", type=Path, default=None, help="Write JSON verification report")
    args = ap.parse_args(argv)

    pin_map: Dict[str, str] = {}
    for item in args.pin:
        k, v = item.split("=", 1)
        pin_map[k] = v
    if not pin_map:
        ap.error("At least one --pin name=signal mapping is required")

    params: Dict[str, object] = {}
    for item in args.param:
        k, v = item.split("=", 1)
        if v.lower() in ("true", "false"):
            params[k] = v.lower() == "true"
        else:
            try:
                params[k] = int(v, 0)
            except ValueError:
                try:
                    params[k] = float(v)
                except ValueError:
                    params[k] = v

    sample_map = dict(pin_map)
    rst_key = "__vcd_rst__"
    if args.reset_signal:
        sample_map[rst_key] = args.reset_signal

    vcd, tmp_dir = load_waveform(args.waveform)
    try:
        timestamps, raw_samples = vcd.sample_on_clock(
            args.clock, sample_map, start_time=args.start_time, end_time=args.end_time
        )
        # Filter reset cycles and optional start_cycle offset
        filt_ts: List[int] = []
        filt_samples: List[Dict[str, str]] = []
        in_reset_level = "1" if args.reset_active_high else "0"
        seen_post_reset = args.reset_signal is None
        for idx, (ts, row) in enumerate(zip(timestamps, raw_samples)):
            if idx < args.start_cycle:
                continue
            if args.reset_signal:
                rv = row.get(rst_key, "x")
                if rv in ("x", "z", in_reset_level):
                    continue
                seen_post_reset = True
            if seen_post_reset:
                clean_row = {k: row[k] for k in pin_map}
                filt_ts.append(ts)
                filt_samples.append(clean_row)

        if args.export_csv:
            export_csv(args.export_csv, list(pin_map.keys()), filt_ts, filt_samples, sigrok_header=args.sigrok)
        res = verify_protocol(args.protocol, filt_samples, params)
        if args.json_out:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps(res, indent=2) + "\n")
        print(json.dumps(res, indent=2))
        return 0 if res["ok"] else 1
    finally:
        if tmp_dir and tmp_dir.exists():
            shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
