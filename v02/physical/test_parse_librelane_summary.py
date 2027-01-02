#!/usr/bin/env python3
"""
Unit tests for `parse_librelane_summary.py` across:
  1. Synthetic PASSING 3-corner LibreLane run directory (60 MHz clean sign-off)
  2. Synthetic FAILING 3-corner run directory (slow setup violation, antenna, IR-drop error)
  3. Synthetic single concatenated OpenROAD/LibreLane log file
  4. Strict <= 25-line output length enforcement
"""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import parse_librelane_summary as parser


class TestParseLibreLaneSummary(unittest.TestCase):
    def _build_run_dir(self, root: Path, failing: bool = False):
        (root / "final").mkdir(parents=True)
        metrics = {
            "design__name": "tt_um_lucasew0_braavos_v02",
            "design__instance__utilization": 0.548,
            "design__instance__utilization__stdcell": 0.398,
            "design__instance__count": 33760,
            "route__wirelength": 1945230.0,
            "flow__errors__count": 0,
            "synthesis__check_error__count": 0,
            "route__drc_errors": 2 if failing else 0,
            "klayout__drc_error__count": 0,
            "route__antenna_violation__count": 3 if failing else 0,
            "design__lvs_error__count": 0,
            "timing__setup__ws__corner:nom_slow_1p08V_125C": -0.425 if failing else 1.842,
            "timing__setup__tns__corner:nom_slow_1p08V_125C": -3.120 if failing else 0.0,
            "timing__hold__ws__corner:nom_slow_1p08V_125C": 0.412,
            "timing__hold__tns__corner:nom_slow_1p08V_125C": 0.0,
            "timing__setup__ws__corner:nom_typ_1p20V_25C": 4.910,
            "timing__setup__tns__corner:nom_typ_1p20V_25C": 0.0,
            "timing__hold__ws__corner:nom_typ_1p20V_25C": 0.245,
            "timing__hold__tns__corner:nom_typ_1p20V_25C": 0.0,
            "timing__setup__ws__corner:nom_fast_1p32V_m40C": 7.620,
            "timing__setup__tns__corner:nom_fast_1p32V_m40C": 0.0,
            "timing__hold__ws__corner:nom_fast_1p32V_m40C": 0.118,
            "timing__hold__tns__corner:nom_fast_1p32V_m40C": 0.0,
        }
        (root / "final" / "metrics.json").write_text(json.dumps(metrics), encoding="utf8")

        sta_slow = root / "63-openroad-stapostpnr" / "nom_slow_1p08V_125C"
        sta_slow.mkdir(parents=True)
        slack1 = "-0.425" if failing else "1.842"
        stat1 = "VIOLATED" if failing else "MET"
        (sta_slow / "max.rpt").write_text(
            f"""
Startpoint: u_core.t_out_3__1_ (rising edge-triggered flip-flop clocked by clk)
Endpoint: u_core.u_code_sram_lo (rising edge-triggered flip-flop clocked by clk)
Path Group: clk
Path Type: max

   16.667   data required time
  -17.092   data arrival time
----------------------------------------------------------------
   {slack1}   slack ({stat1})

Startpoint: u_be.r_0__0_ (rising edge-triggered flip-flop clocked by clk)
Endpoint: u_be.fz (rising edge-triggered flip-flop clocked by clk)
Path Group: clk
Path Type: max

   16.667   data required time
  -14.210   data arrival time
----------------------------------------------------------------
    2.457   slack (MET)
""",
            encoding="utf8",
        )

        ir_dir = root / "64-project-irdropreport"
        ir_dir.mkdir(parents=True)
        ir_txt = (
            "Net: VPWR\nWorstcase IR drop: 1.42 mV\nAll shapes on net VPWR are connected.\n"
            "Net: VGND\nWorstcase IR drop: 1.38 mV\n"
            + ("PSM-0043: short detected on VGND\n" if failing else "All shapes on net VGND are connected.\n")
        )
        (ir_dir / "irdrop.rpt").write_text(ir_txt, encoding="utf8")

        pdn_dir = root / "15-project-extendpowerstripes"
        pdn_dir.mkdir(parents=True)
        (pdn_dir / "extendpowerstripes.log").write_text(
            "[INFO] VPWR: tidy: 0 redundant stripe segments dropped, 0 partial-height stripes extended, 49 stripes remain\n"
            "[INFO] VGND: tidy: 0 redundant stripe segments dropped, 0 partial-height stripes extended, 46 stripes remain\n",
            encoding="utf8",
        )

    def test_passing_run_dir(self):
        with tempfile.TemporaryDirectory() as td:
            rd = Path(td) / "runs_pass"
            self._build_run_dir(rd, failing=False)
            s = parser.parse_run_dir(rd)
            out = parser.format_compact_report(s)
            lines = out.splitlines()
            self.assertLessEqual(len(lines), 25)
            self.assertIn("[PASS]", out)
            self.assertIn("util=54.8%", out)
            self.assertIn("+1.842 ns", out)
            self.assertIn("VPWR=49 / VGND=46", out)
            self.assertIn("VDD=1.42mV GND=1.38mV", out)
            self.assertIn("Conn=OK", out)

    def test_failing_run_dir(self):
        with tempfile.TemporaryDirectory() as td:
            rd = Path(td) / "runs_fail"
            self._build_run_dir(rd, failing=True)
            s = parser.parse_run_dir(rd)
            out = parser.format_compact_report(s)
            lines = out.splitlines()
            self.assertLessEqual(len(lines), 25)
            self.assertIn("[FAIL]", out)
            self.assertIn("[VIO] nom_slow_1p08V_125C", out)
            self.assertIn("-0.425ns", out)
            self.assertIn("RouteDRC=2", out)
            self.assertIn("Antenna=3", out)
            self.assertIn("Conn=FAIL", out)

    def test_single_log_file_mode(self):
        with tempfile.TemporaryDirectory() as td:
            lf = Path(td) / "librelane.log"
            lf.write_text(
                "Design name: tt_um_lucasew0_braavos_v02\n"
                "Design utilization: 55.2%\n"
                "design__instance__count: 33756\n"
                "Total wire length: 1820400 um\n"
                "flow__errors__count = 0\n"
                "synthesis__check_error__count = 0\n"
                "timing__setup__ws__corner:nom_slow_1p08V_125C = 1.120\n"
                "timing__hold__ws__corner:nom_slow_1p08V_125C = 0.410\n"
                "timing__setup__ws__corner:nom_typ_1p20V_25C = 4.250\n"
                "timing__hold__ws__corner:nom_typ_1p20V_25C = 0.250\n"
                "timing__setup__ws__corner:nom_fast_1p32V_m40C = 7.100\n"
                "timing__hold__ws__corner:nom_fast_1p32V_m40C = 0.145\n"
                "Number of violations = 0\n"
                "klayout__drc_error__count = 0\n"
                "Found 0 pin violations\n"
                "Total errors = 0\n"
                "Net: VPWR\nWorstcase IR drop: 0.95 mV\nAll shapes on net VPWR are connected.\n"
                "Net: VGND\nWorstcase IR drop: 0.90 mV\nAll shapes on net VGND are connected.\n"
                "Startpoint: u_core.t_out[3][1]\nEndpoint: u_core.t_rpt_cnt[0][5]\n"
                "Path Group: clk\nPath Type: max\n  1.120 slack (MET)\n",
                encoding="utf8",
            )
            s = parser.parse_log_file(lf)
            out = parser.format_compact_report(s)
            self.assertLessEqual(len(out.splitlines()), 25)
            self.assertIn("[PASS]", out)
            self.assertIn("+1.120 ns", out)
            self.assertIn("+0.145 ns", out)

    def test_empty_or_early_failed_dir_is_fail(self):
        with tempfile.TemporaryDirectory() as td:
            rd = Path(td) / "run_crashed_early"
            rd.mkdir()
            (rd / "pre_synth_chk.rpt").write_text("Found and reported 2 problems.\n", encoding="utf8")
            s = parser.parse_run_dir(rd)
            out = parser.format_compact_report(s)
            self.assertLessEqual(len(out.splitlines()), 25)
            self.assertIn("[FAIL]", out)
            self.assertIn("SynthChk=2", out)

    def test_warn_on_slew_or_skipped_klayout_and_setup_hold_split(self):
        with tempfile.TemporaryDirectory() as td:
            rd = Path(td) / "run_warn"
            self._build_run_dir(rd, failing=False)
            mpath = rd / "final" / "metrics.json"
            m = json.loads(mpath.read_text(encoding="utf8"))
            m.pop("klayout__drc_error__count", None)
            m["design__max_slew_violation__count"] = 42
            mpath.write_text(json.dumps(m), encoding="utf8")
            # Add 5 fast hold paths with tiny slacks that previously hid slow setup paths
            sta_fast = rd / "63-openroad-stapostpnr" / "nom_fast_1p32V_m40C"
            sta_fast.mkdir(parents=True)
            hold_blocks = []
            for idx in range(5):
                hold_blocks.append(
                    f"Startpoint: h_ff_{idx}\nEndpoint: h_dst_{idx}\n"
                    f"Path Group: clk\nPath Type: min\n  0.1{idx}0 slack (MET)\n"
                )
            (sta_fast / "min.rpt").write_text("\n".join(hold_blocks), encoding="utf8")
            s = parser.parse_run_dir(rd)
            out = parser.format_compact_report(s)
            self.assertLessEqual(len(out.splitlines()), 25)
            self.assertIn("[WARN]", out)
            self.assertIn("MaxSlew=42", out)
            self.assertIn("KLayoutDRC=SKIPPED", out)
            # Slow setup path must appear alongside fast hold paths
            self.assertIn("u_core.u_code_sram_lo", out)
            self.assertIn("h_ff_0", out)

    def test_real_archived_run1_and_run2(self):
        base = Path(__file__).resolve().parent / "results" / "2026-12-25_4sram_librelane-3.1.0"
        if not base.exists():
            self.skipTest("archived results directory not present")
        r1 = parser.format_compact_report(parser.parse_run_dir(base / "run1_stock_failed"))
        self.assertIn("[FAIL]", r1)
        self.assertIn("SynthChk=2", r1)

        r2 = parser.format_compact_report(parser.parse_run_dir(base / "run2_diagnostic"))
        self.assertLessEqual(len(r2.splitlines()), 25)
        self.assertIn("[FAIL]", r2)
        self.assertIn("SynthChk=2", r2)
        self.assertIn("MaxSlew=1114", r2)
        self.assertIn("KLayoutDRC=SKIPPED", r2)
        self.assertIn("nom_slow_1p08V_125C/max", r2)
        self.assertIn("nom_fast_1p32V_m40C/min", r2)

    def test_real_archived_run3_dedup_endpoints(self):
        run3 = Path(__file__).resolve().parent / "results" / "2026-12-26_4sram_v03_run3"
        if not run3.exists():
            self.skipTest("archived Run 3 directory not present")
        s = parser.parse_run_dir(run3)
        out = parser.format_compact_report(s)
        self.assertLessEqual(len(out.splitlines()), 25)
        self.assertIn("[FAIL]", out)
        self.assertIn("SynthChk=0", out)
        self.assertIn("-0.125 ns", out)
        # Top-3 setup endpoints must be deduplicated (not repeating _49876_ -> _49094_ three times)
        setup_sigs = [(p["start"], p["end"]) for p in s["top_setup_paths"]]
        self.assertEqual(len(setup_sigs), len(set(setup_sigs)))
        self.assertEqual(len(setup_sigs), 3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
