#!/usr/bin/env python3
"""
Phase 1 Engineering Change Register (ECR) Regression Suite — Release Manifest,
Physical Sign-Off Audit, Tapeout Staging, Physical Summary Parser, and FPGA Bench.

Covers findings:
  - H4, H5, L14, B11: v02/verif/generate_release_manifest.py
  - H6, M7, M8:       v02/verif/signoff_audit.py
  - H7, M4, M5:       v02/physical/stage_tapeout.py
  - M6:               v02/physical/parse_librelane_summary.py
  - L12:              v02/fpga/run_fpga_peer_bench.py
"""

from __future__ import annotations

import copy
import hashlib
import json
import os
import subprocess
import sys
import types
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from v02.fpga import run_fpga_peer_bench as fpga_bench
from v02.physical import parse_librelane_summary as summary_parser
from v02.physical import stage_tapeout as stager
from v02.verif import generate_release_manifest as manifest_gen
from v02.verif import signoff_audit as audit

FROZEN_V041_COMMIT = "734b7c45bb6913c10018d6523ed5374cde5020d2"
RELEASE_V041_TAG_COMMIT = "95842acbd6b976ba2055622b2f130f46b5f7f944"
ORIG_GDS_RUN_ID = "53101752250"
REVERIF_GDS_RUN_ID = "53217822005"
REAL_CI_BUNDLE_DIR = Path("/tmp/v041_ci_53101752250")


def _default_manifest_kwargs(**overrides):
    kwargs = dict(
        release_tag="v0.4.1",
        frozen_ref="v0.4.1-silicon",
        software_ref="HEAD",
        ci_run_id=ORIG_GDS_RUN_ID,
        reverification_run_id=REVERIF_GDS_RUN_ID,
        repo_slug="Kaenyne/braavos-v0.2-lab",
        signoff_path=REPO_ROOT / "v02/verif/results/v041_release_signoff_audit.json",
        sdf_full_path=REPO_ROOT / "v02/verif/results/gl_sdf_full_interconnect_v041.json",
        equiv_routed_path=REPO_ROOT / "v02/verif/formal/equiv_gl_routed_v041.json",
        cdc_routed_path=REPO_ROOT / "v02/verif/results/cdc_audit_gl_v041.json",
        ablation_path=REPO_ROOT / "v02/verif/results/blind_stateful_ablation_v041.json",
        curves_path=REPO_ROOT / "v02/verif/results/concurrency_admission_curves_v041.json",
        parity_path=REPO_ROOT / "v02/verif/results/v041_a073155_suite_parity.json",
        hostile_path=REPO_ROOT / "v02/verif/results/v04_wholechip_hostile_results.json",
        niche_path=REPO_ROOT / "v02/verif/results/v04_niche_edge_fuzzer.json",
        iso_path=REPO_ROOT / "v02/verif/results/solo_vs_4way_isolation_v0312.json",
        formal_v02_path=REPO_ROOT / "v02/verif/formal/formal_v041_results.json",
        formal_iso_path=REPO_ROOT / "v02/verif/formal/formal_v03_isolation_results.json",
        wheel_pwm_path=REPO_ROOT / "v02/verif/results/v041_compiler_wheel_and_pwm_proof.json",
        waveform_cls_path=REPO_ROOT / "v02/verif/results/waveform_classifier_v041.json",
        blind_stranger_path=REPO_ROOT / "v02/verif/blind_stranger_bench/results.json",
        host_disc_4port_path=REPO_ROOT / "v02/verif/results/host_disconnected_4port_v041.json",
        mut_compiler_path=REPO_ROOT / "v02/verif/results/mutation_compiler_v041.json",
        fpga_bench_path=REPO_ROOT / "v02/verif/results/fpga_peer_bench_v041.json",
        formal_nonvacuity_path=REPO_ROOT / "v02/verif/results/formal_nonvacuity.json",
        deep_hostile_path=REPO_ROOT / "v02/verif/results/v041_deep_hostile_fuzzer.json",
        bproto_diff_fuzz_path=REPO_ROOT / "v02/verif/results/bproto_rtl_diff_fuzzer_v041.json",
        lockstep_twins_path=REPO_ROOT / "v02/verif/results/lockstep_twins_v041.json",
        fasttri_upgrade_path=REPO_ROOT / "v02/verif/results/fasttri_v041_upgrade.json",
    )
    kwargs.update(overrides)
    return kwargs


def _clean_metrics_dict(slew_slow="0", slew_typ="0", slew_fast="0"):
    m = {
        "design__lint_error__count": "0",
        "design__lint_timing_construct__count": "0",
        "design__lint_warning__count": "0",
        "design__inferred_latch__count": "0",
        "design__instance_unmapped__count": "0",
        "synthesis__check_error__count": "0",
        "route__drc_errors": "0",
        "route__antenna_violation__count": "0",
        "antenna__violating__nets": "0",
        "antenna__violating__pins": "0",
        "design__lvs_device_difference__count": "0",
        "design__lvs_net_difference__count": "0",
        "design__lvs_property_fail__count": "0",
        "design__lvs_error__count": "0",
        "design__lvs_unmatched_device__count": "0",
        "design__lvs_unmatched_net__count": "0",
        "design__lvs_unmatched_pin__count": "0",
        "design__critical_disconnected_pin__count": "0",
        "flow__errors__count": "0",
    }
    slew_map = {"slow": slew_slow, "typ": slew_typ, "fast": slew_fast}
    for short_name, corner in audit.STA_CORNERS:
        m[f"timing__setup__ws__corner:{corner}"] = "2.5"
        m[f"timing__setup__wns__corner:{corner}"] = "0.0"
        m[f"timing__setup__tns__corner:{corner}"] = "0.0"
        m[f"timing__setup_vio__count__corner:{corner}"] = "0"
        m[f"timing__hold__ws__corner:{corner}"] = "0.2"
        m[f"timing__hold__wns__corner:{corner}"] = "0.0"
        m[f"timing__hold__tns__corner:{corner}"] = "0.0"
        m[f"timing__hold_vio__count__corner:{corner}"] = "0"
        m[f"timing__clock__fmax__corner:{corner}__clock:clk"] = "75.0"
        m[f"design__max_cap_violation__count__corner:{corner}"] = "0"
        m[f"design__max_fanout_violation__count__corner:{corner}"] = "0"
        m[f"design__max_slew_violation__count__corner:{corner}"] = slew_map[short_name]
    return m


# =============================================================================
# H4, H5, L14, B11: generate_release_manifest.py
# =============================================================================
class TestReleaseManifestH4H5L14B11:
    def test_h4_peels_annotated_tags_and_separates_identities(self):
        # Annotated tag v0.4.1-silicon must peel to commit 734b7c4..., NOT tag object 8c676e8...
        peeled = manifest_gen.git_rev("v0.4.1-silicon")
        assert peeled == FROZEN_V041_COMMIT
        assert not peeled.startswith("8c676e8")

        tag_commit = manifest_gen.git_tag_commit("v0.4.1")
        assert tag_commit == RELEASE_V041_TAG_COMMIT

        with pytest.raises(ValueError, match="Unable to resolve git ref"):
            manifest_gen.git_rev("MISSING")

        m = manifest_gen.build_manifest(**_default_manifest_kwargs())
        assert m["release_tag"] == "v0.4.1"
        assert m["release_tag_commit"] == RELEASE_V041_TAG_COMMIT
        assert m["frozen_silicon_commit"] == FROZEN_V041_COMMIT
        assert m["original_gds_run_id"] == ORIG_GDS_RUN_ID
        assert m["original_gds_run_url"].endswith(f"/actions/runs/{ORIG_GDS_RUN_ID}")
        assert m["reverification_gds_run_id"] == REVERIF_GDS_RUN_ID
        assert m["reverification_gds_run_url"].endswith(f"/actions/runs/{REVERIF_GDS_RUN_ID}")
        assert m["software_revision"] == manifest_gen.git_rev("HEAD")
        assert "unknown" not in json.dumps(m).lower()

        md = manifest_gen.render_markdown(m)
        assert FROZEN_V041_COMMIT in md
        assert RELEASE_V041_TAG_COMMIT in md
        assert ORIG_GDS_RUN_ID in md
        assert REVERIF_GDS_RUN_ID in md
        assert "unknown" not in md.lower()

    def test_h5_appendix_a_negative_probe_fails_closed_before_writing(self, tmp_path):
        wrong_json = tmp_path / "wrong.json"
        wrong_md = tmp_path / "wrong.md"
        rc = manifest_gen.main([
            "--release-tag", "fake",
            "--frozen-ref", "MISSING",
            "--ci-run-id", "1",
            "--out-json", str(wrong_json),
            "--out-md", str(wrong_md),
        ])
        assert rc != 0
        assert not wrong_json.exists()
        assert not wrong_md.exists()

    def test_h5_rejects_ci_run_id_mismatch_and_missing_or_failing_mandatory_receipts(self, tmp_path):
        # 1. CI run ID mismatch against signoff_audit receipt
        with pytest.raises(ValueError, match="CI run ID mismatch"):
            manifest_gen.build_manifest(**_default_manifest_kwargs(ci_run_id="1"))

        # 2. Missing mandatory receipts fail closed
        missing = tmp_path / "does_not_exist.json"
        for field in (
            "signoff_path",
            "sdf_full_path",
            "equiv_routed_path",
            "cdc_routed_path",
            "parity_path",
        ):
            with pytest.raises(FileNotFoundError, match="Missing mandatory receipt"):
                manifest_gen.build_manifest(**_default_manifest_kwargs(**{field: missing}))

        # 3. Non-PASS signoff_audit verdict fails closed
        bad_sa = json.loads((REPO_ROOT / "v02/verif/results/v041_release_signoff_audit.json").read_text())
        bad_sa["verdict"] = "FAIL"
        bad_sa_p = tmp_path / "bad_sa.json"
        bad_sa_p.write_text(json.dumps(bad_sa), encoding="utf-8")
        with pytest.raises(ValueError, match="verdict is not PASS"):
            manifest_gen.build_manifest(**_default_manifest_kwargs(signoff_path=bad_sa_p))

        # 4. Absent mandatory STA corner slack fails closed
        no_sta = json.loads((REPO_ROOT / "v02/verif/results/v041_release_signoff_audit.json").read_text())
        del no_sta["metrics_audit"]["sta_corners"]["slow"]["setup_ws_ns"]
        no_sta_p = tmp_path / "no_sta.json"
        no_sta_p.write_text(json.dumps(no_sta), encoding="utf-8")
        with pytest.raises(ValueError, match="setup_ws_ns"):
            manifest_gen.build_manifest(**_default_manifest_kwargs(signoff_path=no_sta_p))

        # 5. Non-PASS SDF, equiv, and CDC fail closed
        bad_sdf = json.loads((REPO_ROOT / "v02/verif/results/gl_sdf_full_interconnect_v041.json").read_text())
        bad_sdf["verdict"]["overall_pass"] = False
        bad_sdf_p = tmp_path / "bad_sdf.json"
        bad_sdf_p.write_text(json.dumps(bad_sdf), encoding="utf-8")
        with pytest.raises(ValueError, match="overall_pass"):
            manifest_gen.build_manifest(**_default_manifest_kwargs(sdf_full_path=bad_sdf_p))

        bad_eq = json.loads((REPO_ROOT / "v02/verif/formal/equiv_gl_routed_v041.json").read_text())
        bad_eq["summary"]["all_equivalent"] = False
        bad_eq_p = tmp_path / "bad_eq.json"
        bad_eq_p.write_text(json.dumps(bad_eq), encoding="utf-8")
        with pytest.raises(ValueError, match="all_equivalent"):
            manifest_gen.build_manifest(**_default_manifest_kwargs(equiv_routed_path=bad_eq_p))

        bad_cdc = json.loads((REPO_ROOT / "v02/verif/results/cdc_audit_gl_v041.json").read_text())
        bad_cdc["summary"]["verdict"] = "FAIL"
        bad_cdc_p = tmp_path / "bad_cdc.json"
        bad_cdc_p.write_text(json.dumps(bad_cdc), encoding="utf-8")
        with pytest.raises(ValueError, match="verdict is not PASS"):
            manifest_gen.build_manifest(**_default_manifest_kwargs(cdc_routed_path=bad_cdc_p))

    def test_h5_optional_missing_receipts_render_unavailable_without_hardcoded_claims(self):
        m = manifest_gen.build_manifest(**_default_manifest_kwargs(
            wheel_pwm_path=None,
            waveform_cls_path=None,
            blind_stranger_path=None,
            host_disc_4port_path=None,
            mut_compiler_path=None,
            fpga_bench_path=None,
            formal_nonvacuity_path=None,
            deep_hostile_path=None,
            bproto_diff_fuzz_path=None,
            lockstep_twins_path=None,
            fasttri_upgrade_path=None,
        ))
        md = manifest_gen.render_markdown(m)
        assert "| **Host-Disconnected 4-Port Stateful + Overload/Recovery Trial** | `unavailable` |" in md
        assert "| **Cumulative Fractional PWM/PPM & IMEM-Steal Wheel Certificates** | `unavailable` |" in md
        assert "| **Turnkey Synthesizable FPGA Physical-Peer Bench (`--sim`)** | `unavailable` |" in md
        assert "41,704" not in md
        assert "33.6×" not in md
        assert "155/256" not in md

    def test_h5_check_mode_is_readonly_and_detects_drift(self, tmp_path):
        out_json = tmp_path / "nested_j" / "RELEASE_MANIFEST.json"
        out_md = tmp_path / "nested_m" / "RELEASE_MANIFEST.md"
        base_args = [
            "--release-tag", "v0.4.1",
            "--frozen-ref", "v0.4.1-silicon",
            "--ci-run-id", ORIG_GDS_RUN_ID,
            "--reverification-run-id", REVERIF_GDS_RUN_ID,
            "--out-json", str(out_json),
            "--out-md", str(out_md),
        ]
        assert manifest_gen.main(base_args) == 0
        mtime_j = out_json.stat().st_mtime_ns
        mtime_m = out_md.stat().st_mtime_ns

        # Read-only --check passes without touching mtimes
        assert manifest_gen.main(base_args + ["--check"]) == 0
        assert out_json.stat().st_mtime_ns == mtime_j
        assert out_md.stat().st_mtime_ns == mtime_m

        # Tampering with Markdown causes --check to fail without overwriting
        orig_md = out_md.read_text(encoding="utf-8")
        out_md.write_text(orig_md + "\nTAMPERED\n", encoding="utf-8")
        assert manifest_gen.main(base_args + ["--check"]) == 1
        assert "TAMPERED" in out_md.read_text(encoding="utf-8")

    def test_h4_check_mode_accepts_ancestor_head_minus_1_and_rejects_forged_or_unrelated(self, tmp_path, monkeypatch):
        # 1. Simulate manifest generated at HEAD~1 (with label "HEAD" + reverification run ID)
        #    and then checked after HEAD moved forward by 1 commit, using the exact CI invocation
        #    (omitting --software-ref and --reverification-run-id).
        parent_sha = manifest_gen.git_rev("HEAD~1")
        assert manifest_gen.git_is_ancestor(parent_sha, "HEAD") is True

        m_parent = manifest_gen.build_manifest(**_default_manifest_kwargs(
            software_ref=parent_sha,
            recorded_software_ref_label="HEAD",
        ))
        assert m_parent["software_ref"] == "HEAD"
        assert m_parent["software_revision"] == parent_sha
        assert m_parent["head_commit"] == parent_sha
        assert m_parent["reverification_gds_run_id"] == REVERIF_GDS_RUN_ID

        out_json = tmp_path / "ancestor" / "RELEASE_MANIFEST.json"
        out_md = tmp_path / "ancestor" / "RELEASE_MANIFEST.md"
        manifest_gen.publish_manifest_files(
            out_json,
            out_md,
            json.dumps(m_parent, indent=2) + "\n",
            manifest_gen.render_markdown(m_parent),
        )

        ci_check_args = [
            "--check",
            "--frozen-ref", "v0.4.1-silicon",
            "--ci-run-id", ORIG_GDS_RUN_ID,
            "--out-json", str(out_json),
            "--out-md", str(out_md),
        ]
        # Omitted --software-ref and --reverification-run-id cleanly validate ancestor HEAD~1 attestation
        assert manifest_gen.main(ci_check_args) == 0

        # Explicit conflicting --software-ref or --reverification-run-id MUST fail closed
        assert manifest_gen.main(ci_check_args + ["--software-ref", "HEAD"]) == 1
        assert manifest_gen.main(ci_check_args + ["--reverification-run-id", "999999999"]) == 1

        # 2. Forged, malformed, missing software_revision or tampered head_commit / rev ID MUST fail closed
        for mutator in (
            lambda d: d.__setitem__("software_revision", "deadbeef" * 5),
            lambda d: d.__setitem__("software_revision", "734b7c4"),
            lambda d: d.pop("software_revision"),
            lambda d: d.__setitem__("head_commit", manifest_gen.git_rev("HEAD")),
            lambda d: d.__setitem__("reverification_gds_run_id", "not-a-run-id"),
            lambda d: d.__setitem__("reverification_gds_run_id", ""),
        ):
            bad_m = copy.deepcopy(m_parent)
            mutator(bad_m)
            bad_json = tmp_path / "bad_check.json"
            bad_md = tmp_path / "bad_check.md"
            bad_json.write_text(json.dumps(bad_m, indent=2) + "\n", encoding="utf-8")
            bad_md.write_text(out_md.read_text(encoding="utf-8"), encoding="utf-8")
            assert manifest_gen.main([
                "--check",
                "--frozen-ref", "v0.4.1-silicon",
                "--ci-run-id", ORIG_GDS_RUN_ID,
                "--out-json", str(bad_json),
                "--out-md", str(bad_md),
            ]) == 1

        # 3. Unrelated real Git commit (exists in Git, NOT an ancestor of HEAD) MUST fail closed
        git_repo = tmp_path / "diverged_repo"
        git_repo.mkdir()
        git_env = {
            **os.environ,
            "GIT_AUTHOR_NAME": "test",
            "GIT_AUTHOR_EMAIL": "test@example.com",
            "GIT_COMMITTER_NAME": "test",
            "GIT_COMMITTER_EMAIL": "test@example.com",
        }

        def _git(*cmd: str) -> str:
            res = subprocess.run(
                ["git", *cmd],
                cwd=git_repo,
                env=git_env,
                check=True,
                capture_output=True,
                text=True,
            )
            return res.stdout.strip()

        _git("init", "-b", "main")
        (git_repo / "f.txt").write_text("base\n", encoding="utf-8")
        _git("add", "f.txt")
        _git("commit", "-m", "base")
        base_sha = _git("rev-parse", "HEAD")

        _git("checkout", "-b", "side")
        (git_repo / "f.txt").write_text("side\n", encoding="utf-8")
        _git("commit", "-am", "side")
        unrelated_sha = _git("rev-parse", "HEAD")

        _git("checkout", "main")
        (git_repo / "f.txt").write_text("main2\n", encoding="utf-8")
        _git("commit", "-am", "main2")

        assert manifest_gen.git_rev(unrelated_sha, repo_root=git_repo) == unrelated_sha
        assert manifest_gen.git_is_ancestor(base_sha, "HEAD", repo_root=git_repo) is True
        assert manifest_gen.git_is_ancestor(unrelated_sha, "HEAD", repo_root=git_repo) is False

        syn_json = tmp_path / "unrelated_manifest.json"
        syn_json.write_text(
            json.dumps({
                "software_ref": "HEAD",
                "software_revision": unrelated_sha,
                "reverification_gds_run_id": REVERIF_GDS_RUN_ID,
            }),
            encoding="utf-8",
        )
        with pytest.raises(ValueError, match="not an ancestor of HEAD"):
            manifest_gen._load_check_mode_overrides(
                syn_json,
                cli_software_ref=None,
                cli_reverification_run_id=None,
                repo_root=git_repo,
            )

        # And main(--check) fails closed whenever ancestor check rejects the recorded commit
        monkeypatch.setattr(manifest_gen, "git_is_ancestor", lambda *a, **kw: False)
        assert manifest_gen.main(ci_check_args) == 1

    def test_l14_atomic_publish_creates_both_parents_and_rolls_back_on_second_replace_error(self, tmp_path):
        out_json = tmp_path / "dir_a" / "sub" / "manifest.json"
        out_md = tmp_path / "dir_b" / "sub" / "manifest.md"

        # Initial publish creates both missing parent trees cleanly
        manifest_gen.publish_manifest_files(out_json, out_md, '{"v": 1}\n', "# v1\n")
        assert out_json.read_text(encoding="utf-8") == '{"v": 1}\n'
        assert out_md.read_text(encoding="utf-8") == "# v1\n"

        # Simulate I/O failure on the second os.replace -> previous matched pair stays intact!
        calls = {"n": 0}

        def failing_second_replace(src, dst):
            calls["n"] += 1
            if calls["n"] == 2:
                raise OSError("simulated failure on markdown rename")
            os.replace(src, dst)

        with pytest.raises(OSError, match="simulated failure"):
            manifest_gen.publish_manifest_files(
                out_json, out_md, '{"v": 2}\n', "# v2\n", replace_fn=failing_second_replace
            )

        assert out_json.read_text(encoding="utf-8") == '{"v": 1}\n'
        assert out_md.read_text(encoding="utf-8") == "# v1\n"
        # No leftover temporary files
        assert list(out_json.parent.iterdir()) == [out_json]
        assert list(out_md.parent.iterdir()) == [out_md]

    def test_b11_normalized_manifest_drops_bloat_while_preserving_digests(self):
        m = manifest_gen.build_manifest(**_default_manifest_kwargs())
        payload = json.dumps(m, indent=2)
        # Normalized JSON must be dramatically smaller than the original 415 KB file
        assert len(payload) < 60_000
        assert m["schema"] == "braavos.release_manifest.v2"
        assert len(m["receipt_sha256"]) == 23

        # Raw bloated arrays are no longer embedded directly
        assert "checks" not in m["signoff_audit"]["metrics_audit"]
        assert "cases" not in m["signoff_audit"]["precheck_audit"]
        assert "cases" not in m["signoff_audit"]["gatelevel_test_audit"]
        assert "runs" not in m["sdf_full_interconnect"]
        assert "pins" not in m["cdc_routed_gl"]
        assert "protocols" not in m["blind_stranger_bench"]
        assert "mutants" not in m["mutation_compiler"]

        # Every recorded receipt digest matches the file on disk
        for name, ref in m["receipt_sha256"].items():
            actual = hashlib.sha256((REPO_ROOT / ref["path"]).read_bytes()).hexdigest()
            assert actual == ref["sha256"], name


# =============================================================================
# H6, M7, M8: signoff_audit.py
# =============================================================================
class TestSignoffAuditH6M7M8:
    def test_h6_appendix_a_incomplete_slew_report_fails_audit(self, tmp_path):
        csv_path = next((REPO_ROOT / "v02/physical/results").glob("*52161333861/metrics.csv"))
        metrics = audit.parse_metrics_csv(csv_path)

        rpt = tmp_path / "incomplete.rpt"
        rpt.write_text("max slew violation count 7\n", encoding="utf-8")
        parts = {k: audit.parse_checks_rpt_slew(rpt) for k in ("slow", "typ", "fast")}
        for k in ("slow", "typ", "fast"):
            assert parts[k]["valid"] is False
            assert parts[k]["parse_errors"]

        r = audit.audit_metrics(metrics, slew_breakdown=parts, require_sram_slew_reports=True)
        assert r["all_strict_thresholds_passed"] is False
        failed = {c["check"] for c in r["failed_checks"]}
        assert "sta_slow_sram_pin_slew_vio" in failed
        assert "sta_all_corners_sram_pin_slew_vio" in failed

    def test_h6_slew_parser_cases_and_exact_sram_macro_hierarchy(self, tmp_path):
        # 1. Exact SRAM macro hierarchy matching (must NOT false-positive on stdcell sram_slew_buf_0/A)
        assert audit._is_sram_macro_pin("u_core.u_code_sram_lo/A_DIN[0]") is True
        assert audit._is_sram_macro_pin("u_core.u_code_sram_hi/A_ADDR[5]") is True
        assert audit._is_sram_macro_pin("u_be_sram/A_WEN") is True
        assert audit._is_sram_macro_pin("u_la_fuzz.u_la_sram/A_CLK") is True
        assert audit._is_sram_macro_pin("u_core/u_code_sram_lo/A_DIN[0]") is True
        assert audit._is_sram_macro_pin("u_code_sram_lo/A_DIN[0]") is True
        assert audit._is_sram_macro_pin("sram_slew_buf_0/A") is False
        assert audit._is_sram_macro_pin("u_be_sram_helper/A") is False
        assert audit._is_sram_macro_pin("_41604_/B2") is False

        # 2. Valid zero-violation report with recognized report_check_types header passes
        zero_ok = tmp_path / "zero_ok.rpt"
        zero_ok.write_text(
            "===========================================================================\n"
            " report_check_types -max_slew -max_cap -max_fanout -violators\n"
            "============================================================================\n"
            "max slew violation count 0\n",
            encoding="utf-8",
        )
        p_zero = audit.parse_checks_rpt_slew(zero_ok)
        assert p_zero["valid"] is True
        assert p_zero["reported_max_slew_count"] == 0
        assert p_zero["total_violators"] == 0

        # 3. Bare zero-violation report WITHOUT section header fails
        zero_bare = tmp_path / "zero_bare.rpt"
        zero_bare.write_text("max slew violation count 0\n", encoding="utf-8")
        assert audit.parse_checks_rpt_slew(zero_bare)["valid"] is False

        # 4. Truncated report (declared 2, only 1 row) fails
        trunc = tmp_path / "trunc.rpt"
        trunc.write_text(
            "max slew\n\n"
            "Pin Limit Slew Slack\n"
            "----------------------------------------\n"
            "_41604_/B2 0.750000 0.850000 -0.100000 (VIOLATED)\n\n"
            "max slew violation count 2\n",
            encoding="utf-8",
        )
        p_trunc = audit.parse_checks_rpt_slew(trunc)
        assert p_trunc["valid"] is False
        assert any("!=" in e for e in p_trunc["parse_errors"])

        # 5. Malformed row inside max slew table fails
        malformed = tmp_path / "malformed.rpt"
        malformed.write_text(
            "max slew\n\n"
            "Pin Limit Slew Slack\n"
            "----------------------------------------\n"
            "_41604_/B2 bad_num 0.850000 -0.100000 (VIOLATED)\n\n"
            "max slew violation count 1\n",
            encoding="utf-8",
        )
        p_mal = audit.parse_checks_rpt_slew(malformed)
        assert p_mal["valid"] is False
        assert len(p_mal["malformed_rows"]) == 1

        # 6. Cross-check against metrics.csv corner slew count catches discrepancy
        metrics = _clean_metrics_dict(slew_slow="5", slew_typ="0", slew_fast="0")
        valid_1 = tmp_path / "valid_1.rpt"
        valid_1.write_text(
            "max slew\n\n"
            "Pin Limit Slew Slack\n"
            "----------------------------------------\n"
            "sram_slew_buf_0/A 0.750000 0.810000 -0.060000 (VIOLATED)\n\n"
            "max slew violation count 1\n",
            encoding="utf-8",
        )
        p_1 = audit.parse_checks_rpt_slew(valid_1)
        assert p_1["valid"] is True
        assert p_1["sram_pin_violators"] == 0
        assert p_1["stdcell_pin_violators"] == 1
        res_mismatch = audit.audit_metrics(
            metrics,
            slew_breakdown={"slow": p_1, "typ": p_zero, "fast": p_zero},
            require_sram_slew_reports=True,
        )
        assert res_mismatch["all_strict_thresholds_passed"] is False
        assert any(c["check"] == "sta_slow_sram_pin_slew_vio" for c in res_mismatch["failed_checks"])

        # When metrics.csv matches (slow=1, typ=0, fast=0), audit passes cleanly
        metrics_ok = _clean_metrics_dict(slew_slow="1", slew_typ="0", slew_fast="0")
        res_ok = audit.audit_metrics(
            metrics_ok,
            slew_breakdown={"slow": p_1, "typ": p_zero, "fast": p_zero},
            require_sram_slew_reports=True,
        )
        assert res_ok["all_strict_thresholds_passed"] is True
        assert res_ok["strict_checks_total"] == 53

    def test_m7_strict_integer_float_and_csv_parsing(self, tmp_path):
        # 1. Exact integer parsing: 0 and 0.0 pass; 0.5, -1, NaN, inf fail
        assert audit.m_int({"k": "0"}, "k") == 0
        assert audit.m_int({"k": "0.0"}, "k") == 0
        for bad_val in ("0.5", "-1", "NaN", "inf", "-inf", "abc"):
            with pytest.raises(ValueError, match="k"):
                audit.m_int({"k": bad_val}, "k")
        for bad_flt in ("NaN", "inf", "-inf", "abc"):
            with pytest.raises(ValueError, match="k"):
                audit.m_float({"k": bad_flt}, "k")

        # 2. Appendix A probe: lint count "0.5" must FAIL audit_metrics with diagnostic
        metrics = _clean_metrics_dict()
        metrics["design__lint_error__count"] = "0.5"
        r = audit.audit_metrics(metrics)
        assert r["all_strict_thresholds_passed"] is False
        lint_fail = [c for c in r["failed_checks"] if c["check"] == "design__lint_error__count"]
        assert len(lint_fail) == 1
        assert lint_fail[0]["observed"] == "0.5"
        assert "design__lint_error__count" in lint_fail[0]["diagnostic"]

        # 3. Negative count & non-finite float in audit_metrics fail cleanly
        for key, bad_val in (
            ("route__drc_errors", "-1"),
            ("route__drc_errors", "NaN"),
            ("timing__setup__ws__corner:nom_slow_1p08V_125C", "inf"),
            ("timing__setup__ws__corner:nom_slow_1p08V_125C", "NaN"),
        ):
            m_bad = _clean_metrics_dict()
            m_bad[key] = bad_val
            res = audit.audit_metrics(m_bad)
            assert res["all_strict_thresholds_passed"] is False

        # 4. parse_metrics_csv rejects duplicate keys and malformed/short rows
        dup_csv = tmp_path / "dup.csv"
        dup_csv.write_text("Metric,Value\nroute__drc_errors,0\nroute__drc_errors,1\n", encoding="utf-8")
        with pytest.raises(ValueError, match="Duplicate metric key 'route__drc_errors' at row 3"):
            audit.parse_metrics_csv(dup_csv)

        short_csv = tmp_path / "short.csv"
        short_csv.write_text("Metric,Value\nroute__drc_errors\n", encoding="utf-8")
        with pytest.raises(ValueError, match="Malformed metrics.csv row 2"):
            audit.parse_metrics_csv(short_csv)

    def test_m8_release_provenance_validation(self):
        rtl_audit = audit.audit_frozen_rtl(REPO_ROOT, "v0.4.1-silicon")
        assert rtl_audit["frozen_ref_sha"] == FROZEN_V041_COMMIT
        assert rtl_audit["git_diff_src_and_v02_rtl_empty"] is True

        good_meta = {
            "app": "Tiny Tapeout",
            "repo": "https://github.com/Kaenyne/braavos-v0.2-lab",
            "commit": FROZEN_V041_COMMIT,
            "workflow_url": f"https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/{ORIG_GDS_RUN_ID}",
        }
        ok = audit.validate_release_provenance(
            good_meta,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )
        assert ok["valid"] is True
        assert ok["resolved_run_id"] == ORIG_GDS_RUN_ID

        # Equivalent commit (HEAD with empty 12-path diff) is also accepted
        head_meta = dict(good_meta, commit=rtl_audit["git_head_sha"])
        ok_head = audit.validate_release_provenance(
            head_meta,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )
        assert ok_head["valid"] is True

        # Missing workflow_url MUST fail even when --ci-run-id is supplied (never silently skip!)
        no_wf = dict(good_meta)
        no_wf.pop("workflow_url")
        bad_no_wf = audit.validate_release_provenance(
            no_wf,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )
        assert bad_no_wf["valid"] is False

        # Wrong repository fails
        wrong_repo = dict(good_meta, repo="https://github.com/other/repo")
        assert audit.validate_release_provenance(
            wrong_repo,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )["valid"] is False

        # Conflicting run ID fails
        assert audit.validate_release_provenance(
            good_meta,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id="999999999",
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )["valid"] is False

        # Short commit SHA fails
        short_sha = dict(good_meta, commit="734b7c4")
        assert audit.validate_release_provenance(
            short_sha,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )["valid"] is False

        # Historical commit with different frozen inputs fails
        old_sha = manifest_gen.git_rev("v0.3.4")
        changed_meta = dict(good_meta, commit=old_sha)
        assert audit.validate_release_provenance(
            changed_meta,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
        )["valid"] is False

        # Mixed-run GDS_logs commit_id.json mismatch fails
        other_gds = dict(good_meta, workflow_url="https://github.com/Kaenyne/braavos-v0.2-lab/actions/runs/123456")
        assert audit.validate_release_provenance(
            good_meta,
            expected_repo_slug="Kaenyne/braavos-v0.2-lab",
            explicit_ci_run_id=ORIG_GDS_RUN_ID,
            rtl_audit=rtl_audit,
            repo_root=REPO_ROOT,
            gds_commit_id_metadata=other_gds,
        )["valid"] is False

    @pytest.mark.skipif(not REAL_CI_BUNDLE_DIR.exists(), reason="Real CI bundle not staged in /tmp")
    def test_h6_m8_real_v041_ci_bundle_replay_passes_53_of_53(self, tmp_path):
        out_json = tmp_path / "replay_signoff.json"
        rc = audit.main([
            "--mode", "release",
            "--frozen-ref", "v0.4.1-silicon",
            "--artifact-dir", str(REAL_CI_BUNDLE_DIR),
            "--ci-run-id", ORIG_GDS_RUN_ID,
            "--out", str(out_json),
        ])
        assert rc == 0
        data = json.loads(out_json.read_text(encoding="utf-8"))
        assert data["verdict"] == "PASS"
        assert data["release_ready"] is True
        assert data["metrics_audit"]["strict_checks_passed"] == 53
        assert data["metrics_audit"]["strict_checks_total"] == 53
        slew_bd = data["gds_logs_forensics"]["slew_violator_breakdown"]
        assert slew_bd["slow"]["reported_max_slew_count"] == 49
        assert slew_bd["slow"]["total_violators"] == 49
        assert slew_bd["slow"]["sram_pin_violators"] == 0
        assert slew_bd["typ"]["reported_max_slew_count"] == 3
        assert slew_bd["typ"]["total_violators"] == 3
        assert slew_bd["typ"]["sram_pin_violators"] == 0
        assert slew_bd["fast"]["reported_max_slew_count"] == 0
        assert slew_bd["fast"]["total_violators"] == 0
        assert slew_bd["fast"]["sram_pin_violators"] == 0


# =============================================================================
# H7, M4, M5: stage_tapeout.py
# =============================================================================
class TestStageTapeoutH7M4M5:
    def test_h7_stages_frozen_root_files_and_resolves_custom_steps_isolated(self, tmp_path):
        stage_dir = tmp_path / "stage_4sram"
        summary = stager.stage_submission(
            repo_root=REPO_ROOT,
            mode="4sram",
            out_dir=stage_dir,
            validate_compile=False,
        )
        assert summary["macro_count"] == 4
        assert "Project.RepairSramSlewPostGRT" in summary["plugin_verification"]["required_steps"]
        assert "Project.ExtendPowerStripes" in summary["plugin_verification"]["required_steps"]
        assert "Project.IRDropReport" in summary["plugin_verification"]["required_steps"]

        # Verify exact SHA-256 parity with frozen production root files
        for rel in (
            "librelane_plugin_sram_pdn.py",
            "odb_buffer_sram_inputs.py",
            "repair_sram_slew_postgrt.tcl",
            "odb_stripes.py",
            "irdrop_lef.py",
            "irdrop_db.tcl",
            "src/pdn_cfg.tcl",
            "src/config.json",
            "info.yaml",
        ):
            assert (stage_dir / rel).is_file()
            assert stager.sha256_file(stage_dir / rel) == stager.sha256_file(REPO_ROOT / rel)

        # Verify RepairSramSlewPostGRT is in both config.json and plugin
        assert "RepairSramSlewPostGRT" in (stage_dir / "src/config.json").read_text(encoding="utf-8")
        assert "RepairSramSlewPostGRT" in (stage_dir / "librelane_plugin_sram_pdn.py").read_text(encoding="utf-8")

        # Negative test: corrupting staged plugin with a synthetic stale copy lacking RepairSramSlewPostGRT MUST FAIL isolated verification
        stale_plugin = tmp_path / "synthetic_stale_plugin.py"
        stale_plugin.write_text(
            "from librelane.steps import Step\n"
            "from librelane.steps.odb import OdbpyStep\n"
            "from librelane.steps.openroad import IRDropReport\n\n"
            "@Step.factory.register()\n"
            "class ExtendPowerStripes(OdbpyStep):\n"
            "    id = 'Project.ExtendPowerStripes'\n\n"
            "@Step.factory.register()\n"
            "class IRDropReportRealMetal(IRDropReport):\n"
            "    id = 'Project.IRDropReport'\n",
            encoding="utf-8",
        )
        (stage_dir / "librelane_plugin_sram_pdn.py").write_text(
            stale_plugin.read_text(encoding="utf-8"),
            encoding="utf-8",
        )
        with pytest.raises(RuntimeError, match="Unresolved custom steps.*Project.RepairSramSlewPostGRT"):
            stager.verify_isolated_plugin_steps(stage_dir, REPO_ROOT)

    def test_m4_blocks_3sram_without_experimental_flag_and_labels_when_allowed(self, tmp_path):
        out_3 = tmp_path / "stage_3sram"
        with pytest.raises(ValueError, match="--experimental-allow-subset"):
            stager.stage_submission(repo_root=REPO_ROOT, mode="3sram", out_dir=out_3, validate_compile=False)
        assert not out_3.exists()

        # CLI also exits non-zero without flag
        assert stager.main(["--mode", "3sram", "--out", str(out_3), "--skip-compile"]) == 1
        assert not out_3.exists()

        # Explicit opt-in succeeds and clearly labels experimental subset
        summary = stager.stage_submission(
            repo_root=REPO_ROOT,
            mode="3sram",
            out_dir=out_3,
            validate_compile=False,
            experimental_allow_subset=True,
        )
        assert summary["experimental_subset"] is True
        assert "EXPERIMENTAL" in summary["subset_warning"]
        assert "EXPERIMENTAL SUBSET" in (out_3 / "info.yaml").read_text(encoding="utf-8")
        assert "EXPERIMENTAL SUBSET WARNING" in (out_3 / "docs/info.md").read_text(encoding="utf-8")

    def test_m5_protects_destinations_symlinks_and_requires_force_plus_marker(self, tmp_path):
        # 1. Refuse /, $HOME, repo root, repo ancestor, cwd, /tmp
        for dangerous in (Path("/"), Path.home(), REPO_ROOT, REPO_ROOT.parent, Path.cwd(), Path("/tmp")):
            with pytest.raises(ValueError):
                stager.validate_out_dir(dangerous, REPO_ROOT, force=True)

        # 2. Refuse direct symlink destination
        real_target = tmp_path / "real_target"
        real_target.mkdir()
        sym_dest = tmp_path / "sym_dest"
        sym_dest.symlink_to(real_target)
        with pytest.raises(ValueError, match="symlink"):
            stager.validate_out_dir(sym_dest, REPO_ROOT, force=True)

        # 3. Refuse unsafe symlink parent pointing to repo root
        sym_repo = tmp_path / "sym_repo"
        sym_repo.symlink_to(REPO_ROOT)
        with pytest.raises(ValueError, match="unsafe symlink"):
            stager.validate_out_dir(sym_repo / "sub_out", REPO_ROOT, force=True)

        # 4. Refuse overwriting non-empty directory without --force, and even WITH --force if marker is missing!
        user_dir = tmp_path / "user_files"
        user_dir.mkdir()
        sentinel = user_dir / "precious.txt"
        sentinel.write_text("do not delete\n", encoding="utf-8")

        with pytest.raises(ValueError, match="--force"):
            stager.stage_submission(repo_root=REPO_ROOT, mode="4sram", out_dir=user_dir, validate_compile=False, force=False)
        assert sentinel.read_text(encoding="utf-8") == "do not delete\n"

        with pytest.raises(ValueError, match=stager.STAGE_MARKER_FILENAME):
            stager.stage_submission(repo_root=REPO_ROOT, mode="4sram", out_dir=user_dir, validate_compile=False, force=True)
        assert sentinel.read_text(encoding="utf-8") == "do not delete\n"

        # 5. Legitimate staged directory with marker can be replaced cleanly with --force
        staged_dir = tmp_path / "valid_stage"
        stager.stage_submission(repo_root=REPO_ROOT, mode="4sram", out_dir=staged_dir, validate_compile=False)
        assert (staged_dir / stager.STAGE_MARKER_FILENAME).is_file()

        # Without --force, even a valid staged directory is protected
        with pytest.raises(ValueError, match="--force"):
            stager.stage_submission(repo_root=REPO_ROOT, mode="4sram", out_dir=staged_dir, validate_compile=False, force=False)

        # With --force, replacement succeeds atomically
        s2 = stager.stage_submission(repo_root=REPO_ROOT, mode="4sram", out_dir=staged_dir, validate_compile=False, force=True)
        assert s2["macro_count"] == 4


# =============================================================================
# M6: parse_librelane_summary.py
# =============================================================================
class TestParseLibreLaneSummaryM6:
    @staticmethod
    def _complete_passing_summary():
        return {
            "design": "tt_um_lucasew0_braavos_v02",
            "has_metrics": True,
            "flow_errors": 0,
            "synth_check_errors": 0,
            "corners": {
                "nom_slow_1p08V_125C": {"setup_wns": 1.167, "hold_wns": 0.611},
                "nom_typ_1p20V_25C": {"setup_wns": 6.742, "hold_wns": 0.305},
                "nom_fast_1p32V_m40C": {"setup_wns": 9.685, "hold_wns": 0.109},
            },
            "drc_route": 0,
            "drc_klayout": 0,
            "antenna_vios": 0,
            "lvs_errors": 0,
            "max_slew_vios": 0,
            "max_fanout_vios": 0,
            "max_cap_vios": 0,
            "irdrop": {"vdd_mv": 0.27, "gnd_mv": 0.25, "connected": True, "errors": 0},
        }

    def test_m6_appendix_a_probe_returns_incomplete_never_pass(self):
        probe = dict(has_metrics=True, corners={"x": {}}, irdrop={}, drc_klayout=0)
        assert summary_parser.evaluate_status(probe) == "INCOMPLETE"

    def test_m6_absent_null_malformed_failing_and_zero_cases(self):
        # Complete genuinely-zero summary -> PASS
        base = self._complete_passing_summary()
        assert summary_parser.evaluate_status(base) == "PASS"

        # Absent mandatory fields -> INCOMPLETE
        for key in ("flow_errors", "drc_route", "antenna_vios", "lvs_errors", "irdrop", "corners"):
            s = copy.deepcopy(base)
            del s[key]
            assert summary_parser.evaluate_status(s) == "INCOMPLETE", key

        # Null mandatory fields -> INCOMPLETE
        for key in ("flow_errors", "drc_route", "antenna_vios", "lvs_errors"):
            s = copy.deepcopy(base)
            s[key] = None
            assert summary_parser.evaluate_status(s) == "INCOMPLETE", key

        # Missing one expected corner (e.g. typ) -> INCOMPLETE
        s_miss_corner = copy.deepcopy(base)
        del s_miss_corner["corners"]["nom_typ_1p20V_25C"]
        assert summary_parser.evaluate_status(s_miss_corner) == "INCOMPLETE"

        # Null setup or hold slack in one corner -> INCOMPLETE
        s_null_hold = copy.deepcopy(base)
        s_null_hold["corners"]["nom_fast_1p32V_m40C"]["hold_wns"] = None
        assert summary_parser.evaluate_status(s_null_hold) == "INCOMPLETE"

        # Empty or partial IR-drop -> INCOMPLETE
        s_empty_ir = copy.deepcopy(base)
        s_empty_ir["irdrop"] = {}
        assert summary_parser.evaluate_status(s_empty_ir) == "INCOMPLETE"

        s_partial_ir = copy.deepcopy(base)
        s_partial_ir["irdrop"]["connected"] = None
        assert summary_parser.evaluate_status(s_partial_ir) == "INCOMPLETE"

        # Malformed values (NaN, inf, negative count, bool, fraction) -> FAIL (never PASS)
        for mutator in (
            lambda d: d.__setitem__("drc_route", -1),
            lambda d: d.__setitem__("drc_route", 0.5),
            lambda d: d.__setitem__("lvs_errors", True),
            lambda d: d["corners"]["nom_slow_1p08V_125C"].__setitem__("setup_wns", float("nan")),
            lambda d: d["corners"]["nom_slow_1p08V_125C"].__setitem__("hold_wns", float("inf")),
            lambda d: d["irdrop"].__setitem__("vdd_mv", float("nan")),
        ):
            s_mal = copy.deepcopy(base)
            mutator(s_mal)
            assert summary_parser.evaluate_status(s_mal) == "FAIL"

        # Genuine failures -> FAIL
        s_neg = copy.deepcopy(base)
        s_neg["corners"]["nom_slow_1p08V_125C"]["setup_wns"] = -0.05
        assert summary_parser.evaluate_status(s_neg) == "FAIL"

        s_ir_fail = copy.deepcopy(base)
        s_ir_fail["irdrop"]["connected"] = False
        assert summary_parser.evaluate_status(s_ir_fail) == "FAIL"

        # Skipped KLayout DRC with otherwise complete schema -> WARN (never PASS)
        s_skip_kl = copy.deepcopy(base)
        s_skip_kl["drc_klayout"] = None
        assert summary_parser.evaluate_status(s_skip_kl) == "WARN"


# =============================================================================
# L12: run_fpga_peer_bench.py
# =============================================================================
class TestFpgaPeerBenchL12:
    def test_l12_validate_hw_rev_strict_default_and_explicit_legacy_opt_in(self):
        # Default requires exact 0x0401
        ok = fpga_bench.validate_hw_rev(0x0401)
        assert ok["evidence_class"] == "V041_EXACT"
        assert ok["is_legacy_rev"] is False
        assert ok["hw_rev_policy"] == "strict_v041_0x0401"

        # Legacy 0x0000 MUST be rejected by default
        with pytest.raises(AssertionError, match="0x0401"):
            fpga_bench.validate_hw_rev(0x0000)

        # Legacy 0x0000 accepted ONLY with allow_legacy_rev=True and labeled separately
        leg = fpga_bench.validate_hw_rev(0x0000, allow_legacy_rev=True)
        assert leg["evidence_class"] == "LEGACY_COMPAT_PRE_V041"
        assert leg["is_legacy_rev"] is True
        assert leg["hw_rev_policy"] == "allow_legacy_0x0000"
        assert "LEGACY_COMPAT_PRE_V041" in leg["label_policy"]

        # Unknown revision still rejected even with allow_legacy_rev=True
        with pytest.raises(AssertionError, match="0x1234"):
            fpga_bench.validate_hw_rev(0x1234, allow_legacy_rev=True)

        # CLI argument defaults and --allow-legacy-rev flag
        args_default = fpga_bench.parse_args(["--sim"])
        assert args_default.allow_legacy_rev is False
        args_legacy = fpga_bench.parse_args(["--sim", "--allow-legacy-rev"])
        assert args_legacy.allow_legacy_rev is True

    def test_l12_hardware_and_sim_paths_enforce_and_label_hw_rev(self, tmp_path, monkeypatch):
        # 1. Exercise hardware path with mocked bridge + loader returning 0x0000 vs 0x0401
        hw_rev_box = {"val": 0x0000}

        class _MockBridge:
            def __init__(self, port, baud, spi_hz):
                self.closed = False

            def pulse_reset(self, low_us=200):
                pass

            def set_peer_mode(self, mode):
                self.mode = mode

            def read_irq(self):
                return 1

            def spi_xfer(self, tx):
                return bytes(len(tx))

            def close(self):
                self.closed = True

        class _MockLoader:
            def __init__(self, spi, csn, baudrate):
                self.txn_held = False
                self.be_mem = {}
                self.spi_calls = 0

            def verify_chip_id(self):
                return 0xC402

            def read_reg(self, addr):
                if addr == fpga_bench.L.CSR_BASE + fpga_bench.CSR_HW_REV_OFF:
                    return hw_rev_box["val"]
                return 0

            def write_reg(self, addr, val):
                pass

            def dma_txn_hold(self, ch):
                self.txn_held = True

            def dma_txn_keep(self, ch):
                self.txn_held = False

            def read_dma_status(self, ch):
                return {"txn_held": self.txn_held}

            def load_byte_engine(self, words, origin=0):
                self.be_mem[origin] = list(words)

            def read_byte_engine(self, count, origin=0):
                if origin == 0x180:
                    return [2, 1, 10, 20, fpga_bench.I2C_STATUS_OK]
                return list(self.be_mem.get(origin, [0] * count))

            def load_protocol(self, bundle, start=False):
                pass

            def arm_la(self, mode_4ch=False, trig_en=False):
                pass

            def stop_la(self):
                pass

            def dump_la_rle(self, mode_4ch=False):
                return {"wptr": 2, "samples": [0, 1]}

            def push_tx(self, tid, data):
                pass

            def start_threads(self, mask):
                pass

            def start_byte_engine(self):
                pass

            def pop_rx(self, tid, count):
                self.spi_calls += 1
                exp = fpga_bench.SPI_PEER_REPLY + [fpga_bench.crc8_atm(fpga_bench.SPI_PEER_REPLY)]
                if self.spi_calls == 2:
                    exp[-1] ^= 0x01
                return exp

        monkeypatch.setattr(fpga_bench, "RP2350SerialBridge", _MockBridge)
        monkeypatch.setattr(fpga_bench.L, "BraavosV02Loader", _MockLoader)

        # Hardware path rejects 0x0000 by default
        with pytest.raises(AssertionError, match="0x0401"):
            fpga_bench.run_hardware_bench(
                port="/dev/null",
                baud=115200,
                spi_hz=5_000_000,
                out_dir=tmp_path / "hw_fail",
                expected_hw_rev=None,
                allow_legacy_rev=False,
            )

        # Hardware path accepts 0x0000 with allow_legacy_rev=True and labels JSON as legacy
        rep_leg = fpga_bench.run_hardware_bench(
            port="/dev/null",
            baud=115200,
            spi_hz=5_000_000,
            out_dir=tmp_path / "hw_legacy",
            expected_hw_rev=None,
            allow_legacy_rev=True,
        )
        assert rep_leg["hw_rev_evidence_class"] == "LEGACY_COMPAT_PRE_V041"
        assert rep_leg["legacy_compat_mode"] is True
        assert rep_leg["stage0_cold_boot"]["csr_hw_rev"] == "0x0000"

        # Hardware path accepts 0x0401 by default and labels JSON as V041_EXACT
        hw_rev_box["val"] = 0x0401
        rep_v041 = fpga_bench.run_hardware_bench(
            port="/dev/null",
            baud=115200,
            spi_hz=5_000_000,
            out_dir=tmp_path / "hw_v041",
            expected_hw_rev=None,
            allow_legacy_rev=False,
        )
        assert rep_v041["hw_rev_evidence_class"] == "V041_EXACT"
        assert rep_v041["legacy_compat_mode"] is False
        assert rep_v041["stage0_cold_boot"]["csr_hw_rev"] == "0x0401"

        # 2. Verify simulation path propagates FPGA_BENCH_ALLOW_LEGACY_REV cleanly
        captured_envs = []

        def _fake_run(cmd, *args, **kwargs):
            if cmd and cmd[0] == "vvp":
                captured_envs.append(dict(kwargs.get("env") or {}))
                out_p = Path(kwargs["env"]["FPGA_BENCH_OUT_DIR"]) / "fpga_bench_report.json"
                out_p.write_text(json.dumps({"overall_pass": True}), encoding="utf-8")
            return types.SimpleNamespace(returncode=0, stdout="", stderr="")

        monkeypatch.setattr(fpga_bench.subprocess, "run", _fake_run)
        monkeypatch.setattr(fpga_bench, "_cocotb_cfg", lambda *a: "stub")

        fpga_bench.run_sim_bench(5_000_000, tmp_path / "sim_strict", expected_hw_rev=None, allow_legacy_rev=False)
        fpga_bench.run_sim_bench(5_000_000, tmp_path / "sim_legacy", expected_hw_rev=None, allow_legacy_rev=True)
        assert captured_envs[0]["FPGA_BENCH_ALLOW_LEGACY_REV"] == "0"
        assert captured_envs[1]["FPGA_BENCH_ALLOW_LEGACY_REV"] == "1"
