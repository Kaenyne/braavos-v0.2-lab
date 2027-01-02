#!/usr/bin/env python3
"""
Generate and validate the artifact-bound BRAAVOS v0.4.1 Release Manifest
(`docs/RELEASE_MANIFEST.json` and `docs/RELEASE_MANIFEST.md`).

Design invariants (H4, H5, L14, B11):
  - H4: Peels annotated git tags to 40-char commit SHAs via `rev-parse --verify <ref>^{commit}`.
        Records release tag, release tag commit, frozen silicon commit, original GDS run,
        software source revision, and optional reverification GDS run separately. Never emits "unknown".
  - H5: Fails closed on unresolved git refs, missing mandatory receipts, non-PASS verdicts,
        CI run ID mismatches, or absent mandatory metrics. Computes every number and verdict
        directly from receipt JSONs; renders "unavailable" for missing optional receipts.
        Supports read-only `--check` validation without modifying files.
  - L14: Creates parent directories for both JSON and Markdown outputs, validates temporary
        files in each destination's directory, and promotes both atomically with rollback if
        the second rename fails.
  - B11: Stores normalized concise summaries + schema versions + immutable receipt paths +
        SHA-256 digests instead of embedding raw multi-thousand-line campaign arrays.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
MANIFEST_SCHEMA = "braavos.release_manifest.v2"

_FULL_SHA_RE = re.compile(r"^[0-9a-f]{40}$")
_REPO_SLUG_RE = re.compile(r"^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$")
_POS_INT_RE = re.compile(r"^[1-9]\d*$")
_WORKFLOW_RUN_RE = re.compile(r"/actions/runs/(\d+)(?:/.*)?$")


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _rel_path(path: Path, repo_root: Path = REPO_ROOT) -> str:
    try:
        return str(path.resolve().relative_to(repo_root.resolve()))
    except ValueError:
        return str(path)


def load_json_required(path: Path, label: str) -> Dict[str, Any]:
    if not path.exists() or not path.is_file():
        raise FileNotFoundError(f"Missing mandatory receipt '{label}': {path}")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"Malformed JSON in mandatory receipt '{label}' ({path}): {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"Mandatory receipt '{label}' ({path}) must be a JSON object")
    return data


def load_json_optional(path: Optional[Path], label: str) -> Optional[Dict[str, Any]]:
    if path is None or not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"Malformed JSON in optional receipt '{label}' ({path}): {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"Optional receipt '{label}' ({path}) must be a JSON object")
    return data


def git_rev(ref: str, *, repo_root: Path = REPO_ROOT) -> str:
    """Resolve `ref` to a peeled 40-char commit SHA via `git rev-parse --verify <ref>^{commit}` (H4)."""
    if not isinstance(ref, str) or not ref.strip():
        raise ValueError(f"Empty git ref: {ref!r}")
    p = subprocess.run(
        ["git", "rev-parse", "--verify", f"{ref.strip()}^{{commit}}"],
        cwd=repo_root,
        capture_output=True,
        text=True,
    )
    sha = p.stdout.strip().lower()
    if p.returncode != 0 or not _FULL_SHA_RE.match(sha):
        err = p.stderr.strip() or p.stdout.strip() or f"rc={p.returncode}"
        raise ValueError(f"Unable to resolve git ref {ref!r} to a commit SHA: {err}")
    return sha


def git_tag_commit(tag: str, *, repo_root: Path = REPO_ROOT) -> Optional[str]:
    """Return peeled 40-char commit SHA for `refs/tags/<tag>` if the tag exists, else None (H4)."""
    if not isinstance(tag, str) or not tag.strip():
        return None
    p = subprocess.run(
        ["git", "rev-parse", "--verify", f"refs/tags/{tag.strip()}^{{commit}}"],
        cwd=repo_root,
        capture_output=True,
        text=True,
    )
    sha = p.stdout.strip().lower()
    if p.returncode == 0 and _FULL_SHA_RE.match(sha):
        return sha
    return None


def git_is_ancestor(
    ancestor_sha: str,
    descendant_ref: str = "HEAD",
    *,
    repo_root: Path = REPO_ROOT,
) -> bool:
    """Return True iff `ancestor_sha` is a valid 40-char commit SHA in Git that is an ancestor of `descendant_ref` (H4)."""
    if not isinstance(ancestor_sha, str) or not _FULL_SHA_RE.match(ancestor_sha):
        return False
    try:
        resolved = git_rev(ancestor_sha, repo_root=repo_root)
    except ValueError:
        return False
    if resolved != ancestor_sha:
        return False
    p = subprocess.run(
        ["git", "merge-base", "--is-ancestor", ancestor_sha, descendant_ref],
        cwd=repo_root,
        capture_output=True,
        text=True,
    )
    return p.returncode == 0


def _normalize_repo_slug(raw: Any) -> Optional[str]:
    if not isinstance(raw, str):
        return None
    s = raw.strip().rstrip("/")
    for prefix in ("https://github.com/", "http://github.com/", "git@github.com:"):
        if s.startswith(prefix):
            s = s[len(prefix):]
            break
    if s.endswith(".git"):
        s = s[:-4]
    return s if _REPO_SLUG_RE.match(s) else None


def _validate_run_id(raw: Any, label: str) -> str:
    s = str(raw).strip()
    if not _POS_INT_RE.match(s):
        raise ValueError(f"Invalid {label} (expected positive integer): {raw!r}")
    return s


def _require_finite_num(obj: Dict[str, Any], key: str, ctx: str) -> float:
    val = obj.get(key)
    if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
        raise ValueError(f"Missing or non-finite numeric field '{ctx}.{key}': {val!r}")
    return float(val)


def _require_int(obj: Dict[str, Any], key: str, ctx: str) -> int:
    val = obj.get(key)
    if isinstance(val, bool) or not isinstance(val, int):
        raise ValueError(f"Missing or non-integer field '{ctx}.{key}': {val!r}")
    return val


def _receipt_meta(path: Path, data: Dict[str, Any], repo_root: Path = REPO_ROOT) -> Dict[str, Any]:
    schema = data.get("schema") or data.get("schema_version")
    meta: Dict[str, Any] = {
        "path": _rel_path(path, repo_root),
        "sha256": sha256_file(path),
    }
    if schema is not None:
        meta["schema"] = str(schema)
    return meta


def _extract_check_observed(checks: List[Dict[str, Any]], name: str) -> Optional[Any]:
    for c in checks:
        if isinstance(c, dict) and c.get("check") == name:
            return c.get("observed")
    return None


def _validate_and_normalize_signoff(
    signoff: Dict[str, Any],
    *,
    path: Path,
    ci_run_id: str,
    repo_slug: str,
    frozen_silicon_commit: str,
    repo_root: Path,
) -> Dict[str, Any]:
    if signoff.get("verdict") != "PASS":
        raise ValueError(f"signoff_audit verdict is not PASS: {signoff.get('verdict')!r}")
    if signoff.get("release_ready") is not True:
        raise ValueError(f"signoff_audit release_ready is not True: {signoff.get('release_ready')!r}")
    if signoff.get("audit_mode") != "release":
        raise ValueError(f"signoff_audit audit_mode must be 'release', got {signoff.get('audit_mode')!r}")
    gate_failures = signoff.get("release_gate_failures")
    if not isinstance(gate_failures, list) or len(gate_failures) != 0:
        raise ValueError(f"signoff_audit has non-empty release_gate_failures: {gate_failures!r}")

    # Cross-check CI run ID against signoff_audit recorded run ID and workflow_url
    recorded_run_id = str(signoff.get("ci_run_id", "")).strip()
    if not _POS_INT_RE.match(recorded_run_id):
        raise ValueError(f"signoff_audit missing valid numeric ci_run_id: {recorded_run_id!r}")
    if recorded_run_id != ci_run_id:
        raise ValueError(
            f"CI run ID mismatch: --ci-run-id={ci_run_id} != signoff_audit.ci_run_id={recorded_run_id}"
        )

    ci_meta = signoff.get("ci_metadata") or {}
    commit_meta = ci_meta.get("commit_id") if isinstance(ci_meta, dict) else {}
    if isinstance(commit_meta, dict):
        wf_url = commit_meta.get("workflow_url")
        if isinstance(wf_url, str) and wf_url.strip():
            m_wf = _WORKFLOW_RUN_RE.search(wf_url)
            if not m_wf or m_wf.group(1) != ci_run_id:
                raise ValueError(
                    f"CI run ID mismatch against signoff_audit workflow_url: --ci-run-id={ci_run_id}, workflow_url={wf_url!r}"
                )
        rec_repo = _normalize_repo_slug(commit_meta.get("repo"))
        if rec_repo is not None and rec_repo != repo_slug:
            raise ValueError(
                f"Repository mismatch: --repo-slug={repo_slug!r} != signoff_audit repo={rec_repo!r}"
            )

    # Validate frozen RTL identity
    frozen = signoff.get("frozen_rtl_identity")
    if not isinstance(frozen, dict):
        raise ValueError("signoff_audit missing frozen_rtl_identity")
    if frozen.get("git_diff_src_and_v02_rtl_empty") is not True:
        raise ValueError("signoff_audit frozen_rtl_identity.git_diff_src_and_v02_rtl_empty is not True")
    if frozen.get("v02_rtl_vs_src_parity_clean") is not True:
        raise ValueError("signoff_audit frozen_rtl_identity.v02_rtl_vs_src_parity_clean is not True")
    rec_frozen_sha = str(frozen.get("frozen_ref_sha", "")).strip().lower()
    if not _FULL_SHA_RE.match(rec_frozen_sha):
        raise ValueError(f"signoff_audit frozen_ref_sha is not a valid 40-char SHA: {rec_frozen_sha!r}")
    if rec_frozen_sha != frozen_silicon_commit:
        raise ValueError(
            f"Frozen silicon commit mismatch: --frozen-ref resolved to {frozen_silicon_commit} "
            f"!= signoff_audit frozen_ref_sha {rec_frozen_sha}"
        )

    # Validate mandatory metrics_audit & STA corners
    ma = signoff.get("metrics_audit")
    if not isinstance(ma, dict):
        raise ValueError("signoff_audit missing metrics_audit")
    if ma.get("all_strict_thresholds_passed") is not True:
        raise ValueError("signoff_audit metrics_audit.all_strict_thresholds_passed is not True")
    strict_pass = _require_int(ma, "strict_checks_passed", "signoff_audit.metrics_audit")
    strict_tot = _require_int(ma, "strict_checks_total", "signoff_audit.metrics_audit")
    if strict_tot <= 0 or strict_pass != strict_tot:
        raise ValueError(
            f"signoff_audit strict checks incomplete: {strict_pass}/{strict_tot}"
        )

    sta_corners = ma.get("sta_corners")
    if not isinstance(sta_corners, dict):
        raise ValueError("signoff_audit.metrics_audit missing sta_corners")
    norm_corners: Dict[str, Any] = {}
    for ckey in ("slow", "typ", "fast"):
        c = sta_corners.get(ckey)
        if not isinstance(c, dict):
            raise ValueError(f"signoff_audit.metrics_audit.sta_corners missing corner '{ckey}'")
        setup_ws = _require_finite_num(c, "setup_ws_ns", f"sta_corners.{ckey}")
        hold_ws = _require_finite_num(c, "hold_ws_ns", f"sta_corners.{ckey}")
        if setup_ws <= 0.0 or hold_ws <= 0.0:
            raise ValueError(
                f"signoff_audit corner '{ckey}' has non-positive slack: setup={setup_ws}, hold={hold_ws}"
            )
        sram_slew = _require_int(c, "sram_pin_slew_vio", f"sta_corners.{ckey}")
        if sram_slew != 0:
            raise ValueError(f"signoff_audit corner '{ckey}' has non-zero SRAM slew violations: {sram_slew}")
        max_cap = _require_int(c, "max_cap_vio", f"sta_corners.{ckey}")
        max_fan = _require_int(c, "max_fanout_vio", f"sta_corners.{ckey}")
        if max_cap != 0 or max_fan != 0:
            raise ValueError(
                f"signoff_audit corner '{ckey}' has non-zero cap/fanout violations: cap={max_cap}, fanout={max_fan}"
            )
        fmax = c.get("fmax_mhz")
        if fmax is None:
            if (16.667 - setup_ws) <= 0:
                raise ValueError(f"Invalid fmax computation for corner '{ckey}'")
            fmax = 1000.0 / (16.667 - setup_ws)
        else:
            fmax = _require_finite_num(c, "fmax_mhz", f"sta_corners.{ckey}")
        std_adv = c.get("stdcell_design_target_slew_advisories")
        if std_adv is None:
            std_adv = _require_int(c, "max_slew_vio", f"sta_corners.{ckey}")
        else:
            std_adv = _require_int(c, "stdcell_design_target_slew_advisories", f"sta_corners.{ckey}")
        norm_corners[ckey] = {
            "corner": c.get("corner"),
            "setup_ws_ns": setup_ws,
            "hold_ws_ns": hold_ws,
            "fmax_mhz": fmax,
            "max_cap_vio": max_cap,
            "max_fanout_vio": max_fan,
            "max_slew_vio": c.get("max_slew_vio"),
            "sram_pin_slew_vio": sram_slew,
            "stdcell_design_target_slew_advisories": std_adv,
        }

    ds = ma.get("design_summary")
    if not isinstance(ds, dict):
        raise ValueError("signoff_audit.metrics_audit missing design_summary")
    util_pct = _require_finite_num(ds, "utilization_total_pct", "design_summary")
    stdcells = _require_int(ds, "stdcell_instances", "design_summary")
    seq_cells = _require_int(ds, "sequential_cells", "design_summary")
    power_mw = _require_finite_num(ds, "power_total_mw_typ", "design_summary")

    checks_list = ma.get("checks") or []
    key_zero_counts = {
        "route_drc_errors": _extract_check_observed(checks_list, "route__drc_errors"),
        "lvs_errors": _extract_check_observed(checks_list, "design__lvs_error__count"),
        "antenna_violations": _extract_check_observed(checks_list, "route__antenna_violation__count"),
        "inferred_latches": _extract_check_observed(checks_list, "design__inferred_latch__count"),
        "max_cap_violations": sum(norm_corners[k]["max_cap_vio"] for k in ("slow", "typ", "fast")),
        "max_fanout_violations": sum(norm_corners[k]["max_fanout_vio"] for k in ("slow", "typ", "fast")),
    }
    for kz_name, kz_val in key_zero_counts.items():
        if kz_val != 0:
            raise ValueError(f"signoff_audit mandatory zero metric '{kz_name}' is not 0: {kz_val!r}")

    # Validate precheck and gate-level test audits
    precheck = signoff.get("precheck_audit")
    if not isinstance(precheck, dict):
        raise ValueError("signoff_audit missing precheck_audit")
    if precheck.get("all_10_passed") is not True or precheck.get("klayout_drc_all_zero") is not True:
        raise ValueError("signoff_audit precheck_audit did not cleanly pass all 10 checks and 0 KLayout DRC items")
    pc_passed = _require_int(precheck, "passed", "precheck_audit")
    pc_total = _require_int(precheck, "total", "precheck_audit")
    pc_skipped = _require_int(precheck, "skipped", "precheck_audit")
    pc_drc_map = precheck.get("klayout_drc_xml_item_counts") or {}
    pc_drc_total = sum(int(v) for v in pc_drc_map.values())

    gl = signoff.get("gatelevel_test_audit")
    if not isinstance(gl, dict):
        raise ValueError("signoff_audit missing gatelevel_test_audit")
    if gl.get("all_8_passed") is not True:
        raise ValueError("signoff_audit gatelevel_test_audit did not pass all 8 tests")
    gl_passed = _require_int(gl, "passed", "gatelevel_test_audit")
    gl_total = _require_int(gl, "total", "gatelevel_test_audit")
    gl_skipped = _require_int(gl, "skipped", "gatelevel_test_audit")

    deliv = signoff.get("deliverable_digests")
    if not isinstance(deliv, dict) or not deliv:
        raise ValueError("signoff_audit missing deliverable_digests")

    # Concise normalized forensics (B11)
    raw_forensics = signoff.get("gds_logs_forensics") or {}
    norm_slew_bd: Dict[str, Any] = {}
    for ckey, sdata in (raw_forensics.get("slew_violator_breakdown") or {}).items():
        if isinstance(sdata, dict):
            norm_slew_bd[ckey] = {
                "reported_max_slew_count": sdata.get("reported_max_slew_count"),
                "total_violators": sdata.get("total_violators"),
                "sram_pin_violators": sdata.get("sram_pin_violators"),
                "stdcell_pin_violators": sdata.get("stdcell_pin_violators"),
                "worst_sram_pin": sdata.get("worst_sram_pin"),
                "worst_stdcell_pin": sdata.get("worst_stdcell_pin"),
            }

    adv = ma.get("advisories_and_honest_caveats") or {}
    norm_adv = {
        "sram_macro_slew_hard_gate": {
            k: v
            for k, v in (adv.get("sram_macro_slew_hard_gate") or {}).items()
            if k != "violators"
        },
        "stdcell_design_target_slew_advisories": adv.get("stdcell_design_target_slew_advisories"),
        "final_ir_drop_vpwr_mv": adv.get("final_ir_drop_vpwr_mv"),
        "final_ir_drop_vgnd_mv": adv.get("final_ir_drop_vgnd_mv"),
        "magic_illegal_overlap_count": adv.get("magic_illegal_overlap_count"),
        "disconnected_pin_count": adv.get("disconnected_pin_count"),
        "critical_disconnected_pin_count": adv.get("critical_disconnected_pin_count"),
    }

    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "receipt_schema": signoff.get("schema"),
        "audit_mode": signoff.get("audit_mode"),
        "release_ready": True,
        "verdict": "PASS",
        "ci_run_id": recorded_run_id,
        "release_gate_failures": [],
        "frozen_rtl_identity": {
            "git_head_sha": frozen.get("git_head_sha"),
            "frozen_ref_requested": frozen.get("frozen_ref_requested"),
            "frozen_ref_sha": rec_frozen_sha,
            "git_diff_src_and_v02_rtl_empty": True,
            "v02_rtl_vs_src_parity_clean": True,
            "counts": frozen.get("counts"),
        },
        "metrics_audit": {
            "all_strict_thresholds_passed": True,
            "strict_checks_total": strict_tot,
            "strict_checks_passed": strict_pass,
            "strict_checks_failed": 0,
            "sta_corners": norm_corners,
            "key_zero_counts": key_zero_counts,
            "design_summary": {
                "die_bbox_um": ds.get("die_bbox_um"),
                "die_area_um2": ds.get("die_area_um2"),
                "total_instances": ds.get("total_instances"),
                "stdcell_instances": stdcells,
                "sequential_cells": seq_cells,
                "macro_instances": ds.get("macro_instances"),
                "utilization_total_pct": util_pct,
                "utilization_stdcell_pct": ds.get("utilization_stdcell_pct"),
                "route_wirelength_um": ds.get("route_wirelength_um"),
                "route_vias": ds.get("route_vias"),
                "power_total_mw_typ": power_mw,
            },
            "advisories_and_honest_caveats": norm_adv,
        },
        "precheck_audit": {
            "passed": pc_passed,
            "failed": precheck.get("failed", 0),
            "skipped": pc_skipped,
            "total": pc_total,
            "all_10_passed": True,
            "klayout_drc_xml_item_counts": pc_drc_map,
            "klayout_drc_total_items": pc_drc_total,
            "klayout_drc_all_zero": True,
        },
        "gatelevel_test_audit": {
            "passed": gl_passed,
            "failed": gl.get("failed", 0),
            "skipped": gl_skipped,
            "total": gl_total,
            "all_8_passed": True,
            "total_wall_time_s": gl.get("total_wall_time_s"),
        },
        "gds_logs_forensics": {
            "slew_violator_breakdown": norm_slew_bd,
            "final_ir_drop_connectivity": raw_forensics.get("final_ir_drop_connectivity"),
        },
        "deliverable_digests": deliv,
    }


def _validate_and_normalize_sdf(sdf: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    verdict = sdf.get("verdict")
    if not isinstance(verdict, dict) or verdict.get("overall_pass") is not True:
        raise ValueError(f"sdf_full_interconnect verdict.overall_pass is not True: {verdict!r}")
    for flag in ("interconnect_100pct_annotated", "nominal_3corner_60mhz_all_pass", "negative_control_overclock_proven"):
        if verdict.get(flag) is not True:
            raise ValueError(f"sdf_full_interconnect verdict.{flag} is not True: {verdict.get(flag)!r}")
    tm = sdf.get("transparency_metrics")
    if not isinstance(tm, dict):
        raise ValueError("sdf_full_interconnect missing transparency_metrics")
    ic_ret = _require_int(tm, "retained_interconnects", "sdf.transparency_metrics")
    ic_orig = _require_int(tm, "total_extracted_interconnects", "sdf.transparency_metrics")
    ic_pct = _require_finite_num(tm, "retained_interconnect_pct", "sdf.transparency_metrics")
    sram_arcs = _require_int(tm, "sram_per_bit_arcs_annotated", "sdf.transparency_metrics")
    nc = sdf.get("negative_control_overclock")
    if not isinstance(nc, dict):
        raise ValueError("sdf_full_interconnect missing negative_control_overclock")
    nc_pass = _require_int(nc, "pass_count", "sdf.negative_control_overclock")
    nc_x = _require_int(nc, "x_leak_cycles", "sdf.negative_control_overclock")
    nc_freq = nc.get("freq_mhz")

    # Compute total SDF/VPI errors from runs if present
    runs = sdf.get("runs")
    sdf_errors_total = 0
    if isinstance(runs, dict):
        for r in runs.values():
            if isinstance(r, dict):
                sdf_errors_total += int(r.get("sdf_errors", 0) or 0) + int(r.get("vpi_errors", 0) or 0)

    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "campaign": sdf.get("campaign"),
        "verdict": dict(verdict),
        "transparency_metrics": {
            "total_extracted_interconnects": ic_orig,
            "retained_interconnects": ic_ret,
            "retained_interconnect_pct": ic_pct,
            "iopath_count": tm.get("iopath_count"),
            "sram_per_bit_arcs_annotated": sram_arcs,
            "annotated_sdf_cells": tm.get("annotated_sdf_cells"),
            "sdf_vpi_errors_total": sdf_errors_total,
        },
        "negative_control_overclock": {
            "job": nc.get("job"),
            "freq_mhz": nc_freq,
            "pass_count": nc_pass,
            "x_leak_cycles": nc_x,
            "overclock_failure_proven": nc.get("overclock_failure_proven"),
        },
        "netlist_stats": sdf.get("netlist_stats"),
        "corner_delay_comparison_60mhz": sdf.get("corner_delay_comparison_60mhz"),
    }


def _validate_and_normalize_equiv(equiv: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    es = equiv.get("summary")
    if not isinstance(es, dict):
        raise ValueError("equiv_routed_gl missing summary")
    if es.get("all_equivalent") is not True:
        raise ValueError(f"equiv_routed_gl summary.all_equivalent is not True: {es!r}")
    ev_label = es.get("verdict")
    if not isinstance(ev_label, str) or not ev_label.strip():
        raise ValueError(f"equiv_routed_gl missing explicit summary.verdict: {ev_label!r}")
    ev_p = _require_int(es, "total_equiv_cells_proven", "equiv_routed_gl.summary")
    ev_u = _require_int(es, "total_equiv_cells_unproven", "equiv_routed_gl.summary")
    if ev_p <= 0 or ev_u != 0:
        raise ValueError(f"equiv_routed_gl cell proof invalid: proven={ev_p}, unproven={ev_u}")
    gl_sha = equiv.get("gl_netlist_sha256")
    if not isinstance(gl_sha, str) or len(gl_sha.strip()) < 16:
        raise ValueError(f"equiv_routed_gl missing gl_netlist_sha256: {gl_sha!r}")

    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "mode": equiv.get("mode"),
        "is_routed_pdk_netlist": equiv.get("is_routed_pdk_netlist"),
        "gl_netlist": equiv.get("gl_netlist"),
        "gl_netlist_sha256": gl_sha,
        "sram_blackbox_module": equiv.get("sram_blackbox_module"),
        "sram_blackbox_cut_points": equiv.get("sram_blackbox_cut_points"),
        "summary": {
            "verdict": ev_label,
            "all_equivalent": True,
            "top_proven": es.get("top_proven"),
            "targets_proven": es.get("targets_proven"),
            "targets_total": es.get("targets_total"),
            "total_equiv_cells_proven": ev_p,
            "total_equiv_cells_unproven": ev_u,
            "total_elapsed_s": es.get("total_elapsed_s"),
        },
    }


def _validate_and_normalize_cdc(cdc: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    cs = cdc.get("summary")
    if not isinstance(cs, dict):
        raise ValueError("cdc_routed_gl missing summary")
    if cs.get("verdict") != "PASS":
        raise ValueError(f"cdc_routed_gl summary.verdict is not PASS: {cs.get('verdict')!r}")
    failures = _require_int(cs, "failures", "cdc_routed_gl.summary")
    if failures != 0:
        raise ValueError(f"cdc_routed_gl summary.failures is non-zero: {failures}")
    dp_pass = _require_int(cs, "data_pins_pure_2ff_pass", "cdc_routed_gl.summary")
    dp_tot = _require_int(cs, "data_pins_total", "cdc_routed_gl.summary")
    if dp_tot <= 0 or dp_pass != dp_tot:
        raise ValueError(f"cdc_routed_gl data pin 2-FF coverage incomplete: {dp_pass}/{dp_tot}")
    nl_sha = cdc.get("netlist_sha256")
    if not isinstance(nl_sha, str) or len(nl_sha.strip()) < 16:
        raise ValueError(f"cdc_routed_gl missing netlist_sha256: {nl_sha!r}")

    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "receipt_schema": cdc.get("schema"),
        "mode": cdc.get("mode"),
        "top_module": cdc.get("top_module"),
        "input_source": cdc.get("input_source"),
        "netlist_sha256": nl_sha,
        "summary": dict(cs),
    }


def _validate_and_normalize_fuzz_totals(data: Dict[str, Any], label: str, path: Path, repo_root: Path) -> Dict[str, Any]:
    totals = data.get("totals")
    if not isinstance(totals, dict):
        raise ValueError(f"{label} missing totals dict")
    passed = _require_int(totals, "passed", f"{label}.totals")
    total_key = "scenarios" if "scenarios" in totals else "total"
    total = _require_int(totals, total_key, f"{label}.totals")
    failed = _require_int(totals, "failed", f"{label}.totals")
    if total <= 0 or failed != 0 or passed != total:
        raise ValueError(f"{label} did not cleanly pass: passed={passed}, total={total}, failed={failed}")
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "scenarios": total,
        "passed": passed,
        "failed": failed,
        "total_sim_cycles": totals.get("total_sim_cycles"),
        "total_xz_violations": totals.get("total_xz_violations"),
        "total_od_violations": totals.get("total_od_violations"),
    }


def _summarize_optional_host_disc_4port(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    s1 = data.get("stage1_autonomous_4port") or {}
    s2 = data.get("stage2_deliberate_overload_recovery") or {}
    ov = s1.get("simultaneous_4port_overlap") or {}
    se = s1.get("solo_vs_concurrent_exact_equality") or {}
    total_edges = 0
    max_delta = 0
    all_exact = bool(se)
    for port_data in se.values():
        if not isinstance(port_data, dict):
            continue
        for ek, ev in port_data.items():
            if isinstance(ev, dict) and "concurrent_count" in ev:
                total_edges += int(ev.get("concurrent_count", 0))
                max_delta = max(max_delta, int(ev.get("max_delta_clks", 0)))
                if ev.get("exact_equal") is not True:
                    all_exact = False
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "overall_pass": data.get("overall_pass"),
        "chip_id": data.get("chip_id"),
        "hw_rev": data.get("hw_rev"),
        "frozen_bundle_sha256": (data.get("frozen_firmware") or {}).get("frozen_bundle_sha256"),
        "stage1_pass": s1.get("pass"),
        "stage2_pass": s2.get("pass"),
        "autonomous_window_clks": s1.get("autonomous_window_clks"),
        "host_spi_clocks_during_run": s1.get("host_spi_clocks_during_run"),
        "od_violations": s1.get("od_violations"),
        "bus_contention_cycles": s1.get("bus_contention_cycles"),
        "porta_covered_by_all_4_pct": ov.get("porta_covered_by_all_4_pct"),
        "solo_vs_concurrent_total_edges": total_edges,
        "solo_vs_concurrent_max_delta_clks": max_delta,
        "solo_vs_concurrent_all_exact": all_exact,
    }


def _summarize_optional_wheel_pwm(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    cps = (data.get("cumulative_pulse_scheduler") or {}).get("benchmark_summary") or {}
    tbc = data.get("timing_boundary_certificates") or {}
    cases_summary = []
    for c in tbc.get("cases") or []:
        if not isinstance(c, dict):
            continue
        cp = c.get("certificate_pair") or {}
        cases_summary.append({
            "case_name": c.get("case_name"),
            "legal_deadline_clks": cp.get("legal_deadline_clks"),
            "too_tight_deadline_clks": cp.get("too_tight_deadline_clks"),
            "boundary_tight": cp.get("boundary_tight"),
        })
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "receipt_schema": data.get("schema"),
        "overall_pass": data.get("overall_pass"),
        "clock_hz": data.get("clock_hz"),
        "cumulative_benchmark_summary": {
            "total_cases": cps.get("total_cases"),
            "cumulative_certified_count": cps.get("cumulative_certified_count"),
            "independent_certified_count": cps.get("independent_certified_count"),
            "median_nominal_error_reduction_x": cps.get("median_nominal_error_reduction_x"),
            "max_nominal_error_reduction_x": cps.get("max_nominal_error_reduction_x"),
        },
        "timing_boundary_summary": {
            "all_boundary_tight": tbc.get("all_boundary_tight"),
            "all_legal_rtl_passed": tbc.get("all_legal_rtl_passed"),
            "all_too_tight_rtl_missed": tbc.get("all_too_tight_rtl_missed"),
            "cases": cases_summary,
        },
    }


def _summarize_optional_waveform_cls(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    sw = data.get("analytical_sweep_256") or {}
    lr = data.get("live_rtl_verification") or {}
    agg = lr.get("aggregate") or {}
    passed = (
        sw.get("symbolic_verified_total") == sw.get("total_alphabets")
        and agg.get("silent_wrong_replies") == 0
        and agg.get("clean_decoded") == agg.get("clean_total")
        and agg.get("shifted_1flip_corrected") == agg.get("shifted_1flip_total")
        and agg.get("ambiguous_invalid_erased") == agg.get("ambiguous_invalid_total")
    )
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "suite": data.get("suite"),
        "release_profile": data.get("release_profile"),
        "overall_pass": passed,
        "analytical_sweep_summary": {
            "total_alphabets": sw.get("total_alphabets"),
            "solved_total": sw.get("solved_total"),
            "abstain_ambiguity_witness": sw.get("abstain_ambiguity_witness"),
            "symbolic_verified_total": sw.get("symbolic_verified_total"),
            "imem_feasible_classifiers": sw.get("imem_feasible_classifiers"),
            "imem_overflow_fail_closed_guards": sw.get("imem_overflow_fail_closed_guards"),
        },
        "live_rtl_summary": {
            "programs_verified": lr.get("programs_verified"),
            "aggregate": agg,
            "clean_decode_rate_pct": lr.get("clean_decode_rate_pct"),
            "shifted_1flip_correction_rate_pct": lr.get("shifted_1flip_correction_rate_pct"),
            "ambiguous_invalid_erasure_rate_pct": lr.get("ambiguous_invalid_erasure_rate_pct"),
        },
    }


def _summarize_optional_blind_stranger(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "receipt_schema": data.get("schema_version"),
        "specs_sha256": data.get("specs_sha256"),
        "summary": data.get("summary"),
    }


def _summarize_optional_mutation(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "suite": data.get("suite"),
        "total_mutants": data.get("total_mutants"),
        "killed": data.get("killed"),
        "survived": data.get("survived"),
        "mutation_score_pct": data.get("mutation_score_pct"),
        "survived_ids": data.get("survived_ids"),
        "stage1_kills": data.get("stage1_kills"),
        "stage2_only_kills": data.get("stage2_only_kills"),
        "by_compiler_pass": data.get("by_compiler_pass"),
    }


def _summarize_optional_fpga(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    s0 = data.get("stage0_cold_boot") or {}
    s1 = data.get("stage1_spi_mode0") or {}
    s2 = data.get("stage2_hot_reload_i2c_recovery") or {}
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "environment": data.get("environment"),
        "label_policy": data.get("label_policy"),
        "mode": data.get("mode"),
        "host_spi_hz": data.get("host_spi_hz"),
        "overall_pass": data.get("overall_pass"),
        "chip_id": s0.get("chip_id"),
        "csr_hw_rev": s0.get("csr_hw_rev"),
        "neg_ctrl_corrupted_crc_rejected": s1.get("neg_ctrl_corrupted_crc_rejected"),
        "recovery_scl_clocks_seen": s2.get("recovery_scl_clocks_seen"),
        "status_magic": s2.get("status_magic"),
        "bus_contention_cycles": data.get("bus_contention_cycles"),
    }


def _summarize_optional_formal_nonvacuity(data: Dict[str, Any], path: Path, repo_root: Path) -> Dict[str, Any]:
    t5b = data.get("test_05b_formal_nonvacuity_mutations") or {}
    return {
        "receipt_path": _rel_path(path, repo_root),
        "receipt_sha256": sha256_file(path),
        "suite": data.get("suite"),
        "test_05a_illegal_opcode_sweep": data.get("test_05a_illegal_opcode_sweep"),
        "test_05b_formal_nonvacuity_mutations": {
            k: v for k, v in t5b.items() if k != "mutants"
        },
    }


def build_manifest(
    *,
    release_tag: str,
    frozen_ref: str,
    ci_run_id: str,
    repo_slug: str,
    signoff_path: Path,
    sdf_full_path: Path,
    equiv_routed_path: Path,
    cdc_routed_path: Path,
    ablation_path: Path,
    curves_path: Path,
    parity_path: Path,
    hostile_path: Path,
    niche_path: Path,
    iso_path: Path,
    formal_v02_path: Path,
    formal_iso_path: Path,
    software_ref: str = "HEAD",
    recorded_software_ref_label: Optional[str] = None,
    reverification_run_id: Optional[str] = None,
    repo_root: Path = REPO_ROOT,
    wheel_pwm_path: Optional[Path] = None,
    waveform_cls_path: Optional[Path] = None,
    blind_stranger_path: Optional[Path] = None,
    host_disc_4port_path: Optional[Path] = None,
    mut_compiler_path: Optional[Path] = None,
    fpga_bench_path: Optional[Path] = None,
    formal_nonvacuity_path: Optional[Path] = None,
    deep_hostile_path: Optional[Path] = None,
    bproto_diff_fuzz_path: Optional[Path] = None,
    lockstep_twins_path: Optional[Path] = None,
    fasttri_upgrade_path: Optional[Path] = None,
) -> Dict[str, Any]:
    # 1. Fail-closed identity & argument validation (H4, H5)
    norm_repo = _normalize_repo_slug(repo_slug)
    if norm_repo is None:
        raise ValueError(f"Invalid --repo-slug (expected owner/repo): {repo_slug!r}")
    orig_run_id = _validate_run_id(ci_run_id, "--ci-run-id")
    rev_run_id = (
        _validate_run_id(reverification_run_id, "--reverification-run-id")
        if reverification_run_id is not None
        else None
    )

    if not isinstance(release_tag, str) or not release_tag.strip():
        raise ValueError(f"Invalid --release-tag: {release_tag!r}")
    release_tag = release_tag.strip()

    frozen_silicon_commit = git_rev(frozen_ref, repo_root=repo_root)
    software_revision = git_rev(software_ref, repo_root=repo_root)
    software_ref_label = (
        software_ref.strip()
        if recorded_software_ref_label is None
        else str(recorded_software_ref_label).strip()
    )
    if not software_ref_label or "unknown" in software_ref_label.lower():
        raise ValueError(f"Invalid software_ref label: {recorded_software_ref_label!r}")
    release_tag_commit = git_tag_commit(release_tag, repo_root=repo_root)

    # 2. Load ALL 12 mandatory receipts strictly (fail closed if ANY is missing or invalid)
    signoff_raw = load_json_required(signoff_path, "signoff_audit")
    sdf_raw = load_json_required(sdf_full_path, "sdf_full_interconnect")
    equiv_raw = load_json_required(equiv_routed_path, "equiv_routed_gl")
    cdc_raw = load_json_required(cdc_routed_path, "cdc_routed_gl")
    ablation_raw = load_json_required(ablation_path, "blind_stateful_ablation")
    curves_raw = load_json_required(curves_path, "concurrency_admission_curves")
    parity_raw = load_json_required(parity_path, "headline_suite_parity")
    hostile_raw = load_json_required(hostile_path, "wholechip_hostile_fuzz")
    niche_raw = load_json_required(niche_path, "niche_edge_fuzz")
    iso_raw = load_json_required(iso_path, "solo_vs_4way_isolation")
    formal_v02_raw = load_json_required(formal_v02_path, "formal_v02")
    formal_iso_raw = load_json_required(formal_iso_path, "formal_isolation")

    # 3. Validate mandatory receipts & normalize summaries (H5, B11)
    signoff_norm = _validate_and_normalize_signoff(
        signoff_raw,
        path=signoff_path,
        ci_run_id=orig_run_id,
        repo_slug=norm_repo,
        frozen_silicon_commit=frozen_silicon_commit,
        repo_root=repo_root,
    )
    sdf_norm = _validate_and_normalize_sdf(sdf_raw, sdf_full_path, repo_root)
    equiv_norm = _validate_and_normalize_equiv(equiv_raw, equiv_routed_path, repo_root)
    cdc_norm = _validate_and_normalize_cdc(cdc_raw, cdc_routed_path, repo_root)

    if ablation_raw.get("overall_pass") is not True or not isinstance(ablation_raw.get("ablation_summary"), dict):
        raise ValueError("blind_stateful_ablation receipt did not pass or is missing ablation_summary")
    if curves_raw.get("overall_pass") is not True:
        raise ValueError(f"concurrency_admission_curves overall_pass is not True: {curves_raw.get('overall_pass')!r}")

    parity_sum = parity_raw.get("overall_summary")
    if not isinstance(parity_sum, dict) or parity_sum.get("all_pass") is not True:
        raise ValueError("headline_suite_parity receipt missing overall_summary or all_pass != True")
    par_pass = _require_int(parity_sum, "suites_passed", "headline_suite_parity.overall_summary")
    par_tot = _require_int(parity_sum, "suites_total", "headline_suite_parity.overall_summary")
    if par_tot <= 0 or par_pass != par_tot:
        raise ValueError(f"headline_suite_parity suites incomplete: {par_pass}/{par_tot}")

    hostile_norm = _validate_and_normalize_fuzz_totals(hostile_raw, "wholechip_hostile_fuzz", hostile_path, repo_root)
    niche_norm = _validate_and_normalize_fuzz_totals(niche_raw, "niche_edge_fuzz", niche_path, repo_root)

    iso_solo = iso_raw.get("solo") or {}
    iso_conc = iso_raw.get("concurrent_4way") or {}
    solo_p_key = "passed_tasks" if "passed_tasks" in iso_solo else "passed"
    solo_t_key = "total_tasks" if "total_tasks" in iso_solo else "total"
    solo_p = _require_int(iso_solo, solo_p_key, "solo_vs_4way_isolation.solo")
    solo_t = _require_int(iso_solo, solo_t_key, "solo_vs_4way_isolation.solo")
    conc_lp = _require_int(iso_conc, "passed_lanes", "solo_vs_4way_isolation.concurrent_4way")
    conc_lt = _require_int(iso_conc, "total_lanes", "solo_vs_4way_isolation.concurrent_4way")
    conc_gp = _require_int(iso_conc, "passed_groups", "solo_vs_4way_isolation.concurrent_4way")
    conc_gt = _require_int(iso_conc, "total_groups", "solo_vs_4way_isolation.concurrent_4way")
    if solo_t <= 0 or solo_p != solo_t or conc_lt <= 0 or conc_lp != conc_lt or conc_gt <= 0 or conc_gp != conc_gt:
        raise ValueError("solo_vs_4way_isolation receipt did not cleanly pass all solo/concurrent lanes & groups")

    fv02_sum = formal_v02_raw.get("summary")
    if not isinstance(fv02_sum, dict) or fv02_sum.get("all_qed") is not True:
        raise ValueError("formal_v02 receipt missing summary or all_qed != True")
    fiso_sum = formal_iso_raw.get("summary")
    if not isinstance(fiso_sum, dict) or fiso_sum.get("all_proven") is not True:
        raise ValueError("formal_isolation receipt missing summary or all_proven != True")

    # 4. Load & summarize optional receipts (None -> "unavailable" in Markdown)
    optional_loaded: Dict[str, Tuple[Path, Dict[str, Any]]] = {}
    for opt_key, opt_path in (
        ("compiler_wheel_and_pwm_proof", wheel_pwm_path),
        ("waveform_classifier", waveform_cls_path),
        ("blind_stranger_bench", blind_stranger_path),
        ("host_disconnected_4port", host_disc_4port_path),
        ("mutation_compiler", mut_compiler_path),
        ("fpga_peer_bench", fpga_bench_path),
        ("formal_nonvacuity", formal_nonvacuity_path),
        ("deep_hostile_fuzz", deep_hostile_path),
        ("bproto_rtl_diff_fuzzer", bproto_diff_fuzz_path),
        ("lockstep_twins", lockstep_twins_path),
        ("fasttri_upgrade", fasttri_upgrade_path),
    ):
        data = load_json_optional(opt_path, opt_key)
        if data is not None and opt_path is not None:
            optional_loaded[opt_key] = (opt_path, data)

    receipt_digests: Dict[str, Dict[str, Any]] = {
        "signoff_audit": _receipt_meta(signoff_path, signoff_raw, repo_root),
        "sdf_full_interconnect": _receipt_meta(sdf_full_path, sdf_raw, repo_root),
        "equiv_routed_gl": _receipt_meta(equiv_routed_path, equiv_raw, repo_root),
        "cdc_routed_gl": _receipt_meta(cdc_routed_path, cdc_raw, repo_root),
        "blind_stateful_ablation": _receipt_meta(ablation_path, ablation_raw, repo_root),
        "concurrency_admission_curves": _receipt_meta(curves_path, curves_raw, repo_root),
        "headline_suite_parity": _receipt_meta(parity_path, parity_raw, repo_root),
        "wholechip_hostile_fuzz": _receipt_meta(hostile_path, hostile_raw, repo_root),
        "niche_edge_fuzz": _receipt_meta(niche_path, niche_raw, repo_root),
        "solo_vs_4way_isolation": _receipt_meta(iso_path, iso_raw, repo_root),
        "formal_v02": _receipt_meta(formal_v02_path, formal_v02_raw, repo_root),
        "formal_isolation": _receipt_meta(formal_iso_path, formal_iso_raw, repo_root),
    }
    for k, (p, d) in optional_loaded.items():
        receipt_digests[k] = _receipt_meta(p, d, repo_root)

    # Summarize optional receipts
    deep_hostile_norm = None
    if "deep_hostile_fuzz" in optional_loaded:
        dh_p, dh_d = optional_loaded["deep_hostile_fuzz"]
        dh_t = dh_d.get("totals") or {}
        deep_hostile_norm = {
            "receipt_path": _rel_path(dh_p, repo_root),
            "receipt_sha256": sha256_file(dh_p),
            "scenarios": dh_t.get("scenarios", dh_t.get("total")),
            "passed": dh_t.get("passed"),
            "failed": dh_t.get("failed"),
            "total_sim_cycles": dh_t.get("total_sim_cycles"),
            "total_xz_violations": dh_t.get("total_xz_violations"),
            "total_od_violations": dh_t.get("total_od_violations"),
        }

    bproto_diff_norm = None
    if "bproto_rtl_diff_fuzzer" in optional_loaded:
        df_p, df_d = optional_loaded["bproto_rtl_diff_fuzzer"]
        bproto_diff_norm = {
            "receipt_path": _rel_path(df_p, repo_root),
            "receipt_sha256": sha256_file(df_p),
            "passed": df_d.get("passed"),
            "total_cases": df_d.get("total_cases"),
            "failed": df_d.get("failed"),
            "total_rtl_simulations": df_d.get("total_rtl_simulations"),
            "superopt_cases": df_d.get("superopt_cases"),
            "negative_controls_caught": (df_d.get("negative_controls") or {}).get("caught"),
            "negative_controls_total": (df_d.get("negative_controls") or {}).get("total"),
        }

    lt_summary = None
    if "lockstep_twins" in optional_loaded:
        lt_p, lt_d = optional_loaded["lockstep_twins"]
        ta = lt_d.get("test_a_zero_false_alarms") or {}
        tb = lt_d.get("test_b_1200_bitflip_campaign") or {}
        d1 = tb.get("domain1_twin_paired_state_and_sram") or {}
        d2 = tb.get("domain2_unpaired_control") or {}
        d3 = tb.get("domain3_shared_global_bus_arbiter") or {}
        lt_summary = {
            "receipt_path": _rel_path(lt_p, repo_root),
            "receipt_sha256": sha256_file(lt_p),
            "uart_run_cycles": (ta.get("uart_1wire") or {}).get("run_cycles"),
            "spi_run_cycles": (ta.get("spi_2wire") or {}).get("run_cycles"),
            "uart_clc_trips": (ta.get("uart_1wire") or {}).get("clc_trips"),
            "spi_clc_trips": (ta.get("spi_2wire") or {}).get("clc_trips"),
            "total_flips": tb.get("total_flips"),
            "domain1_detected": d1.get("detected_by_clc_tcam"),
            "domain1_affected_any_wire": d1.get("affected_any_wire"),
            "domain1_silent_corruptions": d1.get("silent_corruptions"),
            "domain1_release_min_clks": (d1.get("clocks_to_release") or {}).get("min"),
            "domain1_release_max_clks": (d1.get("clocks_to_release") or {}).get("max"),
            "domain2_affected_any_wire": d2.get("affected_any_wire"),
            "domain2_silent_corruptions": d2.get("silent_corruptions"),
            "domain3_detected": d3.get("detected_by_clc_tcam"),
            "domain3_affected_any_wire": d3.get("affected_any_wire"),
            "domain3_silent_corruptions": d3.get("silent_corruptions"),
        }

    fasttri_norm = None
    if "fasttri_upgrade" in optional_loaded:
        ft_p, ft_d = optional_loaded["fasttri_upgrade"]
        fasttri_norm = {
            "receipt_path": _rel_path(ft_p, repo_root),
            "receipt_sha256": sha256_file(ft_p),
            "descriptor_sha256": ft_d.get("descriptor_sha256"),
            "summary": ft_d.get("summary"),
            "baseline_comparison": (ft_d.get("baseline_comparison") or {}).get("delta_vs_adv_superopt_v0313"),
            "hardware_offload_wins": ft_d.get("hardware_offload_wins"),
        }

    orig_run_url = f"https://github.com/{norm_repo}/actions/runs/{orig_run_id}"
    rev_run_url = f"https://github.com/{norm_repo}/actions/runs/{rev_run_id}" if rev_run_id else None

    return {
        "schema": MANIFEST_SCHEMA,
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "release": release_tag,
        "release_tag": release_tag,
        "release_tag_commit": release_tag_commit,
        "repo": norm_repo,
        "frozen_ref": frozen_ref,
        "frozen_silicon_commit": frozen_silicon_commit,
        "software_ref": software_ref_label,
        "software_revision": software_revision,
        "head_commit": software_revision,
        "original_gds_run_id": orig_run_id,
        "original_gds_run_url": orig_run_url,
        "ci_gds_run_id": orig_run_id,
        "ci_gds_run_url": orig_run_url,
        "reverification_gds_run_id": rev_run_id,
        "reverification_gds_run_url": rev_run_url,
        "signoff_audit": signoff_norm,
        "sdf_full_interconnect": sdf_norm,
        "equiv_routed_gl": equiv_norm,
        "cdc_routed_gl": cdc_norm,
        "blind_stateful_ablation": {
            "receipt_path": _rel_path(ablation_path, repo_root),
            "receipt_sha256": sha256_file(ablation_path),
            "overall_pass": True,
            **ablation_raw["ablation_summary"],
        },
        "concurrency_admission_curves_pass": True,
        "headline_suite_parity": {
            "receipt_path": _rel_path(parity_path, repo_root),
            "receipt_sha256": sha256_file(parity_path),
            "suites_passed": par_pass,
            "suites_total": par_tot,
            "all_pass": True,
            "sigrok_external_decoders_spoil": parity_sum.get("sigrok_external_decoders_spoil"),
            "invented_unseen_protocols_pos": parity_sum.get("invented_unseen_protocols_pos"),
            "hft_risk_bridge_checks": parity_sum.get("hft_risk_bridge_checks"),
            "eth10_onchip_responder_checks": parity_sum.get("eth10_onchip_responder_checks"),
            "creative_demos_passed": parity_sum.get("creative_demos_passed"),
        },
        "wholechip_hostile_fuzz": hostile_norm,
        "niche_edge_fuzz": niche_norm,
        "deep_hostile_fuzz": deep_hostile_norm,
        "bproto_rtl_diff_fuzzer": bproto_diff_norm,
        "lockstep_twins": lt_summary,
        "fasttri_upgrade": fasttri_norm,
        "solo_vs_4way_isolation": {
            "receipt_path": _rel_path(iso_path, repo_root),
            "receipt_sha256": sha256_file(iso_path),
            "seed_algorithm": iso_raw.get("seed_algorithm"),
            "solo_pass": solo_p,
            "solo_total": solo_t,
            "concurrent_lanes_pass": conc_lp,
            "concurrent_lanes_total": conc_lt,
            "concurrent_groups_pass": conc_gp,
            "concurrent_groups_total": conc_gt,
            "groups_with_overlap": iso_conc.get("groups_with_simultaneous_overlap"),
            "exact_solo_eq_concurrent_groups": iso_conc.get("solo_vs_concurrent_exact_equality_groups"),
            "exact_solo_eq_concurrent_lanes": iso_conc.get("solo_vs_concurrent_exact_equality_lanes"),
        },
        "formal_v02_summary": {
            "receipt_path": _rel_path(formal_v02_path, repo_root),
            "receipt_sha256": sha256_file(formal_v02_path),
            **fv02_sum,
        },
        "formal_isolation_summary": {
            "receipt_path": _rel_path(formal_iso_path, repo_root),
            "receipt_sha256": sha256_file(formal_iso_path),
            **fiso_sum,
        },
        "compiler_wheel_and_pwm_proof": (
            _summarize_optional_wheel_pwm(
                optional_loaded["compiler_wheel_and_pwm_proof"][1],
                optional_loaded["compiler_wheel_and_pwm_proof"][0],
                repo_root,
            )
            if "compiler_wheel_and_pwm_proof" in optional_loaded
            else None
        ),
        "waveform_classifier": (
            _summarize_optional_waveform_cls(
                optional_loaded["waveform_classifier"][1],
                optional_loaded["waveform_classifier"][0],
                repo_root,
            )
            if "waveform_classifier" in optional_loaded
            else None
        ),
        "blind_stranger_bench": (
            _summarize_optional_blind_stranger(
                optional_loaded["blind_stranger_bench"][1],
                optional_loaded["blind_stranger_bench"][0],
                repo_root,
            )
            if "blind_stranger_bench" in optional_loaded
            else None
        ),
        "host_disconnected_4port": (
            _summarize_optional_host_disc_4port(
                optional_loaded["host_disconnected_4port"][1],
                optional_loaded["host_disconnected_4port"][0],
                repo_root,
            )
            if "host_disconnected_4port" in optional_loaded
            else None
        ),
        "mutation_compiler": (
            _summarize_optional_mutation(
                optional_loaded["mutation_compiler"][1],
                optional_loaded["mutation_compiler"][0],
                repo_root,
            )
            if "mutation_compiler" in optional_loaded
            else None
        ),
        "fpga_peer_bench": (
            _summarize_optional_fpga(
                optional_loaded["fpga_peer_bench"][1],
                optional_loaded["fpga_peer_bench"][0],
                repo_root,
            )
            if "fpga_peer_bench" in optional_loaded
            else None
        ),
        "formal_nonvacuity": (
            _summarize_optional_formal_nonvacuity(
                optional_loaded["formal_nonvacuity"][1],
                optional_loaded["formal_nonvacuity"][0],
                repo_root,
            )
            if "formal_nonvacuity" in optional_loaded
            else None
        ),
        "receipt_sha256": receipt_digests,
    }


def render_markdown(m: Dict[str, Any]) -> str:
    """Render deterministic Markdown strictly from manifest values (no hardcoded PASS/totals)."""
    sa = m["signoff_audit"]
    ma = sa["metrics_audit"]
    sta_corners = ma["sta_corners"]
    ds = ma["design_summary"]
    kz = ma["key_zero_counts"]
    precheck = sa["precheck_audit"]
    gl = sa["gatelevel_test_audit"]
    deliv = sa["deliverable_digests"]
    frozen = sa["frozen_rtl_identity"]
    sdf = m["sdf_full_interconnect"]
    equiv = m["equiv_routed_gl"]
    cdc = m["cdc_routed_gl"]
    abl = m["blind_stateful_ablation"]
    par = m["headline_suite_parity"]
    hos = m["wholechip_hostile_fuzz"]
    nic = m["niche_edge_fuzz"]
    iso = m["solo_vs_4way_isolation"]

    def fmt(v: Any, nd: int = 3) -> str:
        if v is None:
            return "unavailable"
        if isinstance(v, float):
            return f"{v:.{nd}f}"
        return str(v)

    def verdict_word(flag: Any) -> str:
        if flag is True:
            return "PASS"
        if flag is False:
            return "FAIL"
        return "unavailable"

    sram_slow = int(sta_corners["slow"]["sram_pin_slew_vio"])
    sram_typ = int(sta_corners["typ"]["sram_pin_slew_vio"])
    sram_fast = int(sta_corners["fast"]["sram_pin_slew_vio"])
    total_sram_slew = sram_slow + sram_typ + sram_fast
    strict_pass = int(ma["strict_checks_passed"])
    strict_tot = int(ma["strict_checks_total"])

    orig_run_id = m["original_gds_run_id"]
    orig_run_url = m["original_gds_run_url"]
    rev_run_id = m.get("reverification_gds_run_id")
    rev_run_url = m.get("reverification_gds_run_url")
    release_tag = m["release_tag"]
    release_tag_commit = m.get("release_tag_commit")
    software_rev = m["software_revision"]

    lines = [
        f"# BRAAVOS {release_tag} — Authoritative Silicon Release Manifest",
        "",
        f"> **Single-Release Provenance:** Every physical timing figure, SRAM-pin slew audit, "
        f"full-interconnect SDF delay, routed equivalence receipt, and deliverable SHA-256 below "
        f"is bound programmatically to **one single passing Cloud CI GDS build** "
        f"([Run {orig_run_id}]({orig_run_url})) built from frozen silicon commit "
        f"`{m['frozen_silicon_commit']}`.",
        "",
        "## 1. Release Identity & Hard Sign-Off Verdict",
        "",
        "| Field | Value |",
        "|---|---|",
        f"| Release Tag | `{release_tag}` |",
        f"| Release Tag Commit | `{release_tag_commit}` |" if release_tag_commit else "| Release Tag Commit | `untagged` |",
        f"| Frozen Silicon Commit (`{m['frozen_ref']}`) | `{m['frozen_silicon_commit']}` |",
        f"| Software Source Revision (`{m['software_ref']}`) | `{software_rev}` |",
        f"| Original Cloud CI GDS Run | [{orig_run_id}]({orig_run_url}) |",
    ]
    if rev_run_id and rev_run_url:
        lines.append(f"| Reverification Cloud CI GDS Run | [{rev_run_id}]({rev_run_url}) |")
    else:
        lines.append("| Reverification Cloud CI GDS Run | `unavailable` |")

    lines += [
        f"| `signoff_audit.py --mode release` Verdict | **{sa['verdict']}** (`{strict_pass}/{strict_tot}` strict metric gates) |",
        f"| Frozen RTL + Config + Plugin Diff Empty | `{frozen['git_diff_src_and_v02_rtl_empty']}` |",
        f"| `v02/rtl/* == src/*` Byte-for-Byte Parity | `{frozen['v02_rtl_vs_src_parity_clean']}` |",
        f"| Tiny Tapeout Precheck | `{precheck['passed']}/{precheck['total']}` exact names, `{precheck['skipped']}` skips, `{precheck['klayout_drc_total_items']}` KLayout DRC items |",
        f"| Hosted Gate-Level PDK Sim (`GATES=yes`) | `{gl['passed']}/{gl['total']}` exact names, `{gl['skipped']}` skips |",
        f"| SRAM Macro Pin `.lib` Slew Violations (All 3 Corners) | **{total_sram_slew}** (`{sram_slow} / {sram_typ} / {sram_fast}` slow / typ / fast — HARD GATE) |",
        f"| Routing DRC / LVS / Antenna / Max-Cap / Max-Fanout | `{kz['route_drc_errors']} / {kz['lvs_errors']} / {kz['antenna_violations']} / {kz['max_cap_violations']} / {kz['max_fanout_violations']}` |",
        f"| Utilization / Stdcells / Sequential FFs / Typ Power | `{fmt(ds['utilization_total_pct'], 2)}%` / `{ds['stdcell_instances']:,}` / `{ds['sequential_cells']:,}` (`{kz['inferred_latches']}` latches) / `{fmt(ds['power_total_mw_typ'], 2)} mW` |",
        "",
        "## 2. Extracted 3-Corner STA & SRAM Slew Sign-Off (`60 MHz` / `16.667 ns`, Unmodified Official `base.sdc`)",
        "",
        "| Corner | Setup Worst Slack (ns) | Hold Worst Slack (ns) | Internal Corner Fmax (MHz) | SRAM `.lib` Slew Vios | Stdcell 0.75 ns Target Advisories |",
        "|---|---:|---:|---:|---:|---:|",
    ]

    for ckey, cname in (
        ("slow", "nom_slow_1p08V_125C"),
        ("typ", "nom_typ_1p20V_25C"),
        ("fast", "nom_fast_1p32V_m40C"),
    ):
        c = sta_corners[ckey]
        lines.append(
            f"| `{c.get('corner') or cname}` | `+{fmt(c['setup_ws_ns'])}` | `+{fmt(c['hold_ws_ns'])}` | "
            f"`{fmt(c['fmax_mhz'], 2)}` | **{c['sram_pin_slew_vio']}** | "
            f"`{c['stdcell_design_target_slew_advisories']}` |"
        )

    lines += [
        "",
        "*Note: Internal Fmax reflects on-die STA at `60 MHz` constraints and is **not** a board-level external pin speed rating; see [`docs/PHYSICAL_TIMING_AND_PMODS.md`](PHYSICAL_TIMING_AND_PMODS.md) for extracted/modeled/unmeasured pad, RP2350 SPI, and oscillator envelopes.*",
        "",
        "## 3. Post-Layout Silicon Verification Receipts (Bound to This Exact GDS Run)",
        "",
        "| Campaign | Verdict / Result | Receipt |",
        "|---|---|---|",
    ]

    # Mandatory post-layout & RTL verification rows (every number computed directly from receipts)
    tm = sdf["transparency_metrics"]
    nc = sdf["negative_control_overclock"]
    sdf_verdict = verdict_word((sdf.get("verdict") or {}).get("overall_pass"))
    lines.append(
        f"| **100% Full-Interconnect + True Per-Bit SRAM 3-Corner SDF** | "
        f"**{sdf_verdict}** — `{tm['retained_interconnects']:,}/{tm['total_extracted_interconnects']:,}` "
        f"(`{tm['retained_interconnect_pct']}%`) interconnects, `{tm['sdf_vpi_errors_total']}` SDF/VPI errors, "
        f"`{tm['sram_per_bit_arcs_annotated']}` per-bit `A_DOUT[0..15]` SDF arcs annotated, "
        f"{fmt(nc.get('freq_mhz'), 0)} MHz overclock negative control `{nc['pass_count']}` pass (`{nc['x_leak_cycles']}` X-leaks) | "
        f"[`{Path(sdf['receipt_path']).name}`](../{sdf['receipt_path']}) |"
    )

    es = equiv["summary"]
    lines.append(
        f"| **True Routed Netlist `RTL === GL` Formal Equivalence (`equiv_induct`)** | "
        f"**{es['verdict']}** (`mode={equiv['mode']}`, `{es['total_equiv_cells_proven']:,}` `$equiv` proven / "
        f"`{es['total_equiv_cells_unproven']}` unproven, routed `.nl.v` SHA-256 `{equiv['gl_netlist_sha256'][:16]}...`) | "
        f"[`{Path(equiv['receipt_path']).name}`](../{equiv['receipt_path']}) |"
    )

    cs = cdc["summary"]
    lines.append(
        f"| **Routed Post-Layout Structural 2-FF CDC Audit** | "
        f"**{cs['verdict']}** (`{cs['data_pins_pure_2ff_pass']}/{cs['data_pins_total']}` pure 2-FF synchronized data inputs, "
        f"`{cs['failures']}` failures, routed `.nl.v` SHA-256 `{cdc['netlist_sha256'][:16]}...`) | "
        f"[`{Path(cdc['receipt_path']).name}`](../{cdc['receipt_path']}) |"
    )

    hos_p, hos_t = int(hos["passed"]), int(hos["scenarios"])
    nic_p, nic_t = int(nic["passed"]), int(nic["scenarios"])
    comb_p, comb_t = hos_p + nic_p, hos_t + nic_t
    comb_v = "PASS" if (hos["failed"] == 0 and nic["failed"] == 0 and comb_p == comb_t) else "FAIL"
    par_v = verdict_word(par.get("all_pass"))

    lines += [
        f"| **AETHER-16 Blind Stateful Bidirectional Ablation (`0` Host SPI, 2 Concurrent Background Protocols)** | "
        f"**{verdict_word(abl.get('overall_pass'))}** — TCAM reflex `{fmt(abl.get('config_a_pin_to_action_ns'), 1)} ns` vs "
        f"`{fmt(abl.get('config_b_pin_to_action_worst_ns'), 1)} ns` worst without "
        f"(**{fmt(abl.get('tcam_reflex_worst_case_speedup_x'), 2)}× worst-case**); "
        f"HW CRC+DMA BE turnaround `{fmt(abl.get('config_a_be_turnaround_mean_us'), 2)} µs` vs "
        f"`{fmt(abl.get('config_c_be_turnaround_mean_us'), 2)} µs` (**{fmt(abl.get('hw_crc_dma_turnaround_speedup_x'), 2)}×**) | "
        f"[`{Path(abl['receipt_path']).name}`](../{abl['receipt_path']}) |",
        f"| **Whole-Chip Hostile + Niche-Edge RTL Fuzzing (`Cat1–Cat10`)** | "
        f"`{hos_p}/{hos_t}` hostile + `{nic_p}/{nic_t}` niche-edge = **`{comb_p}/{comb_t}` {comb_v}** | "
        f"[`{Path(hos['receipt_path']).name}`](../{hos['receipt_path']}), [`{Path(nic['receipt_path']).name}`](../{nic['receipt_path']}) |",
        f"| **Headline Protocol & Demo Parity (`{par['suites_passed']}/{par['suites_total']}` Suites on `v0.4.1` RTL)** | "
        f"`{par['suites_passed']}/{par['suites_total']}` **{par_v}** "
        f"(`{par.get('sigrok_external_decoders_spoil')}` `sigrok-cli --spoil`, "
        f"`{par.get('invented_unseen_protocols_pos')}` invented peers, "
        f"`{par.get('hft_risk_bridge_checks')}` HFT, "
        f"`{par.get('eth10_onchip_responder_checks')}` 10BASE-T, "
        f"`{par.get('creative_demos_passed')}` autonomous demos) | "
        f"[`{Path(par['receipt_path']).name}`](../{par['receipt_path']}) |",
        f"| **Deterministic Solo-vs-4-Way Concurrent Isolation (`{iso['concurrent_groups_total']}` Groups)** | "
        f"Seed `{iso['seed_algorithm']}`, solo `{iso['solo_pass']}/{iso['solo_total']}`, "
        f"concurrent `{iso['concurrent_groups_pass']}/{iso['concurrent_groups_total']}` groups (`{iso['concurrent_lanes_pass']}/{iso['concurrent_lanes_total']}` lanes), "
        f"exact solo==concurrent `{iso['exact_solo_eq_concurrent_groups']}/{iso['concurrent_groups_total']}` groups | "
        f"[`{Path(iso['receipt_path']).name}`](../{iso['receipt_path']}) |",
    ]

    # Optional receipts: compute every number/verdict from receipt, or explicitly render `unavailable`
    hd = m.get("host_disconnected_4port")
    if hd:
        lines.append(
            f"| **Host-Disconnected 4-Port Stateful + Overload/Recovery Trial** | "
            f"**{verdict_word(hd.get('overall_pass'))}** (`{hd.get('host_spi_clocks_during_run')}` Host SPI clks across "
            f"`{hd.get('autonomous_window_clks'):,}` clks, `{fmt(hd.get('porta_covered_by_all_4_pct'), 1)}%` 4-port overlap, "
            f"`{hd.get('solo_vs_concurrent_max_delta_clks')}`-clk max solo==concurrent delta across "
            f"`{hd.get('solo_vs_concurrent_total_edges'):,}` wire edges, stage2={verdict_word(hd.get('stage2_pass'))}) | "
            f"[`{Path(hd['receipt_path']).name}`](../{hd['receipt_path']}) |"
        )
    else:
        lines.append("| **Host-Disconnected 4-Port Stateful + Overload/Recovery Trial** | `unavailable` | `unavailable` |")

    wp = m.get("compiler_wheel_and_pwm_proof")
    if wp:
        cps = wp.get("cumulative_benchmark_summary") or {}
        tbs = wp.get("timing_boundary_summary") or {}
        tcases = tbs.get("cases") or []
        boundary_desc = (
            ", ".join(
                f"`{c.get('legal_deadline_clks')}`-clk ADMITTED vs `{c.get('too_tight_deadline_clks')}`-clk REJECTED"
                for c in tcases[:1]
            )
            if tcases
            else "unavailable"
        )
        lines.append(
            f"| **Cumulative Fractional PWM/PPM & IMEM-Steal Wheel Certificates** | "
            f"**{verdict_word(wp.get('overall_pass'))}** (`{cps.get('cumulative_certified_count')}/{cps.get('total_cases')}` "
            f"certified fractional schedules with `{fmt(cps.get('median_nominal_error_reduction_x'), 1)}×` median / "
            f"`{fmt(cps.get('max_nominal_error_reduction_x'), 1)}×` max drift reduction; {boundary_desc}) | "
            f"[`{Path(wp['receipt_path']).name}`](../{wp['receipt_path']}) |"
        )
    else:
        lines.append("| **Cumulative Fractional PWM/PPM & IMEM-Steal Wheel Certificates** | `unavailable` | `unavailable` |")

    wc = m.get("waveform_classifier")
    if wc:
        sw = wc.get("analytical_sweep_summary") or {}
        agg = (wc.get("live_rtl_summary") or {}).get("aggregate") or {}
        lines.append(
            f"| **Sparse-Sampling Waveform Classifier & Ambiguity Witness** | "
            f"**{verdict_word(wc.get('overall_pass'))}** (`{sw.get('solved_total')}/{sw.get('total_alphabets')}` solved masks + "
            f"`{sw.get('abstain_ambiguity_witness')}/{sw.get('total_alphabets')}` fail-closed witnesses; live RTL "
            f"`{agg.get('clean_decoded')}/{agg.get('clean_total')}` clean, "
            f"`{agg.get('shifted_1flip_corrected')}/{agg.get('shifted_1flip_total')}` shifted+1-bit-flipped corrected, "
            f"`{agg.get('ambiguous_invalid_erased')}/{agg.get('ambiguous_invalid_total')}` ambiguous erased, "
            f"`{agg.get('silent_wrong_replies')}` silent wrong replies) | "
            f"[`{Path(wc['receipt_path']).name}`](../{wc['receipt_path']}) |"
        )
    else:
        lines.append("| **Sparse-Sampling Waveform Classifier & Ambiguity Witness** | `unavailable` | `unavailable` |")

    bs = m.get("blind_stranger_bench")
    if bs:
        bs_sum = bs.get("summary") or {}
        tot_p = bs_sum.get("total_protocols")
        lines.append(
            f"| **Zero-Context External Programmer Blind Trial (`{tot_p}` Protocols)** | "
            f"**Attempt 1:** `{bs_sum.get('attempt1_rtl_pass')}/{tot_p}` "
            f"(`{bs_sum.get('attempt1_compiler_refusals')}` static compiler refusals) · "
            f"**Final:** **`{bs_sum.get('final_rtl_pass')}/{tot_p}` (`{fmt(bs_sum.get('final_rtl_pass_rate_pct'), 1)}%`)**, "
            f"`{bs_sum.get('final_rtc_admitted')}/{tot_p}` RTC admitted, "
            f"**`{bs_sum.get('final_silent_wrong_accepts')}` silent wrong accepts** | "
            f"[`{bs['receipt_path']}`](../{bs['receipt_path']}) |"
        )
    else:
        lines.append("| **Zero-Context External Programmer Blind Trial** | `unavailable` | `unavailable` |")

    mc = m.get("mutation_compiler")
    if mc:
        lines.append(
            f"| **Compiler Mutation Campaign (Real Sandbox + Live RTL Differential)** | "
            f"**`{mc.get('killed')}/{mc.get('total_mutants')}` KILLED (`{fmt(mc.get('mutation_score_pct'), 1)}%`)** "
            f"(`{mc.get('stage1_kills')}` stage-1 + `{mc.get('stage2_only_kills')}` stage-2 RTL differential kills, "
            f"`{mc.get('survived')}` survived) | "
            f"[`{Path(mc['receipt_path']).name}`](../{mc['receipt_path']}) |"
        )
    else:
        lines.append("| **Compiler Mutation Campaign (Real Sandbox + Live RTL Differential)** | `unavailable` | `unavailable` |")

    fp = m.get("fpga_peer_bench")
    if fp:
        lines.append(
            f"| **Turnkey Synthesizable FPGA Physical-Peer Bench (`--sim`)** | "
            f"**{verdict_word(fp.get('overall_pass'))}** (`ENVIRONMENT={fp.get('environment')}`, "
            f"`chip_id={fp.get('chip_id')}`, `CSR_HW_REV={fp.get('csr_hw_rev')}`, "
            f"SPI CRC neg-control rejected=`{fp.get('neg_ctrl_corrupted_crc_rejected')}`, "
            f"hung-I2C `{fp.get('recovery_scl_clocks_seen')}`-SCL recovery `status={fp.get('status_magic')}`, "
            f"`{fp.get('bus_contention_cycles')}` contention) | "
            f"[`{Path(fp['receipt_path']).name}`](../{fp['receipt_path']}) |"
        )
    else:
        lines.append("| **Turnkey Synthesizable FPGA Physical-Peer Bench (`--sim`)** | `unavailable` | `unavailable` |")

    dh = m.get("deep_hostile_fuzz")
    if dh:
        dh_cycles_m = float(dh.get("total_sim_cycles", 0)) / 1_000_000.0
        dh_p, dh_t = int(dh["passed"]), int(dh["scenarios"])
        tot_hostile_p = comb_p + dh_p
        tot_hostile_t = comb_t + dh_t
        dh_v = "PASS" if (dh.get("failed") == 0 and dh_p == dh_t) else "FAIL"
        lines.append(
            f"| **Deep Hostile SoC & Contract-Boundary Fuzzing (`Cat11–Cat16`)** | "
            f"**`{dh_p}/{dh_t}` {dh_v}** (`{dh_cycles_m:.2f}M` clks, `{dh.get('total_xz_violations')}` X/Z, "
            f"`{dh.get('total_od_violations')}` OD violations; combined hostile `{tot_hostile_p:,}/{tot_hostile_t:,}`) | "
            f"[`{Path(dh['receipt_path']).name}`](../{dh['receipt_path']}) |"
        )
    else:
        lines.append("| **Deep Hostile SoC & Contract-Boundary Fuzzing (`Cat11–Cat16`)** | `unavailable` | `unavailable` |")

    df = m.get("bproto_rtl_diff_fuzzer")
    if df:
        df_v = "PASS" if (df.get("failed") == 0 and df.get("passed") == df.get("total_cases")) else "FAIL"
        lines.append(
            f"| **Independent `.bproto`-to-RTL Differential Fuzzer** | "
            f"**`{df.get('passed')}/{df.get('total_cases')}` {df_v}** (`{df.get('total_rtl_simulations')}` live RTL sims incl. "
            f"`{df.get('superopt_cases')}` `--superopt`, "
            f"`{df.get('negative_controls_caught')}/{df.get('negative_controls_total')}` negative controls caught) | "
            f"[`{Path(df['receipt_path']).name}`](../{df['receipt_path']}) |"
        )
    else:
        lines.append("| **Independent `.bproto`-to-RTL Differential Fuzzer** | `unavailable` | `unavailable` |")

    lt = m.get("lockstep_twins")
    if lt:
        false_trips = int(lt.get("uart_clc_trips") or 0) + int(lt.get("spi_clc_trips") or 0)
        d1_det = lt.get("domain1_detected")
        d1_aff = lt.get("domain1_affected_any_wire")
        d1_pct = (100.0 * float(d1_det) / float(d1_aff)) if (isinstance(d1_det, int) and isinstance(d1_aff, int) and d1_aff > 0) else None
        lines.append(
            f"| **Software Lockstep Twins & {lt.get('total_flips')}-Bit-Flip Campaign** | "
            f"**`{false_trips}` false trips** (`{lt.get('uart_run_cycles'):,}` UART + `{lt.get('spi_run_cycles'):,}` SPI clks); "
            f"**`{d1_det}/{d1_aff}` ({fmt(d1_pct, 1)}%)** twin wire faults released Hi-Z in "
            f"`{lt.get('domain1_release_min_clks')}–{lt.get('domain1_release_max_clks')}` clks "
            f"(`{lt.get('domain1_silent_corruptions')}` silent vs `{lt.get('domain2_silent_corruptions')}/{lt.get('domain2_affected_any_wire')}` unpaired; "
            f"shared domain `{lt.get('domain3_detected')}/{lt.get('domain3_affected_any_wire')}` caught, "
            f"`{lt.get('domain3_silent_corruptions')}` common-mode blind spots) | "
            f"[`{Path(lt['receipt_path']).name}`](../{lt['receipt_path']}) |"
        )
    else:
        lines.append("| **Software Lockstep Twins & Bit-Flip Campaign** | `unavailable` | `unavailable` |")

    ft = m.get("fasttri_upgrade")
    if ft:
        fts = ft.get("summary") or {}
        ftd = ft.get("baseline_comparison") or {}
        ftw = ft.get("hardware_offload_wins") or {}
        lines.append(
            f"| **Fast 4-Way Parallel Solver (`fastTri` {fts.get('groups_total')}-Group / {fts.get('lanes_total')}-Lane)** | "
            f"**`{fts.get('lanes_passed_rtl')}/{fts.get('lanes_total')}` (`{fts.get('lane_pass_pct')}%`)** "
            f"(`+{ftd.get('lanes_passed_rtl_delta')}` lanes / `+{ftd.get('lanes_passed_rtl_rel_gain_pct')}%` vs baseline, "
            f"`{fts.get('admission_precision_pct')}%` admission precision, `{ftd.get('false_admissions_upgraded')}` false admits, "
            f"`{fts.get('groups_passed_4of4_rtl')}/{fts.get('groups_total')}` 4/4 groups; `{ftw.get('dpll_pi_60mhz')}` DPLL + "
            f"`{ftw.get('pin_clc_60mhz')}` Pin-CLC + `{ftw.get('wait60_phase_aligner')}` `WAIT_60` wins) | "
            f"[`{Path(ft['receipt_path']).name}`](../{ft['receipt_path']}) |"
        )
    else:
        lines.append("| **Fast 4-Way Parallel Solver (`fastTri`)** | `unavailable` | `unavailable` |")

    lines += [
        "",
        "## 4. Deliverable SHA-256 Manifest",
        "",
        "| Deliverable | SHA-256 |",
        "|---|---|",
    ]
    for name, digest_obj in sorted(deliv.items()):
        dhex = digest_obj.get("sha256", digest_obj) if isinstance(digest_obj, dict) else digest_obj
        lines.append(f"| `{name}` | `{dhex}` |")

    lines += [
        "",
        "## 5. Explicit Verification Scope, Assumptions & Hardware Limits",
        "",
        "- **Clock grid & pin I/O:** Single-edge `60 MHz` (`16.667 ns`) latch-free synchronous clock (`0` latches, `0` `negedge clk`, `0` DDR pins). Sub-cycle edge placement `< 16.67 ns` is not supported.",
        "- **Hardware resources:** 4 hardware threads (128 VLIW words/thread in dual `512×16` SRAM), 2 fractional PI-DPLLs (`[-4.0%, +4.25%]`), 4× 4-word TX/RX FIFOs (`push` rejected when full even with simultaneous `pop`, now flagged in sticky W1C `CSR_FIFO_DROP_STAT = 0x80F8`), 16-bit Byte Engine + 512×16 SRAM, 6-rule TCAM, 4× 4-LUT Pin-CLCs.",
        "- **Equivalence & SDF boundaries:** `equiv_induct` black-boxes the 4 IHP SRAM macros (verified separately by behavioral/per-bit-SDF/boundary tests). `test_gl_sdf_full_interconnect.py` annotates 100% of extracted interconnects and per-bit `A_DOUT[0..15]` IOPATHs while OpenSTA (`*-openroad-stapostpnr`) remains authoritative for setup/hold checks.",
        "- **Physical silicon status:** Tapeout submission targeting Tiny Tapeout `ttihp27a` (IHP SG13CMOS5L); no fabricated die has returned yet. Turnkey synthesizable FPGA physical-peer kit lives in [`v02/fpga/`](../v02/fpga/).",
        "",
    ]
    return "\n".join(lines)


def _write_temp_validated(parent: Path, prefix: str, content: str) -> Path:
    fd, tmp_name = tempfile.mkstemp(prefix=prefix, dir=str(parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(content)
            f.flush()
            os.fsync(f.fileno())
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise
    return tmp_path


def publish_manifest_files(
    out_json: Path,
    out_md: Path,
    json_text: str,
    md_text: str,
    *,
    replace_fn: Callable[[Any, Any], None] = os.replace,
) -> None:
    """Atomically publish JSON and Markdown manifest pair with rollback on partial failure (L14)."""
    # Validate serialized payloads before touching destination directories
    parsed = json.loads(json_text)
    if not isinstance(parsed, dict) or not md_text.strip():
        raise ValueError("Refusing to publish empty or invalid manifest payload")

    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_md.parent.mkdir(parents=True, exist_ok=True)

    tmp_json: Optional[Path] = None
    tmp_md: Optional[Path] = None
    backup_json: Optional[Path] = None
    json_replaced = False
    had_prev_json = out_json.exists()

    try:
        tmp_json = _write_temp_validated(out_json.parent, f".{out_json.name}.tmp_", json_text)
        tmp_md = _write_temp_validated(out_md.parent, f".{out_md.name}.tmp_", md_text)

        if had_prev_json:
            prev_bytes = out_json.read_bytes()
            fd_b, b_name = tempfile.mkstemp(prefix=f".{out_json.name}.bak_", dir=str(out_json.parent))
            backup_json = Path(b_name)
            with os.fdopen(fd_b, "wb") as bf:
                bf.write(prev_bytes)
                bf.flush()
                os.fsync(bf.fileno())

        replace_fn(tmp_json, out_json)
        tmp_json = None
        json_replaced = True

        replace_fn(tmp_md, out_md)
        tmp_md = None
    except Exception:
        if json_replaced:
            if backup_json is not None and backup_json.exists():
                os.replace(backup_json, out_json)
                backup_json = None
            elif not had_prev_json and out_json.exists():
                out_json.unlink(missing_ok=True)
        raise
    finally:
        for leftover in (tmp_json, tmp_md, backup_json):
            if leftover is not None and leftover.exists():
                leftover.unlink(missing_ok=True)


def _strip_volatile_fields(manifest: Dict[str, Any]) -> Dict[str, Any]:
    out = dict(manifest)
    out.pop("generated_utc", None)
    return out


def check_existing_manifests(
    expected_manifest: Dict[str, Any],
    out_json: Path,
    out_md: Path,
) -> List[str]:
    """Read-only verification of existing JSON and Markdown manifests against current receipts & git identity (H5)."""
    errors: List[str] = []
    if not out_json.exists():
        errors.append(f"Missing existing JSON manifest: {out_json}")
    if not out_md.exists():
        errors.append(f"Missing existing Markdown manifest: {out_md}")
    if errors:
        return errors

    try:
        actual_json = json.loads(out_json.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return [f"Unable to parse existing JSON manifest {out_json}: {exc}"]

    if _strip_volatile_fields(actual_json) != _strip_volatile_fields(expected_manifest):
        exp_clean = _strip_volatile_fields(expected_manifest)
        act_clean = _strip_volatile_fields(actual_json)
        diff_keys = sorted(
            k for k in set(exp_clean.keys()) | set(act_clean.keys())
            if exp_clean.get(k) != act_clean.get(k)
        )
        errors.append(
            f"JSON manifest {out_json} differs from current receipts/git identity on keys: {diff_keys}"
        )

    expected_md = render_markdown(expected_manifest)
    actual_md = out_md.read_text(encoding="utf-8")
    if actual_md != expected_md:
        errors.append(f"Markdown manifest {out_md} differs from rendered expected manifest")

    return errors


def _resolve_arg_path(raw: str, repo_root: Path) -> Path:
    p = Path(raw)
    return p if p.is_absolute() else (repo_root / p)


def _load_check_mode_overrides(
    out_json: Path,
    *,
    cli_software_ref: Optional[str],
    cli_reverification_run_id: Optional[str],
    repo_root: Path = REPO_ROOT,
) -> Tuple[str, Optional[str], Optional[str]]:
    """Resolve effective `(software_ref, recorded_software_ref_label, reverification_run_id)` for `--check` mode (H4).

    When `--software-ref` is omitted in `--check` mode, validates that `software_revision`
    in the existing manifest JSON is a real 40-char commit SHA that exists in Git and is an
    ancestor of `HEAD`, eliminating the commit-hash self-reference paradox after committing
    the manifest. When `--reverification-run-id` is omitted, preserves and validates
    `reverification_gds_run_id` from the existing JSON. Fails closed on any missing,
    malformed, unknown, or non-ancestor value.
    """
    if not out_json.exists() or not out_json.is_file():
        raise FileNotFoundError(f"Missing existing JSON manifest: {out_json}")
    try:
        actual_json = json.loads(out_json.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"Unable to parse existing JSON manifest {out_json}: {exc}") from exc
    if not isinstance(actual_json, dict):
        raise ValueError(f"Existing JSON manifest {out_json} must be a JSON object")

    if cli_software_ref is not None:
        effective_software_ref = cli_software_ref
        recorded_sw_ref_label: Optional[str] = None
    else:
        recorded_sw_sha = actual_json.get("software_revision")
        if not isinstance(recorded_sw_sha, str) or not _FULL_SHA_RE.match(recorded_sw_sha):
            raise ValueError(
                f"Existing manifest {out_json} has missing or malformed software_revision "
                f"(expected 40-char lowercase hex commit SHA): {recorded_sw_sha!r}"
            )
        if not git_is_ancestor(recorded_sw_sha, "HEAD", repo_root=repo_root):
            raise ValueError(
                f"Existing manifest {out_json} software_revision {recorded_sw_sha!r} "
                f"does not exist in Git or is not an ancestor of HEAD"
            )
        recorded_sw_ref_label = actual_json.get("software_ref")
        if (
            not isinstance(recorded_sw_ref_label, str)
            or not recorded_sw_ref_label.strip()
            or "unknown" in recorded_sw_ref_label.lower()
        ):
            raise ValueError(
                f"Existing manifest {out_json} has missing or invalid software_ref: {recorded_sw_ref_label!r}"
            )
        effective_software_ref = recorded_sw_sha

    if cli_reverification_run_id is not None:
        effective_rev_run_id: Optional[str] = cli_reverification_run_id
    else:
        recorded_rev_id = actual_json.get("reverification_gds_run_id")
        if recorded_rev_id is None:
            effective_rev_run_id = None
        else:
            if isinstance(recorded_rev_id, bool) or not isinstance(recorded_rev_id, str):
                raise ValueError(
                    f"Existing manifest {out_json} has non-string reverification_gds_run_id: {recorded_rev_id!r}"
                )
            effective_rev_run_id = _validate_run_id(
                recorded_rev_id, "existing manifest reverification_gds_run_id"
            )

    return effective_software_ref, recorded_sw_ref_label, effective_rev_run_id


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Generate or validate BRAAVOS v0.4.1 Release Manifest")
    ap.add_argument("--release-tag", default="v0.4.1")
    ap.add_argument("--frozen-ref", required=True)
    ap.add_argument(
        "--software-ref",
        default=None,
        help="Git ref for software source revision (default: HEAD when generating; validated recorded ancestor SHA in --check mode)",
    )
    ap.add_argument("--ci-run-id", required=True, help="Original Cloud CI GDS run ID")
    ap.add_argument("--reverification-run-id", default=None, help="Optional reverification Cloud CI GDS run ID")
    ap.add_argument("--repo-slug", default="Kaenyne/braavos-v0.2-lab")
    ap.add_argument("--signoff-json", default="v02/verif/results/v041_release_signoff_audit.json")
    ap.add_argument("--sdf-full-json", default="v02/verif/results/gl_sdf_full_interconnect_v041.json")
    ap.add_argument("--equiv-routed-json", default="v02/verif/formal/equiv_gl_routed_v041.json")
    ap.add_argument("--cdc-routed-json", default="v02/verif/results/cdc_audit_gl_v041.json")
    ap.add_argument("--out-json", default="docs/RELEASE_MANIFEST.json")
    ap.add_argument("--out-md", default="docs/RELEASE_MANIFEST.md")
    ap.add_argument(
        "--check",
        action="store_true",
        help="Read-only mode: validate existing --out-json and --out-md against current receipts & git identity without writing files.",
    )
    args = ap.parse_args(argv)

    out_json = _resolve_arg_path(args.out_json, REPO_ROOT)
    out_md = _resolve_arg_path(args.out_md, REPO_ROOT)

    try:
        if args.check:
            (
                effective_software_ref,
                recorded_software_ref_label,
                effective_reverification_run_id,
            ) = _load_check_mode_overrides(
                out_json,
                cli_software_ref=args.software_ref,
                cli_reverification_run_id=args.reverification_run_id,
                repo_root=REPO_ROOT,
            )
        else:
            effective_software_ref = args.software_ref if args.software_ref is not None else "HEAD"
            recorded_software_ref_label = None
            effective_reverification_run_id = args.reverification_run_id

        manifest = build_manifest(
            release_tag=args.release_tag,
            frozen_ref=args.frozen_ref,
            software_ref=effective_software_ref,
            recorded_software_ref_label=recorded_software_ref_label,
            ci_run_id=args.ci_run_id,
            reverification_run_id=effective_reverification_run_id,
            repo_slug=args.repo_slug,
            signoff_path=_resolve_arg_path(args.signoff_json, REPO_ROOT),
            sdf_full_path=_resolve_arg_path(args.sdf_full_json, REPO_ROOT),
            equiv_routed_path=_resolve_arg_path(args.equiv_routed_json, REPO_ROOT),
            cdc_routed_path=_resolve_arg_path(args.cdc_routed_json, REPO_ROOT),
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
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        print(f"[generate_release_manifest] ERROR: {exc}", file=sys.stderr)
        return 1

    if args.check:
        errs = check_existing_manifests(manifest, out_json, out_md)
        if errs:
            for e in errs:
                print(f"[generate_release_manifest --check] FAIL: {e}", file=sys.stderr)
            return 1
        print(f"[generate_release_manifest --check] PASS: {out_json} and {out_md} match current receipts and git identity")
        return 0

    json_text = json.dumps(manifest, indent=2) + "\n"
    md_text = render_markdown(manifest)
    try:
        publish_manifest_files(out_json, out_md, json_text, md_text)
    except Exception as exc:
        print(f"[generate_release_manifest] PUBLISH ERROR: {exc}", file=sys.stderr)
        return 1

    print(f"Wrote {out_json} and {out_md}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
