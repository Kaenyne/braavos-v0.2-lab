"""Tests for canonical BRAAVOS v0.4.1 source manifest parity."""

from __future__ import annotations

import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from pathlib import Path
import shutil

import pytest

from v02.verif.check_source_manifest import STAGED_TEST_SW_PAIRS, check_manifest, sha256_file


def test_canonical_source_manifest_passes():
    res = check_manifest()
    assert res["verdict"] == "PASS", f"Manifest errors: {res['errors']}"
    assert res["tapeout_verilog_count"] == 14
    assert res["mirrored_pair_count"] == 11
    assert res["staged_test_sw_pair_count"] == 3
    for left, right in STAGED_TEST_SW_PAIRS:
        key = f"{left} == {right}"
        assert key in res["staged_test_sw_sha256"]
        assert sha256_file(Path(REPO_ROOT) / left) == sha256_file(Path(REPO_ROOT) / right)


@pytest.mark.parametrize(
    "drifted_rel",
    ["test/isa_spec.py", "test/v02_asm.py", "test/v02_defs.py"],
)
def test_staged_test_helper_drift_fails_manifest(tmp_path: Path, drifted_rel: str):
    """Any byte drift in staged test helpers must be caught by check_manifest (B10)."""
    repo = Path(REPO_ROOT)
    # Build a lightweight shadow repo using symlinks except for the drifted copy.
    for entry in (
        "info.yaml",
        "src",
        "v02",
        "librelane_plugin_sram_pdn.py",
        "odb_stripes.py",
        "odb_buffer_sram_inputs.py",
        "repair_sram_slew_postgrt.tcl",
        "irdrop_lef.py",
        "irdrop_db.tcl",
    ):
        (tmp_path / entry).symlink_to(repo / entry)

    test_dir = tmp_path / "test"
    test_dir.mkdir()
    for fname in ("Makefile", "isa_spec.py", "v02_asm.py", "v02_defs.py"):
        shutil.copy2(repo / "test" / fname, test_dir / fname)

    target = tmp_path / drifted_rel
    target.write_text(target.read_text(encoding="utf-8") + "\n# drift\n", encoding="utf-8")

    res = check_manifest(tmp_path)
    assert res["verdict"] == "FAIL"
    assert any(drifted_rel in err for err in res["errors"]), res["errors"]

