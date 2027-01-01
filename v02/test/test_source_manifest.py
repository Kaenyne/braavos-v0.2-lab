"""Tests for canonical BRAAVOS v0.4.1 source manifest parity."""

from __future__ import annotations

import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from v02.verif.check_source_manifest import check_manifest


def test_canonical_source_manifest_passes():
    res = check_manifest()
    assert res["verdict"] == "PASS", f"Manifest errors: {res['errors']}"
    assert res["tapeout_verilog_count"] == 14
    assert res["mirrored_pair_count"] == 11
