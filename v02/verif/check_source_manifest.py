#!/usr/bin/env python3
"""
Canonical BRAAVOS v0.4.1 Source Manifest & Parity Verifier.

Enforces single-source-of-truth consistency across:
  1. `v02/spec/source_manifest.json`
  2. `info.yaml` (`source_files`, `top_module`, `tiles`, `clock_hz`)
  3. `test/Makefile` (`PROJECT_SOURCES`)
  4. Byte-for-byte SHA-256 parity for every mirrored `v02/rtl/* <-> src/*` and
     `src/config.json <-> v02/physical/config_4sram.json` pair
  5. Complete accounting of every `.v`/`.vh` file in `src/` (zero unlisted files)
  6. Presence of all LibreLane plugin & helper files
  7. Byte-for-byte SHA-256 parity for staged testing software copies
     (`v02/spec/isa_spec.py <-> test/isa_spec.py`,
      `v02/sw/v02_asm.py <-> test/v02_asm.py`,
      `v02/sw/v02_defs.py <-> test/v02_defs.py`)
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MANIFEST_PATH = REPO_ROOT / "v02/spec/source_manifest.json"

STAGED_TEST_SW_PAIRS: tuple[tuple[str, str], ...] = (
    ("v02/spec/isa_spec.py", "test/isa_spec.py"),
    ("v02/sw/v02_asm.py", "test/v02_asm.py"),
    ("v02/sw/v02_defs.py", "test/v02_defs.py"),
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_info_yaml_sources(path: Path) -> tuple[str, list[str]]:
    text = path.read_text(encoding="utf-8")
    m_top = re.search(r'^\s*top_module:\s*"([^"]+)"', text, re.M)
    top_module = m_top.group(1) if m_top else ""
    sources: list[str] = []
    in_src = False
    for line in text.splitlines():
        if re.match(r"^\s*source_files:\s*$", line):
            in_src = True
            continue
        if in_src:
            m = re.match(r'^\s*-\s*"([^"]+)"\s*$', line)
            if m:
                sources.append(m.group(1))
            elif line.strip() and not line.strip().startswith("#"):
                break
    return top_module, sources


def parse_makefile_sources(path: Path) -> list[str]:
    text = path.read_text(encoding="utf-8")
    m = re.search(r"PROJECT_SOURCES\s*=\s*(.*?)(?:\n\n|\n#)", text, re.S)
    if not m:
        return []
    raw = m.group(1).replace("\\", " ")
    return [tok.strip() for tok in raw.split() if tok.strip().endswith(".v")]


def check_manifest(repo_root: Path = REPO_ROOT) -> dict:
    manifest = json.loads((repo_root / "v02/spec/source_manifest.json").read_text(encoding="utf-8"))
    errors: list[str] = []

    expected_v = manifest["tapeout_verilog_sources"]
    expected_vh = manifest["tapeout_headers"]
    excluded_v = set(manifest["excluded_legacy_v01_in_src"])

    # 1. info.yaml parity
    top_mod, info_sources = parse_info_yaml_sources(repo_root / "info.yaml")
    if top_mod != manifest["top_module"]:
        errors.append(f"info.yaml top_module={top_mod!r} != manifest {manifest['top_module']!r}")
    if info_sources != expected_v:
        errors.append(f"info.yaml source_files mismatch: {info_sources} != {expected_v}")

    # 2. test/Makefile parity
    mk_sources = parse_makefile_sources(repo_root / "test/Makefile")
    if mk_sources != expected_v:
        errors.append(f"test/Makefile PROJECT_SOURCES mismatch: {mk_sources} != {expected_v}")

    # 3. Mirrored file SHA-256 parity
    pair_hashes = {}
    for left, right in manifest["mirrored_rtl_pairs"]:
        lp = repo_root / left
        rp = repo_root / right
        if not lp.exists():
            errors.append(f"Missing mirrored source: {left}")
            continue
        if not rp.exists():
            errors.append(f"Missing mirrored copy: {right}")
            continue
        lh, rh = sha256_file(lp), sha256_file(rp)
        pair_hashes[f"{left} == {right}"] = lh
        if lh != rh:
            errors.append(f"Parity mismatch: {left} ({lh[:12]}) != {right} ({rh[:12]})")

    # 4. Complete src/ Verilog/header accounting
    src_actual = sorted(
        p.name for p in (repo_root / "src").iterdir()
        if p.is_file() and p.suffix in (".v", ".vh")
    )
    src_accounted = sorted(set(expected_v) | set(expected_vh) | excluded_v)
    if src_actual != src_accounted:
        extra = sorted(set(src_actual) - set(src_accounted))
        missing = sorted(set(src_accounted) - set(src_actual))
        errors.append(f"src/ accounting mismatch: extra={extra}, missing={missing}")

    # 5. LibreLane plugins & helpers present
    plugin_hashes = {}
    for rel in manifest["librelane_plugins_and_helpers"]:
        p = repo_root / rel
        if not p.exists():
            errors.append(f"Missing LibreLane plugin/helper: {rel}")
        else:
            plugin_hashes[rel] = sha256_file(p)

    # 6. Check generated header consistency (gen_artifacts.py -> braavos_v02_defs.vh & v02_defs.py)
    sys.path.insert(0, str(repo_root / "v02/spec"))
    try:
        import gen_artifacts  # type: ignore

        gen_vh = gen_artifacts.gen_verilog_header()
        gen_py = gen_artifacts.gen_python_defs()
        actual_vh = (repo_root / "v02/rtl/braavos_v02_defs.vh").read_text(encoding="utf-8")
        actual_py = (repo_root / "v02/sw/v02_defs.py").read_text(encoding="utf-8")
        if gen_vh != actual_vh:
            errors.append("v02/rtl/braavos_v02_defs.vh drifted from v02/spec/gen_artifacts.py")
        if gen_py != actual_py:
            errors.append("v02/sw/v02_defs.py drifted from v02/spec/gen_artifacts.py")
    except Exception as exc:
        errors.append(f"gen_artifacts header check failed: {exc}")

    # 7. Staged testing software SHA-256 parity (B10)
    staged_test_pairs = manifest.get("staged_test_sw_pairs", STAGED_TEST_SW_PAIRS)
    staged_test_hashes = {}
    for left, right in staged_test_pairs:
        lp = repo_root / left
        rp = repo_root / right
        if not lp.exists():
            errors.append(f"Missing staged-test canonical source: {left}")
            continue
        if not rp.exists():
            errors.append(f"Missing staged-test helper copy: {right}")
            continue
        lh, rh = sha256_file(lp), sha256_file(rp)
        staged_test_hashes[f"{left} == {right}"] = lh
        if lh != rh:
            errors.append(
                f"Staged test helper parity mismatch: {left} ({lh[:12]}) != {right} ({rh[:12]})"
            )

    return {
        "verdict": "PASS" if not errors else "FAIL",
        "release": manifest["release"],
        "tapeout_verilog_count": len(expected_v),
        "mirrored_pair_count": len(manifest["mirrored_rtl_pairs"]),
        "staged_test_sw_pair_count": len(staged_test_pairs),
        "excluded_legacy_v01_in_src": sorted(excluded_v),
        "errors": errors,
        "plugin_sha256": plugin_hashes,
        "staged_test_sw_sha256": staged_test_hashes,
    }


def main() -> int:
    res = check_manifest()
    print(json.dumps(res, indent=2))
    return 0 if res["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
