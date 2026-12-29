#!/usr/bin/env python3
"""Automated Repository Hygiene & Frozen-RTL Parity Guard.

Fast pytest-compatible guard verifying:
  1. Zero hardcoded machine home-directory paths in tracked source, RTL,
     compiler, scripts, docs, README, and active verification results.
  2. Every local Markdown link in README.md resolves to an existing repo path.
  3. Byte-for-byte parity between v02/rtl/ and src/ across all matching
     Verilog modules and headers, plus info.yaml source-file existence.

Usage:
  pytest -v v02/verif/test_repo_hygiene_guard.py
  python3 v02/verif/test_repo_hygiene_guard.py
"""

from __future__ import annotations

import hashlib
from pathlib import Path
import re
import subprocess
import sys
from typing import Dict, List, Set, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
THIS_FILE = Path(__file__).resolve()

# Construct path-leak regex dynamically so this guard never triggers on itself.
_SEP = chr(47)
_FORBIDDEN_HOME_PAT = re.compile(
    r"(?:(?<![A-Za-z0-9_])"
    + re.escape(_SEP + "home" + _SEP)
    + r"|(?<![A-Za-z0-9_])"
    + re.escape(_SEP + "Users" + _SEP)
    + r")"
)

# Extensions classified as authored code, RTL, config, or documentation.
_CODE_AND_DOC_EXTS: Set[str] = {
    ".py",
    ".v",
    ".vh",
    ".sv",
    ".sh",
    ".md",
    ".bproto",
    ".yaml",
    ".yml",
    ".toml",
    ".txt",
    ".c",
    ".cpp",
    ".h",
    ".hpp",
    ".sby",
    ".tcl",
    ".mk",
    ".cfg",
    ".ini",
}

# Raw third-party EDA/CI tool logs archived under v02/physical/results/ naturally
# record their runner workspace paths (e.g. LibreLane / KLayout / CI XML).
_ARCHIVED_EDA_LOG_EXTS: Set[str] = {".log", ".rpt", ".xml"}

# Fixed ratchet: zero JSON files may contain hardcoded machine paths.
_LEGACY_KNOWN_TRACEBACK_JSONS: Set[str] = set()


def _git_ls_files(*paths: str) -> List[Path]:
    out = subprocess.check_output(
        ["git", "ls-files", *paths],
        cwd=str(REPO_ROOT),
        text=True,
    )
    return [REPO_ROOT / line for line in out.splitlines() if line.strip()]


def _git_untracked_files(*paths: str) -> List[Path]:
    out = subprocess.check_output(
        ["git", "ls-files", "--others", "--exclude-standard", *paths],
        cwd=str(REPO_ROOT),
        text=True,
    )
    return [REPO_ROOT / line for line in out.splitlines() if line.strip()]


def _scan_file_for_home_paths(path: Path) -> List[Tuple[int, str]]:
    if path.resolve() == THIS_FILE or not path.is_file():
        return []
    try:
        text = path.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return []
    hits: List[Tuple[int, str]] = []
    for lineno, line in enumerate(text.splitlines(), start=1):
        if _FORBIDDEN_HOME_PAT.search(line):
            hits.append((lineno, line.strip()[:120]))
    return hits


def _is_archived_physical_tool_log(rel_posix: str, path: Path) -> bool:
    return (
        rel_posix.startswith("v02/physical/results/")
        and path.suffix.lower() in _ARCHIVED_EDA_LOG_EXTS
    )


def _strip_fenced_code_blocks(md_text: str) -> str:
    out_lines: List[str] = []
    in_fence = False
    for line in md_text.splitlines():
        stripped = line.lstrip()
        if stripped.startswith("```") or stripped.startswith("~~~"):
            in_fence = not in_fence
            continue
        if not in_fence:
            out_lines.append(line)
    return "\n".join(out_lines)


def _extract_markdown_links(md_text: str) -> List[str]:
    clean = _strip_fenced_code_blocks(md_text)
    inline_links = re.findall(r"!?\[[^\]]*\]\(([^)]+)\)", clean)
    ref_links = re.findall(r"^\s*\[[^\]]+\]:\s*(\S+)", clean, flags=re.MULTILINE)
    links: List[str] = []
    for raw in inline_links + ref_links:
        target = raw.strip()
        if target.startswith("<") and target.endswith(">"):
            target = target[1:-1].strip()
        else:
            # Strip optional Markdown link title: (path "title")
            target = target.split()[0] if target else ""
        if target:
            links.append(target)
    return links


def test_no_hardcoded_home_paths_in_tracked_code_and_docs() -> None:
    """Zero hardcoded machine home paths in tracked v02/, docs/, README.md code & docs."""
    candidates = _git_ls_files("v02", "docs", "README.md")
    candidates.extend(_git_untracked_files("v02", "docs"))

    seen: Set[Path] = set()
    violations: List[str] = []
    scanned = 0

    for path in sorted(candidates):
        rpath = path.resolve()
        if rpath in seen or rpath == THIS_FILE or not path.is_file():
            continue
        seen.add(rpath)

        rel = path.relative_to(REPO_ROOT).as_posix()
        is_code_or_doc = (
            path.suffix.lower() in _CODE_AND_DOC_EXTS
            or path.name in {"Makefile", "README.md"}
        )
        if not is_code_or_doc:
            continue

        scanned += 1
        hits = _scan_file_for_home_paths(path)
        for lineno, snippet in hits:
            violations.append(f"{rel}:{lineno}: {snippet}")

    assert scanned > 0, "Expected to scan tracked source/doc files"
    assert not violations, (
        f"Found {len(violations)} hardcoded machine path(s) in code/docs:\n"
        + "\n".join(violations[:20])
    )


def test_no_hardcoded_home_paths_in_active_verif_results_and_ratchet() -> None:
    """Zero hardcoded home paths in active v02/verif/results/ or any non-legacy tracked file."""
    results_dir = REPO_ROOT / "v02" / "verif" / "results"
    assert results_dir.is_dir(), "Missing v02/verif/results directory"

    result_violations: List[str] = []
    result_count = 0
    for path in sorted(results_dir.rglob("*")):
        if not path.is_file():
            continue
        result_count += 1
        rel = path.relative_to(REPO_ROOT).as_posix()
        for lineno, snippet in _scan_file_for_home_paths(path):
            result_violations.append(f"{rel}:{lineno}: {snippet}")

    assert result_count > 0, "Expected active result artifacts in v02/verif/results/"
    assert not result_violations, (
        f"Found {len(result_violations)} machine path leak(s) in v02/verif/results/:\n"
        + "\n".join(result_violations[:20])
    )

    # Full tracked sweep ratchet across v02/, docs/, README.md
    tracked = _git_ls_files("v02", "docs", "README.md")
    unexpected: List[str] = []
    for path in sorted(tracked):
        if path.resolve() == THIS_FILE or not path.is_file():
            continue
        rel = path.relative_to(REPO_ROOT).as_posix()
        if _is_archived_physical_tool_log(rel, path):
            continue
        if rel in _LEGACY_KNOWN_TRACEBACK_JSONS:
            continue
        hits = _scan_file_for_home_paths(path)
        if hits:
            unexpected.append(f"{rel} ({len(hits)} hit(s), first line {hits[0][0]})")

    assert not unexpected, (
        "Unexpected hardcoded machine home path(s) in tracked files:\n"
        + "\n".join(unexpected[:20])
    )


def test_readme_markdown_links_resolve() -> None:
    """Every local Markdown link in README.md resolves to an existing file or directory."""
    readme = REPO_ROOT / "README.md"
    assert readme.is_file(), "README.md missing"

    links = _extract_markdown_links(readme.read_text(encoding="utf-8"))
    local_checked = 0
    broken: List[str] = []

    for link in links:
        if link.startswith(("http://", "https://", "mailto:", "ftp://", "#")):
            continue
        target_str = link.split("#", 1)[0].split("?", 1)[0].strip()
        if not target_str:
            continue
        local_checked += 1
        target_path = (REPO_ROOT / target_str).resolve()
        try:
            target_path.relative_to(REPO_ROOT.resolve())
        except ValueError:
            broken.append(f"{link} (escapes repository root)")
            continue
        if not target_path.exists():
            broken.append(link)

    assert local_checked > 0, "Expected local Markdown links in README.md"
    assert not broken, (
        f"Broken local Markdown link(s) in README.md ({len(broken)}/{local_checked}):\n"
        + "\n".join(f"  - {b}" for b in broken)
    )


def test_src_and_v02_rtl_byte_for_byte_parity() -> None:
    """src/ and v02/rtl/ have 0 byte diffs across every matching Verilog module and header."""
    v02_rtl_dir = REPO_ROOT / "v02" / "rtl"
    src_dir = REPO_ROOT / "src"
    assert v02_rtl_dir.is_dir(), "Missing v02/rtl directory"
    assert src_dir.is_dir(), "Missing src directory"

    v02_files = sorted(
        p for p in v02_rtl_dir.iterdir()
        if p.is_file() and p.suffix in {".v", ".vh", ".sv"}
    )
    assert len(v02_files) >= 10, f"Expected >=10 RTL files in v02/rtl/, got {len(v02_files)}"

    missing: List[str] = []
    mismatched: List[str] = []
    digests: Dict[str, str] = {}

    for rtl_file in v02_files:
        src_file = src_dir / rtl_file.name
        if not src_file.is_file():
            missing.append(rtl_file.name)
            continue
        b_v02 = rtl_file.read_bytes()
        b_src = src_file.read_bytes()
        h_v02 = hashlib.sha256(b_v02).hexdigest()
        h_src = hashlib.sha256(b_src).hexdigest()
        if b_v02 != b_src:
            mismatched.append(
                f"{rtl_file.name}: v02/rtl ({len(b_v02)}B, {h_v02[:12]}) != "
                f"src ({len(b_src)}B, {h_src[:12]})"
            )
        else:
            digests[rtl_file.name] = h_v02

    assert not missing, f"v02/rtl files missing in src/: {missing}"
    assert not mismatched, "Byte-for-byte RTL parity mismatch:\n" + "\n".join(mismatched)
    assert len(digests) == len(v02_files)

    # Also verify every source_file listed in info.yaml exists in src/
    info_yaml = REPO_ROOT / "info.yaml"
    assert info_yaml.is_file(), "Missing info.yaml"
    in_sources = False
    listed_sources: List[str] = []
    for line in info_yaml.read_text(encoding="utf-8").splitlines():
        if re.match(r"^\s*source_files\s*:", line):
            in_sources = True
            continue
        if in_sources:
            m = re.match(r'^\s*-\s*"?([^"#\s]+)"?', line)
            if m:
                listed_sources.append(m.group(1))
            elif line.strip() and not line.lstrip().startswith("#"):
                in_sources = False

    assert listed_sources, "Failed to parse source_files from info.yaml"
    missing_info_srcs = [f for f in listed_sources if not (src_dir / f).is_file()]
    assert not missing_info_srcs, f"info.yaml source_files missing in src/: {missing_info_srcs}"


def main() -> int:
    tests = [
        test_no_hardcoded_home_paths_in_tracked_code_and_docs,
        test_no_hardcoded_home_paths_in_active_verif_results_and_ratchet,
        test_readme_markdown_links_resolve,
        test_src_and_v02_rtl_byte_for_byte_parity,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"ALL {len(tests)}/{len(tests)} REPO HYGIENE & FROZEN-RTL GUARDS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
