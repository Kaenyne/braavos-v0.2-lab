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
import json
from pathlib import Path
import re
import subprocess
import sys
from typing import Dict, List, Set, Tuple
from urllib.parse import unquote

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

# Authoritative v0.4.1 frozen silicon identity constants (H4 / CI9).
FROZEN_SILICON_TAG = "v0.4.1-silicon"
FROZEN_SILICON_SHA_FULL = "734b7c45bb6913c10018d6523ed5374cde5020d2"
FROZEN_SILICON_SHA_SHORT = "734b7c4"
STALE_SILICON_SHA_SHORT = "8c676e8"
ORIGINAL_GDS_RUN_ID = "53101752250"

# Removed or superseded filenames that active documentation must never reference (CI9).
_FORBIDDEN_STALE_DOC_REFS: Tuple[str, ...] = (
    "die_gds_v03_annotated.png",
    "build_brief_pdf.py",
    "librelane_plugin_sram_pdn_v02.py",
    "odb_stripes_v02.py",
    "irdrop_lef_v02.py",
)


def _active_markdown_files() -> List[Path]:
    """Return all active documentation Markdown files governed by CI9."""
    candidates: List[Path] = []
    for fixed in (REPO_ROOT / "README.md", REPO_ROOT / "v02" / "compiler" / "README.md"):
        if fixed.is_file():
            candidates.append(fixed)
    docs_dir = REPO_ROOT / "docs"
    if docs_dir.is_dir():
        candidates.extend(sorted(p for p in docs_dir.glob("*.md") if p.is_file()))
    v02_docs_dir = REPO_ROOT / "v02" / "docs"
    if v02_docs_dir.is_dir():
        candidates.extend(sorted(p for p in v02_docs_dir.glob("*.md") if p.is_file()))
    # Deduplicate while preserving deterministic order
    seen: Set[Path] = set()
    out: List[Path] = []
    for p in candidates:
        rp = p.resolve()
        if rp not in seen:
            seen.add(rp)
            out.append(p)
    return out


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


def _github_heading_slug(heading_text: str) -> str:
    """Compute GitHub-compatible Markdown anchor slug for a heading string."""
    h = heading_text.strip()
    # Unwrap Markdown links/images and inline code spans
    h = re.sub(r"!?\[([^\]]*)\]\([^)]+\)", r"\1", h)
    h = re.sub(r"`([^`]*)`", r"\1", h)
    # Strip basic HTML tags and emphasis markers
    h = re.sub(r"<[^>]+>", "", h)
    h = h.replace("**", "").replace("__", "")
    h = h.lower()
    # GitHub slugger keeps Unicode letters/digits/underscore, spaces, and hyphens
    slug = re.sub(r"[^\w\s-]", "", h, flags=re.UNICODE)
    slug = slug.replace(" ", "-")
    return slug


def _extract_markdown_anchors(md_text: str) -> Set[str]:
    """Extract all valid GitHub heading anchors (including duplicate -1/-2 suffixes)."""
    clean = _strip_fenced_code_blocks(md_text)
    seen_counts: Dict[str, int] = {}
    anchors: Set[str] = set()
    for line in clean.splitlines():
        m = re.match(r"^\s{0,3}#{1,6}\s+(.*?)\s*#*\s*$", line)
        if not m:
            continue
        base = _github_heading_slug(m.group(1))
        if not base:
            continue
        cnt = seen_counts.get(base, 0)
        seen_counts[base] = cnt + 1
        anchors.add(base if cnt == 0 else f"{base}-{cnt}")
    # Also support explicit HTML <a id="..."> / <a name="..."> anchors if present
    for explicit in re.findall(r'<a\s+[^>]*(?:id|name)=["\']([^"\']+)["\']', clean, flags=re.IGNORECASE):
        anchors.add(explicit.strip().lower())
    return anchors


def _check_markdown_file_links_and_anchors(
    md_file: Path,
    anchor_cache: Dict[Path, Set[str]],
    root_override: Path | None = None,
) -> Tuple[int, List[str]]:
    """Validate every relative file link and local #anchor in `md_file`."""
    links = _extract_markdown_links(md_file.read_text(encoding="utf-8"))
    local_checked = 0
    broken: List[str] = []
    repo_resolved = (root_override or REPO_ROOT).resolve()

    for link in links:
        if link.startswith(("http://", "https://", "mailto:", "ftp://")):
            continue

        path_part, has_hash, frag_raw = link.partition("#")
        path_part = unquote(path_part.split("?", 1)[0].strip())
        frag = unquote(frag_raw.strip()).lower() if has_hash else ""

        if not path_part and not frag:
            continue

        local_checked += 1

        if not path_part:
            target_path = md_file.resolve()
        else:
            target_path = (md_file.parent / path_part).resolve()
            try:
                target_path.relative_to(repo_resolved)
            except ValueError:
                broken.append(f"{link} (escapes repository root)")
                continue
            if not target_path.exists():
                broken.append(f"{link} (missing target)")
                continue

        if frag and target_path.is_file() and target_path.suffix.lower() == ".md":
            if target_path not in anchor_cache:
                anchor_cache[target_path] = _extract_markdown_anchors(
                    target_path.read_text(encoding="utf-8")
                )
            if frag not in anchor_cache[target_path]:
                broken.append(f"{link} (missing heading anchor '#{frag}')")

    return local_checked, broken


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
    """Every local Markdown link and #anchor in README.md resolves cleanly."""
    readme = REPO_ROOT / "README.md"
    assert readme.is_file(), "README.md missing"

    anchor_cache: Dict[Path, Set[str]] = {}
    local_checked, broken = _check_markdown_file_links_and_anchors(readme, anchor_cache)

    assert local_checked > 0, "Expected local Markdown links in README.md"
    assert not broken, (
        f"Broken local Markdown link(s)/anchor(s) in README.md ({len(broken)}/{local_checked}):\n"
        + "\n".join(f"  - {b}" for b in broken)
    )


def test_all_active_markdown_links_and_anchors_resolve() -> None:
    """CI9: Every relative link and local #anchor across all active Markdown docs resolves."""
    md_files = _active_markdown_files()
    assert len(md_files) >= 10, f"Expected >=10 active Markdown docs, found {len(md_files)}"

    anchor_cache: Dict[Path, Set[str]] = {}
    total_checked = 0
    all_broken: List[str] = []

    for md_file in md_files:
        rel = md_file.relative_to(REPO_ROOT).as_posix()
        checked, broken = _check_markdown_file_links_and_anchors(md_file, anchor_cache)
        total_checked += checked
        for item in broken:
            all_broken.append(f"{rel}: {item}")

    assert total_checked > 0, "Expected local links across active Markdown documentation"
    assert not all_broken, (
        f"Broken local Markdown link(s)/anchor(s) across active docs ({len(all_broken)}):\n"
        + "\n".join(f"  - {b}" for b in all_broken[:40])
    )


def test_markdown_heading_slug_and_anchor_validation() -> None:
    """CI9 self-test: GitHub slug rules and broken-#anchor detection work accurately."""
    import tempfile

    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        doc_a = root / "a.md"
        doc_b = root / "b.md"
        doc_b.write_text("# Target Doc\n\n## Section One\n", encoding="utf-8")
        doc_a.write_text(
            "# BRAAVOS `v0.4.1` — Overview\n\n"
            "## 1. Host SPI & FIFO Limits\n\n"
            "## Repeated Heading\n\n"
            "## Repeated Heading\n\n"
            "See [ok](#1-host-spi--fifo-limits), [dup](#repeated-heading-1), "
            "[cross-ok](b.md#section-one), [cross-bad](b.md#missing-sec), "
            "and [broken](#does-not-exist).\n",
            encoding="utf-8",
        )
        anchors = _extract_markdown_anchors(doc_a.read_text(encoding="utf-8"))
        assert "braavos-v041--overview" in anchors
        assert "1-host-spi--fifo-limits" in anchors
        assert "repeated-heading" in anchors
        assert "repeated-heading-1" in anchors

        checked, broken = _check_markdown_file_links_and_anchors(doc_a, {}, root_override=root)
        assert checked == 5
        assert len(broken) == 2
        assert any("#missing-sec" in b for b in broken)
        assert any("#does-not-exist" in b for b in broken)


def test_no_stale_removed_file_references_in_active_docs() -> None:
    """CI9: No active doc references removed figures, brief generator, or legacy v02 physical scripts."""
    md_files = _active_markdown_files()
    assert md_files, "Expected active Markdown files"

    violations: List[str] = []
    for md_file in md_files:
        rel = md_file.relative_to(REPO_ROOT).as_posix()
        text = md_file.read_text(encoding="utf-8")
        for lineno, line in enumerate(text.splitlines(), start=1):
            for forbidden in _FORBIDDEN_STALE_DOC_REFS:
                if forbidden in line:
                    violations.append(f"{rel}:{lineno}: stale reference '{forbidden}'")

    assert not violations, (
        f"Found {len(violations)} stale/removed file reference(s) in active docs:\n"
        + "\n".join(f"  - {v}" for v in violations[:30])
    )


def test_frozen_silicon_sha_and_canonical_docs_consistency() -> None:
    """CI9 / H4: Verify frozen silicon SHA 734b7c4 consistency across README, receipts, and manifest."""
    # Canonical D1 documents must exist and be linked from README.md
    readme = REPO_ROOT / "README.md"
    known_limits = REPO_ROOT / "docs" / "KNOWN_LIMITATIONS.md"
    history_doc = REPO_ROOT / "docs" / "HISTORY.md"
    manifest_md = REPO_ROOT / "docs" / "RELEASE_MANIFEST.md"
    manifest_json = REPO_ROOT / "docs" / "RELEASE_MANIFEST.json"
    signoff_receipt = REPO_ROOT / "v02" / "verif" / "results" / "v041_release_signoff_audit.json"

    for required in (readme, known_limits, history_doc, manifest_md, manifest_json, signoff_receipt):
        assert required.is_file(), f"Missing required release/documentation file: {required}"

    readme_text = readme.read_text(encoding="utf-8")
    assert FROZEN_SILICON_SHA_FULL in readme_text, (
        f"README.md must record full frozen silicon SHA {FROZEN_SILICON_SHA_FULL}"
    )
    assert FROZEN_SILICON_TAG in readme_text, f"README.md must reference tag {FROZEN_SILICON_TAG}"
    assert ORIGINAL_GDS_RUN_ID in readme_text, f"README.md must reference GDS run {ORIGINAL_GDS_RUN_ID}"
    assert STALE_SILICON_SHA_SHORT not in readme_text, (
        f"README.md must not contain stale silicon SHA {STALE_SILICON_SHA_SHORT}"
    )
    assert "docs/KNOWN_LIMITATIONS.md" in readme_text, "README.md must link to docs/KNOWN_LIMITATIONS.md"
    assert "docs/HISTORY.md" in readme_text, "README.md must link to docs/HISTORY.md"

    # Authoritative sign-off receipt must match frozen silicon SHA
    signoff_data = json.loads(signoff_receipt.read_text(encoding="utf-8"))
    rec_sha = (signoff_data.get("frozen_rtl_identity") or {}).get("frozen_ref_sha", "")
    assert rec_sha == FROZEN_SILICON_SHA_FULL, (
        f"v041_release_signoff_audit.json frozen_ref_sha mismatch: {rec_sha!r} != {FROZEN_SILICON_SHA_FULL!r}"
    )

    # Once RELEASE_MANIFEST is regenerated (schema v2), enforce strict SHA consistency across JSON + MD
    manifest_data = json.loads(manifest_json.read_text(encoding="utf-8"))
    manifest_md_text = manifest_md.read_text(encoding="utf-8")
    if manifest_data.get("schema") == "braavos.release_manifest.v2":
        assert manifest_data.get("frozen_silicon_commit") == FROZEN_SILICON_SHA_FULL, (
            f"RELEASE_MANIFEST.json frozen_silicon_commit mismatch: "
            f"{manifest_data.get('frozen_silicon_commit')!r} != {FROZEN_SILICON_SHA_FULL!r}"
        )
        assert FROZEN_SILICON_SHA_FULL in manifest_md_text, (
            f"RELEASE_MANIFEST.md must contain frozen silicon SHA {FROZEN_SILICON_SHA_FULL}"
        )
        assert STALE_SILICON_SHA_SHORT not in manifest_md_text, (
            f"RELEASE_MANIFEST.md must not contain stale SHA {STALE_SILICON_SHA_SHORT}"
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
        test_all_active_markdown_links_and_anchors_resolve,
        test_markdown_heading_slug_and_anchor_validation,
        test_no_stale_removed_file_references_in_active_docs,
        test_frozen_silicon_sha_and_canonical_docs_consistency,
        test_src_and_v02_rtl_byte_for_byte_parity,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"ALL {len(tests)}/{len(tests)} REPO HYGIENE & FROZEN-RTL GUARDS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
