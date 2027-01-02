"""Content-addressed Verilator shared-library builder and ctypes DUT transport (ECR T1, T4).

Key properties:
  - SHA-256 cache key covers every RTL source file, all transitively included
    Verilog/C++ local headers, the C++ simulation bridge wrapper, top module,
    Verilator/compiler/linker flags, and live `verilator --version` + `g++ --version`.
  - Any edit to RTL, headers, wrapper, flags, or toolchain automatically maps
    to a distinct build directory and triggers a clean rebuild; unchanged reruns
    reuse the cached shared library immediately.
  - Per-key `fcntl.flock` lock prevents parallel test workers from colliding
    while building the same shared object.
"""

from __future__ import annotations

import ctypes
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

_SUPPORT_DIR = Path(__file__).resolve().parent
_VERIF_DIR = _SUPPORT_DIR.parent
_V02_DIR = _VERIF_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SRC_DIR = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"

for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402

DEFAULT_TOP_MODULE = "tt_um_lucasew0_braavos_v02"
DEFAULT_BRIDGE_CPP = _VERIF_DIR / "v03_verilator_bridge.cpp"
DEFAULT_CACHE_ROOT = Path("/tmp/braavos_verilator_cache_v041")
DEFAULT_SO_NAME = "libbraavos_v04.so"

DEFAULT_V04_RTL_FILES: Tuple[Path, ...] = (
    _SRC_DIR / "braavos_v02_top.v",
    _SRC_DIR / "braavos_v02_barrel_core.v",
    _SRC_DIR / "braavos_v02_pin_fe.v",
    _SRC_DIR / "braavos_v02_la_fuzzer.v",
    _SRC_DIR / "braavos_v02_dpll.v",
    _SRC_DIR / "ext1_pin_glitch_filter.v",
    _SRC_DIR / "ext2_thread_xbar_dma.v",
    _SRC_DIR / "ext3_tcam_auto_fuzzer.v",
    _SRC_DIR / "braavos_pair.v",
    _SRC_DIR / "braavos_host_spi.v",
    _SRC_DIR / "braavos_byte_engine.v",
    _SRC_DIR / "braavos_crc.v",
    _SRC_DIR / "braavos_fifo.v",
    _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
    _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
)

DEFAULT_VERILATOR_FLAGS: Tuple[str, ...] = (
    "--cc",
    "--build",
    "-j",
    "4",
    "-DFUNCTIONAL",
    "--no-timing",
    "-Wno-STMTDLY",
    "-Wno-WIDTH",
    "-Wno-UNUSED",
    "-Wno-BLKSEQ",
    "-Wno-INITIALDLY",
    "-Wno-CASEINCOMPLETE",
    "-Wno-LATCH",
    "-Wno-COMBDLY",
    "-Wno-PINMISSING",
    "-Wno-TIMESCALEMOD",
    "-Wno-UNOPTFLAT",
)

DEFAULT_CFLAGS = "-fPIC -O2"
DEFAULT_LDFLAGS = "-shared"

_VERILOG_INCLUDE_RE = re.compile(r'^\s*`include\s+"([^"]+)"', re.MULTILINE)
_CPP_INCLUDE_RE = re.compile(r'^\s*#include\s+"([^"]+)"', re.MULTILINE)

_TOOL_VERSION_CACHE: Dict[Tuple[str, str], Dict[str, str]] = {}
_SO_PATH_MEM_CACHE: Dict[Tuple[str, str, str], Path] = {}


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _query_tool_version(cmd: Sequence[str]) -> str:
    try:
        proc = subprocess.run(list(cmd), capture_output=True, text=True, timeout=10)
        raw = (proc.stdout or proc.stderr or "").strip()
        return raw.splitlines()[0].strip() if raw else f"rc={proc.returncode}"
    except Exception as exc:
        return f"unavailable:{type(exc).__name__}"


def get_toolchain_versions(
    verilator_bin: str = "verilator",
    cxx_bin: str = "g++",
    *,
    use_cache: bool = True,
) -> Dict[str, str]:
    """Return first-line version strings for `verilator` and `g++`."""
    key = (verilator_bin, cxx_bin)
    if use_cache and key in _TOOL_VERSION_CACHE:
        return dict(_TOOL_VERSION_CACHE[key])
    versions = {
        "verilator": _query_tool_version([verilator_bin, "--version"]),
        "cxx": _query_tool_version([cxx_bin, "--version"]),
    }
    if use_cache:
        _TOOL_VERSION_CACHE[key] = dict(versions)
    return versions


def discover_included_headers(
    source_files: Iterable[Path],
    include_dirs: Sequence[Path],
) -> List[Path]:
    """Transitively discover local Verilog `` `include `` and C++ `` #include "..." `` headers."""
    resolved_inc_dirs = [Path(d).resolve() for d in include_dirs]
    seen_sources = {Path(p).resolve() for p in source_files}
    found_headers: Dict[Path, None] = {}
    queue: List[Path] = [Path(p).resolve() for p in source_files]

    while queue:
        cur = queue.pop(0)
        if not cur.is_file():
            continue
        try:
            text = cur.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        search_dirs = [cur.parent, *resolved_inc_dirs]
        patterns = (_VERILOG_INCLUDE_RE, _CPP_INCLUDE_RE)
        for pat in patterns:
            for m in pat.finditer(text):
                inc_rel = m.group(1)
                for d in search_dirs:
                    cand = (d / inc_rel).resolve()
                    if cand.is_file():
                        if cand not in found_headers and cand not in seen_sources:
                            found_headers[cand] = None
                            queue.append(cand)
                        break

    return sorted(found_headers.keys(), key=lambda p: str(p))


def _canonical_label(path: Path) -> str:
    resolved = path.resolve()
    try:
        return str(resolved.relative_to(_REPO_ROOT))
    except ValueError:
        return resolved.name


def compute_verilator_cache_key(
    *,
    rtl_files: Sequence[Path] = DEFAULT_V04_RTL_FILES,
    bridge_cpp: Path = DEFAULT_BRIDGE_CPP,
    include_dirs: Sequence[Path] = (_SRC_DIR,),
    top_module: str = DEFAULT_TOP_MODULE,
    verilator_flags: Sequence[str] = DEFAULT_VERILATOR_FLAGS,
    cflags: str = DEFAULT_CFLAGS,
    ldflags: str = DEFAULT_LDFLAGS,
    extra_headers: Sequence[Path] = (),
    tool_versions: Optional[Dict[str, str]] = None,
    verilator_bin: str = "verilator",
    cxx_bin: str = "g++",
) -> Tuple[str, Dict[str, Any]]:
    """Compute a deterministic SHA-256 cache key over all build inputs and tool versions."""
    rtl_resolved = [Path(p).resolve() for p in rtl_files]
    bridge_resolved = Path(bridge_cpp).resolve()
    inc_resolved = [Path(d).resolve() for d in include_dirs]

    for p in [*rtl_resolved, bridge_resolved, *(Path(h).resolve() for h in extra_headers)]:
        if not p.is_file():
            raise FileNotFoundError(f"Verilator build input missing: {p}")

    discovered = discover_included_headers([*rtl_resolved, bridge_resolved], inc_resolved)
    all_headers_map: Dict[Path, None] = {}
    for h in [*discovered, *(Path(e).resolve() for e in extra_headers)]:
        all_headers_map[h] = None
    all_headers = sorted(all_headers_map.keys(), key=lambda p: str(p))

    versions = (
        dict(tool_versions)
        if tool_versions is not None
        else get_toolchain_versions(verilator_bin=verilator_bin, cxx_bin=cxx_bin)
    )

    manifest: Dict[str, Any] = {
        "schema": "braavos_verilator_cache_v1",
        "top_module": top_module,
        "verilator_flags": list(verilator_flags),
        "cflags": cflags,
        "ldflags": ldflags,
        "tool_versions": versions,
        "bridge_cpp": {
            "label": _canonical_label(bridge_resolved),
            "sha256": _sha256_file(bridge_resolved),
        },
        "rtl_files": [
            {"label": _canonical_label(p), "sha256": _sha256_file(p)}
            for p in rtl_resolved
        ],
        "headers": [
            {"label": _canonical_label(p), "sha256": _sha256_file(p)}
            for p in all_headers
        ],
    }

    encoded = json.dumps(manifest, sort_keys=True, separators=(",", ":")).encode("utf-8")
    digest = hashlib.sha256(encoded).hexdigest()
    return digest, manifest


def ensure_verilator_so_with_info(
    *,
    rtl_files: Sequence[Path] = DEFAULT_V04_RTL_FILES,
    bridge_cpp: Path = DEFAULT_BRIDGE_CPP,
    include_dirs: Sequence[Path] = (_SRC_DIR,),
    top_module: str = DEFAULT_TOP_MODULE,
    verilator_flags: Sequence[str] = DEFAULT_VERILATOR_FLAGS,
    cflags: str = DEFAULT_CFLAGS,
    ldflags: str = DEFAULT_LDFLAGS,
    extra_headers: Sequence[Path] = (),
    cache_root: Path = DEFAULT_CACHE_ROOT,
    so_name: str = DEFAULT_SO_NAME,
    verilator_bin: str = "verilator",
    cxx_bin: str = "g++",
    tool_versions: Optional[Dict[str, str]] = None,
    force_rebuild: bool = False,
) -> Tuple[Path, bool, str]:
    """Build or reuse a content-addressed Verilator shared library.

    Returns ``(so_path, reused_from_cache, cache_key)``.
    """
    cache_key, manifest = compute_verilator_cache_key(
        rtl_files=rtl_files,
        bridge_cpp=bridge_cpp,
        include_dirs=include_dirs,
        top_module=top_module,
        verilator_flags=verilator_flags,
        cflags=cflags,
        ldflags=ldflags,
        extra_headers=extra_headers,
        tool_versions=tool_versions,
        verilator_bin=verilator_bin,
        cxx_bin=cxx_bin,
    )

    cache_root = Path(cache_root).resolve()
    mem_key = (cache_key, str(cache_root), so_name)
    if not force_rebuild:
        cached = _SO_PATH_MEM_CACHE.get(mem_key)
        if cached is not None and cached.is_file():
            return cached, True, cache_key

    cache_root.mkdir(parents=True, exist_ok=True)
    short_key = cache_key[:16]
    build_dir = cache_root / f"{top_module}_{short_key}"
    lock_path = cache_root / f".build_{short_key}.lock"
    so_path = build_dir / so_name
    meta_path = build_dir / "build_meta.json"

    reused = False
    with open(lock_path, "w", encoding="utf-8") as lf:
        fcntl.flock(lf.fileno(), fcntl.LOCK_EX)
        try:
            meta_ok = False
            if not force_rebuild and so_path.is_file() and meta_path.is_file():
                try:
                    meta = json.loads(meta_path.read_text(encoding="utf-8"))
                    meta_ok = meta.get("cache_key") == cache_key
                except Exception:
                    meta_ok = False

            if meta_ok:
                reused = True
            else:
                build_dir.mkdir(parents=True, exist_ok=True)
                if so_path.exists():
                    so_path.unlink()
                if meta_path.exists():
                    meta_path.unlink()

                inc_args = [f"-I{Path(d).resolve()}" for d in include_dirs]
                cmd = [
                    verilator_bin,
                    *verilator_flags,
                    *inc_args,
                    "--top-module",
                    top_module,
                    "--Mdir",
                    str(build_dir),
                    "--CFLAGS",
                    cflags,
                    "--LDFLAGS",
                    ldflags,
                    "--exe",
                    str(Path(bridge_cpp).resolve()),
                    "-o",
                    so_name,
                    *[str(Path(p).resolve()) for p in rtl_files],
                ]
                proc = subprocess.run(cmd, capture_output=True, text=True)
                if proc.returncode != 0 or not so_path.is_file():
                    raise RuntimeError(
                        f"Verilator build failed (rc={proc.returncode}):\n"
                        f"CMD: {' '.join(cmd)}\n"
                        f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
                    )

                meta_tmp = build_dir / f"build_meta.{os.getpid()}.tmp"
                meta_payload = {
                    "cache_key": cache_key,
                    "so_name": so_name,
                    "manifest": manifest,
                }
                meta_tmp.write_text(json.dumps(meta_payload, indent=2) + "\n", encoding="utf-8")
                meta_tmp.replace(meta_path)
        finally:
            fcntl.flock(lf.fileno(), fcntl.LOCK_UN)

    _SO_PATH_MEM_CACHE[mem_key] = so_path
    return so_path, reused, cache_key


def ensure_verilator_so(**kwargs: Any) -> Path:
    """Compile or reuse the cached full-chip Verilator shared library."""
    so_path, _reused, _key = ensure_verilator_so_with_info(**kwargs)
    return so_path


class VerilatorDut:
    """Shared ctypes wrapper over full-chip Verilator simulation of `tt_um_lucasew0_braavos_v02`."""

    def __init__(self, so_path: Path, *, default_ui_in: int = 0x40, reset_cycles: int = 8):
        self.so_path = Path(so_path)
        self.default_ui_in = default_ui_in & 0xFF
        self.lib = ctypes.CDLL(str(self.so_path))
        self.lib.dut_create.restype = ctypes.c_void_p
        self.lib.dut_destroy.argtypes = [ctypes.c_void_p]
        self.lib.dut_reset.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.dut_step.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_step.restype = ctypes.c_uint32
        self.lib.dut_step_n.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_step_n.restype = ctypes.c_uint32
        self.lib.dut_spi_xfer.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
        ]
        self.lib.dut_get_cycles.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_cycles.restype = ctypes.c_uint64
        self.lib.dut_get_contention.argtypes = [ctypes.c_void_p]
        self.lib.dut_get_contention.restype = ctypes.c_uint64

        self.h = self.lib.dut_create()
        self.session_active = False
        self.session_host_spi_txns = 0
        self.session_csn_low_cycles = 0
        self.session_sck_rise_edges = 0
        self._prev_sck = 0
        self.reset(reset_cycles)

    def __enter__(self) -> "VerilatorDut":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def reset(self, cycles: int = 8) -> None:
        self.lib.dut_reset(self.h, int(cycles))

    def close(self) -> None:
        if self.h:
            self.lib.dut_destroy(self.h)
            self.h = None

    @property
    def cycles(self) -> int:
        return int(self.lib.dut_get_cycles(self.h))

    @property
    def contention_cycles(self) -> int:
        return int(self.lib.dut_get_contention(self.h))

    def step(
        self,
        ui_in: Optional[int] = None,
        uio_ext_low: int = 0,
        uio_ext_oe: int = 0,
        uio_ext_val: int = 0,
    ) -> Tuple[int, int, int, int]:
        ui_val = self.default_ui_in if ui_in is None else (ui_in & 0xFF)
        if self.session_active:
            csn = (ui_val >> 6) & 1
            sck = (ui_val >> 7) & 1
            if csn == 0:
                self.session_csn_low_cycles += 1
            if sck == 1 and self._prev_sck == 0:
                self.session_sck_rise_edges += 1
            self._prev_sck = sck
        obs = self.lib.dut_step(
            self.h,
            ui_val,
            uio_ext_low & 0xFF,
            uio_ext_oe & 0xFF,
            uio_ext_val & 0xFF,
        )
        return (obs >> 24) & 0xFF, (obs >> 16) & 0xFF, (obs >> 8) & 0xFF, obs & 0xFF

    def spi_xfer(self, tx_bytes: Sequence[int], half: int = 2) -> List[int]:
        if self.session_active:
            self.session_host_spi_txns += 1
        n = len(tx_bytes)
        tx_arr = (ctypes.c_uint8 * n)(*tx_bytes)
        rx_arr = (ctypes.c_uint8 * n)()
        self.lib.dut_spi_xfer(self.h, tx_arr, rx_arr, n, half, 0, 0, 0)
        return list(rx_arr)

    def write(self, addr: int, words: Any, half: int = 2) -> None:
        if isinstance(words, int):
            words = [words]
        self.spi_xfer(L.encode_write_frame(addr, list(words)), half=half)

    def read(self, addr: int, n: int = 1, half: int = 4) -> Any:
        rx = self.spi_xfer(L.encode_read_frame(addr, n), half=max(4, half))
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    def set_wheel(self, wheel: Sequence[int]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(list(wheel))
        self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
