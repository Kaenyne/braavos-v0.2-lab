"""Shared verification infrastructure for BRAAVOS v0.4.1 test suites.

Provides reusable, side-effect-safe helpers for:
  - Content-addressed, flock-synchronized Verilator shared-library builds and
    ctypes DUT transport (`verilator_build.py`, ECR T1 & T4).
  - External-pin Host SPI inactivity measurement and assertions
    (`host_inactivity.py`, ECR T2).
  - Gate-level netlist / SDF preparation, tool/artifact discovery, and Icarus
    Verilog simulator diagnostic parsing (`gl_sdf_common.py`, ECR T3).
"""

from __future__ import annotations

from v02.verif.support.gl_sdf_common import (
    CORNER_SPECS,
    discover_gl_artifacts,
    discover_iverilog13,
    emit_bundle_writes,
    fmt_writes_verilog,
    get_iverilog_major,
    get_iverilog_version,
    normalize_escaped_dot_identifiers,
    normalize_sdf_header_and_names,
    parse_sim_output,
    prepare_bucketed_netlist,
    prepare_corner_sdf,
    sha256_file,
    validate_gl_run_dir,
)
from v02.verif.support.host_inactivity import (
    assert_host_spi_inactive,
    measure_host_spi_inactivity,
    measure_host_spi_inactivity_detailed,
    verify_zero_host_spi_from_vcd,
)
from v02.verif.support.verilator_build import (
    DEFAULT_BRIDGE_CPP,
    DEFAULT_CACHE_ROOT,
    DEFAULT_CFLAGS,
    DEFAULT_LDFLAGS,
    DEFAULT_TOP_MODULE,
    DEFAULT_V04_RTL_FILES,
    DEFAULT_VERILATOR_FLAGS,
    VerilatorDut,
    compute_verilator_cache_key,
    discover_included_headers,
    ensure_verilator_so,
    ensure_verilator_so_with_info,
    get_toolchain_versions,
)

__all__ = [
    "CORNER_SPECS",
    "DEFAULT_BRIDGE_CPP",
    "DEFAULT_CACHE_ROOT",
    "DEFAULT_CFLAGS",
    "DEFAULT_LDFLAGS",
    "DEFAULT_TOP_MODULE",
    "DEFAULT_V04_RTL_FILES",
    "DEFAULT_VERILATOR_FLAGS",
    "VerilatorDut",
    "assert_host_spi_inactive",
    "compute_verilator_cache_key",
    "discover_gl_artifacts",
    "discover_included_headers",
    "discover_iverilog13",
    "emit_bundle_writes",
    "ensure_verilator_so",
    "ensure_verilator_so_with_info",
    "fmt_writes_verilog",
    "get_iverilog_major",
    "get_iverilog_version",
    "get_toolchain_versions",
    "measure_host_spi_inactivity",
    "measure_host_spi_inactivity_detailed",
    "normalize_escaped_dot_identifiers",
    "normalize_sdf_header_and_names",
    "parse_sim_output",
    "prepare_bucketed_netlist",
    "prepare_corner_sdf",
    "sha256_file",
    "validate_gl_run_dir",
    "verify_zero_host_spi_from_vcd",
]
