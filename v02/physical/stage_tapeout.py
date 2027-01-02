#!/usr/bin/env python3
"""
BRAAVOS v0.2 Hybrid — 1-Command Tiny Tapeout `ttihp27a` Hardening Staging Script.

Generates a complete, self-contained Tiny Tapeout submission directory ready for
`tt/tt_tool.py --create-user-config --pdk ihp-sg13cmos5l && tt/tt_tool.py --harden`:

  <out>/
    info.yaml                      (ttihp27a manifest for tt_um_lucasew0_braavos_v02)
    librelane_plugin_sram_pdn.py   (corridor-aware multi-SRAM LibreLane PDN/IR-drop plugin)
    odb_stripes.py                 (patched multi-SRAM ODB stripe extender)
    irdrop_lef.py                  (GDS Metal4 check-LEF generator)
    irdrop_db.tcl                  (newline-safe OpenROAD check DB builder)
    docs/
      info.md                      (Tiny Tapeout datasheet for BRAAVOS v0.2 Hybrid)
    src/
      config.json                  (4-SRAM primary or 3-SRAM fallback LibreLane config)
      pdn_cfg.tcl                  (patched v0.2 PDN configuration)
      braavos_v02_defs.vh          (shared v0.2 header)
      braavos_v02_top.v            (top-level tt_um_lucasew0_braavos_v02)
      braavos_v02_barrel_core.v    (4-thread barrel VLIW core)
      braavos_v02_pin_fe.v         (60 MHz crossbar, Pin-CLC, 6-rule TCAM, 24-bit timer)
      braavos_v02_la_fuzzer.v      (RLE Logic Analyzer + deterministic Glitch Fuzzer)
      braavos_host_spi.v           (reused v0.1 Host SPI bridge)
      braavos_byte_engine.v        (reused v0.1 16-bit Byte-Engine)
      braavos_crc.v                (reused v0.1 CRC-16/CRC-32)
      braavos_fifo.v               (reused v0.1 4x16 FWFT FIFO)
      sram_bb.v                    (IHP RM_IHPSG13_1P_512x16_c2_bm_bist blackbox)
    test/
      Makefile                     (Tiny Tapeout RTL + GATES=yes cocotb Makefile)
      tb.v                         (Tiny Tapeout testbench wrapper)
      test.py                      (BRAAVOS v0.2 cocotb regression suite)
      v02_defs.py                  (v0.2 CSR & ISA constants)
      v02_asm.py                   (v0.2 VLIW assembler)
      sram_model/                  (IHP behavioral SRAM simulation models)

Usage:
  python3 v02/physical/stage_tapeout.py --mode 4sram --out /tmp/tt_stage_test
  python3 v02/physical/stage_tapeout.py --mode 3sram --out /tmp/tt_stage_3sram
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Tuple


STAGE_MARKER_FILENAME = ".braavos_stage_marker"

FROZEN_ROOT_PHYSICAL_FILES: Tuple[Tuple[str, str], ...] = (
    ("librelane_plugin_sram_pdn.py", "librelane_plugin_sram_pdn.py"),
    ("odb_buffer_sram_inputs.py", "odb_buffer_sram_inputs.py"),
    ("repair_sram_slew_postgrt.tcl", "repair_sram_slew_postgrt.tcl"),
    ("odb_stripes.py", "odb_stripes.py"),
    ("irdrop_lef.py", "irdrop_lef.py"),
    ("irdrop_db.tcl", "irdrop_db.tcl"),
    ("src/pdn_cfg.tcl", "src/pdn_cfg.tcl"),
)

EXPECTED_4SRAM_INSTANCES: Tuple[str, ...] = (
    "u_core.u_code_sram_lo",
    "u_core.u_code_sram_hi",
    "u_be_sram",
    "u_la_fuzz.u_la_sram",
)

FORBIDDEN_SYSTEM_DIRS = frozenset({
    "/",
    "/tmp",
    "/var",
    "/etc",
    "/usr",
    "/bin",
    "/sbin",
    "/lib",
    "/opt",
    "/home",
    "/root",
})


V02_RTL_FILES: List[str] = [
    "braavos_v02_defs.vh",
    "braavos_v02_top.v",
    "braavos_v02_barrel_core.v",
    "braavos_v02_pin_fe.v",
    "braavos_v02_la_fuzzer.v",
    "braavos_v02_dpll.v",
    "ext1_pin_glitch_filter.v",
    "ext2_thread_xbar_dma.v",
    "ext3_tcam_auto_fuzzer.v",
    "braavos_pair.v",
]

V01_REUSED_SRC_FILES: List[str] = [
    "braavos_host_spi.v",
    "braavos_byte_engine.v",
    "braavos_crc.v",
    "braavos_fifo.v",
    "sram_bb.v",
]

PROJECT_VERILOG_SOURCES: List[str] = [
    "braavos_v02_top.v",
    "braavos_v02_barrel_core.v",
    "braavos_v02_pin_fe.v",
    "braavos_v02_la_fuzzer.v",
    "braavos_v02_dpll.v",
    "ext1_pin_glitch_filter.v",
    "ext2_thread_xbar_dma.v",
    "ext3_tcam_auto_fuzzer.v",
    "braavos_pair.v",
    "braavos_host_spi.v",
    "braavos_byte_engine.v",
    "braavos_crc.v",
    "braavos_fifo.v",
    "sram_bb.v",
]

SRAM_MODEL_FILES: List[str] = [
    "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
    "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
]


STAGED_TEST_MAKEFILE = """# Tiny Tapeout ttihp27a Makefile for BRAAVOS v0.2 Hybrid
# Supports both RTL simulation (`make`) and Gate-Level simulation (`make GATES=yes`).
SIM ?= icarus
FST ?= -fst
WAVES ?= 1
GATES ?= no
USE_POWER_PINS ?= 0
POWERUP_SEED ?= 1
export GATES
export POWERUP_SEED
TOPLEVEL_LANG ?= verilog
TEST_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
SRC_DIR  := $(abspath $(TEST_DIR)/../src)

PROJECT_SOURCES = \\
\tbraavos_v02_top.v \\
\tbraavos_v02_barrel_core.v \\
\tbraavos_v02_pin_fe.v \\
\tbraavos_v02_la_fuzzer.v \\
\tbraavos_v02_dpll.v \\
\text1_pin_glitch_filter.v \\
\text2_thread_xbar_dma.v \\
\text3_tcam_auto_fuzzer.v \\
\tbraavos_pair.v \\
\tbraavos_host_spi.v \\
\tbraavos_byte_engine.v \\
\tbraavos_crc.v \\
\tbraavos_fifo.v \\
\tsram_bb.v

# Behavioral model of the IHP SRAM macro (used for both RTL and gate-level simulation).
# -DSIM skips the blackbox stub in src/sram_bb.v.
SRAM_MODEL = \\
\t$(TEST_DIR)/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v \\
\t$(TEST_DIR)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS += -g2005 -DFUNCTIONAL -DSIM

ifeq ($(WAVES),1)
COMPILE_ARGS += -DDUMP_FST
endif

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD = $(TEST_DIR)/sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate-level simulation (requires iverilog 13 with IHP sg13cmos5l_stdcell).
# Tiny Tapeout ttihp27a gl_test runs against the non-power-pinned .nl.v netlist,
# so USE_POWER_PINS defaults to 0 (pass USE_POWER_PINS=1 only for .pnl.v).
SIM_BUILD = $(TEST_DIR)/sim_build/gl
COMPILE_ARGS += -DGL_TEST
ifeq ($(USE_POWER_PINS),1)
COMPILE_ARGS += -DUSE_POWER_PINS
endif
COCOTB_PLUSARGS += +POWERUP_SEED=$(POWERUP_SEED)
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
GL_NETLIST ?= $(TEST_DIR)/gate_level_netlist.v
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(GL_NETLIST)

endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(TEST_DIR)/tb.v
TOPLEVEL = tb
COCOTB_TEST_MODULES ?= test

include $(shell cocotb-config --makefiles)/Makefile.sim
"""


STAGED_TB_VERILOG = """`default_nettype none
`timescale 1ns / 1ps

/*
 * Tiny Tapeout testbench for BRAAVOS v0.2 Hybrid (tt_um_lucasew0_braavos_v02).
 * Supports both open-drain pull-up peers (uio_ext_low) and active push-pull
 * bidirectional peers (uio_ext_oe / uio_ext_val), exposing uio_contention.
 */
module tb ();

`ifdef DUMP_FST
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end
`endif

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);

  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

`ifdef USE_POWER_PINS
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_lucasew0_braavos_v02 user_project (
`ifdef USE_POWER_PINS
      .VPWR   (VPWR),
      .VGND   (VGND),
`endif
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
"""


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def load_docs_info(repo_root: Path, mode: str) -> str:
    """Load canonical Tiny Tapeout datasheet from docs/info.md (or v02/docs/info.md)."""
    info_path = repo_root / "docs" / "info.md"
    if not info_path.exists():
        info_path = repo_root / "v02" / "docs" / "info.md"
    if not info_path.exists():
        raise FileNotFoundError(f"Required datasheet missing: {info_path}")
    text = info_path.read_text(encoding="utf-8")
    if mode == "3sram":
        banner = (
            "> **EXPERIMENTAL SUBSET WARNING (3-SRAM):** This staged tree uses the experimental\n"
            "> 3-SRAM floorplan subset (omitting `u_la_fuzz.u_la_sram`). Production RTL instantiates\n"
            "> 4 SRAM macros; do not use 3-SRAM for production tapeout sign-off.\n\n"
        )
        text = banner + text.replace(
            "A dedicated `512x16` SRAM backs a 60 MHz run-length-encoded logic\nanalyzer (8-channel or 4-channel) and a cycle-accurate glitch injector.",
            "In the experimental 3-SRAM subset configuration, the 60 MHz run-length-encoded logic\nanalyzer shares the byte-engine `512x16` SRAM alongside the cycle-accurate glitch injector.",
        )
    return text


def patch_staged_test_py(src_test_py: Path) -> str:
    """Make staged test/test.py import v02_defs/v02_asm directly from its own directory."""
    txt = src_test_py.read_text(encoding="utf-8")
    old_block = (
        "_TEST_DIR = os.path.dirname(os.path.abspath(__file__))\n"
        '_SW_DIR = os.path.join(os.path.dirname(_TEST_DIR), "sw")\n'
        "if _SW_DIR not in sys.path:\n"
        "    sys.path.insert(0, _SW_DIR)"
    )
    new_block = (
        "_TEST_DIR = os.path.dirname(os.path.abspath(__file__))\n"
        "if _TEST_DIR not in sys.path:\n"
        "    sys.path.insert(0, _TEST_DIR)"
    )
    if old_block in txt:
        txt = txt.replace(old_block, new_block, 1)
    return txt


def _has_valid_stage_marker(directory: Path) -> bool:
    marker = directory / STAGE_MARKER_FILENAME
    if not marker.exists() or marker.is_symlink() or not marker.is_file():
        return False
    try:
        data = json.loads(marker.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return False
    return isinstance(data, dict) and data.get("marker") == "braavos_stage_tapeout"


def validate_out_dir(out_dir: Path, repo_root: Path, *, force: bool = False) -> Path:
    """Validate and resolve a safe staging destination path (M5)."""
    raw_path = Path(os.path.expanduser(str(out_dir)))
    if raw_path.is_symlink() or os.path.islink(str(raw_path)):
        raise ValueError(f"Refusing symlink staging destination: {raw_path}")

    # Check if any existing symlink ancestor points to a forbidden root/target
    resolved = raw_path.resolve()
    repo_resolved = repo_root.resolve()
    home_resolved = Path.home().resolve()
    cwd_resolved = Path.cwd().resolve()

    if resolved == Path("/") or str(resolved) in FORBIDDEN_SYSTEM_DIRS:
        raise ValueError(f"Refusing dangerous system/root staging destination: {resolved}")
    if resolved == home_resolved:
        raise ValueError(f"Refusing $HOME as staging destination: {resolved}")
    if resolved == repo_resolved:
        raise ValueError(f"Refusing repository root as staging destination: {resolved}")
    if resolved in repo_resolved.parents:
        raise ValueError(f"Refusing ancestor of repository root as staging destination: {resolved}")
    if resolved == cwd_resolved or resolved in cwd_resolved.parents:
        raise ValueError(f"Refusing current working directory or its ancestor as staging destination: {resolved}")

    # Refuse symlinked parent components that resolve into repo root or $HOME directly
    for parent in raw_path.parents:
        if parent.is_symlink():
            target = parent.resolve()
            if (
                target == Path("/")
                or str(target) in FORBIDDEN_SYSTEM_DIRS
                or target == home_resolved
                or target == repo_resolved
                or target in repo_resolved.parents
            ):
                # Allow standard OS symlinks like /var -> /private/var or /tmp -> /private/tmp
                # ONLY when the symlink is not redirecting into repo root or $HOME.
                if target in (home_resolved, repo_resolved) or target in repo_resolved.parents:
                    raise ValueError(
                        f"Refusing staging destination under unsafe symlink {parent} -> {target}"
                    )

    if resolved.exists():
        if not resolved.is_dir():
            raise ValueError(f"Staging destination exists and is not a directory: {resolved}")
        is_non_empty = any(resolved.iterdir())
        if is_non_empty:
            if not force:
                raise ValueError(
                    f"Refusing to overwrite existing non-empty directory without --force: {resolved}"
                )
            if not _has_valid_stage_marker(resolved):
                raise ValueError(
                    f"Refusing to replace non-empty directory lacking staging ownership marker "
                    f"'{STAGE_MARKER_FILENAME}': {resolved}"
                )

    return resolved


def verify_isolated_plugin_steps(staged_dir: Path, repo_root: Path) -> Dict[str, object]:
    """Verify in an isolated subprocess (without repo_root on sys.path) that every
    custom `Project.*` step referenced in `src/config.json` resolves in the staged
    `librelane_plugin_sram_pdn.py` and all required helper files exist and compile.
    """
    probe_code = r"""
import importlib
import json
import py_compile
import sys
import types
from pathlib import Path

staged_dir = Path(sys.argv[1]).resolve()
repo_root = Path(sys.argv[2]).resolve()

# Strictly isolate sys.path: remove repo_root (and any parent matching repo_root), prepend only staged_dir
clean_path = []
for p in sys.path:
    try:
        rp = Path(p).resolve() if p else Path.cwd().resolve()
    except OSError:
        continue
    if rp == repo_root or repo_root in rp.parents:
        continue
    clean_path.append(p)
sys.path[:] = [str(staged_dir)] + clean_path

# Provide minimal LibreLane step registry stubs if librelane is not installed in the host Python
registered = {}
try:
    import librelane.steps  # noqa: F401
    use_stub = False
except ImportError:
    use_stub = True

if use_stub:
    ll = types.ModuleType("librelane")
    ll_common = types.ModuleType("librelane.common")
    ll_common.get_script_dir = lambda: str(staged_dir)
    ll_config = types.ModuleType("librelane.config")

    class Variable:
        def __init__(self, *args, **kwargs):
            self.args = args
            self.kwargs = kwargs

    ll_config.Variable = Variable
    ll_state = types.ModuleType("librelane.state")

    class DesignFormat:
        DEF = "def"
        ODB = "odb"

    class State:
        def __init__(self, *args, **kwargs):
            pass

    ll_state.DesignFormat = DesignFormat
    ll_state.State = State
    ll_steps = types.ModuleType("librelane.steps")

    class StepException(Exception):
        pass

    class _Factory:
        @staticmethod
        def register():
            def _dec(cls):
                step_id = getattr(cls, "id", None)
                if not step_id:
                    raise RuntimeError(f"Step class {cls.__name__} missing id attribute")
                registered[step_id] = cls
                return cls
            return _dec

    class Step:
        factory = _Factory()
        config_vars = []

    ll_steps.Step = Step
    ll_steps.StepException = StepException

    ll_klayout = types.ModuleType("librelane.steps.klayout")

    class KLayoutStep(Step):
        pass

    ll_klayout.KLayoutStep = KLayoutStep

    ll_odb = types.ModuleType("librelane.steps.odb")

    class OdbpyStep(Step):
        pass

    ll_odb.OdbpyStep = OdbpyStep

    ll_openroad = types.ModuleType("librelane.steps.openroad")

    class IRDropReport(Step):
        config_vars = []

    class RepairDesignPostGRT(Step):
        config_vars = []

    ll_openroad.IRDropReport = IRDropReport
    ll_openroad.RepairDesignPostGRT = RepairDesignPostGRT

    for name, mod in [
        ("librelane", ll),
        ("librelane.common", ll_common),
        ("librelane.config", ll_config),
        ("librelane.state", ll_state),
        ("librelane.steps", ll_steps),
        ("librelane.steps.klayout", ll_klayout),
        ("librelane.steps.odb", ll_odb),
        ("librelane.steps.openroad", ll_openroad),
    ]:
        sys.modules[name] = mod

plugin = importlib.import_module("librelane_plugin_sram_pdn")
plugin_file = Path(plugin.__file__).resolve()
expected_plugin_file = (staged_dir / "librelane_plugin_sram_pdn.py").resolve()
if plugin_file != expected_plugin_file:
    raise SystemExit(
        f"Plugin resolved outside staged directory: {plugin_file} != {expected_plugin_file}"
    )

if not use_stub:
    for attr in dir(plugin):
        obj = getattr(plugin, attr)
        if isinstance(obj, type) and isinstance(getattr(obj, "id", None), str):
            registered[obj.id] = obj

cfg = json.loads((staged_dir / "src" / "config.json").read_text(encoding="utf-8"))
sub_steps = (cfg.get("meta") or {}).get("substituting_steps") or {}
required_custom_steps = sorted(
    {v for v in sub_steps.values() if isinstance(v, str) and v.startswith("Project.")}
)
if not required_custom_steps:
    raise SystemExit("No Project.* custom steps found in staged src/config.json")

missing_steps = [s for s in required_custom_steps if s not in registered]
if missing_steps:
    raise SystemExit(
        f"Unresolved custom steps in staged librelane_plugin_sram_pdn.py: {missing_steps} "
        f"(registered={sorted(registered.keys())})"
    )

# Verify helper resolution stays inside staged_dir and every required helper file exists
resolved_helpers = {}
for step_id in required_custom_steps:
    cls = registered[step_id]
    if hasattr(cls, "get_script_path"):
        inst = object.__new__(cls)
        hp = Path(cls.get_script_path(inst)).resolve()
        if hp.parent != staged_dir or not hp.is_file():
            raise SystemExit(f"Step {step_id} helper missing or outside staged dir: {hp}")
        resolved_helpers[step_id] = hp.name

for helper_name in (
    "odb_stripes.py",
    "odb_buffer_sram_inputs.py",
    "repair_sram_slew_postgrt.tcl",
    "irdrop_lef.py",
    "irdrop_db.tcl",
):
    hp = staged_dir / helper_name
    if not hp.is_file():
        raise SystemExit(f"Required physical helper missing in staged dir: {helper_name}")
    if hp.suffix == ".py":
        py_compile.compile(str(hp), doraise=True)

print(json.dumps({
    "ok": True,
    "plugin_file": str(plugin_file),
    "required_steps": required_custom_steps,
    "registered_steps": {k: registered[k].__name__ for k in required_custom_steps},
    "resolved_helpers": resolved_helpers,
}))
"""
    env = {
        "PATH": os.environ.get("PATH", ""),
        "HOME": os.environ.get("HOME", ""),
        "PYTHONDONTWRITEBYTECODE": "1",
    }
    proc = subprocess.run(
        [sys.executable, "-I", "-c", probe_code, str(staged_dir), str(repo_root)],
        cwd=str(staged_dir),
        env=env,
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"Isolated staged plugin step verification FAILED:\n{proc.stderr}\n{proc.stdout}"
        )
    return json.loads(proc.stdout.strip())


def _atomic_promote_dir(staging_tmp: Path, target_dir: Path) -> None:
    """Atomically promote validated staging_tmp into target_dir with rollback on error."""
    if not target_dir.exists():
        os.rename(staging_tmp, target_dir)
        return

    backup_dir = target_dir.parent / f".{target_dir.name}.backup_{os.getpid()}_{id(staging_tmp)}"
    if backup_dir.exists():
        shutil.rmtree(backup_dir)

    os.rename(target_dir, backup_dir)
    try:
        os.rename(staging_tmp, target_dir)
    except Exception:
        # Roll back previous staged tree if promotion fails
        if backup_dir.exists() and not target_dir.exists():
            os.rename(backup_dir, target_dir)
        raise
    else:
        shutil.rmtree(backup_dir, ignore_errors=True)


def stage_submission(
    repo_root: Path,
    mode: str,
    out_dir: Path,
    validate_compile: bool = True,
    *,
    force: bool = False,
    experimental_allow_subset: bool = False,
) -> dict:
    if mode == "3sram" and not experimental_allow_subset:
        raise ValueError(
            "Refusing production staging for --mode 3sram: RTL instantiates 4 SRAM macros "
            "(u_code_sram_lo, u_code_sram_hi, u_be_sram, u_la_sram) while 3sram omits "
            "u_la_fuzz.u_la_sram. Pass --experimental-allow-subset to explicitly stage the "
            "experimental 3-SRAM subset."
        )

    target_dir = validate_out_dir(out_dir, repo_root, force=force)

    phys_dir = repo_root / "v02" / "physical"
    rtl_dir = repo_root / "v02" / "rtl"
    v01_src = repo_root / "src"
    sw_dir = repo_root / "v02" / "sw"
    v02_test = repo_root / "v02" / "test"
    sram_model_src = repo_root / "test" / "sram_model"

    target_dir.parent.mkdir(parents=True, exist_ok=True)
    staging_tmp = Path(
        tempfile.mkdtemp(prefix=f".{target_dir.name}.staging_", dir=str(target_dir.parent))
    )

    try:
        src_out = staging_tmp / "src"
        test_out = staging_tmp / "test"
        sram_out = test_out / "sram_model"
        docs_out = staging_tmp / "docs"
        for d in (src_out, test_out, sram_out, docs_out):
            d.mkdir(parents=True, exist_ok=True)

        staged_files: List[str] = []

        def copy_file(src: Path, dst: Path) -> None:
            if not src.exists():
                raise FileNotFoundError(f"Required source file missing: {src}")
            shutil.copy2(src, dst)
            staged_files.append(str(dst.relative_to(staging_tmp)))

        # 1. Tiny Tapeout manifest: info.yaml (authoritative frozen root info.yaml for 4sram)
        root_info = repo_root / "info.yaml"
        if not root_info.exists():
            raise FileNotFoundError(f"Required frozen manifest missing: {root_info}")
        if mode == "4sram":
            copy_file(root_info, staging_tmp / "info.yaml")
            info_text = (staging_tmp / "info.yaml").read_text(encoding="utf-8")
        else:
            info_text = root_info.read_text(encoding="utf-8")
            info_text = info_text.replace(
                "4x 512x16 SRAM",
                "3x 512x16 SRAM (EXPERIMENTAL SUBSET - omits u_la_fuzz.u_la_sram)",
            )
            (staging_tmp / "info.yaml").write_text(info_text, encoding="utf-8")
            staged_files.append("info.yaml")

        # 2. Verilog RTL sources + header in src/
        for fname in V02_RTL_FILES:
            copy_file(rtl_dir / fname, src_out / fname)
        for fname in V01_REUSED_SRC_FILES:
            copy_file(v01_src / fname, src_out / fname)

        # 3. LibreLane config.json (frozen src/config.json for 4sram, experimental config_3sram.json for 3sram)
        if mode == "4sram":
            cfg_src = repo_root / "src" / "config.json"
            copy_file(cfg_src, src_out / "config.json")
            cfg_data = json.loads((src_out / "config.json").read_text(encoding="utf-8"))
        else:
            cfg_src = phys_dir / "config_3sram.json"
            cfg_data = json.loads(cfg_src.read_text(encoding="utf-8"))
            cfg_data["PDN_CFG"] = "dir::pdn_cfg.tcl"
            (src_out / "config.json").write_text(
                json.dumps(cfg_data, indent=2) + "\n", encoding="utf-8"
            )
            staged_files.append("src/config.json")

        # 4. Authoritative frozen root LibreLane PDN, SRAM slew-repair & IR-Drop files (H7)
        frozen_parity: Dict[str, str] = {}
        for src_rel, dst_rel in FROZEN_ROOT_PHYSICAL_FILES:
            src_path = repo_root / src_rel
            dst_path = staging_tmp / dst_rel
            copy_file(src_path, dst_path)
            src_sha = sha256_file(src_path)
            dst_sha = sha256_file(dst_path)
            if src_sha != dst_sha:
                raise RuntimeError(
                    f"SHA-256 parity mismatch after staging {dst_rel}: {dst_sha} != {src_sha}"
                )
            frozen_parity[dst_rel] = dst_sha

        if mode == "4sram":
            for extra_rel in ("info.yaml", "src/config.json"):
                src_sha = sha256_file(repo_root / extra_rel)
                dst_sha = sha256_file(staging_tmp / extra_rel)
                if src_sha != dst_sha:
                    raise RuntimeError(
                        f"SHA-256 parity mismatch for frozen {extra_rel}: {dst_sha} != {src_sha}"
                    )
                frozen_parity[extra_rel] = dst_sha

        # 5. Documentation: docs/info.md
        (docs_out / "info.md").write_text(load_docs_info(repo_root, mode), encoding="utf-8")
        staged_files.append("docs/info.md")

        # 6. Self-contained test/ directory (Makefile, tb.v, test.py, helpers, SRAM models)
        (test_out / "Makefile").write_text(STAGED_TEST_MAKEFILE, encoding="utf-8")
        staged_files.append("test/Makefile")

        (test_out / "tb.v").write_text(STAGED_TB_VERILOG, encoding="utf-8")
        staged_files.append("test/tb.v")

        (test_out / "test.py").write_text(patch_staged_test_py(v02_test / "test_v02.py"), encoding="utf-8")
        staged_files.append("test/test.py")

        for helper in ("v02_defs.py", "v02_asm.py"):
            copy_file(sw_dir / helper, test_out / helper)
        copy_file(repo_root / "v02" / "spec" / "isa_spec.py", test_out / "isa_spec.py")

        for sm in SRAM_MODEL_FILES:
            copy_file(sram_model_src / sm, sram_out / sm)

        # 7. Structural, macro-instance & manifest checks
        for vf in PROJECT_VERILOG_SOURCES:
            if not (src_out / vf).exists():
                raise RuntimeError(f"Missing staged source_file: src/{vf}")
            if f'"{vf}"' not in info_text:
                raise RuntimeError(f"info.yaml missing source_file entry: {vf}")
        if not (src_out / "pdn_cfg.tcl").exists():
            raise RuntimeError("Missing staged src/pdn_cfg.tcl")
        if cfg_data.get("PDN_CFG") != "dir::pdn_cfg.tcl":
            raise RuntimeError(f"Unexpected PDN_CFG in staged config.json: {cfg_data.get('PDN_CFG')!r}")

        macro_instances = sorted(
            cfg_data["MACROS"]["RM_IHPSG13_1P_512x16_c2_bm_bist"]["instances"].keys()
        )
        if mode == "4sram" and set(macro_instances) != set(EXPECTED_4SRAM_INSTANCES):
            raise RuntimeError(
                f"4sram config macro instances mismatch: {macro_instances} != {sorted(EXPECTED_4SRAM_INSTANCES)}"
            )

        # 8. Isolated plugin registration & custom step verification (H7)
        plugin_verification = verify_isolated_plugin_steps(staging_tmp, repo_root)

        # 9. Optional iverilog compile validation inside staging_tmp BEFORE promotion
        compile_results = {}
        if validate_compile:
            with tempfile.TemporaryDirectory(prefix="tt_stage_compile_") as tmp:
                tmp_p = Path(tmp)

                # Check A: Full simulation build (iverilog + behavioral SRAM models + tb.v)
                sim_vvp = tmp_p / "sim_check.vvp"
                sim_cmd = [
                    "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
                    f"-I{src_out}", "-s", "tb", "-o", str(sim_vvp),
                    *[str(sram_out / sm) for sm in SRAM_MODEL_FILES],
                    *[str(src_out / vf) for vf in PROJECT_VERILOG_SOURCES],
                    str(test_out / "tb.v"),
                ]
                p_sim = subprocess.run(sim_cmd, capture_output=True, text=True)
                if p_sim.returncode != 0:
                    raise RuntimeError(f"iverilog simulation compile FAILED:\n{p_sim.stderr}\n{p_sim.stdout}")
                compile_results["iverilog_sim"] = {
                    "ok": True,
                    "warnings": p_sim.stderr.strip(),
                }

                # Check B: Pure synthesis/blackbox source_files build (without -DSIM, using src/sram_bb.v)
                bb_vvp = tmp_p / "bb_check.vvp"
                bb_cmd = [
                    "iverilog", "-g2005", "-Wall",
                    f"-I{src_out}", "-s", "tt_um_lucasew0_braavos_v02", "-o", str(bb_vvp),
                    *[str(src_out / vf) for vf in PROJECT_VERILOG_SOURCES],
                ]
                p_bb = subprocess.run(bb_cmd, capture_output=True, text=True)
                if p_bb.returncode != 0 or p_bb.stderr.strip():
                    raise RuntimeError(
                        f"iverilog -Wall blackbox compile FAILED/WARNED:\n{p_bb.stderr}\n{p_bb.stdout}"
                    )
                compile_results["iverilog_blackbox"] = {
                    "ok": True,
                    "warnings": p_bb.stderr.strip(),
                }

        # 10. Write staging ownership marker (M5) before atomic promotion
        marker_payload = {
            "marker": "braavos_stage_tapeout",
            "schema": "braavos.stage_marker.v1",
            "mode": mode,
            "experimental_subset": (mode == "3sram"),
            "macro_count": len(macro_instances),
        }
        (staging_tmp / STAGE_MARKER_FILENAME).write_text(
            json.dumps(marker_payload, indent=2) + "\n", encoding="utf-8"
        )
        staged_files.append(STAGE_MARKER_FILENAME)

        # 11. Atomically promote validated staging_tmp -> target_dir
        _atomic_promote_dir(staging_tmp, target_dir)
    except Exception:
        shutil.rmtree(staging_tmp, ignore_errors=True)
        raise

    summary = {
        "mode": mode,
        "experimental_subset": (mode == "3sram"),
        "out_dir": str(target_dir),
        "macro_count": len(macro_instances),
        "macro_instances": macro_instances,
        "staged_file_count": len(staged_files),
        "staged_files": sorted(staged_files),
        "frozen_physical_sha256": frozen_parity,
        "plugin_verification": plugin_verification,
        "compile_validation": compile_results,
    }
    if mode == "3sram":
        summary["subset_warning"] = (
            "EXPERIMENTAL 3-SRAM SUBSET — omits u_la_fuzz.u_la_sram while RTL instantiates 4 SRAM macros"
        )
    return summary


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="Stage a self-contained Tiny Tapeout ttihp27a submission for BRAAVOS v0.2 Hybrid."
    )
    ap.add_argument(
        "--mode",
        choices=("4sram", "3sram"),
        required=True,
        help="Floorplan & SRAM configuration to stage (4sram production or 3sram experimental subset).",
    )
    ap.add_argument(
        "--out",
        type=Path,
        required=True,
        help="Output directory for the staged Tiny Tapeout submission (protected against unsafe overwrites).",
    )
    ap.add_argument(
        "--force",
        action="store_true",
        help=f"Allow replacing an existing non-empty directory that contains '{STAGE_MARKER_FILENAME}'.",
    )
    ap.add_argument(
        "--experimental-allow-subset",
        action="store_true",
        help="Explicitly allow staging the experimental --mode 3sram subset (omits u_la_fuzz.u_la_sram).",
    )
    ap.add_argument(
        "--skip-compile",
        action="store_true",
        help="Skip iverilog compilation check on the staged submission.",
    )
    args = ap.parse_args(argv)

    repo_root = Path(__file__).resolve().parents[2]
    try:
        summary = stage_submission(
            repo_root=repo_root,
            mode=args.mode,
            out_dir=args.out,
            validate_compile=not args.skip_compile,
            force=args.force,
            experimental_allow_subset=args.experimental_allow_subset,
        )
    except (ValueError, FileNotFoundError, RuntimeError) as exc:
        print(f"[stage_tapeout] ERROR: {exc}", file=sys.stderr)
        return 1

    print(f"[stage_tapeout] Mode: {summary['mode']} ({summary['macro_count']} SRAM macros)")
    if summary.get("experimental_subset"):
        print(f"[stage_tapeout] WARNING: {summary['subset_warning']}")
    print(f"[stage_tapeout] Staged {summary['staged_file_count']} files -> {summary['out_dir']}")
    print(
        "[stage_tapeout] Isolated plugin verification: PASS "
        f"({', '.join(summary['plugin_verification']['required_steps'])})"
    )
    if not args.skip_compile:
        print("[stage_tapeout] iverilog simulation compile (tb + IHP SRAM models): PASS")
        print("[stage_tapeout] iverilog synthesis/blackbox compile (info.yaml source_files): PASS")
    print("[stage_tapeout] Next step on a Docker/LibreLane host:")
    print(
        f"  cd {summary['out_dir']} && PDK=ihp-sg13cmos5l python3 /path/to/tt/tt_tool.py "
        "--create-user-config --pdk ihp-sg13cmos5l && python3 /path/to/tt/tt_tool.py --harden --pdk ihp-sg13cmos5l"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
