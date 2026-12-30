"""
BRAAVOS v0.2 Multi-SRAM LibreLane Plugin (patched from librelane_plugin_sram_pdn.py).

Extends Tiny Tapeout SG13CMOS5L vertical Metal4 power stripes across 1–4+ IHP
SRAM macros using corridor-aware multi-SRAM allocation (`odb_stripes_v02.py`),
and runs OpenROAD IR-drop analysis against real GDS metal (`irdrop_lef_v02.py`).

Improvements vs. v0.1 librelane_plugin_sram_pdn.py:
  1. Invokes corridor-aware `odb_stripes_v02.py` (fixes stacked-SRAM pass-2
     stripe/via clobbering, per-instance column validation, rail-via guards).
  2. Exposes `EXTEND_STRIPES_SRAM_ALL_COLUMNS` config var for high-current 4-SRAM
     fallback (mutually exclusive with `EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER`).
  3. Passes `CHECK_LEFS_LIST` newline-delimited (whitespace-safe) to `irdrop_db_v02.tcl`.
  4. Validates macro LEF/GDS view presence explicitly before invoking KLayout.

To use with LibreLane, copy this file alongside `odb_stripes_v02.py`,
`irdrop_lef_v02.py`, and `irdrop_db_v02.tcl` into the repository root (or rename
to `librelane_plugin_sram_pdn.py` replacing v0.1).
"""
import os
import site
import subprocess
import sys
from decimal import Decimal

from librelane.common import get_script_dir
from librelane.config import Variable
from librelane.state import DesignFormat, State
from librelane.steps import Step, StepException
from librelane.steps.klayout import KLayoutStep
from librelane.steps.odb import OdbpyStep
from librelane.steps.openroad import IRDropReport, RepairDesignPostGRT

HERE = os.path.dirname(os.path.abspath(__file__))


def _resolve_helper(v02_name, fallback_name):
    p = os.path.join(HERE, v02_name)
    return p if os.path.exists(p) else os.path.join(HERE, fallback_name)


@Step.factory.register()
class ExtendPowerStripes(OdbpyStep):
    id = "Project.ExtendPowerStripes"
    name = "Extend Power Stripes Over Multi-SRAM Macros (v0.2)"

    config_vars = [
        Variable(
            "EXTEND_STRIPES_LAYER",
            str,
            "The tile's vertical single-layer PDN layer, which is also the layer of the IHP SRAM's power columns.",
            default="Metal4",
        ),
        Variable(
            "EXTEND_STRIPES_CLEARANCE",
            Decimal,
            "Spacing kept between a drawn stripe and the tile's signal pins on the stripe layer.",
            units="µm",
            default=Decimal("0.24"),
        ),
        Variable(
            "EXTEND_STRIPES_PIN_FACE_MARGIN",
            Decimal,
            "No rail via stack within this distance of a macro edge that carries pins; 0 leaves pdngen's stacks alone.",
            units="µm",
            default=Decimal("3"),
        ),
        Variable(
            "EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER",
            bool,
            "In each bit-cell array of an IHP SRAM, add a VPWR/VGND stripe pair on every other available pair position.",
            default=False,
        ),
        Variable(
            "EXTEND_STRIPES_SRAM_ALL_COLUMNS",
            bool,
            "Put a stripe on every legal supply column of an IHP SRAM (mutually exclusive with EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER).",
            default=False,
        ),
    ]

    def get_script_path(self):
        return _resolve_helper("odb_stripes_v02.py", "odb_stripes.py")

    def get_command(self):
        if self.config["EXTEND_STRIPES_SRAM_ALL_COLUMNS"] and self.config["EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER"]:
            raise StepException(
                "EXTEND_STRIPES_SRAM_ALL_COLUMNS and EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER are mutually exclusive"
            )
        cmd = super().get_command() + [
            "--layer", self.config["EXTEND_STRIPES_LAYER"],
            "--clearance", str(self.config["EXTEND_STRIPES_CLEARANCE"]),
            "--pin-face-margin", str(self.config["EXTEND_STRIPES_PIN_FACE_MARGIN"]),
        ]
        if self.config["EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER"]:
            cmd += ["--sram-array-every-other"]
        if self.config["EXTEND_STRIPES_SRAM_ALL_COLUMNS"]:
            cmd += ["--sram-all-columns"]
        return cmd


@Step.factory.register()
class IRDropReportRealMetal(IRDropReport):
    """
    OpenROAD.IRDropReport checking power stripes against real GDS Metal4 for all
    macros in `MACROS` (one check LEF generated per unique macro master cell).
    """

    id = "Project.IRDropReport"
    name = "IR Drop Report (Real Macro Metal, Multi-SRAM v0.2)"

    config_vars = IRDropReport.config_vars + [
        Variable("IRDROP_CHECK_LAYER", str, "The layer of the power stripes.", default="Metal4"),
        Variable("IRDROP_CHECK_GDS_LAYER", str, "GDS layer/datatype of IRDROP_CHECK_LAYER.", default="50/0"),
    ]

    def write_check_lef(self, cell, lef_in, gds, lef_out):
        launch = KLayoutStep.get_python_launch_info()
        script = _resolve_helper("irdrop_lef_v02.py", "irdrop_lef.py")
        result = subprocess.run(
            [*launch.args, script],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            encoding="utf8",
            env={
                **os.environ,
                "NIX_PYTHONPATH": ":".join(site.getsitepackages() + sys.path),
                "IRDROP_CELL": cell,
                "IRDROP_LEF_IN": str(lef_in),
                "IRDROP_GDS": str(gds),
                "IRDROP_LAYER": self.config["IRDROP_CHECK_LAYER"],
                "IRDROP_GDS_LAYER": self.config["IRDROP_CHECK_GDS_LAYER"],
                "IRDROP_LEF_OUT": lef_out,
            },
        )
        print(result.stdout)
        if result.returncode != 0 or not os.path.exists(lef_out):
            raise StepException(f"Could not write the check LEF of {cell}")

    def run(self, state_in, **kwargs):
        lefs = self.toolbox.filter_views(self.config, self.config["TECH_LEFS"])
        lefs += self.config["CELL_LEFS"]
        for cell, macro in (self.config["MACROS"] or {}).items():
            if not getattr(macro, "lef", None) or not getattr(macro, "gds", None):
                raise StepException(f"Macro {cell} must declare both lef and gds views for IRDropReportRealMetal")
            lef = os.path.join(self.step_dir, f"{cell}.check.lef")
            self.write_check_lef(cell, macro.lef[0], macro.gds[0], lef)
            lefs.append(lef)

        odb_out = os.path.join(self.step_dir, "check.odb")
        tcl_script = _resolve_helper("irdrop_db_v02.tcl", "irdrop_db.tcl")
        self.run_subprocess(
            [self.get_openroad_path(), "-exit", "-no_splash", tcl_script],
            log_to=os.path.join(self.step_dir, "check_db.log"),
            env={
                **os.environ,
                "CHECK_LEFS": " ".join(str(lef) for lef in lefs),
                "CHECK_LEFS_LIST": "\n".join(str(lef) for lef in lefs),
                "CHECK_DEF": str(state_in[DesignFormat.DEF]),
                "CHECK_ODB": odb_out,
            },
        )
        check_state = State(state_in, overrides={DesignFormat.ODB: odb_out}, metrics=state_in.metrics)
        return super().run(check_state, **kwargs)


@Step.factory.register()
class RepairSramSlewPostGRT(RepairDesignPostGRT):
    """
    Surgical post-ResizerTimingPostGRT SRAM input slew guard.

    1. Runs `odb_buffer_sram_inputs.py` on the post-resizer ODB to insert a
       local `sg13cmos5l_buf_4` right beside any active IHP SRAM functional
       input pin (A_DIN, A_ADDR, A_MEN, A_WEN, A_REN) not already privately
       driven by a nearby strong buffer.
    2. Runs `repair_sram_slew_postgrt.tcl` (legalizing the new buffers via
       `dpl.tcl`, re-running GRT + parasitic estimation, re-running
       `repair_design` at the standard 25% margin to catch any nets perturbed
       by `ResizerTimingPostGRT`/`UnbufferMove`, and writing updated views).
    """

    id = "Project.RepairSramSlewPostGRT"
    name = "Buffer SRAM Inputs & Repair Design (Post-Resizer)"

    config_vars = RepairDesignPostGRT.config_vars + [
        Variable(
            "SRAM_SLEW_BUFFER_CELL",
            str,
            "Buffer master cell inserted locally at weak or distant SRAM input pins.",
            default="sg13cmos5l_buf_4",
        ),
        Variable(
            "SRAM_SLEW_MAX_LOCAL_DIST_UM",
            Decimal,
            "Maximum driver-to-SRAM-pin Manhattan distance (µm) for an existing buf_4/8/16 to skip re-buffering.",
            units="µm",
            default=Decimal("50"),
        ),
    ]

    def get_script_path(self):
        return _resolve_helper("repair_sram_slew_postgrt.tcl", "repair_sram_slew_postgrt.tcl")

    def run(self, state_in, **kwargs):
        launch = OdbpyStep.get_launch_info()
        script = _resolve_helper("odb_buffer_sram_inputs.py", "odb_buffer_sram_inputs.py")
        buffered_odb = os.path.join(self.step_dir, "sram_buffered.odb")

        env = os.environ.copy()
        env["PYTHONPATH"] = ":".join(
            p for p in (env.get("PYTHONPATH", ""), os.path.join(get_script_dir(), "odbpy")) if p
        )
        if not launch.built_in_interpreter:
            env["NIX_PYTHONPATH"] = ":".join(site.getsitepackages() + sys.path)

        cmd = [
            *launch.args,
            script,
            "--buffer-cell",
            str(self.config["SRAM_SLEW_BUFFER_CELL"]),
            "--max-local-dist-um",
            str(self.config["SRAM_SLEW_MAX_LOCAL_DIST_UM"]),
            "--output-odb",
            buffered_odb,
            str(state_in[DesignFormat.ODB]),
        ]
        self.run_subprocess(
            cmd,
            log_to=os.path.join(self.step_dir, "buffer_sram_inputs.log"),
            env=env,
        )
        if not os.path.exists(buffered_odb):
            raise StepException("odb_buffer_sram_inputs.py did not produce sram_buffered.odb")

        buffered_state = State(
            state_in,
            overrides={DesignFormat.ODB: buffered_odb},
            metrics=state_in.metrics,
        )
        return super().run(buffered_state, **kwargs)

