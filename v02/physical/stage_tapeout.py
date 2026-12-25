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
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import List


V02_RTL_FILES: List[str] = [
    "braavos_v02_defs.vh",
    "braavos_v02_top.v",
    "braavos_v02_barrel_core.v",
    "braavos_v02_pin_fe.v",
    "braavos_v02_la_fuzzer.v",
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
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src

PROJECT_SOURCES = \\
\tbraavos_v02_top.v \\
\tbraavos_v02_barrel_core.v \\
\tbraavos_v02_pin_fe.v \\
\tbraavos_v02_la_fuzzer.v \\
\tbraavos_host_spi.v \\
\tbraavos_byte_engine.v \\
\tbraavos_crc.v \\
\tbraavos_fifo.v \\
\tsram_bb.v

# Behavioral model of the IHP SRAM macro (used for both RTL and gate-level simulation).
# -DSIM skips the blackbox stub in src/sram_bb.v.
SRAM_MODEL = \\
\t$(PWD)/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v \\
\t$(PWD)/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODEL)
COMPILE_ARGS += -g2005 -DFUNCTIONAL -DSIM

ifeq ($(WAVES),1)
COMPILE_ARGS += -DDUMP_FST
endif

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD = sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate-level simulation:
SIM_BUILD = sim_build/gl
COMPILE_ARGS += -DGL_TEST
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

COMPILE_ARGS += -I$(SRC_DIR)
VERILOG_SOURCES += $(PWD)/tb.v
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

  tt_um_lucasew0_braavos_v02 user_project (
`ifdef USE_POWER_PINS
      .VPWR   (1'b1),
      .VGND   (1'b0),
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


def render_docs_info(mode: str) -> str:
    sram_desc = (
        "4× IHP 512×16 SRAM macros (512×32 dual-SRAM VLIW code store, 512×16 Byte-Engine SRAM, and 512×16 RLE Logic Analyzer SRAM)"
        if mode == "4sram"
        else "3× IHP 512×16 SRAM macros (512×32 dual-SRAM VLIW code store and shared 512×16 Byte-Engine / RLE LA SRAM)"
    )
    return f"""## How it works

BRAAVOS v0.2 Hybrid is a 60 MHz reprogrammable multi-protocol emulator and hardware analysis engine targeting Tiny Tapeout `ttihp27a` (IHP `sg13cmos5l`, 8×4 tiles) with {sram_desc}.

Its architecture combines three cooperating planes:
- **4-Thread Barrel-Threaded 32-bit VLIW Core (`braavos_v02_barrel_core`):** 4-stage pipeline (`IF -> ID -> EX -> WB`) driven by a programmable 8-entry TDM schedule wheel (`[0,1,2,3]` at 15 MHz/thread, `[0,1,2]` at 20 MHz for simultaneous full-duplex 10BASE-T Ethernet, `[0,1,0,2]` asymmetric, or `[0,0,0,0]` 60 MHz Turbo). Supports zero-overhead hardware `RPT` loops, dynamic per-instruction push-pull/open-drain `OE` turnaround, hardware open-drain enforcement (`!(oe & out)`), and per-thread 4×16 TX/RX FIFOs.
- **60 MHz Pin Front-End (`braavos_v02_pin_fe`):** Programmable 16-lane crossbar, 4× 4-input LUT Pin-CLC blocks with saturating 7-bit sustain filters and 1-cycle thread traps, a 6-rule Wildcard TCAM Reflex Accelerator delivering 1-cycle (16.7 ns) pin overrides and thread traps independent of the TDM wheel, and a 24-bit 60 MHz hardware timestamp counter with event capture.
- **RLE Logic Analyzer, Deterministic Glitch Fuzzer & Byte-Engine (`braavos_v02_la_fuzzer`, `braavos_byte_engine`, `braavos_crc`):** On-chip 8-ch/4-ch run-length-encoded logic analyzer, cycle-accurate 1-cycle (16.7 ns) glitch injector, dual CRC-16/CRC-32 engines, and a 16-bit framing Byte-Engine.

## How to test

Connect the RP2350 host via SPI Mode 0 on `ui[7]` (`HOST_SCK`), `ui[6]` (`HOST_CS_N`), `ui[5]` (`HOST_MOSI`), and `uo[7]` (`HOST_MISO`), with `SCK <= clk/8`.
- Write words: `0x02 <addrH> <addrL> <dataH> <dataL> ...`
- Read words: `0x03 <addrH> <addrL> 0x00 <dummy...>`
- Reading `G_ID` (`0x8081`) returns `0xC402` (BRAAVOS v0.2 Hybrid).
- Load 32-bit VLIW thread programs into `0x4000..0x43FF`, Byte-Engine code into `0x0000..0x01FF`, configure TDM/PINSEL/CLC/TCAM/LA CSRs at `0x8000..0x80FF`, and start threads via `G_CTRL` (`0x8080`).

Run the self-contained cocotb verification suite with `make -C test`.

## External hardware

None required for push-pull protocols (SPI, UART, ARM SWD, WS2812B, 10BASE-T digital TX/RX testbench). Open-drain buses (I2C, 1-Wire) require external pull-up resistors on the used `uio` pins; physical CAN, USB, or Ethernet wire links require an external transceiver/magnetics Pmod.
"""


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


def stage_submission(repo_root: Path, mode: str, out_dir: Path, validate_compile: bool = True) -> dict:
    phys_dir = repo_root / "v02" / "physical"
    rtl_dir = repo_root / "v02" / "rtl"
    v01_src = repo_root / "src"
    sw_dir = repo_root / "v02" / "sw"
    v02_test = repo_root / "v02" / "test"
    sram_model_src = repo_root / "test" / "sram_model"

    if out_dir.exists():
        shutil.rmtree(out_dir)

    src_out = out_dir / "src"
    test_out = out_dir / "test"
    sram_out = test_out / "sram_model"
    docs_out = out_dir / "docs"
    for d in (src_out, test_out, sram_out, docs_out):
        d.mkdir(parents=True, exist_ok=True)

    staged_files: List[str] = []

    def copy_file(src: Path, dst: Path) -> None:
        if not src.exists():
            raise FileNotFoundError(f"Required source file missing: {src}")
        shutil.copy2(src, dst)
        staged_files.append(str(dst.relative_to(out_dir)))

    # 1. Tiny Tapeout manifest: info.yaml
    info_text = (phys_dir / "info_v02.yaml").read_text(encoding="utf-8")
    if mode == "3sram":
        info_text = info_text.replace("4x 512x16 SRAM", "3x 512x16 SRAM (compact fallback)")
    (out_dir / "info.yaml").write_text(info_text, encoding="utf-8")
    staged_files.append("info.yaml")

    # 2. Verilog RTL sources + header in src/
    for fname in V02_RTL_FILES:
        copy_file(rtl_dir / fname, src_out / fname)
    for fname in V01_REUSED_SRC_FILES:
        copy_file(v01_src / fname, src_out / fname)

    # 3. LibreLane config.json & pdn_cfg.tcl in src/
    cfg_src = phys_dir / (f"config_{mode}.json")
    cfg_data = json.loads(cfg_src.read_text(encoding="utf-8"))
    cfg_data["PDN_CFG"] = "dir::pdn_cfg.tcl"
    (src_out / "config.json").write_text(json.dumps(cfg_data, indent=2) + "\n", encoding="utf-8")
    staged_files.append("src/config.json")

    copy_file(phys_dir / "pdn_cfg_v02.tcl", src_out / "pdn_cfg.tcl")

    # 4. Patched multi-SRAM LibreLane PDN & IR-Drop plugin stack in submission root
    copy_file(phys_dir / "librelane_plugin_sram_pdn_v02.py", out_dir / "librelane_plugin_sram_pdn.py")
    copy_file(phys_dir / "odb_stripes_v02.py", out_dir / "odb_stripes.py")
    copy_file(phys_dir / "irdrop_lef_v02.py", out_dir / "irdrop_lef.py")
    copy_file(phys_dir / "irdrop_db_v02.tcl", out_dir / "irdrop_db.tcl")

    # 5. Documentation: docs/info.md
    (docs_out / "info.md").write_text(render_docs_info(mode), encoding="utf-8")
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

    for sm in SRAM_MODEL_FILES:
        copy_file(sram_model_src / sm, sram_out / sm)

    # 7. Structural & manifest checks
    for vf in PROJECT_VERILOG_SOURCES:
        assert (src_out / vf).exists(), f"Missing staged source_file: src/{vf}"
        assert f'"{vf}"' in info_text, f"info.yaml missing source_file entry: {vf}"
    assert (src_out / "pdn_cfg.tcl").exists(), "Missing staged src/pdn_cfg.tcl"
    assert cfg_data["PDN_CFG"] == "dir::pdn_cfg.tcl"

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
                raise RuntimeError(f"iverilog -Wall blackbox compile FAILED/WARNED:\n{p_bb.stderr}\n{p_bb.stdout}")
            compile_results["iverilog_blackbox"] = {
                "ok": True,
                "warnings": p_bb.stderr.strip(),
            }

    return {
        "mode": mode,
        "out_dir": str(out_dir),
        "macro_count": len(cfg_data["MACROS"]["RM_IHPSG13_1P_512x16_c2_bm_bist"]["instances"]),
        "staged_file_count": len(staged_files),
        "staged_files": sorted(staged_files),
        "compile_validation": compile_results,
    }


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Stage a self-contained Tiny Tapeout ttihp27a submission for BRAAVOS v0.2 Hybrid."
    )
    ap.add_argument(
        "--mode",
        choices=("4sram", "3sram"),
        required=True,
        help="Floorplan & SRAM configuration to stage (4sram primary or 3sram fallback).",
    )
    ap.add_argument(
        "--out",
        type=Path,
        required=True,
        help="Output directory for the staged Tiny Tapeout submission (created/replaced cleanly).",
    )
    ap.add_argument(
        "--skip-compile",
        action="store_true",
        help="Skip iverilog compilation check on the staged submission.",
    )
    args = ap.parse_args()

    repo_root = Path(__file__).resolve().parents[2]
    summary = stage_submission(
        repo_root=repo_root,
        mode=args.mode,
        out_dir=args.out.resolve(),
        validate_compile=not args.skip_compile,
    )
    print(f"[stage_tapeout] Mode: {summary['mode']} ({summary['macro_count']} SRAM macros)")
    print(f"[stage_tapeout] Staged {summary['staged_file_count']} files -> {summary['out_dir']}")
    if not args.skip_compile:
        print("[stage_tapeout] iverilog simulation compile (tb + IHP SRAM models): PASS")
        print("[stage_tapeout] iverilog synthesis/blackbox compile (info.yaml source_files): PASS")
    print("[stage_tapeout] Next step on a Docker/LibreLane host:")
    print(f"  cd {summary['out_dir']} && PDK=ihp-sg13cmos5l python3 /path/to/tt/tt_tool.py --create-user-config --pdk ihp-sg13cmos5l && python3 /path/to/tt/tt_tool.py --harden --pdk ihp-sg13cmos5l")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
