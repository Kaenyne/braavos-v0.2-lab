#!/usr/bin/env python3
"""Targeted 5-second probe: does pulsing g_start[0] while t_running[0]==1 in Turbo [0,0,0,0]
leak a stale in-flight ID/EX instruction after restart? (braavos_v02_barrel_core.v:956,1089)"""
import os, shutil, subprocess, sys, tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
for p in (REPO / "v02/sw", REPO / "v02/spec"):
    sys.path.insert(0, str(p))
import rp2350_loader as L
import v02_defs as D
from v02_asm import V02Asm

if os.environ.get("PROBE_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles

    class Host:
        def __init__(self, dut):
            self.dut = dut
            self.ui = 1 << 6
            dut.ui_in.value = self.ui
        def _set(self, b, v):
            self.ui = (self.ui | (1 << b)) if v else (self.ui & ~(1 << b))
            self.dut.ui_in.value = self.ui
        async def xfer(self, data):
            out = []
            self._set(6, 0); await ClockCycles(self.dut.clk, 4)
            for byte in data:
                rx = 0
                for i in range(7, -1, -1):
                    self._set(5, (byte >> i) & 1); await ClockCycles(self.dut.clk, 4)
                    rx = (rx << 1) | ((int(self.dut.uo_out.value) >> 7) & 1)
                    self._set(7, 1); await ClockCycles(self.dut.clk, 4); self._set(7, 0)
                out.append(rx)
            await ClockCycles(self.dut.clk, 4); self._set(6, 1); await ClockCycles(self.dut.clk, 4)
            return out
        async def write(self, a, w): await self.xfer(L.encode_write_frame(a, w))
        async def read(self, a, n=1):
            r = L.decode_read_frame(await self.xfer(L.encode_read_frame(a, n)), n)
            return r[0] if n == 1 else r

    @cocotb.test()
    async def test_hot_restart_pipeline_leak(dut):
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        h = Host(dut)
        dut.ena.value = 1; dut.uio_ext_low.value = 0; dut.uio_ext_oe.value = 0; dut.uio_ext_val.value = 0
        dut.rst_n.value = 0; await ClockCycles(dut.clk, 6); dut.rst_n.value = 1; await ClockCycles(dut.clk, 4)

        # Program A at PC 0..3: sets Y=0x111 and spins setting Y=0x222 forever!
        # Program B at PC 8..9 (new start_pc after hot-restart): sets X=0x333, halts IMMEDIATELY (never touches Y!).
        # Before hot-restart, host sets T_PC_CFG start_pc=8, clears Y=0, then pulses G_CTRL=0x01 while T0 is STILL running PC 1..2!
        # If stale in-flight ID/EX insn `set_y 0x222` leaks past eff_start[0], Y will become 0x222 instead of 0x000 (or T0 will jump back to spin)!
        asm = V02Asm()
        asm.set_y(0x111)        # PC 0
        asm.label("spin")
        asm.set_y(0x222)        # PC 1 (will be in ID/EX when g_start[0] fires!)
        asm.jmp("spin")         # PC 2 (if stale jmp leaks past g_start[0], T0 redirects back to PC 1 and NEVER halts!!)
        while asm.pc < 8:
            asm.insn()
        asm.label("new_entry")  # PC 8
        asm.set_x(0x333)        # PC 8
        asm.halt()              # PC 9

        tdm_cfg, w0, w1 = D.pack_wheel([0, 0, 0, 0])
        await h.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await h.write(D.csr_addr(D.TDM_CFG), tdm_cfg)
        u16 = []
        for w in asm.assemble(): u16.extend([w & 0xFFFF, (w >> 16) & 0xFFFF])
        await h.write(D.code_addr_lo(0, 0), u16)
        await h.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await h.write(D.thr_csr(0, D.T_DIV), 0)
        await h.write(D.csr_addr(D.G_CTRL), 0x01)
        await ClockCycles(dut.clk, 20)

        # Change start_pc to 8, zero Y, and hot-restart T0 WITHOUT g_stop first!
        await h.write(D.thr_csr(0, D.T_PC_CFG), 8)
        await h.write(D.thr_csr(0, D.T_YREG), 0)
        await h.write(D.csr_addr(D.G_CTRL), 0x01)
        await ClockCycles(dut.clk, 40)

        ctrl = await h.read(D.thr_csr(0, D.T_CTRL))
        xreg = await h.read(D.thr_csr(0, D.T_XREG))
        yreg = await h.read(D.thr_csr(0, D.T_YREG))
        print(f"HOT_RESTART_PROBE: T_CTRL=0x{ctrl:04X} (running={ctrl&1}, halted={(ctrl>>1)&1}, pc={(ctrl>>8)&0x7F}), X=0x{xreg:04X} (exp 0x0333), Y=0x{yreg:04X} (exp 0x0000)")
else:
    d = Path(tempfile.mkdtemp())
    try:
        vvp = d / "p.vvp"
        srcs = [
            REPO / "test/sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v",
            REPO / "test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v",
            REPO / "src/braavos_host_spi.v", REPO / "src/braavos_fifo.v",
            REPO / "src/braavos_crc.v", REPO / "src/braavos_byte_engine.v", REPO / "src/sram_bb.v",
            REPO / "v02/rtl/braavos_v02_barrel_core.v", REPO / "v02/rtl/braavos_v02_pin_fe.v",
            REPO / "v02/rtl/braavos_v02_la_fuzzer.v", REPO / "v02/rtl/braavos_v02_dpll.v",
            REPO / "v02/rtl/ext1_pin_glitch_filter.v", REPO / "v02/rtl/ext2_thread_xbar_dma.v",
            REPO / "v02/rtl/ext3_tcam_auto_fuzzer.v", REPO / "v02/rtl/braavos_pair.v",
            REPO / "v02/rtl/braavos_v02_top.v", REPO / "v02/test/tb_v02.v",
        ]
        subprocess.run(["iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM", f"-I{REPO/'v02/rtl'}", "-s", "tb_v02", "-o", str(vvp), *map(str, srcs)], check=True)
        cc = lambda *a: subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()
        env = os.environ.copy()
        env.update({
            "PYGPI_PYTHON_BIN": cc("--python-bin"),
            "GPI_USERS": f"{cc('--libpython')};{cc('--pygpi-entry-point')}",
            "PROBE_COCOTB": "1", "COCOTB_TEST_MODULES": "probe_hot_restart", "COCOTB_TOPLEVEL": "tb_v02",
            "COCOTB_RESULTS_FILE": str(d / "r.xml"), "COCOTB_LOG_LEVEL": "WARNING", "PYTHONDONTWRITEBYTECODE": "1",
            "PYTHONPATH": f"{Path(__file__).resolve().parent}:{REPO/'v02/sw'}:{REPO/'v02/spec'}",
        })
        subprocess.run(["vvp", "-m", cc("--lib-entry", "vpi", "icarus"), str(vvp)], cwd=d, env=env, check=True)
    finally:
        shutil.rmtree(d, ignore_errors=True)
