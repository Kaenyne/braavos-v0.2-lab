"""
BRAAVOS v0.2 Hybrid — Targeted Regression & Mutation-Killer Suite (`test_v02_mutkill.py`).

Closes all verification blind spots in `v02/test/test_v02.py` across:
  - `braavos_v02_barrel_core.v`:
      * Open-drain `od_mask` output clamp (`!(oe & out)`) & OE polarity
      * Upper TDM wheel entries (slots 4..7 in `TDM_WHEEL1`) & reset `wheel_en`
      * Zero-overhead `RPT` with dynamic `X` register count (`count=0`)
      * `FLOW_JNZ_X`, `FLOW_JNZ_Y`, `RX_ARB_CHK`, `FLOW_WAIT_60`
      * Hardware trap clearing active `t_rpt_en`
  - `braavos_v02_pin_fe.v`:
      * Asymmetric Pin-CLC LUT4 indexing (`i0 & ~i1`), sustain glitch rejection
        (1-cycle pulse rejected when `sustain=3`), `CLC_CHAIN0` chaining, & `CLC_STAT` W1C
      * Wildcard TCAM Rule 0 > Rule 1 priority tie-break, 1-cycle pulse override
        (`hold=0`), & `act_clr_hold` override release
      * 24-bit timer synchronous `tmr_rst` & `fe_uo_proto` idle-high default
  - `braavos_v02_la_fuzzer.v`:
      * RLE max-count flush in 8-ch mode (`>256` identical clocks -> 2 RLE words)
        and 4-ch mode (`>256` identical clocks -> 1 RLE word with `cnt > 255`)
      * LA pattern trigger (`trig_en=1, trig_clc=0`), Pin-CLC/TCAM hardware trigger
        (`trig_en=1, trig_clc=1`), 512-word full stop (`la_full=1, la_wptr=512`),
        and `la_wrap=1` ring-buffer wraparound
      * Glitch Fuzzer exact delay cycle check (`zero_idx == glitch_delay`),
        24-bit timer-match trigger (`use_tmr=1`), `FUZZ_INVERT`, and `FUZZ_FORCE_Z`
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
for _p in (str(_SW_DIR), str(_SPEC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class FastHost:
    """Fast Bit-banged Host SPI Master (half=2 clocks -> 2.5x faster than half=5)."""

    def __init__(self, dut, half: int = 5):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def _set(self, bit: int, val: int):
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data):
        clk = self.dut.clk
        out = []
        self._set(CSN, 0)
        await ClockCycles(clk, self.half)
        for byte in data:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (byte >> i) & 1)
                await ClockCycles(clk, self.half)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 1)
                await ClockCycles(clk, self.half)
                self._set(SCK, 0)
            out.append(rx)
        await ClockCycles(clk, self.half)
        self._set(CSN, 1)
        await ClockCycles(clk, self.half)
        return out

    async def write(self, addr: int, words):
        if isinstance(words, int):
            words = [words]
        data = [0x02, (addr >> 8) & 0xFF, addr & 0xFF]
        for w in words:
            data += [(w >> 8) & 0xFF, w & 0xFF]
        await self.xfer(data)

    async def read(self, addr: int, n: int = 1):
        rx = await self.xfer([0x03, (addr >> 8) & 0xFF, addr & 0xFF, 0x00] + [0x00] * (2 * n))
        d = rx[4:]
        words = [(d[2 * i] << 8) | d[2 * i + 1] for i in range(n)]
        return words[0] if n == 1 else words

    async def load_program(self, tid: int, asm: V02Asm, origin: int = 0):
        await self.write(D.code_addr_lo(tid, origin), asm.to_u16_words())

    async def set_wheel(self, slots):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)


async def reset_dut(dut) -> FastHost:
    cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 3)
    return FastHost(dut)


# =============================================================================
# MK1: Barrel Core Corner Features (OD guard, Wheel1 slot 4, RPT-X, JNZ X/Y,
#      RX_ARB_CHK, FLOW_WAIT_60, Trap clears RPT, Reset wheel_en)
# =============================================================================
@cocotb.test()
async def test_mk01_core_od_wheel_rpt_flow_arb(dut):
    host = await reset_dut(dut)

    # 1. Verify reset default wheel_en == 1 BEFORE writing TDM_CFG!
    tdm_rst = await host.read(D.csr_addr(D.TDM_CFG))
    assert (tdm_rst & (1 << 3)) != 0, f"wheel_en should default to 1 after reset, got 0x{tdm_rst:04X}"

    # 2. Verify hardware open-drain enforcement (od_mask=4'hF):
    #    - out=1, oe=1 -> pin MUST have uio_out=0, uio_oe=0 (released, never drives high!)
    #    - out=0, oe=1 -> pin MUST have uio_out=0, uio_oe=1 (drives low!)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.thr_csr(0, D.T_LANECFG), (0x1 << 8) | (0x1 << 4) | 0xF)  # od=F, out=1, oe=1
    await ClockCycles(dut.clk, 4)
    assert (int(dut.uio_out.value) & 1) == 0, "OD mode drove uio_out=1!"
    assert (int(dut.uio_oe.value) & 1) == 0, "OD mode asserted uio_oe=1 when logical out=1!"

    await host.write(D.thr_csr(0, D.T_LANECFG), (0x1 << 8) | (0x0 << 4) | 0xF)  # od=F, out=0, oe=1
    await ClockCycles(dut.clk, 4)
    assert (int(dut.uio_out.value) & 1) == 0, "OD mode drove uio_out=1 when out=0!"
    assert (int(dut.uio_oe.value) & 1) == 1, "OD mode failed to pull low (uio_oe=1) when out=0!"

    # 3. Verify 6-slot TDM wheel using upper slot 4 in TDM_WHEEL1: [None, None, None, None, 2, None]
    #    Only slot 4 maps to Thread 2! If slot 4 mux falls back to wheel0[2:0] (None), T2 never runs!
    await host.set_wheel([None, None, None, None, 2, None])
    p_w4 = V02Asm()
    p_w4.set_x(42)
    p_w4.halt()
    await host.load_program(2, p_w4)
    await host.write(D.thr_csr(2, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(2, D.T_XREG), 0)
    await host.write(D.csr_addr(D.G_CTRL), 1 << 2)
    await ClockCycles(dut.clk, 40)
    assert await host.read(D.thr_csr(2, D.T_XREG)) == 42, "Slot 4 in TDM_WHEEL1 did not schedule Thread 2!"

    # 4. Verify RPT with dynamic X count (count=0), FLOW_JNZ_X, FLOW_JNZ_Y, RX_ARB_CHK, & FLOW_WAIT_60!
    await host.set_wheel([0, 1, 2, 3])
    # Route T0 lane0 -> uio[0], T0 lane0 input <- uio[0]; force external uio[0] LOW so driving C1 triggers ARB collision!
    await host.write(D.thr_csr(0, D.T_LANECFG), 0x0000)  # push-pull, init out=0, oe=0
    await host.write(D.thr_csr(0, D.T_LANEIN0), 0)       # lane0_in = uio[0]
    await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8))
    dut.uio_ext_low.value = 1 << 0  # external pulls uio[0] LOW while T0 sets t_out[0]=1 (oe=0) -> lin[0]=0 != out[0]=1!

    p_core = V02Asm()
    # Dynamic RPT using X=5 -> executes TX_TSR 5 times (from 8-bit pull -> tx_cnt drops 8 -> 3!)
    p_core.insn(tx="PULL")               # tx_cnt = 8 (txdata = 0xFF)
    p_core.set_x(5)
    p_core.rpt(body_len=1, count=0)      # count=0 => use X[6:0] = 5! (mutant count=0 executes only 1x -> tx_cnt=7!)
    p_core.insn(tx="TSR")                # 5 shifts -> tx_cnt == 3, lane0_out == 1!
    # Check RX_ARB_CHK: t_out[0]==1, uio[0]==0 -> flag_arb MUST become 1!
    p_core.insn(rx="ARB_CHK")
    p_core.jflag("ARB", "arb_ok")
    p_core.set_x(999)                    # should be skipped if ARB worked!
    p_core.halt()
    p_core.label("arb_ok")
    # Test JNZ_X (X=3 -> loops 3 times, decrements X to 0)
    p_core.set_x(3)
    p_core.label("lx")
    p_core.jnz_x("lx", tx="L2_1")
    # Test JNZ_Y (Y=4 -> loops 4 times, decrements Y to 0)
    p_core.set_y(4)
    p_core.label("ly")
    p_core.jnz_y("ly")
    # Test FLOW_WAIT_60(60 cycles): must stall >= 60 cycles!
    p_core.wait60(60)
    p_core.set_x(0x123)
    p_core.halt()

    await host.load_program(0, p_core)
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(0, D.T_TXDATA), 0x00FF)
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)

    # Wait for T0 to halt
    for _ in range(80):
        st = await host.read(D.thr_csr(0, D.T_CTRL))
        if (st & 0x3) == 0x2:
            break
        await ClockCycles(dut.clk, 10)
    assert (st & 0x3) == 0x2, f"T0 did not halt cleanly: T_CTRL=0x{st:04X}"
    x_got = await host.read(D.thr_csr(0, D.T_XREG))
    y_got = await host.read(D.thr_csr(0, D.T_YREG))
    tstat = await host.read(D.thr_csr(0, D.T_STATUS))
    tx_cnt_got = tstat & 0x1F
    assert tx_cnt_got == 3, f"Dynamic RPT-X (X=5) did not shift 5 bits! tx_cnt={tx_cnt_got} (expected 3)"
    assert x_got == 0x123, f"Dynamic RPT-X / ARB_CHK / JNZ_X failed: X=0x{x_got:04X}"
    assert y_got == 0, f"JNZ_Y failed to decrement Y to 0: Y={y_got}"
    assert (tstat & (1 << 13)) != 0, f"flag_arb not set: T_STATUS=0x{tstat:04X}"

    # Verify FLOW_WAIT_60 actually stalled (fast sub-test with 160-cycle WAIT_60 vs live t_running!)
    p_w60 = V02Asm()
    p_w60.wait60(160)
    p_w60.halt()
    await host.load_program(0, p_w60)
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 50)
    assert (int(dut.user_project.t_running.value) & 1) == 1, "FLOW_WAIT_60(160) exited before 50 cycles!"
    await ClockCycles(dut.clk, 150)
    assert (int(dut.user_project.t_running.value) & 1) == 0, "FLOW_WAIT_60(160) failed to finish after 200 cycles!"

    # 5. Verify 1-cycle hardware trap clears active `t_rpt_en` (WITHOUT relying on FLOW_HALT)!
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 1 << 4
    dut.uio_ext_val.value = 0
    # CLC0 fires when uio[4]==1 (sustain=1)
    lut_i0 = D.make_lut4(lambda i0, i1, i2, i3: i0 == 1)
    await host.write(D.clc_csr(0, 0), [lut_i0, D.CLC_UIO4, 1 | (1 << 1)])

    p_tr = V02Asm()
    p_tr.rpt(body_len=1, count=100)       # PC=0: active RPT loop with 99 remaining iters
    p_tr.insn(tx="NOP")                   # PC=1: RPT body
    p_tr.label("trap_entry")
    p_tr.set_x(0x77)                      # PC=2: trap handler sets X=0x77
    p_tr.wait("PIN_0", 0)                 # PC=3: stall (uio[0]=1 -> stays here without clearing t_rpt_en!)
    trap_pc = p_tr.labels["trap_entry"]
    await host.load_program(0, p_tr)
    await host.write(D.thr_csr(0, D.T_PC_CFG), (trap_pc << 8) | 0)
    await host.write(D.thr_csr(0, D.T_LANECFG), (0x1 << 12))  # trap_clc_mask = CLC0
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 20)
    # Trigger CLC0 while T0 is mid-RPT!
    dut.uio_ext_val.value = 1 << 4
    await ClockCycles(dut.clk, 20)
    dut.uio_ext_val.value = 0
    tstat2 = await host.read(D.thr_csr(0, D.T_STATUS))
    assert (tstat2 & (1 << 10)) == 0, f"Trap failed to clear t_rpt_en! T_STATUS=0x{tstat2:04X}"
    assert await host.read(D.thr_csr(0, D.T_XREG)) == 0x77
    await host.write(D.csr_addr(D.G_CTRL), 1 << 4)  # stop T0 cleanly


# =============================================================================
# MK2: Pin Front-End (Asymmetric CLC LUT4, Sustain Glitch Rejection, CLC_CHAIN0,
#      CLC_STAT W1C, TCAM Priority 0>1, Pulse Override, clr_hold, tmr_rst, uo idle)
# =============================================================================
@cocotb.test()
async def test_mk02_pin_fe_clc_tcam_timer_uo(dut):
    host = await reset_dut(dut)

    # 1. Verify output-only pin uo_proto[0] idles HIGH when PINSEL enabled & lane OE=0!
    await host.write(D.thr_csr(0, D.T_LANECFG), 0x0000)  # oe=0
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 0, 0))  # uo_proto[0] enabled
    await ClockCycles(dut.clk, 4)
    assert (int(dut.uo_out.value) & 1) == 1, f"uo_proto[0] should idle HIGH when enabled & OE=0, uo=0x{int(dut.uo_out.value):02X}"

    # 2. Asymmetric Pin-CLC0 LUT4: (i0 == 1) & (i1 == 0) with i0=uio[2], i1=uio[3], sustain=3!
    #    Kills FE_CLC_LUT_IDX (swapping s0/s1 breaks i0 & ~i1) AND FE_CLC_SUSTAIN_OFF (1-cycle glitch must NOT fire)!
    lut_asym = D.make_lut4(lambda i0, i1, i2, i3: (i0 == 1) and (i1 == 0))
    in_asym = (D.CLC_UIO2 << 0) | (D.CLC_UIO3 << 4) | (D.CLC_CONST1 << 8) | (D.CLC_CONST1 << 12)
    await host.write(D.clc_csr(0, 0), [lut_asym, in_asym, 1 | (3 << 1)])  # en=1, sustain=3

    # Also chain CLC1 from CLC0 (`CLC_CHAIN0`): CLC1 = (i0 == 1), sustain=1 -> kills FE_CLC_CHAIN0_OFF!
    lut_pass = D.make_lut4(lambda i0, i1, i2, i3: i0 == 1)
    await host.write(D.clc_csr(1, 0), [lut_pass, D.CLC_CHAIN0, 1 | (1 << 1)])

    dut.uio_ext_oe.value = (1 << 2) | (1 << 3)
    dut.uio_ext_val.value = 0  # uio[2]=0, uio[3]=0 -> raw=0
    await ClockCycles(dut.clk, 6)
    # Clear any sticky latches
    await host.write(D.csr_addr(D.CLC_STAT), 0x00F0)
    assert (await host.read(D.csr_addr(D.CLC_STAT)) & 0xF0) == 0, "CLC_STAT W1C failed to clear latched bits!"

    # Drive 1-cycle glitch of uio[2]=1, uio[3]=0 -> MUST be rejected by sustain=3!
    dut.uio_ext_val.value = 1 << 2
    await ClockCycles(dut.clk, 1)
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 6)
    st_glitch = await host.read(D.csr_addr(D.CLC_STAT))
    assert (st_glitch & 0x11) == 0, f"CLC0 sustain=3 failed to reject 1-cycle glitch! CLC_STAT=0x{st_glitch:04X}"

    # Now drive sustained uio[2]=1, uio[3]=0 for 8 cycles -> CLC0 MUST fire AND chain into CLC1!
    dut.uio_ext_val.value = 1 << 2
    await ClockCycles(dut.clk, 8)
    st_hit = await host.read(D.csr_addr(D.CLC_STAT))
    assert (st_hit & 0x11) == 0x11, f"Asymmetric CLC0 (i0 & ~i1) failed to fire! CLC_STAT=0x{st_hit:04X}"
    assert (st_hit & 0x22) == 0x22, f"CLC1 chained from CLC_CHAIN0 failed to fire! CLC_STAT=0x{st_hit:04X}"
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 6)

    # Verify CLC_STAT W1C clears latched bits [7:4]
    await host.write(D.csr_addr(D.CLC_STAT), 0x0030)
    st_clr = await host.read(D.csr_addr(D.CLC_STAT))
    assert (st_clr & 0x30) == 0, f"CLC_STAT W1C did not clear bits 5:4! CLC_STAT=0x{st_clr:04X}"

    # 3. Wildcard TCAM: Priority Rule 0 > Rule 1 + Pulse override (hold=0) + act_clr_hold!
    #    Both Rule 0 and Rule 1 match uio[5]==1 in state 0:
    #      - Rule 0 (higher prio): PULSE (hold=0) uio[7] out=1, oe=1, next_state=1
    #      - Rule 1 (lower prio):  HOLD  (hold=1) uio[7] out=0, oe=1, next_state=2
    #    Rule 2: state==1, uio[5]==0 -> HOLD uio[7] out=0, oe=1, next_state=2
    #    Rule 3: state==2, uio[5]==1 -> clr_hold on uio[7], next_state=3
    dut.uio_ext_oe.value = 1 << 5
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 4)

    r0_val, r0_mask = (0 << 12) | (1 << 5), (3 << 12) | (1 << 5)
    r0_act = D.pack_tcam_act(pin=7, drv_en=1, out_val=1, oe_val=1, hold=0, next_state=1, upd_state=1, en=1)
    r1_act = D.pack_tcam_act(pin=7, drv_en=1, out_val=0, oe_val=1, hold=1, next_state=2, upd_state=1, en=1)
    r2_val, r2_mask = (1 << 12) | (0 << 5), (3 << 12) | (1 << 5)
    r2_act = D.pack_tcam_act(pin=7, drv_en=1, out_val=0, oe_val=1, hold=1, next_state=2, upd_state=1, en=1)
    r3_val, r3_mask = (2 << 12) | (1 << 5), (3 << 12) | (1 << 5)
    r3_act = D.pack_tcam_act(pin=7, drv_en=0, clr_hold=1, next_state=3, upd_state=1, en=1)

    await host.write(D.tcam_csr(0, 0), [r0_val, r0_mask, r0_act])
    await host.write(D.tcam_csr(1, 0), [r0_val, r0_mask, r1_act])
    await host.write(D.tcam_csr(2, 0), [r2_val, r2_mask, r2_act])
    await host.write(D.tcam_csr(3, 0), [r3_val, r3_mask, r3_act])
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1, state=0, clr_ovr=1, clr_stat=1

    # Assert uio[5]=1 -> Rule 0 MUST win over Rule 1 and emit a 1-cycle PULSE (out=1, oe=1) on uio[7]!
    pulse_seen = False

    async def watch_pulse():
        nonlocal pulse_seen
        for _ in range(10):
            await RisingEdge(dut.clk)
            if ((int(dut.uio_oe.value) >> 7) & 1) == 1 and ((int(dut.uio_out.value) >> 7) & 1) == 1:
                pulse_seen = True
                break

    wt = cocotb.start_soon(watch_pulse())
    dut.uio_ext_val.value = 1 << 5
    await wt
    assert pulse_seen, "TCAM Rule 0 1-cycle pulse override (hold=0) did not fire (or Rule 1 stole priority)!"
    await ClockCycles(dut.clk, 2)
    # Pulse must auto-clear to oe=0!
    assert ((int(dut.uio_oe.value) >> 7) & 1) == 0, "TCAM pulse override did not auto-clear!"
    tstat = await host.read(D.csr_addr(D.TCAM_STAT))
    assert (tstat & 0x3) == 0x1, f"Rule 0 should have priority over Rule 1! TCAM_STAT=0x{tstat:04X}"
    assert ((tstat >> 14) & 3) == 1, f"Expected tcam_state==1 from Rule 0, got {(tstat >> 14) & 3}"

    # Drop uio[5]=0 -> Rule 2 latches HOLD (oe=1, out=0) on uio[7] & enters state 2
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 6)
    assert ((int(dut.uio_oe.value) >> 7) & 1) == 1, "TCAM Rule 2 hold override not active!"

    # Raise uio[5]=1 -> Rule 3 executes act_clr_hold, releasing uio[7] (oe=0) & entering state 3!
    dut.uio_ext_val.value = 1 << 5
    await ClockCycles(dut.clk, 6)
    assert ((int(dut.uio_oe.value) >> 7) & 1) == 0, "TCAM Rule 3 act_clr_hold failed to release override!"

    # 4. Verify 24-bit timer synchronous reset (`G_CTRL[11] = tmr_rst`)!
    await ClockCycles(dut.clk, 200)
    t_before = await host.read(D.csr_addr(D.TMR_LO))
    assert t_before > 200
    await host.write(D.csr_addr(D.G_CTRL), 1 << 11)  # tmr_rst pulse!
    t_after = await host.read(D.csr_addr(D.TMR_LO))
    assert t_after < t_before, f"tmr_rst did not reset 24-bit timer: before={t_before}, after={t_after}"


# =============================================================================
# MK3: RLE Logic Analyzer (8-ch & 4-ch max-count flush, Pattern Trigger,
#      CLC Trigger, 512-word Full Stop, Wrap Ring Buffer) + Glitch Fuzzer
#      (Exact Delay Cycle, Timer-Match Trigger, FUZZ_INVERT, FUZZ_FORCE_Z)
# =============================================================================
@cocotb.test()
async def test_mk03_la_and_glitch_fuzzer_corners(dut):
    host = await reset_dut(dut)
    dut.uio_ext_oe.value = 0xFF
    dut.uio_ext_val.value = 0x11

    # 1. 8-ch RLE max-count flush (>256 identical clocks MUST emit >=2 RLE words, never overflow!)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0001)  # arm=1, 8-ch, immediate
    await ClockCycles(dut.clk, 300)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)  # stop & flush
    la_st = await host.read(D.csr_addr(D.LA_STAT))
    wptr = la_st & 0x3FF
    cyc_lo = await host.read(D.csr_addr(D.LA_CYC_LO))
    assert wptr >= 2, f"8-ch RLE failed to flush at cur_cnt==255! wptr={wptr}, cyc={cyc_lo}"
    words = await host.read(D.LA_SRAM_BASE, n=wptr)
    decoded_len = sum(((w >> 8) & 0xFF) + 1 for w in words)
    assert decoded_len == cyc_lo, f"8-ch RLE max-count overflow! decoded={decoded_len} != cyc={cyc_lo}"

    # 2. 4-ch RLE 12-bit run counter (>256 identical clocks MUST fit in 1 RLE word with cnt > 255!)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0005)  # arm=1, mode_4ch=1, immediate
    await ClockCycles(dut.clk, 300)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)  # stop & flush
    la_st4 = await host.read(D.csr_addr(D.LA_STAT))
    wptr4 = la_st4 & 0x3FF
    assert wptr4 == 1, f"4-ch RLE (12-bit max_cnt=4095) should compress ~300 clks into 1 word, got wptr={wptr4}"

    # 3. LA Pattern Trigger (`trig_en=1, trig_clc=0`)
    dut.uio_ext_val.value = 0x00
    await host.write(D.csr_addr(D.LA_TRIG), (0xFF << 8) | 0xA5)  # mask=0xFF, val=0xA5
    await host.write(D.csr_addr(D.LA_CTRL), 0x0009)  # arm=1, trig_en=1, trig_clc=0
    await ClockCycles(dut.clk, 12)
    assert (await host.read(D.csr_addr(D.LA_STAT)) & (1 << 10)) != 0, "LA triggered early before 0xA5!"
    dut.uio_ext_val.value = 0xA5
    await ClockCycles(dut.clk, 10)
    st_pat = await host.read(D.csr_addr(D.LA_STAT))
    assert (st_pat & (1 << 11)) != 0, f"LA pattern trigger 0xA5 failed to fire! LA_STAT=0x{st_pat:04X}"
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)

    # 4. LA Hardware CLC Trigger (`trig_en=1, trig_clc=1`)
    dut.uio_ext_val.value = 0x00
    lut_b0 = D.make_lut4(lambda i0, i1, i2, i3: i0 == 1)
    await host.write(D.clc_csr(0, 0), [lut_b0, D.CLC_UIO0, 1 | (1 << 1)])
    await host.write(D.csr_addr(D.LA_CTRL), 0x0019)  # arm=1, trig_en=1, trig_clc=1
    await ClockCycles(dut.clk, 10)
    assert (await host.read(D.csr_addr(D.LA_STAT)) & (1 << 10)) != 0, "LA CLC-trigger fired before CLC!"
    dut.uio_ext_val.value = 0x01
    await ClockCycles(dut.clk, 8)
    st_clc = await host.read(D.csr_addr(D.LA_STAT))
    assert (st_clc & (1 << 11)) != 0, f"LA CLC hardware trigger failed! LA_STAT=0x{st_clc:04X}"
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)
    await host.write(D.clc_csr(0, 2), 0)  # disable CLC0

    # 5. LA 512-word Full Stop (`la_wrap=0`) AND Wrap Ring Buffer (`la_wrap=1`)!
    async def toggle_every_cycle(n: int):
        for k in range(n):
            dut.uio_ext_val.value = (k & 1)
            await RisingEdge(dut.clk)

    # 5a: Non-wrap -> MUST stop cleanly at wptr==512, full==1, running==0, done==1
    await host.write(D.csr_addr(D.LA_CTRL), 0x0001)  # arm=1, wrap=0
    await toggle_every_cycle(540)
    st_full = await host.read(D.csr_addr(D.LA_STAT))
    assert (st_full & 0x3FF) == 512, f"Expected LA full wptr==512, got {st_full & 0x3FF}"
    assert (st_full & (1 << 12)) != 0 and (st_full & (1 << 11)) == 0, f"LA did not stop on full: 0x{st_full:04X}"

    # 5b: Wrap mode (`la_wrap=1`) -> after 540 transitions, wptr wraps (< 512) and stays running!
    await host.write(D.csr_addr(D.LA_CTRL), 0x0041)  # arm=1, wrap=1
    await toggle_every_cycle(540)
    st_wrap = await host.read(D.csr_addr(D.LA_STAT))
    assert (st_wrap & 0x3FF) < 512, f"LA wrap mode did not wrap wptr: {st_wrap & 0x3FF}"
    assert (st_wrap & (1 << 11)) != 0 and (st_wrap & (1 << 12)) == 0, f"LA wrap stopped prematurely: 0x{st_wrap:04X}"
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)

    # 6. Glitch Fuzzer: Exact Delay Cycle + Timer-Match (`use_tmr=1`) + FUZZ_INVERT + FUZZ_FORCE_Z!
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    await host.write(D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4))  # T0 lane0 out=1, oe=1
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await ClockCycles(dut.clk, 4)
    assert (int(dut.uio_out.value) & 1) == 1 and (int(dut.uio_oe.value) & 1) == 1

    # 6a: Exact delay cycle check + FUZZ_INVERT (flips 1 -> 0 at EXACT cycle index == glitch_delay!)
    glitch_dly = 15
    await host.write(D.csr_addr(D.FUZZ_DLY_LO), [glitch_dly, 0])
    # from_la=1, pin=0, op=FUZZ_INVERT(2), width=2
    await host.write(D.csr_addr(D.FUZZ_CTRL), (1 << 0) | (1 << 2) | (0 << 3) | (D.FUZZ_INVERT << 6) | (2 << 8))

    inv_trace = []

    async def rec_inv():
        while int(dut.user_project.u_la_fuzz.trig_fire.value) == 0:
            await RisingEdge(dut.clk)
        for _ in range(30):
            await RisingEdge(dut.clk)
            inv_trace.append(int(dut.uio_out.value) & 1)

    itask = cocotb.start_soon(rec_inv())
    await host.write(D.csr_addr(D.LA_CTRL), 0x0001)
    await itask
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)
    z_idx = [i for i, v in enumerate(inv_trace) if v == 0]
    assert z_idx == [glitch_dly, glitch_dly + 1], (
        f"FUZZ_INVERT exact delay/width mismatch! exp [{glitch_dly}, {glitch_dly + 1}], got {z_idx}"
    )

    # 6b: Timer-match trigger (`use_tmr=1`) + `FUZZ_FORCE_Z` (tri-states uio_oe[0] to 0 for 3 cycles!)
    cur_t = await host.read(D.csr_addr(D.TMR_LO))
    cur_hi = await host.read(D.csr_addr(D.TMR_HI))
    t_now = ((cur_hi & 0xFF) << 16) | cur_t
    target_t = (t_now + 2500) & 0xFFFFFF
    await host.write(D.csr_addr(D.FUZZ_DLY_LO), [target_t & 0xFFFF, (target_t >> 16) & 0xFF])
    # arm=1, use_tmr=1, pin=0, op=FUZZ_FORCE_Z(3), width=3
    await host.write(D.csr_addr(D.FUZZ_CTRL), (1 << 0) | (1 << 1) | (0 << 3) | (D.FUZZ_FORCE_Z << 6) | (3 << 8))

    hiz_cycles = 0
    seen_hiz = False
    for _ in range(2600):
        await RisingEdge(dut.clk)
        if (int(dut.uio_oe.value) & 1) == 0:
            hiz_cycles += 1
            seen_hiz = True
        elif seen_hiz:
            break
    assert hiz_cycles == 3, f"Timer-match FUZZ_FORCE_Z failed: expected 3 Hi-Z cycles, got {hiz_cycles}"
    fuzz_hi = await host.read(D.csr_addr(D.FUZZ_DLY_HI))
    assert (fuzz_hi & (1 << 10)) != 0, "Timer-match FUZZ_FIRED flag not set!"


# =============================================================================
# MK4: DPLL Corners (Prop Nudge Gain/Sign, Ki Trim Feed & +/- Sat Clamps,
#      Manchester Lock Window & Sample Phase, Edge-Fall Polarity, EOF, Queue Ptr)
# =============================================================================
@cocotb.test()
async def test_mk04_dpll_corners(dut):
    host = await reset_dut(dut)

    def _s16(v: int) -> int:
        return v - 0x10000 if (v & 0x8000) else v

    # 1. Verify DPLL_START_FALL starts ONLY on falling edge 1->0, not rising edge 0->1
    dut.uio_ext_oe.value = 0x03
    dut.uio_ext_val.value = 0x02  # pin_p(0)=0, pin_n(1)=1
    await ClockCycles(dut.clk, 6)
    await host.write(D.dpll_csr(0, 1), 1638)
    await host.write(D.dpll_csr(0, 2), (0 << 0) | (1 << 4) | (3 << 8) | (1 << 12))
    # en=1, diff_en=1, start_mode=FALL(2), kp_shift=0, ki_en=0
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 2) | (D.DPLL_START_FALL << 3))
    await ClockCycles(dut.clk, 4)
    # Rising edge 0->1 must NOT start DPLL0
    dut.uio_ext_val.value = 0x01
    await ClockCycles(dut.clk, 6)
    st_rise = await host.read(D.dpll_csr(0, 4))
    assert (st_rise & 1) == 0, f"DPLL_START_FALL started on rising edge! STAT=0x{st_rise:04X}"
    # Falling edge 1->0 MUST start DPLL0
    dut.uio_ext_val.value = 0x02
    await ClockCycles(dut.clk, 6)
    st_fall = await host.read(D.dpll_csr(0, 4))
    assert (st_fall & 1) == 1, f"DPLL_START_FALL failed to start on falling edge! STAT=0x{st_fall:04X}"

    # 2. Proportional nudge gain & sign check (kills DPLL_PROP_NUDGE_OFF & DPLL_PROP_NUDGE_INV)
    #    Freeze cfg_step=0, preload phase=0x2000 (early -> prop_nudge = +0x1000), trigger 1 edge ->
    #    phase MUST drop from 0x2000 to 0x1000! (OFF keeps 0x2000; INV jumps to 0x3000!)
    await host.write(D.dpll_csr(0, 1), 0)  # cfg_step=0 so only prop_nudge moves phase
    await host.write(D.dpll_csr(0, 3), 0x2000)
    await ClockCycles(dut.clk, 2)
    dut.uio_ext_val.value = 0x01  # trigger 1 edge
    await ClockCycles(dut.clk, 6)
    ph_after = await host.read(D.dpll_csr(0, 3))
    assert ph_after == 0x1000, f"Proportional nudge failed: expected 0x1000, got 0x{ph_after:04X}"

    # 3. Integral frequency trim feed into eff_step_r + positive & negative 10-bit saturation clamps
    #    Use ki_en=1, ki_shift=3 (+/-8 per edge), cfg_step=0x0400 (1024).
    #    Drive 70 edges with phase forced to 0xF000 (late) -> trim saturates at +511 (0x01FF).
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 11) | (1 << 2) | (D.DPLL_START_FREE << 3) | (1 << 7) | (3 << 8))
    await host.write(D.dpll_csr(0, 1), 0x0400)
    await ClockCycles(dut.clk, 6)
    # Rapidly force phase=0xF000 (late) via direct edges at 60 MHz? Use FREE mode with step=0 so phase stays at 0xF000!
    await host.write(D.dpll_csr(0, 1), 0)
    await host.write(D.dpll_csr(0, 3), 0xF000)
    # Wait: eff_step_r = cfg_step + trim_sext moves phase when trim != 0; toggle every 2 cycles while keeping phase in late half [0xC000..0xFFFF]
    # Even cleaner: set cfg_step=0, kp_shift=3 (nudge=1/16) and toggle every 2 clks -> phase starts 0xE000, stays late for 65 edges until trim saturates!
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 11) | (1 << 2) | (D.DPLL_START_FREE << 3) | (3 << 5) | (1 << 7) | (3 << 8))
    await host.write(D.dpll_csr(0, 1), 0x0000)
    await ClockCycles(dut.clk, 4)
    # Push trim to +511 by setting phase=0xB800 (inside +/-0x6000 window) and toggling 10x across 8 blocks (80*8=640 > 511)
    cur_v = 0x01
    for _ in range(8):
        await host.write(D.dpll_csr(0, 3), 0xB800)
        for _ in range(10):
            cur_v ^= 0x03
            dut.uio_ext_val.value = cur_v
            await RisingEdge(dut.clk)
    trim_pos = _s16(await host.read(D.dpll_csr(0, 5)))
    assert trim_pos == 511, f"DPLL positive trim saturation failed: got {trim_pos} (expected +511)"

    # Verify eff_step_r actually adds trim_sext (kills DPLL_KI_TRIM_FREEZE):
    # cfg_step=0, trim=+511 -> with no edges, phase MUST advance by +511 per cycle!
    ph_t0 = await host.read(D.dpll_csr(0, 3))
    await ClockCycles(dut.clk, 10)
    ph_t1 = await host.read(D.dpll_csr(0, 3))
    assert ph_t1 != ph_t0, f"DPLL freq_trim did not feed eff_step_r! phase stuck at 0x{ph_t0:04X}"

    # Push trim to -512 (early: phase=0x4800 inside +/-0x6000 window)
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 11) | (1 << 2) | (D.DPLL_START_FREE << 3) | (3 << 5) | (1 << 7) | (3 << 8))
    await host.write(D.dpll_csr(0, 1), 0x0000)
    await ClockCycles(dut.clk, 4)
    for _ in range(8):
        await host.write(D.dpll_csr(0, 3), 0x4800)
        for _ in range(10):
            cur_v ^= 0x03
            dut.uio_ext_val.value = cur_v
            await RisingEdge(dut.clk)
    trim_neg = _s16(await host.read(D.dpll_csr(0, 5)))
    assert trim_neg == -512, f"DPLL negative trim saturation failed: got {trim_neg} (expected -512)"

    # 4. Differential EOF detection (kills DPLL_EOF_THRESH_OFF)
    dut.uio_ext_val.value = 0x00  # SE0 (pin_p == pin_n)
    await ClockCycles(dut.clk, 10)
    st_eof = await host.read(D.dpll_csr(0, 4))
    assert (st_eof & (1 << 2)) != 0, f"DPLL differential EOF failed to assert: STAT=0x{st_eof:04X}"

    # 5. Manchester lock window +/-0x4000 (kills DPLL_MANCH_WIN_OFF) + sample phase 0x4000 (kills DPLL_MANCH_SAMP_PHASE)
    #    + Sample queue read pointer q_rp increment (kills DPLL_Q_POP_PTR_FREEZE)
    dut.uio_ext_val.value = 0x01
    await ClockCycles(dut.clk, 6)
    await host.write(D.dpll_csr(0, 1), 0)
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 11) | (1 << 1) | (1 << 2) | (D.DPLL_START_FREE << 3))
    await ClockCycles(dut.clk, 4)
    # Place phase at 0x8000 (bit boundary, outside Manchester +/-0x4000 window) and toggle pin -> edge_cnt MUST stay 0!
    await host.write(D.dpll_csr(0, 3), 0x8000)
    dut.uio_ext_val.value = 0x02
    await ClockCycles(dut.clk, 6)
    st_mw = await host.read(D.dpll_csr(0, 4))
    assert ((st_mw >> 8) & 0xFF) == 0, f"Manchester ignored +/-0x4000 lock window! edge_cnt={(st_mw >> 8) & 0xFF}"

    # Verify Manchester samples specifically at phase 0x4000 crossing (not 0x8000!):
    # Preload phase=0x3800 with cfg_step=0x0010 -> during next SPI write (~420 clks) phase advances
    # by ~0x1A00 to ~0x5200 (crosses 0x4000 ONCE -> q_cnt==1; stays well below 0x8000 -> mutant gets q_cnt==0!)
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 11) | (1 << 1) | (1 << 2) | (D.DPLL_START_FREE << 3))
    await host.write(D.dpll_csr(0, 3), 0x3800)
    await host.write(D.dpll_csr(0, 1), 0x0010)
    await host.write(D.dpll_csr(0, 1), 0x0000)
    st_ms = await host.read(D.dpll_csr(0, 4))
    assert ((st_ms >> 4) & 0x7) == 1, f"Manchester did not sample on 0x4000 crossing! STAT=0x{st_ms:04X}"

    # Stream 8 Manchester bits (0xA5 = 10100101 LSB-first) into DPLL0 -> Thread 0 pops via wait_dpll
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 8)
    p_m = V02Asm()
    p_m.set_x(7)
    p_m.label("mloop")
    p_m.insn(flow="WAIT_DPLL", imm=0, rx="SAMP_L0")
    p_m.jnz_x("mloop")
    p_m.halt()
    await host.set_wheel([0, 0, 0, 0])
    await host.load_program(0, p_m)
    await host.write(D.thr_csr(0, D.T_SHIFT), (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10))
    await host.write(D.thr_csr(0, D.T_LANEIN0), D.LANE_DPLL0_BIT)
    await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
    await host.write(D.dpll_csr(0, 1), 10923)
    await host.write(D.dpll_csr(0, 0), (1 << 0) | (1 << 11) | (1 << 1) | (1 << 2) | (D.DPLL_START_CARRIER << 3))
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 6)
    exp_byte = 0xA5
    for bi in range(8):
        b = (exp_byte >> bi) & 1
        # Half 0: 1-b; Half 1: b (3 clks each)
        p0, n0 = 1 - b, b
        dut.uio_ext_val.value = (p0 << 0) | (n0 << 1)
        await ClockCycles(dut.clk, 3)
        p1, n1 = b, 1 - b
        dut.uio_ext_val.value = (p1 << 0) | (n1 << 1)
        await ClockCycles(dut.clk, 3)
    # Allow final bit to clear 2-FF pin synchronizer before dropping carrier to SE0
    await ClockCycles(dut.clk, 4)
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 40)
    lv_m = await host.read(D.thr_csr(0, D.T_TXDATA))
    assert (lv_m & 0x7) >= 1, f"Manchester DPLL did not push recovered byte! lvls=0x{lv_m:04X}"
    got_byte = await host.read(D.thr_csr(0, D.T_RXDATA)) & 0xFF
    assert got_byte == exp_byte, f"Manchester decode / queue pop mismatch: got 0x{got_byte:02X} != 0x{exp_byte:02X}"


# =============================================================================
# MK5: Ext 1 Pin Glitch Filter Corners (Reset Bypass, Bypass Mux, Maj3 Voter
#      & Term Drop, Deglitch Threshold & <2 Clamp, Glitch Counter & W1C Flags)
# =============================================================================
@cocotb.test()
async def test_mk05_ext1_corners(dut):
    host = await reset_dut(dut)

    # 1. Reset default of EXT1_BYPASS MUST be 0x1FFF (kills EXT1_RST_BYPASS_ZERO)
    byp_rst = await host.read(D.csr_addr(D.EXT1_BYPASS))
    assert byp_rst == 0x1FFF, f"EXT1_BYPASS reset default expected 0x1FFF, got 0x{byp_rst:04X}"

    dut.uio_ext_oe.value = 0x01
    dut.uio_ext_val.value = 0x01  # idle HIGH on uio[0]
    await ClockCycles(dut.clk, 8)

    # 2. Majority-3 ONLY (degl_en=0, maj3_en=1, bypass=0) on uio[0]:
    #    1-cycle LOW spike on HIGH line hits (pin_in=1, sr1=0, sr2=1) -> ONLY (pin_in & sr2) keeps output HIGH!
    await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0001)
    await host.write(D.csr_addr(D.EXT1_DEGL_EN), 0x0000)
    await host.write(D.csr_addr(D.EXT1_BYPASS), 0x1FFE)
    await host.write(D.csr_addr(D.EXT1_GLITCH_CNT), 0)
    await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x1FFF)
    await ClockCycles(dut.clk, 4)

    # Watch filtered uio_filt[0] during a 1-cycle LOW spike
    saw_low = False
    dut.uio_ext_val.value = 0x00
    await RisingEdge(dut.clk)
    dut.uio_ext_val.value = 0x01
    for _ in range(8):
        await RisingEdge(dut.clk)
        if (int(dut.user_project.uio_filt.value) & 1) == 0:
            saw_low = True
    assert not saw_low, "Ext 1 Maj3 failed to reject 1-cycle LOW spike on uio[0]!"

    # Verify diagnostic glitch counter incremented & sticky flag set + W1C works
    gcnt = await host.read(D.csr_addr(D.EXT1_GLITCH_CNT))
    gflg = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
    assert gcnt >= 1, f"Ext 1 glitch_cnt did not increment: {gcnt}"
    assert (gflg & 1) == 1, f"Ext 1 sticky glitch flag not set: 0x{gflg:04X}"
    await host.write(D.csr_addr(D.EXT1_GLITCH_FLG), 0x0001)
    gflg_clr = await host.read(D.csr_addr(D.EXT1_GLITCH_FLG))
    assert (gflg_clr & 1) == 0, f"Ext 1 sticky glitch W1C failed: 0x{gflg_clr:04X}"

    # 3. Deglitcher ONLY (maj3_en=0, degl_en=1, thresh[0]=4): 2-cycle LOW spike MUST be rejected!
    await host.write(D.csr_addr(D.EXT1_MAJ3_EN), 0x0000)
    await host.write(D.csr_addr(D.EXT1_DEGL_EN), 0x0001)
    await host.write(D.csr_addr(D.EXT1_THRESH0), 4)
    await ClockCycles(dut.clk, 4)
    saw_low2 = False
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 2)
    dut.uio_ext_val.value = 0x01
    for _ in range(8):
        await RisingEdge(dut.clk)
        if (int(dut.user_project.uio_filt.value) & 1) == 0:
            saw_low2 = True
    assert not saw_low2, "Ext 1 deglitcher (thresh=4) failed to reject 2-cycle LOW spike!"

    # 4. Deglitcher <2 clamp: set thresh[0]=0 -> clamps to 2 (2-cycle pulse MUST pass; without clamp eff_th_m1=7 blocks it!)
    await host.write(D.csr_addr(D.EXT1_THRESH0), 0)
    await ClockCycles(dut.clk, 4)
    dut.uio_ext_val.value = 0x00
    await ClockCycles(dut.clk, 3)  # 3 cycles LOW -> must propagate through clamped thresh=2!
    saw_pass = False
    for _ in range(4):
        await RisingEdge(dut.clk)
        if (int(dut.user_project.uio_filt.value) & 1) == 0:
            saw_pass = True
    dut.uio_ext_val.value = 0x01
    assert saw_pass, "Ext 1 deglitcher thresh=0 (<2 clamp to 2) failed to pass 3-cycle pulse!"


# =============================================================================
# MK6: Ext 2 Crossbar & Dual-Channel DMA Corners (Routing Mask, W1C, START,
#      TRAP, WAKE_DMA Kick, RR Arb, TX/RX Addr Inc, Rem Dec, Done Flag)
# =============================================================================
@cocotb.test()
async def test_mk06_ext2_corners(dut):
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])

    # 1. Crossbar actions: SW evt bit 0 -> T1 (WAKE_DMA), T2 (START), T3 (TRAP) + armed DMA CH0 kick
    p1 = V02Asm()
    p1.insn(flow="EVT", imm=(1 << 9))  # wait_evt
    p1.set_x(0x11)
    p1.halt()

    p2 = V02Asm()
    p2.set_x(0x22)
    p2.halt()

    p3 = V02Asm()
    p3.label("spin")
    p3.jmp("spin")
    p3.label("trapped")
    p3.set_x(0x33)
    p3.halt()

    await host.load_program(1, p1)
    await host.load_program(2, p2)
    await host.load_program(3, p3)
    await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(2, D.T_PC_CFG), 0)
    await host.write(D.thr_csr(3, D.T_PC_CFG), (p3.labels["trapped"] << 8) | 0)

    # Load 2 distinct words in SRAM #3 [0x000..0x001] and arm DMA CH0 on xbar kick -> T0 TX FIFO
    await host.write(D.BE_SRAM_BASE + 0x000, [0xCAFE, 0xBABE])
    await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
    await host.write(D.csr_addr(D.EXT2_DMA_LEN), 2)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 7))  # start=1, xbar_trig_en=1, DIR=0, tid=0

    # Route src0 -> T1(nib1), T2(nib2), T3(nib3)
    route = (0x1 << 4) | (0x1 << 8) | (0x1 << 12)
    act = (D.EXT2_ACT_WAKE_DMA << 6) | (D.EXT2_ACT_START << 8) | (D.EXT2_ACT_TRAP << 10)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), route)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), act)

    # Start T1 & T3 (leave T2 stopped)
    await host.write(D.csr_addr(D.G_CTRL), (1 << 1) | (1 << 3))
    await ClockCycles(dut.clk, 16)
    # Trigger SW event bit 0!
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), act | 0x0001)
    await ClockCycles(dut.clk, 40)

    assert await host.read(D.thr_csr(1, D.T_XREG)) == 0x11, "Ext 2 XBAR WAKE failed for T1"
    assert await host.read(D.thr_csr(2, D.T_XREG)) == 0x22, "Ext 2 XBAR START failed for T2"
    assert await host.read(D.thr_csr(3, D.T_XREG)) == 0x33, "Ext 2 XBAR TRAP failed for T3"

    d0_st = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    assert (d0_st & (1 << 14)) != 0 and (d0_st & 0x3FF) == 2, f"Ext 2 XBAR WAKE_DMA kick/done failed: 0x{d0_st:04X}"
    assert await host.read(D.csr_addr(D.EXT2_DMA_CUR_ADDR)) == 2, "DMA CH0 TX cur_addr did not increment"

    # Verify XBAR_STAT doorbells set & W1C clear
    xst = await host.read(D.csr_addr(D.EXT2_XBAR_STAT))
    assert (xst & 0x000E) == 0x000E, f"Expected doorbells 1,2,3 set: 0x{xst:04X}"
    await host.write(D.csr_addr(D.EXT2_XBAR_STAT), 0x000E)
    assert (await host.read(D.csr_addr(D.EXT2_XBAR_STAT)) & 0x000E) == 0, "XBAR_STAT W1C clear failed"

    # 2. Simultaneous Dual-Channel DMA (CH0 SRAM->T0 TX, CH1 T1 RX->SRAM) with 4 distinct words
    #    Drain T0 TX FIFO first via reset
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])
    words4 = [0x1234, 0x5678, 0x9ABC, 0xDEF0]
    await host.write(D.BE_SRAM_BASE + 0x010, words4)
    await host.write(D.BE_SRAM_BASE + 0x020, [0] * 4)

    tx4 = V02Asm()
    tx4.label("tx_pull")
    tx4.insn(flow="PULL_WAIT", oe="L0_DRV", ss="L1_0")
    tx4.label("tx_word")
    tx4.rpt(body_len=2, count=16)
    tx4.insn(tx="TSR", ss="L1_0")
    tx4.insn(ss="L1_1")
    tx4.jflag("TSR_HAS", "tx_word")
    tx4.jmp("tx_pull", ss="L1_0")

    rx4 = V02Asm()
    rx4.label("rx_loop")
    rx4.wait("EDGE_RISE", 1, rx="SAMP_L0")
    rx4.jmp("rx_loop")

    await host.load_program(0, tx4)
    await host.load_program(1, rx4)
    await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 9))
    await host.write(D.thr_csr(0, D.T_DIV), 1)
    await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 10))
    await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

    await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x010)
    await host.write(D.csr_addr(D.EXT2_DMA_LEN), 4)
    await host.write(D.csr_addr(D.EXT2_DMA1_BASE), 0x020)
    await host.write(D.csr_addr(D.EXT2_DMA1_LEN), 4)
    await host.write(D.csr_addr(D.EXT2_DMA_CTRL),  (1 << 0) | (0 << 2) | (0 << 3))
    await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)
    await ClockCycles(dut.clk, 1400)

    s0 = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    s1 = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (s0 & (1 << 14)) != 0 and (s0 & 0x3FF) == 4, f"DMA CH0 dual-ch failed: 0x{s0:04X}"
    assert (s1 & (1 << 14)) != 0 and (s1 & 0x3FF) == 4, f"DMA CH1 dual-ch failed: 0x{s1:04X}"
    assert await host.read(D.csr_addr(D.EXT2_DMA1_CUR_ADDR)) == 0x024, "DMA CH1 RX cur_addr did not increment"
    got4 = await host.read(D.BE_SRAM_BASE + 0x020, 4)
    assert got4 == words4, f"Dual-channel DMA payload mismatch: {[hex(x) for x in got4]}"


# =============================================================================
# MK7: Ext 3 Auto-Fuzzer Corners (Trig Mask, AND Trig-All, Exact Delay,
#      BITFLIP Polarity, FORCE_Z OE, Stretch-Sync, LA Fault Trigger, Auto-Rearm)
# =============================================================================
@cocotb.test()
async def test_mk07_ext3_corners(dut):
    host = await reset_dut(dut)

    # Route T0 lane 0 -> uio[0] driving out=1, oe=1
    await host.write(D.thr_csr(0, D.T_LANECFG), (1 << 8) | (1 << 4))
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 6)

    # CLC0 fires when uio[4]==1; CLC1 fires when uio[5]==1
    lut_hi = D.make_lut4(lambda i0, _1, _2, _3: i0 == 1)
    await host.write(D.clc_csr(0, 0), [lut_hi, D.CLC_UIO4, 1 | (1 << 1)])
    await host.write(D.clc_csr(1, 0), [lut_hi, D.CLC_UIO5, 1 | (1 << 1)])

    # Arm RLE LA triggered by CLC/TCAM/Ext3 fault event; disable CLC0/1 firing LA directly?
    # Note: u_la_fuzz sees `(|clc_fire) | tcam_trap_en | ext3_la_trig`. To isolate `ext3_la_trig`
    # cleanly without clc_fire triggering LA early, use TCAM Rule 0 (no trap!) as Ext3 trigger for LA check!
    # First test trig_all=1 (AND mode on CLC0 & CLC1) + auto_rearm (max_shots=2) + BITFLIP + exact delay=6!
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), (1 << 6) | (1 << 7))  # CLC0 & CLC1
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (2 << 8) | (1 << 0))   # max_shots=2, uio[0]
    await host.write(D.csr_addr(D.EXT3_DELAY), 6)
    await host.write(D.csr_addr(D.EXT3_WIDTH), (2 << 8) | 4)             # holdoff=2, width=4
    ctrl_a = (
        (1 << 0)                           # arm
        | (1 << 2)                         # auto_rearm=1
        | (D.EXT3_FMODE_BITFLIP << 4)
        | (1 << 10)                        # trig_all=1 (AND mode!)
    )
    await host.write(D.csr_addr(D.EXT3_CTRL), ctrl_a)

    # Drive ONLY uio[4]=1 (CLC0 only) -> MUST NOT fire in trig_all=1 mode!
    dut.uio_ext_val.value = 1 << 4
    await ClockCycles(dut.clk, 10)
    st_only1 = await host.read(D.csr_addr(D.EXT3_STAT))
    assert (st_only1 & (1 << 15)) != 0 and (st_only1 & 0xFF) == 0, (
        f"Ext 3 fired on partial trigger in trig_all=1 mode! STAT=0x{st_only1:04X}"
    )
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 6)

    # Drive BOTH uio[4]=1 & uio[5]=1 -> measure exact delay=6 and verify BITFLIP inverts 1->0!
    fire_cyc = None
    low_cycs = []

    async def obs_a():
        nonlocal fire_cyc
        for cyc in range(40):
            await RisingEdge(dut.clk)
            if fire_cyc is None and (int(dut.user_project.clc_fire.value) & 0x3) == 0x3:
                fire_cyc = cyc
            if (int(dut.uio_out.value) & 1) == 0:
                low_cycs.append(cyc)

    ot = cocotb.start_soon(obs_a())
    dut.uio_ext_val.value = (1 << 4) | (1 << 5)
    await ot
    dut.uio_ext_val.value = 0
    await ClockCycles(dut.clk, 8)
    assert fire_cyc is not None and len(low_cycs) == 4, f"Ext 3 BITFLIP failed: fire={fire_cyc}, low={low_cycs}"
    assert (low_cycs[0] - fire_cyc) == 7, f"Ext 3 exact delay mismatch: {low_cycs[0] - fire_cyc} != 7 (delay=6)"

    # Trigger 2nd shot to verify auto_rearm -> shots_fired == 2!
    dut.uio_ext_val.value = (1 << 4) | (1 << 5)
    await ClockCycles(dut.clk, 20)
    dut.uio_ext_val.value = 0
    st_r2 = await host.read(D.csr_addr(D.EXT3_STAT))
    assert (st_r2 & 0xFF) == 2, f"Ext 3 auto_rearm failed to reach 2 shots: STAT=0x{st_r2:04X}"

    # 2. Verify Ext 3 LA_TRIG_ON_FAULT isolated (using TCAM Rule 0 with NO trap & CLCs disabled!)
    await host.write(D.clc_csr(0, 2), 0)
    await host.write(D.clc_csr(1, 2), 0)
    await host.write(D.tcam_csr(0, 0), [(1 << 4), (1 << 4), D.pack_tcam_act(en=1)])
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)
    await host.write(D.csr_addr(D.LA_CTRL), (1 << 0) | (1 << 3) | (1 << 4))  # arm, trig_en, trig_clc
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 1 << 0)  # TCAM Rule 0
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 0))
    await host.write(D.csr_addr(D.EXT3_DELAY), 4)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 4)
    await host.write(
        D.csr_addr(D.EXT3_CTRL),
        (1 << 0) | (D.EXT3_FMODE_FORCE_Z << 4) | (D.EXT3_LATRIG_ON_FAULT << 7),
    )

    # Fire TCAM Rule 0 -> check BOTH FORCE_Z (uio_oe[0]==0 for 4 clks) AND LA triggered!
    hiz_cnt = 0
    dut.uio_ext_val.value = 1 << 4
    for _ in range(25):
        await RisingEdge(dut.clk)
        if (int(dut.uio_oe.value) & 1) == 0:
            hiz_cnt += 1
    dut.uio_ext_val.value = 0
    assert hiz_cnt == 4, f"Ext 3 FORCE_Z failed: expected 4 Hi-Z cycles, got {hiz_cnt}"
    la_st = await host.read(D.csr_addr(D.LA_STAT))
    assert (la_st & (1 << 11)) != 0, f"Ext 3 LA_TRIG_ON_FAULT did not trigger LA! LA_STAT=0x{la_st:04X}"
    await host.write(D.csr_addr(D.LA_CTRL), 1 << 1)

    # 3. Verify stretch_sync=1 holds in ST_WAIT_SYNC while uio[1]==1 (kills EXT3_STRETCH_SYNC_OFF)
    dut.uio_ext_oe.value = 0
    dut.uio_ext_low.value = 0  # uio[1] pulled HIGH
    await ClockCycles(dut.clk, 6)
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 0)
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 1))
    await host.write(D.csr_addr(D.EXT3_DELAY), 0)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 4)
    ctrl_s = (1 << 0) | (D.EXT3_FMODE_CLK_STRETCH << 4) | (1 << 11)
    await host.write(D.csr_addr(D.EXT3_CTRL), ctrl_s)
    await host.write(D.csr_addr(D.EXT3_CTRL), (ctrl_s & ~1) | (1 << 9))  # sw_trig without re-arming!
    await ClockCycles(dut.clk, 6)
    st_sync = await host.read(D.csr_addr(D.EXT3_STAT))
    assert (st_sync & (1 << 11)) != 0 and (int(dut.uio_oe.value) & 2) == 0, (
        f"Ext 3 stretch_sync failed to wait for SCL low! STAT=0x{st_sync:04X}"
    )
    dut.uio_ext_low.value = 1 << 1
    await ClockCycles(dut.clk, 12)
    st_sdone = await host.read(D.csr_addr(D.EXT3_STAT))
    assert (st_sdone & (1 << 12)) != 0, f"Ext 3 stretch_sync did not finish after SCL low: STAT=0x{st_sdone:04X}"


# =============================================================================
# MK8: Paired VLIW Lockstep Comparator (`braavos_pair.v`) Corners
#      (Equal Match Count, Fault 1 Mismatch + Subsequent Freeze, Reconfigure
#       Clear, Fault 2 Same-Thread Overrun, Fault 3 Exact Skew Boundary G=W+1/W+2)
# =============================================================================
@cocotb.test()
async def test_mk08_braavos_pair_corners(dut):
    host = await reset_dut(dut)
    no_ap = (15 << 0) | (15 << 4) | (1 << 8)  # 16b LSB-first, autopush=0

    # Release uio[0..1] on chip side and drive external known values via uio_ext_oe/val
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), 0)
    dut.uio_ext_oe.value = 0x3
    dut.uio_ext_val.value = 0x3  # both uio[0]=1 and uio[1]=1 -> SAMP_L0 yields 0x8000

    async def set_wheel_en(slots, en: bool):
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        if not en:
            tdm_cfg &= ~(1 << 3)
        await host.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await host.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    async def run_pair_prog(p0: V02Asm, p1: V02Asm, win: int, en: bool = True, start_mask: int = 0x3, clks: int = 80):
        await set_wheel_en([0, 1, 2, 3], False)
        await host.write(D.csr_addr(D.G_CTRL), 0x00F0)
        await host.load_program(0, p0)
        await host.load_program(1, p1)
        for tid in (0, 1):
            await host.write(D.thr_csr(tid, D.T_SHIFT), no_ap)
            await host.write(D.thr_csr(tid, D.T_LANEIN0), tid)
            await host.write(D.thr_csr(tid, D.T_PC_CFG), 0)
        await host.write(D.csr_addr(D.PAIR_CTRL), ((win & 0xFF) << 8) | (1 if en else 0))
        await host.write(D.csr_addr(D.G_CTRL), start_mask)
        await set_wheel_en([0, 1, 2, 3], True)
        await ClockCycles(dut.clk, clks)
        return await host.read(D.csr_addr(D.PAIR_STATUS), n=4)

    # 1. Two matching pairs -> count==2, fault==0 (kills PAIR_COUNT_NO_INC & PAIR_DATA_CMP_INV)
    p_two_eq = V02Asm()
    p_two_eq.insn(rx="SAMP_L0")
    p_two_eq.insn(rx="PUSH")
    p_two_eq.insn(rx="SAMP_L0")
    p_two_eq.insn(rx="PUSH")
    p_two_eq.halt()

    st, cnt, w1, w2 = await run_pair_prog(p_two_eq, p_two_eq, win=16)
    assert (st & 0x3) == 0 and (st & 0x4) != 0 and cnt == 2, f"Pair equal failed: st=0x{st:04X} cnt={cnt}"

    # 2. Fault 1 mismatch followed by a second pair with distinct words (0xC000 vs 0x0000):
    #    1st pair pushes 0x8000 vs 0x0000 (mismatch), 2nd pair samples twice -> 0xC000 vs 0x0000.
    #    MUST stay frozen at fault==1, count==0, w1==0x8000, w2==0x0000 (kills PAIR_FAULT_NO_FREEZE)
    p_mis_then_diff = V02Asm()
    p_mis_then_diff.insn(rx="SAMP_L0")
    p_mis_then_diff.insn(rx="PUSH")
    p_mis_then_diff.insn(rx="SAMP_L0")
    p_mis_then_diff.insn(rx="SAMP_L0")
    p_mis_then_diff.insn(rx="PUSH")
    p_mis_then_diff.halt()

    dut.uio_ext_val.value = 0x1  # uio[0]=1, uio[1]=0
    st, cnt, w1, w2 = await run_pair_prog(p_mis_then_diff, p_mis_then_diff, win=16)
    assert (st & 0x3) == 1 and cnt == 0 and w1 == 0x8000 and w2 == 0x0000, (
        f"Pair Fault1 freeze failed: st=0x{st:04X} cnt={cnt} w1=0x{w1:04X} w2=0x{w2:04X}"
    )

    # 3. Reconfigure via PAIR_CTRL MUST clear latched fault & count (kills PAIR_CFG_NO_CLR)
    await host.write(D.csr_addr(D.PAIR_CTRL), (16 << 8) | 1)
    st_clr, cnt_clr, w1_clr, w2_clr = await host.read(D.csr_addr(D.PAIR_STATUS), n=4)
    assert (st_clr & 0x3) == 0 and cnt_clr == 0 and w1_clr == 0 and w2_clr == 0, (
        f"Pair configure clear failed: st=0x{st_clr:04X} cnt={cnt_clr}"
    )

    # 4. Fault 2 same-thread overrun: T0 pushes twice while T1 does not run (kills PAIR_SAME_TID_OFF)
    dut.uio_ext_val.value = 0x3
    p_idle = V02Asm()
    p_idle.halt()
    st, cnt, w1, w2 = await run_pair_prog(p_two_eq, p_idle, win=64, start_mask=0x1)
    assert (st & 0x3) == 2 and cnt == 0, f"Pair Fault2 overrun failed: st=0x{st:04X} cnt={cnt}"

    # 5. Fault 3 exact skew boundary: T0 commits at clk 6, T1 (dly=2) at clk 15 => gap G=9.
    #    W=8 accepts G<=9 (fault=0, cnt=1); W=7 rejects G=9 (fault=3, cnt=0, kills PAIR_DEADLINE_OFF1).
    p_t0 = V02Asm()
    p_t0.insn(rx="SAMP_L0")
    p_t0.insn(rx="PUSH")
    p_t0.halt()

    p_t1_d2 = V02Asm()
    p_t1_d2.insn(rx="SAMP_L0", dly=2)
    p_t1_d2.insn(rx="PUSH")
    p_t1_d2.halt()

    st_ok, cnt_ok, _, _ = await run_pair_prog(p_t0, p_t1_d2, win=8)
    assert (st_ok & 0x3) == 0 and cnt_ok == 1, f"Pair W=8 boundary failed: st=0x{st_ok:04X} cnt={cnt_ok}"
    st_f3, cnt_f3, w1_f3, w2_f3 = await run_pair_prog(p_t0, p_t1_d2, win=7)
    assert (st_f3 & 0x3) == 3 and cnt_f3 == 0 and w1_f3 == 0x8000 and w2_f3 == 0, (
        f"Pair W=7 Fault3 deadline failed: st=0x{st_f3:04X} cnt={cnt_f3} w1=0x{w1_f3:04X} w2=0x{w2_f3:04X}"
    )


