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
