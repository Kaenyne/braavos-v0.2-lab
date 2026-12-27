#!/usr/bin/env python3
"""Random 1-Clock Input Uncertainty ("Metastability / Sampling-Edge Doubt")
Stress Suite for Unmodified BRAAVOS v0.3 RTL (`tt_um_lucasew0_braavos_v02`).

Wraps live unmodified BRAAVOS v0.3 RTL inside `tb_v02_input_doubt.v`, where
every external protocol input pin transition on `uio_in[7:0]` is randomly
delayed by 0 or 1 full 60 MHz clock cycle (16.67 ns edge uncertainty) across
multiple PRNG seeds, and executes 9 protocol benchmarks:
  1. UART (115.2 kbps & 1.50 Mbps full-duplex)
  2. SPI (all 4 modes 0..3)
  3. I2C (Controller + Target + 1-cyc TCAM ACK + Clock Stretch + Pin-CLC STOP)
  4. CAN 2.0A (1.00 Mbps 5-bit stuffing + live HW CRC-15 + arb + TCAM kill)
  5. USB 1.1 Low-Speed WITH DPLL0 (32B stuffed NRZI + ±1.5% drift, corr=0 & corr=1)
  6. 10BASE-T Ethernet WITH DPLL0 (64B Manchester + ±1.5% drift, corr=0 & corr=1)
  7. NASDAQ OUCH 7.5 Mbps 2-Tier Risk Engine + TCAM Kill-Switch (corr=0 & corr=1)
  8. IEEE 1588v2 L2 Ethernet PTP Hardware Timestamping (corr=0 & corr=1)

Acts as both the CLI orchestrator (`python3 test_v03_input_doubt.py`) AND the
cocotb test module for the OUCH/PTP latency-margin measurement tests!
Writes structured JSON to `input_doubt_v03_results.json`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Tuple

_REPO_ROOT = Path(__file__).resolve().parents[2]
_V02_DIR = _REPO_ROOT / "v02"
_V02_TEST = _V02_DIR / "test"
_V02_SW = _V02_DIR / "sw"
_V02_EX = _V02_DIR / "examples"
_V01_SW = _REPO_ROOT / "sw"
for _p in (_V02_TEST, _V02_SW, _V02_EX, _V01_SW):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


# =============================================================================
# Cocotb Doubt-Aware HFT Tests (OUCH & L2 PTP + Edge Counter Reporter)
# =============================================================================
if os.environ.get("INPUT_DOUBT_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    from braavos.byteasm import assemble as byte_assemble
    import test_v02_hft_real_protos as HFT
    import v02_defs as D
    from v02_asm import V02Asm

    def _log_doubt_stats(dut, tag: str, extra: str = "") -> None:
        tot = int(dut.doubt_edges_total.value)
        dly = int(dut.doubt_edges_delayed.value)
        dut._log.info(f"[DOUBT_STATS] tag={tag} edges_total={tot} edges_delayed={dly} {extra}")

    @cocotb.test()
    async def test_doubt_nasdaq_ouch(dut):
        """Run exact NASDAQ OUCH 4-order wire-speed risk engine under live 0/1-clk
        random input doubt, verifying all 4 orders (PASS, PASS, Tier-2 BE reject,
        Tier-1 TCAM Kill-Switch) and recording exact kill latency (expected 3..4 clks)."""
        host = await HFT.reset_dut(dut)
        await host.set_wheel([0, 1, 2, 3])

        lut_id = D.make_lut4(lambda a, b, c, d: a)
        await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO6, 1 | (1 << 1)])

        tcam_val = (1 << 14) | (0 << 11) | (1 << 5) | (1 << 4) | (1 << 3)
        tcam_msk = (1 << 14) | (1 << 11) | (1 << 5) | (1 << 4) | (1 << 3)
        tcam_act = D.pack_tcam_act(
            pin=7, drv_en=1, out_val=1, oe_val=1, hold=1,
            trap_en=1, trap_tid=0, cap_ts=1,
        )
        await host.write(D.tcam_csr(0, 0), [tcam_val, tcam_msk, tcam_act])
        await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

        t0_asm = V02Asm()
        t0_asm.label("next_order")
        t0_asm.wait("PIN_1", 2, tx="C0", oe="L0_DRV")
        t0_asm.set_x(7)
        t0_asm.label("hdr_nibs")
        t0_asm.wait("PIN_1", 1)
        t0_asm.wait("PIN_0", 1)
        t0_asm.jnz_x("hdr_nibs")
        t0_asm.insn(tx="C1")
        t0_asm.wait("PIN_1", 1)
        t0_asm.insn(rx="SAMP_L0")
        t0_asm.wait("PIN_0", 1)
        t0_asm.insn(tx="C0")
        t0_asm.set_x(2)
        t0_asm.label("shares_nibs")
        t0_asm.wait("PIN_1", 1)
        t0_asm.insn(rx="SAMP_L0")
        t0_asm.wait("PIN_0", 1)
        t0_asm.jnz_x("shares_nibs")
        t0_asm.set_x(3)
        t0_asm.label("price_nibs")
        t0_asm.wait("PIN_1", 1)
        t0_asm.wait("PIN_0", 1)
        t0_asm.jnz_x("price_nibs")
        t0_asm.insn(ss="L1_1")
        t0_asm.wait("PIN_0", 2, ss="L1_0")
        t0_asm.jmp("next_order")
        t0_asm.label("kill_trap")
        t0_asm.halt(tx="C0", ss="L1_0")

        await host.load_program(0, t0_asm)
        await host.write(D.thr_csr(0, D.T_PC_CFG), (t0_asm.labels["kill_trap"] << 8) | 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), (3 << 4) | (1 << 10))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0300)
        await host.write(D.thr_csr(0, D.T_LANEIN0), (5 << 8) | 0)
        await host.write(D.thr_csr(0, D.T_LANEIN1), 4)

        for plane in (1, 2, 3):
            tp = V02Asm()
            tp.label("next_ord")
            tp.wait("PIN_1", 2)
            tp.set_x(7)
            tp.label("skip_hdr")
            tp.wait("PIN_1", 1)
            tp.wait("PIN_0", 1)
            tp.jnz_x("skip_hdr")
            tp.set_x(3)
            tp.label("cap_sh")
            tp.wait("PIN_1", 1)
            tp.insn(rx="SAMP_L0")
            tp.wait("PIN_0", 1)
            tp.jnz_x("cap_sh")
            tp.wait("PIN_0", 2)
            tp.jmp("next_ord")
            await host.load_program(plane, tp)
            await host.write(D.thr_csr(plane, D.T_PC_CFG), 0)
            await host.write(D.thr_csr(plane, D.T_SHIFT), (3 << 4) | (1 << 10))
            await host.write(D.thr_csr(plane, D.T_LANEIN0), (5 << 8) | plane)
            await host.write(D.thr_csr(plane, D.T_LANEIN1), 4)

        await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 0, 1))

        be_words, _ = byte_assemble(
            """
            wait_planes:
                waitev 0x0F
                in     r6, T0_TXDATA
                andi   r6, 0x07
                beq    wait_planes
                in     r6, T1_TXDATA
                andi   r6, 0x07
                beq    wait_planes
                in     r6, T2_TXDATA
                andi   r6, 0x07
                beq    wait_planes
                in     r6, T3_TXDATA
                andi   r6, 0x07
                beq    wait_planes
                in     r1, T0_RXDATA
                in     r2, T1_RXDATA
                in     r3, T2_RXDATA
                in     r4, T3_RXDATA
                ldi    r5, 0
                ldi    r7, 4
            nib_loop:
                shli   r5, 4
                mov    r6, r4
                andi   r6, 8
                or     r5, r6
                mov    r6, r3
                andi   r6, 8
                shri   r6, 1
                or     r5, r6
                mov    r6, r2
                andi   r6, 8
                shri   r6, 2
                or     r5, r6
                mov    r6, r1
                andi   r6, 8
                shri   r6, 3
                or     r5, r6
                shli   r1, 1
                shli   r2, 1
                shli   r3, 1
                shli   r4, 1
                addi   r7, r7, -1
                bne    nib_loop
                li     r6, LIMIT_HI
                sub    r6, r5
                bcc    order_ok
                li     r6, REJECT_TAG
                out    r6, MB_DATA
                out    r5, MB_DATA
                ldi    r6, 1
                out    r6, HOST_IRQ
                b      wait_planes
            order_ok:
                ldi    r6, 0
                out    r6, MB_DATA
                out    r5, MB_DATA
                b      wait_planes
            """,
            consts={
                "T0_TXDATA": (0 << 5) | D.T_TXDATA,
                "T1_TXDATA": (1 << 5) | D.T_TXDATA,
                "T2_TXDATA": (2 << 5) | D.T_TXDATA,
                "T3_TXDATA": (3 << 5) | D.T_TXDATA,
                "T0_RXDATA": (0 << 5) | D.T_RXDATA,
                "T1_RXDATA": (1 << 5) | D.T_RXDATA,
                "T2_RXDATA": (2 << 5) | D.T_RXDATA,
                "T3_RXDATA": (3 << 5) | D.T_RXDATA,
                "LIMIT_HI": 25000,
                "REJECT_TAG": 0xDEAD,
                "MB_DATA": D.MB_DATA,
                "HOST_IRQ": D.HOST_IRQ,
            },
        )
        await host.write(D.csr_addr(D.G_CTRL), 1 << 10)
        await host.write(D.BE_SRAM_BASE, be_words)

        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0x3F
        dut.uio_ext_val.value = 0x00
        await host.write(D.csr_addr(D.G_CTRL), (1 << 9) | (1 << 10))
        await host.write(D.csr_addr(D.G_CTRL), (1 << 8) | 0x0F)
        await ClockCycles(dut.clk, 16)

        HALF = 16  # Exact 32 clks/nibble = 1.875 MHz nibble clk = 7.5 Mbps (matching test_v02_hft_real_protos!)

        async def send_order(token: int, shares: int, price: int):
            frame = bytes([
                0x4F, (token >> 8) & 0xFF, token & 0xFF, 0x42,
                (shares >> 8) & 0xFF, shares & 0xFF, (price >> 8) & 0xFF, price & 0xFF,
            ])
            nibs = []
            for b in frame:
                nibs.append((b >> 4) & 0xF)
                nibs.append(b & 0xF)
            kill_cyc = None
            trig_cyc = None
            cyc_idx = 0
            for idx, nib in enumerate(nibs):
                dut.uio_ext_val.value = (1 << 4) | nib
                for _ in range(HALF):
                    await RisingEdge(dut.clk)
                    cyc_idx += 1
                    if kill_cyc is None and dut.uio_oe.value.is_resolvable and dut.uio_out.value.is_resolvable:
                        if ((int(dut.uio_oe.value) >> 7) & 1) and ((int(dut.uio_out.value) >> 7) & 1):
                            kill_cyc = cyc_idx
                if idx == 8:
                    trig_cyc = cyc_idx
                dut.uio_ext_val.value = (1 << 5) | (1 << 4) | nib
                for _ in range(HALF):
                    await RisingEdge(dut.clk)
                    cyc_idx += 1
                    if kill_cyc is None and dut.uio_oe.value.is_resolvable and dut.uio_out.value.is_resolvable:
                        if ((int(dut.uio_oe.value) >> 7) & 1) and ((int(dut.uio_out.value) >> 7) & 1):
                            kill_cyc = cyc_idx
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 240)
            return (kill_cyc - trig_cyc - 1) if (kill_cyc is not None and trig_cyc is not None) else None

        # Order 1 (PASS): Shares=1000
        k1 = await send_order(0xF9E8, 1000, 0xABCD)
        assert k1 is None, f"False Tier-1 kill on Order 1!"
        st1, sh1 = await host.read(D.csr_addr(D.MB_DATA)), await host.read(D.csr_addr(D.MB_DATA))
        assert st1 == 0x0000 and sh1 == 1000, f"Order 1 mismatch: status={st1:#x} shares={sh1}"

        # Order 2 (BOUNDARY PASS): Shares=24576
        k2 = await send_order(0x88FF, 24576, 0xFFFF)
        assert k2 is None, f"False Tier-1 kill on Order 2!"
        st2, sh2 = await host.read(D.csr_addr(D.MB_DATA)), await host.read(D.csr_addr(D.MB_DATA))
        assert st2 == 0x0000 and sh2 == 24576, f"Order 2 mismatch: status={st2:#x} shares={sh2}"

        # Order 3 (TIER-2 BE REJECT): Shares=25088 > 25000
        k3 = await send_order(0x55AA, 25088, 0x0100)
        assert k3 is None, f"False Tier-1 kill on Order 3!"
        st3, sh3 = await host.read(D.csr_addr(D.MB_DATA)), await host.read(D.csr_addr(D.MB_DATA))
        assert st3 == 0xDEAD and sh3 == 25088, f"Order 3 mismatch: status={st3:#x} shares={sh3}"
        await host.write(D.csr_addr(D.HOST_IRQ), 0)

        # Order 4 (TIER-1 TCAM KILL): Shares=36864 >= 32768
        k4 = await send_order(0x1234, 36864, 0x0200)
        assert k4 is not None and k4 in (3, 4), f"Expected Tier-1 kill latency in {{3,4}} clks under 1-clk doubt, got {k4}"
        t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        assert (t0_ctrl & (1 << 7)) != 0 and (t0_ctrl & 0x3) == 0x2, f"T0 not cleanly trapped/halted: {t0_ctrl:#x}"

        _log_doubt_stats(dut, "nasdaq_ouch", f"kill_lat_clks={k4}")

    @cocotb.test()
    async def test_doubt_l2_ptp(dut):
        """Run exact IEEE 1588v2 L2 Ethernet PTP hardware timestamping suite under
        live 0/1-clk random input doubt, verifying 100% Sync match, 100% decoy
        rejection, and exact <= 1-clock (16.67 ns) hardware TCAP jitter bound!"""
        host = await HFT.reset_dut(dut)
        await host.set_wheel([0, 1, 2, 3])
        await host.write(D.csr_addr(D.G_CTRL), 1 << 11)

        lut_id = D.make_lut4(lambda a, b, c, d: a)
        lut_sfd_d = D.make_lut4(lambda a, b, c, d: a and (not b) and c and d)
        clc_rxd_in = (D.CLC_UIO3 << 12) | (D.CLC_UIO2 << 8) | (D.CLC_UIO1 << 4) | D.CLC_UIO0
        await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO7, 1 | (1 << 1)])
        await host.write(D.clc_csr(1, 0), [lut_id, D.CLC_UIO6, 1 | (1 << 1)])
        await host.write(D.clc_csr(2, 0), [lut_sfd_d, clc_rxd_in, 1 | (1 << 1)])

        clk_rise_val = (0 << 11) | (1 << 5) | (1 << 4)
        clk_rise_msk = (1 << 11) | (1 << 5) | (1 << 4)
        et_win_val, et_win_msk = (1 << 14), (3 << 14)
        ptp_win_val, ptp_win_msk = (3 << 14), (3 << 14)
        any_win_val, any_win_msk = (1 << 14), (1 << 14)
        st_msk = 0x3000

        await host.write(D.tcam_csr(0, 0), [et_win_val | (0 << 12) | clk_rise_val | 0x8, et_win_msk | st_msk | clk_rise_msk | 0xF, D.pack_tcam_act(next_state=1, upd_state=1)])
        await host.write(D.tcam_csr(1, 0), [et_win_val | (1 << 12) | clk_rise_val | 0x8, et_win_msk | st_msk | clk_rise_msk | 0xF, D.pack_tcam_act(next_state=2, upd_state=1)])
        await host.write(D.tcam_csr(2, 0), [et_win_val | (2 << 12) | clk_rise_val | 0x7, et_win_msk | st_msk | clk_rise_msk | 0xF, D.pack_tcam_act(next_state=3, upd_state=1)])
        await host.write(D.tcam_csr(3, 0), [et_win_val | (3 << 12) | clk_rise_val | 0xF, et_win_msk | st_msk | clk_rise_msk | 0xF, D.pack_tcam_act(next_state=3, upd_state=1)])
        await host.write(D.tcam_csr(4, 0), [ptp_win_val | (3 << 12) | clk_rise_val | 0x0, ptp_win_msk | st_msk | clk_rise_msk | 0xF, D.pack_tcam_act(next_state=0, upd_state=1, cap_ts=1)])
        await host.write(D.tcam_csr(5, 0), [any_win_val | clk_rise_val, any_win_msk | clk_rise_msk, D.pack_tcam_act(next_state=0, upd_state=1)])
        await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

        t0_asm = V02Asm()
        t0_asm.label("wait_frame")
        t0_asm.wait("PIN_1", 2, tx="C0", oe="DIFF_DRV", ss="L1_0")
        t0_asm.wait("CLC", 0x4)
        t0_asm.wait("PIN_1", 1)
        t0_asm.wait("PIN_0", 1)
        t0_asm.set_x(23)
        t0_asm.label("mac_nibs")
        t0_asm.wait("PIN_1", 1)
        t0_asm.wait("PIN_0", 1)
        t0_asm.jnz_x("mac_nibs")
        t0_asm.set_x(3, tx="C1")
        t0_asm.label("et_nibs")
        t0_asm.wait("PIN_1", 1)
        t0_asm.wait("PIN_0", 1)
        t0_asm.jnz_x("et_nibs")
        t0_asm.insn(ss="L1_1")
        t0_asm.wait("PIN_1", 1)
        t0_asm.wait("PIN_0", 1)
        t0_asm.wait("PIN_0", 2, tx="C0", ss="L1_0")
        t0_asm.jmp("wait_frame")

        await host.load_program(0, t0_asm)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x0300)
        await host.write(D.thr_csr(0, D.T_LANEIN0), (5 << 8) | 0)
        await host.write(D.thr_csr(0, D.T_LANEIN1), 4)
        await host.write(D.csr_addr(D.PINSEL_BASE + 7), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 0, 1))

        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0x3F
        dut.uio_ext_val.value = 0x00
        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        await ClockCycles(dut.clk, 40)

        HALF = 16  # Exact 32 clks/nibble = 7.5 Mbps MII (matching test_v02_hft_real_protos!)

        async def send_l2_frame(ethertype: int, ptp_msg_type: int):
            dst_mac = bytes([0x01, 0x1B, 0x19, 0x00, 0x00, 0x00])
            src_mac = bytes([0x00, 0x11, 0x22, 0x33, 0x44, 0x55])
            frame = bytes([0x55] * 7 + [0xD5]) + dst_mac + src_mac + bytes([(ethertype >> 8) & 0xFF, ethertype & 0xFF, ptp_msg_type & 0xFF, 0x02, 0x00, 0x01])
            nibs = []
            for b in frame:
                nibs.append(b & 0xF)
                nibs.append((b >> 4) & 0xF)
            sync_edge_tmr = None
            for idx, nib in enumerate(nibs):
                dut.uio_ext_val.value = (1 << 4) | nib
                await ClockCycles(dut.clk, HALF)
                if idx == 16 + 28:  # 16 (Pre+SFD) + 28 (14B MAC+ET) = nibble #44 (PTP messageType)!
                    sync_edge_tmr = int(dut.user_project.timer24.value)
                dut.uio_ext_val.value = (1 << 5) | (1 << 4) | nib
                await ClockCycles(dut.clk, HALF)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 24)
            return sync_edge_tmr

        # 3 adversarial decoys -> TCAM Rule 4 (PTP Sync src=0xA4) MUST NOT fire!
        for et, mt in ((0x0800, 0x00), (0x88E7, 0x00), (0x88F7, 0x08)):
            await host.write(D.csr_addr(D.TCAM_CTRL), 0x0021)
            await ClockCycles(dut.clk, 97)
            await send_l2_frame(et, mt)
            tcap_hi = await host.read(D.csr_addr(D.TCAP_HI))
            src = (tcap_hi >> 8) & 0xFF
            assert src != 0xA4, f"Decoy ET={et:#06x} mt={mt:#x} falsely triggered PTP Sync TCAP (src=0xA4)! TCAP_HI={tcap_hi:#06x}"

        # 4 real L2 PTP Sync frames at prime-cycle gaps -> capture exact deltas!
        deltas = []
        for gap in (173, 419, 613, 887):
            await host.write(D.csr_addr(D.TCAM_CTRL), 0x0021)
            await ClockCycles(dut.clk, gap)
            wire_tmr = await send_l2_frame(0x88F7, 0x00)
            tcap_lo = await host.read(D.csr_addr(D.TCAP_LO))
            tcap_hi = await host.read(D.csr_addr(D.TCAP_HI))
            src = (tcap_hi >> 8) & 0xFF
            tcap = ((tcap_hi & 0xFF) << 16) | tcap_lo
            assert src == 0xA4, f"Expected TCAM Rule 4 src=0xA4, got {src:#04x}"
            delta = (tcap - wire_tmr) & 0xFFFFFF
            deltas.append(delta)

        jitter_clks = max(deltas) - min(deltas)
        assert jitter_clks <= 1, f"Expected <= 1 clk (16.67 ns) TCAP jitter under 1-clk doubt, got {jitter_clks} clks ({deltas})"
        _log_doubt_stats(dut, "l2_ptp", f"jitter_clks={jitter_clks} deltas={deltas}")

    @cocotb.test()
    async def test_doubt_10baset_dpll0_ieee_spec(dut):
        """Run 64-byte (512-bit) 10BASE-T Ethernet + DPLL0 at IEEE 802.3 spec
        nominal / +100 ppm under live random 0/1-clock (16.67 ns = 33.3% half-bit!)
        sampling-edge doubt to isolate jitter tolerance from extreme +-1.5% drift."""
        import random as _rnd
        import zlib as _zlib
        from v02_asm import assemble as _asm

        rng = _rnd.Random(0x10BA5E7)
        rx_words = [0x5555, 0xD555] + [rng.getrandbits(16) for _ in range(30)]
        rx_bytes = bytearray()
        for w in rx_words:
            rx_bytes += bytes([w & 0xFF, (w >> 8) & 0xFF])
        rx_bits = [(w >> b) & 1 for w in rx_words for b in range(16)]
        exp_crc32 = (_zlib.crc32(bytes(rx_bytes)) ^ 0xFFFFFFFF) & 0xFFFFFFFF

        rx_prog = _asm("""
        rx_init:
            insn crc=INIT
        word_loop:
            rpt 1, 16
            wait_dpll 0, 1 rx=SAMP_L0 crc=RX
            jflag NOT_EOF word_loop
            halt
        """)

        host = await HFT.reset_dut(dut)
        await host.set_wheel([0, 1, 2])
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
        dut.uio_ext_val.value = 0

        await host.load_program(1, rx_prog)
        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL0_BIT)
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)

        crc1_cfg = 31 | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 9)
        await host.write(D.csr_addr(D.CRC1_BASE + 0), crc1_cfg)
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0x8320, 0xEDB8])
        await host.write(D.csr_addr(D.CRC1_BASE + 3), [0xFFFF, 0xFFFF])

        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(rx_words))
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (1 << 2) | (1 << 3))

        # DPLL0: Manchester + diff_en, step=10923 (60MHz/10Mbps), gentle kp=1/4 (kp_shift=1) for noisy edges!
        await host.write(D.dpll_csr(0, 1), 10923)
        await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8))
        dpll_ctrl = (1 << 0) | (1 << 1) | (1 << 2) | (D.DPLL_START_CARRIER << 3) | (1 << 5) | (1 << 7) | (3 << 8)
        await host.write(D.dpll_csr(0, 0), dpll_ctrl)

        await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
        await ClockCycles(dut.clk, 12)

        half_bit_clks = (6.0 / 1.0001) / 2.0  # IEEE 802.3 +100 ppm
        total_half_bits = len(rx_bits) * 2
        total_clks = int(1.5 + total_half_bits * half_bit_clks) + 2
        for c in range(total_clks):
            t_rel = c - 1.5
            if t_rel < 0.0:
                dut.uio_ext_val.value = 0
            else:
                h_idx = int(t_rel / half_bit_clks)
                if h_idx >= total_half_bits:
                    dut.uio_ext_val.value = 0
                else:
                    bv = rx_bits[h_idx >> 1]
                    p, n = (1 - bv, bv) if (h_idx & 1) == 0 else (bv, 1 - bv)
                    dut.uio_ext_val.value = (p << 4) | (n << 5)
            await RisingEdge(dut.clk)
        dut.uio_ext_val.value = 0
        await ClockCycles(dut.clk, 120)

        dma_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        assert (dma_stat & (1 << 14)) != 0, f"10BASE-T IEEE+100ppm DMA incomplete: STAT={dma_stat:#06x}"
        got_words = await host.read(D.BE_SRAM_BASE + 0x000, len(rx_words))
        assert got_words == rx_words, f"10BASE-T IEEE+100ppm payload mismatch"
        c1_lo, c1_hi = await host.read(D.csr_addr(D.CRC1_BASE + 5), n=2)
        got_crc32 = (c1_hi << 16) | c1_lo
        assert got_crc32 == exp_crc32, f"10BASE-T IEEE+100ppm CRC32 mismatch"
        _log_doubt_stats(dut, "eth10b_ieee100ppm", f"crc32={got_crc32:#010x}")

    @cocotb.test()
    async def test_doubt_can20a(dut):
        """CAN 2.0A @ 1.00 Mbps under 1-clock random input doubt (Phase A full frame + Phase B 1-cyc TCAM arb kill).

        Identical to `test_v02_protocols.py:test_04_can20a_stuffing_crc15_arb_and_tcam_kill`, with the
        Phase B latency stopwatch gated on `sof_cyc >= 70` (when peer_tx actually drives dominant 0)
        so Pin-CLC0 correctly ignoring a pre-collision 1-clock TX/RX skew at `sof_cyc == 62` does not
        prematurely start the stopwatch!
        """
        import protocols as P
        from test_v02_protocols import reset_dut

        # --- PHASE A: Full Frame TX + Live HW CRC-15 + Simultaneous RX + ACK ---
        host = await reset_dut(dut)
        bundle = P.build_can20a()
        await host.load_bundle(bundle, start=False)

        can_id = 0x03E
        data_byte = 0x00
        words_9b, exp_bits27, exp_crc15 = P.pack_can20a_frame_words(can_id, data_byte)
        for w in words_9b:
            await host.write(D.thr_csr(0, D.T_TXDATA), w)

        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1
        wire_trace = []
        od_violations = 0

        async def can_transceiver_and_peer():
            nonlocal od_violations
            while (int(dut.user_project.t_running.value) & 1) == 0:
                await RisingEdge(dut.clk)
            started = False
            bit_cyc = 0
            bit_idx = 0
            all_unstuffed = exp_bits27 + [(exp_crc15 >> i) & 1 for i in range(14, -1, -1)]
            exp_stuffed = []
            run_pol = None
            run_cnt = 0
            for b in all_unstuffed:
                exp_stuffed.append(b)
                if b == run_pol:
                    run_cnt += 1
                else:
                    run_pol = b
                    run_cnt = 1
                if run_cnt == 5:
                    stuff = 1 - b
                    exp_stuffed.append(stuff)
                    run_pol = stuff
                    run_cnt = 1
            ack_slot_idx = len(exp_stuffed) + 1
            for _ in range(5000):
                await RisingEdge(dut.clk)
                oe0 = int(dut.uio_oe.value) & 1
                out0 = int(dut.uio_out.value) & 1
                if oe0 and out0:
                    od_violations += 1
                tx_wire = 0 if (oe0 and out0 == 0) else 1
                if not started and tx_wire == 0:
                    started = True
                    bit_cyc = 0
                    bit_idx = 0
                peer_tx = 1
                if started:
                    wire_trace.append(tx_wire)
                    if bit_idx == ack_slot_idx:
                        peer_tx = 0
                    bit_cyc += 1
                    if bit_cyc == 60:
                        bit_cyc = 0
                        bit_idx += 1
                dut.uio_ext_val.value = (tx_wire & peer_tx) << 1
                if started and int(dut.user_project.t_running.value) == 0:
                    await ClockCycles(dut.clk, 10)
                    break
            return exp_stuffed

        peer_task = cocotb.start_soon(can_transceiver_and_peer())
        await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))
        exp_stuffed = await peer_task

        assert od_violations == 0, f"CAN OD violation on {od_violations} cycles!"
        n_stuffed = len(exp_stuffed)
        assert len(wire_trace) >= (n_stuffed + 10) * 60, f"CAN trace too short: {len(wire_trace)}"
        decoded_stuffed = [wire_trace[i * 60 + 30] for i in range(n_stuffed)]
        assert decoded_stuffed == exp_stuffed, "CAN stuffed bitstream mismatch!"
        got_crc0 = await host.read(D.csr_addr(D.CRC0_BASE + 5))
        assert got_crc0 == exp_crc15, f"CAN TX CRC0 mismatch: exp {exp_crc15:#06x}, got {got_crc0:#06x}"
        ack_val = await host.read(D.thr_csr(0, D.T_RXDATA))
        assert ack_val == 0, f"Expected ACK=0, got {ack_val}"
        rx_words = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(3)]
        assert rx_words == words_9b, f"CAN RX words mismatch: exp {words_9b}, got {rx_words}"
        got_crc1 = await host.read(D.csr_addr(D.CRC1_BASE + 5))
        assert got_crc1 == 0x0000, f"CAN RX CRC1 syndrome non-zero: {got_crc1:#06x}"

        # --- PHASE B: 1-Cycle TCAM Arbitration-Loss Kill (CLC0 PROP_SEG guarded) ---
        host = await reset_dut(dut)
        bundle_arb = P.build_can20a()
        await host.load_bundle(bundle_arb, start=False)
        arb_words, _, _ = P.pack_can20a_frame_words(0x400, 0x55)
        for w in arb_words:
            await host.write(D.thr_csr(0, D.T_TXDATA), w)
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1
        kill_lat = None

        async def arb_loser_monitor():
            nonlocal kill_lat
            while (int(dut.user_project.t_running.value) & 1) == 0:
                await RisingEdge(dut.clk)
            sof_seen = False
            sof_cyc = 0
            s2_coll_cyc = None
            prev_s2 = 0
            for cyc in range(600):
                await RisingEdge(dut.clk)
                oe0 = int(dut.uio_oe.value) & 1
                out0 = int(dut.uio_out.value) & 1
                tx_wire = 0 if (oe0 and out0 == 0) else 1
                if not sof_seen and tx_wire == 0:
                    sof_seen = True
                    sof_cyc = 0
                peer_tx = 1
                if sof_seen:
                    sof_cyc += 1
                    if sof_cyc >= 70:
                        peer_tx = 0
                dut.uio_ext_val.value = (tx_wire & peer_tx) << 1
                s2 = int(dut.user_project.uio_s2.value)
                # Start latency stopwatch ONLY once peer_tx==0 collision has been injected (`sof_cyc >= 70`)!
                if (
                    s2_coll_cyc is None
                    and sof_cyc >= 70
                    and ((s2 >> 2) & 1) == 1
                    and (prev_s2 & 1) == 1
                    and (s2 & 1) == 1
                    and ((s2 >> 1) & 1) == 0
                ):
                    s2_coll_cyc = cyc
                elif s2_coll_cyc is not None and kill_lat is None:
                    tcam_ovr = int(dut.user_project.u_pin_fe.ovr_hold_en.value) & 1
                    if tcam_ovr == 1 and oe0 == 0:
                        kill_lat = cyc - s2_coll_cyc
                        break
                prev_s2 = s2

        arb_task = cocotb.start_soon(arb_loser_monitor())
        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        await arb_task
        await ClockCycles(dut.clk, 20)
        assert kill_lat == 1, f"Expected 1-cycle (16.7 ns) TCAM CAN Arbitration Kill, got {kill_lat} cycles!"
        t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
        assert (t0_ctrl & (1 << 7)) != 0 and (t0_ctrl & 0x3) == 0x2, f"T0 not trapped/halted: {t0_ctrl:#06x}"
        _log_doubt_stats(dut, "can20a_1mbps", f"crc15={got_crc0:#06x} kill_lat_clks={kill_lat}")


# =============================================================================
# CLI Orchestrator: Compile `tb_v02_input_doubt.v` & Run Multi-Seed Matrix
# =============================================================================
def _cocotb_cfg() -> Tuple[str, str, str, str]:
    cc = lambda *a: subprocess.check_output(["python3", "-m", "cocotb_tools.config", *a], text=True).strip()
    return (
        cc("--lib-entry", "vpi", "icarus"),
        cc("--libpython"),
        cc("--pygpi-entry-point"),
        cc("--python-bin"),
    )


def parse_cocotb_xml(xml_path: Path) -> Tuple[int, int, List[str]]:
    if not xml_path.exists():
        return 0, 1, ["missing_xml"]
    tree = ET.parse(xml_path)
    root = tree.getroot()
    total = 0
    failed = []
    for tc in root.iter("testcase"):
        total += 1
        if tc.find("failure") is not None or tc.find("error") is not None:
            failed.append(tc.attrib.get("name", "unknown"))
    return total, len(failed), failed


def run_one_doubt_sim(
    vvp_path: Path,
    work_dir: Path,
    cc_info: Tuple[str, str, str, str],
    proto_key: str,
    test_module: str,
    test_filter: str,
    seed: int,
    doubt_en: int,
    doubt_corr: int,
    doubt_mask: str,
    is_local_cocotb: bool,
) -> Dict[str, object]:
    vpi_entry, libpython, pygpi_ep, pybin = cc_info
    lbl = f"{proto_key}_c{doubt_corr}_s{seed}_e{doubt_en}"
    xml_path = work_dir / f"res_doubt_{lbl}.xml"
    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["COCOTB_TEST_MODULES"] = test_module
    env["COCOTB_TOPLEVEL"] = "tb_v02"
    env["COCOTB_RESULTS_FILE"] = str(xml_path)
    env["COCOTB_LOG_LEVEL"] = "INFO"
    env["COCOTB_TEST_FILTER"] = test_filter
    if is_local_cocotb:
        env["INPUT_DOUBT_COCOTB"] = "1"
    py_paths = [work_dir, _V02_TEST, _V02_SW, _V02_EX, _V01_SW]
    env["PYTHONPATH"] = ":".join(str(p) for p in py_paths) + ":" + env.get("PYTHONPATH", "")

    plusargs = [
        f"+DOUBT_EN={doubt_en}",
        f"+DOUBT_SEED={seed}",
        f"+DOUBT_CORR={doubt_corr}",
        f"+DOUBT_MASK={doubt_mask}",
    ]
    t0 = time.monotonic()
    try:
        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path), *plusargs],
            cwd=work_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=90,
        )
        timed_out = False
        out = p.stdout + "\n" + p.stderr
        rc = p.returncode
    except subprocess.TimeoutExpired as exc:
        timed_out = True
        out = (exc.stdout or "") + "\n" + (exc.stderr or "")
        rc = -1
    elapsed = round(time.monotonic() - t0, 2)

    total, n_fail, failed = parse_cocotb_xml(xml_path)
    passed = (not timed_out) and (rc == 0) and (total > 0) and (n_fail == 0)

    # Extract optional DOUBT_STATS & clean XML failure message
    m_st = re.search(r"\[DOUBT_STATS\]\s+(.+)", out)
    extra_stats = m_st.group(1).strip() if m_st else ""
    err_excerpt = ""
    if not passed and xml_path.exists():
        try:
            r = ET.parse(xml_path).getroot()
            for tc in r.iter("testcase"):
                fl = tc.find("failure")
                if fl is not None:
                    err_excerpt = (fl.attrib.get("message", "") or fl.text or "").splitlines()[0][:140]
                    break
        except Exception:
            pass
    if not passed and not err_excerpt:
        err_excerpt = "TIMEOUT" if timed_out else out[-140:].strip()

    return {
        "proto": proto_key,
        "seed": seed,
        "doubt_en": bool(doubt_en),
        "doubt_corr": doubt_corr,
        "doubt_mask": doubt_mask,
        "passed": passed,
        "elapsed_s": elapsed,
        "extra_stats": extra_stats,
        "error_excerpt": err_excerpt,
    }


def main() -> int:
    work_dir = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description="BRAAVOS v0.3 Random 1-Clock Input Uncertainty Stress Suite")
    ap.add_argument("--seeds", type=str, default="1,42,1337,2026,9001", help="Comma-separated PRNG seeds")
    ap.add_argument("--workers", type=int, default=4, help="Parallel vvp workers")
    ap.add_argument("--only", type=str, default="", help="Optional comma-separated protocol keys to run")
    ap.add_argument("--merge-into", type=Path, default=None, help="Optional existing results JSON to update in place")
    ap.add_argument("--json-out", type=Path, default=work_dir / "input_doubt_v03_results.json")
    args = ap.parse_args()

    seeds = [int(s.strip()) for s in args.seeds.split(",") if s.strip()]
    only_keys = {k.strip() for k in args.only.split(",") if k.strip()}
    vvp_path = work_dir / "sim_input_doubt.vvp"

    # Compile unmodified BRAAVOS v0.3 RTL + tb_v02_input_doubt.v
    sram_dir = _REPO_ROOT / "test" / "sram_model"
    v01_src = _REPO_ROOT / "src"
    v02_rtl = _V02_DIR / "rtl"
    sources = [
        sram_dir / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        sram_dir / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        v01_src / "braavos_host_spi.v",
        v01_src / "braavos_fifo.v",
        v01_src / "braavos_crc.v",
        v01_src / "braavos_byte_engine.v",
        v02_rtl / "braavos_v02_barrel_core.v",
        v02_rtl / "braavos_v02_pin_fe.v",
        v02_rtl / "braavos_v02_la_fuzzer.v",
        v02_rtl / "braavos_v02_dpll.v",
        v02_rtl / "ext1_pin_glitch_filter.v",
        v02_rtl / "ext2_thread_xbar_dma.v",
        v02_rtl / "ext3_tcam_auto_fuzzer.v",
        v02_rtl / "braavos_pair.v",
        v02_rtl / "braavos_v02_top.v",
        work_dir / "tb_v02_input_doubt.v",
    ]
    print("[1/2] Compiling unmodified BRAAVOS v0.3 RTL with tb_v02_input_doubt.v...", flush=True)
    t_cmp = time.monotonic()
    cp = subprocess.run(
        [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{v02_rtl}", "-s", "tb_v02", "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        capture_output=True,
        text=True,
    )
    if cp.returncode != 0:
        raise SystemExit(f"iverilog failed:\n{cp.stderr}")
    print(f"      Compiled {vvp_path.name} in {time.monotonic() - t_cmp:.2f}s.", flush=True)

    cc_info = _cocotb_cfg()

    # Protocol suite matrix:
    # (key, label, test_module, test_filter, corr, mask, is_local, bit_clks, margin_note)
    PROTO_SUITES = [
        ("uart_115k_1p5m",    "UART 115.2k + 1.50 Mbps",           "test_v02_protocols",    "test_01_uart_full_duplex",                           0, "ff", False, 40.0,  "1 clk = 0.19% @ 115.2k, 2.50% @ 1.50 Mbps"),
        ("spi_modes_0_3",     "SPI Modes 0..3",                    "test_v02_protocols",    "test_02_spi_all_4_modes_zero_glitch",                0, "ff", False, 16.0,  "1 clk = 12.5% of 8-clk half-SCLK"),
        ("i2c_full_tcam",     "I2C Controller+Target+TCAM",        "test_v02_protocols",    "test_03_i2c_full_controller_target_tcam_clc_stretch", 0, "ff", False, 160.0, "1 clk = 1.25% of 80-clk half-SCL"),
        ("can20a_1mbps_corr", "CAN 2.0A 1.00 Mbps (bus-edge)",     "test_v03_input_doubt",  "test_doubt_can20a",                                  1, "ff", True,  60.0,  "1 clk = 1.67% of 60-clk bit cell (CLC0 sustain=4 guarded)"),
        ("can20a_1mbps_ind",  "CAN 2.0A 1.00 Mbps (TX/RX skew!)",  "test_v03_input_doubt",  "test_doubt_can20a",                                  0, "ff", True,  60.0,  "Independent 1-clk TX-vs-RX skew (CLC0 sustain=4 guarded)"),
        ("usb11_dpll0_corr",  "USB 1.1 LS + DPLL0 (diff-pair)",    "test_v02_dpll_ext",     "test_02_dpll_usb11_ls_32byte_nrzi_destuff_drift",    1, "ff", False, 40.0,  "1 clk = 2.50% of 40-clk bit (+-1.5% drift + edge doubt)"),
        ("usb11_dpll0_ind",   "USB 1.1 LS + DPLL0 (D+/D- skew)",   "test_v02_dpll_ext",     "test_02_dpll_usb11_ls_32byte_nrzi_destuff_drift",    0, "ff", False, 40.0,  "Independent 1-clk D+/D- skew (+-1.5% drift -> transient SE0)"),
        ("eth10b_ieee_corr",  "10BASE-T + DPLL0 (IEEE +100ppm)",   "test_v03_input_doubt",  "test_doubt_10baset_dpll0_ieee_spec",                 1, "ff", True,  6.0,   "1 clk = 33.3% of 3-clk half-bit (66.7% pk-pk @ IEEE spec!)"),
        ("eth10b_drift_corr", "10BASE-T + DPLL0 (+-1.5% extreme)", "test_v02_dpll_ext",     "test_01_dpll_10baset_64byte_continuous_drift",       1, "ff", False, 6.0,   "1 clk = 33.3% half-bit STACKED on +-1.5% drift (beyond cliff)"),
        ("ouch_7p5m_ind",     "NASDAQ OUCH 7.5M (6-pin skew)",     "test_v03_input_doubt",  "test_doubt_nasdaq_ouch",                             0, "3f", True,  16.0,  "1 clk = 12.5% of 8-clk half-CLK (independent 6-pin skew)"),
        ("l2_ptp_ind",        "IEEE 1588v2 L2 PTP (6-pin skew)",   "test_v03_input_doubt",  "test_doubt_l2_ptp",                                  0, "3f", True,  16.0,  "1 clk = 12.5% of 8-clk half-CLK (<=16.67 ns TCAP jitter)"),
    ]

    active_suites = [s for s in PROTO_SUITES if (not only_keys or s[0] in only_keys)]
    jobs = []
    for key, _lbl, mod, flt, corr, mask, is_loc, _bc, _note in active_suites:
        for s in seeds:
            jobs.append((key, mod, flt, s, 1, corr, mask, is_loc))

    print(
        f"[2/2] Running {len(jobs)} live 1-clock random input-doubt simulations "
        f"({len(active_suites)} protocol configs x {len(seeds)} seeds, {args.workers} workers)...",
        flush=True,
    )
    t_run = time.monotonic()
    all_runs: List[Dict[str, object]] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as ex:
        futs = [
            ex.submit(run_one_doubt_sim, vvp_path, work_dir, cc_info, *j)
            for j in jobs
        ]
        for fut in concurrent.futures.as_completed(futs):
            r = fut.result()
            all_runs.append(r)

    total_elapsed = round(time.monotonic() - t_run, 2)

    # Aggregate per-protocol summary (optionally merging into existing full-suite JSON)
    by_proto: Dict[str, Dict[str, object]] = {}
    if args.merge_into and args.merge_into.exists():
        prev = json.loads(args.merge_into.read_text(encoding="utf-8"))
        by_proto.update(prev.get("protocols", {}))

    for key, lbl, mod, flt, corr, mask, is_loc, bc, note in active_suites:
        pruns = sorted([r for r in all_runs if r["proto"] == key], key=lambda x: x["seed"])
        n_pass = sum(1 for r in pruns if r["passed"])
        n_tot = len(pruns)
        pct = round(100.0 * n_pass / n_tot, 1) if n_tot else 0.0
        by_proto[key] = {
            "label": lbl,
            "test_module": mod,
            "test_filter": flt,
            "doubt_mode": "correlated_bus" if corr else "independent_per_pin",
            "bit_clks_at_60mhz": bc,
            "one_clk_pct_of_bit": round(100.0 / bc, 2),
            "timing_margin_note": note,
            "seeds_passed": n_pass,
            "seeds_total": n_tot,
            "pass_rate_pct": pct,
            "runs": pruns,
        }
        status = f"{n_pass}/{n_tot} ({pct:5.1f}%)"
        extra = f" | {pruns[0]['extra_stats']}" if pruns and pruns[0].get("extra_stats") else ""
        fail_ex = next((r["error_excerpt"] for r in pruns if not r["passed"]), "")
        if fail_ex:
            extra += f" | first_fail: {fail_ex[:90]}"
        print(f"      {lbl:<36s} {status:<14s} [{note}]{extra}", flush=True)

    tot_runs = sum(int(p["seeds_total"]) for p in by_proto.values())
    tot_pass = sum(int(p["seeds_passed"]) for p in by_proto.values())
    payload = {
        "target": "BRAAVOS v0.3 Unmodified RTL under Live Random 0/1-Clock (16.67 ns) Input Uncertainty",
        "clock_hz": 60_000_000,
        "uncertainty_ns": 16.67,
        "seeds": seeds,
        "total_elapsed_s": total_elapsed,
        "protocols": by_proto,
        "summary": {
            "total_protocol_seed_runs": tot_runs,
            "total_passed": tot_pass,
            "overall_pass_rate_pct": round(100.0 * tot_pass / tot_runs, 1) if tot_runs else 0.0,
        },
    }
    args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved Input-Doubt Stress Suite results to {args.json_out} ({tot_pass}/{tot_runs} runs PASS, {total_elapsed}s)", flush=True)
    return 0


if __name__ == "__main__":
    if os.environ.get("INPUT_DOUBT_COCOTB") != "1":
        raise SystemExit(main())
