# SPDX-License-Identifier: Apache-2.0
"""BRAAVOS v0.1 Live Pain-Test Suite (Track 1).

Empirically exercises real BRAAVOS v0.1 Verilog RTL against hard protocol
requirements and measures exact cycle widths, sample points, differential
pair integrity, 10BASE-T bitrate/duty cycle, and ISA/store walls.
"""

import json
import os
import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from braavos_host import reset, R
from braavos.bitasm import assemble
import audit_isa

SUMMARY_PATH = os.path.join(os.path.dirname(__file__), "pain_results.json")
RESULTS = {}


def _save_result(key, data):
    RESULTS[key] = data
    with open(SUMMARY_PATH, "w") as f:
        json.dump(RESULTS, f, indent=2)


def _eng_handle(dut, e):
    """Return cocotb handle to bit-engine instance e."""
    return dut.user_project.g_eng[e].u_eng


def _run_length_encode(samples):
    """Return list of (level, duration_clocks) from a list of 0/1 samples."""
    if not samples:
        return []
    out = []
    cur, cnt = samples[0], 1
    for s in samples[1:]:
        if s == cur:
            cnt += 1
        else:
            out.append((cur, cnt))
            cur, cnt = s, 1
    out.append((cur, cnt))
    return out


# ===========================================================================
# TEST A: Bit-stuffing TX & RX timing bug (CAN 5-bit & USB 6-ones)
# ===========================================================================

TX_STUFF_2TICK = """
        set l0=1
        pull block
        ld x 15
bit:    out l0 tsr
        jmp x-- bit
        out l0 1
        halt
"""

TX_CAN_ARB_3TICK = """
        set l0=1
        pull block
        ld x 15
bit:    out l0 tsr
        in l0
        jmp x-- bit
        out l0 1
        halt
"""


@cocotb.test()
async def test_a1_can_tx_stuffing_timing(dut):
    """Test A1: CAN 5-bit TX stuffing in 2-tick/bit and 3-tick/bit (arb) loops."""
    h = await reset(dut)
    div = 8

    # --- Case 1: standard 2-tick/bit loop (normal bit = 2*8 = 16 clocks) ---
    # 0x03F2 MSB-first = 00000 0 11111 1 0010
    # After 5 zeros -> stuff '1' (isolated between zeros!)
    # After 5 ones  -> stuff '0' (isolated between ones!)
    prog2 = assemble(TX_STUFF_2TICK, origin=0)
    await h.setup_engine(
        0, prog2, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=False, autopull=False, autopush=False),
        code=R.code_cfg(tx="raw", stuff_n=5, ones_only=False, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    await h.write(R.eng(0, R.E_TXFIFO), 0x03F2)
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples = []
    eng0 = _eng_handle(dut, 0)
    for _ in range(500):
        await RisingEdge(dut.clk)
        samples.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples) > 40:
            break

    # Strip leading idle '1' and trailing idle '1'
    rle = _run_length_encode(samples)
    active = rle[1:-1] if (rle and rle[0][0] == 1 and rle[-1][0] == 1) else rle
    expected_2tick = [
        (0, 80),  # five 0s (5 * 16)
        (1, 16),  # STUFF 1 (expected 16 clks)
        (0, 16),  # 0
        (1, 80),  # five 1s (5 * 16)
        (0, 16),  # STUFF 0 (expected 16 clks)
        (1, 16),  # 1
        (0, 32),  # two 0s (2 * 16)
        (1, 16),  # 1
        (0, 16),  # 0
    ]
    stuff1_clks_2t = active[1][1]
    stuff2_clks_2t = active[4][1]
    dut._log.info(f"[Test A1 2-tick CAN TX] active pulses (level, clks): {active}")
    dut._log.info(
        f"[Test A1 2-tick CAN TX] normal bit = 16 clks; stuff#1 = {stuff1_clks_2t} clks "
        f"({100.0*stuff1_clks_2t/16:.1f}%), stuff#2 = {stuff2_clks_2t} clks ({100.0*stuff2_clks_2t/16:.1f}%)"
    )

    # --- Case 2: 3-tick/bit CAN arbitration loop (out + in + jmp, normal bit = 3*8 = 24 clks) ---
    prog3 = assemble(TX_CAN_ARB_3TICK, origin=0)
    await h.setup_engine(
        0, prog3, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=False, autopull=False, autopush=False),
        code=R.code_cfg(tx="raw", stuff_n=5, ones_only=False, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
        lanein0=R.lane_in(R.LOOP_UO(0)),
    )
    await h.write(R.eng(0, R.E_TXFIFO), 0x03F2)
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples3 = []
    for _ in range(700):
        await RisingEdge(dut.clk)
        samples3.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples3) > 40:
            break
    rle3 = _run_length_encode(samples3)
    active3 = rle3[1:-1] if (rle3 and rle3[0][0] == 1 and rle3[-1][0] == 1) else rle3
    stuff1_clks_3t = active3[1][1]
    stuff2_clks_3t = active3[4][1]
    dut._log.info(f"[Test A1 3-tick CAN Arb TX] active pulses (level, clks): {active3}")
    dut._log.info(
        f"[Test A1 3-tick CAN Arb TX] normal bit = 24 clks; stuff#1 = {stuff1_clks_3t} clks "
        f"({100.0*stuff1_clks_3t/24:.1f}%), stuff#2 = {stuff2_clks_3t} clks ({100.0*stuff2_clks_3t/24:.1f}%)"
    )

    # Confirm empirically that the RTL bug produces half-width (2-tick) and third-width (3-tick) stuff bits
    assert active[0] == (0, 80) and active[3] == (1, 80)
    assert stuff1_clks_2t == 8 and stuff2_clks_2t == 8, f"expected 8-clk buggy stuff bits, got {active}"
    assert active3[0] == (0, 120) and active3[3] == (1, 120)
    assert stuff1_clks_3t == 8 and stuff2_clks_3t == 8, f"expected 8-clk buggy stuff bits, got {active3}"

    _save_result("test_a1_can_tx_stuffing", {
        "bug_confirmed": True,
        "div": div,
        "word_hex": "0x03F2",
        "two_tick_normal_bit_clks": 16,
        "two_tick_stuff_bit_clks": [stuff1_clks_2t, stuff2_clks_2t],
        "two_tick_pulses": active,
        "two_tick_expected_pulses": expected_2tick,
        "three_tick_normal_bit_clks": 24,
        "three_tick_stuff_bit_clks": [stuff1_clks_3t, stuff2_clks_3t],
        "three_tick_pulses": active3,
    })


@cocotb.test()
async def test_a2_usb_tx_stuffing_timing(dut):
    """Test A2: USB NRZI 6-ones TX stuffing in 2-tick/bit loop."""
    h = await reset(dut)
    div = 8
    # 0x3F7E LSB-first: 0, 111111, 0, 111111, 0, 0
    # Starting from lane_val=1 (J):
    # bit0=0 -> toggle to 0 (16 clks)
    # bits1..6=111111 -> stays 0 (+96 clks -> 112 clks LOW)
    # stuff 0 -> toggle to 1 (EXPECTED 16 clks, ACTUAL 8 clks!)
    # bit7=0 -> toggle to 0 (16 clks)
    # bits8..13=111111 -> stays 0 (+96 clks -> 112 clks LOW)
    # stuff 0 -> toggle to 1 (EXPECTED 16 clks, ACTUAL 8 clks!)
    # bit14=0 -> toggle to 0 (16 clks)
    # bit15=0 -> toggle to 1 (idle)
    prog = assemble(TX_STUFF_2TICK, origin=0)
    await h.setup_engine(
        0, prog, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=True, autopull=False, autopush=False),
        code=R.code_cfg(tx="nrzi", stuff_n=6, ones_only=True, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    await h.write(R.eng(0, R.E_TXFIFO), 0x3F7E)
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples = []
    eng0 = _eng_handle(dut, 0)
    for _ in range(600):
        await RisingEdge(dut.clk)
        samples.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples) > 40:
            break

    rle = _run_length_encode(samples)
    active = rle[1:-1] if (rle and rle[0][0] == 1 and rle[-1][0] == 1) else rle
    stuff1_clks = active[1][1]
    stuff2_clks = active[3][1]
    dut._log.info(f"[Test A2 USB NRZI TX] active pulses (level, clks): {active}")
    dut._log.info(
        f"[Test A2 USB NRZI TX] normal bit = 16 clks; stuff#1 = {stuff1_clks} clks "
        f"({100.0*stuff1_clks/16:.1f}%), stuff#2 = {stuff2_clks} clks ({100.0*stuff2_clks/16:.1f}%)"
    )

    assert active[0] == (0, 112) and active[2] == (0, 112)
    assert stuff1_clks == 8 and stuff2_clks == 8, f"expected 8-clk USB stuff pulses, got {active}"

    _save_result("test_a2_usb_tx_stuffing", {
        "bug_confirmed": True,
        "div": div,
        "word_hex": "0x3F7E",
        "normal_bit_clks": 16,
        "stuff_bit_clks": [stuff1_clks, stuff2_clks],
        "pulses": active,
    })


CAN_RX_2TICK = """
        ld x 15
        wait fall l0 resync
bit:    in l0 dec
        jmp x-- bit
        push
        halt
"""

USB_RX_2TICK = """
        wait fall l0 resync
        nop
        ld x 15
bit:    in l0 dec
        jmp x-- bit
        push
        halt
"""


def can_stuff_bits(bits):
    """Insert CAN 5-bit stuff bits (opposite polarity after 5 equal bits)."""
    out = []
    last, run = None, 0
    for b in bits:
        out.append(b)
        if b == last:
            run += 1
        else:
            last, run = b, 1
        if run == 5:
            sb = 1 - b
            out.append(sb)
            last, run = sb, 1
    return out


def usb_stuff_and_nrzi(bits, init_line=1):
    """Insert USB 6-ones stuff zeros, then NRZI encode (0=toggle, 1=keep)."""
    stuffed = []
    ones = 0
    for b in bits:
        stuffed.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed.append(0)
                ones = 0
        else:
            ones = 0
    line = init_line
    wire = []
    for b in stuffed:
        if b == 0:
            line = 1 - line
        wire.append(line)
    return stuffed, wire


async def _drive_wire_and_trace_rx(dut, host, eng_idx, wire_bits, bit_clks):
    """Drive uniform-width wire_bits on ui[0], tracing every IN sample relative to lin[0] edges."""
    eng = _eng_handle(dut, eng_idx)
    lin_start = None
    in_events = []

    async def monitor():
        nonlocal lin_start
        cyc = 0
        prev_lin = 1
        while True:
            await RisingEdge(dut.clk)
            lin0 = int(eng.lin.value) & 1
            if lin_start is None and prev_lin == 1 and lin0 == 0:
                lin_start = cyc
            prev_lin = lin0
            issue = int(eng.issue.value)
            op = int(eng.op.value)
            if issue and op == 3 and lin_start is not None:  # OP_IN = 3
                rel = cyc - lin_start
                bit_idx = rel // bit_clks
                bit_off = rel % bit_clks
                in_events.append({
                    "rel_clk": rel,
                    "wire_bit_idx": bit_idx,
                    "offset_in_bit": bit_off,
                    "lin0": lin0,
                    "is_stuff": int(eng.is_stuff.value),
                    "rx_run": int(eng.rx_run.value),
                    "pc": int(eng.pc.value),
                })
            cyc += 1

    mon = cocotb.start_soon(monitor())
    for b in wire_bits:
        host.set_inputs(b)
        await ClockCycles(dut.clk, bit_clks)
    host.set_inputs(1)
    await ClockCycles(dut.clk, bit_clks * 4)
    mon.cancel()
    return in_events


@cocotb.test()
async def test_a3_rx_destuff_sync_loss(dut):
    """Test A3: CAN & USB RX destuffing on spec-compliant uniform-width stuffed bitstreams."""
    h = await reset(dut)
    h.set_inputs(1)
    div = 8
    bit_clks = 2 * div  # 16 clocks per wire bit

    # --- CAN RX (MSB-first 0x03F2 = 00000 0 11111 1 0010) ---
    can_word = 0x03F2
    can_data_bits = [(can_word >> (15 - i)) & 1 for i in range(16)]
    can_wire_bits = can_stuff_bits(can_data_bits)
    # Append 2 trailing recessive bits
    can_wire_bits_tx = can_wire_bits + [1, 1]

    can_results = {}
    for dpll in (False, True):
        h.set_inputs(1)
        await ClockCycles(dut.clk, 10)
        prog = assemble(CAN_RX_2TICK, origin=0)
        await h.setup_engine(
            1, prog, div=div,
            shift=R.shift_cfg(rx_bits=16, rx_lsb=False, autopull=False, autopush=False),
            code=R.code_cfg(rx="raw", stuff_n=5, ones_only=False, rx_destuff=True, dpll=dpll, dpll_lane=0),
            lanein0=R.lane_in(R.ui(0)),
        )
        await h.write(R.glob(R.G_CTRL), 0b0010)
        await ClockCycles(dut.clk, 10)
        events = await _drive_wire_and_trace_rx(dut, h, 1, can_wire_bits_tx, bit_clks)
        got = await h.read(R.eng(1, R.E_RXFIFO))
        status = await h.read(R.eng(1, R.E_STATUS))
        err_flag = bool(status & 0x4)
        sample_offsets = [e["offset_in_bit"] for e in events]
        dut._log.info(
            f"[Test A3 CAN RX dpll={dpll}] want={can_word:#06x} got={got:#06x} err={err_flag} "
            f"sample_offsets={sample_offsets}"
        )
        can_results[f"dpll_{int(dpll)}"] = {
            "want_hex": f"{can_word:#06x}",
            "got_hex": f"{got:#06x}",
            "corrupted": got != can_word,
            "err_flag": err_flag,
            "sample_offsets_in_16clk_bit": sample_offsets,
            "first_stuff_event_idx": next((i for i, e in enumerate(events) if e["is_stuff"]), None),
            "events": events,
        }

    # --- USB NRZI RX (LSB-first 0x3F7E = 0,111111,0,111111,0,0 preceded by SYNC bit '0') ---
    usb_word = 0x3F7E
    usb_data_bits = [(usb_word >> i) & 1 for i in range(16)]
    _, usb_wire_data = usb_stuff_and_nrzi(usb_data_bits, init_line=0)  # after SYNC bit drove 0
    usb_wire_bits_tx = [0] + usb_wire_data + [1, 1]  # [0] is SYNC (1->0 fall), then 18 stuffed NRZI bits

    usb_results = {}
    for dpll in (False, True):
        h.set_inputs(1)
        await ClockCycles(dut.clk, 10)
        prog = assemble(USB_RX_2TICK, origin=0)
        await h.setup_engine(
            1, prog, div=div,
            shift=R.shift_cfg(rx_bits=16, rx_lsb=True, autopull=False, autopush=False),
            code=R.code_cfg(rx="nrzi", stuff_n=6, ones_only=True, rx_destuff=True, dpll=dpll, dpll_lane=0),
            lanein0=R.lane_in(R.ui(0)),
        )
        await h.write(R.glob(R.G_CTRL), 0b0010)
        await ClockCycles(dut.clk, 10)
        events = await _drive_wire_and_trace_rx(dut, h, 1, usb_wire_bits_tx, bit_clks)
        got = await h.read(R.eng(1, R.E_RXFIFO))
        status = await h.read(R.eng(1, R.E_STATUS))
        err_flag = bool(status & 0x4)
        sample_offsets = [e["offset_in_bit"] for e in events]
        dut._log.info(
            f"[Test A3 USB RX dpll={dpll}] want={usb_word:#06x} got={got:#06x} err={err_flag} "
            f"sample_offsets={sample_offsets}"
        )
        usb_results[f"dpll_{int(dpll)}"] = {
            "want_hex": f"{usb_word:#06x}",
            "got_hex": f"{got:#06x}",
            "corrupted": got != usb_word,
            "err_flag": err_flag,
            "sample_offsets_in_16clk_bit": sample_offsets,
            "first_stuff_event_idx": next((i for i, e in enumerate(events) if e["is_stuff"]), None),
            "events": events,
        }

    # Verify sync loss empirically: without DPLL, offset jumps from 8 -> 0 right after stuff bit!
    assert can_results["dpll_0"]["corrupted"], "Expected CAN RX (dpll=0) corruption after stuff bit"
    assert usb_results["dpll_0"]["corrupted"], "Expected USB RX (dpll=0) corruption after stuff bit"

    _save_result("test_a3_rx_destuff_desync", {
        "bug_confirmed": True,
        "bit_clks": bit_clks,
        "can_wire_len": len(can_wire_bits),
        "usb_wire_len": len(usb_wire_data),
        "can": can_results,
        "usb": usb_results,
    })


# ===========================================================================
# TEST B: Differential Manchester phase-0 bug (cfg_ss[2]=1 + CODE_MAN)
# ===========================================================================

MAN_TIGHT_WRAP = """
.wrap_target
        out l0 tsr
.wrap
"""


@cocotb.test()
async def test_b_diff_manchester_phase0_bug(dut):
    """Test B: Differential Manchester (cfg_ss[2]=1 + CODE_MAN) phase-0 l1 update missing."""
    h = await reset(dut)
    div = 8  # 8 clocks per half-bit (16 clocks per bit)
    prog = assemble(MAN_TIGHT_WRAP, origin=0)
    await h.setup_engine(
        0, prog, div=div,
        shift=R.shift_cfg(tx_bits=8, tx_lsb=False, autopull=True, autopush=False),
        code=R.code_cfg(tx="manchester", manchester_thomas=False),
        lanecfg=R.lane_cfg({0: {"oe"}, 1: {"oe"}}),
        sscfg=0b100,  # cfg_ss[2] = 1: differential pair on l0/l1
    )
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    await h.write(R.glob(R.G_PINSEL) + R.uo(1), R.pinsel(0, 1))

    # Send 0x3C (0011_1100: starts with 0, has repeated 0s and 1s) and 0xAA (1010_1010: alternating)
    tx_bytes = [0x3C, 0xAA]
    for b in tx_bytes:
        await h.write(R.eng(0, R.E_TXFIFO), b)

    eng0 = _eng_handle(dut, 0)
    half_bits = []

    async def capture_half_bits():
        while len(half_bits) < 32:
            await RisingEdge(dut.clk)
            if int(eng0.run.value) and int(eng0.issue.value):
                # Skip stall ticks where TX FIFO is empty
                if int(eng0.need_load.value) and int(eng0.txf_empty.value):
                    continue
                ph = int(eng0.phase.value)
                # Advance 1 clock so NBA updates uo_out, then sample mid-half-bit
                await ClockCycles(dut.clk, div // 2)
                uo = int(dut.uo_out.value)
                l0 = (uo >> 0) & 1
                l1 = (uo >> 1) & 1
                half_bits.append((ph, l0, l1))

    cap_task = cocotb.start_soon(capture_half_bits())
    await h.write(R.glob(R.G_CTRL), 0b0001)
    await cap_task
    await h.write(R.glob(R.G_CTRL), 0b0001 << 4)  # stop engine 0

    bits_sent = [(b >> (7 - i)) & 1 for b in tx_bytes for i in range(8)]
    per_bit = []
    ph0_pass = ph0_fail = ph1_pass = ph1_fail = 0
    for idx, bit_val in enumerate(bits_sent):
        ph0, p0_l0, p0_l1 = half_bits[2 * idx]
        ph1, p1_l0, p1_l1 = half_bits[2 * idx + 1]
        assert ph0 == 0 and ph1 == 1
        p0_ok = (p0_l1 == (1 - p0_l0))
        p1_ok = (p1_l1 == (1 - p1_l0))
        if p0_ok:
            ph0_pass += 1
        else:
            ph0_fail += 1
        if p1_ok:
            ph1_pass += 1
        else:
            ph1_fail += 1
        per_bit.append({
            "bit_idx": idx,
            "data_bit": bit_val,
            "ph0": {"l0": p0_l0, "l1": p0_l1, "diff_ok": p0_ok},
            "ph1": {"l0": p1_l0, "l1": p1_l1, "diff_ok": p1_ok},
        })
        dut._log.info(
            f"[Test B] bit {idx:2d} (d={bit_val}): "
            f"ph0=(l0={p0_l0}, l1={p0_l1}, ok={p0_ok}) | "
            f"ph1=(l0={p1_l0}, l1={p1_l1}, ok={p1_ok})"
        )

    dut._log.info(
        f"[Test B Summary] Phase 0: {ph0_pass}/16 OK, {ph0_fail}/16 FAIL (l0==l1 common-mode!) | "
        f"Phase 1: {ph1_pass}/16 OK, {ph1_fail}/16 FAIL"
    )
    assert ph1_pass == 16 and ph1_fail == 0, "Phase 1 should always satisfy l1 == ~l0"
    assert ph0_fail > 0, "Expected Phase 0 l1 == ~l0 violations!"

    _save_result("test_b_diff_manchester_phase0", {
        "bug_confirmed": True,
        "tx_bytes": [f"{b:#04x}" for b in tx_bytes],
        "phase0_ok": ph0_pass,
        "phase0_fail": ph0_fail,
        "phase1_ok": ph1_pass,
        "phase1_fail": ph1_fail,
        "per_bit": per_bit,
    })


# ===========================================================================
# TEST C: DPLL / resync divider reload behavior
# ===========================================================================

RX_1TICK_RESYNC = """
        wait fall l0 resync
.wrap_target
        in l0
.wrap
"""

RX_MAN_1TICK = """
        ld x 7
        wait fall l0 resync
bit:    in l0 dec
        jmp x-- bit
        push
        halt
"""

RX_MAN_1TICK_WRAP = """
        wait fall l0 resync
.wrap_target
        in l0 dec
.wrap
"""

RX_MAN_2TICK_DLY_WRAP = """
        wait fall l0 resync
.wrap_target
        in l0 dec [1]
.wrap
"""


async def _drain_rxfifo(host, eng_idx):
    for _ in range(8):
        st = await host.read(R.eng(eng_idx, R.E_STATUS))
        if ((st >> 11) & 0x7) == 0:
            break
        await host.read(R.eng(eng_idx, R.E_RXFIFO))
    await host.write(R.eng(eng_idx, R.E_FLAGS), 0x0F)


async def _measure_rx_samples(dut, host, eng_idx, wire_levels, half_or_bit_clks, stop_after_samples=None):
    """Drive wire_levels on ui[0] with given duration per symbol; log every IN sample vs last lin edge."""
    eng = _eng_handle(dut, eng_idx)
    samples = []
    edges = []

    async def monitor():
        cyc = 0
        prev_lin = int(eng.lin.value) & 1
        last_edge = None
        while True:
            await RisingEdge(dut.clk)
            lin0 = int(eng.lin.value) & 1
            if lin0 != prev_lin:
                edges.append((cyc, prev_lin, lin0))
                last_edge = cyc
                prev_lin = lin0
            if int(eng.issue.value) and int(eng.op.value) == 3 and last_edge is not None:
                samples.append({
                    "cyc": cyc,
                    "since_last_edge": cyc - last_edge,
                    "lin0": lin0,
                    "phase": int(eng.phase.value),
                    "div_cnt": int(eng.div_cnt.value),
                })
                if stop_after_samples and len(samples) >= stop_after_samples:
                    return
            cyc += 1

    mon = cocotb.start_soon(monitor())
    for lvl in wire_levels:
        host.set_inputs(lvl)
        await ClockCycles(dut.clk, half_or_bit_clks)
    host.set_inputs(1)
    await ClockCycles(dut.clk, half_or_bit_clks)
    mon.cancel()
    return edges, samples


@cocotb.test()
async def test_c_dpll_resync_behavior(dut):
    """Test C: Measure exact sample point for resync and dpll_en on 1-tick/bit NRZ and Manchester RX."""
    h = await reset(dut)
    h.set_inputs(1)

    # --- C1: resync (dpll=False) on 1-tick/bit RX loop (div=16, bit=16 clks) ---
    prog1 = assemble(RX_1TICK_RESYNC, origin=0)
    await h.setup_engine(
        1, prog1, div=16,
        shift=R.shift_cfg(rx_bits=8, rx_lsb=False, autopull=False, autopush=True),
        code=R.code_cfg(rx="raw", dpll=False, dpll_lane=0),
        lanein0=R.lane_in(R.ui(0)),
    )
    await h.write(R.glob(R.G_CTRL), 0b0010)
    await ClockCycles(dut.clk, 10)
    # Alternating 0,1,0,1,0,1,0,1 (16 clks each) -> edges every 16 clocks!
    c1_edges, c1_samples = await _measure_rx_samples(dut, h, 1, [0, 1, 0, 1, 0, 1, 0, 1], 16)
    await h.write(R.glob(R.G_CTRL), 0b0010 << 4)  # stop eng 1
    await _drain_rxfifo(h, 1)
    c1_offsets = [s["since_last_edge"] for s in c1_samples[:8]]
    t0 = c1_edges[0][0]
    c1_first_sample_after_edge = c1_samples[0]["cyc"] - t0
    dut._log.info(
        f"[Test C1 resync 1-tick/bit] div=16: first IN at +{c1_first_sample_after_edge} clks "
        f"(100% of bit = boundary, NOT 8 clks = 50%!), offsets_since_edge={c1_offsets}"
    )

    # --- C2: dpll=True on 1-tick/bit RX loop (div=16) at nominal (16), fast (15), slow (17) ---
    c2_res = {}
    for sym_clks, label in [(16, "nominal_16"), (15, "fast_15"), (17, "slow_17")]:
        h.set_inputs(1)
        await ClockCycles(dut.clk, 10)
        await _drain_rxfifo(h, 1)
        await h.setup_engine(
            1, prog1, div=16,
            shift=R.shift_cfg(rx_bits=8, rx_lsb=False, autopull=False, autopush=True),
            code=R.code_cfg(rx="raw", dpll=True, dpll_lane=0),
            lanein0=R.lane_in(R.ui(0)),
        )
        await h.write(R.glob(R.G_CTRL), 0b0010)
        await ClockCycles(dut.clk, 10)
        edges, samps = await _measure_rx_samples(dut, h, 1, [0, 1, 0, 1, 0, 1, 0, 1], sym_clks)
        await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
        await _drain_rxfifo(h, 1)
        t_start = edges[0][0]
        t_end = edges[-1][0]
        active_samps = [s for s in samps if t_start <= s["cyc"] <= t_end]
        c2_res[label] = {
            "sym_clks": sym_clks,
            "samples_during_8_alternating_bits": len(active_samps),
            "offsets_since_last_edge": [s["since_last_edge"] for s in active_samps],
        }
        dut._log.info(
            f"[Test C2 dpll 1-tick/bit {label}] active_samples={len(active_samps)}/8, "
            f"offsets_since_edge={[s['since_last_edge'] for s in active_samps]}"
        )

    # --- C3: dpll=True on Manchester RX ---
    # IEEE 802.3 Manchester byte 0xA5 (1010_0101): bit 1 -> (0,1), bit 0 -> (1,0)
    man_byte = 0xA5
    man_half_bits = []
    for i in range(8):
        b = (man_byte >> (7 - i)) & 1
        man_half_bits.extend([1 - b, b])

    # C3a: 1-tick/half-bit (.wrap `in l0 dec`, div=16, half-bit=16 clks) with dpll=True
    prog_m1 = assemble(RX_MAN_1TICK_WRAP, origin=0)
    c3a_res = {}
    for sym_clks, label in [(16, "half16"), (15, "half15_fast")]:
        h.set_inputs(1)
        await ClockCycles(dut.clk, 10)
        await _drain_rxfifo(h, 1)
        await h.setup_engine(
            1, prog_m1, div=16,
            shift=R.shift_cfg(rx_bits=8, rx_lsb=False, autopull=False, autopush=True),
            code=R.code_cfg(rx="manchester", manchester_thomas=False, dpll=True, dpll_lane=0),
            lanein0=R.lane_in(R.ui(0)),
        )
        await h.write(R.glob(R.G_CTRL), 0b0010)
        await ClockCycles(dut.clk, 10)
        edges, samps = await _measure_rx_samples(dut, h, 1, man_half_bits, sym_clks)
        # Snapshot err & rxf_level right as the 8 bits end (before host SPI read runs idle clocks!)
        eng1 = _eng_handle(dut, 1)
        err_now = bool(int(eng1.err.value))
        rxf_lvl_now = int(eng1.rxf_level.value)
        await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
        got = await h.read(R.eng(1, R.E_RXFIFO)) if rxf_lvl_now > 0 else None
        await _drain_rxfifo(h, 1)
        c3a_res[label] = {
            "half_bit_clks": sym_clks,
            "want_hex": f"{man_byte:#04x}",
            "rxf_level": rxf_lvl_now,
            "got_hex": f"{got:#04x}" if got is not None else None,
            "err_flag": err_now,
            "sample_count": len(samps),
            "first_8_offsets_since_edge": [s["since_last_edge"] for s in samps[:8]],
        }
        dut._log.info(f"[Test C3a Man RX 1-tick/half {label}] {c3a_res[label]}")

    # C3b: 2-tick/half-bit (.wrap `in l0 dec [1]`, div=8, half-bit=16 clks) with dpll=True at 16 vs 15 clks
    prog_m2 = assemble(RX_MAN_2TICK_DLY_WRAP, origin=0)
    c3b_res = {}
    for sym_clks, label in [(16, "half16_nom"), (15, "half15_1clk_early")]:
        h.set_inputs(1)
        await ClockCycles(dut.clk, 10)
        await _drain_rxfifo(h, 1)
        await h.setup_engine(
            1, prog_m2, div=8,
            shift=R.shift_cfg(rx_bits=8, rx_lsb=False, autopull=False, autopush=True),
            code=R.code_cfg(rx="manchester", manchester_thomas=False, dpll=True, dpll_lane=0),
            lanein0=R.lane_in(R.ui(0)),
        )
        await h.write(R.glob(R.G_CTRL), 0b0010)
        await ClockCycles(dut.clk, 10)
        edges, samps = await _measure_rx_samples(dut, h, 1, man_half_bits, sym_clks)
        eng1 = _eng_handle(dut, 1)
        err_now = bool(int(eng1.err.value))
        rxf_lvl_now = int(eng1.rxf_level.value)
        await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
        got = await h.read(R.eng(1, R.E_RXFIFO)) if rxf_lvl_now > 0 else None
        await _drain_rxfifo(h, 1)
        c3b_res[label] = {
            "half_bit_clks": sym_clks,
            "want_hex": f"{man_byte:#04x}",
            "rxf_level": rxf_lvl_now,
            "got_hex": f"{got:#04x}" if got is not None else None,
            "err_flag": err_now,
            "first_8_offsets_since_edge": [s["since_last_edge"] for s in samps[:8]],
        }
        dut._log.info(f"[Test C3b Man RX 2-tick/half {label}] {c3b_res[label]}")

    assert c1_first_sample_after_edge == 16, f"Expected full div_i=16 reload, got {c1_first_sample_after_edge}"
    assert c2_res["fast_15"]["samples_during_8_alternating_bits"] == 0, "Expected complete tick starvation on 15-clk bits"
    assert c3b_res["half16_nom"]["got_hex"] == f"{man_byte:#04x}" and not c3b_res["half16_nom"]["err_flag"], \
        f"Expected nominal 2-tick/half Manchester RX to decode 0xA5 cleanly, got {c3b_res['half16_nom']}"
    assert c3b_res["half15_1clk_early"]["err_flag"] or c3b_res["half15_1clk_early"]["got_hex"] != f"{man_byte:#04x}"

    _save_result("test_c_dpll_resync", {
        "bug_confirmed": True,
        "c1_resync_1tick_first_sample_clks": c1_first_sample_after_edge,
        "c1_expected_midbit_clks": 8,
        "c1_offsets_since_edge": c1_offsets,
        "c2_dpll_1tick": c2_res,
        "c3a_man_1tick": c3a_res,
        "c3b_man_2tick_dly": c3b_res,
    })


# ===========================================================================
# TEST D: 10BASE-T Ethernet 10 Mbps @ 60 MHz
# ===========================================================================

ETH_WRAP = """
.wrap_target
        out l0 tsr crc
.wrap
"""

ETH_JMP = """
        ld x 15
bit:    out l0 tsr crc
        jmp x-- bit
        set l0=1 [4]
        halt
"""

ETH_JMP_DLY1 = """
        ld x 15
bit:    out l0 tsr crc [1]
        jmp x-- bit
        set l0=1 [4]
        halt
"""


@cocotb.test()
async def test_d_10baset_ethernet_60mhz(dut):
    """Test D: 10BASE-T 10 Mbps @ 60 MHz using .wrap vs jmp x--."""
    h = await reset(dut, period_ns=16.666)  # ~60 MHz
    f_clk_mhz = 60.0

    # --- D1: .wrap tight loop at div=3 (3 clks/half-bit = 6 clks/bit = 10.000 Mbps) ---
    # Send 0xFF (all 1s -> IEEE 802.3 Manchester: 0,1,0,1,0,1,0,1... every half-bit toggles!)
    # That directly exposes every individual phase-0 and phase-1 half-bit duration on uo[0]!
    prog_w = assemble(ETH_WRAP, origin=0)
    await h.setup_engine(
        0, prog_w, div=3,
        shift=R.shift_cfg(tx_bits=8, tx_lsb=True, autopull=True, autopush=False),
        code=R.code_cfg(tx="manchester", manchester_thomas=False),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    await h.write(R.eng(0, R.E_TXFIFO), [0xFF, 0xFF])  # 16 consecutive 1-bits -> 32 toggling half-bits
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples_w = []
    eng0 = _eng_handle(dut, 0)
    for _ in range(220):
        await RisingEdge(dut.clk)
        samples_w.append(int(dut.uo_out.value) & 1)

    rle_w = _run_length_encode(samples_w)
    # Strip initial idle 1 and final stalled level
    active_w = rle_w[1:-1]
    ph0_widths_w = [d for lvl, d in active_w if lvl == 0]
    ph1_widths_w = [d for lvl, d in active_w if lvl == 1]
    stall_tail_w = rle_w[-1]
    still_running_w = bool(int(eng0.run.value))
    stuck_pc_w = int(eng0.pc.value)
    await h.write(R.glob(R.G_CTRL), 0b0001 << 4)  # must force-stop from host!

    bit_clks_w = ph0_widths_w[0] + ph1_widths_w[0]
    bitrate_w = f_clk_mhz / bit_clks_w
    duty_w = (100.0 * ph0_widths_w[0] / bit_clks_w, 100.0 * ph1_widths_w[0] / bit_clks_w)
    dut._log.info(
        f"[Test D1 .wrap div=3] ph0={set(ph0_widths_w)} clks, ph1={set(ph1_widths_w)} clks, "
        f"bitrate={bitrate_w:.3f} Mbps, duty={duty_w[0]:.1f}%/{duty_w[1]:.1f}%, "
        f"after FIFO empty: tail={stall_tail_w} clks, still_running={still_running_w}, pc={stuck_pc_w}"
    )

    # --- D2: jmp x-- counted loop (cleanly halts/sends TP_IDL, but asymmetric!) ---
    jmp_cases = {}
    for label, src, div in [
        ("jmp_div3", ETH_JMP, 3),
        ("jmp_div2", ETH_JMP, 2),
        ("jmp_dly1_div1", ETH_JMP_DLY1, 1),
    ]:
        prog_j = assemble(src, origin=0)
        await h.setup_engine(
            0, prog_j, div=div,
            shift=R.shift_cfg(tx_bits=16, tx_lsb=True, autopull=True, autopush=False),
            code=R.code_cfg(tx="manchester", manchester_thomas=False),
            lanecfg=R.lane_cfg({0: {"oe"}}),
        )
        await h.write(R.eng(0, R.E_TXFIFO), 0xFFFF)  # 16 ones -> alternating 0/1 half-bits
        await h.write(R.glob(R.G_CTRL), 0b0001)

        samps = []
        for _ in range(300):
            await RisingEdge(dut.clk)
            samps.append(int(dut.uo_out.value) & 1)
            if int(eng0.run.value) == 0 and len(samps) > 40:
                break

        rle = _run_length_encode(samps)
        # Strip initial idle 1 and trailing TP_IDL / idle 1
        active = rle[1:-1]
        ph0_w = [d for lvl, d in active if lvl == 0]
        ph1_w = [d for lvl, d in active if lvl == 1]
        # Exclude very last phase 1 if merged into set l0=1 TP_IDL
        ph0_val = ph0_w[0]
        ph1_val = ph1_w[0]
        bit_clks = ph0_val + ph1_val
        mbps = f_clk_mhz / bit_clks
        d0 = 100.0 * ph0_val / bit_clks
        d1 = 100.0 * ph1_val / bit_clks
        jmp_cases[label] = {
            "div": div,
            "ph0_clks": ph0_val,
            "ph1_clks": ph1_val,
            "bit_clks": bit_clks,
            "bitrate_mbps": round(mbps, 3),
            "duty_pct": [round(d0, 1), round(d1, 1)],
            "clean_halt": int(eng0.run.value) == 0,
        }
        dut._log.info(
            f"[Test D2 {label}] ph0={ph0_val} clks, ph1={ph1_val} clks, "
            f"bit={bit_clks} clks ({mbps:.3f} Mbps), duty={d0:.1f}%/{d1:.1f}%, halted={int(eng0.run.value)==0}"
        )

    assert set(ph0_widths_w) == {3} and set(ph1_widths_w) == {3}
    assert still_running_w and stuck_pc_w == 0
    assert jmp_cases["jmp_div3"]["ph0_clks"] == 3 and jmp_cases["jmp_div3"]["ph1_clks"] == 6
    assert jmp_cases["jmp_div2"]["ph0_clks"] == 2 and jmp_cases["jmp_div2"]["ph1_clks"] == 4
    assert jmp_cases["jmp_dly1_div1"]["ph0_clks"] == 2 and jmp_cases["jmp_dly1_div1"]["ph1_clks"] == 3

    _save_result("test_d_10baset_60mhz", {
        "wrap_div3": {
            "ph0_clks": ph0_widths_w[0],
            "ph1_clks": ph1_widths_w[0],
            "bit_clks": bit_clks_w,
            "bitrate_mbps": round(bitrate_w, 3),
            "duty_pct": [round(duty_w[0], 1), round(duty_w[1], 1)],
            "stalled_forever_on_fifo_empty": still_running_w,
            "stall_tail_clks": stall_tail_w[1],
            "stuck_pc": stuck_pc_w,
        },
        "jmp_cases": jmp_cases,
    })


# ===========================================================================
# TEST E: Assembler & ISA Wall Audit
# ===========================================================================

@cocotb.test()
async def test_e_isa_wall_audit(dut):
    """Test E: Assemble realistic protocol programs and record store-limit & ISA walls."""
    res = audit_isa.run_audit()
    overflow_count = sum(1 for r in res if not r["fits_32"])
    for r in res:
        tag = "FITS" if r["fits_32"] else f"OVERFLOW (+{r['overflow']})"
        dut._log.info(f"[Test E] [{tag}] {r['name']}: {r['instructions']}/{r['store_limit']} words")
    assert overflow_count == 4, f"Expected 4 of 5 protocols to exceed 32-word store, got {overflow_count}"
    _save_result("test_e_isa_wall_audit", res)
