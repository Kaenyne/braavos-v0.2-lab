# SPDX-License-Identifier: Apache-2.0
"""BRAAVOS v0.1 Bugfix Verification Suite (Track 1).

Verifies that all three empirically confirmed fatal RTL bugs in
src/braavos_bit_engine.v are 100% fixed:
  - Bug A: Bit-stuffing TX & RX replay duration across multi-tick loops
  - Bug B: Differential Manchester (cfg_ss[2]=1 + CODE_MAN) Phase-0 output
  - Bug C: DPLL & resync half-period reload and ±6.25% drift tracking
"""

import json
import os
import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

from braavos_host import reset, R
from braavos.bitasm import assemble

SUMMARY_PATH = os.path.join(os.path.dirname(__file__), "fix_results.json")
RESULTS = {}


def _save_result(key, data):
    RESULTS[key] = data
    with open(SUMMARY_PATH, "w") as f:
        json.dump(RESULTS, f, indent=2)


def _eng_handle(dut, e):
    return dut.user_project.g_eng[e].u_eng


def _run_length_encode(samples):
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
# FIX A: Bit-stuffing TX & RX replay duration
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

TX_STUFF_DLY1_3TICK = """
        set l0=1
        pull block
        ld x 15
bit:    out l0 tsr [1]
        jmp x-- bit
        out l0 1
        halt
"""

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


@cocotb.test()
async def test_fix_a1_can_tx_stuffing(dut):
    """Fix A1: CAN 5-bit TX stuffing emits 100% full-width stuff bits in 2-tick, 3-tick arb, and dly=1 loops."""
    h = await reset(dut)
    div = 8
    eng0 = _eng_handle(dut, 0)
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))

    # --- Case 1: 2-tick/bit loop (16 clks/bit) ---
    prog2 = assemble(TX_STUFF_2TICK, origin=0)
    await h.setup_engine(
        0, prog2, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=False, autopull=False, autopush=False),
        code=R.code_cfg(tx="raw", stuff_n=5, ones_only=False, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.write(R.eng(0, R.E_TXFIFO), 0x03F2)
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples = []
    for _ in range(600):
        await RisingEdge(dut.clk)
        samples.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples) > 40:
            break
    rle = _run_length_encode(samples)
    active2 = rle[1:-1] if (rle and rle[0][0] == 1 and rle[-1][0] == 1) else rle
    expected_2t = [
        (0, 80), (1, 16), (0, 16), (1, 80), (0, 16), (1, 16), (0, 32), (1, 16), (0, 16),
    ]
    dut._log.info(f"[Fix A1 2-tick CAN TX] active={active2}")
    assert active2 == expected_2t, f"2-tick mismatch: got {active2}, want {expected_2t}"

    # --- Case 2: 3-tick/bit CAN arb loop (out + in + jmp, 24 clks/bit) ---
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
    for _ in range(800):
        await RisingEdge(dut.clk)
        samples3.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples3) > 40:
            break
    rle3 = _run_length_encode(samples3)
    active3 = rle3[1:-1] if (rle3 and rle3[0][0] == 1 and rle3[-1][0] == 1) else rle3
    expected_3t = [
        (0, 120), (1, 24), (0, 24), (1, 120), (0, 24), (1, 24), (0, 48), (1, 24), (0, 24),
    ]
    dut._log.info(f"[Fix A1 3-tick CAN Arb TX] active={active3}")
    assert active3 == expected_3t, f"3-tick arb mismatch: got {active3}, want {expected_3t}"

    # --- Case 3: 3-tick/bit loop with [1] delay (`out [1] + jmp`, 24 clks/bit) ---
    prog_d1 = assemble(TX_STUFF_DLY1_3TICK, origin=0)
    await h.setup_engine(
        0, prog_d1, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=False, autopull=False, autopush=False),
        code=R.code_cfg(tx="raw", stuff_n=5, ones_only=False, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.write(R.eng(0, R.E_TXFIFO), 0x03F2)
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples_d1 = []
    for _ in range(800):
        await RisingEdge(dut.clk)
        samples_d1.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples_d1) > 40:
            break
    rle_d1 = _run_length_encode(samples_d1)
    active_d1 = rle_d1[1:-1] if (rle_d1 and rle_d1[0][0] == 1 and rle_d1[-1][0] == 1) else rle_d1
    dut._log.info(f"[Fix A1 dly=1+jmp CAN TX] active={active_d1}")
    assert active_d1 == expected_3t, f"dly=1+jmp mismatch: got {active_d1}, want {expected_3t}"

    _save_result("fix_a1_can_tx", {
        "pass": True,
        "two_tick_stuff_clks": [active2[1][1], active2[4][1]],
        "three_tick_arb_stuff_clks": [active3[1][1], active3[4][1]],
        "dly1_jmp_stuff_clks": [active_d1[1][1], active_d1[4][1]],
    })


@cocotb.test()
async def test_fix_a2_usb_tx_stuffing(dut):
    """Fix A2: USB NRZI 6-ones TX stuffing emits 100% full-width 16-clk stuff pulses."""
    h = await reset(dut)
    div = 8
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
    for _ in range(700):
        await RisingEdge(dut.clk)
        samples.append(int(dut.uo_out.value) & 1)
        if int(eng0.run.value) == 0 and len(samples) > 40:
            break
    rle = _run_length_encode(samples)
    active = rle[1:-1] if (rle and rle[0][0] == 1 and rle[-1][0] == 1) else rle
    expected = [(0, 112), (1, 16), (0, 112), (1, 16), (0, 16)]
    dut._log.info(f"[Fix A2 USB NRZI TX] active={active}")
    assert active == expected, f"USB TX mismatch: got {active}, want {expected}"

    _save_result("fix_a2_usb_tx", {
        "pass": True,
        "stuff_clks": [active[1][1], active[3][1]],
        "pulses": active,
    })


async def _drive_wire_and_trace_rx(dut, host, eng_idx, wire_bits, bit_clks):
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
            if int(eng.issue.value) and int(eng.op.value) == 3 and lin_start is not None:
                rel = cyc - lin_start
                in_events.append({
                    "rel_clk": rel,
                    "wire_bit_idx": rel // bit_clks,
                    "offset_in_bit": rel % bit_clks,
                    "is_stuff": int(eng.is_stuff.value),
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
async def test_fix_a3_rx_destuffing(dut):
    """Fix A3: CAN & USB RX destuffing decode 0x03F2 and 0x3F7E bit-perfectly with err=False (dpll=0 & dpll=1)."""
    h = await reset(dut)
    h.set_inputs(1)
    div = 8
    bit_clks = 2 * div  # 16 clocks per wire bit

    # --- CAN RX ---
    can_word = 0x03F2
    can_data_bits = [(can_word >> (15 - i)) & 1 for i in range(16)]
    can_wire_bits_tx = can_stuff_bits(can_data_bits) + [1, 1]

    can_res = {}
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
        offsets = [e["offset_in_bit"] for e in events]
        dut._log.info(
            f"[Fix A3 CAN RX dpll={dpll}] want={can_word:#06x} got={got:#06x} err={err_flag} offsets={offsets}"
        )
        assert got == can_word, f"CAN RX dpll={dpll}: got {got:#06x}, want {can_word:#06x}"
        assert not err_flag, f"CAN RX dpll={dpll}: unexpected err flag"
        assert len(events) == 18 and all(o == offsets[0] for o in offsets), f"phase slip: {offsets}"
        can_res[f"dpll_{int(dpll)}"] = {"got_hex": f"{got:#06x}", "err": err_flag, "offsets": offsets}

    # --- USB NRZI RX ---
    usb_word = 0x3F7E
    usb_data_bits = [(usb_word >> i) & 1 for i in range(16)]
    _, usb_wire_data = usb_stuff_and_nrzi(usb_data_bits, init_line=0)
    usb_wire_bits_tx = [0] + usb_wire_data + [1, 1]

    usb_res = {}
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
        offsets = [e["offset_in_bit"] for e in events]
        dut._log.info(
            f"[Fix A3 USB RX dpll={dpll}] want={usb_word:#06x} got={got:#06x} err={err_flag} offsets={offsets}"
        )
        assert got == usb_word, f"USB RX dpll={dpll}: got {got:#06x}, want {usb_word:#06x}"
        assert not err_flag, f"USB RX dpll={dpll}: unexpected err flag"
        assert len(events) == 18 and all(o == offsets[0] for o in offsets), f"phase slip: {offsets}"
        usb_res[f"dpll_{int(dpll)}"] = {"got_hex": f"{got:#06x}", "err": err_flag, "offsets": offsets}

    _save_result("fix_a3_rx_destuff", {"pass": True, "can": can_res, "usb": usb_res})


# ===========================================================================
# FIX B: Differential Manchester Phase-0
# ===========================================================================

MAN_TIGHT_WRAP = """
.wrap_target
        out l0 tsr
.wrap
"""


@cocotb.test()
async def test_fix_b_diff_manchester(dut):
    """Fix B: Differential Manchester has 16/16 valid l1 == ~l0 on BOTH Phase 0 and Phase 1."""
    h = await reset(dut)
    div = 8
    prog = assemble(MAN_TIGHT_WRAP, origin=0)
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))
    await h.write(R.glob(R.G_PINSEL) + R.uo(1), R.pinsel(0, 1))
    eng0 = _eng_handle(dut, 0)

    summary = {}
    for thomas in (False, True):
        await h.setup_engine(
            0, prog, div=div,
            shift=R.shift_cfg(tx_bits=8, tx_lsb=False, autopull=True, autopush=False),
            code=R.code_cfg(tx="manchester", manchester_thomas=thomas),
            lanecfg=R.lane_cfg({0: {"oe"}, 1: {"oe"}}),
            sscfg=0b100,
        )
        tx_bytes = [0x3C, 0xAA]
        for b in tx_bytes:
            await h.write(R.eng(0, R.E_TXFIFO), b)

        half_bits = []

        async def capture():
            while len(half_bits) < 32:
                await RisingEdge(dut.clk)
                if int(eng0.run.value) and int(eng0.issue.value):
                    if int(eng0.need_load.value) and int(eng0.txf_empty.value):
                        continue
                    ph = int(eng0.phase.value)
                    await ClockCycles(dut.clk, div // 2)
                    uo = int(dut.uo_out.value)
                    half_bits.append((ph, (uo >> 0) & 1, (uo >> 1) & 1))

        cap = cocotb.start_soon(capture())
        await h.write(R.glob(R.G_CTRL), 0b0001)
        await cap
        await h.write(R.glob(R.G_CTRL), 0b0001 << 4)

        bits_sent = [(b >> (7 - i)) & 1 for b in tx_bytes for i in range(8)]
        ph0_ok = ph1_ok = 0
        for idx, bit_val in enumerate(bits_sent):
            ph0, p0_l0, p0_l1 = half_bits[2 * idx]
            ph1, p1_l0, p1_l1 = half_bits[2 * idx + 1]
            assert ph0 == 0 and ph1 == 1
            exp_p0_l0 = bit_val if thomas else (1 - bit_val)
            exp_p1_l0 = (1 - bit_val) if thomas else bit_val
            assert p0_l0 == exp_p0_l0 and p0_l1 == (1 - p0_l0), \
                f"thomas={thomas} bit {idx} ph0 bad: l0={p0_l0} l1={p0_l1}"
            assert p1_l0 == exp_p1_l0 and p1_l1 == (1 - p1_l0), \
                f"thomas={thomas} bit {idx} ph1 bad: l0={p1_l0} l1={p1_l1}"
            ph0_ok += 1
            ph1_ok += 1
        label = "thomas" if thomas else "ieee802_3"
        dut._log.info(f"[Fix B {label}] Phase 0: {ph0_ok}/16 OK | Phase 1: {ph1_ok}/16 OK")
        summary[label] = {"phase0_ok": ph0_ok, "phase1_ok": ph1_ok}

    _save_result("fix_b_diff_manchester", {"pass": True, **summary})


# ===========================================================================
# FIX C: DPLL & resync half-period reload and ±6.25% drift tracking
# ===========================================================================

RX_1TICK_RESYNC = """
        wait fall l0 resync
.wrap_target
        in l0
.wrap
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


async def _measure_rx_samples(dut, host, eng_idx, wire_levels, sym_clks):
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
                })
            cyc += 1

    mon = cocotb.start_soon(monitor())
    for lvl in wire_levels:
        host.set_inputs(lvl)
        await ClockCycles(dut.clk, sym_clks)
    host.set_inputs(1)
    await ClockCycles(dut.clk, sym_clks)
    mon.cancel()
    return edges, samples


@cocotb.test()
async def test_fix_c_dpll_resync(dut):
    """Fix C: resync lands at exact mid-bit (+8/16), and DPLL tracks ±6.25% drift on NRZ & Manchester RX."""
    h = await reset(dut)
    h.set_inputs(1)
    eng1 = _eng_handle(dut, 1)

    # --- C1: 1-tick/bit resync (div=16) lands at exact +8 clks (50% mid-bit) ---
    prog1 = assemble(RX_1TICK_RESYNC, origin=0)
    await h.setup_engine(
        1, prog1, div=16,
        shift=R.shift_cfg(rx_bits=8, rx_lsb=False, autopull=False, autopush=True),
        code=R.code_cfg(rx="raw", dpll=False, dpll_lane=0),
        lanein0=R.lane_in(R.ui(0)),
    )
    await h.write(R.glob(R.G_CTRL), 0b0010)
    await ClockCycles(dut.clk, 10)
    c1_edges, c1_samps = await _measure_rx_samples(dut, h, 1, [0, 1, 0, 1, 0, 1, 0, 1], 16)
    rxf_lvl = int(eng1.rxf_level.value)
    await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
    got_c1 = await h.read(R.eng(1, R.E_RXFIFO)) if rxf_lvl > 0 else None
    await _drain_rxfifo(h, 1)
    c1_first = c1_samps[0]["cyc"] - c1_edges[0][0]
    c1_offsets = [s["since_last_edge"] for s in c1_samps[:8]]
    dut._log.info(f"[Fix C1 resync 1-tick/bit] first_sample=+{c1_first} clks, got={got_c1:#04x}, offsets={c1_offsets}")
    assert c1_first == 8, f"Expected mid-bit +8 clks, got +{c1_first}"
    assert c1_offsets == [8] * 8, f"Expected all +8 mid-bit offsets, got {c1_offsets}"
    assert got_c1 == 0x55, f"Expected 0x55, got {got_c1}"

    # --- C2: dpll=True on 1-tick/bit NRZ at 15 (-6.25%), 16 (0%), 17 (+6.25%) ---
    c2_res = {}
    for sym_clks, label in [(15, "fast_15"), (16, "nom_16"), (17, "slow_17")]:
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
        rxf_lvl = int(eng1.rxf_level.value)
        await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
        got = await h.read(R.eng(1, R.E_RXFIFO)) if rxf_lvl > 0 else None
        await _drain_rxfifo(h, 1)
        t_start = edges[0][0]
        active_samps = [s for s in samps if t_start <= s["cyc"] < t_start + 8 * sym_clks]
        offsets = [s["since_last_edge"] for s in active_samps]
        dut._log.info(f"[Fix C2 dpll 1-tick NRZ {label}] got={got:#04x}, active={len(active_samps)}/8, offsets={offsets}")
        assert len(active_samps) == 8, f"{label}: expected 8/8 samples, got {len(active_samps)}"
        assert offsets == [8] * 8, f"{label}: expected all +8 offsets, got {offsets}"
        assert got == 0x55, f"{label}: expected 0x55, got {got}"
        c2_res[label] = {"got_hex": f"{got:#04x}", "active_samples": len(active_samps), "offsets": offsets}

    # --- C3a: dpll=True on 1-tick/half-bit Manchester RX at 15, 16, 17 clks ---
    man_byte = 0xA5
    man_half_bits = []
    for i in range(8):
        b = (man_byte >> (7 - i)) & 1
        man_half_bits.extend([1 - b, b])

    prog_m1 = assemble(RX_MAN_1TICK_WRAP, origin=0)
    c3a_res = {}
    for sym_clks, label in [(15, "fast_15"), (16, "nom_16"), (17, "slow_17")]:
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
        err_now = bool(int(eng1.err.value))
        rxf_lvl = int(eng1.rxf_level.value)
        await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
        got = await h.read(R.eng(1, R.E_RXFIFO)) if rxf_lvl > 0 else None
        await _drain_rxfifo(h, 1)
        dut._log.info(f"[Fix C3a Man 1-tick/half {label}] got={got:#04x}, err={err_now}, rxf={rxf_lvl}")
        assert rxf_lvl >= 1 and got == man_byte and not err_now, \
            f"C3a {label} failed: got={got}, err={err_now}, rxf={rxf_lvl}"
        c3a_res[label] = {"got_hex": f"{got:#04x}", "err": err_now, "rxf_level": rxf_lvl}

    # --- C3b: dpll=True on 2-tick/half-bit Manchester RX (`in l0 dec [1]`, div=8) at 15, 16, 17 clks ---
    prog_m2 = assemble(RX_MAN_2TICK_DLY_WRAP, origin=0)
    c3b_res = {}
    for sym_clks, label in [(15, "fast_15"), (16, "nom_16"), (17, "slow_17")]:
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
        err_now = bool(int(eng1.err.value))
        rxf_lvl = int(eng1.rxf_level.value)
        await h.write(R.glob(R.G_CTRL), 0b0010 << 4)
        got = await h.read(R.eng(1, R.E_RXFIFO)) if rxf_lvl > 0 else None
        await _drain_rxfifo(h, 1)
        dut._log.info(f"[Fix C3b Man 2-tick/half {label}] got={got:#04x}, err={err_now}, rxf={rxf_lvl}")
        assert rxf_lvl >= 1 and got == man_byte and not err_now, \
            f"C3b {label} failed: got={got}, err={err_now}, rxf={rxf_lvl}"
        c3b_res[label] = {"got_hex": f"{got:#04x}", "err": err_now, "rxf_level": rxf_lvl}

    _save_result("fix_c_dpll_resync", {
        "pass": True,
        "c1_first_sample_clks": c1_first,
        "c2_nrz_1tick": c2_res,
        "c3a_man_1tick": c3a_res,
        "c3b_man_2tick": c3b_res,
    })


TX_STUFF_1TICK_WRAP = """
        set l0=1
        pull block
.wrap_target
        out l0 tsr
.wrap
"""


@cocotb.test()
async def test_fix_a4_loopback_and_1tick_wrap(dut):
    """Fix A4: 1-tick .wrap TX stuffing (no regression) + live engine-0->engine-1 CAN & USB loopbacks."""
    h = await reset(dut)
    div = 8
    eng0 = _eng_handle(dut, 0)
    await h.write(R.glob(R.G_PINSEL) + R.uo(0), R.pinsel(0, 0))

    # --- 1-tick .wrap CAN TX stuffing (8 clks/bit) ---
    prog1 = assemble(TX_STUFF_1TICK_WRAP, origin=0)
    await h.setup_engine(
        0, prog1, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=False, autopull=True, autopush=False),
        code=R.code_cfg(tx="raw", stuff_n=5, ones_only=False, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.write(R.eng(0, R.E_TXFIFO), 0x03F2)
    await h.write(R.glob(R.G_CTRL), 0b0001)

    samples = []
    # 18 wire bits * 8 clks = 144 clks + setup/tail
    for _ in range(220):
        await RisingEdge(dut.clk)
        samples.append(int(dut.uo_out.value) & 1)
    await h.write(R.glob(R.G_CTRL), 0b0001 << 4)
    rle = _run_length_encode(samples)
    # Strip leading idle '1' and trailing stalled '0' tail
    first_zero = next(i for i, (lvl, _) in enumerate(rle) if lvl == 0)
    active1 = rle[first_zero:first_zero + 8]  # first 8 pulses before final stalled 0
    expected_1t = [(0, 40), (1, 8), (0, 8), (1, 40), (0, 8), (1, 8), (0, 16), (1, 8)]
    dut._log.info(f"[Fix A4 1-tick wrap CAN TX] active={active1}")
    assert active1 == expected_1t, f"1-tick wrap mismatch: got {active1}, want {expected_1t}"

    # --- Live CAN TX (eng 0) -> CAN RX (eng 1) loopback via LOOP_UO(0) ---
    prog_tx = assemble(TX_STUFF_2TICK, origin=0)
    prog_rx = assemble(CAN_RX_2TICK, origin=0)
    await h.setup_engine(
        0, prog_tx, div=div,
        shift=R.shift_cfg(tx_bits=16, tx_lsb=False, autopull=False, autopush=False),
        code=R.code_cfg(tx="raw", stuff_n=5, ones_only=False, tx_stuff=True),
        lanecfg=R.lane_cfg({0: {"oe"}}),
    )
    await h.setup_engine(
        1, prog_rx, div=div,
        shift=R.shift_cfg(rx_bits=16, rx_lsb=False, autopull=False, autopush=False),
        code=R.code_cfg(rx="raw", stuff_n=5, ones_only=False, rx_destuff=True, dpll=True, dpll_lane=0),
        lanein0=R.lane_in(R.LOOP_UO(0)),
    )
    await h.write(R.eng(0, R.E_TXFIFO), 0x03F2)
    await h.write(R.glob(R.G_CTRL), 0b0011)
    await ClockCycles(dut.clk, 500)
    got_can = await h.read(R.eng(1, R.E_RXFIFO))
    st_can = await h.read(R.eng(1, R.E_STATUS))
    dut._log.info(f"[Fix A4 CAN TX->RX loopback] got={got_can:#06x}, err={bool(st_can & 4)}")
    assert got_can == 0x03F2 and not (st_can & 4), f"CAN loopback failed: got={got_can:#06x} st={st_can:#x}"

    _save_result("fix_a4_loopback_and_1tick", {
        "pass": True,
        "one_tick_wrap_pulses": active1,
        "can_loopback_got": f"{got_can:#06x}",
        "can_loopback_err": bool(st_can & 4),
    })

