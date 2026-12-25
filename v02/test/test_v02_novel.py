"""
BRAAVOS v0.2 Hybrid — Wave 4B Novel / Unanticipated Protocols & Killer Multi-Thread Demos.

Proves 4 brand-new unanticipated protocols + 2 autonomous hardware system demos against
UNMODIFIED `v02/rtl/*.v` (`tt_um_lucasew0_braavos_v02`) + behavioral IHP SRAM models @ 60 MHz:

  1. WS2812B NeoPixel RGB LED (800.0 kHz exact asymmetric PWM, 0.00 ns pulse error, 2 LEDs + Reset)
  2. PS/2 Keyboard / Mouse    (15.0 kHz bidirectional open-drain serial: 11b odd-parity RX +
                               Host-to-Device >=100 us RTS inhibit + ACK + 0 OD violations)
  3. JTAG IEEE 1149.1 TAP     (4-wire TCK/TMS/TDI/TDO full TAP FSM: 32b IDCODE + 4b IR + 16b DR)
  4. NEC Infrared Remote      (37.975 kHz real carrier + exact 16T:8T:1T:1T/3T PDM 32-bit frame)
  5. KILLER DEMO #1           (100% Autonomous Zero-Host UART <-> SPI Mode-0 Hardware Bridge!)
  6. KILLER DEMO #2           (On-Chip Hardware Auto-Baud & Unknown-Protocol Reverse-Engineering
                               Engine across 2 unknown baud rates: 115,200 & 921,600 baud!)
"""

from __future__ import annotations

import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.handle import Force, HierarchyObject, Release
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_TEST_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_EX_DIR = os.path.join(_V02_DIR, "examples")
for _p in (_SW_DIR, _EX_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import novel_protocols as NP  # noqa: E402
import protocols as P  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402

SCK, CSN, MOSI = 7, 6, 5
MISO = 7


class V02Host:
    """Bit-banged Host SPI Master matching `src/braavos_host_spi.v`."""

    def __init__(self, dut, half: int = 5):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        self.xfer_count = 0
        dut.ui_in.value = self.ui

    def _set(self, bit: int, val: int):
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data):
        self.xfer_count += 1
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
        frame = L.encode_write_frame(addr, words)
        await self.xfer(frame)

    async def read(self, addr: int, n: int = 1):
        frame = L.encode_read_frame(addr, n)
        rx = await self.xfer(frame)
        words = L.decode_read_frame(rx, n)
        return words[0] if n == 1 else words

    async def load_bundle(self, bundle: P.ProtocolBundle, start: bool = False):
        """Load any ProtocolBundle in strictly glitch-free order (T_LANECFG before PINSEL!)."""
        await self.write(D.csr_addr(D.G_CTRL), (0xF << 4) | (1 << 9))
        await self.write(D.csr_addr(D.TCAM_CTRL), (1 << 4) | (1 << 5))

        tdm_cfg, w0, w1 = D.pack_wheel(bundle.wheel)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        for tid, tb in sorted(bundle.threads.items()):
            await self.write(D.code_addr_lo(tid, 0), tb.words_u16)
            pc_cfg = ((tb.trap_pc & 0x7F) << 8) | (tb.start_pc & 0x7F)
            await self.write(
                D.thr_csr(tid, D.T_PC_CFG),
                [pc_cfg, tb.div, tb.shift, tb.lanecfg, tb.lanein0, tb.lanein1],
            )

        for pin_idx, en, tid, lane in bundle.pinsel:
            await self.write(D.csr_addr(D.PINSEL_BASE + pin_idx), D.pinsel_val(en, tid, lane))

        if bundle.be_words:
            await self.write(D.csr_addr(D.G_CTRL), 1 << 10)  # BE reset
            await self.write(D.BE_SRAM_BASE, bundle.be_words)

        for crc_idx, cfg, poly, init in bundle.crcs:
            base = D.CRC0_BASE if crc_idx == 0 else D.CRC1_BASE
            await self.write(
                D.csr_addr(base),
                [
                    cfg & 0xFFFF,
                    poly & 0xFFFF,
                    (poly >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                    init & 0xFFFF,
                    (init >> 16) & 0xFFFF,
                ],
            )

        for idx, lut, in_cfg, cfg in bundle.clcs:
            await self.write(D.clc_csr(idx, 0), [lut, in_cfg, cfg])

        for rule, val, mask, act in bundle.tcam_rules:
            await self.write(D.tcam_csr(rule, 0), [val, mask, act])

        if bundle.tcam_ctrl is not None:
            await self.write(D.csr_addr(D.TCAM_CTRL), bundle.tcam_ctrl)

        if start:
            g = bundle.thread_mask | ((1 << 8) if bundle.be_words else 0)
            await self.write(D.csr_addr(D.G_CTRL), g)


_powered_up = False


async def _power_up(dut):
    """Gate level only: start every flop (and any latch) at a random 0/1 instead of X.

    Matches v0.1 commit dce9c5e (POWERUP_SEED, default 1).
    """
    seed = int(os.environ.get("POWERUP_SEED", "1"))
    rng = random.Random(seed)
    cells = [c for c in dut.user_project if isinstance(c, HierarchyObject)]
    flops = [
        c.Q for c in cells
        if ("_dfrb" in c._def_name or "_dfbb" in c._def_name or "_dfq" in c._def_name)
        and hasattr(c, "Q")
    ]
    latches = [c.Q for c in cells if "_dlh" in c._def_name and hasattr(c, "Q")]
    assert flops, "no flops found in the gate-level netlist"
    for q in flops + latches:
        q.value = Force(rng.getrandbits(1))
    await ClockCycles(dut.clk, 2, FallingEdge)
    for q in flops:
        q.value = Release()
    if latches:
        await ClockCycles(dut.clk, 6, FallingEdge)
        for q in latches:
            q.value = Release()
    dut._log.info(
        f"power-up (POWERUP_SEED={seed}): {len(flops)} flops and {len(latches)} latches started at random values"
    )


async def reset_dut(dut, period_ns: float = 16.668) -> V02Host:
    global _powered_up
    cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    if os.environ.get("GATES") == "yes" and not _powered_up:
        _powered_up = True
        await _power_up(dut)
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return V02Host(dut)


def decode_uart_waveform(samples, clocks_per_bit: float, n_bytes: int):
    """Independent 60 MHz 8N1 UART waveform decoder."""
    decoded = []
    idx = 0
    n = len(samples)
    while idx < n and len(decoded) < n_bytes:
        if samples[idx] == 0:
            start_mid = idx + int(round(0.5 * clocks_per_bit))
            assert start_mid < n and samples[start_mid] == 0, f"UART start glitch at {idx}"
            byte = 0
            for b in range(8):
                mid = idx + int(round((1.5 + b) * clocks_per_bit))
                assert mid < n, f"UART trace truncated at byte {len(decoded)} bit {b}"
                byte |= (samples[mid] & 1) << b
            stop_mid = idx + int(round(9.5 * clocks_per_bit))
            assert stop_mid < n and samples[stop_mid] == 1, f"UART stop framing error at byte {len(decoded)}"
            decoded.append(byte)
            idx += int(round(9.75 * clocks_per_bit))
        else:
            idx += 1
    return decoded


def extract_runs(samples):
    """Run-length encode a binary trace into [(val, length_clks), ...]."""
    if not samples:
        return []
    runs = []
    cur = samples[0]
    cnt = 1
    for s in samples[1:]:
        if s == cur:
            cnt += 1
        else:
            runs.append((cur, cnt))
            cur = s
            cnt = 1
    runs.append((cur, cnt))
    return runs


# =============================================================================
# TEST 1 (PROTOCOL #9): WS2812B NeoPixel RGB LED (800 kHz Asymmetric PWM)
# =============================================================================
@cocotb.test()
async def test_01_ws2812b_neopixel_800khz(dut):
    """Verify exact 800 kHz WS2812B NeoPixel timing (T0H=24/T0L=51, T1H=48/T1L=27 clks) + >50 us Reset."""
    host = await reset_dut(dut)
    bundle = NP.build_ws2812b(din_pin=0, reset_us=55.2)

    leds = [(0x12, 0x34, 0x56), (0x12, 0x34, 0x56)]
    tx_words = NP.pack_ws2812b_grb_words(leds)
    expected_bytes = [0x12, 0x34, 0x56, 0x12, 0x34, 0x56]

    # Assert 0 power-on HIGH glitches on DIN (uio[0]) during CSR & PINSEL setup
    setup_glitch = False
    watching_setup = True

    async def watch_setup():
        nonlocal setup_glitch
        while watching_setup:
            await RisingEdge(dut.clk)
            if (int(dut.uio_oe.value) & 1) and (int(dut.uio_out.value) & 1):
                setup_glitch = True

    gw = cocotb.start_soon(watch_setup())
    await host.load_bundle(bundle, start=False)
    watching_setup = False
    await gw
    assert not setup_glitch, "WS2812B: power-on HIGH glitch on DIN before start!"

    # Pre-load 3 x 16-bit GRB words (48 bits = 2 LEDs)
    for w in tx_words:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # Record DIN (uio[0]) on EVERY 60 MHz clock from start until Thread 0 halts!
    din_trace = []

    async def capture_din():
        while (int(dut.user_project.t_running.value) & 1) == 0:
            await RisingEdge(dut.clk)
        while int(dut.user_project.t_running.value) & 1:
            await RisingEdge(dut.clk)
            din_trace.append(int(dut.uio_in.value) & 1)
        # Capture 10 trailing clocks
        for _ in range(10):
            await RisingEdge(dut.clk)
            din_trace.append(int(dut.uio_in.value) & 1)

    cap_task = cocotb.start_soon(capture_din())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await cap_task

    # Independent 60 MHz WS2812B Decoder (+/-150 ns = +/-9 clks datasheet tolerance!)
    runs = extract_runs(din_trace)
    # Strip leading idle LOW before first bit's rising edge
    if runs and runs[0][0] == 0:
        runs = runs[1:]

    # Expect 48 HIGH pulses followed by 48 LOW periods (47 inter-bit lows + final reset latch!)
    assert len(runs) == 96, f"Expected 96 runs (48 bits x H/L), got {len(runs)}"

    tol_clks = 9  # +/-150 ns @ 60 MHz
    bits_decoded = []
    t0h_list, t0l_list, t1h_list, t1l_list = [], [], [], []

    for bit_idx in range(48):
        hv, h_clks = runs[2 * bit_idx]
        lv, l_clks = runs[2 * bit_idx + 1]
        assert hv == 1 and lv == 0, f"Malformed H/L pair at bit {bit_idx}: {(hv, h_clks)}, {(lv, l_clks)}"

        if abs(h_clks - 24) <= tol_clks:
            bit_val = 0
            t0h_list.append(h_clks)
            if bit_idx < 47:
                assert abs(l_clks - 51) <= tol_clks, f"Bit {bit_idx} T0L out of spec: {l_clks} clks"
                t0l_list.append(l_clks)
        elif abs(h_clks - 48) <= tol_clks:
            bit_val = 1
            t1h_list.append(h_clks)
            if bit_idx < 47:
                assert abs(l_clks - 27) <= tol_clks, f"Bit {bit_idx} T1L out of spec: {l_clks} clks"
                t1l_list.append(l_clks)
        else:
            raise AssertionError(f"Bit {bit_idx} HIGH pulse {h_clks} clks outside WS2812B spec!")

        bits_decoded.append(bit_val)

    # Check Reset Latch pulse on final LOW run (must be > 50 us = 3,000 clks!)
    reset_clks = runs[-1][1]
    assert reset_clks > 3000, f"WS2812B Reset latch too short: {reset_clks} clks ({reset_clks/60.0:.2f} us)"

    # Reassemble 6 GRB bytes MSB-first
    got_bytes = []
    for k in range(0, 48, 8):
        b = 0
        for j in range(8):
            b = (b << 1) | bits_decoded[k + j]
        got_bytes.append(b)

    assert got_bytes == expected_bytes, f"WS2812B GRB mismatch: exp {[hex(x) for x in expected_bytes]}, got {[hex(x) for x in got_bytes]}"

    # Verify exact 0-clock jitter across ALL 48 bits!
    max_err_clks = max(
        max(abs(x - 24) for x in t0h_list),
        max(abs(x - 51) for x in t0l_list),
        max(abs(x - 48) for x in t1h_list),
        max(abs(x - 27) for x in t1l_list),
    )
    assert max_err_clks == 0, f"Expected exact 0-clock WS2812B timing error, got {max_err_clks} clks!"

    dut._log.info(
        f"WS2812B PASS: 48 bits={[hex(x) for x in got_bytes]}, "
        f"T0H={t0h_list[0]}c(0.400us)/T0L={t0l_list[0]}c(0.850us), "
        f"T1H={t1h_list[0]}c(0.800us)/T1L={t1l_list[0]}c(0.450us), "
        f"max_err={max_err_clks} clks (0.0 ns), Reset={reset_clks} clks ({reset_clks/60.0:.2f} us)"
    )


# =============================================================================
# TEST 2 (PROTOCOL #10): PS/2 Keyboard/Mouse (Open-Drain Bidir + RTS + Odd Parity)
# =============================================================================
@cocotb.test()
async def test_02_ps2_keyboard_bidirectional(dut):
    """Verify PS/2 Device->Host (0x1C, 0xF0, 0x1C w/ odd parity) AND Host->Device RTS + ACK w/ 0 OD violations."""
    host = await reset_dut(dut)
    bundle = NP.build_ps2(data_pin=0, clk_pin=1, inhibit_us=105)
    await host.load_bundle(bundle, start=True)

    # Continuous 60 MHz open-drain invariant monitor: !(uio_oe & uio_out) on DATA(0) & CLK(1)!
    od_violations = 0
    monitoring = True

    async def monitor_od():
        nonlocal od_violations
        while monitoring:
            await RisingEdge(dut.clk)
            if ((int(dut.uio_oe.value) & int(dut.uio_out.value)) & 0x3) != 0:
                od_violations += 1

    od_task = cocotb.start_soon(monitor_od())

    # Helper to drive open-drain external PS/2 keyboard lines via uio_ext_low[1:0]
    ext_low = 0

    def set_kbd_lines(data_val: int, clk_val: int):
        nonlocal ext_low
        ext_low = (0 if data_val else 1) | (0 if clk_val else 2)
        dut.uio_ext_low.value = ext_low

    set_kbd_lines(1, 1)  # Release bus idle HIGH

    # 15.0 kHz PS/2 device clock: period = 4,000 clks (66.67 us), half = 2,000 clks (33.33 us)
    # Strictly inside the 10.0 - 16.7 kHz IBM PS/2 specification!
    half_clk = 2000

    async def kbd_send_byte(byte_val: int):
        """PS/2 Keyboard Device->Host 11-bit open-drain frame (Start=0, 8b LSB, Odd Parity, Stop=1)."""
        par = NP.ps2_odd_parity(byte_val)
        bits = [0] + [(byte_val >> i) & 1 for i in range(8)] + [par, 1]
        for b in bits:
            set_kbd_lines(b, 1)
            await ClockCycles(dut.clk, half_clk // 2)     # Setup DATA while CLK HIGH
            set_kbd_lines(b, 0)
            await ClockCycles(dut.clk, half_clk)          # CLK LOW (Host samples on falling edge!)
            set_kbd_lines(b, 1)
            await ClockCycles(dut.clk, half_clk // 2)     # CLK HIGH before next bit
        set_kbd_lines(1, 1)
        await ClockCycles(dut.clk, half_clk)              # Inter-frame idle gap

    await ClockCycles(dut.clk, 200)

    # --- Phase A: Device-to-Host AT Keyboard Scan Codes ('A' Make=0x1C, Break=0xF0, 0x1C) ---
    sent_scancodes = [0x1C, 0xF0, 0x1C]
    for sc in sent_scancodes:
        await kbd_send_byte(sc)

    await ClockCycles(dut.clk, 300)

    # Read & validate all 3 raw 11-bit PS/2 frames from Thread 0 RX FIFO
    rx_scancodes = []
    for idx, exp_sc in enumerate(sent_scancodes):
        raw11 = await host.read(D.thr_csr(0, D.T_RXDATA))
        start_b = raw11 & 1
        data_b = (raw11 >> 1) & 0xFF
        par_b = (raw11 >> 9) & 1
        stop_b = (raw11 >> 10) & 1
        assert start_b == 0, f"PS/2 frame {idx}: bad start bit {start_b} (raw=0x{raw11:03x})"
        assert stop_b == 1, f"PS/2 frame {idx}: bad stop bit {stop_b} (raw=0x{raw11:03x})"
        assert (bin(data_b).count("1") + par_b) % 2 == 1, f"PS/2 frame {idx}: odd parity fail!"
        assert data_b == exp_sc, f"PS/2 frame {idx}: exp 0x{exp_sc:02x}, got 0x{data_b:02x}"
        rx_scancodes.append(data_b)

    # --- Phase B: Host-to-Device Request-to-Send (Command 0xED = Set Keyboard LEDs) ---
    host_cmd = 0xED
    kbd_rx_result = {}

    async def kbd_rts_responder():
        """Independent PS/2 Keyboard model handling Host->Device RTS + ACK + 0xFA reply."""
        # 1. Wait for Host to pull CLK LOW (Inhibit!)
        while (int(dut.uio_in.value) & 2) != 0:
            await RisingEdge(dut.clk)

        # Measure exact CLK inhibit duration (and check DATA pulled LOW before CLK release!)
        inhibit_clks = 0
        data_pulled_before_release = False
        while (int(dut.uio_in.value) & 2) == 0:
            inhibit_clks += 1
            if (int(dut.uio_in.value) & 1) == 0:
                data_pulled_before_release = True
            await RisingEdge(dut.clk)

        # CLK just released HIGH -> DATA MUST be LOW (Request-to-Send Start bit!)
        rts_data_low = (int(dut.uio_in.value) & 1) == 0
        await ClockCycles(dut.clk, half_clk // 2)

        # 2. Device generates 9 CLK pulses (8 data bits LSB-first + 1 odd parity bit)
        # Host changes DATA while CLK is LOW; Device samples on CLK RISING edge!
        sampled_bits = []
        for _ in range(9):
            set_kbd_lines(1, 0)                           # CLK LOW
            await ClockCycles(dut.clk, half_clk)
            set_kbd_lines(1, 1)                           # CLK HIGH (rising edge!)
            await ClockCycles(dut.clk, 20)                # Sample right after rising edge
            sampled_bits.append(int(dut.uio_in.value) & 1)
            await ClockCycles(dut.clk, half_clk - 20)

        # 3. Verify Host released DATA (Stop bit == 1)
        await ClockCycles(dut.clk, 150)
        stop_bit_seen = int(dut.uio_in.value) & 1

        # 4. Device pulls DATA LOW (ACK = 0) and generates 10th CLK pulse!
        set_kbd_lines(0, 1)
        await ClockCycles(dut.clk, half_clk // 2)
        set_kbd_lines(0, 0)                               # 10th CLK LOW (Host samples ACK=0!)
        await ClockCycles(dut.clk, half_clk)
        set_kbd_lines(0, 1)                               # Release CLK
        await ClockCycles(dut.clk, half_clk // 2)
        set_kbd_lines(1, 1)                               # Release DATA
        await ClockCycles(dut.clk, half_clk * 2)

        # 5. Keyboard responds with standard 0xFA (ACK) scan frame Device->Host!
        await kbd_send_byte(0xFA)

        rx_byte = 0
        for i in range(8):
            rx_byte |= sampled_bits[i] << i
        kbd_rx_result.update({
            "inhibit_clks": inhibit_clks,
            "data_pulled_before_release": data_pulled_before_release,
            "rts_data_low": rts_data_low,
            "byte": rx_byte,
            "parity": sampled_bits[8],
            "stop_bit": stop_bit_seen,
        })

    kbd_task = cocotb.start_soon(kbd_rts_responder())
    await host.write(D.thr_csr(0, D.T_TXDATA), NP.pack_ps2_host_tx_word(host_cmd))
    await kbd_task
    await ClockCycles(dut.clk, 300)

    # Stop open-drain monitor and assert strictly 0 violations!
    monitoring = False
    await od_task
    assert od_violations == 0, f"PS/2 open-drain violation count = {od_violations}!"

    # Verify Host-to-Device RTS timing & decoded command on Keyboard side
    assert kbd_rx_result["inhibit_clks"] >= 6000, f"PS/2 inhibit < 100 us: {kbd_rx_result['inhibit_clks']} clks"
    assert kbd_rx_result["data_pulled_before_release"], "Host did not pull DATA low during CLK inhibit!"
    assert kbd_rx_result["rts_data_low"], "DATA not LOW on CLK release (RTS start bit missing)!"
    assert kbd_rx_result["byte"] == host_cmd, f"PS/2 Host->Dev mismatch: exp 0x{host_cmd:02x}, got 0x{kbd_rx_result['byte']:02x}"
    assert (bin(kbd_rx_result["byte"]).count("1") + kbd_rx_result["parity"]) % 2 == 1, "PS/2 Host->Dev odd parity fail!"
    assert kbd_rx_result["stop_bit"] == 1, "PS/2 Host->Dev stop bit not released HIGH!"

    # Verify BRAAVOS captured hardware ACK bit (0) AND Keyboard's 0xFA reply byte!
    ack_word = await host.read(D.thr_csr(0, D.T_RXDATA))
    ack_bit = (ack_word >> 10) & 1
    assert ack_bit == 0, f"PS/2 expected hardware ACK=0, got {ack_bit} (raw=0x{ack_word:03x})"

    reply_raw11 = await host.read(D.thr_csr(0, D.T_RXDATA))
    reply_byte = (reply_raw11 >> 1) & 0xFF
    reply_par = (reply_raw11 >> 9) & 1
    assert (reply_raw11 & 1) == 0 and ((reply_raw11 >> 10) & 1) == 1
    assert (bin(reply_byte).count("1") + reply_par) % 2 == 1
    assert reply_byte == 0xFA, f"PS/2 expected keyboard 0xFA ACK reply, got 0x{reply_byte:02x}"

    dut._log.info(
        f"PS/2 PASS: Dev->Host={[hex(x) for x in rx_scancodes]} (15.0 kHz, odd parity OK), "
        f"Host->Dev=0x{kbd_rx_result['byte']:02X} (inhibit={kbd_rx_result['inhibit_clks']/60.0:.1f} us >= 100 us, "
        f"HW ACK=0, kbd reply=0x{reply_byte:02X}), 0 OD violations!"
    )


# =============================================================================
# TEST 3 (PROTOCOL #11): JTAG IEEE 1149.1 TAP Controller
# =============================================================================
@cocotb.test()
async def test_03_jtag_ieee1149_1_tap(dut):
    """Verify full 4-wire IEEE 1149.1 JTAG TAP state machine (32b IDCODE + 4b IR + 16b USER DR)."""
    host = await reset_dut(dut)
    bundle = NP.build_jtag_tap(div=1, tdi_pin=0, tck_pin=1, tdo_pin=2, tms_pin=3)

    # Verify zero power-on TCK glitch during load
    tck_glitch = False
    watching_setup = True

    async def watch_tck():
        nonlocal tck_glitch
        while watching_setup:
            await RisingEdge(dut.clk)
            if (int(dut.uio_oe.value) & (1 << 1)) and (int(dut.uio_out.value) & (1 << 1)):
                tck_glitch = True

    gw = cocotb.start_soon(watch_tck())
    await host.load_bundle(bundle, start=False)
    watching_setup = False
    await gw
    assert not tck_glitch, "JTAG: power-on TCK glitch during load!"

    # Pre-load 4 TX FIFO words: [DR1_lo16, DR1_hi16, IR_4bit, DR2_16bit]
    dr1_shift_in = 0xCAFEBABE
    new_ir = 0x5        # Select USER_DATA register (IDCODE = 0x1)
    new_user_dr = 0xA55A
    expected_idcode = 0x1BA00477
    init_user_dr = 0x1337

    for w in [dr1_shift_in & 0xFFFF, (dr1_shift_in >> 16) & 0xFFFF, new_ir, new_user_dr]:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # Full 16-state IEEE 1149.1 Behavioral JTAG TAP Slave
    TAP_NEXT = {
        "TEST_LOGIC_RESET": ("RUN_TEST_IDLE", "TEST_LOGIC_RESET"),
        "RUN_TEST_IDLE":    ("RUN_TEST_IDLE", "SELECT_DR_SCAN"),
        "SELECT_DR_SCAN":   ("CAPTURE_DR",    "SELECT_IR_SCAN"),
        "CAPTURE_DR":       ("SHIFT_DR",      "EXIT1_DR"),
        "SHIFT_DR":         ("SHIFT_DR",      "EXIT1_DR"),
        "EXIT1_DR":         ("PAUSE_DR",      "UPDATE_DR"),
        "PAUSE_DR":         ("PAUSE_DR",      "EXIT2_DR"),
        "EXIT2_DR":         ("SHIFT_DR",      "UPDATE_DR"),
        "UPDATE_DR":        ("RUN_TEST_IDLE", "SELECT_DR_SCAN"),
        "SELECT_IR_SCAN":   ("CAPTURE_IR",    "TEST_LOGIC_RESET"),
        "CAPTURE_IR":       ("SHIFT_IR",      "EXIT1_IR"),
        "SHIFT_IR":         ("SHIFT_IR",      "EXIT1_IR"),
        "EXIT1_IR":         ("PAUSE_IR",      "UPDATE_IR"),
        "PAUSE_IR":         ("PAUSE_IR",      "EXIT2_IR"),
        "EXIT2_IR":         ("SHIFT_IR",      "UPDATE_IR"),
        "UPDATE_IR":        ("RUN_TEST_IDLE", "SELECT_DR_SCAN"),
    }

    tap_state = "TEST_LOGIC_RESET"
    ir_reg = 0x1               # Default IDCODE instruction on reset
    ir_shift = 0x1
    user_dr = init_user_dr
    dr_shift = expected_idcode
    dr_len = 32
    dr1_captured_in = None
    visited_states = []
    tck_edges = 0
    contention_clks = 0

    # Enable external driver on TDO (uio[2]) only
    dut.uio_ext_oe.value = 1 << 2
    dut.uio_ext_val.value = 0

    async def jtag_tap_slave():
        nonlocal tap_state, ir_reg, ir_shift, user_dr, dr_shift, dr_len, dr1_captured_in, tck_edges, contention_clks
        while (int(dut.user_project.t_running.value) & 1) == 0:
            await RisingEdge(dut.clk)

        prev_tck = (int(dut.uio_in.value) >> 1) & 1
        while int(dut.user_project.t_running.value) & 1:
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_clks += 1
            pins = int(dut.uio_in.value)
            tdi = (pins >> 0) & 1
            tck = (pins >> 1) & 1
            tms = (pins >> 3) & 1

            # Rising edge of TCK: execute current state action & transition state
            if prev_tck == 0 and tck == 1:
                tck_edges += 1
                if tap_state == "TEST_LOGIC_RESET":
                    ir_reg = 0x1
                elif tap_state == "CAPTURE_DR":
                    if ir_reg == 0x1:
                        dr_shift = expected_idcode
                        dr_len = 32
                    elif ir_reg == 0x5:
                        dr_shift = user_dr
                        dr_len = 16
                elif tap_state == "SHIFT_DR":
                    dr_shift = ((dr_shift >> 1) | (tdi << (dr_len - 1))) & ((1 << dr_len) - 1)
                elif tap_state == "CAPTURE_IR":
                    ir_shift = 0x1  # IEEE 1149.1 requires LSBs = 2'b01 on Capture-IR!
                elif tap_state == "SHIFT_IR":
                    ir_shift = ((ir_shift >> 1) | (tdi << 3)) & 0xF

                tap_state = TAP_NEXT[tap_state][tms]
                if not visited_states or visited_states[-1] != tap_state:
                    visited_states.append(tap_state)

            # Falling edge of TCK: update TDO & latch Update-IR/DR
            elif prev_tck == 1 and tck == 0:
                if tap_state == "UPDATE_IR":
                    ir_reg = ir_shift & 0xF
                elif tap_state == "UPDATE_DR":
                    if ir_reg == 0x1:
                        dr1_captured_in = dr_shift
                    elif ir_reg == 0x5:
                        user_dr = dr_shift & 0xFFFF

                if tap_state == "SHIFT_DR":
                    dut.uio_ext_val.value = (dr_shift & 1) << 2
                elif tap_state == "SHIFT_IR":
                    dut.uio_ext_val.value = (ir_shift & 1) << 2
                else:
                    dut.uio_ext_val.value = 0

            prev_tck = tck

    slave_task = cocotb.start_soon(jtag_tap_slave())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await slave_task

    assert contention_clks == 0, f"JTAG bus contention on {contention_clks} clocks!"

    # Read 4 RX FIFO words from BRAAVOS
    rx_words = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(4)]
    got_idcode = (rx_words[1] << 16) | rx_words[0]
    got_cap_ir = (rx_words[2] >> 12) & 0xF
    got_old_user_dr = rx_words[3]

    assert got_idcode == expected_idcode, f"JTAG IDCODE mismatch: exp 0x{expected_idcode:08X}, got 0x{got_idcode:08X}"
    assert dr1_captured_in == dr1_shift_in, f"JTAG DR1 shift-in mismatch: exp 0x{dr1_shift_in:08X}, got {dr1_captured_in}"
    assert got_cap_ir == 0x1, f"JTAG Capture-IR mismatch: exp 0x1, got 0x{got_cap_ir:X}"
    assert ir_reg == new_ir, f"JTAG TAP IR not updated: exp 0x{new_ir:X}, got 0x{ir_reg:X}"
    assert got_old_user_dr == init_user_dr, f"JTAG old USER_DR mismatch: exp 0x{init_user_dr:04X}, got 0x{got_old_user_dr:04X}"
    assert user_dr == new_user_dr, f"JTAG TAP USER_DR not updated: exp 0x{new_user_dr:04X}, got 0x{user_dr:04X}"
    assert tap_state == "RUN_TEST_IDLE", f"JTAG did not return to RUN_TEST_IDLE: {tap_state}"

    # Verify required TAP states were traversed
    for req_st in ("TEST_LOGIC_RESET", "RUN_TEST_IDLE", "SELECT_DR_SCAN", "CAPTURE_DR",
                   "SHIFT_DR", "EXIT1_DR", "UPDATE_DR", "SELECT_IR_SCAN", "CAPTURE_IR",
                   "SHIFT_IR", "EXIT1_IR", "UPDATE_IR"):
        assert req_st in visited_states, f"JTAG TAP never visited {req_st}!"

    dut._log.info(
        f"JTAG PASS: {tck_edges} TCK cycles @ {bundle.metadata['tck_shift_hz']/1e6:.2f} MHz, "
        f"IDCODE=0x{got_idcode:08X}, DR1_in=0x{dr1_captured_in:08X}, "
        f"IR 0x{got_cap_ir:X}->0x{ir_reg:X}, USER_DR 0x{got_old_user_dr:04X}->0x{user_dr:04X}, 0 glitches!"
    )


# =============================================================================
# TEST 4 (PROTOCOL #12): NEC Infrared Remote Control (38 kHz Carrier + PDM)
# =============================================================================
@cocotb.test()
async def test_04_nec_ir_38khz_pdm(dut):
    """Verify NEC IR Remote 37.975 kHz carrier burst + exact 16T:8T:1T:1T/3T pulse-distance modulation."""
    host = await reset_dut(dut)
    bundle = NP.build_nec_ir(env_pin=0, mod_pin=1, div=4)
    t_clks = bundle.metadata["t_clks"]        # 1,580 clks = 26.33 us
    hi_clks = bundle.metadata["hi_clks"]      # 520 clks (32.9% duty)
    lo_clks = bundle.metadata["lo_clks"]      # 1,060 clks

    tx_addr, tx_cmd = 0x59, 0x1C
    nec_words, (exp_addr, exp_addr_inv, exp_cmd, exp_cmd_inv) = NP.pack_nec_words(tx_addr, tx_cmd)

    # Load and pre-queue 32-bit NEC frame (2 x 16-bit words)
    await host.load_bundle(bundle, start=False)
    for w in nec_words:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    env_trace = []
    mod_trace = []

    async def capture_ir():
        while (int(dut.user_project.t_running.value) & 1) == 0:
            await RisingEdge(dut.clk)
        while int(dut.user_project.t_running.value) & 1:
            await RisingEdge(dut.clk)
            v = int(dut.uio_in.value)
            env_trace.append((v >> 0) & 1)
            mod_trace.append((v >> 1) & 1)

    cap_task = cocotb.start_soon(capture_ir())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await cap_task

    # --- 1. Independent NEC Baseband Envelope Decoder (uio[0]) ---
    env_runs = extract_runs(env_trace)
    if env_runs and env_runs[0][0] == 0:
        env_runs = env_runs[1:]
    if env_runs and env_runs[-1][0] == 0:
        env_runs = env_runs[:-1]

    # Expect: Leader Mark + Leader Space + 32 x (Bit Mark + Bit Space) + Stop Mark = 67 runs!
    assert len(env_runs) == 67, f"Expected 67 NEC envelope runs, got {len(env_runs)}"

    ldr_mark = env_runs[0]
    ldr_space = env_runs[1]
    assert ldr_mark == (1, 16 * t_clks), f"NEC Leader mark mismatch: exp {16*t_clks}, got {ldr_mark}"
    assert ldr_space == (0, 8 * t_clks), f"NEC Leader space mismatch: exp {8*t_clks}, got {ldr_space}"

    # Decode 32 pulse-distance coded bits (LSB-first: addr, ~addr, cmd, ~cmd)
    raw32 = 0
    mark_widths = []
    gap0_widths, gap1_widths = [], []
    for i in range(32):
        mv, m_len = env_runs[2 + 2 * i]
        sv, s_len = env_runs[3 + 2 * i]
        assert mv == 1 and sv == 0
        assert m_len == t_clks, f"Bit {i} mark mismatch: exp {t_clks}, got {m_len}"
        mark_widths.append(m_len)
        # Tolerance +/-5% around 1T vs 3T
        if abs(s_len - t_clks) <= int(0.05 * t_clks):
            bit_val = 0
            gap0_widths.append(s_len)
        elif abs(s_len - 3 * t_clks) <= int(0.05 * t_clks):
            bit_val = 1
            gap1_widths.append(s_len)
        else:
            raise AssertionError(f"Bit {i} NEC inter-pulse gap out of spec: {s_len} clks (T={t_clks})")
        raw32 |= bit_val << i

    stop_mark = env_runs[-1]
    assert stop_mark == (1, t_clks), f"NEC Stop mark mismatch: exp {t_clks}, got {stop_mark}"

    dec_addr = (raw32 >> 0) & 0xFF
    dec_addr_inv = (raw32 >> 8) & 0xFF
    dec_cmd = (raw32 >> 16) & 0xFF
    dec_cmd_inv = (raw32 >> 24) & 0xFF
    assert (dec_addr, dec_addr_inv, dec_cmd, dec_cmd_inv) == (exp_addr, exp_addr_inv, exp_cmd, exp_cmd_inv)
    assert (dec_addr ^ dec_addr_inv) == 0xFF and (dec_cmd ^ dec_cmd_inv) == 0xFF

    # --- 2. Independent 38 kHz Carrier Modulator Verification (uio[1]) ---
    # Verify carrier NEVER pulses during any space (`mod == 1` implies `env == 1`)!
    spurious_mod = sum(1 for e, m in zip(env_trace, mod_trace) if m == 1 and e == 0)
    assert spurious_mod == 0, f"NEC IR carrier leaked into space on {spurious_mod} clocks!"

    mod_runs = extract_runs(mod_trace)
    if mod_runs and mod_runs[0][0] == 0:
        mod_runs = mod_runs[1:]
    # First 16 carrier pulses are the Leader Burst!
    ldr_hi_list = [mod_runs[2 * k][1] for k in range(16)]
    ldr_lo_list = [mod_runs[2 * k + 1][1] for k in range(15)]
    assert all(h == hi_clks for h in ldr_hi_list), f"Carrier HIGH mismatch: {set(ldr_hi_list)}"
    assert all(l == lo_clks for l in ldr_lo_list), f"Carrier LOW mismatch: {set(ldr_lo_list)}"
    meas_carrier_hz = 60_000_000.0 / (ldr_hi_list[0] + ldr_lo_list[0])
    assert abs(meas_carrier_hz - 38_000.0) / 38_000.0 < 0.005, f"Carrier off 38 kHz: {meas_carrier_hz:.1f} Hz"

    # Total carrier bursts = 16 (leader) + 32 (payload) + 1 (stop) = 49 bursts!
    total_bursts = sum(1 for v, _ in mod_runs if v == 1)
    assert total_bursts == 49, f"Expected 49 total 38 kHz bursts, got {total_bursts}"

    dut._log.info(
        f"NEC IR PASS: carrier={meas_carrier_hz/1e3:.3f} kHz ({100*hi_clks/t_clks:.1f}% duty, {total_bursts} bursts), "
        f"Leader=16.00T/8.00T, 32b PDM decoded addr=0x{dec_addr:02X}(~0x{dec_addr_inv:02X}), "
        f"cmd=0x{dec_cmd:02X}(~0x{dec_cmd_inv:02X}), 0 carrier leaks!"
    )


# =============================================================================
# TEST 5 (KILLER DEMO #1): Autonomous Zero-Host UART <-> SPI Hardware Bridge!
# =============================================================================
@cocotb.test()
async def test_05_autonomous_uart_spi_bridge(dut):
    """3-Thread + Byte-Engine 100% Autonomous UART <-> SPI Mode-0 Bridge (0 Host SPI after start!)."""
    host = await reset_dut(dut)
    xor_mask = 0x55
    bundle = NP.build_uart_spi_bridge(baud=1_500_000, spi_div=1, transform_xor=xor_mask)
    uart_cpb = bundle.metadata["uart_clocks_per_bit"]  # 40 clks/bit = 1.500 Mbps

    # Hold UART_RX (uio[0]) idle HIGH and SPI_MISO (uio[3]) driven by external SPI responder
    dut.uio_ext_oe.value = (1 << 0) | (1 << 3)
    dut.uio_ext_val.value = (1 << 0) | (0 << 3)

    # Assert 0 power-on glitches on SPI_SCLK(2), SPI_CS_N(4), UART_TX(5) during setup!
    setup_glitches = []
    watching_setup = True

    async def watch_setup():
        while watching_setup:
            await RisingEdge(dut.clk)
            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            if ((oe >> 2) & 1) and ((out >> 2) & 1) != 0:
                setup_glitches.append("SCLK!=0")
            if ((oe >> 4) & 1) and ((out >> 4) & 1) != 1:
                setup_glitches.append("CS_N!=1")
            if ((oe >> 5) & 1) and ((out >> 5) & 1) != 1:
                setup_glitches.append("UART_TX!=1")

    gw = cocotb.start_soon(watch_setup())
    await host.load_bundle(bundle, start=False)
    watching_setup = False
    await gw
    assert not setup_glitches, f"Bridge power-on glitches: {setup_glitches[:5]}"

    # 6-byte burst (> 4-deep FIFOs!) proving continuous live on-chip streaming!
    uart_in_bytes = [0x11, 0x22, 0x33, 0x44, 0xA5, 0x5A]

    def spi_responder_fn(mosi_byte: int) -> int:
        """Deterministic external SPI device response function."""
        rot = ((mosi_byte << 1) | (mosi_byte >> 7)) & 0xFF
        return (rot ^ 0x3C) & 0xFF

    expected_spi_mosi = [(b ^ xor_mask) & 0xFF for b in uart_in_bytes]
    # Note: In full-duplex SPI Mode 0, MISO shifts simultaneously with MOSI;
    # the external SPI responder echoes a fixed response table indexed by transaction #
    # so we verify BOTH exact MOSI received AND exact MISO returned over UART TX!
    spi_miso_responses = [spi_responder_fn(m) for m in expected_spi_mosi]

    spi_captured_mosi = []
    uart_tx_trace = []
    first_rx_stop_cyc = None
    first_spi_cs_cyc = None
    first_tx_start_cyc = None
    contention_clks = 0

    async def bridge_external_world():
        nonlocal first_rx_stop_cyc, first_spi_cs_cyc, first_tx_start_cyc, contention_clks
        # Wait until T0+T1+T2+BE are all active
        while (int(dut.user_project.t_running.value) & 0x7) != 0x7:
            await RisingEdge(dut.clk)

        # Build exact 1.500 Mbps UART RX stimulus (with 2-bit inter-byte spacing)
        rx_stim = []
        for b in uart_in_bytes:
            rx_stim.append((0, uart_cpb))  # Start
            for k in range(8):
                rx_stim.append(((b >> k) & 1, uart_cpb))
            rx_stim.append((1, uart_cpb * 2))  # Stop + 1-bit gap

        total_clks = len(uart_in_bytes) * 14 * uart_cpb + 600
        stim_idx = 0
        next_edge = 80
        cur_rx = 1

        # External SPI Mode-0 Responder FSM
        prev_cs = 1
        prev_sclk = 0
        spi_tx_idx = 0
        cur_miso_byte = spi_miso_responses[0]
        cur_miso_bit = 7
        cur_mosi_acc = 0
        cur_bit_cnt = 0

        for cyc in range(total_clks):
            # 1. Update external UART_RX stimulus on uio[0]
            if stim_idx < len(rx_stim) and cyc >= next_edge:
                cur_rx, dur = rx_stim[stim_idx]
                if stim_idx == 9 and first_rx_stop_cyc is None:
                    first_rx_stop_cyc = cyc
                next_edge += dur
                stim_idx += 1

            # 2. Sample SPI pins & UART_TX
            pins = int(dut.uio_in.value)
            mosi = (pins >> 1) & 1
            sclk = (pins >> 2) & 1
            cs_n = (pins >> 4) & 1
            utx = (pins >> 5) & 1
            uart_tx_trace.append(utx)

            if utx == 0 and first_tx_start_cyc is None:
                first_tx_start_cyc = cyc

            if int(dut.uio_contention.value) != 0:
                contention_clks += 1

            # SPI Mode-0 Responder: CS_N falling edge loads MSB onto MISO
            if prev_cs == 1 and cs_n == 0:
                if first_spi_cs_cyc is None:
                    first_spi_cs_cyc = cyc
                cur_miso_byte = spi_miso_responses[spi_tx_idx] if spi_tx_idx < len(spi_miso_responses) else 0xFF
                cur_miso_bit = 7
                cur_mosi_acc = 0
                cur_bit_cnt = 0
            elif cs_n == 0:
                if prev_sclk == 0 and sclk == 1:
                    # Sample MOSI on rising edge
                    cur_mosi_acc = ((cur_mosi_acc << 1) | mosi) & 0xFF
                    cur_bit_cnt += 1
                elif prev_sclk == 1 and sclk == 0:
                    # Shift next MISO bit on falling edge
                    if cur_miso_bit > 0:
                        cur_miso_bit -= 1
            elif prev_cs == 0 and cs_n == 1:
                assert cur_bit_cnt == 8, f"SPI frame had {cur_bit_cnt} bits!"
                spi_captured_mosi.append(cur_mosi_acc)
                spi_tx_idx += 1

            miso_val = ((cur_miso_byte >> cur_miso_bit) & 1) if cs_n == 0 else 0
            dut.uio_ext_val.value = (cur_rx << 0) | (miso_val << 3)
            prev_cs = cs_n
            prev_sclk = sclk
            await RisingEdge(dut.clk)

    world_task = cocotb.start_soon(bridge_external_world())

    # Single G_CTRL start launches T0 + T1 + T2 + Byte-Engine!
    await host.write(D.csr_addr(D.G_CTRL), (1 << 8) | 0x07)
    host_xfers_at_start = host.xfer_count

    # ZERO Host SPI interactions while the autonomous bridge runs!
    await world_task
    host_xfers_during_bridge = host.xfer_count - host_xfers_at_start
    assert host_xfers_during_bridge == 0, f"Host SPI was touched {host_xfers_during_bridge} times!"
    assert contention_clks == 0, f"Bus contention on {contention_clks} clocks!"

    # Verify SPI Responder received all 6 transformed bytes (`uart_in ^ 0x55`)
    assert spi_captured_mosi == expected_spi_mosi, (
        f"Bridge SPI MOSI mismatch: exp {[hex(x) for x in expected_spi_mosi]}, "
        f"got {[hex(x) for x in spi_captured_mosi]}"
    )

    # Independently decode UART TX waveform on uio[5] and verify all 6 SPI MISO responses!
    got_uart_tx = decode_uart_waveform(uart_tx_trace, uart_cpb, len(spi_miso_responses))
    assert got_uart_tx == spi_miso_responses, (
        f"Bridge UART TX mismatch: exp {[hex(x) for x in spi_miso_responses]}, "
        f"got {[hex(x) for x in got_uart_tx]}"
    )

    rx_to_spi_clks = first_spi_cs_cyc - first_rx_stop_cyc
    rx_to_tx_clks = first_tx_start_cyc - first_rx_stop_cyc

    dut._log.info(
        f"AUTONOMOUS BRIDGE PASS: 6/6 bytes streamed with 0 Host SPI ops! "
        f"UART_IN={[hex(x) for x in uart_in_bytes]} -> SPI_MOSI={[hex(x) for x in spi_captured_mosi]} "
        f"-> SPI_MISO/UART_TX={[hex(x) for x in got_uart_tx]}, "
        f"latency: RX->SPI_CS={rx_to_spi_clks} clks ({rx_to_spi_clks/60.0:.2f} us), "
        f"RX->UART_TX={rx_to_tx_clks} clks ({rx_to_tx_clks/60.0:.2f} us), 0 glitches!"
    )


# =============================================================================
# TEST 6 (KILLER DEMO #2): Hardware Auto-Baud & Unknown-Protocol RE Engine!
# =============================================================================
@cocotb.test()
async def test_06_autobaud_and_unknown_protocol_re(dut):
    """Feed 2 DIFFERENT unknown baud rates (115,200 & 921,600) to the SAME unmodified firmware!

    Verifies Pin-CLC0/1 + 24-bit TCAP + Byte-Engine + 60 MHz RLE Logic Analyzer autonomously:
      1. Measure the unknown bit period on-chip (0 host help),
      2. Compute & dynamically write T0_DIV CSR,
      3. Launch Thread 0 right on the sync byte's Stop bit & decode all remaining bytes,
      4. Capture & reconstruct the full unknown waveform from SRAM #4 via RLE Logic Analyzer!
    """
    # Build the ONE unmodified firmware image once (zero baud constants inside!)
    bundle = NP.build_autobaud_re(rx_pin=0)

    test_cases = [
        (115_200, 0x55, [0x42, 0x52, 0x56, 0x32]),   # "BRV2" @ 115,200 baud (520.83 clks/bit -> div=15)
        (921_600, 0x55, [0x4A, 0x53, 0x54, 0x21]),   # "JST!" @ 921,600 baud ( 65.10 clks/bit -> div=1)
    ]

    for unknown_baud, sync_byte, payload_bytes in test_cases:
        host = await reset_dut(dut)
        ideal_cpb = 60_000_000.0 / unknown_baud
        exp_div = max(0, ((int(round(ideal_cpb)) + 16) >> 5) - 1)

        # Hold uio[0] idle HIGH before arming Pin-CLCs & LA
        dut.uio_ext_oe.value = 1 << 0
        dut.uio_ext_val.value = 1 << 0
        await ClockCycles(dut.clk, 10)

        # Load the SAME unmodified bundle (do NOT start Thread 0!)
        await host.load_bundle(bundle, start=False)

        # Arm 60 MHz 4-ch / 12-bit RLE Logic Analyzer triggered by Pin-CLC0 (LA_CTRL = 0x1D)!
        # bit0=arm(1), bit2=4ch(1), bit3=trig_en(1), bit4=trig_clc(1) -> 0x001D
        await host.write(D.csr_addr(D.LA_CTRL), 0x001D)

        # Confirm Thread 0 is STOPPED and T0_DIV == 0 before unknown stream arrives!
        g_before = await host.read(D.csr_addr(D.G_CTRL))
        assert (g_before & 0x1) == 0, "Thread 0 must be STOPPED before Byte-Engine auto-baud starts it!"
        assert await host.read(D.thr_csr(0, D.T_DIV)) == 0

        # Start ONLY the Byte-Engine (`G_CTRL = 1 << 8`)!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)
        await ClockCycles(dut.clk, 30)  # Let BE enter WAITEV 0x40

        # Drive the UNKNOWN-BAUD 8N1 UART stream onto uio[0] (ZERO Host SPI ops during stream!)
        all_bytes = [sync_byte] + payload_bytes
        stim = []
        for b in all_bytes:
            stim.append((0, ideal_cpb))  # Start bit
            for k in range(8):
                stim.append(((b >> k) & 1, ideal_cpb))
            stim.append((1, ideal_cpb))  # Stop bit
        stim.append((1, ideal_cpb * 3))

        host_xfers_before = host.xfer_count
        next_edge = 20.0
        stim_idx = 0
        total_clks = int(round((len(all_bytes) * 10 + 4) * ideal_cpb)) + 200
        for cyc in range(total_clks):
            if stim_idx < len(stim) and cyc >= int(round(next_edge)):
                bit_v, dur = stim[stim_idx]
                dut.uio_ext_val.value = bit_v << 0
                next_edge += dur
                stim_idx += 1
            await RisingEdge(dut.clk)

        assert host.xfer_count == host_xfers_before, "Host SPI must not be touched during auto-baud!"

        # Stop RLE Logic Analyzer & flush open run
        await host.write(D.csr_addr(D.LA_CTRL), 0x0002)

        # 1. Verify Byte-Engine autonomously computed & reported (bit_clks, rx_div) via Mailbox!
        meas_bit_clks = await host.read(D.csr_addr(D.MB_DATA))
        comp_rx_div = await host.read(D.csr_addr(D.MB_DATA))
        hw_t0_div = await host.read(D.thr_csr(0, D.T_DIV))
        g_after = await host.read(D.csr_addr(D.G_CTRL))

        assert abs(meas_bit_clks - ideal_cpb) <= 1.5, (
            f"Auto-baud {unknown_baud}: measured bit_clks={meas_bit_clks}, ideal={ideal_cpb:.2f}"
        )
        assert comp_rx_div == exp_div, f"Auto-baud {unknown_baud}: exp div={exp_div}, got {comp_rx_div}"
        assert hw_t0_div == exp_div, f"T0_DIV not dynamically programmed! exp={exp_div}, got={hw_t0_div}"
        assert (g_after & 0x1) == 1, "Byte-Engine did not autonomously start Thread 0!"

        # 2. Verify Thread 0 immediately decoded ALL 4 unknown payload bytes accurately!
        got_payload = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(payload_bytes))]
        assert got_payload == payload_bytes, (
            f"Auto-baud {unknown_baud} decode mismatch: exp {[hex(x) for x in payload_bytes]}, "
            f"got {[hex(x) for x in got_payload]}"
        )

        # 3. Verify 60 MHz RLE Logic Analyzer captured & compressed the unknown waveform in SRAM #4!
        la_stat = await host.read(D.csr_addr(D.LA_STAT))
        la_words_cnt = la_stat & 0x3FF
        la_cyc_lo = await host.read(D.csr_addr(D.LA_CYC_LO))
        la_cyc_hi = await host.read(D.csr_addr(D.LA_CYC_HI))
        la_total_cyc = (la_cyc_hi << 16) | la_cyc_lo
        assert la_words_cnt > 0 and la_total_cyc > 0

        la_raw = await host.read(D.LA_SRAM_BASE, la_words_cnt)
        if isinstance(la_raw, int):
            la_raw = [la_raw]
        la_samples = L.decode_rle_words(la_raw, mode_4ch=True)
        assert len(la_samples) == la_total_cyc
        # Reconstruct bit 0 (uio[0]) from RLE trace (prepend 1 clock for the CLC trigger cycle)
        reconstructed = [0] + [s & 1 for s in la_samples]
        la_runs = extract_runs(reconstructed)

        # First run in RLE trace is the Start bit of Sync byte!
        la_first_low = la_runs[0][1]
        assert abs(la_first_low - ideal_cpb) <= 2.0, (
            f"LA start-bit run mismatch: {la_first_low} vs ideal {ideal_cpb:.1f}"
        )

        # Independently decode ALL 5 bytes (sync + payload) straight from the RLE SRAM #4 trace!
        la_decoded = decode_uart_waveform(reconstructed, float(meas_bit_clks), len(all_bytes))
        assert la_decoded == all_bytes, f"LA RLE decode mismatch: exp {all_bytes}, got {la_decoded}"

        compression = la_total_cyc / float(la_words_cnt)
        est_baud = 60_000_000.0 / meas_bit_clks
        dut._log.info(
            f"AUTO-BAUD RE PASS ({unknown_baud:,} baud): measured={meas_bit_clks} clks ({est_baud:,.1f} baud), "
            f"dynamic T0_DIV={hw_t0_div}, decoded={bytes(got_payload)!r}, "
            f"RLE LA={la_total_cyc:,} clks in {la_words_cnt} words ({compression:.1f}x compression)!"
        )
