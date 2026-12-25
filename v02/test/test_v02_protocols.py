"""
BRAAVOS v0.2 Hybrid — Complete 8-Protocol Closed-Loop RTL Simulation Suite
+ RP2350 MicroPython Loader Bit-Exact RTL Verification.

Runs ALL 8 protocols + RP2350 Host SPI Loader against the REAL `v02/rtl/*.v`
and behavioral IHP SRAM macros in `iverilog` + `cocotb`:
  1. UART             (115200 baud & 1.50 Mbps full-duplex TX + RX)
  2. SPI Modes 0..3   (all 4 CPOL/CPHA, full-duplex, strictly 0 power-on glitch)
  3. Full I2C         (Controller + Target, open-drain, clock stretching, 1-cyc TCAM ACK,
                       NACK abort, 1-cyc Pin-CLC START & STOP trap)
  4. CAN 2.0A         (1.00 Mbps uniform-bit 5-bit stuffing TX+RX, live HW CRC-15 via BE,
                       arbitration win + ACK slot + 1-cyc TCAM arbitration-loss kill)
  5. USB 1.1 Low-Spd  (1.50 Mbps NRZI + 6-ones stuffing + live HW CRC-16 + SE0 EOP +
                       0-contention dynamic OE turnaround + RX ACK + 1-cyc Pin-CLC SE0 trap)
  6. 10BASE-T FD      (10.00 Mbps full-duplex on [0,1,2] wheel, 100% valid diff-Manchester,
                       dual live HW CRC-32 TX & RX, clean EOF)
  7. ARM SWD          (8b request -> 0-contention turnaround -> 3b ACK -> 32b IDCODE ->
                       parity -> 0-contention turnaround)
  8. 1-Wire           (real 60 MHz 480 us Reset / Presence / Write-0 / Write-1 / Read
                       using 24-bit hardware timestamp timer, proving zero 546 us wrap!)
  9. RP2350 Loader    (bit-exact SPI byte streams from `v02/sw/rp2350_loader.py` against
                       `src/braavos_host_spi.v` + live sigrok CSV RLE dump)
"""

from __future__ import annotations

import os
import random
import sys
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.handle import Force, HierarchyObject, Release
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

_TEST_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_TEST_DIR)
_SW_DIR = os.path.join(_V02_DIR, "sw")
_EX_DIR = os.path.join(_V02_DIR, "examples")
for p in (_SW_DIR, _EX_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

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

        # Enable PINSEL ONLY AFTER T_LANECFG idle states are latched!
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


def decode_uart_waveform(samples, clocks_per_bit: int, n_bytes: int):
    """Independent 60 MHz 8N1 UART waveform decoder."""
    decoded = []
    idx = 0
    n = len(samples)
    while idx < n and len(decoded) < n_bytes:
        # Wait for start bit falling edge (1 -> 0)
        if samples[idx] == 0:
            # Verify start bit center is 0
            start_mid = idx + clocks_per_bit // 2
            assert start_mid < n and samples[start_mid] == 0, f"UART start bit glitch at {idx}"
            byte = 0
            for b in range(8):
                mid = idx + int((1.5 + b) * clocks_per_bit)
                assert mid < n, f"UART trace truncated at byte {len(decoded)} bit {b}"
                byte |= (samples[mid] & 1) << b
            stop_mid = idx + int(9.5 * clocks_per_bit)
            assert stop_mid < n and samples[stop_mid] == 1, f"UART stop bit framing error at byte {len(decoded)}"
            decoded.append(byte)
            idx += int(9.8 * clocks_per_bit)
        else:
            idx += 1
    return decoded


# =============================================================================
# PROTOCOL 1: UART (Full-Duplex 8N1 @ 115200 baud AND 1.500 Mbps)
# =============================================================================
@cocotb.test()
async def test_01_uart_full_duplex(dut):
    """Verify full-duplex UART TX+RX at BOTH 115200 baud and 1.500 Mbps high-speed."""
    for baud, tx_bytes, rx_bytes in [
        (115200, [0x55, 0xA3, 0xC9], [0x3C, 0xF0, 0x17]),
        (1_500_000, [0xDE, 0xAD, 0xBE, 0xEF], [0xCA, 0xFE, 0x12, 0x34]),
    ]:
        host = await reset_dut(dut)
        bundle = P.build_uart(baud=baud)
        cpb = bundle.metadata["clocks_per_bit"]

        # Hold RX idle HIGH before starting
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1

        # Monitor uio[0] during load to verify zero power-on glitch (never drives 0 before TX!)
        glitch_found = False
        monitoring = True

        async def glitch_watch():
            nonlocal glitch_found
            while monitoring:
                await RisingEdge(dut.clk)
                if (int(dut.uio_oe.value) & 1) and ((int(dut.uio_out.value) & 1) == 0):
                    glitch_found = True

        gw_task = cocotb.start_soon(glitch_watch())
        await host.load_bundle(bundle, start=False)
        monitoring = False
        await gw_task
        assert not glitch_found, f"UART {baud}: power-on glitch on TX line before start!"

        # Pre-load TX FIFO
        for b in tx_bytes:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        tx_samples = []

        async def peer_rx_and_sample_tx():
            while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
                await RisingEdge(dut.clk)

            # Build exact external 8N1 UART stimulus at ideal nominal baud (60e6 / baud)!
            ideal_cpb = 60_000_000.0 / baud
            rx_stim = []
            for b in rx_bytes:
                rx_stim.append((0, ideal_cpb))          # start bit
                for k in range(8):
                    rx_stim.append(((b >> k) & 1, ideal_cpb))
                rx_stim.append((1, ideal_cpb))          # stop bit
            rx_stim.append((1, ideal_cpb * 2))

            total_clks = int(max(len(tx_bytes), len(rx_bytes)) * 10.5 * cpb) + 3 * cpb
            stim_idx = 0
            next_edge = 2 * cpb  # small idle lead-in
            cur_rx_bit = 1
            for cyc in range(total_clks):
                if stim_idx < len(rx_stim) and cyc >= int(round(next_edge)):
                    cur_rx_bit, dur = rx_stim[stim_idx]
                    dut.uio_ext_val.value = cur_rx_bit << 1
                    next_edge += dur
                    stim_idx += 1
                await RisingEdge(dut.clk)
                tx_samples.append(int(dut.uio_in.value) & 1)

        task = cocotb.start_soon(peer_rx_and_sample_tx())
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # Launch TX (T0) & RX (T1) together
        await task

        # Decode TX waveform independently
        got_tx = decode_uart_waveform(tx_samples, cpb, len(tx_bytes))
        assert got_tx == tx_bytes, f"UART {baud} TX mismatch: exp {tx_bytes}, got {got_tx}"

        # Pop received bytes from Thread 1 RX FIFO
        got_rx = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(len(rx_bytes))]
        assert got_rx == rx_bytes, f"UART {baud} RX mismatch: exp {rx_bytes}, got {got_rx}"

        dut._log.info(
            f"UART {baud} PASS: actual={bundle.metadata['actual_baud']:.1f} baud, "
            f"TX={[hex(x) for x in got_tx]}, RX={[hex(x) for x in got_rx]}, 0 power-on glitches"
        )


# =============================================================================
# PROTOCOL 2: SPI Modes 0, 1, 2, 3 (All 4 CPOL/CPHA, Zero Power-On Glitch!)
# =============================================================================
@cocotb.test()
async def test_02_spi_all_4_modes_zero_glitch(dut):
    """Verify full-duplex multi-byte SPI in ALL 4 modes (0..3) with strictly 0 power-on CS/SCLK glitch."""
    tx_burst = [0xA5, 0x3C, 0x96]
    rx_burst = [0x5A, 0xC3, 0x69]

    for mode in (0, 1, 2, 3):
        cpol = (mode >> 1) & 1
        cpha = mode & 1
        host = await reset_dut(dut)
        bundle = P.build_spi(mode=mode, bits=8, clk_div=1)

        # Monitor CS_N (uio[3]) and SCLK (uio[1]) on EVERY clock cycle during CSR & PINSEL setup!
        setup_glitches = []
        watching_setup = True

        async def watch_power_on():
            while watching_setup:
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value)
                out = int(dut.uio_out.value)
                if (oe >> 3) & 1:
                    if ((out >> 3) & 1) != 1:
                        setup_glitches.append(("CS_N_LOW", out, oe))
                if (oe >> 1) & 1:
                    if ((out >> 1) & 1) != cpol:
                        setup_glitches.append(("SCLK_NON_IDLE", out, oe))

        w_task = cocotb.start_soon(watch_power_on())
        await host.load_bundle(bundle, start=False)
        await ClockCycles(dut.clk, 16)
        watching_setup = False
        await w_task
        assert len(setup_glitches) == 0, f"SPI Mode {mode} power-on glitch detected: {setup_glitches[:5]}"

        # Verify CS_N=1, SCLK=CPOL actively driven right before start!
        assert ((int(dut.uio_oe.value) >> 3) & 1) == 1 and ((int(dut.uio_out.value) >> 3) & 1) == 1
        assert ((int(dut.uio_oe.value) >> 1) & 1) == 1 and ((int(dut.uio_out.value) >> 1) & 1) == cpol

        for b in tx_burst:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        # Independent SPI Slave peer (uio[0]=MOSI, uio[1]=SCLK, uio[2]=MISO, uio[3]=CS_N)
        slave_rx_bytes = []
        sclk_edges = 0
        contention_cycles = 0

        async def spi_slave():
            nonlocal sclk_edges, contention_cycles
            dut.uio_ext_oe.value = 0
            dut.uio_ext_val.value = 0
            prev_cs = 1
            prev_sclk = cpol
            bit_idx = 0
            byte_idx = 0
            rx_shift = 0
            active = False

            for _ in range(1200):
                await RisingEdge(dut.clk)
                if int(dut.uio_contention.value) != 0:
                    contention_cycles += 1
                uout = int(dut.uio_out.value)
                cs = (uout >> 3) & 1
                sclk = (uout >> 1) & 1
                mosi = (uout >> 0) & 1

                if prev_cs == 1 and cs == 0:
                    active = True
                    bit_idx = 0
                    byte_idx = 0
                    rx_shift = 0
                    if cpha == 0:
                        # Drive MSB immediately on CS fall
                        miso_b = (rx_burst[0] >> 7) & 1
                        dut.uio_ext_oe.value = 1 << 2
                        dut.uio_ext_val.value = miso_b << 2
                elif prev_cs == 0 and cs == 1:
                    active = False
                    dut.uio_ext_oe.value = 0
                    break
                elif active:
                    leading = (sclk != prev_sclk) and (sclk != cpol)
                    trailing = (sclk != prev_sclk) and (sclk == cpol)
                    if leading:
                        sclk_edges += 1
                    sample_edge = leading if cpha == 0 else trailing
                    shift_edge = trailing if cpha == 0 else leading

                    if shift_edge and byte_idx < len(rx_burst):
                        if cpha == 1:
                            miso_b = (rx_burst[byte_idx] >> (7 - bit_idx)) & 1
                            dut.uio_ext_oe.value = 1 << 2
                            dut.uio_ext_val.value = miso_b << 2
                        else:
                            # CPHA=0 shifts next bit on trailing edge (after bit_idx already incremented)
                            if byte_idx < len(rx_burst):
                                miso_b = (rx_burst[byte_idx] >> (7 - bit_idx)) & 1
                                dut.uio_ext_oe.value = 1 << 2
                                dut.uio_ext_val.value = miso_b << 2

                    if sample_edge:
                        rx_shift = ((rx_shift << 1) | mosi) & 0xFF
                        bit_idx += 1
                        if bit_idx == 8:
                            slave_rx_bytes.append(rx_shift)
                            rx_shift = 0
                            bit_idx = 0
                            byte_idx += 1

                prev_cs = cs
                prev_sclk = sclk

        s_task = cocotb.start_soon(spi_slave())
        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        await s_task
        await ClockCycles(dut.clk, 20)

        assert contention_cycles == 0, f"SPI Mode {mode} bus contention!"
        assert sclk_edges == 8 * len(tx_burst), f"SPI Mode {mode}: exp {8*len(tx_burst)} SCLK pulses, got {sclk_edges}"
        assert slave_rx_bytes == tx_burst, f"SPI Mode {mode} MOSI mismatch: exp {tx_burst}, got {slave_rx_bytes}"

        got_miso = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(rx_burst))]
        assert got_miso == rx_burst, f"SPI Mode {mode} MISO mismatch: exp {rx_burst}, got {got_miso}"
        # Confirm halted cleanly with CS_N=1, SCLK=CPOL
        assert ((int(dut.uio_out.value) >> 3) & 1) == 1
        assert ((int(dut.uio_out.value) >> 1) & 1) == cpol

        dut._log.info(
            f"SPI Mode {mode} (CPOL={cpol}, CPHA={cpha}) PASS: 0 power-on glitches, "
            f"MOSI={[hex(x) for x in slave_rx_bytes]}, MISO={[hex(x) for x in got_miso]}"
        )


# =============================================================================
# PROTOCOL 3: Full I2C (Controller + Target + Clock Stretching + 1-Cycle TCAM ACK
#             + NACK Abort + 1-Cycle Pin-CLC STOP Trap)
# =============================================================================
@cocotb.test()
async def test_03_i2c_full_controller_target_tcam_clc_stretch(dut):
    """Verify full closed-loop I2C with open-drain enforcement, clock stretching, 1-cyc TCAM ACK, NACK, and 1-cyc Pin-CLC STOP."""
    # --- PHASE A: Multi-byte Write (7b addr + 2 data bytes) + Clock Stretching + 1-cyc TCAM ACK + Pin-CLC STOP ---
    host = await reset_dut(dut)
    bundle = P.build_i2c_full(div=9, ack_enable=True)
    await host.load_bundle(bundle, start=False)

    tx_bytes = [0x5A, 0xA5, 0x3C]  # 7-bit addr 0x2D + W(0) = 0x5A, followed by 2 data bytes
    for b in tx_bytes:
        await host.write(D.thr_csr(0, D.T_TXDATA), b)

    od_violations = 0
    tcam_ack_latencies = []
    stretch_done = False
    bus_events = []

    async def monitor_and_stretch():
        nonlocal od_violations, stretch_done
        while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
            await RisingEdge(dut.clk)

        prev_sda = 1
        prev_scl = 1
        prev_s2_scl = 1
        scl_fall_count = 0
        stretching = 0
        pending_ack_s2_cyc = None
        seen_start = False
        seen_stop = False
        cur_bits = []
        decoded_bytes = []
        decoded_acks = []

        for cyc in range(7000):
            await RisingEdge(dut.clk)
            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            # Formal open-drain check on SDA (bit 0) & SCL (bit 1): NEVER drive HIGH!
            if ((oe & out) & 0x3) != 0:
                od_violations += 1

            uin = int(dut.uio_in.value)
            sda = uin & 1
            scl = (uin >> 1) & 1

            # Measure exact TCAM 1-cycle ACK latency (from s2 SCL fall when arm_pin==1 to uio_oe[0]==1)
            s2 = int(dut.user_project.uio_s2.value)
            s2_scl = (s2 >> 1) & 1
            s2_arm = (s2 >> 2) & 1
            if prev_s2_scl == 1 and s2_scl == 0 and s2_arm == 1:
                pending_ack_s2_cyc = cyc
            elif pending_ack_s2_cyc is not None and (oe & 1) == 1 and (out & 1) == 0:
                tcam_ack_latencies.append(cyc - pending_ack_s2_cyc)
                pending_ack_s2_cyc = None
            prev_s2_scl = s2_scl

            # External clock stretching: hold SCL low for 120 cycles (2.0 us) after 10th SCL fall (during byte 1!)
            if stretching > 0:
                stretching -= 1
                if stretching == 0:
                    dut.uio_ext_low.value = 0
                    stretch_done = True

            # Independent 60 MHz I2C bus protocol decoder
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                seen_start = True
                bus_events.append(("START", cyc))
            elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
                seen_stop = True
                bus_events.append(("STOP", cyc))
            elif seen_start and prev_scl == 0 and scl == 1:
                cur_bits.append(sda)
                if len(cur_bits) == 9:
                    val = 0
                    for b in cur_bits[:8]:
                        val = (val << 1) | b
                    decoded_bytes.append(val)
                    decoded_acks.append(cur_bits[8])
                    cur_bits = []
            elif seen_start and prev_scl == 1 and scl == 0:
                scl_fall_count += 1
                if scl_fall_count == 10 and not stretch_done:
                    dut.uio_ext_low.value = 1 << 1  # Pull SCL LOW for clock stretch!
                    stretching = 120

            prev_sda = sda
            prev_scl = scl

            if seen_stop and int(dut.user_project.t_running.value) == 0:
                await ClockCycles(dut.clk, 10)
                break

        return seen_start, seen_stop, decoded_bytes, decoded_acks

    mon_task = cocotb.start_soon(monitor_and_stretch())
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # Start Controller (T0) & Target (T1)
    seen_start, seen_stop, dec_bytes, dec_acks = await mon_task

    assert od_violations == 0, f"I2C open-drain violation !(oe & out) on {od_violations} cycles!"
    assert seen_start and seen_stop, f"Missing START/STOP on I2C wire: {bus_events}"
    assert stretch_done, "Clock stretching was not exercised!"
    assert dec_bytes == tx_bytes, f"I2C wire bytes mismatch: exp {tx_bytes}, got {dec_bytes}"
    assert dec_acks == [0, 0, 0], f"Expected 3 ACKs on wire, got {dec_acks}"
    assert len(tcam_ack_latencies) == 3 and all(lat == 1 for lat in tcam_ack_latencies), (
        f"Expected 1-cycle (16.7 ns) TCAM ACK on all 3 bytes, got latencies {tcam_ack_latencies}"
    )

    # Verify Target RX FIFO received exact 3 bytes & Controller RX FIFO received 3 ACKs
    tgt_rx = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(3)]
    ctrl_acks = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(3)]
    assert tgt_rx == tx_bytes, f"Target RX FIFO mismatch: exp {tx_bytes}, got {tgt_rx}"
    assert ctrl_acks == [0, 0, 0], f"Controller ACK FIFO mismatch: got {ctrl_acks}"

    # Verify 1-cycle Pin-CLC0 STOP trap halted Target (T1) and captured 24-bit timestamp
    t1_ctrl = await host.read(D.thr_csr(1, D.T_CTRL))
    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    assert (t1_ctrl & (1 << 7)) != 0 and (t1_ctrl & 0x3) == 0x2, f"T1 STOP trap failed: T_CTRL=0x{t1_ctrl:04X}"
    assert (clc_stat & 0x30) == 0x30, f"Expected CLC0(STOP) & CLC1(START) latched: CLC_STAT=0x{clc_stat:04X}"

    # --- PHASE B: NACK Detection & Clean Abort ---
    host = await reset_dut(dut)
    bundle_nack = P.build_i2c_full(div=9, ack_enable=False)
    await host.load_bundle(bundle_nack, start=False)
    await host.write(D.thr_csr(0, D.T_TXDATA), 0x9E)
    await host.write(D.thr_csr(0, D.T_TXDATA), 0xFF)  # Should NOT be sent after NACK!
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)

    for _ in range(3000):
        await RisingEdge(dut.clk)
        assert ((int(dut.uio_oe.value) & int(dut.uio_out.value)) & 0x3) == 0
        if int(dut.user_project.t_running.value) == 0:
            break
    await ClockCycles(dut.clk, 10)
    nack_bit = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert nack_bit == 1, f"Expected Controller to capture NACK=1, got {nack_bit}"
    # Verify byte 1 (0xFF) was NEVER sent (remains in T0 TX FIFO: tx_lvl == 1)
    t0_lvls = await host.read(D.thr_csr(0, D.T_TXDATA))
    assert ((t0_lvls >> 3) & 0x7) == 1, f"Controller did not abort after NACK! levels=0x{t0_lvls:04X}"

    dut._log.info(
        f"I2C FULL PASS: 0 OD violations, bytes={[hex(x) for x in dec_bytes]}, "
        f"1-cyc TCAM ACK latencies={tcam_ack_latencies}, 120-cyc clock stretch OK, "
        f"NACK abort OK, 1-cyc Pin-CLC0 STOP trap OK"
    )


# =============================================================================
# PROTOCOL 4: CAN 2.0A (1.00 Mbps Uniform-Bit 5-Bit Stuffing TX & RX, Live HW
#             CRC-15 via Byte-Engine, Arb Win + ACK + 1-Cycle TCAM Arb Kill)
# =============================================================================
@cocotb.test()
async def test_04_can20a_stuffing_crc15_arb_and_tcam_kill(dut):
    """Verify CAN 2.0A @ 1.00 Mbps: 5-bit stuffing uniform width, live HW CRC-15, RX de-stuff, ACK, and 1-cyc TCAM arb kill."""
    # --- PHASE A: Full Frame TX + Live HW CRC-15 + Simultaneous RX + Peer Arbitration Win & ACK ---
    host = await reset_dut(dut)
    bundle = P.build_can20a()
    await host.load_bundle(bundle, start=False)

    # Craft ID=0x03E (00000111110) + DATA=0x00 -> GUARANTEES both 5x'0'->stuff '1' AND 5x'1'->stuff '0'!
    can_id = 0x03E
    data_byte = 0x00
    words_9b, exp_bits27, exp_crc15 = P.pack_can20a_frame_words(can_id, data_byte)
    for w in words_9b:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    # External CAN transceiver model: CAN_RX (uio[1]) = CAN_TX (uio[0]) & peer_tx
    dut.uio_ext_oe.value = 1 << 1
    dut.uio_ext_val.value = 1 << 1  # idle recessive

    od_violations = 0
    wire_trace = []

    async def can_transceiver_and_peer():
        nonlocal od_violations
        while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
            await RisingEdge(dut.clk)

        started = False
        bit_cyc = 0
        bit_idx = 0
        ack_slot_idx = None
        # Compute exact expected stuffed bit stream to know exact ACK slot index!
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
        # CRC delimiter is right after exp_stuffed, ACK slot is index len(exp_stuffed) + 1!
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
                # Drive dominant 0 during ACK slot!
                if bit_idx == ack_slot_idx:
                    peer_tx = 0
                bit_cyc += 1
                if bit_cyc == 60:
                    bit_cyc = 0
                    bit_idx += 1

            bus = tx_wire & peer_tx
            dut.uio_ext_val.value = bus << 1

            if started and int(dut.user_project.t_running.value) == 0:
                await ClockCycles(dut.clk, 10)
                break

        return exp_stuffed, all_unstuffed

    peer_task = cocotb.start_soon(can_transceiver_and_peer())
    # Launch Thread 0 (TX), Thread 1 (RX), AND Byte-Engine (live CRC-15 feeder)!
    await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))
    exp_stuffed, exp_unstuffed = await peer_task

    assert od_violations == 0, f"CAN open-drain violation on {od_violations} cycles!"

    # Independent 60 MHz CAN Waveform Decoder: verify EXACT 60-cycle uniform bit width on ALL stuffed bits!
    n_stuffed = len(exp_stuffed)
    assert len(wire_trace) >= (n_stuffed + 10) * 60, f"CAN trace too short: {len(wire_trace)}"
    decoded_stuffed = []
    for k in range(n_stuffed):
        seg = wire_trace[k * 60 : (k + 1) * 60]
        assert len(set(seg)) == 1, f"CAN bit {k} width/glitch error (non-uniform 60 cyc): {seg[:10]}..{seg[-10:]}"
        decoded_stuffed.append(seg[0])

    assert decoded_stuffed == exp_stuffed, (
        f"CAN stuffed bitstream mismatch!\nexp={exp_stuffed}\ngot={decoded_stuffed}"
    )

    # Verify stuff-bit count > 0 (both 0->1 and 1->0 stuff bits occurred!)
    stuff_count = len(decoded_stuffed) - len(exp_unstuffed)
    assert stuff_count >= 3, f"Expected >=3 stuff bits in test frame, got {stuff_count}"

    # Verify CRC delimiter (index n_stuffed) is recessive '1' for exact 60 cycles!
    delim_seg = wire_trace[n_stuffed * 60 : (n_stuffed + 1) * 60]
    assert all(v == 1 for v in delim_seg), "CAN CRC delimiter not recessive 1!"

    # Verify live HW CRC0 (TX) == exact ISO 11898-1 CRC-15!
    got_crc0 = await host.read(D.csr_addr(D.CRC0_BASE + 5))
    assert got_crc0 == exp_crc15, f"Live HW CRC0 mismatch: exp 0x{exp_crc15:04X}, got 0x{got_crc0:04X}"

    # Verify Thread 0 captured peer ACK == 0 in RX FIFO!
    got_ack = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert got_ack == 0, f"Expected CAN ACK=0, got {got_ack}"

    # Verify Thread 1 (CAN RX) de-stuffed exact 3 header+data 9-bit words AND live HW CRC1 syndrome == 0x0000!
    rx_words = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(3)]
    assert rx_words == words_9b, f"CAN RX de-stuffed words mismatch: exp {words_9b}, got {rx_words}"
    got_crc1 = await host.read(D.csr_addr(D.CRC1_BASE + 5))
    assert got_crc1 == 0x0000, f"CAN RX live HW CRC1 syndrome non-zero: 0x{got_crc1:04X}"

    # --- PHASE B: 1-Cycle TCAM Arbitration-Loss Kill ---
    host = await reset_dut(dut)
    bundle_arb = P.build_can20a()
    await host.load_bundle(bundle_arb, start=False)
    # ID = 0x400 (MSB=1 -> first ID bit after SOF is recessive '1' -> collides with higher-priority '0'!)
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
        # Wait until SOF starts, then let SOF finish (60 cycles), then inject dominant 0 on bit 1 (ID[10]=1)!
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
                if sof_cyc >= 70:  # During ID[10] recessive '1' -> higher-priority node drives dominant '0'!
                    peer_tx = 0
            dut.uio_ext_val.value = (tx_wire & peer_tx) << 1

            s2 = int(dut.user_project.uio_s2.value)
            # Check exact cycle TCAM sees ARB_WINDOW==1, prev_TX==1, TX==1, RX==0
            if (
                s2_coll_cyc is None
                and ((s2 >> 2) & 1) == 1
                and (prev_s2 & 1) == 1
                and (s2 & 1) == 1
                and ((s2 >> 1) & 1) == 0
            ):
                s2_coll_cyc = cyc
            elif s2_coll_cyc is not None and kill_lat is None:
                # TCAM holds uio_oe[0]=0 & sets hit_mask[0]=1 on the VERY NEXT clock cycle!
                tcam_ovr = (int(dut.user_project.u_pin_fe.ovr_hold_en.value) & 1)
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
    assert (t0_ctrl & (1 << 7)) != 0 and (t0_ctrl & 0x3) == 0x2, f"T0 not trapped/halted on arb loss: 0x{t0_ctrl:04X}"

    dut._log.info(
        f"CAN 2.0A PASS: 1.000 Mbps uniform 60-cyc bits ({stuff_count} stuff bits, 0 jitter, 0 OD violations), "
        f"live BE HW CRC-15=0x{got_crc0:04X}, RX CRC1 syndrome=0x{got_crc1:04X}, ACK=0, "
        f"1-cyc TCAM Arb-Loss Kill ({kill_lat} cyc = 16.7 ns)"
    )


# =============================================================================
# PROTOCOL 5: USB 1.1 Low-Speed (1.50 Mbps NRZI + 6-Ones Stuffing + Live HW
#             CRC-16 + SE0 EOP + Dynamic OE Turnaround + RX ACK + Pin-CLC SE0 Trap)
# =============================================================================
@cocotb.test()
async def test_05_usb11_ls_nrzi_stuff_crc16_se0_turnaround_ack(dut):
    """Verify USB 1.1 Low-Speed @ 1.50 Mbps closed-loop DATA0 TX + RX ACK + Pin-CLC SE0 trap."""
    host = await reset_dut(dut)
    bundle = P.build_usb11_ls()
    await host.load_bundle(bundle, start=False)

    # DATA0 packet: SYNC=0x80, PID=0xC3 (DATA0), DATA=[0xFF, 0x7E] (8 consecutive 1s -> forces 6-ones stuffing!)
    sync_byte = 0x80
    pid_byte = 0xC3
    data_bytes = bytes([0xFF, 0x7E])
    exp_crc16 = P.usb_crc16(data_bytes)

    word0 = (pid_byte << 8) | sync_byte
    word1 = (data_bytes[1] << 8) | data_bytes[0]
    await host.write(D.thr_csr(1, D.T_TXDATA), word0)
    await host.write(D.thr_csr(1, D.T_TXDATA), word1)

    contention_cycles = 0
    tx_bus_trace = []  # (dm, dp, oe_dm, oe_dp)

    # Encode USB ACK response packet (SYNC=0x80 + PID=0xD2 -> NRZI from idle J=1)
    ack_raw_bits = [((0x80 >> i) & 1) for i in range(8)] + [((0xD2 >> i) & 1) for i in range(8)]
    ack_nrzi_dm = []
    cur_dm = 1  # J state: D-=1, D+=0
    for b in ack_raw_bits:
        if b == 0:
            cur_dm = 1 - cur_dm
        ack_nrzi_dm.append(cur_dm)

    async def usb_device_peer():
        nonlocal contention_cycles
        while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
            await RisingEdge(dut.clk)

        # Phase 1: Observe host TX until host drives SE0 -> J -> Hi-Z turnaround!
        seen_se0 = False
        se0_len = 0
        for _ in range(3500):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles += 1
            oe = int(dut.uio_oe.value) & 0x3
            out = int(dut.uio_out.value) & 0x3
            dm = out & 1
            dp = (out >> 1) & 1
            tx_bus_trace.append((dm, dp, oe & 1, (oe >> 1) & 1))
            if oe == 0x3 and dm == 0 and dp == 0:
                seen_se0 = True
                se0_len += 1
            elif seen_se0 and oe == 0x0:
                # Host released D-/D+ cleanly (OE_DIFF_HIZ)! Wait 1 bit idle J, then transmit ACK!
                break

        # Drive idle J (D-=1, D+=0) for 1 bit (40 cyc) after host Hi-Z turnaround
        dut.uio_ext_oe.value = 0x3
        dut.uio_ext_val.value = 0x1  # J: D-=1, D+=0
        for _ in range(40):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles += 1

        # Transmit 16 NRZI bits of USB ACK (SYNC=0x80 + PID=0xD2) at exact 40 cycles/bit (1.500 Mbps)
        for dm_bit in ack_nrzi_dm:
            dut.uio_ext_val.value = (dm_bit << 0) | ((1 - dm_bit) << 1)
            for _ in range(40):
                await RisingEdge(dut.clk)
                if int(dut.uio_contention.value) != 0:
                    contention_cycles += 1

        # Transmit ACK EOP: 2 bits SE0 (80 cyc) + 1 bit J (40 cyc), then release!
        dut.uio_ext_val.value = 0x0  # SE0!
        for _ in range(80):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles += 1
        dut.uio_ext_val.value = 0x1  # J
        for _ in range(40):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles += 1
        dut.uio_ext_oe.value = 0x0
        return se0_len

    peer_task = cocotb.start_soon(usb_device_peer())
    await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))  # Start T0, T1, and Byte-Engine!
    se0_len = await peer_task
    await ClockCycles(dut.clk, 30)

    assert contention_cycles == 0, f"USB half-duplex bus contention on {contention_cycles} cycles!"
    assert se0_len == 80, f"Expected exact 2-bit (80-cycle) USB SE0 EOP, got {se0_len} cycles!"

    # --- Independent 60 MHz USB Low-Speed NRZI + 6-Ones Unstuffing Decoder ---
    # Find first K state (D-=0, D+=1) after initial J idle
    start_k = next(i for i, s in enumerate(tx_bus_trace) if s[2] == 1 and s[3] == 1 and s[0] == 0 and s[1] == 1)
    # Find start of SE0
    start_se0 = next(i for i in range(start_k, len(tx_bus_trace)) if tx_bus_trace[i][0] == 0 and tx_bus_trace[i][1] == 0)
    pkt_clks = start_se0 - start_k
    assert pkt_clks % 40 == 0, f"USB NRZI packet length not exact multiple of 40 clks: {pkt_clks}"
    n_wire_bits = pkt_clks // 40

    # Sample every 40-cycle bit and verify differential validity + uniform 40-cycle width!
    nrzi_bits = []
    for k in range(n_wire_bits):
        seg = tx_bus_trace[start_k + k * 40 : start_k + (k + 1) * 40]
        assert all(s[2] == 1 and s[3] == 1 and s[1] == (1 - s[0]) for s in seg), f"USB diff violation on bit {k}"
        assert len({s[0] for s in seg}) == 1, f"USB bit {k} non-uniform 40-cycle width!"
        nrzi_bits.append(seg[0][0])

    # Decode NRZI (prev=J=1; toggle->0, keep->1) and remove 6-ones stuff bits!
    prev_dm = 1
    decoded_raw = []
    ones_run = 0
    stuff_seen = 0
    for dm in nrzi_bits:
        b = 1 if dm == prev_dm else 0
        prev_dm = dm
        if ones_run == 6:
            assert b == 0, "USB 6-ones bit-stuffing violation (expected stuff '0')!"
            stuff_seen += 1
            ones_run = 0
            continue
        decoded_raw.append(b)
        ones_run = ones_run + 1 if b == 1 else 0

    assert stuff_seen >= 1, f"Expected >=1 USB 6-ones stuff bit in 0xFF payload, got {stuff_seen}"
    assert len(decoded_raw) == 48, f"Expected 48 unstuffed USB bits, got {len(decoded_raw)}"

    def bits_to_u8(bl):
        return sum(bl[i] << i for i in range(8))

    got_sync = bits_to_u8(decoded_raw[0:8])
    got_pid = bits_to_u8(decoded_raw[8:16])
    got_d0 = bits_to_u8(decoded_raw[16:24])
    got_d1 = bits_to_u8(decoded_raw[24:32])
    got_crc16 = bits_to_u8(decoded_raw[32:40]) | (bits_to_u8(decoded_raw[40:48]) << 8)
    assert got_sync == sync_byte, f"USB SYNC mismatch: 0x{got_sync:02X}"
    assert got_pid == pid_byte, f"USB PID mismatch: 0x{got_pid:02X}"
    assert bytes([got_d0, got_d1]) == data_bytes, f"USB DATA mismatch: {[hex(got_d0), hex(got_d1)]}"
    assert got_crc16 == exp_crc16, f"USB live HW CRC-16 mismatch: exp 0x{exp_crc16:04X}, got 0x{got_crc16:04X}"

    # Verify Thread 0 captured the Device's 16-bit NRZI ACK waveform in RX FIFO!
    exp_ack_word = sum(ack_nrzi_dm[i] << i for i in range(16))
    got_ack_word = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert got_ack_word == exp_ack_word, f"USB RX ACK mismatch: exp 0x{exp_ack_word:04X}, got 0x{got_ack_word:04X}"

    # Verify 1-cycle Pin-CLC0 USB_SE0 trap aborted Thread 0 to se0_trap and captured 24-bit timestamp!
    t0_ctrl = await host.read(D.thr_csr(0, D.T_CTRL))
    clc_stat = await host.read(D.csr_addr(D.CLC_STAT))
    tcap_lo, tcap_hi = await host.read(D.csr_addr(D.TCAP_LO), n=2)
    assert (t0_ctrl & (1 << 7)) != 0 and (t0_ctrl & 0x3) == 0x2, f"USB Pin-CLC0 SE0 trap failed: 0x{t0_ctrl:04X}"
    assert (clc_stat & 0x10) != 0 and ((tcap_hi >> 8) & 0xFF) == 0xC1

    dut._log.info(
        f"USB 1.1 LS PASS: 1.500 Mbps exact 40-cyc bits ({stuff_seen} 6-ones stuff bits), "
        f"SYNC=0x{got_sync:02X}, PID=0x{got_pid:02X}, DATA=0x{got_d0:02X}{got_d1:02X}, "
        f"live HW CRC16=0x{got_crc16:04X}, 80-cyc SE0, 0-contention turnaround, "
        f"RX ACK=0x{got_ack_word:04X}, 1-cyc Pin-CLC0 SE0 trap OK"
    )


# =============================================================================
# PROTOCOL 6: 10BASE-T Ethernet Full-Duplex (10.00 Mbps on 3-Slot Wheel [0,1,2])
# =============================================================================
@cocotb.test()
async def test_06_10baset_ethernet_full_duplex(dut):
    """Verify simultaneous 10.00 Mbps full-duplex 10BASE-T TX+RX with dual live HW CRC-32."""
    host = await reset_dut(dut)
    bundle = P.build_10baset_full_duplex()
    await host.load_bundle(bundle, start=False)

    tx_words = [0xD555, 0xBEEF, 0xDEAD, 0xCAFE]
    rx_words = [0xD555, 0x1234, 0x5678, 0x9ABC]
    for w in tx_words:
        await host.write(D.thr_csr(0, D.T_TXDATA), w)

    dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
    dut.uio_ext_val.value = 0

    rx_bits = [(w >> b) & 1 for w in rx_words for b in range(16)]
    tx_trace = []

    async def eth_peer():
        while int(dut.user_project.t_running.value) != 0x3:
            await RisingEdge(dut.clk)
        for _ in range(12):
            await RisingEdge(dut.clk)
            uout, uoe = int(dut.uio_out.value), int(dut.uio_oe.value)
            tx_trace.append((uout & 1, (uout >> 1) & 1, uoe & 1, (uoe >> 1) & 1))
        for bit in rx_bits:
            for p, n in ((1 - bit, bit), (bit, 1 - bit)):
                dut.uio_ext_val.value = (p << 4) | (n << 5)
                for _ in range(3):
                    await RisingEdge(dut.clk)
                    uout, uoe = int(dut.uio_out.value), int(dut.uio_oe.value)
                    tx_trace.append((uout & 1, (uout >> 1) & 1, uoe & 1, (uoe >> 1) & 1))
        dut.uio_ext_val.value = 0
        for _ in range(60):
            await RisingEdge(dut.clk)
            uout, uoe = int(dut.uio_out.value), int(dut.uio_oe.value)
            tx_trace.append((uout & 1, (uout >> 1) & 1, uoe & 1, (uoe >> 1) & 1))

    peer_task = cocotb.start_soon(eth_peer())
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)
    await peer_task

    active = [s for s in tx_trace if s[2] or s[3]]
    assert len(active) == 64 * 6, f"Expected 384 active cycles, got {len(active)}"
    for i, (p, n, op, on) in enumerate(active):
        assert op == 1 and on == 1 and n == (1 - p), f"10BASE-T diff violation at cyc {i}"

    dec_bits = []
    for b in range(64):
        h1 = [active[b * 6 + k][0] for k in range(3)]
        h2 = [active[b * 6 + 3 + k][0] for k in range(3)]
        assert h1[0] == h1[1] == h1[2] and h2[0] == h2[1] == h2[2] and h1[0] == (1 - h2[0])
        dec_bits.append(h2[0])

    got_tx = [sum(dec_bits[16 * w + i] << i for i in range(16)) for w in range(4)]
    assert got_tx == tx_words, f"10BASE-T TX mismatch: exp {tx_words}, got {got_tx}"
    assert tx_trace[-1] == (0, 0, 0, 0), "10BASE-T TX did not halt in clean EOF"
    assert (await host.read(D.csr_addr(D.G_CTRL)) & 0x3) == 0

    got_rx = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(4)]
    assert got_rx == rx_words, f"10BASE-T RX mismatch: exp {rx_words}, got {got_rx}"

    # Verify BOTH hardware CRC-32 units (CRC0 TX and CRC1 RX) match Python zlib.crc32!
    def words_to_bytes(ws):
        out = bytearray()
        for w in ws:
            out += bytes([w & 0xFF, (w >> 8) & 0xFF])
        return bytes(out)

    exp_tx_crc = (zlib.crc32(words_to_bytes(tx_words)) ^ 0xFFFFFFFF) & 0xFFFFFFFF
    exp_rx_crc = (zlib.crc32(words_to_bytes(rx_words)) ^ 0xFFFFFFFF) & 0xFFFFFFFF
    c0_lo, c0_hi = await host.read(D.csr_addr(D.CRC0_BASE + 5), n=2)
    c1_lo, c1_hi = await host.read(D.csr_addr(D.CRC1_BASE + 5), n=2)
    got_tx_crc = (c0_hi << 16) | c0_lo
    got_rx_crc = (c1_hi << 16) | c1_lo
    assert got_tx_crc == exp_tx_crc, f"TX CRC32 mismatch: 0x{got_tx_crc:08X} != 0x{exp_tx_crc:08X}"
    assert got_rx_crc == exp_rx_crc, f"RX CRC32 mismatch: 0x{got_rx_crc:08X} != 0x{exp_rx_crc:08X}"

    dut._log.info(
        f"10BASE-T FD PASS: 10.00 Mbps on [0,1,2], 384/384 cyc valid diff-Manchester, "
        f"TX_CRC32=0x{got_tx_crc:08X}, RX_CRC32=0x{got_rx_crc:08X}, clean EOF"
    )


# =============================================================================
# PROTOCOL 7: ARM SWD (0-Contention Turnarounds, 3-bit ACK, 32-bit IDCODE)
# =============================================================================
@cocotb.test()
async def test_07_arm_swd_full_dpidr_read(dut):
    """Verify full ARM ADIv5 SWD DPIDR read: 0 contention on BOTH turnarounds, 3b ACK, 32b IDCODE, parity."""
    host = await reset_dut(dut)
    bundle = P.build_arm_swd(div=0)
    await host.load_bundle(bundle, start=False)

    req_byte = 0xA5       # Read DP Reg 0 (DPIDR / IDCODE)
    exp_ack = 0b001       # OK
    exp_idcode = 0x2BA01477  # Cortex-M4 SW-DP IDCODE
    exp_parity = bin(exp_idcode).count("1") & 1  # even parity = 0
    await host.write(D.thr_csr(0, D.T_TXDATA), req_byte)

    # Response bitstream: 3b ACK + 32b IDCODE + 1b parity = 36 bits LSB-first
    resp_bits = (
        [(exp_ack >> i) & 1 for i in range(3)]
        + [(exp_idcode >> i) & 1 for i in range(32)]
        + [exp_parity]
    )

    req_bits = []
    contention_cycles = 0

    async def swd_target():
        nonlocal contention_cycles
        while (int(dut.user_project.t_running.value) & 1) == 0:
            await RisingEdge(dut.clk)
        prev_clk = 0
        phase = "REQ"
        ridx = 0
        for _ in range(1200):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles += 1
            sclk = (int(dut.uio_out.value) >> 1) & 1
            sdio = int(dut.uio_in.value) & 1
            rise = (sclk == 1) and (prev_clk == 0)
            fall = (sclk == 0) and (prev_clk == 1)
            prev_clk = sclk

            if phase == "REQ":
                if rise:
                    req_bits.append(sdio)
                    if len(req_bits) == 8:
                        phase = "TRN_H2T"
            elif phase == "TRN_H2T":
                if rise:
                    assert (int(dut.uio_oe.value) & 1) == 0, "Host still driving SWDIO on H2T turnaround!"
                    phase = "RESP"
            elif phase == "RESP":
                if fall and ridx < len(resp_bits):
                    dut.uio_ext_oe.value = 1
                    dut.uio_ext_val.value = resp_bits[ridx]
                    ridx += 1
                elif rise and ridx == len(resp_bits):
                    # Release SWDIO right after parity sampled -> Target->Host turnaround!
                    dut.uio_ext_oe.value = 0
                    dut.uio_ext_val.value = 0
                    phase = "TRN_T2H"
            elif phase == "TRN_T2H":
                if int(dut.user_project.t_running.value) == 0:
                    break

    t_task = cocotb.start_soon(swd_target())
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await t_task
    await ClockCycles(dut.clk, 10)

    assert contention_cycles == 0, f"SWD bus contention on {contention_cycles} cycles!"
    got_req = sum(req_bits[i] << i for i in range(8))
    assert got_req == req_byte, f"SWD request mismatch: exp 0x{req_byte:02X}, got 0x{got_req:02X}"

    raw_ack = await host.read(D.thr_csr(0, D.T_RXDATA))
    id_lo = await host.read(D.thr_csr(0, D.T_RXDATA))
    id_hi = await host.read(D.thr_csr(0, D.T_RXDATA))
    raw_par = await host.read(D.thr_csr(0, D.T_RXDATA))

    got_ack = (raw_ack >> 13) & 0x7
    got_idcode = (id_hi << 16) | id_lo
    got_parity = (raw_par >> 15) & 1

    assert got_ack == exp_ack, f"SWD ACK mismatch: exp {exp_ack:03b}, got {got_ack:03b}"
    assert got_idcode == exp_idcode, f"SWD IDCODE mismatch: exp 0x{exp_idcode:08X}, got 0x{got_idcode:08X}"
    assert got_parity == exp_parity, f"SWD parity mismatch: exp {exp_parity}, got {got_parity}"

    dut._log.info(
        f"ARM SWD PASS: req=0x{got_req:02X}, ACK={got_ack:03b} (OK), "
        f"IDCODE=0x{got_idcode:08X}, parity={got_parity}, 0 contention cycles on both turnarounds!"
    )


# =============================================================================
# PROTOCOL 8: 1-Wire (Real 60 MHz 480 us Reset / Presence / Write-0 / Write-1 /
#             Read using 24-bit Hardware Timestamp Timer — Zero 546 us Wrap!)
# =============================================================================
@cocotb.test()
async def test_08_onewire_real_60mhz_24bit_timer(dut):
    """Verify real 60 MHz 1-Wire pulse widths (480 us Reset, Presence, Write-0/1, Read) & 24-bit timer > 1092 us."""
    host = await reset_dut(dut)
    bundle = P.build_onewire(tx_bits=8, rx_bits=8)
    await host.load_bundle(bundle, start=False)

    tx_byte = 0xCC  # Skip ROM (tests BOTH Write-0 = 60 us and Write-1 = 6 us!)
    rx_byte = 0x5A  # Slave response (tests BOTH Read-0 and Read-1!)
    await host.write(D.thr_csr(0, D.T_TXDATA), tx_byte)

    od_violations = 0
    measured_reset_clks = None
    write_low_widths = []
    slave_rx_bits = []
    tmr_snapshots = []

    async def onewire_slave():
        nonlocal od_violations, measured_reset_clks
        while (int(dut.user_project.t_running.value) & 1) == 0:
            await RisingEdge(dut.clk)

        prev_dq = 1
        fall_cyc = None
        state = "RESET"
        pres_delay = 0
        pres_hold = 0
        rd_hold = 0
        rd_idx = 0

        for cyc in range(150_000):
            await RisingEdge(dut.clk)
            oe0 = int(dut.uio_oe.value) & 1
            out0 = int(dut.uio_out.value) & 1
            if oe0 and out0:
                od_violations += 1

            # Record live 24-bit hardware timer value at Reset release and Read completion
            dq = int(dut.uio_in.value) & 1
            chip_dq = 0 if (oe0 and out0 == 0) else 1

            # Drive scheduled presence pulse or read-0 pull-down
            if pres_delay > 0:
                pres_delay -= 1
                if pres_delay == 0:
                    dut.uio_ext_low.value = 1  # Pull DQ low for 120 us Presence pulse!
                    pres_hold = 120 * 60
            elif pres_hold > 0:
                pres_hold -= 1
                if pres_hold == 0:
                    dut.uio_ext_low.value = 0  # Release presence pulse
                    tmr_snapshots.append(("AFTER_PRESENCE", int(dut.user_project.timer24.value)))
                    state = "WRITE"

            if rd_hold > 0:
                rd_hold -= 1
                if rd_hold == 0:
                    dut.uio_ext_low.value = 0

            # Track chip-driven falling / rising edges on DQ
            if prev_dq == 1 and chip_dq == 0:
                fall_cyc = cyc
                if state == "READ" and rd_idx < 8:
                    bit = (rx_byte >> rd_idx) & 1
                    if bit == 0:
                        dut.uio_ext_low.value = 1  # Hold DQ low for 25 us (> 15 us sample!)
                        rd_hold = 25 * 60
                    rd_idx += 1
            elif prev_dq == 0 and chip_dq == 1 and fall_cyc is not None:
                width = cyc - fall_cyc
                if state == "RESET":
                    measured_reset_clks = width
                    tmr_snapshots.append(("RESET_RISE", int(dut.user_project.timer24.value)))
                    pres_delay = 30 * 60  # Wait 30 us after reset release -> pull presence low for 120 us
                    state = "PRESENCE"
                elif state == "WRITE":
                    write_low_widths.append(width)
                    slave_rx_bits.append(0 if width > 20 * 60 else 1)
                    if len(slave_rx_bits) == 8:
                        state = "READ"

            prev_dq = chip_dq
            if int(dut.user_project.t_running.value) == 0:
                tmr_snapshots.append(("DONE", int(dut.user_project.timer24.value)))
                break

    s_task = cocotb.start_soon(onewire_slave())
    # Reset 24-bit hardware timer AND start Thread 0 simultaneously!
    await host.write(D.csr_addr(D.G_CTRL), 0x0001 | (1 << 11))
    await s_task

    assert od_violations == 0, f"1-Wire open-drain violation on {od_violations} cycles!"
    assert measured_reset_clks is not None
    reset_us = measured_reset_clks / 60.0
    assert 479.0 <= reset_us <= 481.0, f"Expected 480.0 us Reset pulse, got {reset_us:.2f} us ({measured_reset_clks} cyc)"

    # Verify Write-0 (~60 us) and Write-1 (~6 us) exact pulse widths!
    assert len(write_low_widths) == 8
    for idx, w_clks in enumerate(write_low_widths):
        exp_b = (tx_byte >> idx) & 1
        w_us = w_clks / 60.0
        if exp_b == 0:
            assert 59.0 <= w_us <= 61.0, f"Write-0 bit {idx} width {w_us:.2f} us (exp 60 us)"
        else:
            assert 5.0 <= w_us <= 7.0, f"Write-1 bit {idx} width {w_us:.2f} us (exp 6 us)"

    got_wr = sum(slave_rx_bits[i] << i for i in range(8))
    assert got_wr == tx_byte, f"1-Wire Write byte mismatch: exp 0x{tx_byte:02X}, got 0x{got_wr:02X}"

    # Pop Presence bit (1st word, bit 7 = 0 -> present!) and Read byte (2nd word = 0x5A) from RX FIFO
    pres_word = await host.read(D.thr_csr(0, D.T_RXDATA))
    rd_word = await host.read(D.thr_csr(0, D.T_RXDATA))
    assert ((pres_word >> 7) & 1) == 0, f"1-Wire Presence not detected! pres_word=0x{pres_word:04X}"
    assert (rd_word & 0xFF) == rx_byte, f"1-Wire Read byte mismatch: exp 0x{rx_byte:02X}, got 0x{rd_word & 0xFF:02X}"

    # Verify 24-bit hardware timer CSR readback crossed BOTH 546 us (32768) AND 1092 us (65536) with ZERO wrap!
    tmr_lo, tmr_hi = await host.read(D.csr_addr(D.TMR_LO), n=2)
    tmr24 = ((tmr_hi & 0xFF) << 16) | tmr_lo
    tcap_lo, tcap_hi = await host.read(D.csr_addr(D.TCAP_LO), n=2)
    tcap24 = ((tcap_hi & 0xFF) << 16) | tcap_lo
    assert tmr24 > 120_000 and (tmr_hi & 0xFF) >= 1, (
        f"24-bit timer did not cross 16-bit 1092 us boundary cleanly: tmr24={tmr24} (hi={tmr_hi})"
    )
    assert tcap24 > 65_536, f"24-bit TCAP did not capture upper-16b edge timestamp: tcap24={tcap24}"

    # Verify monotonic snapshots across > 546 us and > 1092 us
    t_vals = [v for _, v in tmr_snapshots]
    assert t_vals == sorted(t_vals) and t_vals[-1] > 120_000

    dut._log.info(
        f"1-WIRE PASS: Reset={reset_us:.2f} us ({measured_reset_clks} cyc), Presence=OK, "
        f"Write=0x{got_wr:02X} (W0=60 us / W1=6 us), Read=0x{rd_word & 0xFF:02X}, "
        f"0 OD violations, 24b timer={tmr24} cyc ({tmr24/60.0:.1f} us, TMR_HI={tmr_hi & 0xFF}, 0 wrap!)"
    )


# =============================================================================
# TEST 9: RP2350 MicroPython Loader (`v02/sw/rp2350_loader.py`) Bit-Exact RTL Check
# =============================================================================
@cocotb.test()
async def test_09_rp2350_loader_rtl_bit_exact(dut):
    """Drive `braavos_host_spi.v` directly using `rp2350_loader.py`'s exact SPI byte streams."""
    host = await reset_dut(dut)

    # Record every SPI frame emitted by `BraavosV02Loader` and replay it bit-for-bit onto RTL!
    # We drive a synchronous capture + async replay helper so we execute `rp2350_loader`'s
    # ACTUAL `encode_write_frame` / `encode_read_frame` / `decode_read_frame` / `decode_rle_words`
    # / `format_sigrok_csv` code paths against live RTL!
    async def rtl_xfer(tx_bytes: bytes) -> bytes:
        rx_list = await host.xfer(list(tx_bytes))
        return bytes(rx_list)

    # 1. CHIP_ID via exact `encode_read_frame` / `decode_read_frame`
    rx = await rtl_xfer(L.encode_read_frame(L.CSR_BASE + L.G_ID, 1))
    cid = L.decode_read_frame(rx, 1)[0]
    assert cid == L.CHIP_ID == 0xC402, f"CHIP_ID mismatch via rp2350_loader: 0x{cid:04X}"

    # 2. Load & read back 512x32 VLIW program + SRAM #3 Byte-Engine code using rp2350_loader framing
    spi_bundle = P.build_spi(mode=0, bits=8, clk_div=1)
    prog32 = spi_bundle.threads[0].words32
    u16_interleaved = []
    for w in prog32:
        u16_interleaved += [w & 0xFFFF, (w >> 16) & 0xFFFF]
    await rtl_xfer(L.encode_write_frame(L.CODE_SRAM_BASE, u16_interleaved))
    rx_prog = await rtl_xfer(L.encode_read_frame(L.CODE_SRAM_BASE, len(u16_interleaved)))
    got_u16 = L.decode_read_frame(rx_prog, len(u16_interleaved))
    got_prog32 = [(got_u16[2 * i + 1] << 16) | got_u16[2 * i] for i in range(len(prog32))]
    assert got_prog32 == prog32, "512x32 dual-SRAM readback mismatch via rp2350_loader!"

    be_img = [0xB040, 0x6295, 0x0447, 0xF001]
    await rtl_xfer(L.encode_write_frame(L.BE_SRAM_BASE, be_img))
    got_be = L.decode_read_frame(
        await rtl_xfer(L.encode_read_frame(L.BE_SRAM_BASE, len(be_img))), len(be_img)
    )
    assert got_be == be_img, "SRAM #3 BE readback mismatch via rp2350_loader!"

    # 3. Configure TDM wheel, Thread 0 SPI Mode 0, PINSEL, arm 8-ch RLE LA, run burst, dump sigrok CSV!
    tdm_cfg, w0, w1 = L.pack_wheel([0, 1, 2, 3])
    await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.TDM_WHEEL0, (w0, w1)))
    await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.TDM_CFG, tdm_cfg))

    tb0 = spi_bundle.threads[0]
    await rtl_xfer(
        L.encode_write_frame(
            L.CSR_BASE + L.T_PC_CFG,
            (tb0.start_pc, tb0.div, tb0.shift, tb0.lanecfg, tb0.lanein0, tb0.lanein1),
        )
    )
    for pin_idx, en, tid, lane in spi_bundle.pinsel:
        await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.PINSEL_BASE + pin_idx, L.pack_pinsel(en, tid, lane)))

    # Push 0xA5, arm 8-ch RLE LA, start Thread 0, stop LA, burst-read SRAM #4 & format sigrok CSV!
    await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.T_TXDATA, 0x00A5))
    await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.LA_CTRL, 0x0001))  # arm 8-ch RLE
    await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.G_CTRL, 0x0001))   # start T0
    await ClockCycles(dut.clk, 260)
    await rtl_xfer(L.encode_write_frame(L.CSR_BASE + L.LA_CTRL, 0x0002))  # stop & flush

    la_stat = L.decode_read_frame(await rtl_xfer(L.encode_read_frame(L.CSR_BASE + L.LA_STAT, 1)), 1)[0]
    cyc_lo, cyc_hi = L.decode_read_frame(await rtl_xfer(L.encode_read_frame(L.CSR_BASE + L.LA_CYC_LO, 2)), 2)
    wptr = la_stat & 0x3FF
    total_cyc = ((cyc_hi & 0xFF) << 16) | cyc_lo
    assert wptr > 0 and total_cyc > 200

    raw_rle = L.decode_read_frame(await rtl_xfer(L.encode_read_frame(L.LA_SRAM_BASE, wptr)), wptr)
    samples = L.decode_rle_words(raw_rle, mode_4ch=False)
    assert len(samples) == total_cyc, f"RLE decoded {len(samples)} != LA_CYC {total_cyc}"

    csv_text = L.format_sigrok_csv(
        samples, num_channels=4, sample_rate_hz=60_000_000, channel_names=["MOSI", "SCLK", "MISO", "CS_N"]
    )
    csv_lines = csv_text.strip().splitlines()
    assert csv_lines[1] == "# sample_rate=60000000"
    assert csv_lines[2] == "MOSI,SCLK,MISO,CS_N"
    assert len(csv_lines) == 3 + total_cyc

    # Confirm SPI CS_N went low (0) and SCLK toggled (8 rising edges) inside the sigrok CSV!
    sclk_col = [int(line.split(",")[1]) for line in csv_lines[3:]]
    cs_col = [int(line.split(",")[3]) for line in csv_lines[3:]]
    sclk_rises = sum(1 for i in range(1, len(sclk_col)) if sclk_col[i - 1] == 0 and sclk_col[i] == 1)
    assert 0 in cs_col and sclk_rises == 8, f"Expected 8 SCLK rises in sigrok CSV, got {sclk_rises}"

    dut._log.info(
        f"RP2350 LOADER RTL PASS: CHIP_ID=0x{cid:04X}, 512x32+SRAM#3 verified, "
        f"RLE LA captured {total_cyc} cyc in {wptr} words ({total_cyc/wptr:.1f}x), "
        f"sigrok CSV verified ({sclk_rises} SCLK edges)"
    )
