#!/usr/bin/env python3
"""Independent Off-the-Shelf External Protocol Decoder Verification (Track V2).

Runs LIVE `iverilog` + `cocotb` simulations of frozen v0.3.3 RTL
(`tt_um_lucasew0_braavos_v02` + real IHP SRAM behavioral models), captures genuine
IEEE 1364 `.vcd` waveforms of the chip's external pins (`uio_out`, `uio_oe`,
`uio_in` with open-drain pull-up resolution), and independently verifies every
protocol using real off-the-shelf external tools:

  - `/usr/bin/sigrok-cli` (libsigrokdecode):
      1. UART 8N1 TX @ 1.500 Mbps (`-P uart`)
      2. SPI Mode 0 & Mode 3 Full-Duplex (`-P spi`)
      3. I2C Controller + Target + 1-Cycle TCAM ACK + Open-Drain (`-P i2c`)
      4. CAN 2.0A @ 1.000 Mbps + 5-Bit Stuffing + Live HW CRC-15 (`-P can`)
      5. USB 1.1 Low-Speed @ 1.500 Mbps NRZI + 6-Ones Stuffing + Live HW CRC-16
         + SE0 EOP + Dynamic OE Turnaround + ACK (`-P usb_signalling:...:usb_packet`)
  - `/usr/bin/tshark` (Wireshark dissector):
      6. IEEE 802.3 10BASE-T Ethernet @ 10.000 Mbps (Ext 2 Autonomous Burst DMA
         streaming a full 64-byte Ethernet+IPv4+UDP+FCS frame with 7x0x55 preamble
         + 0xD5 SFD + IEEE 802.3 TP_IDL), decoded from real Manchester TX pin
         transitions into PCAP (`LINKTYPE_ETHERNET = 1`) and validated by `tshark`
         including `eth.fcs.status == 1` (Good CRC-32 FCS), IPv4, and UDP checksums.

Mandatory Negative Controls (mutating real live-RTL captures to prove external
decoders genuinely detect faults rather than rubber-stamping):
  - UART 1-bit payload corruption -> decoded byte mismatch
  - UART 15% baud skew -> `sigrok-cli` Frame error warning + mismatch
  - 10BASE-T Ethernet 1-bit flip -> `tshark` flags Bad FCS (`eth.fcs.status == 0`)
  - SPI CPHA clock-phase mismatch -> decoded MOSI/MISO mismatch
  - I2C dropped ACK -> `sigrok-cli` decodes NACK
  - USB 1.1 LS 1-bit payload corruption -> `sigrok-cli` flags CRC16 error

Usage:
  python3 v02/verif/test_external_decoders.py
  pytest  v02/verif/test_external_decoders.py
"""

from __future__ import annotations

import atexit
import concurrent.futures
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import time
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_EX_DIR = _V02_DIR / "examples"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_EX_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import protocols as P  # noqa: E402
import rp2350_loader as L  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm  # noqa: E402

WORK_DIR = Path("/tmp/v034_extdec")
RESULTS_JSON = _THIS_DIR / "results" / "external_decoders_v034.json"
SYS_CLK_HZ = 60_000_000
SIGROK_CLI = shutil.which("sigrok-cli") or "/usr/bin/sigrok-cli"
TSHARK = shutil.which("tshark") or "/usr/bin/tshark"


# =============================================================================
# Top-Level VCD-Dumping Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_EXTDEC_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_extdec ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;   // Strong open-drain external pull-down (I2C/CAN)
  reg  [7:0] uio_ext_oe;    // Active push-pull external peer drive enable
  reg  [7:0] uio_ext_val;   // Active push-pull external peer drive value
  reg  [7:0] uio_ext_wpd;   // Weak board pull-down (active only when Hi-Z, e.g. USB LS D+ or SPI Mode 0 SCLK)

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  // Exact electrical resolution:
  //   - Chip actively driving (uio_oe=1): drives uio_out (subject to wired-AND strong OD uio_ext_low)
  //   - External peer actively driving (uio_oe=0, uio_ext_oe=1): drives uio_ext_val
  //   - Both Hi-Z (uio_oe=0, uio_ext_oe=0): weak pull-up (1) unless weak pull-down uio_ext_wpd=1
  //   - Open-drain strong pull-down (uio_ext_low=1): pulls bus low (0)
  wire [7:0] active_drv = (uio_oe & uio_out)
                        | (~uio_oe & uio_ext_oe & uio_ext_val)
                        | (~uio_oe & ~uio_ext_oe & ~uio_ext_wpd);

  assign uio_in         = active_drv & ~uio_ext_low;
  assign uio_contention = uio_oe & uio_ext_oe;

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  initial begin
    $dumpfile("extdec.vcd");
    $dumpvars(1, tb_extdec);
  end

endmodule
"""


# =============================================================================
# Ethernet + IPv4 + UDP + IEEE 802.3 FCS Frame Builder
# =============================================================================
def _ones_complement_checksum(data: bytes) -> int:
    if len(data) % 2 == 1:
        data += b"\x00"
    total = 0
    for i in range(0, len(data), 2):
        total += (data[i] << 8) | data[i + 1]
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return (~total) & 0xFFFF


def build_ieee8023_ipv4_udp_frame(
    dst_mac: bytes = bytes.fromhex("0242ac110002"),
    src_mac: bytes = bytes.fromhex("0242ac110001"),
    src_ip: bytes = bytes([192, 168, 10, 1]),
    dst_ip: bytes = bytes([192, 168, 10, 2]),
    src_port: int = 12345,
    dst_port: int = 54321,
    udp_payload: bytes = b"BRAAVOS-V034-OK!\x00\n",
) -> Tuple[bytes, bytes, int]:
    """Build a valid 64-byte IEEE 802.3 Ethernet+IPv4+UDP+FCS frame and its 72-byte wire image.

    Returns: (wire_bytes_with_preamble_sfd, eth_frame_64b_with_fcs, fcs_u32)
    """
    assert len(udp_payload) == 18, "18-byte UDP payload yields exact 64-byte IEEE 802.3 frame with FCS"
    udp_len = 8 + len(udp_payload)
    ip_total_len = 20 + udp_len

    # IPv4 header (20 bytes)
    ip_hdr_no_csum = struct.pack(
        "!BBHHHBBH4s4s",
        0x45,           # Version=4, IHL=5
        0x00,           # DSCP/ECN
        ip_total_len,   # Total length = 46
        0x1234,         # Identification
        0x4000,         # Don't Fragment
        64,             # TTL
        17,             # Protocol = UDP
        0,              # Checksum placeholder
        src_ip,
        dst_ip,
    )
    ip_csum = _ones_complement_checksum(ip_hdr_no_csum)
    ip_hdr = ip_hdr_no_csum[:10] + struct.pack("!H", ip_csum) + ip_hdr_no_csum[12:]

    # UDP header (8 bytes) + checksum over pseudo-header
    udp_hdr_no_csum = struct.pack("!HHHH", src_port, dst_port, udp_len, 0)
    pseudo_hdr = struct.pack("!4s4sBBH", src_ip, dst_ip, 0, 17, udp_len)
    udp_csum = _ones_complement_checksum(pseudo_hdr + udp_hdr_no_csum + udp_payload)
    if udp_csum == 0:
        udp_csum = 0xFFFF
    udp_hdr = struct.pack("!HHHH", src_port, dst_port, udp_len, udp_csum)

    # Ethernet L2 (14 bytes) + IPv4 (20) + UDP (8) + payload (18) = 60 bytes
    eth_body = dst_mac + src_mac + struct.pack("!H", 0x0800) + ip_hdr + udp_hdr + udp_payload
    assert len(eth_body) == 60

    # IEEE 802.3 CRC-32 FCS (4 bytes, little-endian on wire)
    fcs = zlib.crc32(eth_body) & 0xFFFFFFFF
    eth_frame = eth_body + fcs.to_bytes(4, "little")
    assert len(eth_frame) == 64

    preamble_sfd = bytes([0x55] * 7 + [0xD5])
    wire_bytes = preamble_sfd + eth_frame
    assert len(wire_bytes) == 72
    return wire_bytes, eth_frame, fcs


# Canonical test vectors shared between live cocotb RTL scenarios and external checkers
UART_BAUD = 1_500_000
UART_TX_BYTES = [0xDE, 0xAD, 0xBE, 0xEF]
UART_RX_BYTES = [0xCA, 0xFE, 0x12, 0x34]

SPI_MODE0_MOSI = [0xA5, 0x3C, 0x96]
SPI_MODE0_MISO = [0x5A, 0xC3, 0x69]
SPI_MODE3_MOSI = [0x12, 0x8F, 0xD4]
SPI_MODE3_MISO = [0xE1, 0x47, 0x3B]

I2C_TARGET_ADDR = 0x50
I2C_DATA_BYTES = [0xA5, 0x3C]

CAN_ID = 0x03E
CAN_DATA_BYTE = 0x00

USB_DATA_BYTES = bytes([0xFF, 0x7E])
USB_SYNC = 0x80
USB_PID_DATA0 = 0xC3
USB_PID_ACK = 0xD2

ETH_UDP_PAYLOAD = b"BRAAVOS-V034-OK!\x00\n"


# =============================================================================
# Live Cocotb RTL Scenarios (executed inside iverilog/vvp when EXTDEC_COCOTB=1)
# =============================================================================
if os.environ.get("EXTDEC_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class V02Host:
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
            await self.xfer(L.encode_write_frame(addr, words))

        async def read(self, addr: int, n: int = 1):
            rx = await self.xfer(L.encode_read_frame(addr, n))
            words = L.decode_read_frame(rx, n)
            return words[0] if n == 1 else words

        async def load_program(self, tid: int, asm: V02Asm, origin: int = 0):
            await self.write(D.code_addr_lo(tid, origin), asm.to_u16_words())

        async def set_wheel(self, slots):
            tdm_cfg, w0, w1 = D.pack_wheel(slots)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        async def load_bundle(self, bundle: P.ProtocolBundle, start: bool = False):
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
                await self.write(D.csr_addr(D.G_CTRL), 1 << 10)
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

    async def init_dut(dut, wpd: int = 0) -> V02Host:
        cocotb.start_soon(Clock(dut.clk, 16.668, unit="ns").start())
        dut.ena.value = 1
        dut.ui_in.value = 1 << CSN
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.uio_ext_wpd.value = wpd
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 8)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 4)
        return V02Host(dut)

    @cocotb.test()
    async def sim_uart_tx(dut):
        """Live RTL UART 8N1 Full-Duplex @ 1.500 Mbps (40 clks/bit @ 60 MHz)."""
        host = await init_dut(dut)
        bundle = P.build_uart(baud=UART_BAUD)
        cpb = bundle.metadata["clocks_per_bit"]

        # Hold RX pin (uio[1]) idle HIGH
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1
        await host.load_bundle(bundle, start=False)

        for b in UART_TX_BYTES:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        async def rx_feeder():
            while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
                await RisingEdge(dut.clk)
            await ClockCycles(dut.clk, 2 * cpb)
            for b in UART_RX_BYTES:
                bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
                for bit in bits:
                    dut.uio_ext_val.value = bit << 1
                    await ClockCycles(dut.clk, cpb)
            dut.uio_ext_val.value = 1 << 1

        rx_task = cocotb.start_soon(rx_feeder())
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)
        await rx_task
        await ClockCycles(dut.clk, 14 * cpb)

        got_rx = [await host.read(D.thr_csr(1, D.T_RXDATA)) for _ in range(len(UART_RX_BYTES))]
        assert got_rx == UART_RX_BYTES, f"UART RTL RX mismatch: exp {UART_RX_BYTES}, got {got_rx}"

    async def _run_spi_mode(dut, mode: int, mosi_bytes: List[int], miso_bytes: List[int]):
        cpol = (mode >> 1) & 1
        cpha = mode & 1
        # Weak board pull-down on SCLK if CPOL=0, pull-up (default) if CPOL=1
        host = await init_dut(dut, wpd=(1 << 1) if cpol == 0 else 0)
        bundle = P.build_spi(mode=mode, bits=8, clk_div=1)
        await host.load_bundle(bundle, start=False)
        await ClockCycles(dut.clk, 16)

        for b in mosi_bytes:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        async def spi_slave():
            dut.uio_ext_oe.value = 0
            dut.uio_ext_val.value = 0
            prev_cs = 1
            prev_sclk = cpol
            bit_idx = 0
            byte_idx = 0
            active = False
            for _ in range(1500):
                await RisingEdge(dut.clk)
                uout = int(dut.uio_out.value)
                cs = (uout >> 3) & 1
                sclk = (uout >> 1) & 1
                if prev_cs == 1 and cs == 0:
                    active = True
                    bit_idx = 0
                    byte_idx = 0
                    if cpha == 0:
                        miso_b = (miso_bytes[0] >> 7) & 1
                        dut.uio_ext_oe.value = 1 << 2
                        dut.uio_ext_val.value = miso_b << 2
                elif prev_cs == 0 and cs == 1:
                    active = False
                    dut.uio_ext_oe.value = 0
                    break
                elif active:
                    leading = (sclk != prev_sclk) and (sclk != cpol)
                    trailing = (sclk != prev_sclk) and (sclk == cpol)
                    sample_edge = leading if cpha == 0 else trailing
                    shift_edge = trailing if cpha == 0 else leading
                    if shift_edge and byte_idx < len(miso_bytes):
                        miso_b = (miso_bytes[byte_idx] >> (7 - bit_idx)) & 1
                        dut.uio_ext_oe.value = 1 << 2
                        dut.uio_ext_val.value = miso_b << 2
                    if sample_edge:
                        bit_idx += 1
                        if bit_idx == 8:
                            bit_idx = 0
                            byte_idx += 1
                prev_cs = cs
                prev_sclk = sclk

        stask = cocotb.start_soon(spi_slave())
        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        await stask
        await ClockCycles(dut.clk, 24)
        got_miso = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(miso_bytes))]
        assert got_miso == miso_bytes, f"SPI Mode {mode} MISO mismatch: exp {miso_bytes}, got {got_miso}"

    @cocotb.test()
    async def sim_spi_mode0(dut):
        await _run_spi_mode(dut, 0, SPI_MODE0_MOSI, SPI_MODE0_MISO)

    @cocotb.test()
    async def sim_spi_mode3(dut):
        await _run_spi_mode(dut, 3, SPI_MODE3_MOSI, SPI_MODE3_MISO)

    @cocotb.test()
    async def sim_i2c_full(dut):
        """Live RTL I2C Controller + Target + 1-Cycle TCAM ACK + Open-Drain Pull-Ups."""
        host = await init_dut(dut)
        bundle = P.build_i2c_full(div=9, target_addr=I2C_TARGET_ADDR)
        await host.load_bundle(bundle, start=False)

        tx_bytes = [(I2C_TARGET_ADDR << 1) | 0] + I2C_DATA_BYTES
        for b in tx_bytes:
            await host.write(D.thr_csr(0, D.T_TXDATA), b)

        await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))
        # Wait until Controller (T0) completes STOP and halts
        for _ in range(8000):
            await RisingEdge(dut.clk)
            if (int(dut.user_project.t_running.value) & 0x1) == 0:
                await ClockCycles(dut.clk, 80)
                break

        ctrl_acks = [await host.read(D.thr_csr(0, D.T_RXDATA)) for _ in range(len(tx_bytes))]
        assert ctrl_acks == [0] * len(tx_bytes), f"I2C Controller expected all ACKs, got {ctrl_acks}"

    @cocotb.test()
    async def sim_can20a(dut):
        """Live RTL CAN 2.0A @ 1.000 Mbps + 5-Bit Stuffing + Live HW CRC-15 + Peer ACK."""
        host = await init_dut(dut)
        bundle = P.build_can20a()
        await host.load_bundle(bundle, start=False)

        words_9b, exp_bits27, exp_crc15 = P.pack_can20a_frame_words(CAN_ID, CAN_DATA_BYTE)
        for w in words_9b:
            await host.write(D.thr_csr(0, D.T_TXDATA), w)

        # External CAN transceiver drives CAN_RX (uio[1]) = CAN_TX (uio_in[0]) & peer_tx
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1

        all_unstuffed = exp_bits27 + [(exp_crc15 >> i) & 1 for i in range(14, -1, -1)]
        exp_stuffed = []
        run_pol, run_cnt = None, 0
        for b in all_unstuffed:
            exp_stuffed.append(b)
            if b == run_pol:
                run_cnt += 1
            else:
                run_pol, run_cnt = b, 1
            if run_cnt == 5:
                stuff = 1 - b
                exp_stuffed.append(stuff)
                run_pol, run_cnt = stuff, 1
        ack_slot_idx = len(exp_stuffed) + 1

        async def can_peer():
            while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
                await RisingEdge(dut.clk)
            started = False
            bit_cyc = 0
            bit_idx = 0
            for _ in range(5500):
                await RisingEdge(dut.clk)
                oe0 = int(dut.uio_oe.value) & 1
                out0 = int(dut.uio_out.value) & 1
                tx_wire = 0 if (oe0 and out0 == 0) else 1
                if not started and tx_wire == 0:
                    started = True
                    bit_cyc = 0
                    bit_idx = 0
                peer_tx = 1
                if started:
                    if bit_idx == ack_slot_idx:
                        peer_tx = 0
                    bit_cyc += 1
                    if bit_cyc == 60:
                        bit_cyc = 0
                        bit_idx += 1
                dut.uio_ext_val.value = (tx_wire & peer_tx) << 1
                if started and int(dut.user_project.t_running.value) == 0:
                    await ClockCycles(dut.clk, 540)
                    break

        ptask = cocotb.start_soon(can_peer())
        await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))
        await ptask
        got_crc0 = await host.read(D.csr_addr(D.CRC0_BASE + 5))
        assert got_crc0 == exp_crc15, f"CAN HW CRC0 mismatch: exp 0x{exp_crc15:04X}, got 0x{got_crc0:04X}"

    @cocotb.test()
    async def sim_usb11_ls(dut):
        """Live RTL USB 1.1 Low-Speed @ 1.500 Mbps DATA0 TX + Dynamic OE Turnaround + Device ACK."""
        # USB Low-Speed idle bus: 1.5k pull-up on D- (uio[0]=1), 15k pull-down on D+ (uio[1]=0)
        host = await init_dut(dut, wpd=(1 << 1))
        bundle = P.build_usb11_ls()
        await host.load_bundle(bundle, start=False)

        word0 = (USB_PID_DATA0 << 8) | USB_SYNC
        word1 = (USB_DATA_BYTES[1] << 8) | USB_DATA_BYTES[0]
        await host.write(D.thr_csr(1, D.T_TXDATA), word0)
        await host.write(D.thr_csr(1, D.T_TXDATA), word1)

        ack_raw_bits = [((USB_SYNC >> i) & 1) for i in range(8)] + [((USB_PID_ACK >> i) & 1) for i in range(8)]
        ack_nrzi_dm = []
        cur_dm = 1  # J state: D-=1, D+=0
        for b in ack_raw_bits:
            if b == 0:
                cur_dm = 1 - cur_dm
            ack_nrzi_dm.append(cur_dm)

        async def usb_peer():
            while (int(dut.user_project.t_running.value) & 0x3) != 0x3:
                await RisingEdge(dut.clk)
            seen_se0 = False
            for _ in range(3500):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value) & 0x3
                out = int(dut.uio_out.value) & 0x3
                if oe == 0x3 and out == 0x0:
                    seen_se0 = True
                elif seen_se0 and oe == 0x0:
                    break
            # 1-bit idle J, then ACK (SYNC + PID), then 2-bit SE0 + 1-bit J EOP
            dut.uio_ext_oe.value = 0x3
            dut.uio_ext_val.value = 0x1  # J: D-=1, D+=0
            await ClockCycles(dut.clk, 40)
            for dm_bit in ack_nrzi_dm:
                dut.uio_ext_val.value = (dm_bit << 0) | ((1 - dm_bit) << 1)
                await ClockCycles(dut.clk, 40)
            dut.uio_ext_val.value = 0x0  # 2-bit SE0 EOP
            await ClockCycles(dut.clk, 80)
            dut.uio_ext_val.value = 0x1  # 1-bit J
            await ClockCycles(dut.clk, 40)
            dut.uio_ext_oe.value = 0x0
            await ClockCycles(dut.clk, 80)

        ptask = cocotb.start_soon(usb_peer())
        await host.write(D.csr_addr(D.G_CTRL), 0x0003 | (1 << 8))
        await ptask

    @cocotb.test()
    async def sim_eth10baset_udp(dut):
        """Live RTL 10.000 Mbps IEEE 802.3 10BASE-T Ethernet (full 64B IPv4+UDP+FCS via Ext 2 DMA)."""
        host = await init_dut(dut)
        await host.set_wheel([0, 1, 2])  # Exact 3 clks/half-bit = 6 clks/bit = 10.000 Mbps!

        wire_bytes, _, _ = build_ieee8023_ipv4_udp_frame(udp_payload=ETH_UDP_PAYLOAD)
        words = [wire_bytes[2 * i] | (wire_bytes[2 * i + 1] << 8) for i in range(len(wire_bytes) // 2)]
        assert len(words) == 36

        # Load full 72-byte Ethernet wire image into SRAM #3 @ 0x000..0x023
        await host.write(D.BE_SRAM_BASE + 0x000, words)

        # Configure Thread 0: 16-bit LSB-first autopull=1, differential Manchester TX + IEEE 802.3 TP_IDL
        t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
        await host.write(D.thr_csr(0, D.T_LANECFG), 0)

        tx_prog = V02Asm()
        tx_prog.insn(tx="PULL")
        tx_prog.label("bit_loop")
        tx_prog.insn(tx="DIFF_PEEK", oe="DIFF_DRV")
        tx_prog.jflag("TSR_HAS", "bit_loop", tx="DIFF_SHIFT")
        tx_prog.insn(tx="DIFF_J", dly=5)          # IEEE 802.3 TP_IDL (18 clks = 300 ns positive diff!)
        tx_prog.halt(tx="IDLE_DIFF")              # Clean EOF Hi-Z after TP_IDL
        await host.load_program(0, tx_prog)

        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

        # Configure Ext 2 Autonomous Burst DMA CH0: SRAM #3 [0x000..0x023] -> Thread 0 TX FIFO
        await host.write(D.csr_addr(D.EXT2_DMA_BASE), 0x000)
        await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(words))
        await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (0 << 3))
        await ClockCycles(dut.clk, 12)  # Pre-fill 4-word TX FIFO before launching Thread 0

        await host.write(D.csr_addr(D.G_CTRL), 0x0001)
        while (int(dut.user_project.t_running.value) & 0x1) == 0:
            await RisingEdge(dut.clk)
        # Wait for all 36 words * 96 clks + TP_IDL + margin
        for _ in range(4500):
            await RisingEdge(dut.clk)
            if (int(dut.user_project.t_running.value) & 0x1) == 0:
                await ClockCycles(dut.clk, 40)
                break

        d0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
        assert (d0_stat & (1 << 14)) != 0 and (d0_stat & 0x3FF) == len(words), (
            f"DMA CH0 did not complete 36-word 10BASE-T burst: 0x{d0_stat:04X}"
        )


# =============================================================================
# Self-Contained IEEE 1364 VCD Parser (samples exact chip pins on rising clk)
# =============================================================================
def parse_vcd_clock_sampled(vcd_path: Path) -> Dict[str, List[int]]:
    """Parse an IEEE 1364 VCD generated by `tb_extdec` and sample signals on every
    post-reset rising edge of `tb_extdec.clk`.

    Returns dict mapping signal names (`rst_n`, `uio_in`, `uio_out`, `uio_oe`,
    `uio_contention`, `uo_out`) to lists of integer values per 60 MHz clock cycle.
    """
    wanted = {"clk", "rst_n", "uio_in", "uio_out", "uio_oe", "uio_contention", "uo_out"}
    id_to_name: Dict[str, str] = {}
    name_to_width: Dict[str, int] = {}
    scope_stack: List[str] = []

    values: Dict[str, int] = {k: 0 for k in wanted}
    valid_flags: Dict[str, bool] = {k: False for k in wanted}
    samples: Dict[str, List[int]] = {k: [] for k in wanted if k != "clk"}

    in_defs = True
    prev_clk = 0

    with vcd_path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw_line in fh:
            line = raw_line.strip()
            if not line:
                continue
            if in_defs:
                if line.startswith("$scope"):
                    parts = line.split()
                    if len(parts) >= 3:
                        scope_stack.append(parts[2])
                elif line.startswith("$upscope"):
                    if scope_stack:
                        scope_stack.pop()
                elif line.startswith("$var"):
                    parts = line.split()
                    if len(parts) >= 5 and scope_stack == ["tb_extdec"]:
                        width = int(parts[2])
                        sym = parts[3]
                        ref = parts[4].split("[")[0]
                        if ref in wanted:
                            id_to_name[sym] = ref
                            name_to_width[ref] = width
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            c0 = line[0]
            if c0 == "#":
                # Commit previous timestamp state on clk rising edge
                cur_clk = values["clk"]
                if prev_clk == 0 and cur_clk == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
                    for k in samples:
                        samples[k].append(values[k])
                prev_clk = cur_clk
            elif c0 in ("0", "1", "x", "X", "z", "Z"):
                sym = line[1:]
                name = id_to_name.get(sym)
                if name is not None:
                    if c0 in ("0", "1"):
                        values[name] = 1 if c0 == "1" else 0
                        valid_flags[name] = True
                    else:
                        values[name] = 0
                        valid_flags[name] = False
            elif c0 in ("b", "B"):
                sp = line.find(" ")
                if sp != -1:
                    bits = line[1:sp]
                    sym = line[sp + 1 :]
                    name = id_to_name.get(sym)
                    if name is not None:
                        clean = bits.replace("x", "0").replace("X", "0").replace("z", "0").replace("Z", "0")
                        values[name] = int(clean, 2) if clean else 0
                        valid_flags[name] = ("x" not in bits.lower() and "z" not in bits.lower())

    # Flush final timestamp
    if prev_clk == 0 and values["clk"] == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
        for k in samples:
            samples[k].append(values[k])

    return samples


def write_sigrok_csv(csv_path: Path, channel_names: Sequence[str], rows: Sequence[Sequence[int]]) -> None:
    """Write a clean header-bearing logic CSV compatible with `sigrok-cli -I csv:header=true:samplerate=...`."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [",".join(channel_names)]
    for row in rows:
        lines.append(",".join("1" if v else "0" for v in row))
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def trim_rows(rows: List[Tuple[int, ...]], pad: int = 64) -> List[Tuple[int, ...]]:
    """Trim leading/trailing idle prefix/suffix while keeping generous `pad` cycles of idle."""
    if len(rows) <= 2 * pad:
        return rows
    first_chg = None
    last_chg = None
    for i in range(1, len(rows)):
        if rows[i] != rows[i - 1]:
            if first_chg is None:
                first_chg = i
            last_chg = i
    if first_chg is None:
        return rows
    lo = max(0, first_chg - pad)
    hi = min(len(rows), (last_chg or first_chg) + pad)
    return rows[lo:hi]


def run_sigrok(
    csv_path: Path,
    protocol_spec: str,
    annotations: Optional[str] = None,
    samplerate: int = SYS_CLK_HZ,
) -> List[str]:
    """Run real `/usr/bin/sigrok-cli` on `csv_path` and return non-empty decoded output lines."""
    cmd = [
        SIGROK_CLI,
        "-i", str(csv_path),
        "-I", f"csv:header=true:samplerate={samplerate}",
        "-P", protocol_spec,
    ]
    if annotations:
        cmd += ["-A", annotations]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if p.returncode != 0:
        raise RuntimeError(
            f"sigrok-cli failed (rc={p.returncode}): {' '.join(cmd)}\n"
            f"stdout: {p.stdout[-800:]}\nstderr: {p.stderr[-800:]}"
        )
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


def write_pcap_ethernet(pcap_path: Path, frame_bytes: bytes) -> None:
    """Write a single-packet standard PCAP (magic 0xa1b2c3d4, LINKTYPE_ETHERNET = 1)."""
    pcap_path.parent.mkdir(parents=True, exist_ok=True)
    global_hdr = struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)
    pkt_hdr = struct.pack("<IIII", 1735344000, 123456, len(frame_bytes), len(frame_bytes))
    pcap_path.write_bytes(global_hdr + pkt_hdr + frame_bytes)


def decode_manchester_10baset_from_vcd(samples: Dict[str, List[int]]) -> Dict[str, Any]:
    """Decode physical-layer IEEE 802.3 10BASE-T differential Manchester transitions directly
    from live RTL VCD pin samples (`uio_out[0]=TD+`, `uio_out[1]=TD-`, `uio_oe[0:1]`).
    """
    uout = samples["uio_out"]
    uoe = samples["uio_oe"]

    oe_unpaired = 0
    active_idxs: List[int] = []
    for i, (o, e) in enumerate(zip(uout, uoe)):
        op = e & 1
        on = (e >> 1) & 1
        if op != on:
            oe_unpaired += 1
        if op or on:
            active_idxs.append(i)

    assert oe_unpaired == 0, f"10BASE-T OE pairing violated on {oe_unpaired} cycles"
    assert active_idxs, "No active 10BASE-T TX cycles found in live VCD"

    lo, hi = active_idxs[0], active_idxs[-1] + 1
    active = [((uout[i] >> 0) & 1, (uout[i] >> 1) & 1, (uoe[i] >> 0) & 1, (uoe[i] >> 1) & 1) for i in range(lo, hi)]

    # Verify differential complementarity (TD+ == ~TD-) on EVERY active cycle
    diff_violations = sum(1 for p, n, op, on in active if not (op == 1 and on == 1 and n == (1 - p)))
    assert diff_violations == 0, f"10BASE-T differential complementarity violated on {diff_violations} cycles"

    # Decode 6-clock Manchester cells (3 clks half-bit 1 + 3 clks half-bit 2) until TP_IDL (constant TD+=1)
    bits: List[int] = []
    idx = 0
    tp_idl_cycles = 0
    while idx + 6 <= len(active):
        h1 = [active[idx + k][0] for k in range(3)]
        h2 = [active[idx + 3 + k][0] for k in range(3)]
        if h1[0] == h1[1] == h1[2] == 1 and h2[0] == h2[1] == h2[2] == 1:
            # IEEE 802.3 TP_IDL (positive differential held high without mid-bit transition)
            while idx < len(active) and active[idx][0] == 1 and active[idx][1] == 0:
                tp_idl_cycles += 1
                idx += 1
            break
        assert h1[0] == h1[1] == h1[2] and h2[0] == h2[1] == h2[2] and h1[0] == (1 - h2[0]), (
            f"Manchester violation at bit {len(bits)} (cyc offset {idx}): h1={h1}, h2={h2}"
        )
        # IEEE 802.3 Manchester: 0->1 mid-bit transition = logic 1; 1->0 mid-bit transition = logic 0
        bits.append(h2[0])
        idx += 6

    assert idx == len(active), f"Unexpected trailing active cycles after TP_IDL: {len(active) - idx}"
    assert tp_idl_cycles >= 15, f"IEEE 802.3 TP_IDL too short: {tp_idl_cycles} clks (<250 ns)"
    assert len(bits) % 8 == 0, f"Decoded bit count {len(bits)} not byte-aligned"

    # Verify clean EOF Hi-Z after TP_IDL
    tail_hi = min(len(uout), hi + 20)
    clean_eof_hiz = all(((uoe[i] & 0x3) == 0 and (uout[i] & 0x3) == 0) for i in range(hi, tail_hi))
    assert clean_eof_hiz, "10BASE-T TX did not release to clean Hi-Z after TP_IDL"

    raw_bytes = bytes(sum(bits[8 * k + b] << b for b in range(8)) for k in range(len(bits) // 8))
    assert len(raw_bytes) >= 8 and raw_bytes[:7] == b"\x55" * 7 and raw_bytes[7] == 0xD5, (
        f"Invalid IEEE 802.3 preamble/SFD: {raw_bytes[:8].hex()}"
    )
    eth_frame = raw_bytes[8:]
    return {
        "active_cycles": len(active),
        "tp_idl_cycles": tp_idl_cycles,
        "clean_eof_hiz": clean_eof_hiz,
        "preamble_sfd_hex": raw_bytes[:8].hex(),
        "eth_frame": eth_frame,
    }


def run_tshark_ethernet(pcap_path: Path) -> Dict[str, Any]:
    """Run real `/usr/bin/tshark` with forced FCS checking (`eth.fcs:Always`, `eth.check_fcs:TRUE`)."""
    base_cmd = [
        TSHARK,
        "-r", str(pcap_path),
        "-o", "eth.fcs:Always",
        "-o", "eth.check_fcs:TRUE",
        "-o", "ip.check_checksum:TRUE",
        "-o", "udp.check_checksum:TRUE",
    ]
    fields = [
        "eth.src",
        "eth.dst",
        "eth.type",
        "eth.fcs",
        "eth.fcs.status",
        "ip.src",
        "ip.dst",
        "ip.proto",
        "ip.checksum.status",
        "udp.srcport",
        "udp.dstport",
        "udp.checksum.status",
        "data.data",
    ]
    cmd_f = base_cmd + ["-T", "fields", "-E", "separator=|"]
    for f in fields:
        cmd_f += ["-e", f]
    pf = subprocess.run(cmd_f, capture_output=True, text=True, timeout=30)
    if pf.returncode != 0:
        raise RuntimeError(f"tshark fields failed: {pf.stderr}")
    line = next((ln for ln in pf.stdout.splitlines() if ln.strip()), "")
    parts = line.split("|")
    parsed = {k: (parts[i] if i < len(parts) else "") for i, k in enumerate(fields)}

    pv = subprocess.run(base_cmd + ["-V"], capture_output=True, text=True, timeout=30)
    if pv.returncode != 0:
        raise RuntimeError(f"tshark -V failed: {pv.stderr}")
    parsed["verbose_text"] = pv.stdout
    return parsed


# =============================================================================
# Live RTL Compilation + Parallel VCD Capture Orchestrator
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_RESULTS: Dict[str, Any] = {}
_START_TIME = time.monotonic()


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _ensure_live_rtl_vcds() -> Dict[str, Path]:
    """Compile frozen v0.3.3 RTL ONCE in `iverilog` and run all 7 live scenarios in parallel."""
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "vcds" in _SIM_CACHE:
        return _SIM_CACHE["vcds"]

    try:
        return _run_all_live_rtl_vcds()
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def _run_all_live_rtl_vcds() -> Dict[str, Path]:

    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_extdec.v"
    tb_v.write_text(TB_EXTDEC_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_extdec.vvp"

    sources = [
        _SRAM_DIR / "RM_IHPSG13_1P_512x16_c2_bm_bist.v",
        _SRAM_DIR / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
        _V01_SRC / "braavos_host_spi.v",
        _V01_SRC / "braavos_fifo.v",
        _V01_SRC / "braavos_crc.v",
        _V01_SRC / "braavos_byte_engine.v",
        _RTL_DIR / "braavos_v02_barrel_core.v",
        _RTL_DIR / "braavos_v02_pin_fe.v",
        _RTL_DIR / "braavos_v02_la_fuzzer.v",
        _RTL_DIR / "braavos_v02_dpll.v",
        _RTL_DIR / "ext1_pin_glitch_filter.v",
        _RTL_DIR / "ext2_thread_xbar_dma.v",
        _RTL_DIR / "ext3_tcam_auto_fuzzer.v",
        _RTL_DIR / "braavos_pair.v",
        _RTL_DIR / "braavos_v02_top.v",
        tb_v,
    ]
    subprocess.run(
        [
            "iverilog", "-g2005", "-DFUNCTIONAL", "-DSIM",
            f"-I{_RTL_DIR}", "-s", "tb_extdec",
            "-o", str(vvp_path),
            *[str(s) for s in sources],
        ],
        check=True,
        capture_output=True,
        text=True,
    )

    vpi_entry = _cocotb_cfg("--lib-entry", "vpi", "icarus")
    libpython = _cocotb_cfg("--libpython")
    pygpi_ep = _cocotb_cfg("--pygpi-entry-point")
    pybin = _cocotb_cfg("--python-bin")

    scenarios = [
        "sim_uart_tx",
        "sim_spi_mode0",
        "sim_spi_mode3",
        "sim_i2c_full",
        "sim_can20a",
        "sim_usb11_ls",
        "sim_eth10baset_udp",
    ]

    def _run_one(name: str) -> Tuple[str, Path]:
        scen_dir = WORK_DIR / name
        scen_dir.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["EXTDEC_COCOTB"] = "1"
        env["COCOTB_TEST_MODULES"] = "test_external_decoders"
        env["COCOTB_TOPLEVEL"] = "tb_extdec"
        env["COCOTB_TEST_FILTER"] = f"{name}$"
        env["COCOTB_RESULTS_FILE"] = str(scen_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_EX_DIR}:{env.get('PYTHONPATH', '')}"
        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=scen_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        vcd = scen_dir / "extdec.vcd"
        if p.returncode != 0 or not vcd.exists():
            raise RuntimeError(f"Scenario {name} failed (rc={p.returncode}):\n{p.stdout[-800:]}\n{p.stderr[-800:]}")
        # Check cocotb results.xml for zero failures
        xml_txt = (scen_dir / "results.xml").read_text(encoding="utf-8")
        if "<failure" in xml_txt or "<error" in xml_txt:
            raise RuntimeError(f"Cocotb scenario {name} reported failure:\n{xml_txt[-800:]}")
        return name, vcd

    vcds: Dict[str, Path] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(scenarios)) as pool:
        futs = [pool.submit(_run_one, s) for s in scenarios]
        for fut in concurrent.futures.as_completed(futs):
            name, vcd = fut.result()
            vcds[name] = vcd

    _SIM_CACHE["vcds"] = vcds
    return vcds


def _get_samples(scen_name: str) -> Dict[str, List[int]]:
    key = f"samples:{scen_name}"
    if key not in _SIM_CACHE:
        vcds = _ensure_live_rtl_vcds()
        _SIM_CACHE[key] = parse_vcd_clock_sampled(vcds[scen_name])
    return _SIM_CACHE[key]


def _get_tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def _write_summary_json() -> None:
    if not _REPORT_RESULTS:
        return
    pos_keys = [k for k in _REPORT_RESULTS if not k.startswith("neg_")]
    neg_keys = [k for k in _REPORT_RESULTS if k.startswith("neg_")]
    pos_pass = sum(1 for k in pos_keys if _REPORT_RESULTS[k].get("pass"))
    neg_pass = sum(1 for k in neg_keys if _REPORT_RESULTS[k].get("pass"))
    total = len(_REPORT_RESULTS)
    passed = pos_pass + neg_pass

    payload = {
        "suite": "Independent Off-the-Shelf External Protocol Decoder Verification (Track V2)",
        "rtl_target": "frozen v0.3.3 RTL (tt_um_lucasew0_braavos_v02, live iverilog VCD)",
        "tools": {
            "sigrok_cli": _get_tool_version([SIGROK_CLI, "--version"]),
            "tshark": _get_tool_version([TSHARK, "--version"]),
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "positive_passed": pos_pass,
            "positive_total": len(pos_keys),
            "negative_controls_passed": neg_pass,
            "negative_controls_total": len(neg_keys),
            "total_passed": passed,
            "total_tests": total,
            "all_pass": passed == total and total > 0,
            "elapsed_s": round(time.monotonic() - _START_TIME, 2),
        },
        "results": _REPORT_RESULTS,
    }
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


if os.environ.get("BRAAVOS_WRITE_RESULTS") == "1":
    atexit.register(_write_summary_json)


# =============================================================================
# POSITIVE LIVE-RTL EXTERNAL DECODER TESTS
# =============================================================================
def test_uart_sigrok():
    """Live RTL UART 8N1 TX @ 1.500 Mbps decoded by `/usr/bin/sigrok-cli -P uart`."""
    samples = _get_samples("sim_uart_tx")
    # Chip UART TX is uio[0] (uio_in[0] reflects driven pin with idle high)
    # Keep >= 9 bit periods (360 clks) trailing pad so high MSBs + stop bit of 0xEF stay intact
    rows = trim_rows([((v >> 0) & 1,) for v in samples["uio_in"]], pad=360)
    csv_path = WORK_DIR / "uart_tx.csv"
    write_sigrok_csv(csv_path, ["tx"], rows)

    lines = run_sigrok(
        csv_path,
        f"uart:tx=tx:baudrate={UART_BAUD}:data_bits=8:parity=none:stop_bits=1:bit_order=lsb-first:format=hex",
        annotations="uart=tx-data:tx-warnings",
    )
    decoded_bytes = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines if "Frame error" not in ln and re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2}$", ln)]
    warnings = [ln for ln in lines if "error" in ln.lower() or "warning" in ln.lower()]

    ok = (decoded_bytes == UART_TX_BYTES) and (len(warnings) == 0)
    _REPORT_RESULTS["uart_1p5mbps_8n1"] = {
        "pass": ok,
        "decoder": "sigrok-cli -P uart",
        "baudrate": UART_BAUD,
        "expected_hex": [f"0x{b:02X}" for b in UART_TX_BYTES],
        "decoded_hex": [f"0x{b:02X}" for b in decoded_bytes],
        "warnings": warnings,
        "vcd_cycles": len(samples["uio_in"]),
    }
    assert warnings == [], f"Unexpected UART sigrok warnings: {warnings}"
    assert decoded_bytes == UART_TX_BYTES, f"UART mismatch: exp {UART_TX_BYTES}, got {decoded_bytes}"


def _verify_spi_mode(scen_name: str, mode: int, exp_mosi: List[int], exp_miso: List[int]):
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    samples = _get_samples(scen_name)
    contention = sum(1 for c in samples["uio_contention"] if c != 0)
    assert contention == 0, f"SPI Mode {mode} bus contention on {contention} cycles"

    rows = trim_rows(
        [((v >> 3) & 1, (v >> 1) & 1, (v >> 0) & 1, (v >> 2) & 1) for v in samples["uio_in"]],
        pad=64,
    )
    csv_path = WORK_DIR / f"spi_mode{mode}.csv"
    write_sigrok_csv(csv_path, ["cs", "sclk", "mosi", "miso"], rows)

    mosi_lines = run_sigrok(
        csv_path,
        f"spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol={cpol}:cpha={cpha}:bitorder=msb-first:wordsize=8",
        annotations="spi=mosi-data",
    )
    miso_lines = run_sigrok(
        csv_path,
        f"spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol={cpol}:cpha={cpha}:bitorder=msb-first:wordsize=8",
        annotations="spi=miso-data",
    )
    dec_mosi = [int(ln.split(":", 1)[1].strip(), 16) for ln in mosi_lines]
    dec_miso = [int(ln.split(":", 1)[1].strip(), 16) for ln in miso_lines]

    ok = (dec_mosi == exp_mosi) and (dec_miso == exp_miso) and (contention == 0)
    _REPORT_RESULTS[f"spi_mode{mode}_full_duplex"] = {
        "pass": ok,
        "decoder": f"sigrok-cli -P spi (cpol={cpol}, cpha={cpha})",
        "expected_mosi_hex": [f"0x{b:02X}" for b in exp_mosi],
        "decoded_mosi_hex": [f"0x{b:02X}" for b in dec_mosi],
        "expected_miso_hex": [f"0x{b:02X}" for b in exp_miso],
        "decoded_miso_hex": [f"0x{b:02X}" for b in dec_miso],
        "contention_cycles": contention,
        "vcd_cycles": len(samples["uio_in"]),
    }
    assert dec_mosi == exp_mosi, f"SPI Mode {mode} MOSI mismatch: exp {exp_mosi}, got {dec_mosi}"
    assert dec_miso == exp_miso, f"SPI Mode {mode} MISO mismatch: exp {exp_miso}, got {dec_miso}"


def test_spi_mode0_sigrok():
    """Live RTL SPI Mode 0 full-duplex decoded by `/usr/bin/sigrok-cli -P spi`."""
    _verify_spi_mode("sim_spi_mode0", 0, SPI_MODE0_MOSI, SPI_MODE0_MISO)


def test_spi_mode3_sigrok():
    """Live RTL SPI Mode 3 full-duplex decoded by `/usr/bin/sigrok-cli -P spi`."""
    _verify_spi_mode("sim_spi_mode3", 3, SPI_MODE3_MOSI, SPI_MODE3_MISO)


def test_i2c_sigrok():
    """Live RTL I2C Controller+Target+TCAM ACK+Open-Drain decoded by `/usr/bin/sigrok-cli -P i2c`."""
    samples = _get_samples("sim_i2c_full")
    # Strict hardware open-drain check !(uio_oe & uio_out) on SDA (bit 0) and SCL (bit 1)
    od_viol = sum(1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & 0x3) != 0)
    assert od_viol == 0, f"I2C open-drain rule !(oe & out) violated on {od_viol} cycles"

    rows = trim_rows([((v >> 1) & 1, (v >> 0) & 1) for v in samples["uio_in"]], pad=80)
    csv_path = WORK_DIR / "i2c_full.csv"
    write_sigrok_csv(csv_path, ["scl", "sda"], rows)

    lines = run_sigrok(
        csv_path,
        "i2c:scl=scl:sda=sda:address_format=shifted",
        annotations="i2c=addr-data",
    )
    events = [ln.split(":", 1)[1].strip() for ln in lines]
    expected_events = [
        "Start",
        "Write",
        f"Address write: {I2C_TARGET_ADDR:02X}",
        "ACK",
        f"Data write: {I2C_DATA_BYTES[0]:02X}",
        "ACK",
        f"Data write: {I2C_DATA_BYTES[1]:02X}",
        "ACK",
        "Stop",
    ]
    ok = (events == expected_events) and (od_viol == 0)
    _REPORT_RESULTS["i2c_controller_target_tcam_od"] = {
        "pass": ok,
        "decoder": "sigrok-cli -P i2c",
        "expected_events": expected_events,
        "decoded_events": events,
        "open_drain_violations": od_viol,
        "vcd_cycles": len(samples["uio_in"]),
    }
    assert events == expected_events, f"I2C events mismatch:\nexp={expected_events}\ngot={events}"


def test_can20a_sigrok():
    """Live RTL CAN 2.0A @ 1.000 Mbps + 5-Bit Stuffing + Live HW CRC-15 decoded by `/usr/bin/sigrok-cli -P can`."""
    samples = _get_samples("sim_can20a")
    # Strict hardware open-drain check !(uio_oe[0] & uio_out[0]) on CAN_TX
    od_viol = sum(1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & 0x1) != 0)
    assert od_viol == 0, f"CAN TX open-drain rule !(oe & out) violated on {od_viol} cycles"

    # CAN_RX bus line (wired-AND of chip CAN_TX + peer ACK) is uio_in[1]
    # Keep >= 10 CAN bit periods (600 clks) trailing pad so all 7 recessive EOF bits are included
    rows = trim_rows([((v >> 1) & 1,) for v in samples["uio_in"]], pad=600)
    csv_path = WORK_DIR / "can20a.csv"
    write_sigrok_csv(csv_path, ["can_rx"], rows)

    lines = run_sigrok(
        csv_path,
        "can:can_rx=can_rx:nominal_bitrate=1000000:sample_point=70.0",
        annotations="can=fields:warnings",
    )
    fields_out = [ln.split(":", 1)[1].strip() for ln in lines]
    _, _, exp_crc15 = P.pack_can20a_frame_words(CAN_ID, CAN_DATA_BYTE)

    # Also verify stuff bits were actually decoded by sigrok's stuff-bit annotation class
    stuff_lines = run_sigrok(
        csv_path,
        "can:can_rx=can_rx:nominal_bitrate=1000000:sample_point=70.0",
        annotations="can=stuff-bit",
    )
    stuff_bits = [ln.split(":", 1)[1].strip() for ln in stuff_lines]

    has_sof = any("Start of frame" in f for f in fields_out)
    has_id = any(f"identifier: {CAN_ID} (0x{CAN_ID:x})" in f.lower() for f in fields_out)
    has_dlc = any("Data length code: 1" in f for f in fields_out)
    has_data = any(f"data byte 0: 0x{CAN_DATA_BYTE:02x}" in f.lower() for f in fields_out)
    has_crc = any(f"0x{exp_crc15:x}" in f.lower() or f"0x{exp_crc15:04x}" in f.lower() for f in fields_out if "crc" in f.lower() and "sequence" in f.lower())
    has_ack = any("ACK slot: ACK" in f for f in fields_out)
    has_eof = any("End of frame" in f for f in fields_out)
    warnings = [f for f in fields_out if "warning" in f.lower() or "error" in f.lower() or "violation" in f.lower()]

    ok = all([has_sof, has_id, has_dlc, has_data, has_crc, has_ack, has_eof, len(stuff_bits) >= 3, len(warnings) == 0, od_viol == 0])
    _REPORT_RESULTS["can20a_1mbps_stuffing_crc15"] = {
        "pass": ok,
        "decoder": "sigrok-cli -P can (1 Mbps)",
        "expected_id_hex": f"0x{CAN_ID:03X}",
        "expected_dlc": 1,
        "expected_data_hex": f"0x{CAN_DATA_BYTE:02X}",
        "expected_crc15_hex": f"0x{exp_crc15:04X}",
        "decoded_fields": fields_out,
        "stuff_bits_decoded": len(stuff_bits),
        "warnings": warnings,
        "open_drain_violations": od_viol,
        "vcd_cycles": len(samples["uio_in"]),
    }
    assert warnings == [], f"CAN sigrok warnings: {warnings}"
    assert has_sof and has_id and has_dlc and has_data and has_crc and has_ack and has_eof, (
        f"CAN decode missing expected fields (exp ID=0x{CAN_ID:03X}, DATA=0x{CAN_DATA_BYTE:02X}, CRC15=0x{exp_crc15:04X}):\n{fields_out}"
    )
    assert len(stuff_bits) >= 3, f"Expected >=3 CAN stuff bits, got {len(stuff_bits)}"


def test_usb_ls_sigrok():
    """Live RTL USB 1.1 Low-Speed @ 1.500 Mbps decoded by `/usr/bin/sigrok-cli -P usb_signalling:...:usb_packet`."""
    samples = _get_samples("sim_usb11_ls")
    contention = sum(1 for c in samples["uio_contention"] if c != 0)
    assert contention == 0, f"USB LS turnaround bus contention on {contention} cycles"

    # uio_in[0] = D-, uio_in[1] = D+
    rows = trim_rows([((v >> 1) & 1, (v >> 0) & 1) for v in samples["uio_in"]], pad=120)
    csv_path = WORK_DIR / "usb11_ls.csv"
    write_sigrok_csv(csv_path, ["dp", "dm"], rows)

    pkt_lines = run_sigrok(
        csv_path,
        "usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed",
        annotations="usb_packet=fields:packet",
    )
    crc_ok_lines = run_sigrok(
        csv_path,
        "usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed",
        annotations="usb_packet=crc16-ok",
    )
    crc_err_lines = run_sigrok(
        csv_path,
        "usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed",
        annotations="usb_packet=crc16-err",
    )
    sig_lines = run_sigrok(
        csv_path,
        "usb_signalling:dp=dp:dm=dm:signalling=low-speed",
        annotations="usb_signalling=bits",
    )
    exp_crc16 = P.usb_crc16(USB_DATA_BYTES)
    decoded_pkt = [ln.split(":", 1)[1].strip() for ln in pkt_lines]

    has_sync = any("SYNC: 00000001" in ln for ln in decoded_pkt)
    has_data0 = any("PID: DATA0" in ln for ln in decoded_pkt)
    has_payload = any(f"{USB_DATA_BYTES[0]:02X} {USB_DATA_BYTES[1]:02X}" in ln.upper() for ln in decoded_pkt)
    has_crc16_ok = (len(crc_err_lines) == 0) and any(f"0x{exp_crc16:04x}" in ln.lower() for ln in crc_ok_lines)
    has_ack = any("PID: ACK" in ln for ln in decoded_pkt)
    eop_count = sum(1 for ln in sig_lines if "EOP" in ln)
    stuff_count = sum(1 for ln in sig_lines if "stuff bit" in ln.lower())
    errors = [ln for ln in decoded_pkt + sig_lines if "err" in ln.lower() or "bad" in ln.lower() or "invalid" in ln.lower()]

    ok = all([has_sync, has_data0, has_payload, has_crc16_ok, has_ack, eop_count >= 2, stuff_count >= 1, len(errors) == 0, contention == 0])
    _REPORT_RESULTS["usb11_ls_1p5mbps_nrzi_crc16"] = {
        "pass": ok,
        "decoder": "sigrok-cli -P usb_signalling,usb_packet (low-speed)",
        "expected_payload_hex": USB_DATA_BYTES.hex().upper(),
        "expected_crc16_hex": f"0x{exp_crc16:04X}",
        "decoded_packet_annotations": decoded_pkt,
        "crc16_ok_annotations": [ln.split(":", 1)[1].strip() for ln in crc_ok_lines],
        "crc16_err_annotations": crc_err_lines,
        "eop_count": eop_count,
        "stuff_bit_count": stuff_count,
        "errors": errors,
        "contention_cycles": contention,
        "vcd_cycles": len(samples["uio_in"]),
    }
    assert errors == [] and crc_err_lines == [], f"USB sigrok errors: {errors} / {crc_err_lines}"
    assert has_sync and has_data0 and has_payload and has_crc16_ok and has_ack and eop_count >= 2 and stuff_count >= 1, (
        f"USB decode missing expected annotations:\npkt={decoded_pkt}\ncrc_ok={crc_ok_lines}\neop={eop_count}, stuff={stuff_count}"
    )


def test_eth10baset_tshark():
    """Live RTL 10BASE-T Ethernet (full 64B IPv4+UDP+FCS via Ext 2 DMA) decoded into PCAP and verified by `/usr/bin/tshark`."""
    samples = _get_samples("sim_eth10baset_udp")
    phy = decode_manchester_10baset_from_vcd(samples)
    eth_frame: bytes = phy["eth_frame"]
    _, exp_frame, exp_fcs = build_ieee8023_ipv4_udp_frame(udp_payload=ETH_UDP_PAYLOAD)

    assert eth_frame == exp_frame, f"Manchester decoded Ethernet frame mismatch (len {len(eth_frame)} vs {len(exp_frame)})"

    pcap_path = WORK_DIR / "eth10baset_valid.pcap"
    write_pcap_ethernet(pcap_path, eth_frame)
    ts = run_tshark_ethernet(pcap_path)

    fcs_good = ts["eth.fcs.status"] == "1"
    ip_csum_good = ts["ip.checksum.status"] == "1"
    udp_csum_good = ts["udp.checksum.status"] == "1"
    payload_match = ts["data.data"].lower() == ETH_UDP_PAYLOAD.hex().lower()
    verbose_fcs_good = "[FCS Status: Good]" in ts["verbose_text"]

    ok = all([fcs_good, ip_csum_good, udp_csum_good, payload_match, verbose_fcs_good])
    _REPORT_RESULTS["eth10baset_10mbps_ipv4_udp_tshark"] = {
        "pass": ok,
        "decoder": "tshark -o eth.fcs:Always -o eth.check_fcs:TRUE",
        "preamble_sfd_hex": phy["preamble_sfd_hex"],
        "frame_bytes_len": len(eth_frame),
        "active_cycles": phy["active_cycles"],
        "tp_idl_cycles": phy["tp_idl_cycles"],
        "clean_eof_hiz": phy["clean_eof_hiz"],
        "eth_src": ts["eth.src"],
        "eth_dst": ts["eth.dst"],
        "eth_type": ts["eth.type"],
        "eth_fcs": ts["eth.fcs"],
        "eth_fcs_status": ts["eth.fcs.status"],
        "ip_src": ts["ip.src"],
        "ip_dst": ts["ip.dst"],
        "ip_checksum_status": ts["ip.checksum.status"],
        "udp_srcport": ts["udp.srcport"],
        "udp_dstport": ts["udp.dstport"],
        "udp_checksum_status": ts["udp.checksum.status"],
        "udp_payload_hex": ts["data.data"],
        "expected_fcs_wire_hex": f"0x{exp_fcs.to_bytes(4, 'little').hex()}",
        "expected_fcs_crc32_le": f"0x{exp_fcs:08x}",
    }
    assert fcs_good and verbose_fcs_good, f"tshark did not confirm Good FCS: status={ts['eth.fcs.status']}\n{ts['verbose_text']}"
    assert ip_csum_good and udp_csum_good, f"tshark IP/UDP checksum failed: ip={ts['ip.checksum.status']}, udp={ts['udp.checksum.status']}"
    assert payload_match, f"tshark UDP payload mismatch: got {ts['data.data']}, exp {ETH_UDP_PAYLOAD.hex()}"


# =============================================================================
# MANDATORY NEGATIVE CONTROL TESTS (prove external decoders catch real faults!)
# =============================================================================
def test_neg_uart_1bit_corrupt_and_baud_skew():
    """Negative Control: corrupt 1 bit AND apply 15% baud skew on live-RTL UART capture -> sigrok catches both!"""
    samples = _get_samples("sim_uart_tx")
    rows = trim_rows([((v >> 0) & 1,) for v in samples["uio_in"]], pad=360)

    # Control A: flip 1 data bit (bit 0 of byte 0: 1.5 bit-periods = 60 clks after first falling edge)
    first_fall = next(i for i in range(1, len(rows)) if rows[i - 1][0] == 1 and rows[i][0] == 0)
    corrupt_rows = list(rows)
    bit0_start = first_fall + 40
    for k in range(bit0_start, bit0_start + 40):
        corrupt_rows[k] = (1 - corrupt_rows[k][0],)
    csv_corrupt = WORK_DIR / "neg_uart_1bit_corrupt.csv"
    write_sigrok_csv(csv_corrupt, ["tx"], corrupt_rows)
    lines_corrupt = run_sigrok(
        csv_corrupt,
        f"uart:tx=tx:baudrate={UART_BAUD}:data_bits=8:parity=none:stop_bits=1:bit_order=lsb-first:format=hex",
        annotations="uart=tx-data:tx-warnings",
    )
    dec_corrupt = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines_corrupt if re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2}$", ln)]
    bit_corrupt_caught = (dec_corrupt != UART_TX_BYTES) and (dec_corrupt[0] == (UART_TX_BYTES[0] ^ 0x01))

    # Control B: +15% baud rate skew (corrupts all 4 bytes) AND -10% skew (triggers explicit Frame error!)
    csv_orig = WORK_DIR / "neg_uart_baud_skew.csv"
    write_sigrok_csv(csv_orig, ["tx"], rows)
    skew_hi_baud = int(UART_BAUD * 1.15)  # +15% baud skew
    lines_skew_hi = run_sigrok(
        csv_orig,
        f"uart:tx=tx:baudrate={skew_hi_baud}:data_bits=8:parity=none:stop_bits=1:bit_order=lsb-first:format=hex",
        annotations="uart=tx-data:tx-warnings",
    )
    dec_skew_hi = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines_skew_hi if re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2}$", ln)]

    skew_lo_baud = int(UART_BAUD * 0.90)  # -10% baud skew -> stop bit lands in next start bit (Frame error!)
    lines_skew_lo = run_sigrok(
        csv_orig,
        f"uart:tx=tx:baudrate={skew_lo_baud}:data_bits=8:parity=none:stop_bits=1:bit_order=lsb-first:format=hex",
        annotations="uart=tx-data:tx-warnings",
    )
    dec_skew_lo = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines_skew_lo if re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2}$", ln)]
    skew_warnings = [ln for ln in lines_skew_hi + lines_skew_lo if "frame error" in ln.lower() or "error" in ln.lower()]
    baud_skew_caught = (dec_skew_hi != UART_TX_BYTES) and (len(skew_warnings) > 0)

    ok = bit_corrupt_caught and baud_skew_caught
    _REPORT_RESULTS["neg_uart_1bit_and_15pct_skew"] = {
        "pass": ok,
        "bit_corrupt_caught": bit_corrupt_caught,
        "corrupted_decoded_hex": [f"0x{b:02X}" for b in dec_corrupt],
        "expected_clean_hex": [f"0x{b:02X}" for b in UART_TX_BYTES],
        "baud_skew_15pct_caught": dec_skew_hi != UART_TX_BYTES,
        "skew_plus15pct_baudrate": skew_hi_baud,
        "skew_plus15pct_decoded_hex": [f"0x{b:02X}" for b in dec_skew_hi],
        "skew_minus10pct_baudrate": skew_lo_baud,
        "skew_minus10pct_decoded_hex": [f"0x{b:02X}" for b in dec_skew_lo],
        "skew_frame_error_warnings": skew_warnings,
    }
    assert bit_corrupt_caught, f"sigrok failed to detect 1-bit UART corruption: {dec_corrupt}"
    assert baud_skew_caught, f"sigrok failed to detect UART baud skew / Frame error: hi={lines_skew_hi}, lo={lines_skew_lo}"


def test_neg_eth10baset_fcs_1bit_flip():
    """Negative Control: flip 1 bit in live-RTL-decoded 10BASE-T Ethernet frame -> tshark flags Bad FCS!"""
    samples = _get_samples("sim_eth10baset_udp")
    phy = decode_manchester_10baset_from_vcd(samples)
    mutated = bytearray(phy["eth_frame"])
    # Flip 1 bit inside the UDP payload (byte offset 44)
    mutated[44] ^= 0x01

    pcap_bad = WORK_DIR / "neg_eth10baset_bad_fcs.pcap"
    write_pcap_ethernet(pcap_bad, bytes(mutated))
    ts = run_tshark_ethernet(pcap_bad)

    fcs_flagged_bad = (ts["eth.fcs.status"] == "0") and (
        "Bad" in ts["verbose_text"] or "Incorrect" in ts["verbose_text"]
    )
    _REPORT_RESULTS["neg_eth10baset_1bit_bad_fcs"] = {
        "pass": fcs_flagged_bad,
        "flipped_byte_offset": 44,
        "eth_fcs_status": ts["eth.fcs.status"],
        "udp_checksum_status": ts["udp.checksum.status"],
        "fcs_incorrect_detected": "Incorrect" in ts["verbose_text"] or "Bad" in ts["verbose_text"],
    }
    assert fcs_flagged_bad, f"tshark did NOT flag 1-bit flipped Ethernet FCS! status={ts['eth.fcs.status']}"


def test_neg_spi_cpha_mismatch():
    """Negative Control: decode live-RTL SPI Mode 0 capture with wrong CPHA=1 -> sigrok detects mismatch!"""
    samples = _get_samples("sim_spi_mode0")
    rows = trim_rows(
        [((v >> 3) & 1, (v >> 1) & 1, (v >> 0) & 1, (v >> 2) & 1) for v in samples["uio_in"]],
        pad=64,
    )
    csv_path = WORK_DIR / "neg_spi_cpha_mismatch.csv"
    write_sigrok_csv(csv_path, ["cs", "sclk", "mosi", "miso"], rows)

    mosi_lines = run_sigrok(
        csv_path,
        "spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=1:bitorder=msb-first:wordsize=8",
        annotations="spi=mosi-data",
    )
    miso_lines = run_sigrok(
        csv_path,
        "spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=1:bitorder=msb-first:wordsize=8",
        annotations="spi=miso-data",
    )
    dec_mosi = [int(ln.split(":", 1)[1].strip(), 16) for ln in mosi_lines]
    dec_miso = [int(ln.split(":", 1)[1].strip(), 16) for ln in miso_lines]

    mismatch_detected = (dec_mosi != SPI_MODE0_MOSI) or (dec_miso != SPI_MODE0_MISO)
    _REPORT_RESULTS["neg_spi_cpha_mismatch"] = {
        "pass": mismatch_detected,
        "wrong_decoder_mode": "CPOL=0, CPHA=1 on Mode 0 capture",
        "expected_clean_mosi_hex": [f"0x{b:02X}" for b in SPI_MODE0_MOSI],
        "wrong_phase_mosi_hex": [f"0x{b:02X}" for b in dec_mosi],
        "expected_clean_miso_hex": [f"0x{b:02X}" for b in SPI_MODE0_MISO],
        "wrong_phase_miso_hex": [f"0x{b:02X}" for b in dec_miso],
    }
    assert mismatch_detected, "sigrok SPI failed to report mismatch on wrong CPHA!"


def test_neg_i2c_dropped_ack():
    """Negative Control: drop 1st ACK (force SDA=1 during 9th SCL pulse) on live-RTL I2C -> sigrok decodes NACK!"""
    samples = _get_samples("sim_i2c_full")
    rows = trim_rows([((v >> 1) & 1, (v >> 0) & 1) for v in samples["uio_in"]], pad=80)

    # Locate the 9th SCL rising edge after START (1st ACK bit) and force SDA=1 across that bit window
    mutated = list(rows)
    seen_start = False
    scl_rises = 0
    ack_start = None
    ack_end = None
    for i in range(1, len(mutated)):
        pscl, psda = mutated[i - 1]
        scl, sda = mutated[i]
        if pscl == 1 and scl == 1 and psda == 1 and sda == 0:
            seen_start = True
        elif seen_start and pscl == 0 and scl == 1:
            scl_rises += 1
            if scl_rises == 9:
                ack_start = max(0, i - 10)
        elif seen_start and scl_rises == 9 and pscl == 1 and scl == 0:
            ack_end = min(len(mutated), i + 10)
            break

    assert ack_start is not None and ack_end is not None, "Could not locate 1st I2C ACK slot in VCD"
    for k in range(ack_start, ack_end):
        mutated[k] = (mutated[k][0], 1)  # Drop ACK -> NACK (SDA=1)

    csv_path = WORK_DIR / "neg_i2c_dropped_ack.csv"
    write_sigrok_csv(csv_path, ["scl", "sda"], mutated)
    lines = run_sigrok(
        csv_path,
        "i2c:scl=scl:sda=sda:address_format=shifted",
        annotations="i2c=addr-data",
    )
    events = [ln.split(":", 1)[1].strip() for ln in lines]
    nack_detected = "NACK" in events
    _REPORT_RESULTS["neg_i2c_dropped_ack"] = {
        "pass": nack_detected,
        "decoded_events": events,
        "nack_detected": nack_detected,
    }
    assert nack_detected, f"sigrok I2C failed to detect dropped ACK (NACK): {events}"


def test_neg_usb_crc16_corrupt():
    """Negative Control: flip 1 bit in live-RTL USB 1.1 LS DATA0 payload -> sigrok flags CRC16 error!"""
    samples = _get_samples("sim_usb11_ls")
    rows = trim_rows([((v >> 1) & 1, (v >> 0) & 1) for v in samples["uio_in"]], pad=120)

    # Locate SOP (first transition from J=(0,1) to K=(1,0)), then invert differential state for
    # all samples from payload bit 18 (18*40 = 720 cycles after SOP) until SE0 — flipping 1 NRZI data bit!
    sop_idx = next(i for i in range(1, len(rows)) if rows[i - 1] == (0, 1) and rows[i] == (1, 0))
    flip_start = sop_idx + 18 * 40
    mutated = list(rows)
    for k in range(flip_start, len(mutated)):
        dp, dm = mutated[k]
        if dp == 0 and dm == 0:
            break  # Stop at SE0 EOP so framing stays intact while 1 payload bit is flipped!
        mutated[k] = (1 - dp, 1 - dm)

    csv_path = WORK_DIR / "neg_usb_crc16_corrupt.csv"
    write_sigrok_csv(csv_path, ["dp", "dm"], mutated)
    pkt_lines = run_sigrok(
        csv_path,
        "usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed",
        annotations="usb_packet=fields:packet",
    )
    decoded = [ln.split(":", 1)[1].strip() for ln in pkt_lines]
    crc_err_detected = any("crc16" in ln.lower() and ("bad" in ln.lower() or "err" in ln.lower() or "expected" in ln.lower()) for ln in decoded)
    _REPORT_RESULTS["neg_usb11_ls_1bit_crc16_err"] = {
        "pass": crc_err_detected,
        "decoded_packet_annotations": decoded,
        "crc16_error_detected": crc_err_detected,
    }
    assert crc_err_detected, f"sigrok USB packet decoder did not flag CRC16 error: {decoded}"


# =============================================================================
# Standalone CLI Runner (`python3 v02/verif/test_external_decoders.py`)
# =============================================================================
def main() -> int:
    tests = [
        ("UART 8N1 1.5 Mbps (sigrok uart)", test_uart_sigrok),
        ("SPI Mode 0 Full-Duplex (sigrok spi)", test_spi_mode0_sigrok),
        ("SPI Mode 3 Full-Duplex (sigrok spi)", test_spi_mode3_sigrok),
        ("I2C Controller+Target+TCAM+OD (sigrok i2c)", test_i2c_sigrok),
        ("CAN 2.0A 1 Mbps Stuffing+CRC15 (sigrok can)", test_can20a_sigrok),
        ("USB 1.1 LS 1.5 Mbps NRZI+CRC16 (sigrok usb)", test_usb_ls_sigrok),
        ("10BASE-T Ethernet 64B IPv4+UDP+FCS (tshark)", test_eth10baset_tshark),
        ("NEG: UART 1-bit corrupt & 15% baud skew", test_neg_uart_1bit_corrupt_and_baud_skew),
        ("NEG: 10BASE-T Ethernet 1-bit Bad FCS", test_neg_eth10baset_fcs_1bit_flip),
        ("NEG: SPI CPHA phase mismatch", test_neg_spi_cpha_mismatch),
        ("NEG: I2C dropped ACK -> NACK", test_neg_i2c_dropped_ack),
        ("NEG: USB 1.1 LS 1-bit CRC16 error", test_neg_usb_crc16_corrupt),
    ]

    failures = 0
    for label, fn in tests:
        try:
            fn()
            print(f"[PASS] {label}")
        except Exception as exc:
            failures += 1
            print(f"[FAIL] {label}: {exc}")

    _write_summary_json()
    elapsed = time.monotonic() - _START_TIME
    print(f"\nExternal Decoder Verification: {len(tests) - failures}/{len(tests)} PASS ({elapsed:.2f}s)")
    print(f"Summary JSON: {RESULTS_JSON}")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
