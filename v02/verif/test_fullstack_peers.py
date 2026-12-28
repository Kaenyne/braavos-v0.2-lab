#!/usr/bin/env python3
"""Full-Stack Real-World Peer Protocol Verification Suite (Frozen v0.3.3 RTL).

Runs three deep, multi-transaction, real-world peer protocol sessions directly on
frozen `v0.3.3` RTL (`tt_um_lucasew0_braavos_v02` + behavioral IHP SRAM models via
`iverilog` + `cocotb`), captures genuine IEEE 1364 `.vcd` waveforms of external chip
pins (`uio_in`, `uio_out`, `uio_oe`, `uio_contention`), and independently validates
every transaction using real off-the-shelf external decoders:

  1. Full Enumerating USB 1.1 Low-Speed HID Device Session (`sigrok-cli -P usb_signalling,usb_packet`):
     - Multi-stage enumeration + HID Interrupt IN session on frozen v0.3.3 RTL:
       * Control Read (addr=0, ep=0): Host SETUP + DATA0 (`GET_DESCRIPTOR` Device, 8B) ->
         BRAAVOS RX (NRZI + destuff + live HW CRC1 residue 0xB001) -> BRAAVOS TX `ACK` ->
         Host `IN` -> BRAAVOS TX `DATA1` (8-byte USB Device Descriptor + live HW CRC0,
         NRZI, SE0 EOP, dynamic OE turnaround) -> Host `ACK` ->
         Host `OUT` + `DATA1` ZLP -> BRAAVOS TX `ACK`.
       * Control Write (addr=0, ep=0): Host SETUP + DATA0 (`SET_ADDRESS`, addr=5) ->
         BRAAVOS TX `ACK` -> Host `IN` -> BRAAVOS TX `DATA1` ZLP (live HW CRC0=0x0000) ->
         Host `ACK` (device latches addr=5).
       * HID Interrupt IN (addr=5, ep=1): Host `IN(5,1)` -> BRAAVOS TX `DATA0` 4-byte HID
         mouse report `[0x01, 0xFF, 0x7E, 0x01]` (real 6-ones bit-stuffing + live HW CRC0) ->
         Host `ACK`.
     - Verified end-to-end by `/usr/bin/sigrok-cli`: all 15 packets, PIDs, addresses,
       endpoints, payloads, stuff bits, EOPs, `crc16-ok`, 0 CRC errors, 0 contention cycles.

  2. Full 10BASE-T Ethernet ARP + ICMP Ping Responder Station (`tshark`):
     - Peer sends IEEE 802.3 Normal Link Pulses (NLPs) + 10 Mbps Manchester-encoded
       64-byte ARP Request ("Who has 192.168.10.1? Tell 192.168.10.2") + NLP +
       74-byte IPv4 ICMP Echo Request (ping) into BRAAVOS's live RTL HW DPLL0 RX.
     - BRAAVOS HW DPLL0 RX ignores all NLPs cleanly (0 spurious RX words), receives &
       validates both Ethernet frames via Ext 2 DMA, and transmits back via Ext 2 DMA CH0
       + Thread 0 10BASE-T Manchester TX + IEEE 802.3 TP_IDL + clean EOF Hi-Z:
       * 64-byte Ethernet ARP Reply (`192.168.10.1 is at 02:42:ac:11:00:01`)
       * 74-byte Ethernet IPv4 ICMP Echo Reply (matching ID/seq/payload & checksums)
     - Both live-VCD Manchester TX captures packed into a multi-packet PCAP and verified
       by `/usr/bin/tshark -o eth.fcs:Always -o eth.check_fcs:TRUE -o ip.check_checksum:TRUE`
       with `eth.fcs.status == 1` (Good CRC-32) on both frames.

  3. Full Multi-Byte CAN 2.0A ECU with Arbitration Loss & Automatic Retry (`sigrok-cli -P can`):
     - Real open-drain wired-AND bus arbitration on multi-byte CAN 2.0A frames (BOTH DLC=4
       AND DLC=8, live HW CRC-15 + 5-bit stuffing @ 1.000 Mbps):
       * Stage A (DLC=4): BRAAVOS (`ID=0x321`, 4B) starts simultaneously with higher-priority
         peer (`ID=0x105`, 4B), detects arbitration loss on ID[9] via hardware `RX_ARB_CHK` +
         `JF_ARB` (0 open-drain violations), releases bus cleanly while `0x105` completes,
         waits 11 recessive bits (EOF+IFS), and autonomously retries & completes `0x321` (DLC=4).
       * Stage B (DLC=8): BRAAVOS (`ID=0x321`, 8B) vs peer (`ID=0x105`, 8B), same autonomous
         on-chip arbitration loss, bus release, IFS wait, and retry of full 8-byte `0x321`.
     - All 4 frames (both winning `0x105` frames AND both retried `0x321` DLC=4 & DLC=8
       frames) verified by `/usr/bin/sigrok-cli -P can` (exact IDs, DLCs, payload bytes,
       live HW CRC-15s, stuff bits, ACKs, EOFs, 0 warnings, 0 OD violations).

Usage:
  python3 v02/verif/test_fullstack_peers.py
  pytest -v v02/verif/test_fullstack_peers.py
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
_V01_SW_DIR = _REPO_ROOT / "sw"
_EX_DIR = _V02_DIR / "examples"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR), str(_EX_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import protocols as P  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402

WORK_DIR = Path("/tmp/v034_peers")
RESULTS_JSON = _THIS_DIR / "results" / "fullstack_peers_v034.json"
SYS_CLK_HZ = 60_000_000
SIGROK_CLI = shutil.which("sigrok-cli") or "/usr/bin/sigrok-cli"
TSHARK = shutil.which("tshark") or "/usr/bin/tshark"


# =============================================================================
# Top-Level VCD-Dumping Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_PEERS_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_peers ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;   // Strong open-drain external pull-down (CAN/I2C)
  reg  [7:0] uio_ext_oe;    // Active push-pull external peer drive enable
  reg  [7:0] uio_ext_val;   // Active push-pull external peer drive value
  reg  [7:0] uio_ext_wpd;   // Weak board pull-down when Hi-Z (USB LS D+)

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  // Exact electrical resolution:
  //   - Chip driving (uio_oe=1): drives uio_out (subject to wired-AND strong OD uio_ext_low)
  //   - Peer driving (uio_oe=0, uio_ext_oe=1): drives uio_ext_val
  //   - Both Hi-Z: weak pull-up (1) unless weak pull-down uio_ext_wpd=1
  //   - Strong OD pull-down (uio_ext_low=1): pulls bus low (0)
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
    $dumpfile("peers.vcd");
    $dumpvars(1, tb_peers);
  end

endmodule
"""


# =============================================================================
# Protocol Packet / Frame Builders & Reference Checksums
# =============================================================================
USB_SYNC = 0x80
USB_PID_OUT = 0xE1
USB_PID_IN = 0x69
USB_PID_SETUP = 0x2D
USB_PID_DATA0 = 0xC3
USB_PID_DATA1 = 0x4B
USB_PID_ACK = 0xD2

# Session 1 canonical USB 1.1 LS enumeration + HID mouse vectors
USB_SETUP_GET_DEV_DESC = bytes([0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x08, 0x00])
USB_DEV_DESC_8B = bytes([0x12, 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x08])
USB_TARGET_ADDR = 5
USB_SETUP_SET_ADDR = bytes([0x00, 0x05, USB_TARGET_ADDR, 0x00, 0x00, 0x00, 0x00, 0x00])
USB_HID_EP = 1
# 4-byte Boot Mouse report: [buttons=0x01, dx=-1 (0xFF), dy=+126 (0x7E), wheel=+1 (0x01)]
# Contains 0xFF and 0x7E runs to exercise real 6-ones USB bit-stuffing!
USB_HID_MOUSE_REPORT = bytes([0x01, 0xFF, 0x7E, 0x01])


def usb_crc5(addr: int, ep: int) -> int:
    """USB 1.1 5-bit token CRC (reflected poly 0x14, init 0x1F, final XOR 0x1F)."""
    val11 = ((ep & 0xF) << 7) | (addr & 0x7F)
    crc = 0x1F
    for i in range(11):
        bit = (val11 >> i) & 1
        if (crc & 1) ^ bit:
            crc = (crc >> 1) ^ 0x14
        else:
            crc >>= 1
    return (crc ^ 0x1F) & 0x1F


def build_usb_token_bytes(pid: int, addr: int, ep: int) -> bytes:
    """Build 4-byte USB token packet [SYNC, PID, tok_lo, tok_hi]."""
    val11 = ((ep & 0xF) << 7) | (addr & 0x7F)
    c5 = usb_crc5(addr, ep)
    w16 = (c5 << 11) | val11
    return bytes([USB_SYNC, pid, w16 & 0xFF, (w16 >> 8) & 0xFF])


def build_usb_data_bytes(pid: int, payload: bytes) -> bytes:
    """Build USB DATA0/DATA1 packet [SYNC, PID, payload..., crc16_lo, crc16_hi]."""
    c16 = P.usb_crc16(payload)
    return bytes([USB_SYNC, pid]) + payload + bytes([c16 & 0xFF, (c16 >> 8) & 0xFF])


def usb_nrzi_stuff_dm_bits(pkt_bytes: bytes) -> List[int]:
    """Encode raw USB packet bytes (LSB-first) with 6-ones bit-stuffing and NRZI (D- level)."""
    raw_bits = [(b >> i) & 1 for b in pkt_bytes for i in range(8)]
    stuffed: List[int] = []
    ones = 0
    for b in raw_bits:
        stuffed.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed.append(0)
                ones = 0
        else:
            ones = 0
    dm_levels: List[int] = []
    cur_dm = 1  # Idle J: D-=1, D+=0
    for b in stuffed:
        if b == 0:
            cur_dm = 1 - cur_dm
        dm_levels.append(cur_dm)
    return dm_levels


# Session 2 canonical 10BASE-T Ethernet ARP + ICMP Ping vectors
ETH_BRAAVOS_MAC = bytes.fromhex("0242ac110001")
ETH_PEER_MAC = bytes.fromhex("0242ac110002")
ETH_BCAST_MAC = bytes.fromhex("ffffffffffff")
ETH_BRAAVOS_IP = bytes([192, 168, 10, 1])
ETH_PEER_IP = bytes([192, 168, 10, 2])
ICMP_PING_ID = 0x1337
ICMP_PING_SEQ = 0x0001
ICMP_PING_PAYLOAD = b"BRAAVOS-PING-V034!"  # 18 bytes -> 14+20+8+18+4 = 64B, or 28B -> 74B
ICMP_PING_PAYLOAD_28 = b"BRAAVOS-V034-10BASET-PING-OK"  # 28 bytes -> 14+20+8+28+4 = 74B


def _ones_complement_checksum(data: bytes) -> int:
    if len(data) % 2 == 1:
        data += b"\x00"
    total = 0
    for i in range(0, len(data), 2):
        total += (data[i] << 8) | data[i + 1]
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return (~total) & 0xFFFF


def _wrap_eth_wire(eth_body: bytes) -> Tuple[bytes, bytes, int]:
    """Pad to >=60B body, append IEEE 802.3 CRC-32 FCS, prepend 7x0x55 + 0xD5."""
    if len(eth_body) < 60:
        eth_body = eth_body + b"\x00" * (60 - len(eth_body))
    fcs = zlib.crc32(eth_body) & 0xFFFFFFFF
    eth_frame = eth_body + fcs.to_bytes(4, "little")
    wire = bytes([0x55] * 7 + [0xD5]) + eth_frame
    return wire, eth_frame, fcs


def build_arp_request() -> Tuple[bytes, bytes, int]:
    """Build 64-byte IEEE 802.3 ARP Request: Who has 192.168.10.1? Tell 192.168.10.2."""
    arp = struct.pack(
        "!HHBBH6s4s6s4s",
        1,               # HTYPE = Ethernet
        0x0800,          # PTYPE = IPv4
        6,               # HLEN = 6
        4,               # PLEN = 4
        1,               # OPER = 1 (Request)
        ETH_PEER_MAC,
        ETH_PEER_IP,
        b"\x00" * 6,
        ETH_BRAAVOS_IP,
    )
    body = ETH_BCAST_MAC + ETH_PEER_MAC + struct.pack("!H", 0x0806) + arp
    return _wrap_eth_wire(body)


def build_arp_reply_from_request(req_frame: bytes) -> Tuple[bytes, bytes, int]:
    """Parse received ARP Request Ethernet frame and build a 64-byte ARP Reply."""
    assert len(req_frame) >= 46
    eth_type = struct.unpack("!H", req_frame[12:14])[0]
    assert eth_type == 0x0806, f"Expected ARP EtherType 0x0806, got 0x{eth_type:04X}"
    htype, ptype, hlen, plen, oper = struct.unpack("!HHBBH", req_frame[14:22])
    assert (htype, ptype, hlen, plen, oper) == (1, 0x0800, 6, 4, 1)
    sha = req_frame[22:28]
    spa = req_frame[28:32]
    tpa = req_frame[38:42]
    assert tpa == ETH_BRAAVOS_IP, f"ARP target IP {tpa!r} != {ETH_BRAAVOS_IP!r}"

    arp_rep = struct.pack(
        "!HHBBH6s4s6s4s",
        1, 0x0800, 6, 4, 2,  # OPER = 2 (Reply)
        ETH_BRAAVOS_MAC,
        ETH_BRAAVOS_IP,
        sha,
        spa,
    )
    body = sha + ETH_BRAAVOS_MAC + struct.pack("!H", 0x0806) + arp_rep
    return _wrap_eth_wire(body)


def build_icmp_echo_request() -> Tuple[bytes, bytes, int]:
    """Build 74-byte IEEE 802.3 IPv4 ICMP Echo Request from Peer to BRAAVOS."""
    icmp_no_csum = struct.pack("!BBHHH", 8, 0, 0, ICMP_PING_ID, ICMP_PING_SEQ) + ICMP_PING_PAYLOAD_28
    icmp_csum = _ones_complement_checksum(icmp_no_csum)
    icmp = struct.pack("!BBHHH", 8, 0, icmp_csum, ICMP_PING_ID, ICMP_PING_SEQ) + ICMP_PING_PAYLOAD_28

    ip_total_len = 20 + len(icmp)
    ip_no_csum = struct.pack(
        "!BBHHHBBH4s4s",
        0x45, 0x00, ip_total_len, 0x4201, 0x4000, 64, 1, 0, ETH_PEER_IP, ETH_BRAAVOS_IP,
    )
    ip_csum = _ones_complement_checksum(ip_no_csum)
    ip = ip_no_csum[:10] + struct.pack("!H", ip_csum) + ip_no_csum[12:]

    body = ETH_BRAAVOS_MAC + ETH_PEER_MAC + struct.pack("!H", 0x0800) + ip + icmp
    assert len(body) == 70  # +4B FCS = 74 bytes
    return _wrap_eth_wire(body)


def build_icmp_echo_reply_from_request(req_frame: bytes) -> Tuple[bytes, bytes, int]:
    """Parse received ICMP Echo Request Ethernet frame and build a 74-byte ICMP Echo Reply."""
    assert len(req_frame) >= 64
    dst_mac = req_frame[0:6]
    src_mac = req_frame[6:12]
    eth_type = struct.unpack("!H", req_frame[12:14])[0]
    assert dst_mac == ETH_BRAAVOS_MAC and eth_type == 0x0800
    ip_hdr = req_frame[14:34]
    assert _ones_complement_checksum(ip_hdr) == 0, "Received IPv4 header checksum invalid"
    ip_total_len = struct.unpack("!H", ip_hdr[2:4])[0]
    proto = ip_hdr[9]
    src_ip = ip_hdr[12:16]
    dst_ip = ip_hdr[16:20]
    assert proto == 1 and dst_ip == ETH_BRAAVOS_IP

    icmp_req = req_frame[34 : 14 + ip_total_len]
    assert _ones_complement_checksum(icmp_req) == 0, "Received ICMP checksum invalid"
    icmp_type, icmp_code, _, ident, seq = struct.unpack("!BBHHH", icmp_req[:8])
    assert (icmp_type, icmp_code) == (8, 0)
    payload = icmp_req[8:]

    icmp_rep_no_csum = struct.pack("!BBHHH", 0, 0, 0, ident, seq) + payload
    icmp_rep_csum = _ones_complement_checksum(icmp_rep_no_csum)
    icmp_rep = struct.pack("!BBHHH", 0, 0, icmp_rep_csum, ident, seq) + payload

    ip_rep_len = 20 + len(icmp_rep)
    ip_rep_no_csum = struct.pack(
        "!BBHHHBBH4s4s",
        0x45, 0x00, ip_rep_len, 0x4202, 0x4000, 64, 1, 0, ETH_BRAAVOS_IP, src_ip,
    )
    ip_rep_csum = _ones_complement_checksum(ip_rep_no_csum)
    ip_rep = ip_rep_no_csum[:10] + struct.pack("!H", ip_rep_csum) + ip_rep_no_csum[12:]

    body = src_mac + ETH_BRAAVOS_MAC + struct.pack("!H", 0x0800) + ip_rep + icmp_rep
    return _wrap_eth_wire(body)


# Session 3 canonical multi-byte CAN 2.0A vectors (DLC=4 AND DLC=8)
CAN_PEER_ID = 0x105       # Higher priority (0b001_0000_0101)
CAN_BRAAVOS_ID = 0x321    # Lower priority  (0b011_0010_0001) -> loses arb on ID[9]!
CAN_PEER_DATA_4 = bytes([0xAA, 0x55, 0x00, 0xFF])
CAN_BRAAVOS_DATA_4 = bytes([0x12, 0x34, 0xFF, 0x00])
CAN_PEER_DATA_8 = bytes([0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08])
CAN_BRAAVOS_DATA_8 = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0xFF, 0x55, 0xAA])


def pack_can20a_multibyte(can_id: int, data_bytes: bytes) -> Tuple[List[int], List[int], int, List[int]]:
    """Pack an arbitrary DLC (0..8) CAN 2.0A data frame into 16-bit MSB-first TX words.

    Returns: (words_16b, unstuffed_hdr_data_bits, crc15, full_wire_bits_with_eof)
      where `full_wire_bits_with_eof` includes 5-bit stuffing through CRC-15,
      followed by CRC Delim (1), ACK Slot (1 recessive from TX), ACK Delim (1), 7x EOF (1).
    """
    dlc = len(data_bytes)
    assert 0 <= dlc <= 8
    bits: List[int] = [0]  # SOF = dominant 0
    for i in range(10, -1, -1):
        bits.append((can_id >> i) & 1)
    bits += [0, 0, 0]  # RTR=0, IDE=0, r0=0
    for i in range(3, -1, -1):
        bits.append((dlc >> i) & 1)
    for b in data_bytes:
        for i in range(7, -1, -1):
            bits.append((b >> i) & 1)
    assert len(bits) == 19 + 8 * dlc

    crc15 = P.can_crc15(bits)

    # Pack unstuffed header+data bits into 16-bit MSB-first words (padded with 0 in LSBs)
    words_16b: List[int] = []
    for k in range(0, len(bits), 16):
        chunk = bits[k : k + 16]
        w = 0
        for idx, b in enumerate(chunk):
            w |= b << (15 - idx)
        words_16b.append(w)

    # Build exact stuffed wire bitstream (SOF..CRC15 stuffed + CRC Delim + ACK + ACK Delim + 7 EOF)
    all_unstuffed = bits + [(crc15 >> i) & 1 for i in range(14, -1, -1)]
    stuffed: List[int] = []
    run_pol: Optional[int] = None
    run_cnt = 0
    for b in all_unstuffed:
        stuffed.append(b)
        if b == run_pol:
            run_cnt += 1
        else:
            run_pol, run_cnt = b, 1
        if run_cnt == 5:
            st = 1 - b
            stuffed.append(st)
            run_pol, run_cnt = st, 1
    # CRC Delim (1) + ACK Slot (1 recessive) + ACK Delim (1) + 7x EOF (1)
    wire_bits = stuffed + [1, 1, 1] + [1] * 7
    return words_16b, bits, crc15, wire_bits


# =============================================================================
# Reusable Hardware Programs for the 3 Full-Stack Peer Sessions
# =============================================================================
def build_usb_device_programs(dm_pin: int = 0, dp_pin: int = 1, tx_act_pin: int = 2):
    """Build USB 1.1 LS Device RX (T0) + Variable-Length TX PHY (T1) + Feeder (T2) + BE CRC0."""
    # --- Thread 0: USB 1.1 LS RX (NRZI + 6-ones destuff + live HW CRC1 + Pin-CLC0 SE0 trap) ---
    rx_prog = assemble("""
    rx_wait:
        wait PIN_0 0 rx=CLR          ; Wait for SYNC first K (D- == 0)
        set_x 6
        set_y 15                     ; 16 unstuffed bits (SYNC + PID)

    p1_sJ_chk:
        jnz_x p1_sJ_samp
    p1_sJ_samp:
        rx=SAMP_L0
        jpin 0 0 p1_sJ_to_sK
        jnz_y p1_sJ_next dly=4
        jmp p2_sJ_chk crc=INIT dly=1
    p1_sJ_next:
        jmp p1_sJ_chk dly=1

    p1_sJ_to_sK:
        set_x 6 dly=3
        jnz_y p1_sK_next
        jmp p2_sK_chk crc=INIT dly=1
    p1_sK_next:
        jmp p1_sK_chk dly=1

    p1_sK_chk:
        jnz_x p1_sK_samp
    p1_sK_samp:
        rx=SAMP_L0_INV
        jpin 0 1 p1_sK_to_sJ
        jnz_y p1_sK_next dly=4
        jmp p2_sK_chk crc=INIT dly=1

    p1_sK_to_sJ:
        set_x 6 dly=3
        jnz_y p1_sJ_next
        jmp p2_sJ_chk crc=INIT dly=1

    p2_sJ_chk:
        jnz_x p2_sJ_samp
        set_x 6 dly=7
        jmp p2_sK_chk
    p2_sJ_samp:
        rx=SAMP_L0 crc=RX
        jpin 0 0 p2_sJ_to_sK
        jmp p2_sJ_chk dly=6
    p2_sJ_to_sK:
        set_x 6 dly=5
        jmp p2_sK_chk

    p2_sK_chk:
        jnz_x p2_sK_samp
        set_x 6 dly=7
        jmp p2_sJ_chk
    p2_sK_samp:
        rx=SAMP_L0_INV crc=RX
        jpin 0 1 p2_sK_to_sJ
        jmp p2_sK_chk dly=6
    p2_sK_to_sJ:
        set_x 6 dly=5
        jmp p2_sJ_chk

    se0_trap:
        halt rx=CLR                  ; 1-cycle Pin-CLC0 SE0 trap -> clean halt after each host packet!
    """)

    # --- Thread 1: Variable-Length USB 1.1 LS TX PHY (exact 10 slots/bit = 40 clks = 1.500 Mbps) ---
    # Reads raw_bit on lane_in[2] (uo[0]), eop_req on lane_in[3] (uo[2]).
    # Emits trailing 6-ones stuff bit before SE0 if packet ends in 6 consecutive ones!
    tx_phy = V02Asm()
    tx_phy.insn(tx="L2_1", oe="DIFF_DRV")                        # Slot 0: assert TX_ACTIVE=1, drive J (init L0=1,L1=0)
    tx_phy.set_x(6, tx="DIFF_J", oe="DIFF_DRV", dly=4)           # Slots 1..5: startup J (T2 stages bit 0!)
    tx_phy.jmp("sJ_check")                                       # Slot 6 -> Slot 7

    tx_phy.label("sJ_check")                                     # Slot 7
    tx_phy.jnz_x("sJ_norm")                                      # Slot 7 -> Slot 8
    tx_phy.set_x(6, dly=1)                                       # Slot 8..9 (2): stuff '0'
    tx_phy.insn(tx="DIFF_K", dly=5)                              # Slot 0..5 (6): drive K
    tx_phy.jmp("sK_check")                                       # Slot 6 (1) -> Slot 7 (total 10 slots!)

    tx_phy.label("sJ_norm")                                      # Slot 8
    tx_phy.jpin(3, 1, "do_eop")                                  # Slot 8: EOP_REQ (uo[2]) == 1?
    tx_phy.jpin(2, 0, "sJ_bit0")                                 # Slot 9: raw_bit (uo[0]) == 0?
    tx_phy.insn(tx="DIFF_J", ss="L3_1", dly=1)                   # Slot 0..1 (2): bit '1' -> stay J, NEXT_BIT=1
    tx_phy.insn(ss="L3_0", dly=3)                                # Slot 2..5 (4): NEXT_BIT=0
    tx_phy.jmp("sJ_check")                                       # Slot 6 (1) -> Slot 7 (total 10 slots!)

    tx_phy.label("sJ_bit0")                                      # Slot 0
    tx_phy.set_x(6, tx="DIFF_K", ss="L3_1", dly=1)               # Slot 0..1 (2): bit '0' -> flip K, reset X
    tx_phy.insn(ss="L3_0", dly=3)                                # Slot 2..5 (4)
    tx_phy.jmp("sK_check")                                       # Slot 6 (1) -> Slot 7 (total 10 slots!)

    tx_phy.label("sK_check")                                     # Slot 7
    tx_phy.jnz_x("sK_norm")
    tx_phy.set_x(6, dly=1)
    tx_phy.insn(tx="DIFF_J", dly=5)
    tx_phy.jmp("sJ_check")

    tx_phy.label("sK_norm")                                      # Slot 8
    tx_phy.jpin(3, 1, "do_eop")                                  # Slot 8
    tx_phy.jpin(2, 0, "sK_bit0")                                 # Slot 9
    tx_phy.insn(tx="DIFF_K", ss="L3_1", dly=1)                   # Slot 0..1
    tx_phy.insn(ss="L3_0", dly=3)                                # Slot 2..5
    tx_phy.jmp("sK_check")                                       # Slot 6 -> Slot 7

    tx_phy.label("sK_bit0")                                      # Slot 0
    tx_phy.set_x(6, tx="DIFF_J", ss="L3_1", dly=1)               # Slot 0..1
    tx_phy.insn(ss="L3_0", dly=3)                                # Slot 2..5
    tx_phy.jmp("sJ_check")                                       # Slot 6 -> Slot 7

    tx_phy.label("do_eop")                                       # Slot 9 (after last bit's 10th slot finishes!)
    tx_phy.insn()                                                # Slot 9 -> Slot 0
    tx_phy.insn(tx="SE0", dly=7)                                 # SE0 slots 0..7 (8)
    tx_phy.insn(tx="SE0", dly=7)                                 # SE0 slots 8..15 (8)
    tx_phy.insn(tx="SE0", dly=3)                                 # SE0 slots 16..19 (4) -> 20 slots = 80 clks SE0!
    tx_phy.insn(tx="DIFF_J", dly=7)                              # J slots 0..7 (8)
    tx_phy.insn(tx="DIFF_J", dly=1)                              # J slots 8..9 (2) -> 10 slots = 40 clks J!
    tx_phy.halt(tx="L2_0", oe="DIFF_HIZ")                        # Release D-/D+ Hi-Z + clear TX_ACTIVE!

    # --- Thread 2: USB Bit & Live HW CRC-16 Feeder (4 entry points: ACK, ZLP, 4B, 8B) ---
    # lane 0 -> uo[0] (raw bit), lane 1 -> uo[2] (EOP_REQ), lane_in[0] <- uo[1] (NEXT_BIT).
    feed = V02Asm()

    # Entry 1: tx_ack (16 bits SYNC+PID, no CRC)
    feed.label("tx_ack")
    feed.insn(tx="PULL", oe="L0_DRV", ss="L1_0")
    feed.insn(tx="TSR", crc="NONE")                              # Stage bit 0
    feed.rpt(body_len=3, count=15)
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="NONE")
    feed.wait("PIN_1", 0)                                        # Wait last bit consumed
    feed.wait("PIN_0", 0)
    feed.halt(ss="L1_1")                                         # Signal EOP_REQ=1 to T1!

    # Entry 2: tx_zlp (16b SYNC+PID + 0 data bits + live HW CRC0=0x0000)
    feed.label("tx_zlp")
    feed.insn(tx="PULL", oe="L0_DRV", ss="L1_0")
    feed.insn(tx="TSR", crc="NONE")
    feed.rpt(body_len=3, count=15)
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="NONE")
    # PID bit 15 is staged; init CRC0 = 0xFFFF and fire IRQ so BE pushes 0xFFFF^0xFFFF=0x0000!
    feed.insn(crc="INIT")
    feed.irq(host_irq=0)
    feed.jmp("emit_crc16")

    # Entry 3: tx_data_4b (16b SYNC+PID + 32b DATA w/ CRC_TX + live HW CRC0)
    feed.label("tx_data_4b")
    feed.set_y(30)                                               # 1 pre-loop bit + 31 loop bits = 32 bits!
    feed.jmp("tx_data_common")

    # Entry 4: tx_data_8b (16b SYNC+PID + 64b DATA w/ CRC_TX + live HW CRC0)
    feed.label("tx_data_8b")
    feed.set_y(62)                                               # 1 pre-loop bit + 63 loop bits = 64 bits!

    feed.label("tx_data_common")
    feed.insn(tx="PULL", oe="L0_DRV", ss="L1_0")
    feed.insn(tx="TSR", crc="NONE")                              # Stage SYNC[0]
    feed.rpt(body_len=3, count=15)                               # Remaining 15 SYNC+PID bits
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="NONE")
    # Wait for PID bit 15 consumed, init CRC0 = 0xFFFF, stage DATA bit 0
    feed.wait("PIN_1", 0, crc="INIT")
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="TX")                                # DATA bit 0 + CRC_TX (autopulls Word 1!)
    feed.label("data_bit_loop")
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="TX")                                # DATA bit k + CRC_TX
    feed.jnz_y("data_bit_loop")
    # Last DATA bit is staged and CRC0 has absorbed all N*8 DATA bits -> fire IRQ for BE!
    feed.irq(host_irq=0)

    feed.label("emit_crc16")
    feed.wait("PIN_1", 0)                                        # Wait last DATA/PID bit consumed
    feed.wait("PIN_0", 0)
    feed.insn(flow="PULL_WAIT")                                  # Pull live CRC-16 word from Byte-Engine!
    feed.insn(tx="TSR", crc="NONE")                              # Stage CRC16 bit 0
    feed.rpt(body_len=3, count=15)                               # Remaining 15 CRC16 bits
    feed.wait("PIN_1", 0)
    feed.wait("PIN_0", 0)
    feed.insn(tx="TSR", crc="NONE")
    feed.wait("PIN_1", 0)                                        # Wait CRC16 bit 15 consumed
    feed.wait("PIN_0", 0)
    feed.halt(ss="L1_1")                                         # Signal EOP_REQ=1 to T1!

    # --- Byte-Engine: Looping Live HW USB CRC-16 Feeder for T2 ---
    # Constants hoisted before loop so live CRC-16 lands >=12 clks before T1 samples bit 0!
    be_words, _ = byte_assemble(
        """
            li     r6, 0xFFFF
            ldi    r7, 0x41
        loop:
            waitev 0x40
            in     r3, T2_CTRL
            andi   r3, 0x40
            beq    loop
            in     r1, CRC0_VAL_LO
            xor    r1, r6
            out    r1, T2_TXDATA
            out    r7, T2_CTRL
            b      loop
        """,
        consts={
            "T2_CTRL": (2 << 5) | D.T_CTRL,
            "T2_TXDATA": (2 << 5) | D.T_TXDATA,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
        },
    )

    return rx_prog, tx_phy, feed, be_words


def build_can_multibyte_arb_retry_programs(
    n_hdr_data_bits: int,
    sram_buf_base: int,
    n_words: int,
    retry_cnt_addr: int = 0x0F0,
):
    """Build Multi-Byte CAN 2.0A TX (T0) with native open-drain RX_ARB_CHK + JF_ARB
    arbitration-loss detection, 11-bit IFS wait, and autonomous on-chip Byte-Engine
    + Ext 2 DMA retry & live HW CRC-15 feeder!

    Exact 15 slots/bit = 60.00 cycles = 1.000 Mbps on 4-slot wheel [0, 1, 2, 3].
    """
    tx = V02Asm()
    tx.label("tx_start")
    tx.insn(tx="PULL", oe="L0_DRV", crc="INIT")                  # Pull Word 0 (OD lane 0 drives 0 only)
    tx.set_y(n_hdr_data_bits - 2)                                # Exact remaining bits after SOF
    tx.set_x(4)                                                  # 4 more zeros before stuff '1'
    tx.insn(tx="TSR", crc="TX", dly=7)                           # SOF = dominant 0 (Slot 0..7)
    tx.jmp("p1_s0_chk", dly=4)                                   # Slot 8..12 -> Slot 13!

    # Phase 1: Header + Multi-Byte Data (5-bit stuffing + native RX_ARB_CHK on every recessive '1'!)
    tx.label("p1_s0_chk")                                        # Slot 13
    tx.jnz_x("p1_s0_norm")                                       # Slot 13
    tx.set_x(4)                                                  # Slot 14: stuff '1'
    tx.insn(tx="C1", crc="NONE", dly=7)                          # Slot 0..7
    tx.jmp("p1_s1_chk", dly=4)                                   # Slot 8..12 -> Slot 13

    tx.label("p1_s0_norm")                                       # Slot 14
    tx.jnz_y("p1_s0_emit")                                       # Slot 14
    # Final header/data bit (from state 0): commit IRQ at Slot 1; pull live CRC-15 at Slot 14 (cyc 56)!
    tx.insn(tx="TSR", crc="TX")                                  # Slot 0: emit final data bit
    tx.irq(host_irq=0)                                           # Slot 1: commit IRQ immediately
    tx.set_y(15, dly=6)                                          # Slot 2..8 (7 slots)
    tx.insn(dly=1)                                               # Slot 9..10 (2 slots)
    tx.jpin(1, 1, "p1_to_c1_rst")                                # Slot 11: lane_in[1] == CAN_TX
    tx.jmp("c0_enter")                                           # Slot 12 -> c0_enter (Slot 13)

    tx.label("p1_s0_emit")                                       # Slot 0
    tx.insn(tx="TSR", crc="TX", dly=1)                           # Slot 0..1 (2)
    tx.jpin(1, 1, "p1_s0_to_s1")                                 # Slot 2: if CAN_TX == 1 (recessive)
    tx.insn(dly=7)                                               # Slot 3..10 (8): dominant '0'
    tx.jmp("p1_s0_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13!

    tx.label("p1_s0_to_s1")                                      # Slot 3: drove recessive '1' -> arb check!
    tx.set_x(4, dly=5)                                           # Slot 3..8 (6): wait to 60% sample point
    tx.jflag("ARB", "arb_lost", rx="ARB_CHK", dly=1)             # Slot 9..10 (2): CAN_RX != CAN_TX -> arb_lost!
    tx.jmp("p1_s1_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13!

    tx.label("p1_s1_chk")                                        # Slot 13
    tx.jnz_x("p1_s1_norm")
    tx.set_x(4)                                                  # Slot 14: stuff '0'
    tx.insn(tx="C0", crc="NONE", dly=7)                          # Slot 0..7
    tx.jmp("p1_s0_chk", dly=4)                                   # Slot 8..12 -> Slot 13

    tx.label("p1_s1_norm")                                       # Slot 14
    tx.jnz_y("p1_s1_emit")
    tx.insn(tx="TSR", crc="TX")                                  # Slot 0: final data bit
    tx.irq(host_irq=0)                                           # Slot 1: commit IRQ immediately
    tx.set_y(15, dly=6)                                          # Slot 2..8 (7 slots)
    tx.insn(dly=1)                                               # Slot 9..10 (2 slots)
    tx.jpin(1, 0, "p1_to_c0_rst")                                # Slot 11
    tx.jmp("c1_enter")                                           # Slot 12 -> c1_enter (Slot 13)

    tx.label("p1_s1_emit")                                       # Slot 0
    tx.insn(tx="TSR", crc="TX", dly=1)                           # Slot 0..1 (2)
    tx.jpin(1, 0, "p1_s1_to_s0")                                 # Slot 2: if CAN_TX == 0 (dominant)
    tx.insn(dly=5)                                               # Slot 3..8 (6): stayed recessive '1' -> arb check!
    tx.jflag("ARB", "arb_lost", rx="ARB_CHK", dly=1)             # Slot 9..10 (2): CAN_RX != CAN_TX -> arb_lost!
    tx.jmp("p1_s1_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13!

    tx.label("p1_s1_to_s0")                                      # Slot 3: dominant '0'
    tx.set_x(4, dly=7)                                           # Slot 3..10 (8)
    tx.jmp("p1_s0_chk", dly=1)                                   # Slot 11..12 (2) -> Slot 13!

    # Phase 2: 15-bit Live HW CRC-15 (stuffed, CRC_NONE; first PULL deferred to Slot 14 = cycle 56!)
    tx.label("p1_to_c0_rst")
    tx.set_x(4)                                                  # Slot 12 -> falls into c0_enter (Slot 13)

    tx.label("c0_enter")                                         # Slot 13
    tx.jnz_x("c0_enter_pull")                                    # Slot 13 -> Slot 14
    tx.set_x(4)                                                  # Slot 14: stuff '1' before first CRC bit
    tx.insn(tx="C1", crc="NONE", dly=7)                          # Slot 0..7
    tx.insn(dly=3)                                               # Slot 8..11
    tx.jmp("c1_chk", tx="PULL")                                  # Slot 12: pull CRC-15 -> c1_chk (Slot 13)

    tx.label("c0_enter_pull")                                    # Slot 14 (cycle 56!)
    tx.jnz_y("c0_emit", tx="PULL")                               # Slot 14: pull live CRC-15 -> c0_emit (Slot 0)!

    tx.label("c0_chk")
    tx.jnz_x("c0_norm")
    tx.set_x(4)
    tx.insn(tx="C1", crc="NONE", dly=7)
    tx.jmp("c1_chk", dly=4)

    tx.label("c0_norm")
    tx.jnz_y("c0_emit")
    tx.jmp("can_tail_rest", tx="C1", dly=7)                      # CRC Delimiter = '1' (Slots 0..7)

    tx.label("c0_emit")
    tx.insn(tx="TSR", crc="NONE", dly=1)
    tx.jpin(1, 1, "c0_to_c1")
    tx.insn(dly=7)
    tx.jmp("c0_chk", dly=1)

    tx.label("c0_to_c1")
    tx.set_x(4, dly=7)
    tx.jmp("c1_chk", dly=1)

    tx.label("p1_to_c1_rst")
    tx.set_x(4)                                                  # Slot 12 -> falls into c1_enter (Slot 13)

    tx.label("c1_enter")                                         # Slot 13
    tx.jnz_x("c1_enter_pull")                                    # Slot 13 -> Slot 14
    tx.set_x(4)                                                  # Slot 14: stuff '0' before first CRC bit
    tx.insn(tx="C0", crc="NONE", dly=7)                          # Slot 0..7
    tx.insn(dly=3)                                               # Slot 8..11
    tx.jmp("c0_chk", tx="PULL")                                  # Slot 12: pull CRC-15 -> c0_chk (Slot 13)

    tx.label("c1_enter_pull")                                    # Slot 14 (cycle 56!)
    tx.jnz_y("c1_emit", tx="PULL")                               # Slot 14: pull live CRC-15 -> c1_emit (Slot 0)!

    tx.label("c1_chk")
    tx.jnz_x("c1_norm")
    tx.set_x(4)
    tx.insn(tx="C0", crc="NONE", dly=7)
    tx.jmp("c0_chk", dly=4)

    tx.label("c1_norm")
    tx.jnz_y("c1_emit")
    tx.jmp("can_tail_rest", tx="C1", dly=7)                      # CRC Delimiter = '1' (Slots 0..7)

    tx.label("c1_emit")
    tx.insn(tx="TSR", crc="NONE", dly=1)
    tx.jpin(1, 0, "c1_to_c0")
    tx.insn(dly=7)
    tx.jmp("c1_chk", dly=1)

    tx.label("c1_to_c0")
    tx.set_x(4, dly=7)
    tx.jmp("c0_chk", dly=1)

    # Phase 3: CRC Delim + ACK Slot (sample CAN_RX on lane_in[2]) + ACK Delim + 7x EOF
    tx.label("can_tail_rest")
    tx.insn(dly=6)                                               # Slot 8..14 -> 15 slots CRC Delim
    tx.insn(tx="C1", dly=7)                                      # ACK Slot 0..7 (recessive)
    tx.insn(rx="SAMP_L2", dly=6)                                 # ACK Slot 8..14: sample peer ACK
    tx.rpt(body_len=2, count=8, rx="PUSH")                       # Push ACK bit + emit ACK Delim + 7x EOF
    tx.insn(tx="C1", dly=7)
    tx.insn(dly=6)
    tx.halt(tx="C1")

    # Arbitration-Loss Handler: release bus Hi-Z, notify BE, flush FIFO, wait 11 recessive bits (IFS), RETRY!
    tx.label("arb_lost")
    tx.insn(tx="C1", oe="L0_HIZ")                                # Immediately release open-drain CAN_TX!
    tx.irq(host_irq=0)                                           # T0_YREG > 0 signals arb_lost to Byte-Engine!
    tx.insn(dly=7)                                               # Wait 32 clks for BE to halt DMA CH0
    tx.insn(dly=7)                                               # +32 clks
    tx.rpt(body_len=1, count=4)
    tx.insn(tx="PULL")                                           # Drain residual Attempt 1 words from TX FIFO
    # Wait for 11 consecutive recessive bits on CAN_RX (lane_in[0]): 7 EOF + 3 IFS + 1 idle = 660 clks
    tx.label("ifs_reset")
    tx.set_y(10)
    tx.label("ifs_loop")
    tx.jpin(0, 0, "ifs_reset", dly=7)                            # Check CAN_RX == 0 -> reset IFS wait
    tx.jpin(0, 0, "ifs_reset", dly=5)                            # Second half-bit check (total 15 slots/bit!)
    tx.jnz_y("ifs_loop")
    tx.jmp("tx_start")                                           # AUTOMATICALLY RETRY FULL MULTI-BYTE FRAME!

    tx.assemble()
    assert tx.labels["arb_lost"] >= 64 and tx.labels["p1_s1_norm"] < 64, (
        f"Expected arb_lost >= 64 and p1_s1_norm < 64, got {tx.labels['arb_lost']} / {tx.labels['p1_s1_norm']}"
    )

    # Byte-Engine: handles BOTH Arbitration-Loss DMA Re-Arm (T0 PC >= 64) AND Live HW CRC-15 (T0 PC < 64)!
    be_words, _ = byte_assemble(
        """
            li     r5, 0x8120           ; Base for EXT2_DMA CSRs (+3 CTRL, +4 BASE, +5 LEN)
            li     r6, RETRY_ADDR       ; SRAM #3 address for retry counter
            ldi    r7, 0
            st     r7, [r6]
        loop:
            waitev 0x40
            in     r3, T0_CTRL          ; [14]=r_pc[6] (arb_lost), [6]=t_irq[0]
            shli   r3, 1                ; [15]=arb_lost (fn flag!), [7]=t_irq[0]
            bmi    check_arb
            andi   r3, 0x80             ; Guard against dma_done_irq (t_irq == 0)
            beq    loop

            ; --- Live HW CRC-15 Feeder (lands ~41 clks < 48-clk Slot 12 PULL!) ---
            in     r1, CRC0_VAL_LO
            shli   r1, 1                ; Left-align 15-bit CRC into [15:1] for 16-bit MSB-first TSR
            out    r1, T0_TXDATA
            ldi    r3, 0x41             ; Keep T0 running + W1C IRQ
            out    r3, T0_CTRL
            b      loop

        check_arb:
            andi   r3, 0x80             ; Guard against dma_done_irq while T0 is in ifs_loop
            beq    loop
        handle_arb_lost:
            ; 1. Stop DMA CH0 immediately so T0 can cleanly flush its TX FIFO
            ldi    r1, 2                ; stop=1
            st     r1, [r5 + 3]         ; EXT2_DMA_CTRL
            ldi    r3, 0x41             ; Keep T0 running + W1C IRQ
            out    r3, T0_CTRL
            ; 2. Wait ~160 cycles while T0 executes its 4-word FIFO flush
            ldi    r2, 24
        dly_loop:
            addi   r2, r2, -1
            bne    dly_loop
            ; 3. Re-arm DMA CH0 to stream fresh multi-byte frame from SRAM #3 for automatic retry!
            li     r1, BUF_BASE
            st     r1, [r5 + 4]         ; EXT2_DMA_BASE
            li     r1, N_WORDS
            st     r1, [r5 + 5]         ; EXT2_DMA_LEN
            ldi    r1, 1                ; start=1, dir=0 (SRAM->TX), tid=0, sram3
            st     r1, [r5 + 3]         ; EXT2_DMA_CTRL
            ; 4. Increment on-chip retry counter
            addi   r7, r7, 1
            st     r7, [r6]
            b      loop
        """,
        consts={
            "T0_CTRL": D.T_CTRL,
            "T0_TXDATA": D.T_TXDATA,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "BUF_BASE": sram_buf_base,
            "N_WORDS": n_words,
            "RETRY_ADDR": retry_cnt_addr,
        },
    )

    return tx, be_words


# =============================================================================
# Live Cocotb RTL Scenarios (executed inside iverilog/vvp when PEERS_COCOTB=1)
# =============================================================================
if os.environ.get("PEERS_COCOTB") == "1":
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

        async def _xfer_byte(self, tx: int) -> int:
            rx = 0
            for i in range(7, -1, -1):
                self._set(MOSI, (tx >> i) & 1)
                await ClockCycles(self.dut.clk, self.half)
                self._set(SCK, 1)
                await ClockCycles(self.dut.clk, self.half)
                rx = (rx << 1) | ((int(self.dut.uo_out.value) >> MISO) & 1)
                self._set(SCK, 0)
            return rx

        async def _cs_low(self):
            self._set(SCK, 0)
            self._set(CSN, 0)
            await ClockCycles(self.dut.clk, self.half)

        async def _cs_high(self):
            await ClockCycles(self.dut.clk, self.half)
            self._set(CSN, 1)
            await ClockCycles(self.dut.clk, self.half * 2)

        async def write(self, addr: int, words):
            if isinstance(words, int):
                words = [words]
            await self._cs_low()
            await self._xfer_byte(0x02)
            await self._xfer_byte((addr >> 8) & 0xFF)
            await self._xfer_byte(addr & 0xFF)
            for w in words:
                await self._xfer_byte((w >> 8) & 0xFF)
                await self._xfer_byte(w & 0xFF)
            await self._cs_high()

        async def read(self, addr: int, n: int = 1):
            await self._cs_low()
            await self._xfer_byte(0x03)
            await self._xfer_byte((addr >> 8) & 0xFF)
            await self._xfer_byte(addr & 0xFF)
            await self._xfer_byte(0x00)
            out = []
            for _ in range(n):
                hi = await self._xfer_byte(0x00)
                lo = await self._xfer_byte(0x00)
                out.append((hi << 8) | lo)
            await self._cs_high()
            return out[0] if n == 1 else out

        async def set_wheel(self, slots):
            tdm_cfg, w0, w1 = D.pack_wheel(slots)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        async def load_program(self, tid: int, asm_obj: V02Asm):
            await self.write(D.code_addr_lo(tid, 0), asm_obj.to_u16_words())

    async def init_dut(dut, wpd: int = 0) -> V02Host:
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        dut.ena.value = 1
        dut.rst_n.value = 0
        dut.uio_ext_low.value = 0
        dut.uio_ext_oe.value = 0
        dut.uio_ext_val.value = 0
        dut.uio_ext_wpd.value = wpd
        host = V02Host(dut, half=3)
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)
        return host

    # -------------------------------------------------------------------------
    # Session 1: Full Enumerating USB 1.1 Low-Speed HID Device Session
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def sim_usb_hid_enum(dut):
        """Multi-stage USB 1.1 LS Enumeration (GET_DESCRIPTOR + SET_ADDRESS(5) + HID Mouse IN)."""
        # USB LS idle bus: 1.5k pull-up on D- (uio[0]=1), 15k pull-down on D+ (uio[1]=0),
        # and weak pull-down on internal TX_ACTIVE marker (uio[2]=0 when T1 idle)
        host = await init_dut(dut, wpd=(1 << 1) | (1 << 2))
        await host.set_wheel([0, 1, 2, 3])

        rx_prog, tx_phy, feed, be_words = build_usb_device_programs(dm_pin=0, dp_pin=1, tx_act_pin=2)

        # Load programs & Byte-Engine CRC0 feeder
        await host.load_program(0, rx_prog)
        await host.load_program(1, tx_phy)
        await host.load_program(2, feed)
        await host.write(D.BE_SRAM_BASE + 0x000, be_words)

        # Configure Thread 0 (USB RX): 8-bit LSB-first autopush=1, trap on CLC0 (SE0)
        t0_shift = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)
        await host.write(D.thr_csr(0, D.T_PC_CFG), (rx_prog.labels["se0_trap"] << 8) | 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
        await host.write(D.thr_csr(0, D.T_LANECFG), 0x1 << 12)  # trap on CLC0
        await host.write(D.thr_csr(0, D.T_LANEIN0), (1 << 8) | 0)  # lane0=D-, lane1=D+

        # Configure Thread 1 (USB TX PHY): idle Hi-Z on D-/D+ (oe[1:0]=00), L2=0 (TX_ACTIVE=0), L3=0 (NEXT_BIT)
        t1_lanecfg = (0xC << 8) | (0x1 << 4) | 0x0
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_DIV), 0)
        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8))
        await host.write(D.thr_csr(1, D.T_LANECFG), t1_lanecfg)
        await host.write(D.thr_csr(1, D.T_LANEIN0), (1 << 8) | 0)
        await host.write(D.thr_csr(1, D.T_LANEIN1), (10 << 8) | 8)  # lane2=uo[0](bit), lane3=uo[2](eop_req)

        # Configure Thread 2 (USB Bit/CRC16 Feeder): 16-bit TX LSB-first autopull=1
        t2_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)
        t2_lanecfg = (0x3 << 8) | (0x0 << 4) | 0x0  # lane0=raw_bit, lane1=eop_req (init 0), both OE=1
        await host.write(D.thr_csr(2, D.T_DIV), 0)
        await host.write(D.thr_csr(2, D.T_SHIFT), t2_shift)
        await host.write(D.thr_csr(2, D.T_LANECFG), t2_lanecfg)
        await host.write(D.thr_csr(2, D.T_LANEIN0), 9)  # lane0=uo[1](NEXT_BIT)

        # Pin Crossbar:
        #   uio[0] = D- (T1 lane 0), uio[1] = D+ (T1 lane 1), uio[2] = TX_ACTIVE (T1 lane 2)
        #   uo[0] (pin 8)  = raw bit (T2 lane 0 -> T1 lane_in[2])
        #   uo[1] (pin 9)  = NEXT_BIT (T1 lane 3 -> T2 lane_in[0])
        #   uo[2] (pin 10) = EOP_REQ (T2 lane 1 -> T1 lane_in[3])
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 1, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 1, 1))
        await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 1, 2))
        await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 2, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 9), D.pinsel_val(1, 1, 3))
        await host.write(D.csr_addr(D.PINSEL_BASE + 10), D.pinsel_val(1, 2, 1))

        # Pin-CLC0: USB_SE0 = (D-==0) & (D+==0) & (TX_ACTIVE==0), sustain=4 clks
        se0_lut = D.make_lut4(lambda dm, dp, tx_act, _c: (dm == 0) and (dp == 0) and (tx_act == 0))
        clc0_in = (D.CLC_UIO0 << 0) | (D.CLC_UIO1 << 4) | (D.CLC_UIO2 << 8) | (D.CLC_CONST1 << 12)
        await host.write(D.clc_csr(0, 0), se0_lut)
        await host.write(D.clc_csr(0, 1), clc0_in)
        await host.write(D.clc_csr(0, 2), 1 | (4 << 1))

        # CRC0: USB CRC-16 tapping T2 TX; CRC1: USB CRC-16 tapping T0 RX
        crc0_cfg = 15 | (1 << 5) | (1 << 6) | (2 << 7) | (0 << 9)
        crc1_cfg = 15 | (1 << 5) | (1 << 6) | (0 << 7) | (1 << 9)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), crc0_cfg)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0xA001, 0x0000, 0xFFFF, 0x0000])
        await host.write(D.csr_addr(D.CRC1_BASE + 0), crc1_cfg)
        await host.write(D.csr_addr(D.CRC1_BASE + 1), [0xA001, 0x0000, 0xFFFF, 0x0000])

        # Start Byte-Engine CRC0 feeder loop (stays active across all USB transfers)
        await host.write(D.csr_addr(D.G_CTRL), (1 << 8))
        await ClockCycles(dut.clk, 12)

        async def host_send_and_braavos_rx(pkt_bytes: bytes, check_crc16: bool = False) -> bytes:
            """Host drives USB 1.1 LS packet on D-/D+; BRAAVOS T0 + DMA CH1 + CRC1 receive it."""
            rx_buf = 0x100
            # Arm Ext 2 DMA CH1: DIR=1 (T0 RX FIFO -> SRAM #3 @ 0x100), len=len(pkt_bytes)
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), 1 << 1)  # stop
            await host.write(D.csr_addr(D.EXT2_DMA1_BASE), rx_buf)
            await host.write(D.csr_addr(D.EXT2_DMA1_LEN), len(pkt_bytes))
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (0 << 3))
            # Start T0 USB RX
            await host.write(D.csr_addr(D.G_CTRL), 0x0001)
            await ClockCycles(dut.clk, 12)

            # Host drives 1-bit idle J, NRZI stuffed bits, 2-bit SE0, 1-bit J, then Hi-Z
            dm_bits = usb_nrzi_stuff_dm_bits(pkt_bytes)
            dut.uio_ext_oe.value = 0x3
            dut.uio_ext_val.value = 0x1  # J
            await ClockCycles(dut.clk, 40)
            for dm in dm_bits:
                dut.uio_ext_val.value = (dm << 0) | ((1 - dm) << 1)
                await ClockCycles(dut.clk, 40)
            dut.uio_ext_val.value = 0x0  # 2-bit SE0 EOP
            await ClockCycles(dut.clk, 80)
            dut.uio_ext_val.value = 0x1  # 1-bit trailing J
            await ClockCycles(dut.clk, 40)
            dut.uio_ext_oe.value = 0x0   # Release bus to Hi-Z!

            # Wait for T0 SE0 trap halt & DMA CH1 drain
            for _ in range(400):
                await RisingEdge(dut.clk)
                if (int(dut.user_project.t_running.value) & 0x1) == 0:
                    break
            await ClockCycles(dut.clk, 20)
            assert (int(dut.user_project.t_running.value) & 0x1) == 0, "USB RX T0 did not trap on SE0"
            d1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            got_cnt = d1_stat & 0x3FF
            assert got_cnt == len(pkt_bytes), f"USB RX DMA got {got_cnt} bytes, expected {len(pkt_bytes)}"
            got_words = await host.read(D.BE_SRAM_BASE + rx_buf, len(pkt_bytes))
            if isinstance(got_words, int):
                got_words = [got_words]
            got_bytes = bytes(w & 0xFF for w in got_words)
            assert got_bytes == pkt_bytes, f"USB RX mismatch: got {got_bytes.hex()} != exp {pkt_bytes.hex()}"
            if check_crc16:
                res = await host.read(D.csr_addr(D.CRC1_BASE + 5))
                assert res == 0xB001, f"USB RX live HW CRC1 residue 0x{res:04X} != 0xB001"
            return got_bytes

        async def braavos_tx_packet(entry_label: str, pid: int, payload: bytes = b""):
            """BRAAVOS T1+T2+CRC0+BE transmit ACK / ZLP / 4B / 8B USB 1.1 LS packet."""
            assert len(payload) in (0, 4, 8)
            tx_buf = 0x080
            words = [(pid << 8) | USB_SYNC]
            for i in range(0, len(payload), 2):
                words.append(payload[i] | (payload[i + 1] << 8))
            await host.write(D.BE_SRAM_BASE + tx_buf, words)

            # Set T2 start PC to the selected entry label
            await host.write(D.thr_csr(2, D.T_PC_CFG), feed.labels[entry_label])
            # Arm Ext 2 DMA CH0: DIR=0 (SRAM #3 -> T2 TX FIFO), tid=2
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), tx_buf)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(words))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (2 << 3))
            await ClockCycles(dut.clk, 12)  # Pre-fill T2 TX FIFO

            # Start T1 (TX PHY) + T2 (Feeder) simultaneously
            await host.write(D.csr_addr(D.G_CTRL), (1 << 1) | (1 << 2))
            for _ in range(8000):
                await RisingEdge(dut.clk)
                if (int(dut.user_project.t_running.value) & 0x6) == 0:
                    await ClockCycles(dut.clk, 60)
                    break
            assert (int(dut.user_project.t_running.value) & 0x6) == 0, f"USB TX {entry_label} timed out"
            if entry_label != "tx_ack":
                got_crc0 = (await host.read(D.csr_addr(D.CRC0_BASE + 5))) ^ 0xFFFF
                exp_crc0 = P.usb_crc16(payload)
                assert got_crc0 == exp_crc0, f"USB TX HW CRC0 0x{got_crc0:04X} != exp 0x{exp_crc0:04X}"

        # === Transfer 1: Control Read GET_DESCRIPTOR (Device, 8 bytes) @ addr=0, ep=0 ===
        tok_setup_0 = await host_send_and_braavos_rx(build_usb_token_bytes(USB_PID_SETUP, 0, 0))
        assert tok_setup_0[1] == USB_PID_SETUP
        rx_setup_data = await host_send_and_braavos_rx(
            build_usb_data_bytes(USB_PID_DATA0, USB_SETUP_GET_DEV_DESC), check_crc16=True
        )
        assert rx_setup_data[2:10] == USB_SETUP_GET_DEV_DESC
        await braavos_tx_packet("tx_ack", USB_PID_ACK)

        tok_in_0 = await host_send_and_braavos_rx(build_usb_token_bytes(USB_PID_IN, 0, 0))
        assert tok_in_0[1] == USB_PID_IN
        await braavos_tx_packet("tx_data_8b", USB_PID_DATA1, USB_DEV_DESC_8B)
        rx_host_ack1 = await host_send_and_braavos_rx(bytes([USB_SYNC, USB_PID_ACK]))
        assert rx_host_ack1[1] == USB_PID_ACK

        tok_out_0 = await host_send_and_braavos_rx(build_usb_token_bytes(USB_PID_OUT, 0, 0))
        assert tok_out_0[1] == USB_PID_OUT
        await host_send_and_braavos_rx(build_usb_data_bytes(USB_PID_DATA1, b""), check_crc16=True)
        await braavos_tx_packet("tx_ack", USB_PID_ACK)

        # === Transfer 2: Control Write SET_ADDRESS (addr=5) @ addr=0, ep=0 ===
        await host_send_and_braavos_rx(build_usb_token_bytes(USB_PID_SETUP, 0, 0))
        rx_set_addr = await host_send_and_braavos_rx(
            build_usb_data_bytes(USB_PID_DATA0, USB_SETUP_SET_ADDR), check_crc16=True
        )
        new_addr = rx_set_addr[4]  # wValue low byte = 5
        assert new_addr == USB_TARGET_ADDR
        await braavos_tx_packet("tx_ack", USB_PID_ACK)

        await host_send_and_braavos_rx(build_usb_token_bytes(USB_PID_IN, 0, 0))
        await braavos_tx_packet("tx_zlp", USB_PID_DATA1, b"")
        await host_send_and_braavos_rx(bytes([USB_SYNC, USB_PID_ACK]))

        # === Transfer 3: HID Interrupt IN Mouse Report @ new enumerated addr=5, ep=1 ===
        tok_hid_in = await host_send_and_braavos_rx(build_usb_token_bytes(USB_PID_IN, new_addr, USB_HID_EP))
        tok_w16 = tok_hid_in[2] | (tok_hid_in[3] << 8)
        assert (tok_w16 & 0x7F) == new_addr and ((tok_w16 >> 7) & 0xF) == USB_HID_EP
        await braavos_tx_packet("tx_data_4b", USB_PID_DATA0, USB_HID_MOUSE_REPORT)
        await host_send_and_braavos_rx(bytes([USB_SYNC, USB_PID_ACK]))
        await ClockCycles(dut.clk, 120)

    # -------------------------------------------------------------------------
    # Session 2: Full 10BASE-T Ethernet ARP + ICMP Ping Responder Station
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def sim_eth_arp_icmp(dut):
        """Peer sends IEEE 802.3 NLPs + 64B ARP Request + 74B ICMP Echo Request into HW DPLL0;
        BRAAVOS ignores NLPs, verifies both frames, and transmits 64B ARP Reply + 74B ICMP Echo Reply."""
        host = await init_dut(dut)
        await host.set_wheel([0, 1, 2])  # Exact 3 clks/half-bit = 6 clks/bit = 10.000 Mbps!

        # Hold RX differential pair (uio[4]=RD+, uio[5]=RD-) idle (0, 0)
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)
        dut.uio_ext_val.value = 0

        # Thread 0: 10BASE-T Manchester TX + IEEE 802.3 TP_IDL + clean EOF Hi-Z
        tx_prog = V02Asm()
        tx_prog.insn(tx="PULL")
        tx_prog.label("bit_loop")
        tx_prog.insn(tx="DIFF_PEEK", oe="DIFF_DRV")
        tx_prog.jflag("TSR_HAS", "bit_loop", tx="DIFF_SHIFT")
        tx_prog.insn(tx="DIFF_J", dly=5)          # IEEE 802.3 TP_IDL (18 clks = 300 ns positive diff!)
        tx_prog.halt(tx="IDLE_DIFF")              # Clean EOF Hi-Z
        await host.load_program(0, tx_prog)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0)

        # Thread 1: 10BASE-T HW DPLL0 RX with on-chip NLP rejection (discards <3-bit link pulses!)
        rx_prog = assemble("""
        rx_idle:
            insn rx=CLR crc=INIT
            wait_dpll 0, 0 rx=SAMP_L0         ; Bit 0 (blocks until DPLL bit available, ignores stale EOF)
            wait_dpll 0, 1 rx=SAMP_L0         ; Bit 1 (or EOF on 1-bit NLP!)
            jflag EOF rx_idle                 ; Reject 1-bit NLP cleanly (0 words pushed to RX FIFO!)
            wait_dpll 0, 1 rx=SAMP_L0         ; Bit 2 (or EOF on 2-bit glitch/NLP!)
            jflag EOF rx_idle                 ; Reject 2-bit NLP cleanly!
            rpt 1, 13                         ; Bits 3..15 -> complete Word 0 (0x5555 preamble) -> autopush!
            wait_dpll 0, 1 rx=SAMP_L0
            jflag EOF rx_idle
        word_loop:
            rpt 1, 16
            wait_dpll 0, 1 rx=SAMP_L0 crc=RX
            jflag NOT_EOF word_loop
            halt
        """)
        await host.load_program(1, rx_prog)
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_DIV), 0)
        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL0_BIT)

        # Route TX pair: uio[0]=TD+, uio[1]=TD-
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

        # Configure DPLL0: 10 Mbps Manchester + diff_en + START_CARRIER on RD+=uio[4], RD-=uio[5]
        await host.write(D.dpll_csr(0, 1), 10923)  # 65536 * 10M / 60M
        await host.write(D.dpll_csr(0, 2), (4 << 0) | (5 << 4) | (4 << 8))
        dpll_ctrl = (1 << 0) | (1 << 1) | (1 << 2) | (D.DPLL_START_CARRIER << 3) | (0 << 5) | (1 << 7) | (2 << 8)

        async def peer_send_nlp(count: int = 1):
            """Drive IEEE 802.3 Normal Link Pulses (100 ns = 6 clks positive diff RD+=1, RD-=0)."""
            for _ in range(count):
                dut.uio_ext_val.value = 1 << 4   # RD+=1, RD-=0 (100 ns NLP)
                await ClockCycles(dut.clk, 6)
                dut.uio_ext_val.value = 0        # Idle (0, 0)
                await ClockCycles(dut.clk, 48)

        async def peer_send_manchester_frame(wire_bytes: bytes):
            """Drive IEEE 802.3 10BASE-T Manchester frame on RD+/RD- + TP_IDL + idle."""
            bits = [(b >> i) & 1 for b in wire_bytes for i in range(8)]
            for b in bits:
                # Half-bit 1: RD+=~b, RD-=b (3 clks = 50 ns)
                p1, n1 = 1 - b, b
                dut.uio_ext_val.value = (p1 << 4) | (n1 << 5)
                await ClockCycles(dut.clk, 3)
                # Half-bit 2: RD+=b, RD-=~b (3 clks = 50 ns)
                p2, n2 = b, 1 - b
                dut.uio_ext_val.value = (p2 << 4) | (n2 << 5)
                await ClockCycles(dut.clk, 3)
            # TP_IDL (18 clks positive diff) then idle (0, 0)
            dut.uio_ext_val.value = 1 << 4
            await ClockCycles(dut.clk, 18)
            dut.uio_ext_val.value = 0
            await ClockCycles(dut.clk, 60)

        async def rx_frame_after_nlps(wire_bytes: bytes, n_nlps: int) -> bytes:
            rx_buf = 0x100
            n_words = len(wire_bytes) // 2
            # Reset & enable DPLL0 cleanly
            await host.write(D.dpll_csr(0, 0), dpll_ctrl | (1 << 11))
            await host.write(D.dpll_csr(0, 0), dpll_ctrl)
            # Arm Ext 2 DMA CH1: DIR=1 (T1 RX FIFO -> SRAM #3 @ 0x100)
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), 1 << 1)
            await host.write(D.csr_addr(D.EXT2_DMA1_BASE), rx_buf)
            await host.write(D.csr_addr(D.EXT2_DMA1_LEN), n_words)
            await host.write(D.csr_addr(D.EXT2_DMA1_CTRL), (1 << 0) | (1 << 2) | (1 << 3))
            # Start Thread 1 DPLL RX
            await host.write(D.csr_addr(D.G_CTRL), 1 << 1)
            await ClockCycles(dut.clk, 12)

            # Peer sends NLPs FIRST — verify T1 stays running & 0 words DMA'd!
            await peer_send_nlp(n_nlps)
            d1_mid = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            assert (d1_mid & 0x3FF) == 0, f"NLPs caused spurious RX DMA words: STAT=0x{d1_mid:04X}"
            assert (int(dut.user_project.t_running.value) & 0x2) != 0, "NLPs prematurely halted T1 RX!"

            # Peer now sends the real 10BASE-T Ethernet frame
            await peer_send_manchester_frame(wire_bytes)
            for _ in range(400):
                await RisingEdge(dut.clk)
                if (int(dut.user_project.t_running.value) & 0x2) == 0:
                    break
            await ClockCycles(dut.clk, 30)
            assert (int(dut.user_project.t_running.value) & 0x2) == 0, "10BASE-T RX T1 did not halt on EOF"
            d1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
            assert (d1_stat & 0x3FF) == n_words, f"10BASE-T RX DMA got {d1_stat & 0x3FF} words, exp {n_words}"
            dpll_st = await host.read(D.dpll_csr(0, 4))
            assert (dpll_st & (1 << 1)) != 0 and (dpll_st & (1 << 3)) == 0, f"DPLL0 bad stat 0x{dpll_st:04X}"

            got_words = await host.read(D.BE_SRAM_BASE + rx_buf, n_words)
            got_wire = b"".join(struct.pack("<H", w) for w in got_words)
            assert got_wire[:8] == bytes([0x55] * 7 + [0xD5]), f"Bad RX preamble/SFD: {got_wire[:8].hex()}"
            eth_frame = got_wire[8:]
            # Verify IEEE 802.3 CRC-32 FCS of received Ethernet frame
            rx_fcs = int.from_bytes(eth_frame[-4:], "little")
            calc_fcs = zlib.crc32(eth_frame[:-4]) & 0xFFFFFFFF
            assert rx_fcs == calc_fcs, f"RX Ethernet FCS mismatch: 0x{rx_fcs:08X} != 0x{calc_fcs:08X}"
            return eth_frame

        async def tx_manchester_frame(wire_bytes: bytes):
            tx_buf = 0x000
            words = [wire_bytes[2 * i] | (wire_bytes[2 * i + 1] << 8) for i in range(len(wire_bytes) // 2)]
            await host.write(D.BE_SRAM_BASE + tx_buf, words)
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), tx_buf)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(words))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (0 << 3))
            await ClockCycles(dut.clk, 12)
            await host.write(D.csr_addr(D.G_CTRL), 1 << 0)
            for _ in range(5500):
                await RisingEdge(dut.clk)
                if (int(dut.user_project.t_running.value) & 0x1) == 0:
                    await ClockCycles(dut.clk, 60)
                    break
            assert (int(dut.user_project.t_running.value) & 0x1) == 0, "10BASE-T TX T0 did not complete"
            d0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
            assert (d0_stat & (1 << 14)) != 0 and (d0_stat & 0x3FF) == len(words), f"TX DMA stat=0x{d0_stat:04X}"

        # Stage 1: 3x NLPs + 64-byte ARP Request -> BRAAVOS 64-byte ARP Reply
        arp_req_wire, arp_req_frame, _ = build_arp_request()
        rx_arp_frame = await rx_frame_after_nlps(arp_req_wire, n_nlps=3)
        assert rx_arp_frame == arp_req_frame
        arp_rep_wire, _, _ = build_arp_reply_from_request(rx_arp_frame)
        await tx_manchester_frame(arp_rep_wire)

        # Inter-frame gap (>= 96 bits = 576 clks)
        await ClockCycles(dut.clk, 600)

        # Stage 2: 2x NLPs + 74-byte ICMP Echo Request -> BRAAVOS 74-byte ICMP Echo Reply
        icmp_req_wire, icmp_req_frame, _ = build_icmp_echo_request()
        rx_icmp_frame = await rx_frame_after_nlps(icmp_req_wire, n_nlps=2)
        assert rx_icmp_frame == icmp_req_frame
        icmp_rep_wire, _, _ = build_icmp_echo_reply_from_request(rx_icmp_frame)
        await tx_manchester_frame(icmp_rep_wire)
        await ClockCycles(dut.clk, 120)

    # -------------------------------------------------------------------------
    # Session 3: Multi-Byte CAN 2.0A ECU (DLC=4 & DLC=8) + Arb Loss + Auto Retry
    # -------------------------------------------------------------------------
    @cocotb.test()
    async def sim_can_arb_retry(dut):
        """Multi-byte CAN 2.0A (DLC=4 AND DLC=8) with simultaneous peer arbitration loss
        (0x321 vs 0x105) via hardware RX_ARB_CHK + JF_ARB and 100% autonomous on-chip retry."""
        host = await init_dut(dut)
        await host.set_wheel([0, 1, 2, 3])  # Exact 15 slots/bit = 60 clks = 1.000 Mbps!

        # External CAN transceiver drives CAN_RX (uio[1]) = wired-AND(CAN_TX uio_in[0], peer_tx)
        dut.uio_ext_oe.value = 1 << 1
        dut.uio_ext_val.value = 1 << 1

        # Configure CRC0: CAN 2.0A CRC-15 (width=15 -> wm1=14, reflect=0, poly=0x4599, init=0) tapping T0 TX
        crc0_cfg = 14 | (0 << 5) | (1 << 6) | (0 << 7) | (0 << 9)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), crc0_cfg)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0x4599, 0x0000, 0x0000, 0x0000])

        # Route uio[0] = CAN_TX (T0 lane 0, hardware open-drain!)
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))

        # T0 config: 16-bit MSB-first TX autopull=1, 1-bit RX (ACK slot), lane 0 hardware open-drain!
        t0_shift = (15 << 0) | (0 << 4) | (0 << 8) | (1 << 9)
        t0_lanecfg = (0x1 << 8) | (0x1 << 4) | 0x1  # od_mask=1, init_out=1 (recessive), init_oe=1
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), t0_shift)
        await host.write(D.thr_csr(0, D.T_LANECFG), t0_lanecfg)
        # lane_in[0] = CAN_RX (uio[1]) for RX_ARB_CHK & IFS monitor!
        # lane_in[1] = CAN_TX (uio[0]) for own-state polarity check!
        # lane_in[2] = CAN_RX (uio[1]) for ACK slot sampling!
        await host.write(D.thr_csr(0, D.T_LANEIN0), (0 << 8) | 1)
        await host.write(D.thr_csr(0, D.T_LANEIN1), 1)

        async def run_arb_retry_stage(peer_data: bytes, braavos_data: bytes):
            sram_buf = 0x080
            retry_addr = 0x0F0
            b_words, b_bits, b_crc15, b_wire = pack_can20a_multibyte(CAN_BRAAVOS_ID, braavos_data)
            _, _, p_crc15, p_wire = pack_can20a_multibyte(CAN_PEER_ID, peer_data)
            # In peer's frame, ACK slot is at index len(p_wire) - 9 (before ACK Delim + 7 EOF)
            p_ack_idx = len(p_wire) - 9
            b_ack_idx = len(b_wire) - 9

            tx_asm, be_words = build_can_multibyte_arb_retry_programs(
                n_hdr_data_bits=len(b_bits),
                sram_buf_base=sram_buf,
                n_words=len(b_words),
                retry_cnt_addr=retry_addr,
            )

            # Stop BE & T0, reset BE PC, load programs & multi-byte frame into SRAM #3
            await host.write(D.csr_addr(D.G_CTRL), (1 << 4) | (1 << 9) | (1 << 10))
            await host.load_program(0, tx_asm)
            await host.write(D.BE_SRAM_BASE + 0x000, be_words)
            await host.write(D.BE_SRAM_BASE + sram_buf, b_words)

            # Arm Ext 2 DMA CH0: SRAM #3 [sram_buf..] -> T0 TX FIFO
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), 1 << 1)
            await host.write(D.csr_addr(D.EXT2_DMA_BASE), sram_buf)
            await host.write(D.csr_addr(D.EXT2_DMA_LEN), len(b_words))
            await host.write(D.csr_addr(D.EXT2_DMA_CTRL), (1 << 0) | (0 << 2) | (0 << 3))
            await ClockCycles(dut.clk, 12)

            async def can_bus_peer():
                # Wait for BRAAVOS T0 to start and drive SOF dominant 0 on CAN_TX!
                while (int(dut.user_project.t_running.value) & 0x1) == 0:
                    await RisingEdge(dut.clk)

                # Phase A: Simultaneous transmission of Peer 0x105 (wins arbitration on ID[9]!)
                # Wait until BRAAVOS asserts SOF (CAN_TX == 0) so both start SOF on the EXACT cycle!
                while True:
                    oe0 = int(dut.uio_oe.value) & 1
                    out0 = int(dut.uio_out.value) & 1
                    tx_wire = 0 if (oe0 and out0 == 0) else 1
                    if tx_wire == 0:
                        break
                    dut.uio_ext_val.value = 1 << 1
                    await RisingEdge(dut.clk)

                # Drive Peer's full 0x105 frame (with ACK driven dominant 0 during ACK slot)
                for bit_i, p_bit in enumerate(p_wire):
                    # Peer drives p_bit; another bus node ACKs peer's frame in p_ack_idx
                    bus_peer = 0 if bit_i == p_ack_idx else p_bit
                    for _ in range(60):
                        oe0 = int(dut.uio_oe.value) & 1
                        out0 = int(dut.uio_out.value) & 1
                        tx_wire = 0 if (oe0 and out0 == 0) else 1
                        dut.uio_ext_val.value = (tx_wire & bus_peer) << 1
                        await RisingEdge(dut.clk)

                # Phase B: Peer releases bus recessive (1); wait for BRAAVOS automatic retry SOF!
                started_retry = False
                bit_cyc = 0
                bit_idx = 0
                for _ in range(18000):
                    oe0 = int(dut.uio_oe.value) & 1
                    out0 = int(dut.uio_out.value) & 1
                    tx_wire = 0 if (oe0 and out0 == 0) else 1
                    if not started_retry and tx_wire == 0:
                        started_retry = True
                        bit_cyc = 0
                        bit_idx = 0
                    peer_tx = 1
                    if started_retry:
                        if bit_idx == b_ack_idx:
                            peer_tx = 0  # Peer ACKs BRAAVOS's retried 0x321 frame!
                        bit_cyc += 1
                        if bit_cyc == 60:
                            bit_cyc = 0
                            bit_idx += 1
                    dut.uio_ext_val.value = (tx_wire & peer_tx) << 1
                    await RisingEdge(dut.clk)
                    if started_retry and (int(dut.user_project.t_running.value) & 0x1) == 0:
                        for _ in range(600):
                            dut.uio_ext_val.value = 1 << 1
                            await RisingEdge(dut.clk)
                        break
                assert started_retry, f"BRAAVOS did not automatically retry DLC={len(braavos_data)} frame!"

            ptask = cocotb.start_soon(can_bus_peer())
            await host.write(D.csr_addr(D.G_CTRL), 0x0001 | (1 << 8))  # Launch T0 + BE!
            await ptask

            got_crc0 = await host.read(D.csr_addr(D.CRC0_BASE + 5))
            assert got_crc0 == b_crc15, f"CAN DLC={len(braavos_data)} HW CRC0 0x{got_crc0:04X} != 0x{b_crc15:04X}"
            retries = await host.read(D.BE_SRAM_BASE + retry_addr)
            assert retries == 1, f"Expected exactly 1 autonomous arb-loss retry, got {retries}"
            ack_word = await host.read(D.thr_csr(0, D.T_RXDATA))
            assert (ack_word & 1) == 0, f"Expected dominant ACK (0) on retried frame, got {ack_word}"

        # Stage A: DLC=4 (Peer 0x105 wins -> BRAAVOS 0x321 auto-retries 4-byte frame!)
        await run_arb_retry_stage(CAN_PEER_DATA_4, CAN_BRAAVOS_DATA_4)
        # Idle gap between Stage A and Stage B
        await ClockCycles(dut.clk, 600)
        # Stage B: DLC=8 (Peer 0x105 wins -> BRAAVOS 0x321 auto-retries 8-byte frame!)
        await run_arb_retry_stage(CAN_PEER_DATA_8, CAN_BRAAVOS_DATA_8)


# =============================================================================
# VCD Parser, Multi-Frame 10BASE-T Manchester Decoder, Sigrok & TShark Runners
# =============================================================================
def parse_vcd_clock_sampled(vcd_path: Path) -> Dict[str, List[int]]:
    """Sample `rst_n`, `uio_in`, `uio_out`, `uio_oe`, `uio_contention`, `uo_out` on rising clk."""
    wanted = {"clk", "rst_n", "uio_in", "uio_out", "uio_oe", "uio_contention", "uo_out"}
    id_to_name: Dict[str, str] = {}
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
                    if len(parts) >= 5 and scope_stack == ["tb_peers"]:
                        sym = parts[3]
                        ref = parts[4].split("[")[0]
                        if ref in wanted:
                            id_to_name[sym] = ref
                elif line.startswith("$enddefinitions"):
                    in_defs = False
                continue

            c0 = line[0]
            if c0 == "#":
                cur_clk = values["clk"]
                if prev_clk == 0 and cur_clk == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
                    for k in samples:
                        samples[k].append(values[k])
                prev_clk = cur_clk
            elif c0 in ("0", "1", "x", "X", "z", "Z"):
                name = id_to_name.get(line[1:])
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
                    name = id_to_name.get(line[sp + 1 :])
                    if name is not None:
                        clean = bits.replace("x", "0").replace("X", "0").replace("z", "0").replace("Z", "0")
                        values[name] = int(clean, 2) if clean else 0
                        valid_flags[name] = ("x" not in bits.lower() and "z" not in bits.lower())

    if prev_clk == 0 and values["clk"] == 1 and valid_flags["rst_n"] and values["rst_n"] == 1:
        for k in samples:
            samples[k].append(values[k])
    return samples


def write_sigrok_csv(csv_path: Path, channel_names: Sequence[str], rows: Sequence[Sequence[int]]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [",".join(channel_names)]
    lines.extend(",".join("1" if v else "0" for v in row) for row in rows)
    csv_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def trim_rows(rows: List[Tuple[int, ...]], pad: int = 120) -> List[Tuple[int, ...]]:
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
    return rows[max(0, first_chg - pad) : min(len(rows), (last_chg or first_chg) + pad)]


def run_sigrok(
    csv_path: Path,
    protocol_spec: str,
    annotations: Optional[str] = None,
    samplerate: int = SYS_CLK_HZ,
) -> List[str]:
    cmd = [
        SIGROK_CLI,
        "-i", str(csv_path),
        "-I", f"csv:header=true:samplerate={samplerate}",
        "-P", protocol_spec,
    ]
    if annotations:
        cmd += ["-A", annotations]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=45)
    if p.returncode != 0:
        raise RuntimeError(
            f"sigrok-cli failed (rc={p.returncode}): {' '.join(cmd)}\n"
            f"stdout: {p.stdout[-800:]}\nstderr: {p.stderr[-800:]}"
        )
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


def write_pcap_ethernet_multi(pcap_path: Path, frames: Sequence[bytes]) -> None:
    """Write a multi-packet PCAP (LINKTYPE_ETHERNET = 1)."""
    pcap_path.parent.mkdir(parents=True, exist_ok=True)
    buf = bytearray(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
    for idx, frame in enumerate(frames):
        buf += struct.pack("<IIII", 1735344000, 100000 + idx * 1000, len(frame), len(frame))
        buf += frame
    pcap_path.write_bytes(bytes(buf))


def decode_manchester_10baset_frames_from_vcd(samples: Dict[str, List[int]]) -> List[Dict[str, Any]]:
    """Extract ALL 10BASE-T TX Manchester frames from a continuous live VCD capture."""
    uout = samples["uio_out"]
    uoe = samples["uio_oe"]

    # Segment contiguous active TX windows where uio_oe[1:0] != 0
    oe_unpaired = 0
    windows: List[Tuple[int, int]] = []
    in_win = False
    win_start = 0
    for i, e in enumerate(uoe):
        op, on = e & 1, (e >> 1) & 1
        if op != on:
            oe_unpaired += 1
        if (op or on) and not in_win:
            in_win = True
            win_start = i
        elif not (op or on) and in_win:
            in_win = False
            windows.append((win_start, i))
    if in_win:
        windows.append((win_start, len(uoe)))

    assert oe_unpaired == 0, f"10BASE-T OE pairing violated on {oe_unpaired} cycles"
    assert windows, "No active 10BASE-T TX windows found in live VCD"

    decoded: List[Dict[str, Any]] = []
    for lo, hi in windows:
        active = [((uout[i] >> 0) & 1, (uout[i] >> 1) & 1, (uoe[i] >> 0) & 1, (uoe[i] >> 1) & 1) for i in range(lo, hi)]
        diff_viol = sum(1 for p, n, op, on in active if not (op == 1 and on == 1 and n == (1 - p)))
        assert diff_viol == 0, f"10BASE-T differential complementarity violated on {diff_viol} cycles"

        bits: List[int] = []
        idx = 0
        tp_idl_cycles = 0
        while idx + 6 <= len(active):
            h1 = [active[idx + k][0] for k in range(3)]
            h2 = [active[idx + 3 + k][0] for k in range(3)]
            if h1 == [1, 1, 1] and h2 == [1, 1, 1]:
                while idx < len(active) and active[idx][0] == 1 and active[idx][1] == 0:
                    tp_idl_cycles += 1
                    idx += 1
                break
            assert h1[0] == h1[1] == h1[2] and h2[0] == h2[1] == h2[2] and h1[0] == (1 - h2[0]), (
                f"Manchester violation at bit {len(bits)} (cyc {lo + idx}): h1={h1}, h2={h2}"
            )
            bits.append(h2[0])
            idx += 6

        assert idx == len(active), f"Trailing active cycles after TP_IDL: {len(active) - idx}"
        assert tp_idl_cycles >= 15, f"TP_IDL too short: {tp_idl_cycles} clks (<250 ns)"
        assert len(bits) % 8 == 0, f"Decoded bit count {len(bits)} not byte-aligned"

        tail_hi = min(len(uout), hi + 20)
        clean_eof_hiz = all(((uoe[i] & 0x3) == 0 and (uout[i] & 0x3) == 0) for i in range(hi, tail_hi))
        assert clean_eof_hiz, "10BASE-T TX did not release to clean Hi-Z after TP_IDL"

        raw_bytes = bytes(sum(bits[8 * k + b] << b for b in range(8)) for k in range(len(bits) // 8))
        assert len(raw_bytes) >= 8 and raw_bytes[:7] == b"\x55" * 7 and raw_bytes[7] == 0xD5, (
            f"Invalid IEEE 802.3 preamble/SFD: {raw_bytes[:8].hex()}"
        )
        decoded.append({
            "start_cycle": lo,
            "active_cycles": len(active),
            "tp_idl_cycles": tp_idl_cycles,
            "clean_eof_hiz": clean_eof_hiz,
            "preamble_sfd_hex": raw_bytes[:8].hex(),
            "eth_frame": raw_bytes[8:],
        })
    return decoded


def run_tshark_multi(pcap_path: Path) -> Tuple[List[Dict[str, str]], str]:
    """Run `/usr/bin/tshark` with forced FCS & IPv4/ICMP checksum validation on all packets."""
    base_cmd = [
        TSHARK,
        "-r", str(pcap_path),
        "-o", "eth.fcs:Always",
        "-o", "eth.check_fcs:TRUE",
        "-o", "ip.check_checksum:TRUE",
    ]
    fields = [
        "frame.number",
        "frame.len",
        "eth.src",
        "eth.dst",
        "eth.type",
        "eth.fcs",
        "eth.fcs.status",
        "arp.opcode",
        "arp.src.hw_mac",
        "arp.src.proto_ipv4",
        "arp.dst.hw_mac",
        "arp.dst.proto_ipv4",
        "ip.src",
        "ip.dst",
        "ip.proto",
        "ip.checksum.status",
        "icmp.type",
        "icmp.code",
        "icmp.checksum.status",
        "icmp.ident",
        "icmp.seq",
        "data.data",
    ]
    cmd_f = base_cmd + ["-T", "fields", "-E", "separator=|"]
    for f in fields:
        cmd_f += ["-e", f]
    pf = subprocess.run(cmd_f, capture_output=True, text=True, timeout=30)
    if pf.returncode != 0:
        raise RuntimeError(f"tshark fields failed: {pf.stderr}")
    rows: List[Dict[str, str]] = []
    for ln in pf.stdout.splitlines():
        if not ln.strip():
            continue
        parts = ln.split("|")
        rows.append({k: (parts[i] if i < len(parts) else "") for i, k in enumerate(fields)})

    pv = subprocess.run(base_cmd + ["-V"], capture_output=True, text=True, timeout=30)
    if pv.returncode != 0:
        raise RuntimeError(f"tshark -V failed: {pv.stderr}")
    return rows, pv.stdout


# =============================================================================
# Live RTL Compilation + Parallel 3-Session Orchestrator
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_RESULTS: Dict[str, Any] = {}
_START_TIME = time.monotonic()


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _ensure_live_vcds() -> Dict[str, Path]:
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "vcds" in _SIM_CACHE:
        return _SIM_CACHE["vcds"]
    try:
        return _run_all_live_vcds()
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def _run_all_live_vcds() -> Dict[str, Path]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_peers.v"
    tb_v.write_text(TB_PEERS_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_peers.vvp"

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
            f"-I{_RTL_DIR}", "-s", "tb_peers",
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

    scenarios = ["sim_usb_hid_enum", "sim_eth_arp_icmp", "sim_can_arb_retry"]

    def _run_one(name: str) -> Tuple[str, Path]:
        scen_dir = WORK_DIR / name
        scen_dir.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy()
        env["PYGPI_PYTHON_BIN"] = pybin
        env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
        env["PEERS_COCOTB"] = "1"
        env["COCOTB_TEST_MODULES"] = "test_fullstack_peers"
        env["COCOTB_TOPLEVEL"] = "tb_peers"
        env["COCOTB_TEST_FILTER"] = f"{name}$"
        env["COCOTB_RESULTS_FILE"] = str(scen_dir / "results.xml")
        env["COCOTB_LOG_LEVEL"] = "WARNING"
        env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{_EX_DIR}:{env.get('PYTHONPATH', '')}"
        p = subprocess.run(
            ["vvp", "-m", vpi_entry, str(vvp_path)],
            cwd=scen_dir,
            env=env,
            capture_output=True,
            text=True,
            timeout=75,
        )
        vcd = scen_dir / "peers.vcd"
        if p.returncode != 0 or not vcd.exists():
            raise RuntimeError(f"Scenario {name} failed (rc={p.returncode}):\n{p.stdout[-800:]}\n{p.stderr[-800:]}")
        xml_txt = (scen_dir / "results.xml").read_text(encoding="utf-8")
        if "<failure" in xml_txt or "<error" in xml_txt:
            raise RuntimeError(f"Cocotb scenario {name} reported failure:\n{xml_txt[-1200:]}")
        return name, vcd

    vcds: Dict[str, Path] = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
        futs = [pool.submit(_run_one, s) for s in scenarios]
        for fut in concurrent.futures.as_completed(futs):
            name, vcd = fut.result()
            vcds[name] = vcd

    _SIM_CACHE["vcds"] = vcds
    return vcds


def _get_samples(scen_name: str) -> Dict[str, List[int]]:
    key = f"samples:{scen_name}"
    if key not in _SIM_CACHE:
        vcds = _ensure_live_vcds()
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
    total = len(_REPORT_RESULTS)
    passed = sum(1 for v in _REPORT_RESULTS.values() if v.get("pass"))
    payload = {
        "suite": "Full-Stack Real-World Peer Protocol Verification Suite (v0.3.4)",
        "rtl_target": "frozen v0.3.3 RTL (tt_um_lucasew0_braavos_v02, live iverilog VCD)",
        "tools": {
            "sigrok_cli": _get_tool_version([SIGROK_CLI, "--version"]),
            "tshark": _get_tool_version([TSHARK, "--version"]),
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "sessions_passed": passed,
            "sessions_total": total,
            "all_pass": passed == total and total > 0,
            "elapsed_s": round(time.monotonic() - _START_TIME, 2),
        },
        "sessions": _REPORT_RESULTS,
    }
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


atexit.register(_write_summary_json)


# =============================================================================
# TEST 1: Full Enumerating USB 1.1 Low-Speed HID Device Session (`sigrok-cli`)
# =============================================================================
def test_usb11_ls_hid_enumeration_sigrok():
    """Verify 15-packet USB 1.1 LS enumeration + HID mouse report session via `/usr/bin/sigrok-cli`."""
    samples = _get_samples("sim_usb_hid_enum")
    contention = sum(1 for c in samples["uio_contention"] if c != 0)
    assert contention == 0, f"USB LS bus contention on {contention} cycles"

    # uio_in[0] = D-, uio_in[1] = D+
    rows = trim_rows([((v >> 1) & 1, (v >> 0) & 1) for v in samples["uio_in"]], pad=120)
    csv_path = WORK_DIR / "usb_hid_enum.csv"
    write_sigrok_csv(csv_path, ["dp", "dm"], rows)

    proto = "usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed"
    pkt_lines = run_sigrok(csv_path, proto, annotations="usb_packet=packet")
    fld_lines = run_sigrok(csv_path, proto, annotations="usb_packet=fields")
    crc5_ok = run_sigrok(csv_path, proto, annotations="usb_packet=crc5-ok")
    crc5_err = run_sigrok(csv_path, proto, annotations="usb_packet=crc5-err")
    crc16_ok = run_sigrok(csv_path, proto, annotations="usb_packet=crc16-ok")
    crc16_err = run_sigrok(csv_path, proto, annotations="usb_packet=crc16-err")
    sig_lines = run_sigrok(
        csv_path,
        "usb_signalling:dp=dp:dm=dm:signalling=low-speed",
        annotations="usb_signalling=bits",
    )

    pkts = [ln.split(":", 1)[1].strip() for ln in pkt_lines]
    flds = [ln.split(":", 1)[1].strip() for ln in fld_lines]
    eop_count = sum(1 for ln in sig_lines if "EOP" in ln)
    stuff_count = sum(1 for ln in sig_lines if "stuff bit" in ln.lower())

    # Verify exact sequence of all 15 USB packets on the wire!
    #   Transfer 1 (GET_DESCRIPTOR): SETUP(0,0), DATA0(8B), ACK, IN(0,0), DATA1(8B), ACK, OUT(0,0), DATA1(ZLP), ACK
    #   Transfer 2 (SET_ADDRESS=5):  SETUP(0,0), DATA0(8B), ACK, IN(0,0), DATA1(ZLP), ACK
    #   Transfer 3 (HID Mouse IN):   IN(5,1),    DATA0(4B), ACK
    # Total = 9 + 6 + 3 = 18 packets!
    exp_pids = [
        "SETUP", "DATA0", "ACK",
        "IN",    "DATA1", "ACK",
        "OUT",   "DATA1", "ACK",
        "SETUP", "DATA0", "ACK",
        "IN",    "DATA1", "ACK",
        "IN",    "DATA0", "ACK",
    ]
    decoded_pids = [p.split()[0] for p in pkts]
    assert decoded_pids == exp_pids, f"USB PID sequence mismatch:\nexp={exp_pids}\ngot={decoded_pids}\npkts={pkts}"

    # Verify exact payloads of all 6 DATA packets (2x 8B setup, 1x 8B dev desc, 2x ZLP, 1x 4B mouse report)
    def _hex_str(b: bytes) -> str:
        return " ".join(f"{x:02X}" for x in b)

    assert _hex_str(USB_SETUP_GET_DEV_DESC) in pkts[1].upper(), f"GET_DESCRIPTOR SETUP mismatch: {pkts[1]}"
    assert _hex_str(USB_DEV_DESC_8B) in pkts[4].upper(), f"Device Descriptor DATA1 mismatch: {pkts[4]}"
    assert _hex_str(USB_SETUP_SET_ADDR) in pkts[10].upper(), f"SET_ADDRESS SETUP mismatch: {pkts[10]}"
    assert f"ADDR {USB_TARGET_ADDR} EP {USB_HID_EP}" in pkts[15].upper(), f"HID IN(5,1) token mismatch: {pkts[15]}"
    assert _hex_str(USB_HID_MOUSE_REPORT) in pkts[16].upper(), f"HID mouse report mismatch: {pkts[16]}"

    # Verify all 6 CRC-5 tokens OK, all 6 CRC-16 DATA packets OK, 0 CRC errors, >=18 EOPs, >=2 stuff bits
    assert len(crc5_err) == 0 and len(crc5_ok) == 6, f"USB CRC5 check failed: ok={crc5_ok}, err={crc5_err}"
    assert len(crc16_err) == 0 and len(crc16_ok) == 6, f"USB CRC16 check failed: ok={crc16_ok}, err={crc16_err}"
    assert eop_count == 18, f"Expected 18 EOPs, got {eop_count}"
    assert stuff_count >= 2, f"Expected >=2 USB 6-ones stuff bits (from 0xFF/0x7E mouse report), got {stuff_count}"

    _REPORT_RESULTS["usb11_ls_hid_enumeration"] = {
        "pass": True,
        "decoder": "sigrok-cli -P usb_signalling,usb_packet (low-speed @ 1.500 Mbps)",
        "total_packets": len(pkts),
        "pid_sequence": decoded_pids,
        "packets": pkts,
        "crc5_ok_count": len(crc5_ok),
        "crc5_err_count": len(crc5_err),
        "crc16_ok_count": len(crc16_ok),
        "crc16_err_count": len(crc16_err),
        "crc16_ok_annotations": [ln.split(":", 1)[1].strip() for ln in crc16_ok],
        "eop_count": eop_count,
        "stuff_bit_count": stuff_count,
        "contention_cycles": contention,
        "vcd_cycles": len(samples["uio_in"]),
    }


# =============================================================================
# TEST 2: Full 10BASE-T Ethernet ARP + ICMP Ping Responder Station (`tshark`)
# =============================================================================
def test_eth10baset_arp_icmp_responder_tshark():
    """Verify both ARP Reply (64B) & ICMP Echo Reply (74B) from live 10BASE-T RTL VCD via `tshark`."""
    samples = _get_samples("sim_eth_arp_icmp")
    contention = sum(1 for c in samples["uio_contention"] if c != 0)
    assert contention == 0, f"10BASE-T bus contention on {contention} cycles"

    tx_frames = decode_manchester_10baset_frames_from_vcd(samples)
    assert len(tx_frames) == 2, f"Expected 2 TX Ethernet frames (ARP Reply + ICMP Reply), got {len(tx_frames)}"

    arp_reply_eth = tx_frames[0]["eth_frame"]
    icmp_reply_eth = tx_frames[1]["eth_frame"]
    assert len(arp_reply_eth) == 64, f"ARP Reply length {len(arp_reply_eth)} != 64"
    assert len(icmp_reply_eth) == 74, f"ICMP Echo Reply length {len(icmp_reply_eth)} != 74"

    pcap_path = WORK_DIR / "eth_arp_icmp_replies.pcap"
    write_pcap_ethernet_multi(pcap_path, [arp_reply_eth, icmp_reply_eth])
    rows, verbose = run_tshark_multi(pcap_path)
    assert len(rows) == 2, f"tshark returned {len(rows)} packets, expected 2"

    arp_row, icmp_row = rows[0], rows[1]

    # Verify Packet 1: ARP Reply (64B, Good CRC-32 FCS)
    assert arp_row["eth.type"].lower() == "0x0806", f"Bad ARP eth.type: {arp_row}"
    assert arp_row["eth.fcs.status"] == "1", f"ARP Reply FCS bad: {arp_row}"
    assert arp_row["arp.opcode"] == "2", f"Expected ARP Reply opcode=2: {arp_row}"
    assert arp_row["arp.src.hw_mac"].lower() == "02:42:ac:11:00:01"
    assert arp_row["arp.src.proto_ipv4"] == "192.168.10.1"
    assert arp_row["arp.dst.hw_mac"].lower() == "02:42:ac:11:00:02"
    assert arp_row["arp.dst.proto_ipv4"] == "192.168.10.2"

    # Verify Packet 2: ICMP Echo Reply (74B, Good IPv4 + ICMP checksums + Good CRC-32 FCS)
    assert icmp_row["eth.type"].lower() == "0x0800", f"Bad ICMP eth.type: {icmp_row}"
    assert icmp_row["eth.fcs.status"] == "1", f"ICMP Reply FCS bad: {icmp_row}"
    assert icmp_row["ip.src"] == "192.168.10.1" and icmp_row["ip.dst"] == "192.168.10.2"
    assert icmp_row["ip.proto"] == "1"
    assert icmp_row["ip.checksum.status"] == "1", f"IPv4 checksum failed: {icmp_row}"
    assert icmp_row["icmp.type"] == "0" and icmp_row["icmp.code"] == "0", f"Expected ICMP Echo Reply (0/0): {icmp_row}"
    assert icmp_row["icmp.checksum.status"] == "1", f"ICMP checksum failed: {icmp_row}"
    assert int(icmp_row["icmp.ident"], 0) == ICMP_PING_ID
    assert int(icmp_row["icmp.seq"], 0) == ICMP_PING_SEQ
    assert icmp_row["data.data"].lower() == ICMP_PING_PAYLOAD_28.hex().lower()
    assert verbose.count("[FCS Status: Good]") == 2, f"Expected 2 Good FCS markers in tshark -V"

    _REPORT_RESULTS["eth10baset_arp_icmp_responder"] = {
        "pass": True,
        "decoder": "tshark -o eth.fcs:Always -o eth.check_fcs:TRUE -o ip.check_checksum:TRUE",
        "nlps_ignored_cleanly": 5,
        "pcap_path": str(pcap_path),
        "arp_reply": {
            "frame_len": len(arp_reply_eth),
            "preamble_sfd_hex": tx_frames[0]["preamble_sfd_hex"],
            "tp_idl_cycles": tx_frames[0]["tp_idl_cycles"],
            "clean_eof_hiz": tx_frames[0]["clean_eof_hiz"],
            "eth_fcs": arp_row["eth.fcs"],
            "eth_fcs_status": arp_row["eth.fcs.status"],
            "arp_opcode": arp_row["arp.opcode"],
            "arp_src_mac": arp_row["arp.src.hw_mac"],
            "arp_src_ip": arp_row["arp.src.proto_ipv4"],
            "arp_dst_mac": arp_row["arp.dst.hw_mac"],
            "arp_dst_ip": arp_row["arp.dst.proto_ipv4"],
        },
        "icmp_echo_reply": {
            "frame_len": len(icmp_reply_eth),
            "preamble_sfd_hex": tx_frames[1]["preamble_sfd_hex"],
            "tp_idl_cycles": tx_frames[1]["tp_idl_cycles"],
            "clean_eof_hiz": tx_frames[1]["clean_eof_hiz"],
            "eth_fcs": icmp_row["eth.fcs"],
            "eth_fcs_status": icmp_row["eth.fcs.status"],
            "ip_src": icmp_row["ip.src"],
            "ip_dst": icmp_row["ip.dst"],
            "ip_checksum_status": icmp_row["ip.checksum.status"],
            "icmp_type": icmp_row["icmp.type"],
            "icmp_code": icmp_row["icmp.code"],
            "icmp_checksum_status": icmp_row["icmp.checksum.status"],
            "icmp_ident": icmp_row["icmp.ident"],
            "icmp_seq": icmp_row["icmp.seq"],
            "payload_ascii": ICMP_PING_PAYLOAD_28.decode("ascii"),
        },
        "contention_cycles": contention,
        "vcd_cycles": len(samples["uio_in"]),
    }


# =============================================================================
# TEST 3: Multi-Byte CAN 2.0A ECU (DLC=4 & DLC=8) + Arb Loss + Auto Retry
# =============================================================================
def test_can20a_multibyte_arb_retry_sigrok():
    """Verify both winning peer (0x105) & auto-retried BRAAVOS (0x321, DLC=4 & DLC=8) via `sigrok-cli -P can`."""
    samples = _get_samples("sim_can_arb_retry")

    # Strict hardware open-drain check !(uio_oe[0] & uio_out[0]) across ALL cycles!
    od_viol = sum(1 for o, e in zip(samples["uio_out"], samples["uio_oe"]) if ((o & e) & 0x1) != 0)
    assert od_viol == 0, f"CAN TX open-drain safety !(oe & out) violated on {od_viol} cycles"

    # CAN_RX wired-AND bus line is uio_in[1]
    rows = trim_rows([((v >> 1) & 1,) for v in samples["uio_in"]], pad=600)
    csv_path = WORK_DIR / "can_arb_retry.csv"
    write_sigrok_csv(csv_path, ["can_rx"], rows)

    proto = "can:can_rx=can_rx:nominal_bitrate=1000000:sample_point=70.0"
    fld_lines = run_sigrok(csv_path, proto, annotations="can=fields:warnings")
    stuff_lines = run_sigrok(csv_path, proto, annotations="can=stuff-bit")

    fields_out = [ln.split(":", 1)[1].strip() for ln in fld_lines]
    warnings = [f for f in fields_out if any(w in f.lower() for w in ("warning", "error", "violation"))]
    assert warnings == [], f"CAN sigrok warnings/errors: {warnings}"

    # Segment decoded annotations into frames by "Start of frame"
    frames: List[List[str]] = []
    for f in fields_out:
        if "Start of frame" in f:
            frames.append([f])
        elif frames:
            frames[-1].append(f)

    assert len(frames) == 4, (
        f"Expected 4 CAN frames (0x105 DLC4, 0x321 DLC4, 0x105 DLC8, 0x321 DLC8), got {len(frames)}:\n{fields_out}"
    )

    expected_specs = [
        ("peer_win_dlc4", CAN_PEER_ID, CAN_PEER_DATA_4),
        ("braavos_retry_dlc4", CAN_BRAAVOS_ID, CAN_BRAAVOS_DATA_4),
        ("peer_win_dlc8", CAN_PEER_ID, CAN_PEER_DATA_8),
        ("braavos_retry_dlc8", CAN_BRAAVOS_ID, CAN_BRAAVOS_DATA_8),
    ]

    frame_summaries: List[Dict[str, Any]] = []
    for idx, (label, exp_id, exp_data) in enumerate(expected_specs):
        fr = frames[idx]
        _, _, exp_crc15, _ = pack_can20a_multibyte(exp_id, exp_data)
        has_id = any(f"identifier: {exp_id} (0x{exp_id:x})" in x.lower() for x in fr)
        has_dlc = any(f"Data length code: {len(exp_data)}" in x for x in fr)
        has_crc = any(
            (f"0x{exp_crc15:x}" in x.lower() or f"0x{exp_crc15:04x}" in x.lower())
            for x in fr if "crc" in x.lower() and "sequence" in x.lower()
        )
        has_ack = any("ACK slot: ACK" in x for x in fr)
        has_eof = any("End of frame" in x for x in fr)
        data_ok = all(
            any(f"data byte {bi}: 0x{bv:02x}" in x.lower() for x in fr)
            for bi, bv in enumerate(exp_data)
        )
        assert all([has_id, has_dlc, data_ok, has_crc, has_ack, has_eof]), (
            f"CAN frame {idx} ({label}) mismatch: exp ID=0x{exp_id:03X}, DLC={len(exp_data)}, "
            f"DATA={exp_data.hex().upper()}, CRC15=0x{exp_crc15:04X}\ngot={fr}"
        )
        frame_summaries.append({
            "role": label,
            "id_hex": f"0x{exp_id:03X}",
            "dlc": len(exp_data),
            "data_hex": exp_data.hex().upper(),
            "crc15_hex": f"0x{exp_crc15:04X}",
            "ack": True,
            "eof": True,
        })

    assert len(stuff_lines) >= 12, f"Expected >=12 decoded CAN stuff bits across 4 frames, got {len(stuff_lines)}"

    _REPORT_RESULTS["can20a_multibyte_arb_retry"] = {
        "pass": True,
        "decoder": "sigrok-cli -P can (1.000 Mbps)",
        "frames_decoded": len(frames),
        "frames": frame_summaries,
        "stuff_bits_decoded": len(stuff_lines),
        "open_drain_violations": od_viol,
        "warnings": warnings,
        "vcd_cycles": len(samples["uio_in"]),
    }


def main() -> int:
    tests = [
        test_usb11_ls_hid_enumeration_sigrok,
        test_eth10baset_arp_icmp_responder_tshark,
        test_can20a_multibyte_arb_retry_sigrok,
    ]
    failed = 0
    for fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            print(f"[PASS] {fn.__name__:<44s} ({time.monotonic() - t0:.2f}s)")
        except Exception as exc:
            failed += 1
            print(f"[FAIL] {fn.__name__:<44s} ({time.monotonic() - t0:.2f}s): {exc}")
    _write_summary_json()
    print(f"\nFull-Stack Real-World Peer Protocol Suite: {len(tests) - failed}/{len(tests)} PASS "
          f"(JSON -> {RESULTS_JSON})")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
