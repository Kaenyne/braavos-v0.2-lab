#!/usr/bin/env python3
"""100% On-Chip Byte-Engine 10BASE-T Ethernet ARP + ICMP Echo Responder Verification.

Proves on frozen `v0.3.3` RTL (`tt_um_lucasew0_braavos_v02` + behavioral IHP 512x16
SRAM models via `iverilog` + `cocotb` at 60 MHz) that the BRAAVOS chip autonomously
performs the entire 10BASE-T Ethernet ARP + ICMP Echo (Ping) Responder **100% ON-CHIP**
with **ZERO host SPI transactions** during packet reception, parsing, checksum/FCS-32
computation, and Manchester transmission.

On-Chip Architecture (all existing frozen v0.3.3 hardware):
  - Hardware DPLL0 (`0x8140..0x8147`): 10.000 Mbps Manchester clock/data recovery on
    `uio[4]` (RD+) / `uio[5]` (RD-) with carrier-start and differential EOF detection.
  - Thread 1 (Bit-Engine RX): Rejects <3-bit IEEE 802.3 Normal Link Pulses (NLPs) on-chip,
    packs 16-bit LSB-first words into RX FIFO, fires `t_irq[1]` on EOF.
  - Ext 2 DMA CH1 (`0x8128..0x812C`): Autonomously streams variable-length RX frames
    from Thread 1 RX FIFO into SRAM #3 (`0x100..0x17F`).
  - Byte-Engine (`0x000..0x0F5`, config `0x0F6..0x0FF` in SRAM #3):
    1. Autonomously arms DPLL0, Ext 2 DMA CH1, and Thread 1 RX on boot and after every frame.
    2. Wakes on `t_irq[1]`, reads dynamic word count `N` from `EXT2_DMA1_STAT`, verifies
       length, Preamble/SFD (`0x5555`/`0xD555`), and incoming IEEE 802.3 Ethernet FCS CRC-32
       residue (`0xDEBB20E3`) on-chip via hardware `CRC0` (`0xEDB88320` reflected poly).
    3. ARP (`0x0806`): validates HTYPE/PTYPE/HLEN/PLEN/OPER=1 and Target IP == `192.168.10.1`,
       builds 64-byte ARP Reply in-place (`opcode=2`, swaps MAC/IP, zero-pads bytes 42..59).
    4. IPv4/ICMP (`0x0800`): validates Dst MAC == `02:42:ac:11:00:01`, IPv4 Ver/IHL=0x45,
       Proto=1 (ICMP), Dst IP == `192.168.10.1`, incoming IPv4 header checksum == 0, and
       ICMP Type=8/Code=0; swaps MAC/IP, increments IP ID, recomputes BOTH IPv4 header
       checksum and ICMP checksum on-chip, and sets ICMP Type=0 (Echo Reply).
    5. Wrong IP / invalid frames: drops cleanly with 0 spurious TX packets and re-arms RX.
    6. Computes outgoing IEEE 802.3 Ethernet FCS CRC-32 on-chip via hardware `CRC0`, arms
       Ext 2 DMA CH0 (`0x8123..0x8127`), starts Thread 0 10BASE-T Manchester TX (`uio[0..1]`
       TD+/TD- + IEEE 802.3 TP_IDL + clean EOF Hi-Z), waits for TX completion, and re-arms RX.

External Independent Verification:
  - Captures ONLY external chip pins (`ui_in`, `uio_in`, `uio_out`, `uio_oe`, `uio_contention`,
    `uo_out`) into IEEE 1364 VCD — zero peeking at internal `dut.user_project.*` signals.
  - Verifies `host_spi_transactions_during_session == 0` directly from external `ui_in[6:7]`
    (CSN=1, SCK=0 on every single session clock cycle).
  - Decodes live 10BASE-T Manchester TX waveforms from `uio_out`/`uio_oe`, packs into PCAP
    (`LINKTYPE_ETHERNET=1`), and validates with:
      `/usr/bin/tshark -o eth.fcs:Always -o eth.check_fcs:TRUE -o ip.check_checksum:TRUE`

Usage:
  python3 v02/verif/test_eth10_onchip_responder.py
  pytest -v v02/verif/test_eth10_onchip_responder.py
"""

from __future__ import annotations

import atexit
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple

_THIS_DIR = Path(__file__).resolve().parent
_V02_DIR = _THIS_DIR.parent
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
_V01_SW_DIR = _REPO_ROOT / "sw"
_RTL_DIR = _V02_DIR / "rtl"
_V01_SRC = _REPO_ROOT / "src"
_SRAM_DIR = _REPO_ROOT / "test" / "sram_model"

for _p in (str(_THIS_DIR), str(_SW_DIR), str(_V01_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from braavos.byteasm import assemble as byte_assemble  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402

WORK_DIR = Path(tempfile.gettempdir()) / "v035_eth10"
RESULTS_JSON = _THIS_DIR / "results" / "eth10_onchip_responder_v035.json"
SYS_CLK_HZ = 60_000_000
CLK_NS = 1_000_000_000.0 / SYS_CLK_HZ
TSHARK = shutil.which("tshark") or "/usr/bin/tshark"

# Station and peer network identities
ETH_STATION_MAC = bytes.fromhex("0242ac110001")
ETH_PEER_MAC = bytes.fromhex("0242ac110002")
ETH_BCAST_MAC = bytes.fromhex("ffffffffffff")
ETH_STATION_IP = bytes([192, 168, 10, 1])
ETH_PEER_IP = bytes([192, 168, 10, 2])
ETH_WRONG_IP = bytes([192, 168, 10, 99])

ICMP_PING_ID = 0x1337
ICMP_PING_SEQ = 0x0001
ICMP_PING_IP_ID = 0x4201
# 28-byte ICMP payload -> 14 (Eth) + 20 (IPv4) + 8 (ICMP) + 28 (Data) + 4 (FCS) = 74 bytes exact!
ICMP_PING_PAYLOAD = b"BRAAVOS-ONCHIP-PING-OK! v035"
assert len(ICMP_PING_PAYLOAD) == 28

# SRAM #3 memory layout (512 x 16-bit words: 0x000..0x1FF)
CFG_BASE = 0x0F6  # 10 words (0x0F6..0x0FF): MAC, IP, DPLL cfg, scratch, CSR constants
RX_BUF = 0x100    # 256 words (0x100..0x1FF): packet RX/TX buffer space

# DPLL0 configuration: 10.000 Mbps Manchester + diff_en + START_CARRIER + Ki=4
DPLL0_STEP_10M = 10923  # round(65536 * 10e6 / 60e6)
DPLL0_PINS_4_5 = (4 << 0) | (5 << 4) | (4 << 8)  # RD+=uio[4], RD-=uio[5], eof_thresh=4
DPLL0_CTRL_RUN = (
    (1 << 0)
    | (1 << 1)
    | (1 << 2)
    | (D.DPLL_START_CARRIER << 3)
    | (0 << 5)
    | (1 << 7)
    | (2 << 8)
)
DPLL0_CTRL_RST = DPLL0_CTRL_RUN | (1 << 11)

# IEEE 802.3 Ethernet CRC-32 (reflected polynomial 0xEDB88320, init 0xFFFFFFFF, feed LSB-first)
CRC0_ETH32_CFG = 31 | (1 << 5) | (0 << 6) | (1 << 10)  # width=32, reflect=1, tap=0, feed_lsb=1


# =============================================================================
# Top-Level External-Pin VCD Testbench (wraps frozen tt_um_lucasew0_braavos_v02)
# =============================================================================
TB_ETH10_VERILOG = r"""`default_nettype none
`timescale 1ns / 1ps

module tb_eth10 ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;
  reg        session_active;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;
  wire       session_mon = session_active & ena;

  assign uio_in         = (uio_oe & uio_out) | (~uio_oe & uio_ext_oe & uio_ext_val);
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
    $dumpfile("eth10_onchip.vcd");
    $dumpvars(1, tb_eth10);
  end

endmodule
"""


# =============================================================================
# Ethernet Frame Builders (Peer Stimulus Only — Chip Builds All Replies On-Chip!)
# =============================================================================
def ones_complement_checksum(data: bytes) -> int:
    if len(data) % 2 == 1:
        data += b"\x00"
    total = 0
    for i in range(0, len(data), 2):
        total += (data[i] << 8) | data[i + 1]
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return (~total) & 0xFFFF


def wrap_eth_wire(eth_body: bytes) -> Tuple[bytes, bytes, int]:
    """Pad body to >=60B, append IEEE 802.3 CRC-32 FCS, prepend 7x0x55 + 0xD5."""
    if len(eth_body) < 60:
        eth_body = eth_body + b"\x00" * (60 - len(eth_body))
    fcs = zlib.crc32(eth_body) & 0xFFFFFFFF
    eth_frame = eth_body + fcs.to_bytes(4, "little")
    wire = bytes([0x55] * 7 + [0xD5]) + eth_frame
    return wire, eth_frame, fcs


def build_peer_arp_request(target_ip: bytes) -> Tuple[bytes, bytes, int]:
    """Build 64-byte IEEE 802.3 ARP Request: Who has `target_ip`? Tell 192.168.10.2."""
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
        target_ip,
    )
    body = ETH_BCAST_MAC + ETH_PEER_MAC + struct.pack("!H", 0x0806) + arp
    wire, frame, fcs = wrap_eth_wire(body)
    assert len(frame) == 64
    return wire, frame, fcs


def build_peer_bad_fcs_arp_request(target_ip: bytes) -> Tuple[bytes, bytes, int, int]:
    """Build 64-byte ARP Request for `target_ip` with 1-bit FCS corruption (residue != 0xDEBB20E3)."""
    good_wire, good_frame, good_fcs = build_peer_arp_request(target_ip)
    assert ((~zlib.crc32(good_frame)) & 0xFFFFFFFF) == 0xDEBB20E3
    bad_frame = bytearray(good_frame)
    bad_frame[-1] ^= 0x01  # Flip 1 bit in final FCS byte; ARP header & target IP remain 100% valid
    bad_frame_bytes = bytes(bad_frame)
    bad_residue = (~zlib.crc32(bad_frame_bytes)) & 0xFFFFFFFF
    assert bad_residue != 0xDEBB20E3
    bad_wire = good_wire[:8] + bad_frame_bytes
    return bad_wire, bad_frame_bytes, good_fcs, bad_residue


def build_peer_icmp_echo_request() -> Tuple[bytes, bytes, int, int]:
    """Build 74-byte IEEE 802.3 IPv4 ICMP Echo Request from Peer to BRAAVOS."""
    icmp_no_csum = struct.pack("!BBHHH", 8, 0, 0, ICMP_PING_ID, ICMP_PING_SEQ) + ICMP_PING_PAYLOAD
    icmp_csum = ones_complement_checksum(icmp_no_csum)
    icmp = struct.pack("!BBHHH", 8, 0, icmp_csum, ICMP_PING_ID, ICMP_PING_SEQ) + ICMP_PING_PAYLOAD

    ip_total_len = 20 + len(icmp)
    ip_no_csum = struct.pack(
        "!BBHHHBBH4s4s",
        0x45, 0x00, ip_total_len, ICMP_PING_IP_ID, 0x4000, 64, 1, 0, ETH_PEER_IP, ETH_STATION_IP,
    )
    ip_csum = ones_complement_checksum(ip_no_csum)
    ip = ip_no_csum[:10] + struct.pack("!H", ip_csum) + ip_no_csum[12:]

    body = ETH_STATION_MAC + ETH_PEER_MAC + struct.pack("!H", 0x0800) + ip + icmp
    assert len(body) == 70
    wire, frame, fcs = wrap_eth_wire(body)
    assert len(frame) == 74
    return wire, frame, fcs, ip_csum


# =============================================================================
# On-Chip Programs: Bit-Engine T0 (TX), Bit-Engine T1 (RX), Byte-Engine Responder
# =============================================================================
def build_onchip_programs() -> Tuple[V02Asm, V02Asm, List[int], List[int]]:
    """Build Thread 0 TX, Thread 1 RX, Byte-Engine Responder firmware, and CFG table."""
    # Thread 0: 10BASE-T Manchester TX + IEEE 802.3 TP_IDL + clean EOF Hi-Z
    # Runs on 3-slot TDM wheel [0, 1, 2] -> 1 slot = 3 clks = 50 ns half-bit (exact 10.000 Mbps)
    tx_prog = V02Asm()
    tx_prog.insn(flow="PULL_WAIT")                                # Wait for DMA CH0 Word 0
    tx_prog.label("bit_loop")
    tx_prog.insn(tx="DIFF_PEEK", oe="DIFF_DRV")                   # Half-bit 1 (3 clks = 50 ns)
    tx_prog.jflag("TSR_HAS", "bit_loop", tx="DIFF_SHIFT")         # Half-bit 2 (3 clks = 50 ns)
    tx_prog.insn(tx="DIFF_J", dly=5)                              # IEEE 802.3 TP_IDL (18 clks = 300 ns)
    tx_prog.halt(tx="IDLE_DIFF")                                  # Clean EOF Hi-Z

    # Thread 1: 10BASE-T HW DPLL0 RX with on-chip NLP rejection + EOF IRQ to Byte-Engine
    rx_prog = assemble("""
    rx_idle:
        insn rx=CLR
        wait_dpll 0, 0 rx=SAMP_L0         ; Bit 0 (blocks until DPLL bit available, ignores stale EOF)
        wait_dpll 0, 1 rx=SAMP_L0         ; Bit 1 (or EOF on 1-bit NLP)
        jflag EOF rx_idle                 ; Reject 1-bit NLP cleanly (0 words pushed)
        wait_dpll 0, 1 rx=SAMP_L0         ; Bit 2 (or EOF on 2-bit glitch/NLP)
        jflag EOF rx_idle                 ; Reject 2-bit NLP cleanly
        rpt 1, 13                         ; Bits 3..15 -> Word 0 (0x5555) autopush
        wait_dpll 0, 1 rx=SAMP_L0
        jflag EOF rx_idle
    word_loop:
        rpt 1, 16
        wait_dpll 0, 1 rx=SAMP_L0
        jflag NOT_EOF word_loop
        irq 0                             ; Wake Byte-Engine (t_irq[1]=1, be_events[6]=1)
        halt
    """)

    # Byte-Engine: 100% Autonomous On-Chip 10BASE-T ARP + ICMP Echo Responder
    # Fits completely in SRAM #3 [0x000..0x0F5], with station config at [0x0F6..0x0FF]
    # and packet buffer at [0x100..0x1FF].
    be_asm = """
        ; === Boot init ===
    start:
        li     r5, RX_BUF           ; r5 = 0x0100 (packet buffer base, kept constant)
        li     r6, CFG_BASE         ; r6 = 0x00F6 (station config & constants, kept constant)

        ; === Autonomously arm DPLL0 + Ext 2 DMA CH1 + Thread 1 RX ===
    rearm_rx:
        li     r4, 0x8140           ; DPLL0 CSR base
        ld     r1, [r6 + 6]         ; DPLL0_CTRL_RST (ctrl | 1<<11)
        st     r1, [r4 + 0]
        ld     r1, [r6 + 5]         ; DPLL0_CTRL_RUN
        st     r1, [r4 + 0]
        ld     r4, [r6 + 8]         ; 0x8120 (EXT2_DMA CSR base)
        ldi    r1, 2                ; abort DMA CH1
        st     r1, [r4 + 8]
        st     r5, [r4 + 9]         ; EXT2_DMA1_BASE = RX_BUF
        ldi    r1, 128              ; EXT2_DMA1_LEN = 128 words (256B max frame)
        st     r1, [r4 + 10]
        ldi    r1, 0x0D             ; start=1 | dir=1(RX->SRAM) | tid=1 | sram3
        st     r1, [r4 + 8]
        ldi    r1, 0x02             ; g_start[1] = 1 (start Thread 1 RX)
        out    r1, G_CTRL

        ; === Sleep until Thread 1 EOF IRQ ===
    wait_rx:
        waitev 0x40
        in     r1, T1_CTRL
        andi   r1, 0x40             ; verify t_irq[1] == 1 (ignore dma_done_irq)
        beq    wait_rx
        out    r1, T1_CTRL          ; W1C t_irq[1] (r1 == 0x40)

        ; Capture exact received word count N from DMA CH1 before aborting it
        ld     r4, [r6 + 8]         ; 0x8120
        ld     r1, [r4 + 11]        ; EXT2_DMA1_STAT
        li     r2, 0x03FF
        and    r1, r2               ; r1 = N (received wire words)
        ldi    r2, 2
        st     r2, [r4 + 8]         ; abort DMA CH1
        st     r1, [r6 + 7]         ; save RX_LEN = N

        ; Frame length sanity: 36 <= N <= 128 (64B..248B Ethernet frame + 8B preamble)
        cmpi   r1, 36
        bcs    drop_frame
        cmpi   r1, 129
        bcc    drop_frame

        ; Verify Preamble[0]==0x5555 and SFD[3]==0xD555
        ld     r2, [r5 + 0]
        li     r3, 0x5555
        sub    r2, r3
        bne    drop_frame
        ld     r2, [r5 + 3]
        li     r3, 0xD555
        sub    r2, r3
        bne    drop_frame

        ; Verify incoming IEEE 802.3 Ethernet FCS CRC-32 ON-CHIP via HW CRC0 (residue 0xDEBB20E3)
        addi   r2, r1, -4           ; N - 4 words (entire Ethernet frame incl 4B FCS)
        call   run_crc0
        in     r1, CRC0_VAL_LO
        li     r2, 0x20E3
        sub    r1, r2
        bne    drop_frame
        in     r1, CRC0_VAL_HI
        li     r2, 0xDEBB
        sub    r1, r2
        bne    drop_frame

        ; Dispatch on EtherType [RX_BUF + 10]
        ld     r1, [r5 + 10]
        li     r2, 0x0608           ; ARP (0x0806 BE -> 0x0608 LE)
        sub    r2, r1
        beq    handle_arp
        li     r2, 0x0008           ; IPv4 (0x0800 BE -> 0x0008 LE)
        sub    r2, r1
        beq    handle_ipv4

    drop_frame:
        jal    r0, rearm_rx

        ; === ARP Request -> 64-byte ARP Reply (built 100% on-chip) ===
    handle_arp:
        li     r2, 0x0100           ; HTYPE=1 and OPER=1 (LE)
        ld     r1, [r5 + 11]
        sub    r1, r2
        bne    drop_frame
        ld     r1, [r5 + 14]        ; OPER == 1 (Request)
        sub    r1, r2
        bne    drop_frame
        ld     r1, [r5 + 12]        ; PTYPE == 0x0800 (LE 0x0008)
        li     r2, 0x0008
        sub    r1, r2
        bne    drop_frame
        ld     r1, [r5 + 13]        ; HLEN=6, PLEN=4 (LE 0x0406)
        li     r2, 0x0406
        sub    r1, r2
        bne    drop_frame
        ; Verify Target IP (TPA +23..+24) == MY_IP ([CFG+3..+4])
        addi   r1, r5, 23
        call   cmp_my_ip
        bne    drop_frame

        ; Build 64B ARP Reply in-place:
        ; Eth Dst (+4..+6) & ARP THA (+20..+22) <- Peer SHA (+15..+17)
        addi   r1, r5, 15
        addi   r2, r5, 4
        call   copy3
        addi   r1, r5, 15
        addi   r2, r5, 20
        call   copy3
        ; Eth Src (+7..+9) & ARP SHA (+15..+17) <- MY_MAC ([CFG+0..+2])
        mov    r1, r6
        addi   r2, r5, 7
        call   copy3
        mov    r1, r6
        addi   r2, r5, 15
        call   copy3
        ; OPER (+14) <- 2 (Reply: LE 0x0200)
        li     r1, 0x0200
        st     r1, [r5 + 14]
        ; ARP TPA (+23..+24) <- Peer SPA (+18..+19); ARP SPA <- MY_IP
        ld     r1, [r5 + 18]
        st     r1, [r5 + 23]
        ld     r1, [r5 + 19]
        st     r1, [r5 + 24]
        ld     r1, [r6 + 3]
        st     r1, [r5 + 18]
        ld     r1, [r6 + 4]
        st     r1, [r5 + 19]
        ; Zero-pad bytes 42..59 (+25..+33 = 9 words)
        addi   r1, r5, 25
        ldi    r2, 9
    arp_pad:
        st     r0, [r1 + 0]
        addi   r1, r1, 1
        addi   r2, r2, -1
        bne    arp_pad
        ldi    r4, 36               ; tx_len = 36 words (8B pre/SFD + 64B ARP Reply)
        jal    r0, finish_fcs_tx

        ; === IPv4 + ICMP Echo Request -> ICMP Echo Reply (built 100% on-chip) ===
    handle_ipv4:
        ; Verify Eth Dst MAC (+4..+6) == MY_MAC
        ld     r1, [r5 + 4]
        ld     r2, [r6 + 0]
        sub    r1, r2
        bne    drop_ipv4
        ld     r1, [r5 + 5]
        ld     r2, [r6 + 1]
        sub    r1, r2
        bne    drop_ipv4
        ld     r1, [r5 + 6]
        ld     r2, [r6 + 2]
        sub    r1, r2
        bne    drop_ipv4
        ; Verify IPv4 Ver/IHL == 0x45 and Proto == 1 (ICMP)
        ld     r1, [r5 + 11]
        andi   r1, 0xFF
        cmpi   r1, 0x45
        bne    drop_ipv4
        ld     r1, [r5 + 15]
        shri   r1, 8
        cmpi   r1, 1
        bne    drop_ipv4
        ; Verify IP Dst (+19..+20) == MY_IP
        addi   r1, r5, 19
        call   cmp_my_ip
        bne    drop_ipv4
        ; Verify incoming IPv4 header checksum == 0
        addi   r1, r5, 11
        ldi    r2, 10
        call   calc_csum
        bne    drop_ipv4
        ; Verify ICMP Type=8 (Echo Request), Code=0 ([+21] == 0x0008)
        ld     r1, [r5 + 21]
        cmpi   r1, 8
        beq    build_icmp
    drop_ipv4:
        jal    r0, drop_frame

    build_icmp:
        ; Swap Eth MACs: Dst (+4..+6) <- Src (+7..+9); Src <- MY_MAC
        addi   r1, r5, 7
        addi   r2, r5, 4
        call   copy3
        mov    r1, r6
        addi   r2, r5, 7
        call   copy3
        ; Increment IP ID (+13) so IPv4 header checksum genuinely changes & recomputes!
        ld     r1, [r5 + 13]
        addi   r1, r1, 1
        st     r1, [r5 + 13]
        ; Swap IP Src (+17..+18) <-> IP Dst (+19..+20)
        ld     r1, [r5 + 17]
        st     r1, [r5 + 19]
        ld     r1, [r5 + 18]
        st     r1, [r5 + 20]
        ld     r1, [r6 + 3]
        st     r1, [r5 + 17]
        ld     r1, [r6 + 4]
        st     r1, [r5 + 18]
        ; Recompute IPv4 header checksum ON-CHIP (RFC 1071 endian-independent 16b sum)
        st     r0, [r5 + 16]
        addi   r1, r5, 11
        ldi    r2, 10
        call   calc_csum
        st     r3, [r5 + 16]
        ; Set ICMP Type=0 (Echo Reply), Code=0 & recompute ICMP checksum ON-CHIP
        st     r0, [r5 + 21]
        st     r0, [r5 + 22]
        ld     r2, [r5 + 12]        ; IP total len (LE: hi byte = len for frames <256B)
        shri   r2, 8
        addi   r2, r2, -20          ; ICMP length in bytes
        shri   r2, 1                ; ICMP length in 16b words (18 for 74B Ethernet frame)
        addi   r1, r5, 21
        call   calc_csum
        st     r3, [r5 + 22]
        ld     r4, [r6 + 7]         ; tx_len = N

        ; === Compute Outgoing IEEE 802.3 FCS CRC-32 via HW CRC0 & Transmit ===
    finish_fcs_tx:
        addi   r2, r4, -6           ; body_words = tx_len - 6 (30 for ARP, 35 for 74B ICMP)
        call   run_crc0             ; r1 now points to RX_BUF + tx_len - 2 (FCS slot)
        ld     r3, [r6 + 9]         ; 0xFFFF
        in     r2, CRC0_VAL_LO
        xor    r2, r3
        st     r2, [r1 + 0]
        in     r2, CRC0_VAL_HI
        xor    r2, r3
        st     r2, [r1 + 1]
        ; Arm Ext 2 DMA CH0 (SRAM #3 @ RX_BUF -> T0 TX FIFO, len = r4)
        ld     r3, [r6 + 8]         ; 0x8120
        ldi    r1, 2
        st     r1, [r3 + 3]         ; abort DMA CH0
        st     r5, [r3 + 4]         ; EXT2_DMA_BASE = RX_BUF
        st     r4, [r3 + 5]         ; EXT2_DMA_LEN = tx_len
        ldi    r1, 1                ; start=1, dir=0 (SRAM->TX), tid=0, sram3
        st     r1, [r3 + 3]
        out    r1, G_CTRL           ; g_start[0] = 1 (launch T0 10BASE-T Manchester TX)
    wait_tx:
        in     r1, T0_CTRL
        andi   r1, 1
        bne    wait_tx
        jal    r0, rearm_rx

        ; === Subroutines ===
    run_crc0:
        ld     r3, [r6 + 9]         ; 0xFFFF
        out    r3, CRC0_VAL_LO
        out    r3, CRC0_VAL_HI
        addi   r1, r5, 4            ; start at Eth Dst MAC (skip 8B preamble+SFD)
    crc0_loop:
        ld     r3, [r1 + 0]
        out    r3, CRC0_FEED        ; feed low byte (HW shifts 8 bits in 8 clks)
        shri   r3, 8
        addi   r1, r1, 1
        out    r3, CRC0_FEED        ; feed high byte (>=16 clks after prev feed)
        addi   r2, r2, -1
        bne    crc0_loop
        ret

    calc_csum:
        ldi    r3, 0
    csum_loop:
        ld     r4, [r1 + 0]
        add    r3, r4
        bcc    csum_nc
        addi   r3, r3, 1            ; end-around carry fold
    csum_nc:
        addi   r1, r1, 1
        addi   r2, r2, -1
        bne    csum_loop
        ld     r4, [r6 + 9]         ; 0xFFFF
        xor    r3, r4               ; ~sum (sets fz if 0x0000)
        ret

    cmp_my_ip:
        ld     r2, [r1 + 0]
        ld     r3, [r6 + 3]
        sub    r2, r3
        bne    cmi_ret
        ld     r2, [r1 + 1]
        ld     r3, [r6 + 4]
        sub    r2, r3
    cmi_ret:
        ret

    copy3:
        ldi    r3, 3
    c3_lp:
        ld     r4, [r1 + 0]
        st     r4, [r2 + 0]
        addi   r1, r1, 1
        addi   r2, r2, 1
        addi   r3, r3, -1
        bne    c3_lp
        ret
    """

    be_words, _ = byte_assemble(
        be_asm,
        consts={
            "RX_BUF": RX_BUF,
            "CFG_BASE": CFG_BASE,
            "G_CTRL": D.G_CTRL,
            "T0_CTRL": (0 << 5) | D.T_CTRL,
            "T1_CTRL": (1 << 5) | D.T_CTRL,
            "CRC0_VAL_LO": D.CRC0_BASE + 5,
            "CRC0_VAL_HI": D.CRC0_BASE + 6,
            "CRC0_FEED": D.CRC0_BASE + 7,
        },
    )
    assert len(be_words) <= CFG_BASE, f"BE firmware {len(be_words)} words overflows CFG_BASE={CFG_BASE}"

    # Station configuration + constants table placed at CFG_BASE (0x0F6..0x0FF)
    mac_words = list(struct.unpack("<3H", ETH_STATION_MAC))
    ip_words = list(struct.unpack("<2H", ETH_STATION_IP))
    cfg_words = [
        mac_words[0],     # +0: MY_MAC0
        mac_words[1],     # +1: MY_MAC1
        mac_words[2],     # +2: MY_MAC2
        ip_words[0],      # +3: MY_IP0
        ip_words[1],      # +4: MY_IP1
        DPLL0_CTRL_RUN,   # +5: DPLL0 active ctrl
        DPLL0_CTRL_RST,   # +6: DPLL0 reset+clear ctrl
        0x0000,           # +7: RX_LEN scratch
        0x8120,           # +8: EXT2_DMA CSR base
        0xFFFF,           # +9: 0xFFFF invert/init mask
    ]
    assert CFG_BASE + len(cfg_words) <= RX_BUF
    return tx_prog, rx_prog, be_words, cfg_words


# =============================================================================
# Live Cocotb RTL Simulation (executed inside iverilog/vvp when ETH10_COCOTB=1)
# =============================================================================
if os.environ.get("ETH10_COCOTB") == "1":
    import cocotb
    from cocotb.clock import Clock
    from cocotb.triggers import ClockCycles, RisingEdge

    SCK, CSN, MOSI = 7, 6, 5
    MISO = 7

    class LockableV02Host:
        """Bit-banged Host SPI Master that locks permanently once the autonomous session starts."""

        def __init__(self, dut, half: int = 3):
            self.dut = dut
            self.half = half
            self.ui = 1 << CSN
            self.locked = False
            self.boot_txns = 0
            self.session_txns = 0
            dut.ui_in.value = self.ui

        def lock_for_session(self):
            self.locked = True
            self.ui = 1 << CSN
            self.dut.ui_in.value = self.ui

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
            if self.locked:
                self.session_txns += 1
                raise RuntimeError("ZERO-HOST-TOUCH VIOLATION: Host SPI accessed after G_CTRL boot kick!")
            self.boot_txns += 1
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

        async def set_wheel(self, slots):
            tdm_cfg, w0, w1 = D.pack_wheel(slots)
            await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
            await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

        async def load_program(self, tid: int, asm_obj: V02Asm):
            await self.write(D.code_addr_lo(tid, 0), asm_obj.to_u16_words())

    @cocotb.test()
    async def sim_eth10_onchip_responder(dut):
        """Boot chip via SPI once, lock SPI idle forever, and exercise pure-wire Ethernet session."""
        cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
        dut.ena.value = 1
        dut.rst_n.value = 0
        dut.session_active.value = 0
        dut.uio_ext_oe.value = (1 << 4) | (1 << 5)   # Peer drives RD+=uio[4], RD-=uio[5]
        dut.uio_ext_val.value = 0                    # Idle (0, 0)
        host = LockableV02Host(dut, half=3)
        await ClockCycles(dut.clk, 10)
        dut.rst_n.value = 1
        await ClockCycles(dut.clk, 6)

        # === Phase 1: Boot / Load Phase ONLY (before G_CTRL) ===
        tx_prog, rx_prog, be_words, cfg_words = build_onchip_programs()

        await host.set_wheel([0, 1, 2])  # Exact 3 clks/slot = 50 ns half-bit = 10.000 Mbps!

        # Load Thread 0 (10BASE-T Manchester TX)
        await host.load_program(0, tx_prog)
        await host.write(D.thr_csr(0, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(0, D.T_DIV), 0)
        await host.write(D.thr_csr(0, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9))
        await host.write(D.thr_csr(0, D.T_LANECFG), 0)

        # Load Thread 1 (10BASE-T HW DPLL0 RX)
        await host.load_program(1, rx_prog)
        await host.write(D.thr_csr(1, D.T_PC_CFG), 0)
        await host.write(D.thr_csr(1, D.T_DIV), 0)
        await host.write(D.thr_csr(1, D.T_SHIFT), (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10))
        await host.write(D.thr_csr(1, D.T_LANEIN0), D.LANE_DPLL0_BIT)

        # Route TX differential pair: uio[0]=TD+, uio[1]=TD-
        await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
        await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))

        # Configure DPLL0 step & pins (Byte-Engine itself enables/resets DPLL0_CTRL!)
        await host.write(D.dpll_csr(0, 1), DPLL0_STEP_10M)
        await host.write(D.dpll_csr(0, 2), DPLL0_PINS_4_5)

        # Configure hardware CRC0 for IEEE 802.3 Ethernet CRC-32 (reflected poly 0xEDB88320)
        await host.write(D.csr_addr(D.CRC0_BASE + 0), CRC0_ETH32_CFG)
        await host.write(D.csr_addr(D.CRC0_BASE + 1), [0x8320, 0xEDB8, 0xFFFF, 0xFFFF])

        # Load Byte-Engine firmware (0x000..0x0F5) and station MAC/IP config (0x0F6..0x0FF)
        await host.write(D.BE_SRAM_BASE + 0x000, be_words)
        await host.write(D.BE_SRAM_BASE + CFG_BASE, cfg_words)

        # Kick G_CTRL to start the on-chip Byte-Engine — LAST host SPI write ever!
        await host.write(D.csr_addr(D.G_CTRL), 1 << 8)

        # === Phase 2: ZERO-HOST-TOUCH AUTONOMOUS SESSION (external pins ONLY!) ===
        host.lock_for_session()
        dut.session_active.value = 1

        # Give Byte-Engine ~250 clocks to complete its initial autonomous rearm_rx()
        await ClockCycles(dut.clk, 250)

        async def peer_send_nlp(count: int):
            """Drive IEEE 802.3 Normal Link Pulses (100 ns = 6 clks positive diff RD+=1, RD-=0)."""
            for _ in range(count):
                dut.uio_ext_val.value = 1 << 4
                await ClockCycles(dut.clk, 6)
                dut.uio_ext_val.value = 0
                await ClockCycles(dut.clk, 48)

        async def peer_send_manchester_frame(wire_bytes: bytes):
            """Drive IEEE 802.3 10BASE-T Manchester frame on RD+/RD- + TP_IDL + idle."""
            bits = [(b >> i) & 1 for b in wire_bytes for i in range(8)]
            for b in bits:
                p1, n1 = 1 - b, b
                dut.uio_ext_val.value = (p1 << 4) | (n1 << 5)
                await ClockCycles(dut.clk, 3)
                p2, n2 = b, 1 - b
                dut.uio_ext_val.value = (p2 << 4) | (n2 << 5)
                await ClockCycles(dut.clk, 3)
            # TP_IDL (18 clks positive diff = 300 ns) then idle (0, 0)
            dut.uio_ext_val.value = 1 << 4
            await ClockCycles(dut.clk, 18)
            dut.uio_ext_val.value = 0

        async def wait_external_tx_packet(timeout_clks: int = 12000) -> bool:
            """Observe ONLY external uio_oe[1:0] pins to detect a transmitted 10BASE-T frame."""
            saw_start = False
            for _ in range(timeout_clks):
                await RisingEdge(dut.clk)
                oe = int(dut.uio_oe.value) & 0x3
                if not saw_start:
                    if oe != 0:
                        saw_start = True
                else:
                    if oe == 0:
                        return True
            return False

        # Step 1: Peer sends 5 IEEE 802.3 Normal Link Pulses (must be ignored with 0 TX!)
        await peer_send_nlp(5)
        await ClockCycles(dut.clk, 400)
        assert (int(dut.uio_oe.value) & 0x3) == 0, "Spurious TX active after NLPs!"

        # Step 2: Peer sends 64-byte ARP Request ("Who has 192.168.10.1? Tell 192.168.10.2")
        arp_req_wire, _, _ = build_peer_arp_request(ETH_STATION_IP)
        await peer_send_manchester_frame(arp_req_wire)
        got_arp_reply = await wait_external_tx_packet(timeout_clks=15000)
        assert got_arp_reply, "Chip did not autonomously transmit ARP Reply on external pins!"

        # IEEE 802.3 Inter-Frame Gap (>= 96 bits = 576 clks) + RX re-arm margin
        await ClockCycles(dut.clk, 800)

        # Step 3: Peer sends 74-byte ICMP Echo Request (Ping)
        icmp_req_wire, _, _, _ = build_peer_icmp_echo_request()
        await peer_send_manchester_frame(icmp_req_wire)
        got_icmp_reply = await wait_external_tx_packet(timeout_clks=18000)
        assert got_icmp_reply, "Chip did not autonomously transmit ICMP Echo Reply on external pins!"

        # Inter-Frame Gap + RX re-arm margin
        await ClockCycles(dut.clk, 800)

        # Step 4: Negative control — ARP Request for WRONG IP (192.168.10.99) -> MUST drop (0 TX!)
        wrong_arp_wire, _, _ = build_peer_arp_request(ETH_WRONG_IP)
        await peer_send_manchester_frame(wrong_arp_wire)
        # Wait 6,500 clocks (~108 us, exceeding both ARP & ICMP turnaround latencies) watching uio_oe[1:0]
        spurious_tx = False
        for _ in range(6500):
            await RisingEdge(dut.clk)
            if (int(dut.uio_oe.value) & 0x3) != 0:
                spurious_tx = True
                break
        assert not spurious_tx, "Chip transmitted a spurious packet for wrong-IP ARP (192.168.10.99)!"

        # Step 5: Negative control — 1-bit-corrupted 64B ARP Request for VALID target IP (192.168.10.1)
        # Hardware CRC0 residue != 0xDEBB20E3 -> Byte-Engine MUST drop cleanly (0 TX, 0 host SPI!)
        bad_fcs_arp_wire, _, _, _ = build_peer_bad_fcs_arp_request(ETH_STATION_IP)
        await peer_send_manchester_frame(bad_fcs_arp_wire)
        spurious_tx_fcs = False
        for _ in range(6500):
            await RisingEdge(dut.clk)
            if (int(dut.uio_oe.value) & 0x3) != 0:
                spurious_tx_fcs = True
                break
        assert not spurious_tx_fcs, (
            "Chip transmitted a spurious packet for 1-bit-corrupted-FCS ARP (192.168.10.1)!"
        )
        assert host.session_txns == 0, f"Host SPI transactions during session: {host.session_txns}"


# =============================================================================
# Pure External-Pin VCD Parser, Manchester Decoder, Latency & TShark Validator
# =============================================================================
def parse_vcd_external_pins(vcd_path: Path) -> Dict[str, List[int]]:
    """Sample ONLY external top-level pins on rising clk (zero internal signals)."""
    wanted = {
        "clk", "rst_n", "ui_in", "uio_in", "uio_out", "uio_oe",
        "uio_contention", "uo_out", "session_active",
    }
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
                    if len(parts) >= 5 and scope_stack == ["tb_eth10"]:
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


def analyze_rx_activity_windows(samples: Dict[str, List[int]]) -> List[Dict[str, int]]:
    """Find contiguous RX carrier bursts (NLPs & Ethernet frames) on external uio_in[5:4]."""
    uin = samples["uio_in"]
    sess = samples["session_active"]
    windows: List[Dict[str, int]] = []
    in_win = False
    win_start = 0
    for i, (v, s) in enumerate(zip(uin, sess)):
        if not s:
            continue
        diff_act = ((v >> 4) & 1) != ((v >> 5) & 1)
        if diff_act and not in_win:
            in_win = True
            win_start = i
        elif not diff_act and in_win:
            in_win = False
            windows.append({"start_cycle": win_start, "end_cycle": i, "cycles": i - win_start})
    if in_win:
        windows.append({"start_cycle": win_start, "end_cycle": len(uin), "cycles": len(uin) - win_start})
    return windows


def decode_tx_manchester_frames(samples: Dict[str, List[int]]) -> List[Dict[str, Any]]:
    """Decode all 10BASE-T TX Manchester frames purely from external uio_out[1:0] & uio_oe[1:0]."""
    uout = samples["uio_out"]
    uoe = samples["uio_oe"]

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

    assert oe_unpaired == 0, f"10BASE-T TX OE pairing violated on {oe_unpaired} cycles"

    decoded: List[Dict[str, Any]] = []
    for lo, hi in windows:
        active = [
            ((uout[i] >> 0) & 1, (uout[i] >> 1) & 1, (uoe[i] >> 0) & 1, (uoe[i] >> 1) & 1)
            for i in range(lo, hi)
        ]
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
        assert len(bits) % 8 == 0, f"Decoded TX bit count {len(bits)} not byte-aligned"

        tail_hi = min(len(uout), hi + 20)
        clean_eof_hiz = all(((uoe[i] & 0x3) == 0 and (uout[i] & 0x3) == 0) for i in range(hi, tail_hi))
        assert clean_eof_hiz, "10BASE-T TX did not release to clean Hi-Z after TP_IDL"

        raw_bytes = bytes(sum(bits[8 * k + b] << b for b in range(8)) for k in range(len(bits) // 8))
        assert len(raw_bytes) >= 8 and raw_bytes[:7] == b"\x55" * 7 and raw_bytes[7] == 0xD5, (
            f"Invalid IEEE 802.3 preamble/SFD: {raw_bytes[:8].hex()}"
        )
        decoded.append({
            "start_cycle": lo,
            "end_cycle": hi,
            "active_cycles": len(active),
            "tp_idl_cycles": tp_idl_cycles,
            "clean_eof_hiz": clean_eof_hiz,
            "diff_violations": diff_viol,
            "preamble_sfd_hex": raw_bytes[:8].hex(),
            "eth_frame": raw_bytes[8:],
        })
    return decoded


def verify_zero_host_spi_from_vcd(samples: Dict[str, List[int]]) -> Dict[str, int]:
    """Verify purely from external ui_in[6:7] pins that Host SPI stayed 100% idle during session."""
    ui = samples["ui_in"]
    sess = samples["session_active"]
    session_cycles = 0
    csn_low_cycles = 0
    sck_high_cycles = 0
    spi_txns = 0
    prev_csn = 1
    for v, s in zip(ui, sess):
        if not s:
            prev_csn = (v >> 6) & 1
            continue
        session_cycles += 1
        csn = (v >> 6) & 1
        sck = (v >> 7) & 1
        if csn == 0:
            csn_low_cycles += 1
            if prev_csn == 1:
                spi_txns += 1
        if sck == 1:
            sck_high_cycles += 1
        prev_csn = csn
    return {
        "session_cycles": session_cycles,
        "host_spi_transactions_during_session": spi_txns,
        "csn_low_cycles_during_session": csn_low_cycles,
        "sck_high_cycles_during_session": sck_high_cycles,
    }


def write_pcap_ethernet_multi(pcap_path: Path, frames: Sequence[bytes]) -> None:
    """Write a multi-packet PCAP (LINKTYPE_ETHERNET = 1)."""
    pcap_path.parent.mkdir(parents=True, exist_ok=True)
    buf = bytearray(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
    for idx, frame in enumerate(frames):
        buf += struct.pack("<IIII", 1735344000, 100000 + idx * 1000, len(frame), len(frame))
        buf += frame
    pcap_path.write_bytes(bytes(buf))


def run_tshark_validate(pcap_path: Path) -> Tuple[List[Dict[str, str]], str, str]:
    """Run `/usr/bin/tshark` with forced FCS & IPv4/ICMP checksum validation."""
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
        "ip.id",
        "ip.src",
        "ip.dst",
        "ip.proto",
        "ip.checksum",
        "ip.checksum.status",
        "icmp.type",
        "icmp.code",
        "icmp.checksum",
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

    ps = subprocess.run(base_cmd, capture_output=True, text=True, timeout=30)
    if ps.returncode != 0:
        raise RuntimeError(f"tshark summary failed: {ps.stderr}")
    summary_clean = "\n".join(ln.strip() for ln in ps.stdout.splitlines() if ln.strip())

    pv = subprocess.run(base_cmd + ["-V"], capture_output=True, text=True, timeout=30)
    if pv.returncode != 0:
        raise RuntimeError(f"tshark -V failed: {pv.stderr}")
    return rows, summary_clean, pv.stdout


# =============================================================================
# Live RTL Compilation, Simulation Cache, and Structured JSON Report Writer
# =============================================================================
_SIM_CACHE: Dict[str, Any] = {}
_REPORT_CHECKS: Dict[str, Any] = {}
_START_TIME = time.monotonic()


def _cocotb_cfg(*args: str) -> str:
    return subprocess.check_output(["python3", "-m", "cocotb_tools.config", *args], text=True).strip()


def _get_tool_version(cmd: List[str]) -> str:
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.splitlines()[0].strip() if out else "unknown"
    except Exception:
        return "unknown"


def _ensure_live_sim() -> Dict[str, Any]:
    if "error" in _SIM_CACHE:
        raise _SIM_CACHE["error"]
    if "data" in _SIM_CACHE:
        return _SIM_CACHE["data"]
    try:
        data = _run_live_sim()
        _SIM_CACHE["data"] = data
        return data
    except Exception as exc:
        _SIM_CACHE["error"] = exc
        raise


def _run_live_sim() -> Dict[str, Any]:
    WORK_DIR.mkdir(parents=True, exist_ok=True)
    tb_v = WORK_DIR / "tb_eth10.v"
    tb_v.write_text(TB_ETH10_VERILOG, encoding="utf-8")
    vvp_path = WORK_DIR / "tb_eth10.vvp"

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
            f"-I{_RTL_DIR}", "-s", "tb_eth10",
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

    env = os.environ.copy()
    env["PYGPI_PYTHON_BIN"] = pybin
    env["GPI_USERS"] = f"{libpython};{pygpi_ep}"
    env["ETH10_COCOTB"] = "1"
    env["COCOTB_TEST_MODULES"] = "test_eth10_onchip_responder"
    env["COCOTB_TOPLEVEL"] = "tb_eth10"
    env["COCOTB_RESULTS_FILE"] = str(WORK_DIR / "results.xml")
    env["COCOTB_LOG_LEVEL"] = "WARNING"
    env["PYTHONPATH"] = f"{_THIS_DIR}:{_SW_DIR}:{_V01_SW_DIR}:{env.get('PYTHONPATH', '')}"

    p = subprocess.run(
        ["vvp", "-m", vpi_entry, str(vvp_path)],
        cwd=WORK_DIR,
        env=env,
        capture_output=True,
        text=True,
        timeout=90,
    )
    vcd_path = WORK_DIR / "eth10_onchip.vcd"
    if p.returncode != 0 or not vcd_path.exists():
        raise RuntimeError(
            f"Simulation failed (rc={p.returncode}):\nstdout:\n{p.stdout[-1200:]}\nstderr:\n{p.stderr[-1200:]}"
        )
    xml_txt = (WORK_DIR / "results.xml").read_text(encoding="utf-8")
    if "<failure" in xml_txt or "<error" in xml_txt:
        raise RuntimeError(f"Cocotb reported failure:\n{xml_txt[-1500:]}")

    samples = parse_vcd_external_pins(vcd_path)
    spi_stats = verify_zero_host_spi_from_vcd(samples)
    rx_windows = analyze_rx_activity_windows(samples)
    tx_frames = decode_tx_manchester_frames(samples)
    contention_cycles = sum(1 for c in samples["uio_contention"] if c != 0)

    pcap_path = WORK_DIR / "eth10_onchip_replies.pcap"
    write_pcap_ethernet_multi(pcap_path, [f["eth_frame"] for f in tx_frames])
    tshark_rows, tshark_summary, tshark_verbose = run_tshark_validate(pcap_path)

    tx_prog, rx_prog, be_words, cfg_words = build_onchip_programs()

    # Classify RX bursts: NLPs (~6 clks) vs real Ethernet frames (>1000 clks)
    nlp_windows = [w for w in rx_windows if w["cycles"] < 30]
    eth_rx_windows = [w for w in rx_windows if w["cycles"] >= 1000]

    # Measure exact wire-to-wire turnaround latencies (RX end -> TX start)
    arp_turnaround_clks = (
        tx_frames[0]["start_cycle"] - eth_rx_windows[0]["end_cycle"]
        if len(tx_frames) >= 1 and len(eth_rx_windows) >= 1
        else None
    )
    icmp_turnaround_clks = (
        tx_frames[1]["start_cycle"] - eth_rx_windows[1]["end_cycle"]
        if len(tx_frames) >= 2 and len(eth_rx_windows) >= 2
        else None
    )

    return {
        "vcd_path": str(vcd_path),
        "pcap_path": str(pcap_path),
        "samples_count": len(samples["uio_in"]),
        "spi_stats": spi_stats,
        "contention_cycles": contention_cycles,
        "nlp_windows": nlp_windows,
        "eth_rx_windows": eth_rx_windows,
        "tx_frames": tx_frames,
        "tshark_rows": tshark_rows,
        "tshark_summary": tshark_summary,
        "tshark_verbose": tshark_verbose,
        "firmware": {
            "byte_engine_code_words": len(be_words),
            "station_config_words": len(cfg_words),
            "sram3_total_words_used": len(be_words) + len(cfg_words),
            "sram3_capacity_words": 512,
            "t0_tx_vliw_insns": len(tx_prog.to_u16_words()) // 2,
            "t1_rx_vliw_insns": len(rx_prog.to_u16_words()) // 2,
        },
        "latency": {
            "arp_turnaround_clocks": arp_turnaround_clks,
            "arp_turnaround_ns": round(arp_turnaround_clks * CLK_NS, 2) if arp_turnaround_clks is not None else None,
            "icmp_turnaround_clocks": icmp_turnaround_clks,
            "icmp_turnaround_ns": round(icmp_turnaround_clks * CLK_NS, 2) if icmp_turnaround_clks is not None else None,
        },
    }


def _write_summary_json() -> None:
    if not _REPORT_CHECKS or "data" not in _SIM_CACHE:
        return
    data = _SIM_CACHE["data"]
    passed = sum(1 for v in _REPORT_CHECKS.values() if v.get("pass"))
    total = len(_REPORT_CHECKS)
    payload = {
        "suite": "100% On-Chip Byte-Engine 10BASE-T Ethernet ARP + ICMP Echo Responder (v0.3.5)",
        "rtl_target": "frozen v0.3.3 RTL (tt_um_lucasew0_braavos_v02, live iverilog VCD, external pins only)",
        "tools": {
            "tshark": _get_tool_version([TSHARK, "--version"]),
            "iverilog": _get_tool_version(["iverilog", "-V"]),
        },
        "summary": {
            "tests_passed": passed,
            "tests_total": total,
            "all_pass": passed == total and total > 0,
            "elapsed_s": round(time.monotonic() - _START_TIME, 2),
        },
        "zero_host_touch": data["spi_stats"],
        "firmware": data["firmware"],
        "turnaround_latency": data["latency"],
        "wire_integrity": {
            "vcd_cycles": data["samples_count"],
            "contention_cycles": data["contention_cycles"],
            "nlps_sent_and_ignored": len(data["nlp_windows"]),
            "rx_ethernet_frames_sent": len(data["eth_rx_windows"]),
            "tx_ethernet_frames_captured": len(data["tx_frames"]),
            "diff_violations": sum(f["diff_violations"] for f in data["tx_frames"]),
        },
        "tshark_summary": data["tshark_summary"].splitlines(),
        "checks": _REPORT_CHECKS,
    }
    RESULTS_JSON.parent.mkdir(parents=True, exist_ok=True)
    RESULTS_JSON.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


atexit.register(_write_summary_json)


# =============================================================================
# Independent External-Pin Verification Tests (pytest + standalone)
# =============================================================================
def test_zero_host_spi_and_nlp_rejection():
    """Verify 0 host SPI transactions during session, 0 contention, and 5 NLPs cleanly ignored."""
    data = _ensure_live_sim()
    spi = data["spi_stats"]
    assert spi["session_cycles"] > 10_000, f"Unexpectedly short session: {spi}"
    assert spi["host_spi_transactions_during_session"] == 0, f"Host SPI active during session: {spi}"
    assert spi["csn_low_cycles_during_session"] == 0, f"CSN went low during session: {spi}"
    assert spi["sck_high_cycles_during_session"] == 0, f"SCK toggled during session: {spi}"
    assert data["contention_cycles"] == 0, f"Bus contention on {data['contention_cycles']} cycles"
    assert len(data["nlp_windows"]) == 5, f"Expected 5 NLPs on RX pins, saw {len(data['nlp_windows'])}"
    assert len(data["eth_rx_windows"]) == 4, (
        f"Expected 4 RX Ethernet frames (ARP, ICMP, wrong-IP ARP, bad-FCS ARP), saw {len(data['eth_rx_windows'])}"
    )
    # Confirm first TX started ONLY after first real Ethernet frame (ARP), never during the 5 NLPs
    assert data["tx_frames"][0]["start_cycle"] > data["eth_rx_windows"][0]["end_cycle"]

    _REPORT_CHECKS["zero_host_spi_and_nlp_rejection"] = {
        "pass": True,
        "host_spi_transactions_during_session": spi["host_spi_transactions_during_session"],
        "session_cycles": spi["session_cycles"],
        "nlps_ignored": len(data["nlp_windows"]),
        "contention_cycles": data["contention_cycles"],
    }


def test_onchip_arp_reply_tshark():
    """Verify Packet 1 is an autonomous on-chip 64-byte ARP Reply with Good FCS via `tshark`."""
    data = _ensure_live_sim()
    assert len(data["tx_frames"]) == 2, f"Expected 2 TX frames total, got {len(data['tx_frames'])}"
    arp_tx = data["tx_frames"][0]
    arp_row = data["tshark_rows"][0]

    assert len(arp_tx["eth_frame"]) == 64, f"ARP Reply length {len(arp_tx['eth_frame'])} != 64"
    assert arp_tx["diff_violations"] == 0
    assert arp_tx["clean_eof_hiz"] is True
    assert arp_row["eth.type"].lower() == "0x0806", f"Bad ARP eth.type: {arp_row}"
    assert arp_row["eth.fcs.status"] == "1", f"ARP Reply FCS bad: {arp_row}"
    assert arp_row["arp.opcode"] == "2", f"Expected ARP Reply opcode=2: {arp_row}"
    assert arp_row["eth.src"].lower() == "02:42:ac:11:00:01"
    assert arp_row["eth.dst"].lower() == "02:42:ac:11:00:02"
    assert arp_row["arp.src.hw_mac"].lower() == "02:42:ac:11:00:01"
    assert arp_row["arp.src.proto_ipv4"] == "192.168.10.1"
    assert arp_row["arp.dst.hw_mac"].lower() == "02:42:ac:11:00:02"
    assert arp_row["arp.dst.proto_ipv4"] == "192.168.10.2"

    _REPORT_CHECKS["onchip_arp_reply_tshark"] = {
        "pass": True,
        "frame_len": len(arp_tx["eth_frame"]),
        "preamble_sfd_hex": arp_tx["preamble_sfd_hex"],
        "tp_idl_cycles": arp_tx["tp_idl_cycles"],
        "turnaround_clocks": data["latency"]["arp_turnaround_clocks"],
        "turnaround_ns": data["latency"]["arp_turnaround_ns"],
        "eth_fcs": arp_row["eth.fcs"],
        "eth_fcs_status": arp_row["eth.fcs.status"],
        "arp_opcode": arp_row["arp.opcode"],
        "arp_src_mac": arp_row["arp.src.hw_mac"],
        "arp_src_ip": arp_row["arp.src.proto_ipv4"],
        "arp_dst_mac": arp_row["arp.dst.hw_mac"],
        "arp_dst_ip": arp_row["arp.dst.proto_ipv4"],
    }


def test_onchip_icmp_echo_reply_tshark():
    """Verify Packet 2 is an autonomous on-chip 74-byte ICMP Echo Reply with Good checksums & FCS."""
    data = _ensure_live_sim()
    assert len(data["tx_frames"]) == 2, f"Expected 2 TX frames total, got {len(data['tx_frames'])}"
    icmp_tx = data["tx_frames"][1]
    icmp_row = data["tshark_rows"][1]
    _, _, _, req_ip_csum = build_peer_icmp_echo_request()

    assert len(icmp_tx["eth_frame"]) == 74, f"ICMP Reply length {len(icmp_tx['eth_frame'])} != 74"
    assert icmp_tx["diff_violations"] == 0
    assert icmp_tx["clean_eof_hiz"] is True
    assert icmp_row["eth.type"].lower() == "0x0800", f"Bad IPv4 eth.type: {icmp_row}"
    assert icmp_row["eth.fcs.status"] == "1", f"ICMP Reply FCS bad: {icmp_row}"
    assert icmp_row["eth.src"].lower() == "02:42:ac:11:00:01"
    assert icmp_row["eth.dst"].lower() == "02:42:ac:11:00:02"
    assert icmp_row["ip.src"] == "192.168.10.1" and icmp_row["ip.dst"] == "192.168.10.2"
    assert icmp_row["ip.proto"] == "1"
    assert icmp_row["ip.checksum.status"] == "1", f"IPv4 checksum failed: {icmp_row}"
    # Verify IPv4 header checksum genuinely changed from request (proving live on-chip recompute)
    reply_ip_csum = int(icmp_row["ip.checksum"], 0)
    assert reply_ip_csum != req_ip_csum, (
        f"IPv4 header checksum unchanged (0x{reply_ip_csum:04X}) — IP ID update/recompute missing!"
    )
    assert icmp_row["icmp.type"] == "0" and icmp_row["icmp.code"] == "0", (
        f"Expected ICMP Echo Reply (0/0): {icmp_row}"
    )
    assert icmp_row["icmp.checksum.status"] == "1", f"ICMP checksum failed: {icmp_row}"
    assert int(icmp_row["icmp.ident"], 0) == ICMP_PING_ID
    assert int(icmp_row["icmp.seq"], 0) == ICMP_PING_SEQ
    assert icmp_row["data.data"].lower() == ICMP_PING_PAYLOAD.hex().lower()
    assert data["tshark_verbose"].count("[FCS Status: Good]") == 2

    _REPORT_CHECKS["onchip_icmp_echo_reply_tshark"] = {
        "pass": True,
        "frame_len": len(icmp_tx["eth_frame"]),
        "preamble_sfd_hex": icmp_tx["preamble_sfd_hex"],
        "tp_idl_cycles": icmp_tx["tp_idl_cycles"],
        "turnaround_clocks": data["latency"]["icmp_turnaround_clocks"],
        "turnaround_ns": data["latency"]["icmp_turnaround_ns"],
        "eth_fcs": icmp_row["eth.fcs"],
        "eth_fcs_status": icmp_row["eth.fcs.status"],
        "ip_id": icmp_row["ip.id"],
        "ip_src": icmp_row["ip.src"],
        "ip_dst": icmp_row["ip.dst"],
        "ip_checksum": icmp_row["ip.checksum"],
        "ip_checksum_status": icmp_row["ip.checksum.status"],
        "icmp_type": icmp_row["icmp.type"],
        "icmp_code": icmp_row["icmp.code"],
        "icmp_checksum": icmp_row["icmp.checksum"],
        "icmp_checksum_status": icmp_row["icmp.checksum.status"],
        "icmp_ident": icmp_row["icmp.ident"],
        "icmp_seq": icmp_row["icmp.seq"],
        "payload_ascii": ICMP_PING_PAYLOAD.decode("ascii"),
    }


def test_onchip_wrong_ip_arp_dropped():
    """Verify negative control: ARP Request for wrong IP (192.168.10.99) triggers 0 TX packets."""
    data = _ensure_live_sim()
    assert len(data["eth_rx_windows"]) == 4
    wrong_rx_end = data["eth_rx_windows"][2]["end_cycle"]
    tx_after_wrong_arp = [f for f in data["tx_frames"] if f["start_cycle"] >= wrong_rx_end]
    assert len(tx_after_wrong_arp) == 0, f"Spurious TX after wrong-IP ARP: {tx_after_wrong_arp}"
    assert len(data["tx_frames"]) == 2

    _REPORT_CHECKS["onchip_wrong_ip_arp_dropped"] = {
        "pass": True,
        "wrong_target_ip": "192.168.10.99",
        "spurious_tx_packets": len(tx_after_wrong_arp),
        "total_tx_packets": len(data["tx_frames"]),
    }


def test_onchip_bad_fcs_dropped():
    """Verify negative control: 1-bit-corrupted 64B ARP for valid IP (192.168.10.1) is rejected by HW CRC0."""
    data = _ensure_live_sim()
    spi = data["spi_stats"]
    assert spi["host_spi_transactions_during_session"] == 0, f"Host SPI active during session: {spi}"
    assert len(data["eth_rx_windows"]) == 4
    _, _, _, bad_residue = build_peer_bad_fcs_arp_request(ETH_STATION_IP)
    assert bad_residue != 0xDEBB20E3

    bad_fcs_rx_end = data["eth_rx_windows"][3]["end_cycle"]
    watch_cycles = data["samples_count"] - bad_fcs_rx_end
    assert watch_cycles >= 6500, f"Post-frame watch window too short: {watch_cycles} clks"

    tx_after_bad_fcs = [f for f in data["tx_frames"] if f["start_cycle"] >= bad_fcs_rx_end]
    assert len(tx_after_bad_fcs) == 0, f"Spurious TX after bad-FCS ARP: {tx_after_bad_fcs}"
    assert len(data["tx_frames"]) == 2

    _REPORT_CHECKS["onchip_bad_fcs_dropped"] = {
        "pass": True,
        "target_ip": "192.168.10.1",
        "corrupted_frame_byte_index": 63,
        "flipped_bit_mask": "0x01",
        "expected_good_crc32_residue": "0xDEBB20E3",
        "corrupted_crc32_residue": f"0x{bad_residue:08X}",
        "post_frame_watch_cycles": watch_cycles,
        "host_spi_transactions_during_session": spi["host_spi_transactions_during_session"],
        "spurious_tx_packets": len(tx_after_bad_fcs),
        "total_tx_packets": len(data["tx_frames"]),
    }


def main() -> int:
    tests = [
        test_zero_host_spi_and_nlp_rejection,
        test_onchip_arp_reply_tshark,
        test_onchip_icmp_echo_reply_tshark,
        test_onchip_wrong_ip_arp_dropped,
        test_onchip_bad_fcs_dropped,
    ]
    failed = 0
    for fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            print(f"[PASS] {fn.__name__:<40s} ({time.monotonic() - t0:.2f}s)")
        except Exception as exc:
            failed += 1
            print(f"[FAIL] {fn.__name__:<40s} ({time.monotonic() - t0:.2f}s): {exc}")
    _write_summary_json()
    if "data" in _SIM_CACHE:
        d = _SIM_CACHE["data"]
        fw = d["firmware"]
        lat = d["latency"]
        print(
            f"\nFirmware: {fw['byte_engine_code_words']} BE code words + {fw['station_config_words']} cfg words "
            f"= {fw['sram3_total_words_used']}/512 SRAM #3 words "
            f"(T0 TX={fw['t0_tx_vliw_insns']} insns, T1 RX={fw['t1_rx_vliw_insns']} insns)"
        )
        print(
            f"Turnaround Latency: ARP={lat['arp_turnaround_clocks']} clks ({lat['arp_turnaround_ns']} ns), "
            f"ICMP={lat['icmp_turnaround_clocks']} clks ({lat['icmp_turnaround_ns']} ns)"
        )
        print(f"Host SPI txns during session: {d['spi_stats']['host_spi_transactions_during_session']}")
        print("tshark summary:\n" + d["tshark_summary"])
    print(
        f"\n100% On-Chip 10BASE-T Ethernet Responder Suite: {len(tests) - failed}/{len(tests)} PASS "
        f"(JSON -> {RESULTS_JSON})"
    )
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
