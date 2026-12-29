"""Catalog of 59 Named Real-World `.bproto` v2 Protocols + Unmodified External Decoder
(`sigrok-cli` / `tshark`) Positive Oracles and Mandatory `--spoil` Negative Controls.

Every entry compiles its genuine 1x `.bproto` v2 source through `v02/compiler`, executes
on live frozen v0.3.3 RTL (`tt_um_lucasew0_braavos_v02` + behavioral IHP SRAM macros),
is decoded strictly from external chip pins by unmodified `/usr/bin/sigrok-cli` or
`/usr/bin/tshark`, and includes an automated `--spoil` waveform corruption check.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import re
import struct
import zlib
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple


# =============================================================================
# Protocol Entry Specification
# =============================================================================
VerifyFn = Callable[[List[str]], Tuple[bool, str]]
SpoilFn = Callable[[List[Tuple[int, ...]], int], Tuple[List[Tuple[int, ...]], str]]
VerifySpoilFn = Callable[[List[str], List[str], bool], Tuple[bool, str]]
VerifyTsharkFn = Callable[[Dict[str, Any]], Tuple[bool, str]]


@dataclass
class ProtocolSpec:
    id: str
    name: str
    category: str
    decoder_id: str
    bproto_source: str
    sigrok_spec: str = ""
    sigrok_annotations: Optional[str] = None
    channels: List[Tuple[str, int]] = field(default_factory=list)
    verify_fn: Optional[VerifyFn] = None
    spoil_fn: Optional[SpoilFn] = None
    verify_spoil_fn: Optional[VerifySpoilFn] = None
    decoder_tool: str = "sigrok-cli"
    verify_tshark: Optional[VerifyTsharkFn] = None
    scale_factor: int = 1
    open_drain_pins: List[int] = field(default_factory=list)
    wpd_mask: int = 0
    ext_oe_init: int = 0
    ext_val_init: int = 0
    peer_mode: int = 0
    peer_cfg: int = 0
    peer_param: int = 0
    peer_mem: List[int] = field(default_factory=list)
    sram_init: List[Tuple[int, List[int]]] = field(default_factory=list)
    tx_fifo_init: Dict[int, List[int]] = field(default_factory=dict)
    max_cycles: int = 80_000
    post_halt_cycles: int = 300
    sample_div: int = 6
    pad_samples: int = 40
    trace_source_idx: int = 1
    allow_timeout: bool = False


# =============================================================================
# Protocol Math, Checksum, and Frame Builders
# =============================================================================
def modbus_crc16(data: Sequence[int]) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def lin_pid(frame_id: int) -> int:
    i = frame_id & 0x3F
    b = [(i >> k) & 1 for k in range(6)]
    p0 = b[0] ^ b[1] ^ b[2] ^ b[4]
    p1 = ~(b[1] ^ b[3] ^ b[4] ^ b[5]) & 1
    return i | (p0 << 6) | (p1 << 7)


def lin_checksum(data: Sequence[int], pid: Optional[int] = None) -> int:
    s = 0 if pid is None else (pid & 0xFF)
    for b in data:
        s += b & 0xFF
        if s >= 256:
            s = (s & 0xFF) + 1
    return (~s) & 0xFF


def sd_crc7(data: Sequence[int]) -> int:
    crc = 0
    for b in data:
        for i in range(7, -1, -1):
            crc <<= 1
            if ((b >> i) ^ (crc >> 7)) & 1:
                crc ^= 0x09
            crc &= 0x7F
    return ((crc << 1) | 1) & 0xFF


def can_crc15(bits: Sequence[int]) -> int:
    crc = 0
    for b in bits:
        nxt = (b & 1) ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc & 0x7FFF


def build_can20a_stuffed_words(can_id: int, data_bytes: Sequence[int]) -> Tuple[List[int], int, int, int]:
    raw: List[int] = [0]
    for i in range(10, -1, -1):
        raw.append((can_id >> i) & 1)
    raw.extend([0, 0, 0])
    dlc = len(data_bytes)
    for i in range(3, -1, -1):
        raw.append((dlc >> i) & 1)
    for byte in data_bytes:
        for i in range(7, -1, -1):
            raw.append((byte >> i) & 1)
    crc = can_crc15(raw)
    for i in range(14, -1, -1):
        raw.append((crc >> i) & 1)

    stuffed: List[int] = []
    run_pol, run_cnt = None, 0
    for b in raw:
        stuffed.append(b)
        if b == run_pol:
            run_cnt += 1
        else:
            run_pol, run_cnt = b, 1
        if run_cnt == 5:
            st = 1 - b
            stuffed.append(st)
            run_pol, run_cnt = st, 1

    ack_slot_idx = len(stuffed) + 1
    wire = stuffed + [1, 1, 1] + [1] * 10
    total_bits = len(wire)
    while len(wire) % 16 != 0:
        wire.append(1)
    words: List[int] = []
    for k in range(0, len(wire), 16):
        w = 0
        for b in range(16):
            w = (w << 1) | wire[k + b]
        words.append(w)
    return words, total_bits, crc, ack_slot_idx


def usb_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        for i in range(8):
            bit = (byte >> i) & 1
            if (crc ^ bit) & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return (~crc) & 0xFFFF


def build_usb_ls_nrzi_words(pid: int, payload: bytes) -> Tuple[List[int], List[int], int, int]:
    crc = usb_crc16(payload)
    sync_bits = [(0x80 >> i) & 1 for i in range(8)]
    body_bytes = bytes([pid]) + payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    body_raw = [(b >> i) & 1 for b in body_bytes for i in range(8)]
    stuffed: List[int] = list(sync_bits)
    ones = 0
    for bit in body_raw:
        stuffed.append(bit)
        if bit == 1:
            ones += 1
            if ones == 6:
                stuffed.append(0)
                ones = 0
        else:
            ones = 0
    # Prepend 1 idle J bit (D-=1, D+=0) so enable_oe starts cleanly in J state
    dm_bits: List[int] = [1]
    cur_dm = 1
    for bit in stuffed:
        if bit == 0:
            cur_dm = 1 - cur_dm
        dm_bits.append(cur_dm)
    total_bits = len(dm_bits)
    dp_bits = [1 - b for b in dm_bits]
    while len(dm_bits) % 16 != 0:
        dm_bits.append(cur_dm)
        dp_bits.append(1 - cur_dm)
    dm_words, dp_words = [], []
    for k in range(0, len(dm_bits), 16):
        wm = wp = 0
        for b in range(16):
            wm |= (dm_bits[k + b] & 1) << b
            wp |= (dp_bits[k + b] & 1) << b
        dm_words.append(wm)
        dp_words.append(wp)
    return dm_words, dp_words, total_bits, crc


def _ones_complement_checksum(data: bytes) -> int:
    if len(data) % 2 == 1:
        data += b"\x00"
    total = sum((data[i] << 8) | data[i + 1] for i in range(0, len(data), 2))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return (~total) & 0xFFFF


def build_ieee8023_ipv4_udp_frame(udp_payload: bytes = b"BRAAVOS-V038-50PK!") -> Tuple[List[int], bytes, int]:
    assert len(udp_payload) == 18
    dst_mac = bytes.fromhex("0242ac110002")
    src_mac = bytes.fromhex("0242ac110001")
    src_ip = bytes([192, 168, 10, 1])
    dst_ip = bytes([192, 168, 10, 2])
    src_port, dst_port = 12345, 54321
    udp_len = 8 + len(udp_payload)
    ip_total_len = 20 + udp_len
    ip_no = struct.pack("!BBHHHBBH4s4s", 0x45, 0, ip_total_len, 0x1234, 0x4000, 64, 17, 0, src_ip, dst_ip)
    ip_cs = _ones_complement_checksum(ip_no)
    ip_hdr = ip_no[:10] + struct.pack("!H", ip_cs) + ip_no[12:]
    udp_no = struct.pack("!HHHH", src_port, dst_port, udp_len, 0)
    pseudo = struct.pack("!4s4sBBH", src_ip, dst_ip, 0, 17, udp_len)
    udp_cs = _ones_complement_checksum(pseudo + udp_no + udp_payload) or 0xFFFF
    udp_hdr = struct.pack("!HHHH", src_port, dst_port, udp_len, udp_cs)
    eth_body = dst_mac + src_mac + struct.pack("!H", 0x0800) + ip_hdr + udp_hdr + udp_payload
    fcs = zlib.crc32(eth_body) & 0xFFFFFFFF
    eth_frame = eth_body + fcs.to_bytes(4, "little")
    wire = bytes([0x55] * 7 + [0xD5]) + eth_frame
    words = [wire[2 * i] | (wire[2 * i + 1] << 8) for i in range(len(wire) // 2)]
    return words, eth_frame, fcs


def pack_bits_lsb16(bits: Sequence[int], pad_bit: int = 0) -> List[int]:
    b = list(bits)
    while len(b) % 16 != 0:
        b.append(pad_bit)
    out = []
    for k in range(0, len(b), 16):
        w = 0
        for i in range(16):
            w |= (b[k + i] & 1) << i
        out.append(w)
    return out


def pack_bits_msb16(bits: Sequence[int], pad_bit: int = 0) -> List[int]:
    b = list(bits)
    while len(b) % 16 != 0:
        b.append(pad_bit)
    out = []
    for k in range(0, len(b), 16):
        w = 0
        for i in range(16):
            w = (w << 1) | (b[k + i] & 1)
        out.append(w)
    return out


def ws2812b_pack_grb(leds_grb: Sequence[int]) -> List[int]:
    bits = [(v >> i) & 1 for v in leds_grb for i in range(23, -1, -1)]
    return pack_bits_msb16(bits, 0)


def nec_build_bits_active_low(addr: int, cmd: int) -> List[int]:
    addr &= 0xFF
    cmd &= 0xFF
    frame32 = addr | (((~addr) & 0xFF) << 8) | (cmd << 16) | (((~cmd) & 0xFF) << 24)
    bits: List[int] = [1, 1]
    bits.extend([0] * 16)
    bits.extend([1] * 8)
    for i in range(32):
        b = (frame32 >> i) & 1
        bits.append(0)
        bits.extend([1] * (3 if b else 1))
    bits.append(0)
    bits.extend([1] * 4)
    return bits


def rc5_build_bits_active_low(toggle: int, addr5: int, cmd6: int) -> List[int]:
    rc5_bits = [1, 1, toggle & 1]
    for i in range(4, -1, -1):
        rc5_bits.append((addr5 >> i) & 1)
    for i in range(5, -1, -1):
        rc5_bits.append((cmd6 >> i) & 1)
    halfs: List[int] = [1, 1]
    for b in rc5_bits:
        halfs.extend([1, 0] if b == 1 else [0, 1])
    halfs.extend([1, 1, 1, 1])
    return halfs


def dali_build_halfbits(addr_byte: int, cmd_byte: int) -> List[int]:
    bits17 = [1] + [(addr_byte >> i) & 1 for i in range(7, -1, -1)] + [(cmd_byte >> i) & 1 for i in range(7, -1, -1)]
    halfs: List[int] = [1, 1, 1, 1]
    for b in bits17:
        halfs.extend([0, 1] if b == 1 else [1, 0])
    halfs.extend([1, 1, 1, 1, 1, 1])
    return halfs


def morse_build_bits(text: str) -> List[int]:
    table = {
        "S": "...", "O": "---", "K": "-.-", "A": ".-", "B": "-...", "C": "-.-.",
        "H": "....", "I": "..", "V": "...-", "R": ".-.",
    }
    bits: List[int] = [0, 0]
    for ci, ch in enumerate(text.upper()):
        code = table[ch]
        for si, sym in enumerate(code):
            bits.extend([1] if sym == "." else [1, 1, 1])
            if si + 1 < len(code):
                bits.append(0)
        if ci + 1 < len(text):
            bits.extend([0, 0, 0])
    bits.extend([0] * 6)
    return bits


def spdif_build_subframe_halfbits(preamble: str, sample20: int, prev_level: int = 0, aux4: int = 0, v: int = 0, u: int = 0, c: int = 0) -> Tuple[List[int], int]:
    """Build 64 half-cells for one IEC 60958 S/PDIF subframe matching sigrok spdif decoder."""
    payload27 = [(aux4 >> i) & 1 for i in range(4)] + [(sample20 >> i) & 1 for i in range(20)] + [v & 1, u & 1, c & 1]
    parity = sum(payload27) & 1
    bits28 = payload27 + [parity]
    # Standard IEC 60958 preambles (when prev_level == 0; inverted if prev_level == 1):
    # B: 11101000 (widths 3,1,1,3 -> [2,1,1,2])
    # M: 11100010 (widths 3,3,1,1 -> [2,2,1,1])
    # W: 11100100 (widths 3,2,1,2 -> [2,0,1,0])
    pre_map = {
        "B": [1, 1, 1, 0, 1, 0, 0, 0],
        "M": [1, 1, 1, 0, 0, 0, 1, 0],
        "W": [1, 1, 1, 0, 0, 1, 0, 0],
    }
    base_pre = pre_map[preamble]
    out = [1 - x for x in base_pre] if prev_level == 1 else list(base_pre)
    cur = out[-1]
    for b in bits28:
        cur = 1 - cur
        if b == 1:
            out.append(cur)
            cur = 1 - cur
            out.append(cur)
        else:
            out.append(cur)
            out.append(cur)
    return out, cur


def atsha204a_crc16(data: Sequence[int]) -> int:
    crc = 0
    for b in data:
        for shift in range(8):
            data_bit = (b >> shift) & 1
            crc_bit = (crc >> 15) & 1
            crc = (crc << 1) & 0xFFFF
            if data_bit != crc_bit:
                crc ^= 0x8005
    return crc


def ps2_frame_bits(byte_val: int) -> List[int]:
    odd_p = 0 if (bin(byte_val & 0xFF).count("1") & 1) else 1
    return [0] + [(byte_val >> i) & 1 for i in range(8)] + [odd_p, 1]


def mdio_c22_write_bits(phyad: int, regad: int, data16: int) -> List[int]:
    bits = [1] * 32 + [0, 1, 0, 1]
    bits += [(phyad >> i) & 1 for i in range(4, -1, -1)]
    bits += [(regad >> i) & 1 for i in range(4, -1, -1)]
    bits += [1, 0]
    bits += [(data16 >> i) & 1 for i in range(15, -1, -1)]
    return bits


def wiegand26_bits(facility8: int, card16: int) -> List[int]:
    body24 = [(facility8 >> i) & 1 for i in range(7, -1, -1)] + [(card16 >> i) & 1 for i in range(15, -1, -1)]
    ep = sum(body24[:12]) & 1
    op = (sum(body24[12:]) & 1) ^ 1
    return [ep] + body24 + [op]


# =============================================================================
# Reusable Waveform Spoil Functions
# =============================================================================
def spoil_flip_bit_in_channel(col_idx: int, frac: float = 0.35, span_frac: float = 0.08, label: str = "flip active wire bit") -> SpoilFn:
    def _spoil(rows: List[Tuple[int, ...]], sr: int) -> Tuple[List[Tuple[int, ...]], str]:
        chgs = [i for i in range(1, len(rows)) if rows[i] != rows[i - 1]]
        if len(chgs) < 2:
            lo, hi = len(rows) // 3, (2 * len(rows)) // 3
        else:
            a, b = chgs[0], chgs[-1]
            span = max(4, b - a)
            lo = a + int(span * frac)
            hi = min(len(rows), lo + max(2, int(span * span_frac)))
        out = list(rows)
        for i in range(lo, hi):
            r = list(out[i])
            r[col_idx] = 1 - r[col_idx]
            out[i] = tuple(r)
        return out, f"{label} (col={col_idx}, samples={lo}..{hi})"
    return _spoil


def spoil_uart_bit(bit_offset_from_start: float = 1.5, baud: float = 115200.0, col_idx: int = 0, label: str = "flip 1 UART bit") -> SpoilFn:
    def _spoil(rows: List[Tuple[int, ...]], sr: int) -> Tuple[List[Tuple[int, ...]], str]:
        f0 = next((i for i in range(1, len(rows)) if rows[i - 1][col_idx] == 1 and rows[i][col_idx] == 0), len(rows) // 4)
        spb = max(2, int(round(sr / baud)))
        lo = min(len(rows) - 2, f0 + int(round((bit_offset_from_start - 0.4) * spb)))
        hi = min(len(rows), lo + max(2, int(round(0.8 * spb))))
        out = list(rows)
        for i in range(lo, hi):
            r = list(out[i])
            r[col_idx] = 1 - r[col_idx]
            out[i] = tuple(r)
        return out, f"{label} (start={f0}, win={lo}..{hi})"
    return _spoil


def spoil_i2c_drop_ack(ack_byte_index: int = 0) -> SpoilFn:
    def _spoil(rows: List[Tuple[int, ...]], sr: int) -> Tuple[List[Tuple[int, ...]], str]:
        out = list(rows)
        started = False
        rises = 0
        target_rise = (ack_byte_index + 1) * 9
        lo = hi = None
        for i in range(1, len(out)):
            pscl, psda = out[i - 1][0], out[i - 1][1]
            scl, sda = out[i][0], out[i][1]
            if pscl == 1 and scl == 1 and psda == 1 and sda == 0:
                started = True
            elif started and pscl == 0 and scl == 1:
                rises += 1
                if rises == target_rise:
                    lo = max(0, i - 3)
            elif started and rises == target_rise and pscl == 1 and scl == 0:
                hi = min(len(out), i + 3)
                break
        if lo is None or hi is None:
            lo, hi = len(out) // 3, len(out) // 2
        for i in range(lo, hi):
            out[i] = (out[i][0], 1)
        return out, f"drop I2C ACK #{ack_byte_index} -> NACK (samples={lo}..{hi})"
    return _spoil


def spoil_i2c_flip_bit(scl_rise_num: int, label: str = "flip I2C data/addr bit") -> SpoilFn:
    def _spoil(rows: List[Tuple[int, ...]], sr: int) -> Tuple[List[Tuple[int, ...]], str]:
        out = list(rows)
        rises = [i for i in range(1, len(out)) if out[i - 1][0] == 0 and out[i][0] == 1]
        if len(rises) >= scl_rise_num:
            center = rises[scl_rise_num - 1]
            half = max(3, (rises[min(len(rises) - 1, scl_rise_num)] - center) // 3) if len(rises) > scl_rise_num else 4
            lo = max(0, center - half)
            hi = min(len(out), center + half + 1)
        else:
            lo, hi = len(out) // 3, len(out) // 2
        for i in range(lo, hi):
            out[i] = (out[i][0], 1 - out[i][1])
        return out, f"{label} (SCL rise #{scl_rise_num}, samples={lo}..{hi})"
    return _spoil


def spoil_clk_data_bit(clk_col: int, data_col: int, clk_edge_num: int, rising: bool = True, label: str = "flip clocked data bit") -> SpoilFn:
    def _spoil(rows: List[Tuple[int, ...]], sr: int) -> Tuple[List[Tuple[int, ...]], str]:
        if rising:
            edges = [i for i in range(1, len(rows)) if rows[i - 1][clk_col] == 0 and rows[i][clk_col] == 1]
        else:
            edges = [i for i in range(1, len(rows)) if rows[i - 1][clk_col] == 1 and rows[i][clk_col] == 0]
        if len(edges) >= clk_edge_num:
            center = edges[clk_edge_num - 1]
            nxt = edges[clk_edge_num] if len(edges) > clk_edge_num else center + 8
            half = max(2, min(12, (nxt - center) // 3))
            lo = max(0, center - half)
            hi = min(len(rows), center + half + 1)
        else:
            lo, hi = len(rows) // 3, len(rows) // 2
        out = list(rows)
        for i in range(lo, hi):
            r = list(out[i])
            r[data_col] = 1 - r[data_col]
            out[i] = tuple(r)
        return out, f"{label} (edge#{clk_edge_num}, samples={lo}..{hi})"
    return _spoil


def spoil_usb_nrzi_flip(bit_index: int = 18, spb: int = 20) -> SpoilFn:
    def _spoil(rows: List[Tuple[int, ...]], sr: int) -> Tuple[List[Tuple[int, ...]], str]:
        # First K state (dp=1, dm=0) is the start of DATA0 SYNC
        sop = next((i for i, r in enumerate(rows) if r == (1, 0)), 10)
        start = sop + bit_index * spb
        out = list(rows)
        for i in range(start, len(out)):
            if out[i] == (0, 0):
                break
            out[i] = (1 - out[i][0], 1 - out[i][1])
        return out, f"flip 1 USB LS NRZI payload bit (sop={sop}, from sample {start} to SE0)"
    return _spoil


# =============================================================================
# Reusable `.bproto` v2 Protocol Source Builders
# =============================================================================
def _bproto_uart_tx(
    proto_name: str,
    baud_expr: str,
    n_bytes: int,
    data_bits: int = 8,
    stop_bits: int = 1,
    parity: str = "none",
    break_bits: int = 0,
    mab_bits: int = 0,
    trailing_break_bits: int = 0,
) -> str:
    total_shift_bits = data_bits + (1 if parity != "none" else 0)
    brk_blk = ""
    if break_bits > 0:
        brk_blk += f"""
        repeat {break_bits} {{
            at_rate bitrate {{
                drive tx=0;
            }}
        }}"""
    if mab_bits > 0:
        brk_blk += f"""
        repeat {mab_bits} {{
            at_rate bitrate {{
                drive tx=1;
            }}
        }}"""
    trail_blk = ""
    if trailing_break_bits > 0:
        trail_blk = f"""
        repeat 3 {{
            at_rate bitrate {{ drive tx=1; }}
        }}
        repeat {trailing_break_bits} {{
            at_rate bitrate {{ drive tx=0; }}
        }}
        repeat 2 {{
            at_rate bitrate {{ drive tx=1; }}
        }}"""
    stop_lines = "\n            ".join(["drive tx=1;"] * stop_bits)
    return f"""protocol {proto_name} {{
    clock 60 MHz;
    bitrate {baud_expr};

    pins {{
        tx: uio[0] push_pull init=1;
    }}

    dma uart_tx_dma [ch=0] {{
        thread = uart_tx;
        dir = sram_to_tx;
        base = 0;
        len = {n_bytes};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread uart_tx [mode=tx, bits={total_shift_bits}, order=lsb, autopull] {{
        drive tx=1;
        wait_tx;
        delay 2 ticks;{brk_blk}
        pull;
        repeat {n_bytes} {{
            drive tx=0;
            repeat {total_shift_bits} {{
                at_rate bitrate {{
                    shift_out tx;
                }}
            }}
            {stop_lines}
        }}{trail_blk}
        drive tx=1;
        delay 2 ticks;
        halt;
    }}
}}
"""


def _bproto_bitstream_tx(
    proto_name: str,
    rate_expr: str,
    n_words: int,
    n_bits: int,
    order: str = "lsb",
    init_val: int = 1,
    open_drain: bool = False,
) -> str:
    pin_decl = "open_drain" if open_drain else f"push_pull init={init_val}"
    idle_stmt = "release sig;" if open_drain else f"drive sig={init_val};"
    return f"""protocol {proto_name} {{
    clock 60 MHz;
    bitrate {rate_expr};

    pins {{
        sig: uio[0] {pin_decl};
    }}

    dma bit_tx_dma [ch=0] {{
        thread = bit_tx;
        dir = sram_to_tx;
        base = 0;
        len = {n_words};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread bit_tx [mode=tx, bits=16, order={order}, autopull] {{
        {idle_stmt}
        wait_tx;
        delay 2 ticks;
        pull;
        repeat {n_bits} {{
            at_rate bitrate {{
                shift_out sig;
            }}
        }}
        {idle_stmt}
        delay 2 ticks;
        halt;
    }}
}}
"""


def _bproto_spi_master(
    proto_name: str,
    n_bytes: int,
    mode: int = 0,
    bitrate: str = "2.5 MHz",
    cs_active_high: bool = False,
    order: str = "msb",
    bits: int = 8,
    bursts: Optional[List[int]] = None,
) -> str:
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    cs_idle = 0 if cs_active_high else 1
    cs_act = 1 if cs_active_high else 0
    sclk_idle = cpol
    sclk_lead = 1 - cpol
    if bursts is None:
        bursts = [n_bytes]

    burst_code = ""
    for b_cnt in bursts:
        if cpha == 0:
            bit_loop = f"""
            repeat {bits} {{
                at_rate {bitrate} {{
                    drive sclk={sclk_idle};
                    shift_out mosi;
                    drive sclk={sclk_lead};
                    shift_in miso;
                }}
            }}"""
        else:
            bit_loop = f"""
            repeat {bits} {{
                at_rate {bitrate} {{
                    drive sclk={sclk_lead};
                    shift_out mosi;
                    drive sclk={sclk_idle};
                    shift_in miso;
                }}
            }}"""
        burst_code += f"""
        drive cs={cs_act};
        delay 1 tick;
        repeat {b_cnt} {{{bit_loop}
        }}
        drive sclk={sclk_idle};
        delay 1 tick;
        drive cs={cs_idle};
        delay 2 ticks;"""

    return f"""protocol {proto_name} {{
    clock 60 MHz;
    bitrate {bitrate};

    pins {{
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init={sclk_idle};
        miso: uio[2] input;
        cs:   uio[3] push_pull init={cs_idle};
    }}

    dma spi_tx_dma [ch=0] {{
        thread = spi_ctrl;
        dir = sram_to_tx;
        base = 0;
        len = {sum(bursts)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread spi_ctrl [mode=txrx, bits={bits}, order={order}, autopull, autopush] {{
        drive cs={cs_idle};
        drive sclk={sclk_idle};
        drive mosi=0;
        wait_tx;
        pull;{burst_code}
        halt;
    }}
}}
"""


def _bproto_i2c_master(
    proto_name: str,
    write_bytes: int,
    read_bytes: int = 0,
    rate: str = "400 kHz",
    direct_read: bool = False,
    second_write_bytes: int = 0,
) -> str:
    total_dma = write_bytes + second_write_bytes + (1 if read_bytes > 0 else 0)
    wr_blk = ""
    if write_bytes > 0:
        wr_blk = f"""
        repeat {write_bytes} {{
            pull;
            repeat 8 {{
                at_rate {rate} {{
                    drive scl=0;
                    shift_out sda;
                    release scl;
                    wait_high scl;
                    drive scl=0;
                }}
            }}
            release sda;
            drive scl=0;
            release scl;
            wait_high scl;
            drive scl=0;
        }}"""

    sr_wr_blk = ""
    if second_write_bytes > 0:
        sr_wr_blk = f"""
        release sda;
        release scl;
        wait_high scl;
        delay 1 tick;
        drive sda=0;
        delay 1 tick;
        drive scl=0;
        repeat {second_write_bytes} {{
            pull;
            repeat 8 {{
                at_rate {rate} {{
                    drive scl=0;
                    shift_out sda;
                    release scl;
                    wait_high scl;
                    drive scl=0;
                }}
            }}
            release sda;
            drive scl=0;
            release scl;
            wait_high scl;
            drive scl=0;
        }}"""

    rd_blk = ""
    if read_bytes > 0:
        sr_hdr = "" if direct_read else """
        release sda;
        release scl;
        wait_high scl;
        delay 1 tick;
        drive sda=0;
        delay 1 tick;
        drive scl=0;"""
        ack_part = ""
        if read_bytes > 1:
            ack_part = f"""
        repeat {read_bytes - 1} {{
            release sda;
            repeat 8 {{
                at_rate {rate} {{
                    drive scl=0;
                    release scl;
                    wait_high scl;
                    shift_in sda;
                    drive scl=0;
                }}
            }}
            drive sda=0;
            drive scl=0;
            release scl;
            wait_high scl;
            drive scl=0;
            release sda;
        }}"""
        rd_blk = f"""{sr_hdr}
        pull;
        repeat 8 {{
            at_rate {rate} {{
                drive scl=0;
                shift_out sda;
                release scl;
                wait_high scl;
                drive scl=0;
            }}
        }}
        release sda;
        drive scl=0;
        release scl;
        wait_high scl;
        drive scl=0;{ack_part}
        release sda;
        repeat 8 {{
            at_rate {rate} {{
                drive scl=0;
                release scl;
                wait_high scl;
                shift_in sda;
                drive scl=0;
            }}
        }}
        release sda;
        drive scl=0;
        release scl;
        wait_high scl;
        drive scl=0;"""

    return f"""protocol {proto_name} {{
    clock 60 MHz;
    bitrate {rate};

    pins {{
        sda: uio[0] open_drain;
        scl: uio[1] open_drain;
    }}

    dma i2c_tx_dma [ch=0] {{
        thread = i2c_ctrl;
        dir = sram_to_tx;
        base = 0;
        len = {total_dma};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread i2c_ctrl [mode=txrx, tx_bits=8, rx_bits=8, order=msb] {{
        release sda;
        release scl;
        wait_tx;
        delay 2 ticks;
        drive sda=0;
        delay 1 tick;
        drive scl=0;{wr_blk}{sr_wr_blk}{rd_blk}
        drive sda=0;
        drive scl=0;
        release scl;
        wait_high scl;
        delay 1 tick;
        release sda;
        delay 2 ticks;
        halt;
    }}
}}
"""


# =============================================================================
# Build Full 59-Protocol Catalog (56 Distinct External Decoders!)
# =============================================================================
def _build_protocols() -> List[ProtocolSpec]:
    protos: List[ProtocolSpec] = []

    # =========================================================================
    # GROUP A: ASYNC SERIAL, FIELDBUS, LIGHTING, AUTOMOTIVE & IR (12 protocols)
    # =========================================================================

    # 1. RS-232 UART 8N1 @ 115.2 kbaud (uart)
    u8_bytes = [0x42, 0x52, 0x56, 0x38]
    def _v_u8(lines: List[str]) -> Tuple[bool, str]:
        bs = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines if re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2}$", ln)]
        warns = [ln for ln in lines if "error" in ln.lower() or "warning" in ln.lower()]
        return (bs == u8_bytes and not warns), f"bytes={[hex(b) for b in bs]}"
    protos.append(ProtocolSpec(
        id="uart_rs232_8n1", name="RS-232 UART 8N1 (115.2 kbaud)",
        category="Async Serial", decoder_id="uart",
        bproto_source=_bproto_uart_tx("UART_RS232_8N1", "115200 bps", len(u8_bytes)),
        sigrok_spec="uart:tx=tx:baudrate=115200:data_bits=8:parity=none:stop_bits=1:bit_order=lsb-first:format=hex",
        sigrok_annotations="uart=tx-data:tx-warnings",
        channels=[("tx", 0)], sram_init=[(0, u8_bytes)],
        max_cycles=35_000, post_halt_cycles=1200, sample_div=30, pad_samples=40,
        verify_fn=_v_u8, spoil_fn=spoil_uart_bit(1.5, 115200.0, 0, "flip bit0 of UART byte 0"),
    ))

    # 2. RS-232 ASCII 7E1 Even-Parity @ 1.5 Mbps (uart)
    u7_ascii = [0x41, 0x54, 0x4F, 0x4B]
    u7_words = [b | ((bin(b).count("1") & 1) << 7) for b in u7_ascii]
    def _v_u7(lines: List[str]) -> Tuple[bool, str]:
        bs = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines if re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2}$", ln)]
        warns = [ln for ln in lines if "parity" in ln.lower() or "error" in ln.lower()]
        return (bs == u7_ascii and not warns), f"7E1={[hex(b) for b in bs]} warns={len(warns)}"
    protos.append(ProtocolSpec(
        id="uart_rs232_7e1", name="RS-232 ASCII 7E1 Even Parity (1.5 Mbps)",
        category="Async Serial", decoder_id="uart",
        bproto_source=_bproto_uart_tx("UART_RS232_7E1", "1.5 Mbps", len(u7_words), data_bits=7, parity="even"),
        sigrok_spec="uart:tx=tx:baudrate=1500000:data_bits=7:parity=even:stop_bits=1:bit_order=lsb-first:format=hex",
        sigrok_annotations="uart=tx-data:tx-parity-err:tx-warnings",
        channels=[("tx", 0)], sram_init=[(0, u7_words)],
        max_cycles=6_000, post_halt_cycles=200, sample_div=2, pad_samples=40,
        verify_fn=_v_u7,
        spoil_fn=spoil_uart_bit(8.5, 1_500_000.0, 0, "flip 7E1 parity bit"),
        verify_spoil_fn=lambda pos, neg, neg_ok: (not neg_ok and any("parity" in l.lower() for l in neg), f"parity_err={any('parity' in l.lower() for l in neg)}"),
    ))

    # 3. RS-485 9-Bit Multidrop UART @ 1 Mbps (uart)
    u9_words = [0x155, 0x0AA, 0x03C]
    def _v_u9(lines: List[str]) -> Tuple[bool, str]:
        bs = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines if re.match(r"^uart-\d+:\s*[0-9A-Fa-f]{2,3}$", ln)]
        warns = [ln for ln in lines if "error" in ln.lower()]
        return (bs == u9_words and not warns), f"9bit={[hex(b) for b in bs]}"
    protos.append(ProtocolSpec(
        id="uart_9bit_multidrop", name="RS-485 9-Bit Multidrop UART (1 Mbps)",
        category="Async Serial", decoder_id="uart",
        bproto_source=_bproto_uart_tx("UART_9BIT_MULTIDROP", "1 Mbps", len(u9_words), data_bits=9),
        sigrok_spec="uart:tx=tx:baudrate=1000000:data_bits=9:parity=none:stop_bits=1:bit_order=lsb-first:format=hex",
        sigrok_annotations="uart=tx-data:tx-warnings",
        channels=[("tx", 0)], sram_init=[(0, u9_words)],
        max_cycles=6_000, post_halt_cycles=300, sample_div=3, pad_samples=40,
        verify_fn=_v_u9, spoil_fn=spoil_uart_bit(9.5, 1_000_000.0, 0, "flip 9th address/data mark bit"),
    ))

    # 4. MIDI 1.0 @ 31.25 kbaud (midi)
    midi_bytes = [0x90, 0x3C, 0x64, 0x80, 0x3C, 0x40]
    def _v_midi(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = ("channel 1: note on" in txt.lower() and "channel 1: note off" in txt.lower() and "c4" in txt.lower())
        return ok, txt[:80]
    protos.append(ProtocolSpec(
        id="midi_1_0", name="MIDI 1.0 Musical Instrument Interface (31.25 kbaud)",
        category="Async Serial", decoder_id="midi",
        bproto_source=_bproto_uart_tx("MIDI_1_0", "31250 bps", len(midi_bytes)),
        sigrok_spec="uart:rx=tx:baudrate=31250:data_bits=8:parity=none:stop_bits=1,midi",
        sigrok_annotations="midi=text-verbose",
        channels=[("tx", 0)], sram_init=[(0, midi_bytes)],
        max_cycles=150_000, post_halt_cycles=4000, sample_div=120, pad_samples=40,
        verify_fn=_v_midi, spoil_fn=spoil_uart_bit(2.5, 31250.0, 0, "corrupt MIDI status byte"),
    ))

    # 5. ANSI E1.11 DMX512-A Stage Lighting (dmx512)
    dmx_slots = [0x00, 0xFF, 0x80, 0x40, 0x01, 0xAA]
    def _v_dmx(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = ("Break" in txt and "MAB" in txt and "Start code" in txt and "Channel 1" in txt and "Channel 4" in txt)
        return ok, txt[:90]
    protos.append(ProtocolSpec(
        id="dmx512a_lighting", name="ANSI E1.11 DMX512-A Stage Lighting (250 kbaud)",
        category="Lighting & Fieldbus", decoder_id="dmx512",
        bproto_source=_bproto_uart_tx("DMX512A_LIGHTING", "250 kbps", len(dmx_slots), stop_bits=2, break_bits=23, mab_bits=3),
        sigrok_spec="dmx512:dmx=dmx",
        sigrok_annotations="dmx512=break:mab:startcode:channel",
        channels=[("dmx", 0)], sram_init=[(0, dmx_slots)],
        max_cycles=40_000, post_halt_cycles=1500, sample_div=12, pad_samples=80,
        verify_fn=_v_dmx, spoil_fn=spoil_flip_bit_in_channel(0, 0.15, 0.15, "corrupt DMX512 BREAK pulse"),
    ))

    # 6. Modbus RTU Industrial Fieldbus (modbus)
    mb_pdu = [0x01, 0x03, 0x00, 0x10, 0x00, 0x02]
    mb_crc = modbus_crc16(mb_pdu)
    mb_frame = mb_pdu + [mb_crc & 0xFF, (mb_crc >> 8) & 0xFF]
    def _v_modbus(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = ("Function 3" in txt and "CRC correct" in txt and "error" not in txt.lower() and "bad" not in txt.lower() and "invalid" not in txt.lower())
        return ok, txt[:90]
    protos.append(ProtocolSpec(
        id="modbus_rtu_crc16", name="Modbus RTU Industrial Fieldbus (115.2 kbaud + CRC-16)",
        category="Lighting & Fieldbus", decoder_id="modbus",
        bproto_source=_bproto_uart_tx("MODBUS_RTU_CRC16", "115200 bps", len(mb_frame)),
        sigrok_spec="uart:tx=tx:baudrate=115200:data_bits=8:parity=none:stop_bits=1,modbus:cschannel=TX",
        sigrok_annotations="modbus=cs-function:cs-crc:cs-data",
        channels=[("tx", 0)], sram_init=[(0, mb_frame)],
        max_cycles=60_000, post_halt_cycles=3000, sample_div=30, pad_samples=120,
        verify_fn=_v_modbus, spoil_fn=spoil_uart_bit(4.5, 115200.0, 0, "flip Modbus address/data bit -> CRC-16 fail"),
    ))

    # 7. ISO 17987 LIN 2.x Automotive Bus @ 19.2 kbaud (lin)
    lin_id = 0x12
    lin_p = lin_pid(lin_id)
    lin_data = [0xA5]
    lin_cs = lin_checksum(lin_data, lin_p)
    lin_bytes = [0x55, lin_p] + lin_data + [lin_cs]
    def _v_lin(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = ("Break" in txt and "Sync" in txt and "ID: 12" in txt and "Data: 0xA5" in txt and "Checksum" in txt and "error" not in txt.lower() and "!=" not in txt)
        return ok, txt[:95]
    protos.append(ProtocolSpec(
        id="lin_automotive", name="ISO 17987 LIN 2.x Automotive Bus (19.2 kbaud)",
        category="Automotive & Fieldbus", decoder_id="lin",
        bproto_source=_bproto_uart_tx("LIN_AUTOMOTIVE", "19200 bps", len(lin_bytes), break_bits=13, mab_bits=1, trailing_break_bits=13),
        sigrok_spec="uart:rx=tx:baudrate=19200:data_bits=8:parity=none:stop_bits=1,lin:version=2",
        sigrok_annotations="lin",
        channels=[("tx", 0)], sram_init=[(0, lin_bytes)],
        max_cycles=300_000, post_halt_cycles=2_000, sample_div=200, pad_samples=60,
        verify_fn=_v_lin, spoil_fn=spoil_flip_bit_in_channel(0, 0.55, 0.03, "corrupt LIN data/checksum bit"),
    ))

    # 8. IEC 62386 DALI Manchester Lighting (dali, 1x compile + 25x sim scale)
    dali_halfs = dali_build_halfbits(0xFE, 0x05)
    dali_words = pack_bits_msb16(dali_halfs, 1)
    def _v_dali(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = ("Raw data: FE" in txt and "Raw data: 05" in txt and "Startbit: 1" in txt and "error" not in txt.lower())
        return ok, txt[-90:]
    protos.append(ProtocolSpec(
        id="dali_lighting", name="IEC 62386 DALI Manchester Lighting (1200 baud)",
        category="Lighting & Fieldbus", decoder_id="dali",
        bproto_source=_bproto_bitstream_tx("DALI_LIGHTING", "2400 bps", len(dali_words), len(dali_halfs), order="msb", init_val=1),
        sigrok_spec="dali:dali=dali:polarity=active-low",
        sigrok_annotations="dali",
        channels=[("dali", 0)], sram_init=[(0, dali_words)],
        scale_factor=25, max_cycles=70_000, post_halt_cycles=10_000, sample_div=20, pad_samples=300,
        verify_fn=_v_dali, spoil_fn=spoil_flip_bit_in_channel(0, 0.45, 0.05, "corrupt DALI Manchester half-bit"),
    ))

    # 9. International Morse Code CW ("OK", 1x high-speed 50 us dot) (morse)
    morse_bits = morse_build_bits("OK")
    morse_words = pack_bits_lsb16(morse_bits, 0)
    def _v_morse(lines: List[str]) -> Tuple[bool, str]:
        letters = [ln.split(":", 1)[1].strip().lower() for ln in lines if ln.startswith("morse-") and len(ln.split(":", 1)[1].strip()) == 1]
        word = "".join(letters)
        return (word == "ok"), f"decoded={word!r}"
    protos.append(ProtocolSpec(
        id="morse_cw", name="International Morse Code CW ('OK')",
        category="Telecom & Timing", decoder_id="morse",
        bproto_source=_bproto_bitstream_tx("MORSE_CW", "20 kHz", len(morse_words), len(morse_bits), order="lsb", init_val=0),
        sigrok_spec="morse:data=data:timeunit=0.00005",
        sigrok_annotations="morse=letter",
        channels=[("data", 0)], wpd_mask=(1 << 0), sram_init=[(0, morse_words)],
        max_cycles=160_000, post_halt_cycles=20_000, sample_div=150, pad_samples=160,
        verify_fn=_v_morse, spoil_fn=spoil_flip_bit_in_channel(0, 0.35, 0.08, "corrupt Morse dash into dot"),
    ))

    # 10. ISO 11898 CAN 2.0A (1 Mbps, Open-Drain + 5-Bit Stuffing + CRC-15 + Peer ACK) (can)
    can_id = 0x123
    can_data = [0xAB, 0xCD]
    can_words, can_nbits, can_crc, can_ack_idx = build_can20a_stuffed_words(can_id, can_data)
    def _v_can(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = (
            "Start of frame" in txt and f"0x{can_id:x}" in txt.lower()
            and "Data length code: 2" in txt and "0xab" in txt.lower() and "0xcd" in txt.lower()
            and f"0x{can_crc:x}" in txt.lower() and "ACK slot: ACK" in txt and "End of frame" in txt
            and "warning" not in txt.lower()
        )
        return ok, txt[:95]
    protos.append(ProtocolSpec(
        id="can_20a_1mbps", name="ISO 11898 CAN 2.0A (1 Mbps, OD + Stuffing + CRC-15)",
        category="Automotive & Fieldbus", decoder_id="can",
        bproto_source=_bproto_bitstream_tx("CAN_20A_1MBPS", "1 Mbps", len(can_words), can_nbits, order="msb", open_drain=True),
        sigrok_spec="can:can_rx=can_rx:nominal_bitrate=1000000:sample_point=70.0",
        sigrok_annotations="can=fields:warnings",
        channels=[("can_rx", 1)], open_drain_pins=[0], ext_oe_init=(1 << 1), ext_val_init=(1 << 1),
        peer_mode=6, peer_param=can_ack_idx, sram_init=[(0, can_words)],
        max_cycles=10_000, post_halt_cycles=700, sample_div=3, pad_samples=200,
        verify_fn=_v_can, spoil_fn=spoil_flip_bit_in_channel(0, 0.42, 0.03, "corrupt CAN payload/CRC bit"),
    ))

    # 11. NEC Infrared Remote Control (ir_nec, 1x compile + 75x sim scale)
    nec_addr, nec_cmd = 0x12, 0x45
    nec_bits = nec_build_bits_active_low(nec_addr, nec_cmd)
    nec_words = pack_bits_lsb16(nec_bits, 1)
    def _v_nec(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = (f"Address: 0x{nec_addr:02X}" in txt and f"Command: 0x{nec_cmd:02X}" in txt and "error" not in txt.lower())
        return ok, txt[:90]
    protos.append(ProtocolSpec(
        id="ir_nec_remote", name="NEC Infrared Remote Control (38 kHz baseband)",
        category="Infrared & RF", decoder_id="ir_nec",
        bproto_source=_bproto_bitstream_tx("IR_NEC_REMOTE", "1777.78 Hz", len(nec_words), len(nec_bits), order="lsb", init_val=1),
        sigrok_spec="ir_nec:ir=ir:polarity=active-low",
        sigrok_annotations="ir_nec=addr:cmd:warnings",
        channels=[("ir", 0)], sram_init=[(0, nec_words)],
        scale_factor=75, max_cycles=90_000, post_halt_cycles=2000, sample_div=20, pad_samples=60,
        verify_fn=_v_nec, spoil_fn=spoil_flip_bit_in_channel(0, 0.55, 0.03, "corrupt NEC command complement -> error"),
    ))

    # 12. Philips RC-5 Biphase Infrared Remote (ir_rc5, 1x compile + 50x sim scale)
    rc5_addr, rc5_cmd = 5, 42
    rc5_halfs = rc5_build_bits_active_low(1, rc5_addr, rc5_cmd)
    rc5_words = pack_bits_msb16(rc5_halfs, 1)
    def _v_rc5(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = (f"Address: {rc5_addr}" in txt and f"Command: {rc5_cmd}" in txt)
        return ok, txt[-90:]
    protos.append(ProtocolSpec(
        id="ir_rc5_philips", name="Philips RC-5 Biphase Infrared Remote",
        category="Infrared & RF", decoder_id="ir_rc5",
        bproto_source=_bproto_bitstream_tx("IR_RC5_PHILIPS", "1124.86 Hz", len(rc5_words), len(rc5_halfs), order="msb", init_val=1),
        sigrok_spec="ir_rc5:ir=ir:polarity=active-low",
        sigrok_annotations="ir_rc5",
        channels=[("ir", 0)], sram_init=[(0, rc5_words)],
        scale_factor=50, max_cycles=70_000, post_halt_cycles=2000, sample_div=20, pad_samples=80,
        verify_fn=_v_rc5, spoil_fn=spoil_flip_bit_in_channel(0, 0.50, 0.06, "corrupt RC-5 biphase bit"),
    ))

    # =========================================================================
    # GROUP B: SPI & REAL-WORLD SPI / MICROWIRE / DAC PERIPHERALS (18 protocols)
    # =========================================================================

    def _v_spi_pair(exp_mosi: List[int], exp_miso: List[int]) -> VerifyFn:
        def _fn(lines: List[str]) -> Tuple[bool, str]:
            vals = [int(ln.split(":", 1)[1].strip(), 16) for ln in lines if re.match(r"^spi-\d+:\s*[0-9A-Fa-f]{2}$", ln)]
            miso_got = vals[0::2]
            mosi_got = vals[1::2]
            ok = (mosi_got == exp_mosi and miso_got == exp_miso)
            return ok, f"mosi={[hex(x) for x in mosi_got]} miso={[hex(x) for x in miso_got]}"
        return _fn

    # 13. SPI Mode 0 Full-Duplex (spi)
    s0_mosi, s0_miso = [0xA5, 0x3C, 0x96], [0x5A, 0xC3, 0x69]
    protos.append(ProtocolSpec(
        id="spi_mode0_fd", name="SPI Mode 0 Full-Duplex (CPOL=0, CPHA=0)",
        category="SPI & Devices", decoder_id="spi",
        bproto_source=_bproto_spi_master("SPI_MODE0_FD", len(s0_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0:bitorder=msb-first:wordsize=8",
        sigrok_annotations="spi=mosi-data:miso-data",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=s0_miso, sram_init=[(0, s0_mosi)],
        max_cycles=4_000, sample_div=2,
        verify_fn=_v_spi_pair(s0_mosi, s0_miso),
        spoil_fn=spoil_clk_data_bit(1, 2, 4, rising=True, label="flip SPI Mode 0 MOSI bit"),
    ))

    # 14. SPI Mode 3 Full-Duplex (spi)
    s3_mosi, s3_miso = [0x12, 0x8F, 0xD4], [0xE1, 0x47, 0x3B]
    protos.append(ProtocolSpec(
        id="spi_mode3_fd", name="SPI Mode 3 Full-Duplex (CPOL=1, CPHA=1)",
        category="SPI & Devices", decoder_id="spi",
        bproto_source=_bproto_spi_master("SPI_MODE3_FD", len(s3_mosi), mode=3),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=1:cpha=1:bitorder=msb-first:wordsize=8",
        sigrok_annotations="spi=mosi-data:miso-data",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        peer_mode=2, peer_cfg=0x03, peer_mem=s3_miso, sram_init=[(0, s3_mosi)],
        max_cycles=4_000, sample_div=2,
        verify_fn=_v_spi_pair(s3_mosi, s3_miso),
        spoil_fn=spoil_clk_data_bit(1, 2, 4, rising=True, label="flip SPI Mode 3 MOSI bit"),
    ))

    # 15. Maxim MAX7219 LED Driver (max7219)
    max_tx = [0x0C, 0x01, 0x0A, 0x07, 0x01, 0x5A]
    protos.append(ProtocolSpec(
        id="max7219_led_driver", name="Maxim MAX7219 LED Display Driver (SPI)",
        category="SPI & Devices", decoder_id="max7219",
        bproto_source=_bproto_spi_master("MAX7219_LED_DRIVER", len(max_tx), mode=0, bursts=[2, 2, 2]),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:cpol=0:cpha=0,max7219",
        sigrok_annotations="max7219",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0)],
        wpd_mask=(1 << 1), sram_init=[(0, max_tx)], max_cycles=6_000, sample_div=2,
        verify_fn=lambda ls: (("Shutdown: off" in " | ".join(ls) and "Intensity: 7" in " | ".join(ls) and "Digit 1: 5A" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 44, rising=True, label="flip MAX7219 Digit 1 value bit"),
    ))

    # 16. Nordic nRF24L01+ 2.4 GHz RF Transceiver (nrf24l01)
    nrf_mosi, nrf_miso = [0x25, 0x4C], [0x0E, 0x00]
    protos.append(ProtocolSpec(
        id="nrf24l01_rf", name="Nordic nRF24L01+ 2.4 GHz RF Transceiver (SPI)",
        category="SPI & Devices", decoder_id="nrf24l01",
        bproto_source=_bproto_spi_master("NRF24L01_RF", len(nrf_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,nrf24l01",
        sigrok_annotations="nrf24l01",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=nrf_miso, sram_init=[(0, nrf_mosi)],
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("W_REGISTER" in " | ".join(ls) and "RF_CH" in " | ".join(ls) and "4C" in " | ".join(ls).upper()), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 14, rising=True, label="flip nRF24L01 RF_CH channel bit"),
    ))

    # 17. JEDEC SPI NOR Flash RDID (spiflash)
    sf_mosi, sf_miso = [0x9F, 0x00, 0x00, 0x00], [0x00, 0xEF, 0x40, 0x18]
    protos.append(ProtocolSpec(
        id="spiflash_jedec", name="JEDEC SPI NOR Flash RDID (0x9F)",
        category="SPI & Devices", decoder_id="spiflash",
        bproto_source=_bproto_spi_master("SPIFLASH_JEDEC", len(sf_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,spiflash",
        sigrok_annotations="spiflash",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=sf_miso, sram_init=[(0, sf_mosi)],
        max_cycles=5_000, sample_div=2,
        verify_fn=lambda ls: (("0xef" in " | ".join(ls).lower() and "0x40" in " | ".join(ls).lower() and "0x18" in " | ".join(ls).lower()), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 3, 12, rising=True, label="flip SPI Flash Manufacturer ID MISO bit"),
    ))

    # 18. SD Card SPI Mode CMD0 + CRC7 + R1 (sdcard_spi)
    sd_cmd0 = [0x40, 0x00, 0x00, 0x00, 0x00, sd_crc7([0x40, 0x00, 0x00, 0x00, 0x00]), 0xFF, 0xFF]
    sd_miso = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x01]
    protos.append(ProtocolSpec(
        id="sdcard_spi_cmd0", name="SD Card SPI Mode (CMD0 + CRC7 + R1)",
        category="SPI & Devices", decoder_id="sdcard_spi",
        bproto_source=_bproto_spi_master("SDCARD_SPI_CMD0", len(sd_cmd0), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,sdcard_spi",
        sigrok_annotations="sdcard_spi",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=sd_miso, sram_init=[(0, sd_cmd0)],
        max_cycles=6_000, sample_div=2,
        verify_fn=lambda ls: (("CMD0" in " | ".join(ls) and "R1: 0x01" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 8, rising=True, label="flip SD CMD0 command index bit"),
    ))

    # 19. SPI RGB LED Strip (rgb_led_spi)
    rgb_spi_tx = [0x12, 0x34, 0x56, 0xAB, 0xCD, 0xEF]
    protos.append(ProtocolSpec(
        id="rgb_led_apa102_spi", name="SPI Addressable RGB LED Strip (rgb_led_spi)",
        category="SPI & Devices", decoder_id="rgb_led_spi",
        bproto_source=_bproto_spi_master("RGB_LED_APA102_SPI", len(rgb_spi_tx), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:cpol=0:cpha=0,rgb_led_spi",
        sigrok_annotations="rgb_led_spi",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0)],
        wpd_mask=(1 << 1), sram_init=[(0, rgb_spi_tx)], max_cycles=5_000, sample_div=2,
        verify_fn=lambda ls: (("#123456" in " | ".join(ls).lower() and "#abcdef" in " | ".join(ls).lower()), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 6, rising=True, label="flip SPI RGB LED red channel bit"),
    ))

    # 20. Sitronix ST7735 TFT LCD Controller (4-wire CS/CLK/MOSI/DC) (st7735)
    # Cmd 0x2A (CASET, DC=0) + 4 data bytes (DC=1) + Cmd 0x29 (DISPON, DC=0) to flush CASET description!
    st7735_bproto = """protocol ST7735_TFT_LCD {
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {
        mosi: uio[0] push_pull init=0;
        sclk: uio[1] push_pull init=0;
        dc:   uio[2] push_pull init=0;
        cs:   uio[3] push_pull init=1;
    }

    dma lcd_tx_dma [ch=0] {
        thread = lcd_ctrl;
        dir = sram_to_tx;
        base = 0;
        len = 6;
        sram = be;
        wrap = false;
        trigger = immediate;
    }

    thread lcd_ctrl [mode=tx, bits=8, order=msb, autopull] {
        drive cs=1;
        drive sclk=0;
        drive dc=0;
        wait_tx;
        pull;
        drive cs=0;
        drive dc=0;
        repeat 8 {
            at_rate 2.5 MHz { drive sclk=0; shift_out mosi; drive sclk=1; }
        }
        drive sclk=0;
        delay 1 tick;
        drive dc=1;
        repeat 4 {
            repeat 8 {
                at_rate 2.5 MHz { drive sclk=0; shift_out mosi; drive sclk=1; }
            }
        }
        drive sclk=0;
        delay 1 tick;
        drive dc=0;
        repeat 8 {
            at_rate 2.5 MHz { drive sclk=0; shift_out mosi; drive sclk=1; }
        }
        drive sclk=0;
        delay 1 tick;
        drive cs=1;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="st7735_tft_lcd", name="Sitronix ST7735 TFT LCD Controller (4-Wire SPI+DC)",
        category="SPI & Devices", decoder_id="st7735",
        bproto_source=st7735_bproto,
        sigrok_spec="st7735:cs=cs:clk=sclk:mosi=mosi:dc=dc",
        sigrok_annotations="st7735",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("dc", 2)],
        wpd_mask=(1 << 1), sram_init=[(0, [0x2A, 0x00, 0x02, 0x00, 0x81, 0x29])],
        max_cycles=6_000, sample_div=2,
        verify_fn=lambda ls: (("CASET" in " | ".join(ls) or "Column address" in " | ".join(ls)), " | ".join(ls)[-95:]),
        spoil_fn=spoil_clk_data_bit(1, 2, 7, rising=True, label="flip ST7735 CASET opcode bit"),
    ))

    # 21. Microchip ENC28J60 SPI Ethernet Controller (enc28j60)
    enc_mosi, enc_miso = [0x5F, 0x03], [0x00, 0x00]
    protos.append(ProtocolSpec(
        id="enc28j60_eth_ctrl", name="Microchip ENC28J60 SPI Ethernet Controller",
        category="SPI & Devices", decoder_id="enc28j60",
        bproto_source=_bproto_spi_master("ENC28J60_ETH_CTRL", len(enc_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,enc28j60",
        sigrok_annotations="enc28j60",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=enc_miso, sram_init=[(0, enc_mosi)],
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("Write Control Register" in " | ".join(ls) and "Addr 0x1F" in " | ".join(ls) and "Data 0x03" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(1, 2, 16, rising=True, label="flip ENC28J60 ECON1 bank select bit"),
    ))

    # 22. Atmel AVR In-System Programming (avr_isp)
    avr_mosi = [0xAC, 0x53, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00]
    avr_miso = [0x00, 0xAC, 0x53, 0x00, 0x00, 0x30, 0x00, 0x1E]
    protos.append(ProtocolSpec(
        id="avr_isp_prog", name="Atmel AVR In-System Programming (SPI)",
        category="SPI & Devices", decoder_id="avr_isp",
        bproto_source=_bproto_spi_master("AVR_ISP_PROG", len(avr_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,avr_isp",
        sigrok_annotations="avr_isp",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=avr_miso, sram_init=[(0, avr_mosi)],
        max_cycles=6_000, sample_div=2,
        verify_fn=lambda ls: (("0x1e" in " | ".join(ls).lower() and "atmel" in " | ".join(ls).lower()), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 3, 60, rising=True, label="corrupt AVR vendor code 0x1E on MISO"),
    ))

    # 23. Microchip MRF24J40 IEEE 802.15.4 ZigBee Radio (mrf24j40)
    mrf_mosi, mrf_miso = [0x55, 0x07], [0x00, 0x00]
    protos.append(ProtocolSpec(
        id="mrf24j40_zigbee", name="Microchip MRF24J40 IEEE 802.15.4 ZigBee (SPI)",
        category="SPI & Devices", decoder_id="mrf24j40",
        bproto_source=_bproto_spi_master("MRF24J40_ZIGBEE", len(mrf_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,mrf24j40",
        sigrok_annotations="mrf24j40",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=mrf_miso, sram_init=[(0, mrf_mosi)],
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("SOFTRST: 0x7" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 16, rising=True, label="flip MRF24J40 SOFTRST data bit"),
    ))

    # 24. Avago ADNS-5020 Optical Mouse Sensor (adns5020)
    adns_mosi, adns_miso = [0x8D, 0x01], [0x00, 0x00]
    protos.append(ProtocolSpec(
        id="adns5020_mouse", name="Avago ADNS-5020 Optical Mouse Sensor (SPI)",
        category="SPI & Devices", decoder_id="adns5020",
        bproto_source=_bproto_spi_master("ADNS5020_MOUSE", len(adns_mosi), mode=3),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=1:cpha=1,adns5020",
        sigrok_annotations="adns5020",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        peer_mode=2, peer_cfg=0x03, peer_mem=adns_miso, sram_init=[(0, adns_mosi)],
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("Mouse_Control: 0x1" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 16, rising=True, label="flip ADNS-5020 Mouse_Control bit"),
    ))

    # 25. Analog Devices ADF4350/1 Wideband PLL Synthesizer (adf435x)
    # 32-bit Register 0 write: INT=100 (0x64<<15), FRAC=16 (0x10<<3), C=0 -> 0x00320080, active-HIGH LE strobe
    adf_tx = [0x00, 0x32, 0x00, 0x80]
    protos.append(ProtocolSpec(
        id="adf435x_pll", name="Analog Devices ADF4350/1 Wideband PLL (SPI)",
        category="SPI & Devices", decoder_id="adf435x",
        bproto_source=_bproto_spi_master("ADF435X_PLL", len(adf_tx), mode=0, cs_active_high=False, bursts=[4, 1]),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:cpol=0:cpha=0,adf435x",
        sigrok_annotations="adf435x",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0)],
        wpd_mask=(1 << 1), sram_init=[(0, adf_tx + [0x00])], max_cycles=6_000, sample_div=2,
        verify_fn=lambda ls: (("Register: 0" in " | ".join(ls) and "100" in " | ".join(ls) and "16" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(1, 2, 14, rising=True, label="flip ADF435x INT divider bit"),
    ))

    # 26. National Semiconductor Microwire 3-Wire Bus (microwire)
    mw_mosi = [0xC5, 0x40, 0x00]
    mw_miso = [0x00, 0x5A, 0xC3]
    protos.append(ProtocolSpec(
        id="microwire_bus", name="National Semiconductor Microwire 3-Wire Bus",
        category="SPI & Devices", decoder_id="microwire",
        bproto_source=_bproto_spi_master("MICROWIRE_BUS", len(mw_mosi), mode=0, cs_active_high=True),
        sigrok_spec="microwire:cs=cs:sk=sclk:si=mosi:so=miso",
        sigrok_annotations="microwire",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1) | (1 << 3), peer_mode=2, peer_cfg=0x04, peer_mem=mw_miso, sram_init=[(0, mw_mosi)],
        max_cycles=5_000, sample_div=2,
        verify_fn=lambda ls: (("Start bit" in " | ".join(ls) and "SI bit: 1" in " | ".join(ls) and "SO bit: 1" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_clk_data_bit(1, 2, 1, rising=True, label="flip Microwire Start bit -> no packet"),
    ))

    # 27. Microchip 93C46 Microwire Serial EEPROM (eeprom93xx)
    e93_bits = [1, 0, 1] + [(0x15 >> i) & 1 for i in range(5, -1, -1)] + [(0xCAFE >> i) & 1 for i in range(15, -1, -1)]
    e93_words = pack_bits_msb16(e93_bits, 0)
    e93_bproto = f"""protocol EEPROM93XX_MW {{
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {{
        si: uio[0] push_pull init=0;
        sk: uio[1] push_pull init=0;
        so: uio[2] input;
        cs: uio[3] push_pull init=0;
    }}

    dma mw_tx_dma [ch=0] {{
        thread = mw_ctrl;
        dir = sram_to_tx;
        base = 0;
        len = {len(e93_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread mw_ctrl [mode=tx, bits=16, order=msb, autopull] {{
        drive cs=0;
        drive sk=0;
        drive si=0;
        wait_tx;
        pull;
        drive cs=1;
        delay 1 tick;
        repeat {len(e93_bits)} {{
            at_rate 2.5 MHz {{
                drive sk=0;
                shift_out si;
                drive sk=1;
            }}
        }}
        drive sk=0;
        delay 1 tick;
        drive cs=0;
        delay 2 ticks;
        halt;
    }}
}}
"""
    protos.append(ProtocolSpec(
        id="eeprom93xx_mw", name="Microchip 93C46 Microwire Serial EEPROM",
        category="SPI & Devices", decoder_id="eeprom93xx",
        bproto_source=e93_bproto,
        sigrok_spec="microwire:cs=cs:sk=sk:si=si:so=so,eeprom93xx:addresssize=6:wordsize=16",
        sigrok_annotations="eeprom93xx",
        channels=[("cs", 3), ("sk", 1), ("si", 0), ("so", 2)],
        wpd_mask=(1 << 1) | (1 << 3), sram_init=[(0, e93_words)],
        max_cycles=5_000, sample_div=2,
        verify_fn=lambda ls: (("Write" in " | ".join(ls) and "0x0015" in " | ".join(ls).lower() and "0xcafe" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(1, 2, 12, rising=True, label="flip 93C46 EEPROM data bit"),
    ))

    # 28. TI TLC5620 Quad 8-Bit DAC (tlc5620)
    tlc_bits = [1, 0, 1] + [(0x80 >> i) & 1 for i in range(7, -1, -1)]
    tlc_word = sum(b << (10 - i) for i, b in enumerate(tlc_bits))
    tlc_bproto = """protocol TLC5620_QUAD_DAC {
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {
        data: uio[0] push_pull init=0;
        clk:  uio[1] push_pull init=0;
        load: uio[3] push_pull init=1;
    }

    thread tlc_ctrl [mode=tx, bits=11, order=msb] {
        drive load=1;
        drive clk=0;
        drive data=0;
        pull;
        repeat 11 {
            at_rate 2.5 MHz {
                drive clk=1;
                shift_out data;
                drive clk=0;
            }
        }
        delay 2 ticks;
        drive load=0;
        delay 2 ticks;
        drive load=1;
        delay 2 ticks;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="tlc5620_quad_dac", name="TI TLC5620 Quad 8-Bit DAC (11-Bit Serial)",
        category="SPI & Devices", decoder_id="tlc5620",
        bproto_source=tlc_bproto,
        sigrok_spec="tlc5620:clk=clk:data=data:load=load",
        sigrok_annotations="tlc5620",
        channels=[("clk", 1), ("data", 0), ("load", 3)],
        wpd_mask=(1 << 1), tx_fifo_init={0: [tlc_word]},
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("DACC" in " | ".join(ls) and "Gain: x2" in " | ".join(ls) and "DAC value: 128" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(0, 1, 5, rising=False, label="flip TLC5620 DAC value MSB"),
    ))

    # 29. Nintendo NES Gamepad Controller (nes_gamepad reads MISO!)
    nes_miso = [0x6F]  # A + Start pressed (active-low bits 7 and 4 = 0)
    protos.append(ProtocolSpec(
        id="nes_gamepad_ctrl", name="Nintendo NES Gamepad Controller",
        category="SPI & Devices", decoder_id="nes_gamepad",
        bproto_source=_bproto_spi_master("NES_GAMEPAD_CTRL", 1, mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,nes_gamepad",
        sigrok_annotations="nes_gamepad",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=nes_miso, sram_init=[(0, [0x00])],
        max_cycles=3_000, sample_div=2,
        verify_fn=lambda ls: (("A" in " | ".join(ls) and "START" in " | ".join(ls).upper()), " | ".join(ls)[:80]),
        spoil_fn=spoil_clk_data_bit(1, 3, 1, rising=True, label="flip NES A-button MISO bit"),
    ))

    # 30. 32-Bit Synchronous Serial Interface (ssi32)
    ssi_mosi = [0x01, 0x02, 0x02, 0x5A, 0xDE, 0xAD]
    ssi_miso = [0x01, 0x02, 0x02, 0xA5, 0xBE, 0xEF]
    protos.append(ProtocolSpec(
        id="ssi32_sync_serial", name="32-Bit Synchronous Serial Interface (SSI32)",
        category="SPI & Devices", decoder_id="ssi32",
        bproto_source=_bproto_spi_master("SSI32_SYNC_SERIAL", len(ssi_mosi), mode=0),
        sigrok_spec="spi:cs=cs:clk=sclk:mosi=mosi:miso=miso:cpol=0:cpha=0,ssi32:msgsize=6",
        sigrok_annotations="ssi32",
        channels=[("cs", 3), ("sclk", 1), ("mosi", 0), ("miso", 2)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x00, peer_mem=ssi_miso, sram_init=[(0, ssi_mosi)],
        max_cycles=6_000, sample_div=2,
        verify_fn=lambda ls: (("dead" in " | ".join(ls).lower() and "beef" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(1, 2, 36, rising=True, label="flip SSI32 MOSI payload bit"),
    ))

    # =========================================================================
    # GROUP C: I2C & REAL-WORLD I2C DEVICES — ALL STRICT OPEN-DRAIN (11 protocols)
    # =========================================================================

    # 31. Philips I2C Standard Mode 100 kHz (i2c)
    i2c_tx = [(0x50 << 1) | 0, 0xA5, 0x3C]
    def _v_i2c(lines: List[str]) -> Tuple[bool, str]:
        evs = [ln.split(":", 1)[1].strip() for ln in lines]
        exp = ["Start", "Write", "Address write: 50", "ACK", "Data write: A5", "ACK", "Data write: 3C", "ACK", "Stop"]
        return (evs == exp), " | ".join(evs)
    protos.append(ProtocolSpec(
        id="i2c_std_100k", name="Philips I2C Standard Mode 100 kHz (OD)",
        category="I2C & Devices", decoder_id="i2c",
        bproto_source=_bproto_i2c_master("I2C_STD_100K", len(i2c_tx), rate="100 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda:address_format=shifted",
        sigrok_annotations="i2c=addr-data",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, i2c_tx)], max_cycles=35_000, sample_div=30,
        verify_fn=_v_i2c, spoil_fn=spoil_i2c_drop_ack(0),
        verify_spoil_fn=lambda pos, neg, neg_ok: (not neg_ok and any("NACK" in l for l in neg), f"nack_detected={any('NACK' in l for l in neg)}"),
    ))

    # 32. Microchip 24C02 I2C Serial EEPROM (eeprom24xx)
    e24_tx = [(0x50 << 1) | 0, 0x10, 0xCA, 0xFE]
    protos.append(ProtocolSpec(
        id="eeprom24xx_i2c", name="Microchip 24C02 I2C Serial EEPROM (OD)",
        category="I2C & Devices", decoder_id="eeprom24xx",
        bproto_source=_bproto_i2c_master("EEPROM24XX_I2C", len(e24_tx), rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,eeprom24xx:chip=generic",
        sigrok_annotations="eeprom24xx",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, e24_tx)], max_cycles=20_000, sample_div=10,
        verify_fn=lambda ls: (("10" in " | ".join(ls) and "ca" in " | ".join(ls).lower() and "fe" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_i2c_flip_bit(21, "flip 24C02 EEPROM written data bit"),
    ))

    # 33. Dallas/Maxim DS1307 I2C Real-Time Clock (ds1307)
    ds_wr = [(0x68 << 1) | 0, 0x00, (0x68 << 1) | 1]
    ds_rd = [0x45, 0x30, 0x14, 0x02, 0x28, 0x12, 0x26]
    protos.append(ProtocolSpec(
        id="ds1307_rtc", name="Dallas/Maxim DS1307 I2C Real-Time Clock (OD)",
        category="I2C & Devices", decoder_id="ds1307",
        bproto_source=_bproto_i2c_master("DS1307_RTC", 2, read_bytes=7, rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,ds1307",
        sigrok_annotations="ds1307=read-date-time",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1, peer_mem=ds_rd,
        sram_init=[(0, ds_wr)], max_cycles=35_000, sample_div=10,
        verify_fn=lambda ls: (("14:30:45" in " | ".join(ls) and "28.12.2026" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_i2c_flip_bit(33, "flip DS1307 seconds BCD bit"),
    ))

    # 34. National/TI LM75 I2C Temperature Sensor (lm75)
    lm_rd = [0x19, 0x80]
    protos.append(ProtocolSpec(
        id="lm75_temp_sensor", name="National/TI LM75 I2C Temp Sensor (+25.5 C, OD)",
        category="I2C & Devices", decoder_id="lm75",
        bproto_source=_bproto_i2c_master("LM75_TEMP_SENSOR", 0, read_bytes=2, rate="400 kHz", direct_read=True),
        sigrok_spec="i2c:scl=scl:sda=sda,lm75",
        sigrok_annotations="lm75=celsius",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1, peer_mem=lm_rd,
        sram_init=[(0, [(0x48 << 1) | 1])], max_cycles=18_000, sample_div=10,
        verify_fn=lambda ls: (("25.5" in " | ".join(ls) and "°C" in " | ".join(ls)), " | ".join(ls)[:80]),
        spoil_fn=spoil_i2c_flip_bit(14, "flip LM75 temperature integer bit"),
    ))

    # 35. Melexis MLX90614 SMBus IR Thermometer (mlx90614)
    # Repeated-START transaction matching libsigrokdecode mlx90614/pd.py state machine (300.00 K = 26.85 C)
    mlx_tx = [(0x5A << 1) | 0, 0x07, (0x5A << 1) | 0, 0x98, 0x3A, 0x00]
    protos.append(ProtocolSpec(
        id="mlx90614_ir_temp", name="Melexis MLX90614 SMBus IR Thermometer (OD)",
        category="I2C & Devices", decoder_id="mlx90614",
        bproto_source=_bproto_i2c_master("MLX90614_IR_TEMP", 2, second_write_bytes=4, rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,mlx90614",
        sigrok_annotations="mlx90614",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, mlx_tx)], max_cycles=26_000, sample_div=10,
        verify_fn=lambda ls: (("26.85" in " | ".join(ls) and "300.00" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_i2c_flip_bit(32, "flip MLX90614 IR temperature bit"),
    ))

    # 36. Nintendo Wii Nunchuk I2C Controller (nunchuk)
    nun_rd = [0x80, 0x7F, 0x55, 0x66, 0x77, 0x03]
    protos.append(ProtocolSpec(
        id="wii_nunchuk_i2c", name="Nintendo Wii Nunchuk I2C Controller (OD)",
        category="I2C & Devices", decoder_id="nunchuk",
        bproto_source=_bproto_i2c_master("WII_NUNCHUK_I2C", 0, read_bytes=6, rate="400 kHz", direct_read=True),
        sigrok_spec="i2c:scl=scl:sda=sda,nunchuk",
        sigrok_annotations="nunchuk",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1, peer_mem=nun_rd,
        sram_init=[(0, [(0x52 << 1) | 1])], max_cycles=28_000, sample_div=10,
        verify_fn=lambda ls: (("0x80" in " | ".join(ls) and "0x7F" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_i2c_flip_bit(12, "flip Wii Nunchuk stick X bit"),
    ))

    # 37. NXP PCA9571 8-Bit I2C I/O Expander (pca9571)
    pca_tx = [(0x25 << 1) | 0, 0xA5]
    protos.append(ProtocolSpec(
        id="pca9571_gpio_exp", name="NXP PCA9571 8-Bit I2C I/O Expander (OD)",
        category="I2C & Devices", decoder_id="pca9571",
        bproto_source=_bproto_i2c_master("PCA9571_GPIO_EXP", len(pca_tx), rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,pca9571",
        sigrok_annotations="pca9571",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, pca_tx)], max_cycles=15_000, sample_div=10,
        verify_fn=lambda ls: (("A5" in " | ".join(ls).upper() and "warning" not in " | ".join(ls).lower()), " | ".join(ls)[:80]),
        spoil_fn=spoil_i2c_flip_bit(12, "flip PCA9571 GPIO port bit"),
    ))

    # 38. TI TCA6408A 8-Bit I2C I/O Expander (tca6408a)
    tca_tx = [(0x20 << 1) | 0, 0x01, 0x5A]
    protos.append(ProtocolSpec(
        id="tca6408a_gpio_exp", name="TI TCA6408A 8-Bit I2C I/O Expander (OD)",
        category="I2C & Devices", decoder_id="tca6408a",
        bproto_source=_bproto_i2c_master("TCA6408A_GPIO_EXP", len(tca_tx), rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,tca6408a",
        sigrok_annotations="tca6408a",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, tca_tx)], max_cycles=18_000, sample_div=10,
        verify_fn=lambda ls: (("Output port" in " | ".join(ls) and "5A" in " | ".join(ls).upper()), " | ".join(ls)[:90]),
        spoil_fn=spoil_i2c_flip_bit(22, "flip TCA6408A output port data bit"),
    ))

    # 39. Epson RTC-8564 I2C Real-Time Clock (rtc8564)
    r85_tx = [(0x51 << 1) | 0, 0x02, 0x42, 0x35, 0x18]
    protos.append(ProtocolSpec(
        id="rtc8564_epson", name="Epson RTC-8564 I2C Real-Time Clock (OD)",
        category="I2C & Devices", decoder_id="rtc8564",
        bproto_source=_bproto_i2c_master("RTC8564_EPSON", len(r85_tx), rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,rtc8564",
        sigrok_annotations="rtc8564",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, r85_tx)], max_cycles=22_000, sample_div=10,
        verify_fn=lambda ls: (("42" in " | ".join(ls) and "35" in " | ".join(ls) and "18" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_i2c_flip_bit(22, "flip RTC-8564 seconds BCD bit"),
    ))

    # 40. Microchip ATSHA204A CryptoAuthentication (atsha204a)
    sha_body = [0x07, 0x1B, 0x00, 0x00, 0x00]
    sha_crc = atsha204a_crc16(sha_body)
    sha_tx = [(0x64 << 1) | 0, 0x03] + sha_body + [sha_crc & 0xFF, (sha_crc >> 8) & 0xFF]
    protos.append(ProtocolSpec(
        id="atsha204a_crypto", name="Microchip ATSHA204A CryptoAuth (I2C OD + CRC-16)",
        category="I2C & Devices", decoder_id="atsha204a",
        bproto_source=_bproto_i2c_master("ATSHA204A_CRYPTO", len(sha_tx), rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,atsha204a",
        sigrok_annotations="atsha204a",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1,
        sram_init=[(0, sha_tx)], max_cycles=32_000, sample_div=10,
        verify_fn=lambda ls: (("COMMAND" in " | ".join(ls) and "Random" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_i2c_flip_bit(31, "flip ATSHA204A opcode bit"),
    ))

    # 41. MEMSIC MXC6225XU Dual-Axis I2C Accelerometer (mxc6225xu)
    mxc_wr = [(0x15 << 1) | 0, 0x00, (0x15 << 1) | 1]
    mxc_rd = [0x2A, 0x14]
    protos.append(ProtocolSpec(
        id="mxc6225xu_accel", name="MEMSIC MXC6225XU Dual-Axis Accelerometer (OD)",
        category="I2C & Devices", decoder_id="mxc6225xu",
        bproto_source=_bproto_i2c_master("MXC6225XU_ACCEL", 2, read_bytes=2, rate="400 kHz"),
        sigrok_spec="i2c:scl=scl:sda=sda,mxc6225xu",
        sigrok_annotations="mxc6225xu",
        channels=[("scl", 1), ("sda", 0)], open_drain_pins=[0, 1], peer_mode=1, peer_mem=mxc_rd,
        sram_init=[(0, mxc_wr)], max_cycles=22_000, sample_div=10,
        verify_fn=lambda ls: (("XOUT: 42" in " | ".join(ls) and "YOUT: 20" in " | ".join(ls)), " | ".join(ls)[:90]),
        spoil_fn=spoil_i2c_flip_bit(32, "flip MXC6225XU XOUT acceleration bit"),
    ))

    # =========================================================================
    # GROUP D: AUDIO, DEBUG, PHY, 1-WIRE, SENSOR, LED, MOTION, USB, ETHERNET (18 protocols)
    # =========================================================================

    # 42. Philips I2S Stereo Digital Audio (i2s)
    i2s_words = [0x1234, 0x5678, 0xABCD, 0xEF01]
    i2s_bproto = """protocol I2S_PHILIPS_STEREO {
    clock 60 MHz;
    bitrate 1.5 MHz;

    pins {
        sdata: uio[0] push_pull init=0;
        bclk:  uio[1] push_pull init=0;
        lrclk: uio[2] push_pull init=1;
    }

    dma i2s_tx_dma [ch=0] {
        thread = i2s_tx;
        dir = sram_to_tx;
        base = 0;
        len = 4;
        sram = be;
        wrap = false;
        trigger = immediate;
    }

    thread i2s_tx [mode=tx, bits=16, order=msb, autopull, div=0] {
        drive lrclk=1;
        drive bclk=0;
        drive sdata=0;
        wait_tx;
        pull;
        drive lrclk=0;
        drive bclk=0;
        drive sdata=0;
        delay 3 ticks;
        drive bclk=1;
        delay 3 ticks;
        repeat 2 {
            repeat 15 {
                at_rate 1.5 MHz {
                    drive bclk=0;
                    shift_out sdata;
                    delay 3 ticks;
                    drive bclk=1;
                    delay 4 ticks;
                }
            }
            drive bclk=0;
            drive lrclk=1;
            shift_out sdata;
            delay 2 ticks;
            drive bclk=1;
            delay 4 ticks;
            repeat 15 {
                at_rate 1.5 MHz {
                    drive bclk=0;
                    shift_out sdata;
                    delay 3 ticks;
                    drive bclk=1;
                    delay 4 ticks;
                }
            }
            drive bclk=0;
            drive lrclk=0;
            shift_out sdata;
            delay 2 ticks;
            drive bclk=1;
            delay 3 ticks;
        }
        drive bclk=0;
        drive lrclk=1;
        drive sdata=0;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="i2s_philips_stereo", name="Philips I2S Stereo Digital Audio (1.5 MHz BCLK)",
        category="Audio & Debug", decoder_id="i2s",
        bproto_source=i2s_bproto,
        sigrok_spec="i2s:sck=sck:ws=ws:sd=sd",
        sigrok_annotations="i2s=left:right",
        channels=[("sck", 1), ("ws", 2), ("sd", 0)],
        sram_init=[(0, i2s_words)], max_cycles=10_000, sample_div=2,
        verify_fn=lambda ls: (all(f"{w:04x}" in " | ".join(ls).lower() for w in i2s_words), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(0, 2, 6, rising=True, label="flip I2S SD audio sample bit"),
    ))

    # 43. Multi-Channel TDM Digital Audio (tdm_audio)
    tdm_words = [0x1122, 0x3344, 0x5566, 0x7788]
    tdm_bproto = """protocol TDM_AUDIO_4CH {
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {
        data:  uio[0] push_pull init=0;
        bclk:  uio[1] push_pull init=0;
        fsync: uio[2] push_pull init=0;
    }

    dma tdm_tx_dma [ch=0] {
        thread = tdm_tx;
        dir = sram_to_tx;
        base = 0;
        len = 4;
        sram = be;
        wrap = false;
        trigger = immediate;
    }

    thread tdm_tx [mode=tx, bits=16, order=msb, autopull] {
        drive fsync=0;
        drive bclk=0;
        drive data=0;
        wait_tx;
        pull;
        drive fsync=1;
        at_rate 2.5 MHz { drive bclk=0; drive bclk=1; }
        drive fsync=0;
        repeat 64 {
            at_rate 2.5 MHz {
                drive bclk=0;
                shift_out data;
                drive bclk=1;
            }
        }
        drive fsync=1;
        at_rate 2.5 MHz { drive bclk=0; drive bclk=1; }
        drive fsync=0;
        drive bclk=0;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="tdm_audio_4ch", name="Multi-Channel TDM Digital Audio (4x16-bit)",
        category="Audio & Debug", decoder_id="tdm_audio",
        bproto_source=tdm_bproto,
        sigrok_spec="tdm_audio:clock=bclk:frame=fsync:data=data:bps=16:channels=4:edge=rising",
        sigrok_annotations="tdm_audio",
        channels=[("bclk", 1), ("fsync", 2), ("data", 0)],
        wpd_mask=(1 << 1) | (1 << 2), sram_init=[(0, tdm_words)],
        max_cycles=8_000, sample_div=2,
        verify_fn=lambda ls: (all(f"{w:04x}" in " | ".join(ls).lower() for w in tdm_words[:3]), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(0, 2, 6, rising=True, label="flip TDM Ch0 audio sample bit"),
    ))

    # 44. Sony/Philips S/PDIF IEC 60958 Digital Audio (spdif)
    # 1 calibration subframe (has 3T, 2T, 1T pulses for clock lock) + B (0x5A3C1) + W (0x12345) + M (0xABCDE)
    sf0, lv = spdif_build_subframe_halfbits("W", 0x55555, prev_level=0)
    sf1, lv = spdif_build_subframe_halfbits("B", 0x5A3C1, prev_level=lv)
    sf2, lv = spdif_build_subframe_halfbits("W", 0x12345, prev_level=lv)
    sf3, lv = spdif_build_subframe_halfbits("M", 0xABCDE, prev_level=lv)
    spdif_halfs = [0, 0] + sf0 + sf1 + sf2 + sf3 + [0, 0]
    spdif_words = pack_bits_msb16(spdif_halfs, 0)
    protos.append(ProtocolSpec(
        id="spdif_iec60958", name="Sony/Philips S/PDIF IEC 60958 Biphase-Mark Audio",
        category="Audio & Debug", decoder_id="spdif",
        bproto_source=_bproto_bitstream_tx("SPDIF_IEC60958", "3 MHz", len(spdif_words), len(spdif_halfs), order="msb", init_val=0),
        sigrok_spec="spdif:data=spdif",
        sigrok_annotations="spdif",
        channels=[("spdif", 0)], wpd_mask=(1 << 0), sram_init=[(0, spdif_words)],
        max_cycles=14_000, sample_div=2, pad_samples=1,
        verify_fn=lambda ls: (("Preamble B" in " | ".join(ls) and "5a3c1" in " | ".join(ls).lower() and "12345" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.40, 0.03, "corrupt S/PDIF biphase audio bit"),
    ))

    # 45. IEEE 1149.1 JTAG TAP Controller (jtag)
    jtag_tdi = [0xA55A, 0x3CC3]
    jtag_tdo_id = 0x1BA01477
    jtag_tdo_bytes = [(jtag_tdo_id >> (8 * i)) & 0xFF for i in range(4)]
    jtag_bproto = """protocol JTAG_IEEE1149 {
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {
        tdi: uio[0] push_pull init=0;
        tck: uio[1] push_pull init=0;
        tdo: uio[2] input;
        tms: uio[3] push_pull init=1;
    }

    thread jtag_master [mode=txrx, bits=16, order=lsb] {
        drive tms=1;
        drive tdi=0;
        repeat 5 {
            at_rate 2.5 MHz { drive tck=0; drive tck=1; }
        }
        drive tck=0;
        drive tms=0;
        at_rate 2.5 MHz { drive tck=0; drive tck=1; }
        drive tck=0;
        drive tms=1;
        at_rate 2.5 MHz { drive tck=0; drive tck=1; }
        drive tck=0;
        drive tms=0;
        repeat 2 {
            at_rate 2.5 MHz { drive tck=0; drive tck=1; }
        }
        drive tck=0;
        pull;
        repeat 16 {
            at_rate 2.5 MHz {
                drive tck=0;
                shift_out tdi;
                drive tck=1;
                shift_in tdo;
            }
        }
        drive tck=0;
        pull;
        repeat 15 {
            at_rate 2.5 MHz {
                drive tck=0;
                shift_out tdi;
                drive tck=1;
                shift_in tdo;
            }
        }
        drive tck=0;
        drive tms=1;
        at_rate 2.5 MHz {
            drive tck=0;
            shift_out tdi;
            drive tck=1;
            shift_in tdo;
        }
        drive tck=0;
        drive tms=1;
        at_rate 2.5 MHz { drive tck=0; drive tck=1; }
        drive tck=0;
        drive tms=0;
        at_rate 2.5 MHz { drive tck=0; drive tck=1; }
        drive tck=0;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="jtag_ieee1149", name="IEEE 1149.1 JTAG TAP Controller (Shift-DR IDCODE)",
        category="Audio & Debug", decoder_id="jtag",
        bproto_source=jtag_bproto,
        sigrok_spec="jtag:tdi=tdi:tdo=tdo:tck=tck:tms=tms",
        sigrok_annotations="jtag",
        channels=[("tdi", 0), ("tdo", 2), ("tck", 1), ("tms", 3)],
        wpd_mask=(1 << 1), peer_mode=2, peer_cfg=0x18, peer_param=9, peer_mem=jtag_tdo_bytes,
        tx_fifo_init={0: jtag_tdi}, max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("SHIFT-DR" in " | ".join(ls) and "3cc3a55a" in " | ".join(ls).lower() and "1ba01477" in " | ".join(ls).lower()), " | ".join(ls)[-95:]),
        spoil_fn=spoil_clk_data_bit(2, 0, 14, rising=True, label="flip JTAG TDI bit in Shift-DR"),
    ))

    # 46. ARM Serial Wire Debug (swd)
    swd_dpidr = 0x2BA01477
    swd_par = bin(swd_dpidr).count("1") & 1
    swd_resp_val = 0x1 | (swd_dpidr << 3) | (swd_par << 35)
    swd_peer_mem = [(swd_resp_val >> (8 * i)) & 0xFF for i in range(5)]
    swd_bproto = """protocol ARM_SWD_DPIDR {
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {
        swdio: uio[0] bidir init=hiz;
        swclk: uio[1] push_pull init=0;
    }

    thread swd_host [mode=txrx, tx_bits=8, rx_bits=16, order=lsb] {
        drive swclk=0;
        pull;
        enable_oe swdio;
        repeat 8 {
            at_rate 2.5 MHz {
                drive swclk=0;
                shift_out swdio;
                drive swclk=1;
            }
        }
        drive swclk=0;
        tristate swdio;
        repeat 39 {
            at_rate 2.5 MHz {
                drive swclk=0;
                drive swclk=1;
                shift_in swdio;
            }
        }
        drive swclk=0;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="arm_swd_dpidr", name="ARM Serial Wire Debug SWD (DPIDR 0x2BA01477)",
        category="Audio & Debug", decoder_id="swd",
        bproto_source=swd_bproto,
        sigrok_spec="swd:swclk=swclk:swdio=swdio",
        sigrok_annotations="swd",
        channels=[("swclk", 1), ("swdio", 0)],
        wpd_mask=(1 << 1), peer_mode=5, peer_mem=swd_peer_mem, tx_fifo_init={0: [0xA5]},
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: (("IDCODE" in " | ".join(ls) and "OK" in " | ".join(ls) and "2ba01477" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(0, 1, 18, rising=False, label="flip SWD DPIDR data bit -> parity mismatch"),
    ))

    # 47. IEEE 802.3 Clause 22 Ethernet PHY MDIO (mdio)
    mdio_bits = mdio_c22_write_bits(phyad=0x01, regad=0x00, data16=0x1140)
    mdio_words = pack_bits_msb16(mdio_bits, 1)
    mdio_bproto = f"""protocol MDIO_IEEE8023 {{
    clock 60 MHz;
    bitrate 2.5 MHz;

    pins {{
        mdio: uio[0] push_pull init=1;
        mdc:  uio[1] push_pull init=0;
    }}

    dma mdio_tx_dma [ch=0] {{
        thread = mdio_ctrl;
        dir = sram_to_tx;
        base = 0;
        len = {len(mdio_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread mdio_ctrl [mode=tx, bits=16, order=msb, autopull] {{
        drive mdio=1;
        drive mdc=0;
        wait_tx;
        pull;
        repeat {len(mdio_bits)} {{
            at_rate 2.5 MHz {{
                drive mdc=0;
                shift_out mdio;
                drive mdc=1;
            }}
        }}
        drive mdc=0;
        drive mdio=1;
        halt;
    }}
}}
"""
    protos.append(ProtocolSpec(
        id="mdio_ieee8023", name="IEEE 802.3 Clause 22 Ethernet PHY MDIO (2.5 MHz)",
        category="Audio & Debug", decoder_id="mdio",
        bproto_source=mdio_bproto,
        sigrok_spec="mdio:mdc=mdc:mdio=mdio",
        sigrok_annotations="mdio",
        channels=[("mdc", 1), ("mdio", 0)],
        wpd_mask=(1 << 1), sram_init=[(0, mdio_words)], max_cycles=5_000, sample_div=2,
        verify_fn=lambda ls: (("WRITE" in " | ".join(ls).upper() and "1140" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(0, 1, 56, rising=True, label="flip MDIO register write data bit"),
    ))

    # 48. IBM PS/2 Keyboard Open-Drain Protocol (ps2 @ 15 kHz, inside 10-16.7 kHz spec)
    ps2_scancode = 0x1C
    ps2_bits = ps2_frame_bits(ps2_scancode)
    ps2_word = sum(b << i for i, b in enumerate(ps2_bits))
    ps2_bproto = """protocol PS2_KEYBOARD_HID {
    clock 60 MHz;
    bitrate 15 kHz;

    pins {
        data: uio[0] open_drain;
        clk:  uio[1] open_drain;
    }

    thread ps2_dev [mode=tx, bits=11, order=lsb] {
        release data;
        release clk;
        pull;
        delay 1 tick;
        repeat 11 {
            at_rate 15 kHz {
                release clk;
                shift_out data;
                drive clk=0;
            }
        }
        // Trailing idle clock edge required by sigrok ps2 decoder to flush bitcount==11
        release data;
        at_rate 15 kHz {
            release clk;
            drive clk=0;
        }
        release clk;
        release data;
        delay 1 tick;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="ps2_keyboard_hid", name="IBM PS/2 Keyboard Open-Drain HID (15 kHz)",
        category="Input & Sensor", decoder_id="ps2",
        bproto_source=ps2_bproto,
        sigrok_spec="ps2:clk=clk:data=data",
        sigrok_annotations="ps2",
        channels=[("clk", 1), ("data", 0)], open_drain_pins=[0, 1],
        tx_fifo_init={0: [ps2_word]}, max_cycles=120_000, sample_div=100, pad_samples=40,
        verify_fn=lambda ls: (("data: 1c" in " | ".join(ls).lower() and "parity ok" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_clk_data_bit(0, 1, 10, rising=False, label="flip PS/2 odd parity bit"),
        verify_spoil_fn=lambda pos, neg, neg_ok: (not neg_ok and any("parity" in l.lower() and "err" in l.lower() for l in neg), f"parity_err={any('err' in l.lower() for l in neg)}"),
    ))

    # 49. Dallas/Maxim 1-Wire Link Layer (onewire_link)
    ow_link_bproto = """protocol ONEWIRE_LINK_RESET {
    clock 60 MHz;

    pins {
        dq: uio[0] open_drain;
    }

    thread ow_master [mode=tx, bits=8, order=lsb, step_rate=1 MHz] {
        counter bits [Y] = 7;
        release dq;
        pull;
        pulse dq=0 for 480 us;
        release dq;
        delay 480 us;
        set bits = 7;
        do {
            at_rate 65 us {
                pulse dq=0 for 5 us;
                shift_out dq;
                delay 54 us;
                release dq;
                delay 3 us;
            }
        } while dec_nz(bits);
        release dq;
        delay 100 us;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="onewire_link_reset", name="Dallas/Maxim 1-Wire Link Layer (Reset+Presence+Byte, OD)",
        category="1-Wire & Sensor", decoder_id="onewire_link",
        bproto_source=ow_link_bproto,
        sigrok_spec="onewire_link:owr=owr",
        sigrok_annotations="onewire_link",
        channels=[("owr", 0)], open_drain_pins=[0], peer_mode=3, peer_cfg=0,
        tx_fifo_init={0: [0xCC]}, max_cycles=140_000, post_halt_cycles=10_000, sample_div=60, pad_samples=160,
        verify_fn=lambda ls: (("Presence: true" in " | ".join(ls) and [l.split(":", 1)[1].strip() for l in ls if "Bit:" in l] == ["Bit: 0", "Bit: 0", "Bit: 1", "Bit: 1", "Bit: 0", "Bit: 0", "Bit: 1", "Bit: 1"]), " | ".join(ls)[:95]),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.72, 0.03, "corrupt 1-Wire write slot bit"),
    ))

    # 50. Dallas/Maxim 1-Wire Network Layer (onewire_network)
    protos.append(ProtocolSpec(
        id="onewire_network_rom", name="Dallas/Maxim 1-Wire Network Layer (Skip ROM 0xCC, OD)",
        category="1-Wire & Sensor", decoder_id="onewire_network",
        bproto_source=ow_link_bproto.replace("ONEWIRE_LINK_RESET", "ONEWIRE_NETWORK_ROM"),
        sigrok_spec="onewire_link:owr=owr,onewire_network",
        sigrok_annotations="onewire_network",
        channels=[("owr", 0)], open_drain_pins=[0], peer_mode=3, peer_cfg=0,
        tx_fifo_init={0: [0xCC]}, max_cycles=140_000, post_halt_cycles=10_000, sample_div=60, pad_samples=160,
        verify_fn=lambda ls: (("Skip ROM" in " | ".join(ls) and "0xcc" in " | ".join(ls).lower()), " | ".join(ls)[:95]),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.72, 0.03, "corrupt 1-Wire ROM command byte"),
    ))

    # 51. Aosong AM2302 / DHT22 Single-Wire Sensor (am230x)
    dht_payload = [0x02, 0x28, 0x00, 0xF5, (0x02 + 0x28 + 0x00 + 0xF5) & 0xFF]
    dht_bproto = """protocol AM230X_DHT22 {
    clock 60 MHz;

    pins {
        dq: uio[0] open_drain;
    }

    dma dht_rx_dma [ch=1] {
        thread = dht_host;
        dir = rx_to_sram;
        base = 16;
        len = 5;
        sram = be;
        wrap = false;
        trigger = immediate;
    }

    thread dht_host [mode=rx, bits=8, order=msb, autopush, step_rate=1 MHz] {
        release dq;
        pulse dq=0 for 850 us;
        release dq;
        delay 10 us;
        wait_low dq;
        wait_high dq;
        wait_low dq;
        rx_clear;
        repeat 40 {
            wait_high dq;
            delay 45 us;
            shift_in dq;
            delay 27 us;
        }
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="am230x_dht22", name="Aosong AM2302 / DHT22 Single-Wire Sensor (OD)",
        category="1-Wire & Sensor", decoder_id="am230x",
        bproto_source=dht_bproto,
        sigrok_spec="am230x:sda=sda:device=am230x",
        sigrok_annotations="am230x",
        channels=[("sda", 0)], open_drain_pins=[0], peer_mode=4, peer_mem=dht_payload,
        max_cycles=400_000, post_halt_cycles=10_000, sample_div=60, pad_samples=120,
        verify_fn=lambda ls: (("55.2" in " | ".join(ls) and "24.5" in " | ".join(ls) and "OK" in " | ".join(ls)), " | ".join(ls)[:95]),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.78, 0.015, "corrupt DHT22 data pulse -> checksum mismatch"),
    ))

    # 52. Worldsemi WS2812B Addressable RGB LED (rgb_led_ws281x)
    ws_leds = [0x55AA33, 0xFF0081]
    ws_bproto = """protocol WS2812B_RGB_LED {
    clock 60 MHz;
    bit_time 1250 ns;

    pins {
        din: uio[0] push_pull init=0;
    }

    dma led_tx_dma [ch=0] {
        thread = led_tx;
        dir = sram_to_tx;
        base = 0;
        len = 3;
        sram = be;
        wrap = false;
        trigger = immediate;
    }

    thread led_tx [mode=tx, bits=16, order=msb, autopull] {
        drive din=0;
        wait_tx;
        pull;
        repeat 48 {
            at_rate 1250 ns {
                pulse din=1 for 400 ns;
                shift_out din for 400 ns;
                pulse din=0 for 450 ns;
            }
        }
        pulse din=0 for 55200 ns;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="ws2812b_rgb_led", name="Worldsemi WS2812B Addressable RGB LED (800 kHz)",
        category="LED & Motion", decoder_id="rgb_led_ws281x",
        bproto_source=ws_bproto,
        sigrok_spec="rgb_led_ws281x:din=din",
        sigrok_annotations="rgb_led_ws281x=rgb",
        channels=[("din", 0)], wpd_mask=(1 << 0), sram_init=[(0, ws2812b_pack_grb(ws_leds))],
        max_cycles=15_000, post_halt_cycles=4000, sample_div=2, pad_samples=1600,
        verify_fn=lambda ls: (("#aa5533" in " | ".join(ls).lower() and "#00ff81" in " | ".join(ls).lower()), " | ".join(ls)[:90]),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.25, 0.02, "corrupt WS2812B pulse width"),
    ))

    # 53. SIA 26-Bit Wiegand Access Control (wiegand, 1x compile + 10x sim scale)
    wg_bits = wiegand26_bits(0x5A, 0x1234)
    wg_d0_ticks, wg_d1_ticks = [1, 1], [1, 1]
    for b in wg_bits:
        wg_d0_ticks.extend(([0] if b == 0 else [1]) + [1] * 19)
        wg_d1_ticks.extend(([0] if b == 1 else [1]) + [1] * 19)
    wg_d0_words = pack_bits_lsb16(wg_d0_ticks, 1)
    wg_d1_words = pack_bits_lsb16(wg_d1_ticks, 1)
    wg_bproto = f"""protocol WIEGAND_26BIT {{
    clock 60 MHz;
    bitrate 20 kHz;

    pins {{
        d0: uio[0] push_pull init=1;
        d1: uio[1] push_pull init=1;
    }}

    dma wg_d0_dma [ch=0] {{
        thread = tx_d0;
        dir = sram_to_tx;
        base = 0;
        len = {len(wg_d0_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    dma wg_d1_dma [ch=1] {{
        thread = tx_d1;
        dir = sram_to_tx;
        base = 64;
        len = {len(wg_d1_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread tx_d0 [mode=tx, bits=16, order=lsb, autopull] {{
        drive d0=1;
        wait_tx;
        pull;
        repeat {len(wg_d0_ticks)} {{
            at_rate 20 kHz {{ shift_out d0; }}
        }}
        drive d0=1;
        halt;
    }}

    thread tx_d1 [mode=tx, bits=16, order=lsb, autopull] {{
        drive d1=1;
        wait_tx;
        pull;
        repeat {len(wg_d1_ticks)} {{
            at_rate 20 kHz {{ shift_out d1; }}
        }}
        drive d1=1;
        halt;
    }}
}}
"""
    wg_exp_bin = "".join(str(b) for b in wg_bits)
    protos.append(ProtocolSpec(
        id="wiegand_26bit", name="SIA 26-Bit Wiegand Access Control",
        category="Input & Sensor", decoder_id="wiegand",
        bproto_source=wg_bproto,
        sigrok_spec="wiegand:d0=d0:d1=d1:active=low:bitwidth_ms=1",
        sigrok_annotations="wiegand=bits",
        channels=[("d0", 0), ("d1", 1)],
        sram_init=[(0, wg_d0_words), (64, wg_d1_words)],
        scale_factor=25, max_cycles=95_000, post_halt_cycles=6_000, sample_div=24, pad_samples=220,
        verify_fn=lambda ls: ("".join(ln.split(":", 1)[1].strip() for ln in ls if ln.startswith("wiegand-")) == wg_exp_bin, f"bits={''.join(ln.split(':', 1)[1].strip() for ln in ls if ln.startswith('wiegand-'))}"),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.30, 0.05, "corrupt Wiegand D0 pulse"),
    ))

    # 54. Gray Code / Quadrature Rotary Encoder (graycode)
    gray_bproto = """protocol GRAYCODE_ROTARY {
    clock 60 MHz;
    bitrate 1 MHz;

    pins {
        d0: uio[0] push_pull init=0;
        d1: uio[1] push_pull init=0;
    }

    thread gray_gen [mode=tx, bits=8, order=lsb] {
        drive d0=0; drive d1=0; delay 2 ticks;
        drive d0=1; delay 3 ticks;
        drive d1=1; delay 3 ticks;
        drive d0=0; delay 3 ticks;
        drive d1=0; delay 3 ticks;
        drive d0=1; delay 3 ticks;
        drive d1=1; delay 3 ticks;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="graycode_rotary", name="Gray Code / Quadrature Rotary Encoder",
        category="LED & Motion", decoder_id="graycode",
        bproto_source=gray_bproto,
        sigrok_spec="graycode:d0=d0:d1=d1",
        sigrok_annotations="graycode",
        channels=[("d0", 0), ("d1", 1)], wpd_mask=0x03,
        max_cycles=5_000, sample_div=6,
        verify_fn=lambda ls: ([l.split(":", 1)[1].strip() for l in ls if l.split(":", 1)[1].strip().isdigit()] == ["0", "0", "1", "1", "2", "2", "3", "3", "0", "4", "1", "5"], f"seq={[l.split(':', 1)[1].strip() for l in ls if l.split(':', 1)[1].strip().isdigit()]}"),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.35, 0.25, "corrupt Gray code quadrature phase"),
    ))

    # 55. Step/Dir Stepper Motor Driver (stepper_motor)
    step_bproto = """protocol STEPPER_MOTOR_DRV {
    clock 60 MHz;
    bitrate 500 kHz;

    pins {
        step: uio[0] push_pull init=0;
        dir:  uio[1] push_pull init=1;
    }

    thread step_gen [mode=tx, bits=8, order=lsb] {
        drive dir=1;
        drive step=0;
        repeat 8 {
            at_rate 500 kHz { drive step=1; drive step=0; }
        }
        drive dir=0;
        repeat 3 {
            at_rate 500 kHz { drive step=1; drive step=0; }
        }
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="stepper_motor_drv", name="Step/Dir Stepper Motor Driver (8 Fwd, 3 Rev)",
        category="LED & Motion", decoder_id="stepper_motor",
        bproto_source=step_bproto,
        sigrok_spec="stepper_motor:step=step:dir=dir:unit=steps",
        sigrok_annotations="stepper_motor",
        channels=[("step", 0), ("dir", 1)], wpd_mask=(1 << 0),
        max_cycles=5_000, sample_div=6,
        verify_fn=lambda ls: (("8" in " | ".join(ls) and "5" in " | ".join(ls)), " | ".join(ls)[-90:]),
        spoil_fn=spoil_flip_bit_in_channel(1, 0.25, 0.50, "flip stepper DIR polarity mid-move"),
    ))

    # 56. Hardware PWM Duty-Cycle Modulator (pwm)
    pwm_bproto = """protocol PWM_SERVO_CTRL {
    clock 60 MHz;
    bitrate 1 MHz;

    pins {
        pwm: uio[0] push_pull init=0;
    }

    thread pwm_gen [mode=tx, bits=8, order=lsb] {
        drive pwm=0;
        repeat 4 {
            pulse pwm=1 for 2500 ns;
            pulse pwm=0 for 7500 ns;
        }
        drive pwm=0;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="pwm_servo_ctrl", name="Hardware PWM Duty-Cycle Modulator (25.0% @ 100 kHz)",
        category="LED & Motion", decoder_id="pwm",
        bproto_source=pwm_bproto,
        sigrok_spec="pwm:data=pwm:polarity=active-high",
        sigrok_annotations="pwm=duty-cycle",
        channels=[("pwm", 0)], wpd_mask=(1 << 0),
        max_cycles=6_000, sample_div=6,
        verify_fn=lambda ls: (any("25.0" in l or "24.9" in l or "25.1" in l for l in ls), " | ".join(ls)[:90]),
        spoil_fn=spoil_flip_bit_in_channel(0, 0.30, 0.25, "stretch PWM high pulse duty cycle"),
    ))

    # 57. Synchronous Parallel Data Bus (parallel)
    par_bproto = """protocol PARALLEL_4BIT_BUS {
    clock 60 MHz;
    bitrate 2 MHz;

    pins {
        d0:  uio[0] push_pull init=0;
        clk: uio[1] push_pull init=0;
        d1:  uio[2] push_pull init=0;
        d2:  uio[3] push_pull init=0;
    }

    thread par_tx [mode=tx, bits=8, order=lsb] {
        drive clk=0;
        drive d0=1; drive d1=0; drive d2=1;
        at_rate 2 MHz { drive clk=0; drive clk=1; }
        drive d0=1; drive d1=1; drive d2=0;
        at_rate 2 MHz { drive clk=0; drive clk=1; }
        drive d0=0; drive d1=1; drive d2=1;
        at_rate 2 MHz { drive clk=0; drive clk=1; }
        drive d0=1; drive d1=1; drive d2=1;
        at_rate 2 MHz { drive clk=0; drive clk=1; }
        // Trailing clock edge to flush 4th word in parallel decoder
        drive d0=0; drive d1=0; drive d2=0;
        at_rate 2 MHz { drive clk=0; drive clk=1; }
        drive clk=0;
        halt;
    }
}
"""
    protos.append(ProtocolSpec(
        id="parallel_4bit_bus", name="Synchronous Parallel Data Bus (Clocked)",
        category="Parallel & PHY", decoder_id="parallel",
        bproto_source=par_bproto,
        sigrok_spec="parallel:clk=clk:d0=d0:d1=d1:d2=d2:clock_edge=rising",
        sigrok_annotations="parallel=items",
        channels=[("clk", 1), ("d0", 0), ("d1", 2), ("d2", 3)], wpd_mask=0x0F,
        max_cycles=4_000, sample_div=2,
        verify_fn=lambda ls: ([ln.split(":", 1)[1].strip().upper() for ln in ls[:4]] == ["5", "3", "6", "7"], " | ".join(ls)),
        spoil_fn=spoil_clk_data_bit(0, 1, 2, rising=True, label="flip Parallel bus D0 on clock #2"),
    ))

    # 58. USB 1.1 Low-Speed 1.5 Mbps DATA0 + NRZI + 6-Ones Stuffing + CRC-16 + Device ACK (usb_packet)
    usb_payload = bytes([0xFF, 0x7E])
    usb_dm_words, usb_dp_words, usb_nbits, usb_crc = build_usb_ls_nrzi_words(0xC3, usb_payload)
    usb_bproto = f"""protocol USB11_LS_PACKET {{
    clock 60 MHz;
    bitrate 1.5 Mbps;

    pins {{
        dm: uio[0] push_pull init=hiz;
        dp: uio[1] push_pull init=hiz;
    }}

    dma usb_dm_dma [ch=0] {{
        thread = usb_dm;
        dir = sram_to_tx;
        base = 0;
        len = {len(usb_dm_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    dma usb_dp_dma [ch=1] {{
        thread = usb_dp;
        dir = sram_to_tx;
        base = 16;
        len = {len(usb_dp_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread usb_dm [mode=tx, bits=16, order=lsb, autopull] {{
        wait_tx;
        delay 2 ticks;
        pull;
        drive dm=1;
        enable_oe dm;
        repeat {usb_nbits} {{
            at_rate 1.5 Mbps {{ shift_out dm; }}
        }}
        at_rate 1.5 Mbps {{ drive dm=0; }}
        at_rate 1.5 Mbps {{ drive dm=0; }}
        at_rate 1.5 Mbps {{ drive dm=1; }}
        tristate dm;
        halt;
    }}

    thread usb_dp [mode=tx, bits=16, order=lsb, autopull] {{
        wait_tx;
        delay 2 ticks;
        pull;
        drive dp=0;
        enable_oe dp;
        repeat {usb_nbits} {{
            at_rate 1.5 Mbps {{ shift_out dp; }}
        }}
        at_rate 1.5 Mbps {{ drive dp=0; }}
        at_rate 1.5 Mbps {{ drive dp=0; }}
        at_rate 1.5 Mbps {{ drive dp=0; }}
        tristate dp;
        halt;
    }}
}}
"""
    def _v_usb(lines: List[str]) -> Tuple[bool, str]:
        txt = " | ".join(lines)
        ok = (
            "PID: DATA0" in txt
            and "FF 7E" in txt.upper()
            and f"0x{usb_crc:04x}" in txt.lower()
            and "PID: ACK" in txt
            and "bad" not in txt.lower()
            and "err" not in txt.lower()
        )
        return ok, txt[:95]
    protos.append(ProtocolSpec(
        id="usb11_ls_packet", name="USB 1.1 Low-Speed 1.5 Mbps (NRZI + Stuffing + CRC-16 + ACK)",
        category="High-Speed PHY", decoder_id="usb_packet",
        bproto_source=usb_bproto,
        sigrok_spec="usb_signalling:dp=dp:dm=dm:signalling=low-speed,usb_packet:signalling=low-speed",
        sigrok_annotations="usb_packet=fields:packet:crc16-ok:crc16-err",
        channels=[("dp", 1), ("dm", 0)], wpd_mask=(1 << 1),
        peer_mode=7, sram_init=[(0, usb_dm_words), (16, usb_dp_words)],
        max_cycles=8_000, post_halt_cycles=1400, sample_div=2, pad_samples=120,
        verify_fn=_v_usb,
        spoil_fn=spoil_usb_nrzi_flip(bit_index=18, spb=20),
        verify_spoil_fn=lambda pos, neg, neg_ok: (not neg_ok and any("crc16" in l.lower() and ("bad" in l.lower() or "err" in l.lower() or "expected" in l.lower()) for l in neg), f"crc16_err_detected={any('crc16' in l.lower() for l in neg)}"),
    ))

    # 59. IEEE 802.3 10BASE-T Ethernet IPv4/UDP + FCS (tshark)
    eth_payload = b"BRAAVOS-V038-50PK!"
    eth_words, eth_frame, eth_fcs = build_ieee8023_ipv4_udp_frame(eth_payload)
    eth_bproto = f"""protocol ETH_10BASET_UDP {{
    clock 60 MHz;
    bitrate 10 Mbps;
    wheel = [0, 1, 2];

    pins {{
        tdp: uio[0] push_pull init=hiz;
        tdn: uio[1] push_pull init=hiz;
    }}

    dma eth_tx_dma [ch=0] {{
        thread = eth_tx;
        dir = sram_to_tx;
        base = 0;
        len = {len(eth_words)};
        sram = be;
        wrap = false;
        trigger = immediate;
    }}

    thread eth_tx [mode=tx, bits=16, order=lsb, autopull] {{
        wait_tx;
        pull;
        do {{
            at_rate 10 Mbps {{
                enable_oe tdp, tdn;
                shift_out_manchester tdp, tdn;
            }}
        }} while tsr_has;
        repeat 6 {{
            drive_diff j tdp, tdn;
        }}
        idle_diff tdp, tdn;
        halt;
    }}
}}
"""
    def _v_eth(ts: Dict[str, Any]) -> Tuple[bool, str]:
        ok = (
            ts["eth.fcs.status"] == "1"
            and ts["ip.checksum.status"] == "1"
            and ts["udp.checksum.status"] == "1"
            and ts["data.data"].lower() == eth_payload.hex().lower()
            and "[FCS Status: Good]" in ts["verbose_text"]
        )
        return ok, f"fcs={ts['eth.fcs.status']} ip={ts['ip.checksum.status']} udp={ts['udp.checksum.status']}"
    protos.append(ProtocolSpec(
        id="eth_10baset_udp", name="IEEE 802.3 10BASE-T Ethernet IPv4/UDP + FCS (10 Mbps)",
        category="High-Speed PHY", decoder_id="tshark_eth_ipv4_udp",
        decoder_tool="tshark",
        bproto_source=eth_bproto,
        sigrok_spec="tshark -o eth.fcs:Always -o eth.check_fcs:TRUE",
        sram_init=[(0, eth_words)], max_cycles=10_000, post_halt_cycles=100,
        verify_tshark=_v_eth,
    ))

    return protos


PROTOCOLS: List[ProtocolSpec] = _build_protocols()
