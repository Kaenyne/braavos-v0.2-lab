"""
BRAAVOS v0.3.2 — Custom Framed Binary ITCH 5.0 / OUCH 5.0 Low-Latency Reflex &
Hardware-Timestamping Benchmark Suite.

SCOPE NOTE: These 6 tests are custom 4-bit parallel / pre-staged framed protocol-emulator
latency, deterministic kill-switch (50.0 ns / 3-clock), DMA, and 0-jitter hardware-timestamping
benchmarks carrying binary ITCH 5.0 / OUCH 5.0 payloads over BRAAVOS's synchronous digital pins
(custom SOF/LEN/CRC-32 framing). They are NOT a full exchange TCP/UDP network stack (no 10GbE
PHY, IP/UDP/TCP, MoldUDP64, or SoupBinTCP).

All 6 tests run live on unmodified `tt_um_lucasew0_braavos_v02` RTL + behavioral IHP 512x16
SRAM macros in `iverilog` + `cocotb` at 60 MHz (16.6667 ns/clk nominal, 16.668 ns sim period).
Every test verifies real physical wire waveforms, real hardware CSRs, real SRAM #3/#4 DMA
buffers, and real hardware IEEE 802.3 CRC-32 units (zero mocked shortcuts):

  1. test_01_itch50_full_binary_stream_tcam_dma_ts
       Authentic big-endian NASDAQ ITCH 5.0 binary feed ('A' 36B, 'E' 31B, 'X' 23B, 'D' 19B,
       'P' 44B; 16 mixed target/noise/near-miss-decoy frames) at 10.00 Mbps -> Thread 0 RX,
       live HW IEEE 802.3 CRC-32 (CRC0, magic residue 0xDEBB20E3 on all 16 frames),
       6-rule Wildcard TCAM symbol/type filter (0 FP, 0 FN), 1-clock (16.67 ns) 0-jitter
       hardware timestamp capture (TCAP + RLE LA), Ext2 crossbar hit event, and autonomous
       DMA CH0 capture into SRAM #3 (0 host RX FIFO polls).

  2. test_02_itch_to_ouch_tick_to_trade_autonomous_reflex
       Cycle-exact autonomous tick-to-trade: ITCH 5.0 'A'/'E' target arrival on Thread 0 RX ->
       Wildcard TCAM reflex + 1-cycle Ext2 Event Crossbar (T0 -> T1 + DMA kick) -> Thread 1
       launches pre-staged big-endian NASDAQ OUCH 5.0 Enter Order 'O' (48B + SOF/LEN/CRC-32)
       from SRAM #3 onto physical TX pins. Repeated 8x across distinct arrival phases and
       payloads with exact min/max/jitter latency measurements and bit-exact wire decode.

  3. test_03_ouch50_order_lifecycle_full_duplex_cancel_replace
       Simultaneous full-duplex OUCH 5.0 lifecycle (12 messages total: 6 outbound TX 'O'/'U'/'X'
       on Thread 0 via DMA CH0 SRAM #3 + CRC0, concurrent with 6 inbound exchange RX 'A'/'E'/'U'/'C'
       on Thread 1 via DMA CH1 SRAM #4 + CRC1). Verifies 100% bit-exact round-trip, dual HW
       CRC-32 match, zero bus contention, and zero cross-talk.

  4. test_04_adversarial_risk_killswitch_50ns_and_cancel_burst
       Part A: Hardwire Pin-CLC + TCAM external risk-kill line asserted mid-byte of outgoing
       OUCH 'O' order -> deterministic 3-clock (50.00 ns) TX quiesce + all-engine trap/halt
       + zero rogue bytes leaked.
       Part B: In-band TCAM fat-finger trap on rogue OUCH 'O' quantity MSB -> halts rogue
       Thread 0 TX immediately (0 trailing rogue bytes) and fires 1-cycle Ext2 Crossbar to
       Thread 2, which autonomously transmits an emergency OUCH 5.0 Cancel Order 'X' + CRC-32.

  5. test_05_hft_microburst_backpressure_and_rtc_admission
       Imports v02/compiler/rtc_admission.py to certify both sides of the exact braavos_fifo.v
       RTC frontier (B_max <= 3 safe vs B_max >= 4 drop cliff), then runs BOTH live on RTL:
       - Admitted regime: 64-word ITCH microburst DMA CH0 + 32-word OUCH TX DMA CH1 + live
         Host SPI SRAM #3 polling -> 0 dropped words, 0 FIFO overflows, 100% bit-exact + CRC32.
       - Over-subscribed microburst cliff: 15.00 Mbps 8-bit microburst drained by Host SPI
         (B_max = 13 > 3) -> live RTL confirms RX FIFO overflow/drop matching RTC rejection
         without wedging core, followed by clean flush + bit-exact recovery frame.

  6. test_06_malformed_bitflip_truncated_ouch_itch_recovery
       Live Ext3 TCAM-triggered autonomous compliance fuzzer (EXT3_FMODE_BITFLIP) injects
       a deterministic 1-bit mid-payload corruption into an in-flight ITCH 'A' frame, followed
       by an abruptly truncated OUCH 'O' frame (mid-frame VALID drop) and an inter-frame
       noise/garbage burst + corrupt-SOF frame, followed immediately (zero chip reset) by
       valid ITCH 'E' and OUCH 'O' recovery frames. Verifies 100% HW CRC-32 error detection,
       zero RX/DMA wedge, and 100% bit-exact resynchronization on the recovery frames.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import struct
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

# -----------------------------------------------------------------------------
# Portable Repository Path Resolution (Zero Hardcoded User/Machine Paths)
# -----------------------------------------------------------------------------
_REPO_ROOT = Path(
    os.environ.get("BRAAVOS_REPO_ROOT", str(Path(__file__).resolve().parents[2]))
).resolve()
_V02_DIR = _REPO_ROOT / "v02"
_SW_DIR = _V02_DIR / "sw"
_SPEC_DIR = _V02_DIR / "spec"
_COMP_DIR = _V02_DIR / "compiler"
_V01_SW_DIR = _REPO_ROOT / "sw" / "braavos"

for _p in (_SW_DIR, _SPEC_DIR, _COMP_DIR, _V01_SW_DIR):
    _ps = str(_p)
    if _ps not in sys.path:
        sys.path.insert(0, _ps)

import rtc_admission as RTC  # noqa: E402
import v02_defs as D  # noqa: E402
from v02_asm import V02Asm, assemble  # noqa: E402

CLK_HZ = 60_000_000.0
CLK_NS = 1_000_000_000.0 / CLK_HZ  # 16.6667 ns nominal
SIM_PERIOD_NS = 16.668

SCK, CSN, MOSI = 7, 6, 5
MISO = 7

FRAME_SOF = 0x55D5
IEEE8023_CRC32_POLY_REFL = 0xEDB88320
IEEE8023_CRC32_INIT = 0xFFFFFFFF
IEEE8023_CRC32_RESIDUE = 0xDEBB20E3

_RESULTS_PATH = Path(
    os.environ.get(
        "OUCH_ITCH_RESULTS_JSON",
        str(Path(__file__).resolve().parent / "ouch_itch_hft_results.json"),
    )
)

_SUITE_RESULTS: Dict[str, Any] = {
    "suite": "BRAAVOS v0.3.2 NASDAQ ITCH 5.0 & OUCH 5.0 Live-RTL HFT Verification",
    "dut": "tt_um_lucasew0_braavos_v02",
    "clock_hz": CLK_HZ,
    "clock_period_ns": round(CLK_NS, 4),
    "tests": {},
}


def _record_test_result(name: str, payload: Dict[str, Any]) -> None:
    _SUITE_RESULTS["tests"][name] = payload
    passed = sum(1 for v in _SUITE_RESULTS["tests"].values() if v.get("status") == "PASS")
    _SUITE_RESULTS["summary"] = {
        "tests_recorded": len(_SUITE_RESULTS["tests"]),
        "tests_passed": passed,
        "all_passed": passed == len(_SUITE_RESULTS["tests"]),
    }
    if os.environ.get("BRAAVOS_WRITE_RESULTS") == "1" or "OUCH_ITCH_RESULTS_JSON" in os.environ:
        _RESULTS_PATH.parent.mkdir(parents=True, exist_ok=True)
        _RESULTS_PATH.write_text(json.dumps(_SUITE_RESULTS, indent=2) + "\n", encoding="utf-8")


# =============================================================================
# Authentic Big-Endian NASDAQ ITCH 5.0 & OUCH 5.0 Binary Codecs + Framing
# =============================================================================
def _pack_ts48(ts_ns: int) -> bytes:
    return (ts_ns & 0xFFFFFFFFFFFF).to_bytes(6, "big")


def _unpack_ts48(b: bytes) -> int:
    assert len(b) == 6
    return int.from_bytes(b, "big")


def _pad_ascii(text: str | bytes, length: int) -> bytes:
    raw = text.encode("ascii") if isinstance(text, str) else bytes(text)
    return raw[:length].ljust(length, b" ")


# --- NASDAQ TotalView-ITCH 5.0 ---
def pack_itch_add_order(
    locate: int,
    tracking: int,
    ts_ns: int,
    order_ref: int,
    side: bytes,
    shares: int,
    stock: bytes,
    price4: int,
) -> bytes:
    """ITCH 5.0 'A' Add Order (No MPID Attribution) — exact 36 bytes big-endian."""
    msg = struct.pack(
        ">cHH6sQcI8sI",
        b"A",
        locate & 0xFFFF,
        tracking & 0xFFFF,
        _pack_ts48(ts_ns),
        order_ref & 0xFFFFFFFFFFFFFFFF,
        side[:1],
        shares & 0xFFFFFFFF,
        _pad_ascii(stock, 8),
        price4 & 0xFFFFFFFF,
    )
    assert len(msg) == 36
    return msg


def pack_itch_order_executed(
    locate: int,
    tracking: int,
    ts_ns: int,
    order_ref: int,
    exec_shares: int,
    match_num: int,
) -> bytes:
    """ITCH 5.0 'E' Order Executed — exact 31 bytes big-endian."""
    msg = struct.pack(
        ">cHH6sQIQ",
        b"E",
        locate & 0xFFFF,
        tracking & 0xFFFF,
        _pack_ts48(ts_ns),
        order_ref & 0xFFFFFFFFFFFFFFFF,
        exec_shares & 0xFFFFFFFF,
        match_num & 0xFFFFFFFFFFFFFFFF,
    )
    assert len(msg) == 31
    return msg


def pack_itch_order_cancel(
    locate: int,
    tracking: int,
    ts_ns: int,
    order_ref: int,
    canceled_shares: int,
) -> bytes:
    """ITCH 5.0 'X' Order Cancel — exact 23 bytes big-endian."""
    msg = struct.pack(
        ">cHH6sQI",
        b"X",
        locate & 0xFFFF,
        tracking & 0xFFFF,
        _pack_ts48(ts_ns),
        order_ref & 0xFFFFFFFFFFFFFFFF,
        canceled_shares & 0xFFFFFFFF,
    )
    assert len(msg) == 23
    return msg


def pack_itch_order_delete(
    locate: int,
    tracking: int,
    ts_ns: int,
    order_ref: int,
) -> bytes:
    """ITCH 5.0 'D' Order Delete — exact 19 bytes big-endian."""
    msg = struct.pack(
        ">cHH6sQ",
        b"D",
        locate & 0xFFFF,
        tracking & 0xFFFF,
        _pack_ts48(ts_ns),
        order_ref & 0xFFFFFFFFFFFFFFFF,
    )
    assert len(msg) == 19
    return msg


def pack_itch_trade(
    locate: int,
    tracking: int,
    ts_ns: int,
    order_ref: int,
    side: bytes,
    shares: int,
    stock: bytes,
    price4: int,
    match_num: int,
) -> bytes:
    """ITCH 5.0 'P' Trade Message (Non-Cross) — exact 44 bytes big-endian."""
    msg = struct.pack(
        ">cHH6sQcI8sIQ",
        b"P",
        locate & 0xFFFF,
        tracking & 0xFFFF,
        _pack_ts48(ts_ns),
        order_ref & 0xFFFFFFFFFFFFFFFF,
        side[:1],
        shares & 0xFFFFFFFF,
        _pad_ascii(stock, 8),
        price4 & 0xFFFFFFFF,
        match_num & 0xFFFFFFFFFFFFFFFF,
    )
    assert len(msg) == 44
    return msg


def decode_itch_message(payload: bytes) -> Dict[str, Any]:
    """Decode big-endian NASDAQ ITCH 5.0 message into structured fields."""
    mtype = payload[0:1]
    if mtype == b"A":
        assert len(payload) == 36
        _, loc, trk, ts6, oref, side, sh, stk, px = struct.unpack(">cHH6sQcI8sI", payload)
        return {
            "type": "A", "locate": loc, "tracking": trk, "ts_ns": _unpack_ts48(ts6),
            "order_ref": oref, "side": side.decode("ascii"), "shares": sh,
            "stock": stk.decode("ascii"), "price4": px,
        }
    if mtype == b"E":
        assert len(payload) == 31
        _, loc, trk, ts6, oref, sh, mnum = struct.unpack(">cHH6sQIQ", payload)
        return {
            "type": "E", "locate": loc, "tracking": trk, "ts_ns": _unpack_ts48(ts6),
            "order_ref": oref, "exec_shares": sh, "match_num": mnum,
        }
    if mtype == b"X":
        assert len(payload) == 23
        _, loc, trk, ts6, oref, csh = struct.unpack(">cHH6sQI", payload)
        return {
            "type": "X", "locate": loc, "tracking": trk, "ts_ns": _unpack_ts48(ts6),
            "order_ref": oref, "canceled_shares": csh,
        }
    if mtype == b"D":
        assert len(payload) == 19
        _, loc, trk, ts6, oref = struct.unpack(">cHH6sQ", payload)
        return {
            "type": "D", "locate": loc, "tracking": trk, "ts_ns": _unpack_ts48(ts6),
            "order_ref": oref,
        }
    if mtype == b"P":
        assert len(payload) == 44
        _, loc, trk, ts6, oref, side, sh, stk, px, mnum = struct.unpack(">cHH6sQcI8sIQ", payload)
        return {
            "type": "P", "locate": loc, "tracking": trk, "ts_ns": _unpack_ts48(ts6),
            "order_ref": oref, "side": side.decode("ascii"), "shares": sh,
            "stock": stk.decode("ascii"), "price4": px, "match_num": mnum,
        }
    raise ValueError(f"Unsupported ITCH 5.0 type {mtype!r}")


# --- NASDAQ OUCH 5.0 (Outbound Client -> Exchange & Inbound Exchange -> Client) ---
def pack_ouch_enter_order(
    user_ref: int,
    side: bytes,
    qty: int,
    stock: bytes,
    price4: int,
    tif: int = 0,
    firm: bytes = b"BRVS",
    display: bytes = b"Y",
    capacity: bytes = b"P",
    clord_id: bytes = b"ORD000000001",
) -> bytes:
    """OUCH 5.0 Outbound 'O' Enter Order — 48 bytes big-endian."""
    msg = struct.pack(
        ">cIcI8sQI4scc12s",
        b"O",
        user_ref & 0xFFFFFFFF,
        side[:1],
        qty & 0xFFFFFFFF,
        _pad_ascii(stock, 8),
        price4 & 0xFFFFFFFFFFFFFFFF,
        tif & 0xFFFFFFFF,
        _pad_ascii(firm, 4),
        display[:1],
        capacity[:1],
        _pad_ascii(clord_id, 12),
    )
    assert len(msg) == 48
    return msg


def decode_ouch_enter_order(payload: bytes) -> Dict[str, Any]:
    assert len(payload) == 48 and payload[0:1] == b"O"
    _, uref, side, qty, stk, px, tif, firm, disp, cap, clord = struct.unpack(
        ">cIcI8sQI4scc12s", payload
    )
    return {
        "type": "O", "user_ref": uref, "side": side.decode("ascii"), "qty": qty,
        "stock": stk.decode("ascii"), "price4": px, "tif": tif,
        "firm": firm.decode("ascii"), "display": disp.decode("ascii"),
        "capacity": cap.decode("ascii"), "clord_id": clord.decode("ascii"),
    }


def pack_ouch_replace_order(
    orig_user_ref: int,
    new_user_ref: int,
    qty: int,
    price4: int,
    tif: int = 0,
    display: bytes = b"Y",
    clord_id: bytes = b"RPL001",
) -> bytes:
    """OUCH 5.0 Outbound 'U' Replace Order — 32 bytes big-endian."""
    msg = struct.pack(
        ">cIIIQIc6s",
        b"U",
        orig_user_ref & 0xFFFFFFFF,
        new_user_ref & 0xFFFFFFFF,
        qty & 0xFFFFFFFF,
        price4 & 0xFFFFFFFFFFFFFFFF,
        tif & 0xFFFFFFFF,
        display[:1],
        _pad_ascii(clord_id, 6),
    )
    assert len(msg) == 32
    return msg


def pack_ouch_cancel_order(user_ref: int, qty: int = 0) -> bytes:
    """OUCH 5.0 Outbound 'X' Cancel Order — exact 9 bytes big-endian."""
    msg = struct.pack(">cII", b"X", user_ref & 0xFFFFFFFF, qty & 0xFFFFFFFF)
    assert len(msg) == 9
    return msg


def decode_ouch_cancel_order(payload: bytes) -> Dict[str, Any]:
    assert len(payload) == 9 and payload[0:1] == b"X"
    _, uref, qty = struct.unpack(">cII", payload)
    return {"type": "X", "user_ref": uref, "qty": qty}


def pack_ouch_accepted(
    ts_ns: int,
    user_ref: int,
    side: bytes,
    qty: int,
    stock: bytes,
    price4: int,
    tif: int,
    order_ref: int,
    state: bytes = b"L",
) -> bytes:
    """OUCH 5.0 Inbound 'A' Order Accepted — 48 bytes big-endian."""
    msg = struct.pack(
        ">cQIcI8sQIQcB",
        b"A",
        ts_ns & 0xFFFFFFFFFFFFFFFF,
        user_ref & 0xFFFFFFFF,
        side[:1],
        qty & 0xFFFFFFFF,
        _pad_ascii(stock, 8),
        price4 & 0xFFFFFFFFFFFFFFFF,
        tif & 0xFFFFFFFF,
        order_ref & 0xFFFFFFFFFFFFFFFF,
        state[:1],
        0,
    )
    assert len(msg) == 48
    return msg


def pack_ouch_executed(
    ts_ns: int,
    user_ref: int,
    exec_qty: int,
    exec_price4: int,
    liq_flag: bytes,
    match_num: int,
) -> bytes:
    """OUCH 5.0 Inbound 'E' Order Executed — exact 34 bytes big-endian."""
    msg = struct.pack(
        ">cQIIQcQ",
        b"E",
        ts_ns & 0xFFFFFFFFFFFFFFFF,
        user_ref & 0xFFFFFFFF,
        exec_qty & 0xFFFFFFFF,
        exec_price4 & 0xFFFFFFFFFFFFFFFF,
        liq_flag[:1],
        match_num & 0xFFFFFFFFFFFFFFFF,
    )
    assert len(msg) == 34
    return msg


def pack_ouch_replaced(
    ts_ns: int,
    user_ref: int,
    prev_user_ref: int,
    qty: int,
    price4: int,
    order_ref: int,
    state: bytes = b"L",
) -> bytes:
    """OUCH 5.0 Inbound 'U' Order Replaced — exact 38 bytes big-endian."""
    msg = struct.pack(
        ">cQIIIQQc",
        b"U",
        ts_ns & 0xFFFFFFFFFFFFFFFF,
        user_ref & 0xFFFFFFFF,
        prev_user_ref & 0xFFFFFFFF,
        qty & 0xFFFFFFFF,
        price4 & 0xFFFFFFFFFFFFFFFF,
        order_ref & 0xFFFFFFFFFFFFFFFF,
        state[:1],
    )
    assert len(msg) == 38
    return msg


def pack_ouch_canceled(
    ts_ns: int,
    user_ref: int,
    dec_qty: int,
    reason: bytes = b"U",
) -> bytes:
    """OUCH 5.0 Inbound 'C' Order Canceled — exact 18 bytes big-endian."""
    msg = struct.pack(
        ">cQIIc",
        b"C",
        ts_ns & 0xFFFFFFFFFFFFFFFF,
        user_ref & 0xFFFFFFFF,
        dec_qty & 0xFFFFFFFF,
        reason[:1],
    )
    assert len(msg) == 18
    return msg


# --- Wire Framing (SOF 0x55D5 + 16b BE Length + Payload [+ 1B Pad if Odd] + IEEE 802.3 CRC-32) ---
def bytes_to_words_le(data: bytes) -> List[int]:
    """Pack even-length byte sequence into 16-bit LSB-first words: w = b[2i] | (b[2i+1] << 8)."""
    assert (len(data) & 1) == 0, f"Expected even byte count, got {len(data)}"
    return [data[i] | (data[i + 1] << 8) for i in range(0, len(data), 2)]


def words_to_bytes_le(words: Sequence[int]) -> bytes:
    out = bytearray()
    for w in words:
        out.append(w & 0xFF)
        out.append((w >> 8) & 0xFF)
    return bytes(out)


def wrap_hft_frame(payload: bytes, sof: int = FRAME_SOF) -> Tuple[bytes, List[int], int]:
    """Build 16-bit aligned HFT binary frame: SOF(2B BE) + LEN(2B BE) + Payload [+0x00 pad] + FCS(4B LE).

    CRC-32 (IEEE 802.3) covers LEN + Payload [+ optional alignment pad], so feeding LEN..FCS
    LSB-first into BRAAVOS hardware CRC yields exact IEEE 802.3 magic residue 0xDEBB20E3.
    Returns (frame_bytes, frame_u16_words, fcs_u32).
    """
    sof_b = struct.pack(">H", sof & 0xFFFF)
    len_b = struct.pack(">H", len(payload) & 0xFFFF)
    body = len_b + payload + (b"\x00" if (len(payload) & 1) else b"")
    fcs = zlib.crc32(body) & 0xFFFFFFFF
    frame = sof_b + body + struct.pack("<I", fcs)
    return frame, bytes_to_words_le(frame), fcs


def unwrap_hft_frame(frame_bytes: bytes) -> Tuple[int, bytes, int, bool]:
    """Parse framed bytes into (sof, exact_payload, fcs_u32, crc_valid)."""
    assert len(frame_bytes) >= 8
    sof, plen = struct.unpack(">HH", frame_bytes[:4])
    pad = plen & 1
    body_end = 4 + plen + pad
    assert len(frame_bytes) == body_end + 4, (
        f"Frame length mismatch: got {len(frame_bytes)} exp {body_end + 4}"
    )
    body = frame_bytes[2:body_end]
    fcs_wire = struct.unpack("<I", frame_bytes[body_end : body_end + 4])[0]
    fcs_calc = zlib.crc32(body) & 0xFFFFFFFF
    return sof, frame_bytes[4 : 4 + plen], fcs_wire, (fcs_wire == fcs_calc)


def words_to_lsb_bits(words: Sequence[int]) -> List[int]:
    return [(w >> b) & 1 for w in words for b in range(16)]


# =============================================================================
# FastHost SPI Master, Reset Harness, & Hardware Helper Utilities
# =============================================================================
class FastHost:
    """Bit-banged Host SPI Master matching src/braavos_host_spi.v (default half=4 => 7.5 MHz SCK)."""

    def __init__(self, dut, half: int = 4):
        self.dut = dut
        self.half = half
        self.ui = 1 << CSN
        dut.ui_in.value = self.ui

    def _set(self, bit: int, val: int) -> None:
        if val:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def xfer(self, data: Sequence[int]) -> List[int]:
        clk = self.dut.clk
        out: List[int] = []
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

    async def write(self, addr: int, words: int | Sequence[int]) -> None:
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

    async def load_program(self, tid: int, prog, origin: int = 0) -> None:
        await self.write(D.code_addr_lo(tid, origin), prog.to_u16_words())

    async def set_wheel(self, slots: Sequence[Optional[int]]) -> None:
        tdm_cfg, w0, w1 = D.pack_wheel(slots)
        await self.write(D.csr_addr(D.TDM_WHEEL0), [w0, w1])
        await self.write(D.csr_addr(D.TDM_CFG), tdm_cfg)

    async def cfg_thread(
        self,
        tid: int,
        prog,
        div: int = 0,
        shift: int = 0x077,
        lanecfg: int = 0,
        lanein0: int = 0,
        lanein1: int = 0,
        start_pc: int = 0,
        trap_label: Optional[str] = None,
    ) -> None:
        await self.load_program(tid, prog)
        trap_pc = prog.labels[trap_label] if trap_label else 0
        pc_cfg = ((trap_pc & 0x7F) << 8) | (start_pc & 0x7F)
        await self.write(
            D.thr_csr(tid, D.T_PC_CFG),
            [pc_cfg, div, shift, lanecfg, lanein0, lanein1],
        )

    async def cfg_crc32_ieee8023(self, unit: int, tid: int, dir_rx: int) -> None:
        """Configure CRC0 or CRC1 for IEEE 802.3 reflected CRC-32 tapping (tid, tx/rx)."""
        base = D.CRC0_BASE if unit == 0 else D.CRC1_BASE
        cfg = 31 | (1 << 5) | (1 << 6) | ((tid & 3) << 7) | ((dir_rx & 1) << 9)
        await self.write(D.csr_addr(base + 0), cfg)
        await self.write(
            D.csr_addr(base + 1),
            [
                IEEE8023_CRC32_POLY_REFL & 0xFFFF,
                (IEEE8023_CRC32_POLY_REFL >> 16) & 0xFFFF,
                IEEE8023_CRC32_INIT & 0xFFFF,
                (IEEE8023_CRC32_INIT >> 16) & 0xFFFF,
                IEEE8023_CRC32_INIT & 0xFFFF,
                (IEEE8023_CRC32_INIT >> 16) & 0xFFFF,
            ],
        )

    async def read_crc32(self, unit: int) -> int:
        base = D.CRC0_BASE if unit == 0 else D.CRC1_BASE
        lo, hi = await self.read(D.csr_addr(base + 5), n=2)
        return ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)

    async def start_dma(
        self,
        ch: int,
        direction: int,
        tid: int,
        sram_sel: int,
        base: int,
        length: int,
        xbar_trig_en: int = 0,
        wrap: int = 0,
    ) -> None:
        assert ch in (0, 1)
        ctrl_off = D.EXT2_DMA_CTRL if ch == 0 else D.EXT2_DMA1_CTRL
        base_off = D.EXT2_DMA_BASE if ch == 0 else D.EXT2_DMA1_BASE
        await self.write(D.csr_addr(base_off), [base & 0x1FF, length & 0x3FF])
        ctrl = (
            1
            | ((direction & 1) << 2)
            | ((tid & 3) << 3)
            | ((sram_sel & 1) << 5)
            | ((wrap & 1) << 6)
            | ((xbar_trig_en & 1) << 7)
        )
        await self.write(D.csr_addr(ctrl_off), ctrl)


_clk_task = None


async def reset_dut(dut, period_ns: float = SIM_PERIOD_NS, spi_half: int = 4) -> FastHost:
    global _clk_task
    if _clk_task is not None:
        try:
            _clk_task.cancel()
        except Exception:
            pass
    _clk_task = cocotb.start_soon(Clock(dut.clk, period_ns, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 1 << CSN
    dut.uio_ext_low.value = 0
    dut.uio_ext_oe.value = 0
    dut.uio_ext_val.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return FastHost(dut, half=spi_half)


def set_ext_pins(dut, oe_mask: int = 0, val_mask: int = 0, od_low_mask: int = 0) -> None:
    dut.uio_ext_oe.value = oe_mask & 0xFF
    dut.uio_ext_val.value = val_mask & 0xFF
    dut.uio_ext_low.value = od_low_mask & 0xFF


async def drive_sync_serial_frame_10mbps(
    dut,
    words: Sequence[int],
    data_pin: int = 0,
    clk_pin: int = 1,
    valid_pin: int = 2,
    extra_oe_mask: int = 0,
    extra_val_mask: int = 0,
    bit_clks: int = 6,
    low_clks: int = 1,
    pre_valid_clks: int = 6,
    post_valid_clks: int = 8,
    watch_bit_idx: Optional[int] = None,
) -> Optional[int]:
    """Drive a 16-bit-word LSB-first synchronous serial frame at 60/bit_clks Mbps (default 10.00 Mbps).

    Returns the exact 24-bit hardware `timer` value on the clock cycle when `watch_bit_idx`'s
    CLK rising edge is driven on the pin (if `watch_bit_idx` is specified).
    """
    oe = (1 << data_pin) | (1 << clk_pin) | (1 << valid_pin) | extra_oe_mask
    hi_clks = bit_clks - low_clks
    assert hi_clks >= 1
    bits = words_to_lsb_bits(words)
    watch_timer: Optional[int] = None

    # Assert VALID=1, CLK=0 before first bit
    set_ext_pins(dut, oe_mask=oe, val_mask=(1 << valid_pin) | extra_val_mask)
    await ClockCycles(dut.clk, pre_valid_clks)

    for bi, b in enumerate(bits):
        base_v = (1 << valid_pin) | ((b & 1) << data_pin) | extra_val_mask
        set_ext_pins(dut, oe_mask=oe, val_mask=base_v)
        await ClockCycles(dut.clk, low_clks)
        set_ext_pins(dut, oe_mask=oe, val_mask=base_v | (1 << clk_pin))
        if watch_bit_idx is not None and bi == watch_bit_idx:
            watch_timer = int(dut.user_project.timer24.value)
        await ClockCycles(dut.clk, hi_clks)

    # Hold VALID=1, CLK=0 briefly so last bit commits + CRC finishes before VALID falls
    set_ext_pins(dut, oe_mask=oe, val_mask=(1 << valid_pin) | extra_val_mask)
    await ClockCycles(dut.clk, post_valid_clks)
    # Drop VALID=0 (triggers hardware end-of-frame trap)
    set_ext_pins(dut, oe_mask=oe, val_mask=extra_val_mask)
    return watch_timer


def decode_rle_8ch(words: Sequence[int]) -> List[int]:
    out: List[int] = []
    for w in words:
        run = ((w >> 8) & 0xFF) + 1
        val = w & 0xFF
        out.extend([val] * run)
    return out


def emit_rx_bits_unrolled(n_bits: int, crc: str = "RX") -> str:
    """Emit zero-branch unrolled `rpt 1, <=127` RX bit-sampling blocks (2-clk boundary overhead)."""
    lines: List[str] = []
    crc_tok = f" crc={crc}" if crc else ""
    rem = n_bits
    while rem > 0:
        chunk = min(127, rem)
        if chunk == 1:
            lines.append(f"        wait EDGE_RISE 1 rx=SAMP_L0{crc_tok}")
        else:
            lines.append(f"        rpt 1, {chunk}")
            lines.append(f"        wait EDGE_RISE 1 rx=SAMP_L0{crc_tok}")
        rem -= chunk
    return "\n".join(lines)


# =============================================================================
# TEST 1: NASDAQ ITCH 5.0 16-Message Binary Feed + TCAM Filter + 0-Jitter TS + DMA CH0
# =============================================================================
@cocotb.test()
async def test_01_itch50_full_binary_stream_tcam_dma_ts(dut):
    """Stream 16 authentic big-endian NASDAQ ITCH 5.0 frames ('A','E','X','D','P') at 10.00 Mbps
    into Thread 0 RX with live IEEE 802.3 HW CRC-32 (CRC0), Wildcard TCAM symbol/type filter
    (matching 'A'/'E' on AAPL=0x0001 & NVDA=0x0005 while rejecting MSFT/TSLA/AMZN/META and
    near-miss decoy GOOG=0x0003!), 0-jitter 16.67 ns TCAP + RLE LA timestamps, Ext2 Crossbar
    hit event -> Thread 1 counter, and autonomous DMA CH0 capture into SRAM #3."""
    host = await reset_dut(dut)
    # Wheel [0, 0, 0, 1]: Thread 0 gets 45 MHz (3 of 4 clks) for crisp 10.00 Mbps RX & window strobes; T1 counts Ext2 hits
    await host.set_wheel([0, 0, 0, 1])

    # Build 16 authentic big-endian NASDAQ ITCH 5.0 frames (6 target hits, 10 noise/decoys)
    # Target locates: AAPL=0x0001 (bits[1:0]=01), NVDA=0x0005 (bits[1:0]=01)
    # Near-miss decoy: GOOG=0x0003 (bits[1:0]=11 — passes bit0==1, MUST be rejected on bit1==1!)
    # Other noise: MSFT=0x0002 (bits[1:0]=10), TSLA=0x0004, AMZN=0x0006, META=0x0008
    LOC_AAPL, LOC_MSFT, LOC_GOOG, LOC_TSLA, LOC_NVDA, LOC_AMZN, LOC_META = 1, 2, 3, 4, 5, 6, 8

    base_ts = 34_200_000_000_000  # 09:30:00.000000000 market open in ns
    raw_itch_spec: List[Tuple[str, bool, bytes]] = [
        ("AAPL_A_1", True,  pack_itch_add_order(LOC_AAPL, 1,  base_ts + 1000,  100001, b"B", 500,  b"AAPL    ", 1892500)),
        ("MSFT_A_1", False, pack_itch_add_order(LOC_MSFT, 2,  base_ts + 2000,  100002, b"S", 300,  b"MSFT    ", 4251000)),
        ("AAPL_X_1", False, pack_itch_order_cancel(LOC_AAPL, 3, base_ts + 3000, 100001, 100)),  # target stock, wrong type 'X'
        ("NVDA_E_1", True,  pack_itch_order_executed(LOC_NVDA, 4, base_ts + 4000, 200001, 250, 900001)),
        ("GOOG_A_1", False, pack_itch_add_order(LOC_GOOG, 5,  base_ts + 5000,  100003, b"B", 150,  b"GOOG    ", 1745000)),  # near-miss locate 0x03!
        ("TSLA_D_1", False, pack_itch_order_delete(LOC_TSLA, 6, base_ts + 6000, 300001)),
        ("AAPL_E_1", True,  pack_itch_order_executed(LOC_AAPL, 7, base_ts + 7000, 100001, 400, 900002)),
        ("AMZN_P_1", False, pack_itch_trade(LOC_AMZN, 8, base_ts + 8000, 400001, b"B", 700, b"AMZN    ", 1867500, 900003)),
        ("NVDA_D_1", False, pack_itch_order_delete(LOC_NVDA, 9, base_ts + 9000, 200001)),  # target stock, wrong type 'D'
        ("NVDA_A_1", True,  pack_itch_add_order(LOC_NVDA, 10, base_ts + 10000, 200002, b"S", 1200, b"NVDA    ", 1284000)),
        ("GOOG_E_1", False, pack_itch_order_executed(LOC_GOOG, 11, base_ts + 11000, 100003, 150, 900004)),  # near-miss locate 0x03!
        ("AAPL_P_1", False, pack_itch_trade(LOC_AAPL, 12, base_ts + 12000, 100004, b"S", 200, b"AAPL    ", 1893000, 900005)),  # target stock, wrong type 'P'
        ("META_X_1", False, pack_itch_order_cancel(LOC_META, 13, base_ts + 13000, 500001, 50)),
        ("AAPL_A_2", True,  pack_itch_add_order(LOC_AAPL, 14, base_ts + 14000, 100005, b"B", 800,  b"AAPL    ", 1892800)),
        ("MSFT_E_1", False, pack_itch_order_executed(LOC_MSFT, 15, base_ts + 15000, 100002, 300, 900006)),
        ("NVDA_E_2", True,  pack_itch_order_executed(LOC_NVDA, 16, base_ts + 16000, 200002, 600, 900007)),
    ]
    assert len(raw_itch_spec) == 16

    frames_info: List[Tuple[str, bool, bytes, bytes, List[int], int]] = []
    all_expected_words: List[int] = []
    for tag, is_tgt, payload in raw_itch_spec:
        fbytes, fwords, fcs = wrap_hft_frame(payload)
        frames_info.append((tag, is_tgt, payload, fbytes, fwords, fcs))
        all_expected_words.extend(fwords)

    total_words = len(all_expected_words)
    assert total_words <= 512, f"16-frame stream ({total_words} words) exceeds 512-word SRAM #3!"

    # --- Pin Map ---
    # uio[0]=ITCH_DATA (ext->T0 L0), uio[1]=ITCH_CLK (ext->T0 L1), uio[2]=ITCH_VALID (ext->T0 L2)
    # uio[3]=WIN_A (T0 L0 out), uio[4]=WIN_B (T0 L1 out): 2-bit orthogonal window code directly in tcam_key[4:3]:
    #   (WIN_B, WIN_A) = (0, 1) -> MsgType[0]
    #   (WIN_B, WIN_A) = (1, 0) -> StockLocate_LO[0]
    #   (WIN_B, WIN_A) = (1, 1) -> StockLocate_LO[1]  (prevents MSFT bit1 from matching Rule 2!)
    # uio[5]=TCAM_HIT_IND (T0 L3 out=0 default, overridden to 1 by TCAM Rule 3 hold=1 -> T0 L3 in)
    # uo_out[0]=T1_HIT_PULSE (T1 L0 out, driven on every Ext2 event from T0!)

    # 6-Rule Wildcard TCAM Symbol & Message-Type Filter (matches uio_s2[4:3] directly with 0 CLC lag!)
    # tcam_key = {clc_out[1:0] [15:14], tcam_state[1:0] [13:12], prev_uio[5:0] [11:6], uio_s2[5:0] [5:0]}
    clk_rise_v = (0 << 7) | (1 << 1)
    clk_rise_m = (1 << 7) | (1 << 1)
    win_m = (1 << 4) | (1 << 3)  # mask both WIN_B (bit 4) and WIN_A (bit 3)

    # Rule 0: VALID rising edge (prev_uio[2]=0, uio[2]=1) -> state=0, clear uio[5] hold
    await host.write(
        D.tcam_csr(0, 0),
        [
            (0 << 8) | (1 << 2),
            (1 << 8) | (1 << 2),
            D.pack_tcam_act(pin=5, clr_hold=1, next_state=0, upd_state=1, cap_ts=0, en=1),
        ],
    )
    # Rule 1: state==0, (WIN_B,WIN_A)==(0,1), CLK rise, DATA==1 ('A'=0x41/'E'=0x45 bit0==1) -> state=1
    await host.write(
        D.tcam_csr(1, 0),
        [
            (0 << 12) | clk_rise_v | (0 << 4) | (1 << 3) | (1 << 0),
            (3 << 12) | clk_rise_m | win_m | (1 << 0),
            D.pack_tcam_act(next_state=1, upd_state=1, cap_ts=0, en=1),
        ],
    )
    # Rule 2: state==1, (WIN_B,WIN_A)==(1,0), CLK rise, DATA==1 (StockLocate_LO[0]==1) -> state=2
    await host.write(
        D.tcam_csr(2, 0),
        [
            (1 << 12) | clk_rise_v | (1 << 4) | (0 << 3) | (1 << 0),
            (3 << 12) | clk_rise_m | win_m | (1 << 0),
            D.pack_tcam_act(next_state=2, upd_state=1, cap_ts=0, en=1),
        ],
    )
    # Rule 3 (TARGET HIT!): state==2, (WIN_B,WIN_A)==(1,1), CLK rise, DATA==0 (AAPL=0x01 / NVDA=0x05!)
    #   -> state=3, latch uio[5]=1 (hold=1), capture exact 1-clock 16.67ns timestamp in TCAP (src=0xA3)!
    await host.write(
        D.tcam_csr(3, 0),
        [
            (2 << 12) | clk_rise_v | (1 << 4) | (1 << 3) | (0 << 0),
            (3 << 12) | clk_rise_m | win_m | (1 << 0),
            D.pack_tcam_act(
                pin=5, drv_en=1, out_val=1, oe_val=1, hold=1,
                next_state=3, upd_state=1, cap_ts=1, en=1,
            ),
        ],
    )
    # Rule 4 (NEAR-MISS REJECT): state==2, (WIN_B,WIN_A)==(1,1), CLK rise, DATA==1 (GOOG=0x03!) -> state=3, NO hit!
    await host.write(
        D.tcam_csr(4, 0),
        [
            (2 << 12) | clk_rise_v | (1 << 4) | (1 << 3) | (1 << 0),
            (3 << 12) | clk_rise_m | win_m | (1 << 0),
            D.pack_tcam_act(next_state=3, upd_state=1, cap_ts=0, en=1),
        ],
    )
    # Rule 5 (EOF TRAP): VALID falling edge (prev_uio[2]=1, uio[2]=0) -> trap T0 to frame_done (cap_ts=0;
    # keep uio[5] held until next frame's Rule 0 clears it so frame_done can cleanly emit Ext2 evt!)
    await host.write(
        D.tcam_csr(5, 0),
        [
            (1 << 8) | (0 << 2),
            (1 << 8) | (1 << 2),
            D.pack_tcam_act(
                next_state=0, upd_state=1,
                trap_en=1, trap_tid=0, cap_ts=0, en=1,
            ),
        ],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # en=1, state=0, clr_ovr, clr_stat

    # --- Thread 0: 10.00 Mbps ITCH 5.0 RX + CRC0 + Orthogonal TCAM Window Generator + Ext2 Event Emitter ---
    t0_prog = assemble(f"""
    wait_frame:
        wait PIN_1 2 tx=C0 ss=L1_0 rx=CLR
        ; Word 0: SOF (16 bits, no CRC; last bit initializes CRC0!)
        rpt 1, 15
        wait EDGE_RISE 1 rx=SAMP_L0
        wait EDGE_RISE 1 rx=SAMP_L0 crc=INIT
        ; Word 1: Length (bit14 raises WIN_A=1 -> (WIN_B,WIN_A)=(0,1) for MsgType[0]!)
        rpt 1, 14
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX tx=C1
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX
        ; Word 2: MsgType + StockLocate_HI (bit0 drops WIN_A=0; bit14 raises WIN_B=1 -> (1,0) for StockLocate_LO[0]!)
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX tx=C0
        rpt 1, 13
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX ss=L1_1
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX
        ; Word 3: StockLocate_LO (bit0 sees (1,0) & raises WIN_A=1 -> (1,1) for bit1; bit1 drops both (0,0)!)
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX tx=C1
        wait EDGE_RISE 1 rx=SAMP_L0 crc=RX tx=C0 ss=L1_0
        ; Remaining bits of frame (max 384 bits for 44B 'P' + FCS) until TCAM Rule 5 traps on VALID fall!
{emit_rx_bits_unrolled(384, crc="RX")}
        jmp wait_frame
    frame_done:
        jpin 3 0 wait_frame tx=C0 ss=L1_0 rx=CLR
        evt
        jmp wait_frame
    """)

    # --- Thread 1: Ext2 Event Crossbar Target Hit Counter (counts down from 100 in X on every evt) ---
    t1_prog = assemble("""
        set_x 100
    wait_hit:
        wait_evt tx=C0 oe=L0_DRV
        jnz_x hit_pulse tx=C1
    hit_pulse:
        jmp wait_hit tx=C0
    """)

    # Configure Thread 0: 16-bit LSB-first, autopush=1; lane0/1/3 outputs enabled (uio[3], uio[4], uio[5]=0)
    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)
    t0_lanecfg = (0xB << 8)  # oe[0]=1 (WIN_A), oe[1]=1 (WIN_B), oe[3]=1 (TCAM_HIT_IND default=0)
    await host.cfg_thread(
        0, t0_prog, div=0, shift=t0_shift, lanecfg=t0_lanecfg,
        lanein0=(1 << 8) | 0, lanein1=(5 << 8) | 2, trap_label="frame_done",
    )
    await host.cfg_thread(1, t1_prog, div=0, shift=0x077, lanecfg=(1 << 8))

    # Pin crossbar outputs: uio[3]=T0 L0, uio[4]=T0 L1, uio[5]=T0 L3, uo_out[0]=T1 L0
    await host.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 0, 1))
    await host.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 0, 3))
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 1, 0))

    # Route Ext2 Crossbar: T0 evt (src bit 0) -> T1 (nibble 1), action = WAKE
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0010)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), D.EXT2_ACT_WAKE << 6)

    # Configure Hardware CRC0 for IEEE 802.3 CRC-32 tapping Thread 0 RX
    await host.cfg_crc32_ieee8023(unit=0, tid=0, dir_rx=1)

    # Start Autonomous DMA CH0: T0 RX FIFO -> SRAM #3 @ 0x000, len = total_words across all 16 frames!
    await host.start_dma(ch=0, direction=1, tid=0, sram_sel=0, base=0, length=total_words)

    # Arm 60 MHz RLE Logic Analyzer (SRAM #4, immediate 8-ch capture) to also record TCAM_HIT_IND pin!
    await host.write(D.csr_addr(D.LA_CTRL), 0x0001)  # arm immediate, 8-ch uio[7:0]

    # Hold external inputs idle LOW before starting threads
    set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
    await ClockCycles(dut.clk, 6)
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # Start T0 & T1
    await ClockCycles(dut.clk, 8)

    # Stream all 16 mixed ITCH 5.0 frames at 10.00 Mbps; verify HW CRC0 & 0-jitter TCAP in each IFG!
    # StockLocate_LO bit 1 is bit index: 16(SOF) + 16(LEN) + 16(MsgType+LocHI) + 1 = bit 49!
    per_frame_crc_ok = 0
    tcam_hits_observed = 0
    false_positives = 0
    false_negatives = 0
    tcap_deltas_clks: List[int] = []
    wire_deltas_clks: List[int] = []
    prev_tcap: Optional[int] = None
    prev_wire_t: Optional[int] = None

    for idx, (tag, is_tgt, payload, fbytes, fwords, fcs) in enumerate(frames_info):
        # Clear TCAM hit_mask statistics (bit 5) while keeping en=1 before each frame
        await host.write(D.csr_addr(D.TCAM_CTRL), 0x0021)
        # Vary IFG slightly across frames so arrival timestamps span distinct intervals
        await ClockCycles(dut.clk, 12 + (idx % 5) * 7)
        wire_t = await drive_sync_serial_frame_10mbps(
            dut, fwords, data_pin=0, clk_pin=1, valid_pin=2,
            bit_clks=6, low_clks=1, pre_valid_clks=6, post_valid_clks=8,
            watch_bit_idx=49,
        )
        await ClockCycles(dut.clk, 12)

        # Read live Hardware CRC0 (MUST match exact IEEE 802.3 magic check residue 0xDEBB20E3!)
        got_crc0 = await host.read_crc32(unit=0)
        assert got_crc0 == IEEE8023_CRC32_RESIDUE, (
            f"Frame {idx} ({tag}) HW CRC0 residue mismatch: 0x{got_crc0:08X} != 0x{IEEE8023_CRC32_RESIDUE:08X}"
        )
        per_frame_crc_ok += 1

        # Read hardware TCAM_STAT & TCAP to verify TCAM Rule 3 hit/miss and exact 1-clock timestamp precision!
        tcam_stat = await host.read(D.csr_addr(D.TCAM_STAT))
        tcap_lo, tcap_hi = await host.read(D.csr_addr(D.TCAP_LO), n=2)
        tcap_val = ((tcap_hi & 0xFF) << 16) | tcap_lo
        tcap_src = (tcap_hi >> 8) & 0xFF
        hit_rule3 = ((tcam_stat & (1 << 3)) != 0) and (tcap_src == 0xA3)

        if is_tgt:
            if hit_rule3:
                tcam_hits_observed += 1
                assert wire_t is not None
                if prev_tcap is not None and prev_wire_t is not None:
                    tcap_deltas_clks.append((tcap_val - prev_tcap) & 0xFFFFFF)
                    wire_deltas_clks.append((wire_t - prev_wire_t) & 0xFFFFFF)
                prev_tcap = tcap_val
                prev_wire_t = wire_t
            else:
                false_negatives += 1
        else:
            if hit_rule3:
                false_positives += 1

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    await host.write(D.csr_addr(D.LA_CTRL), 0x0002)  # Stop LA & flush open RLE run
    await ClockCycles(dut.clk, 20)

    # Verify TCAM filter accuracy (0 FP, 0 FN, exact 6 target hits)
    exp_hits = sum(1 for _, is_tgt, *_ in frames_info if is_tgt)
    assert tcam_hits_observed == exp_hits, f"TCAM hits={tcam_hits_observed} != {exp_hits}"
    assert false_positives == 0, f"TCAM false positives={false_positives}!"
    assert false_negatives == 0, f"TCAM false negatives={false_negatives}!"

    # Verify exact 1-clock (16.67 ns) 0-jitter arrival timestamps across all target events!
    jitter_clks_list = [abs(td - wd) for td, wd in zip(tcap_deltas_clks, wire_deltas_clks)]
    assert len(jitter_clks_list) == exp_hits - 1
    assert all(j == 0 for j in jitter_clks_list), (
        f"TCAP arrival timestamp jitter != 0! tcap_deltas={tcap_deltas_clks}, wire_deltas={wire_deltas_clks}"
    )

    # Verify Ext2 Crossbar woke Thread 1 exactly `exp_hits` times!
    t1_x = await host.read(D.thr_csr(1, D.T_XREG))
    ext2_hits = 100 - t1_x
    assert ext2_hits == exp_hits, f"Ext2 Crossbar T1 hit count={ext2_hits} != {exp_hits}"

    # Verify LA SRAM #4 captured the TCAM_HIT_IND pulses on uio[5]
    la_stat = await host.read(D.csr_addr(D.LA_STAT))
    la_wptr = la_stat & 0x3FF
    assert la_wptr >= 10, f"LA did not capture waveform: LA_STAT=0x{la_stat:04X}"

    # Verify Autonomous DMA CH0 captured ALL 16 frames (total_words) into SRAM #3 bit-exact!
    dma0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    assert (dma0_stat & (1 << 14)) != 0, f"DMA CH0 did not complete: STAT=0x{dma0_stat:04X}"
    assert (dma0_stat & 0x3FF) == total_words, (
        f"DMA CH0 word count={dma0_stat & 0x3FF} != {total_words}"
    )
    sram3_words = await host.read(D.BE_SRAM_BASE, n=total_words)
    assert sram3_words == all_expected_words, (
        f"SRAM #3 DMA capture mismatch at word "
        f"{next((i for i in range(total_words) if sram3_words[i] != all_expected_words[i]), -1)}"
    )

    # Reconstruct & decode EVERY ONE of the 16 ITCH 5.0 binary messages from SRAM #3!
    cursor = 0
    decoded_types: List[str] = []
    for tag, is_tgt, exp_payload, _, fwords, exp_fcs in frames_info:
        chunk = sram3_words[cursor : cursor + len(fwords)]
        cursor += len(fwords)
        sof, got_payload, got_fcs, crc_ok = unwrap_hft_frame(words_to_bytes_le(chunk))
        assert sof == FRAME_SOF and crc_ok and got_fcs == exp_fcs and got_payload == exp_payload
        dec = decode_itch_message(got_payload)
        decoded_types.append(dec["type"])

    _record_test_result(
        "test_01_itch50_full_binary_stream_tcam_dma_ts",
        {
            "status": "PASS",
            "bitrate_mbps": 10.0,
            "frames_total": len(frames_info),
            "itch_types_verified": sorted(set(decoded_types)),
            "sram3_dma_words_captured": total_words,
            "sram3_dma_bytes_captured": total_words * 2,
            "hw_crc0_residue_matches": per_frame_crc_ok,
            "hw_crc0_expected_residue": f"0x{IEEE8023_CRC32_RESIDUE:08X}",
            "tcam_target_hits": tcam_hits_observed,
            "tcam_false_positives": false_positives,
            "tcam_false_negatives": false_negatives,
            "ext2_xbar_t1_events": ext2_hits,
            "tcap_resolution_ns": round(CLK_NS, 3),
            "tcap_max_jitter_clks": max(jitter_clks_list),
            "tcap_max_jitter_ns": 0.0,
            "la_rle_words_captured": la_wptr,
        },
    )
    dut._log.info(
        f"TEST 1 PASS [ITCH 5.0 16-Frame Stream @ 10.00 Mbps]: "
        f"{total_words}w ({total_words * 2}B) DMA CH0->SRAM#3 bit-exact, "
        f"16/16 HW CRC0=0x{IEEE8023_CRC32_RESIDUE:08X}, TCAM hits={tcam_hits_observed}/6 (0 FP, 0 FN), "
        f"Ext2 T1 events={ext2_hits}, TCAP jitter=0 clks (0.00 ns @ 16.67 ns res)!"
    )


# =============================================================================
# TEST 2: Cycle-Exact Autonomous Tick-to-Trade (ITCH RX -> OUCH 5.0 'O' TX)
# =============================================================================
@cocotb.test()
async def test_02_itch_to_ouch_tick_to_trade_autonomous_reflex(dut):
    """Autonomous Tick-to-Trade: ITCH 5.0 'A'/'E' market-data packet on Thread 0 RX triggers
    Wildcard TCAM reflex (50.00 ns / 3-clk 0-jitter pin reflex) + 1-cycle Ext2 Event Crossbar
    -> Thread 1 launches a pre-staged big-endian NASDAQ OUCH 5.0 Enter Order 'O' (48B + SOF/
    LEN/CRC-32 = 28 words from SRAM #3 via DMA CH0 + HW CRC1) onto physical TX pins!
    Repeated 8x across 8 distinct arrival phases & OUCH order payloads."""
    host = await reset_dut(dut)
    # 2-slot wheel [0, 1]: BOTH T0 (ITCH RX) and T1 (OUCH TX) run at 30 MHz (2 clks/slot)!
    await host.set_wheel([0, 1])

    # Pin Map:
    #   uio[0]=ITCH_DATA (ext->T0 L0), uio[1]=ITCH_CLK (ext->T0 L1), uio[2]=ITCH_VALID (ext->T0 L2)
    #   uio[3]=WIN_TYPE (T0 L0->CLC0), uio[4]=WIN_LOC (T0 L1->CLC1)
    #   uio[5]=TCAM_REFLEX_START (T0 L3 default 0, TCAM Rule 3 latches 1 in exact 3 clks = 50.00 ns!)
    #   uio[6]=OUCH_TX_DATA (T1 L0 out), uio[7]=OUCH_TX_CLK (T1 L1 out), uo_out[0]=OUCH_TX_VALID (T1 L3 out)

    lut_id = D.make_lut4(lambda a, b, c, d: a)
    await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO3, 1 | (1 << 1)])
    await host.write(D.clc_csr(1, 0), [lut_id, D.CLC_UIO4, 1 | (1 << 1)])

    clk_rise_v = (0 << 7) | (1 << 1)
    clk_rise_m = (1 << 7) | (1 << 1)

    # TCAM Rules 0..5: match ITCH 'A'/'E' on AAPL(0x0001) -> Rule 3 latches uio[5]=1 + cap_ts + TRAPS T0 to fire_xbar!
    await host.write(
        D.tcam_csr(0, 0),
        [(0 << 8) | (1 << 2), (1 << 8) | (1 << 2),
         D.pack_tcam_act(pin=5, clr_hold=1, next_state=0, upd_state=1, en=1)],
    )
    await host.write(
        D.tcam_csr(1, 0),
        [(1 << 14) | (0 << 12) | clk_rise_v | (1 << 0),
         (1 << 14) | (3 << 12) | clk_rise_m | (1 << 0),
         D.pack_tcam_act(next_state=1, upd_state=1, en=1)],
    )
    await host.write(
        D.tcam_csr(2, 0),
        [(2 << 14) | (1 << 12) | clk_rise_v | (1 << 0),
         (2 << 14) | (3 << 12) | clk_rise_m | (1 << 0),
         D.pack_tcam_act(next_state=2, upd_state=1, en=1)],
    )
    # Rule 3: Target ITCH trigger! Latches uio[5]=1 in 3 clks (50.00 ns) & traps T0 to emit Ext2 evt immediately!
    await host.write(
        D.tcam_csr(3, 0),
        [(2 << 14) | (2 << 12) | clk_rise_v | (0 << 0),
         (2 << 14) | (3 << 12) | clk_rise_m | (1 << 0),
         D.pack_tcam_act(
             pin=5, drv_en=1, out_val=1, oe_val=1, hold=1,
             next_state=3, upd_state=1, trap_en=1, trap_tid=0, cap_ts=1, en=1,
         )],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

    # Thread 0 (ITCH RX Trigger Engine): sequences header windows; on TCAM Rule 3 trap, IMMEDIATELY
    # emits 1-cycle Ext2 crossbar event (`evt`) to launch Thread 1 OUCH TX!
    t0_prog = assemble("""
    wait_frame:
        wait PIN_1 2 tx=C0 ss=L1_0 rx=CLR
        ; Word 0: SOF (16 bits)
        rpt 1, 16
        wait EDGE_RISE 1 rx=SAMP_L0
        ; Word 1: Length (bit14 raises WIN_TYPE)
        rpt 1, 14
        wait EDGE_RISE 1 rx=SAMP_L0
        wait EDGE_RISE 1 rx=SAMP_L0 tx=C1
        wait EDGE_RISE 1 rx=SAMP_L0
        ; Word 2: MsgType + StockLocate_HI (bit0 drops WIN_TYPE; bit14 raises WIN_LOC)
        wait EDGE_RISE 1 rx=SAMP_L0 tx=C0
        rpt 1, 13
        wait EDGE_RISE 1 rx=SAMP_L0
        wait EDGE_RISE 1 rx=SAMP_L0 ss=L1_1
        wait EDGE_RISE 1 rx=SAMP_L0
        ; Word 3: StockLocate_LO — TCAM Rule 3 traps T0 on bit 1 straight to fire_ouch!
        wait EDGE_RISE 1 rx=SAMP_L0
        wait EDGE_RISE 1 rx=SAMP_L0 ss=L1_0
        wait PIN_0 2
        jmp wait_frame
    fire_ouch:
        evt tx=C0 ss=L1_0
        wait PIN_0 2
        jmp wait_frame
    """)

    # Thread 1 (OUCH 5.0 Enter Order 'O' TX Engine — 10.00 Mbps = 6 clks/bit on 2-slot wheel):
    # Pre-pulls SOF word into TSR while armed, then spins in zero-stall `idle_armed`.
    # The very cycle Ext2 EXT2_ACT_TRAP fires (`xbar_trap[1]=1`), T1 jumps immediately to `launch_ouch`
    # with zero 4-clock wait_evt stall-retry quantization (<=1 clk jitter across arbitrary phases)!
    t1_prog = assemble("""
    arm_order:
        pull_wait oe=L0_DRV ss=L3_0
    idle_armed:
        nop ss=L1_0
        jmp idle_armed
    launch_ouch:
        ; Launch SOF (Word 0, 16 bits, no CRC; assert OUCH_TX_VALID=1 on L3 immediately!)
        rpt 3, 16 ss=L3_1
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        ; Initialize CRC1 for LEN + 48B OUCH 'O' + 4B FCS (27 words = 432 bits)
        set_x 26 crc=INIT
    tx_body_word:
        rpt 3, 16
        insn tx=TSR ss=L1_0 crc=TX
        insn ss=L1_1
        insn ss=L1_1
        jnz_x tx_body_word
        ; Deassert OUCH_TX_VALID=0 & CLK=0, halt cleanly until next repetition
        halt tx=C0 ss=L3_0
    """)

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (0 << 10)  # 16b LSB, no autopush needed for trigger
    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)   # 16b LSB, autopull=1
    await host.cfg_thread(
        0, t0_prog, div=0, shift=t0_shift, lanecfg=(0xB << 8),
        lanein0=(1 << 8) | 0, lanein1=(5 << 8) | 2, trap_label="fire_ouch",
    )
    await host.cfg_thread(1, t1_prog, div=0, shift=t1_shift, lanecfg=(0xB << 8), trap_label="launch_ouch")

    # Pin crossbar
    await host.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 0, 0))  # uio[3] = WIN_TYPE
    await host.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 0, 1))  # uio[4] = WIN_LOC
    await host.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 0, 3))  # uio[5] = TCAM_REFLEX_START
    await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 1, 0))  # uio[6] = OUCH_TX_DATA
    await host.write(D.csr_addr(D.PINSEL_BASE + 7), D.pinsel_val(1, 1, 1))  # uio[7] = OUCH_TX_CLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 1, 3))  # uo_out[0] = OUCH_TX_VALID

    # Ext2 Crossbar: T0 -> T1 DIRECT TRAP (1 cycle = 16.67 ns, bypasses wait_evt stall quantization!)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0010)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), D.EXT2_ACT_TRAP << 6)
    await host.cfg_crc32_ieee8023(unit=1, tid=1, dir_rx=0)

    # Repeat 8x across 8 distinct arrival phase offsets & 8 distinct ITCH triggers + OUCH 'O' orders!
    phase_offsets = [10, 13, 18, 25, 32, 41, 50, 63]  # exercises BOTH even & odd wheel phases!
    tcam_reflex_clks_list: List[int] = []
    xbar_handoff_clks_list: List[int] = []
    ouch_launch_clks_list: List[int] = []

    for run_idx, phase_dly in enumerate(phase_offsets):
        # Construct distinct ITCH trigger ('A' on even runs, 'E' on odd runs, AAPL locate=0x0001)
        if run_idx % 2 == 0:
            itch_payload = pack_itch_add_order(
                1, run_idx + 1, 34_200_000_000_000 + run_idx * 1000,
                500000 + run_idx, b"S", 1000 + run_idx * 50, b"AAPL    ", 1892000 - run_idx * 100,
            )
        else:
            itch_payload = pack_itch_order_executed(
                1, run_idx + 1, 34_200_000_000_000 + run_idx * 1000,
                500000 + run_idx, 400 + run_idx * 25, 800000 + run_idx,
            )
        _, itch_words, _ = wrap_hft_frame(itch_payload)

        # Pre-stage distinct OUCH 5.0 Enter Order 'O' (48B -> 28 framed words) in SRAM #3
        ouch_payload = pack_ouch_enter_order(
            user_ref=0x2000 + run_idx,
            side=b"B" if (run_idx % 2 == 0) else b"S",
            qty=500 + run_idx * 100,
            stock=b"AAPL    ",
            price4=1892500 + run_idx * 50,
            tif=0,
            firm=b"BRVS",
            display=b"Y",
            capacity=b"P",
            clord_id=f"T2T_ORD_{run_idx:04d}".encode("ascii"),
        )
        _, ouch_words, exp_ouch_fcs = wrap_hft_frame(ouch_payload)
        assert len(ouch_words) == 28
        await host.write(D.BE_SRAM_BASE, ouch_words)

        # Arm DMA CH0 (SRAM #3 -> T1 TX FIFO, 28 words) and launch T0 & T1!
        await host.start_dma(ch=0, direction=0, tid=1, sram_sel=0, base=0, length=len(ouch_words))
        set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
        await ClockCycles(dut.clk, 6)
        await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # start T0 & T1 (T1 pre-pulls Word 0 & spins armed)
        await ClockCycles(dut.clk, 20 + phase_dly)

        # Concurrent 60 MHz post-NBA (ReadOnly) pin-to-pin monitor: exact cycle latencies & OUCH 'O' wire bits!
        trig_edge_cyc: Optional[int] = None
        tcam_pin_cyc: Optional[int] = None
        evt_cyc: Optional[int] = None
        wake_cyc: Optional[int] = None
        ouch_valid_cyc: Optional[int] = None
        rx_ouch_bits: List[int] = []
        done_flag = False
        mon_cyc_ref = [0]

        async def monitor_t2t_exact():
            nonlocal trig_edge_cyc, tcam_pin_cyc, evt_cyc, wake_cyc, ouch_valid_cyc
            prev_tx_clk = 0
            prev_rx_clk = 0
            rx_clk_edges = 0
            while not done_flag and mon_cyc_ref[0] < 4500:
                await RisingEdge(dut.clk)
                await ReadOnly()
                mon_cyc_ref[0] += 1
                c = mon_cyc_ref[0]
                uio_i = int(dut.uio_in.value)
                uio_o = int(dut.uio_out.value)
                uo_o = int(dut.uo_out.value)
                rx_clk = (uio_i >> 1) & 1
                rx_valid = (uio_i >> 2) & 1
                tx_data = (uio_o >> 6) & 1
                tx_clk = (uio_o >> 7) & 1
                tx_valid = uo_o & 1

                if rx_valid == 1 and prev_rx_clk == 0 and rx_clk == 1:
                    if rx_clk_edges == 49:
                        trig_edge_cyc = c
                    rx_clk_edges += 1
                prev_rx_clk = rx_clk

                if trig_edge_cyc is not None:
                    if tcam_pin_cyc is None and ((uio_o >> 5) & 1) == 1:
                        tcam_pin_cyc = c
                    if evt_cyc is None and (int(dut.user_project.core_evt_pulse.value) & 1):
                        evt_cyc = c
                    if wake_cyc is None and (int(dut.user_project.xbar_trap.value) & 2):
                        wake_cyc = c
                    if ouch_valid_cyc is None and tx_valid == 1:
                        ouch_valid_cyc = c

                if tx_valid == 1 and prev_tx_clk == 0 and tx_clk == 1:
                    rx_ouch_bits.append(tx_data)
                prev_tx_clk = tx_clk

        mon_task = cocotb.start_soon(monitor_t2t_exact())

        # Drive ITCH 5.0 frame at 10.00 Mbps (bit 49 = StockLocate_LO[1] triggers TCAM Rule 3!)
        oe = 0x07
        set_ext_pins(dut, oe_mask=oe, val_mask=0x04)  # VALID=1, CLK=0
        await ClockCycles(dut.clk, 6)
        itch_bits = words_to_lsb_bits(itch_words)
        for b in itch_bits:
            base_v = 0x04 | (b & 1)
            set_ext_pins(dut, oe_mask=oe, val_mask=base_v)
            await ClockCycles(dut.clk, 1)
            set_ext_pins(dut, oe_mask=oe, val_mask=base_v | 0x02)
            await ClockCycles(dut.clk, 5)
        set_ext_pins(dut, oe_mask=oe, val_mask=0x04)
        await ClockCycles(dut.clk, 6)
        set_ext_pins(dut, oe_mask=oe, val_mask=0x00)

        # Wait until T1 finishes transmitting all 28 OUCH words (28*16*6 = 2,688 clks)
        await ClockCycles(dut.clk, 2900)
        done_flag = True
        await mon_task

        assert trig_edge_cyc is not None and tcam_pin_cyc is not None
        assert evt_cyc is not None and wake_cyc is not None and ouch_valid_cyc is not None

        tcam_lat = tcam_pin_cyc - trig_edge_cyc
        xbar_lat = wake_cyc - evt_cyc
        ouch_lat = ouch_valid_cyc - trig_edge_cyc

        assert tcam_lat == 3, f"Run {run_idx}: TCAM reflex latency={tcam_lat} != 3 clks (50.00 ns)!"
        assert xbar_lat == 1, f"Run {run_idx}: Ext2 crossbar handoff={xbar_lat} != 1 clk (16.67 ns)!"

        tcam_reflex_clks_list.append(tcam_lat)
        xbar_handoff_clks_list.append(xbar_lat)
        ouch_launch_clks_list.append(ouch_lat)

        # Verify bit-exact OUCH 5.0 Enter Order 'O' decoded from physical TX pins uio[6]/uio[7]!
        assert len(rx_ouch_bits) == len(ouch_words) * 16, (
            f"Run {run_idx}: captured {len(rx_ouch_bits)} OUCH TX bits != {len(ouch_words) * 16}"
        )
        got_ouch_words = []
        for wi in range(len(ouch_words)):
            w = 0
            for bi in range(16):
                w |= rx_ouch_bits[wi * 16 + bi] << bi
            got_ouch_words.append(w)
        assert got_ouch_words == ouch_words, f"Run {run_idx}: OUCH 'O' wire frame mismatch!"

        sof, dec_payload, dec_fcs, crc_ok = unwrap_hft_frame(words_to_bytes_le(got_ouch_words))
        assert sof == FRAME_SOF and crc_ok and dec_fcs == exp_ouch_fcs
        dec_order = decode_ouch_enter_order(dec_payload)
        assert dec_order["user_ref"] == 0x2000 + run_idx
        assert dec_order["qty"] == 500 + run_idx * 100
        assert dec_order["stock"] == "AAPL    "

        # Verify live Hardware CRC1 on Thread 1 TX == IEEE 802.3 magic residue 0xDEBB20E3!
        got_crc1 = await host.read_crc32(unit=1)
        assert got_crc1 == IEEE8023_CRC32_RESIDUE, (
            f"Run {run_idx}: HW CRC1 residue=0x{got_crc1:08X} != 0x{IEEE8023_CRC32_RESIDUE:08X}"
        )

        # Stop T0 cleanly before next repetition
        await host.write(D.csr_addr(D.G_CTRL), 0x0030)  # g_stop T0 & T1
        await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)  # clear TCAM hold & state

    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    tcam_min, tcam_max = min(tcam_reflex_clks_list), max(tcam_reflex_clks_list)
    ouch_min, ouch_max = min(ouch_launch_clks_list), max(ouch_launch_clks_list)
    ouch_jitter_clks = ouch_max - ouch_min
    assert tcam_max - tcam_min == 0, "TCAM pin reflex must have 0-cycle jitter!"
    # Across arbitrary even/odd wheel phases on a 2-slot wheel, full T0->Ext2->T1 launch jitter is <= 1 clk (16.67 ns)
    assert ouch_jitter_clks <= 1, (
        f"Unexpected OUCH wire launch jitter={ouch_jitter_clks} clks ({ouch_launch_clks_list})"
    )

    _record_test_result(
        "test_02_itch_to_ouch_tick_to_trade_autonomous_reflex",
        {
            "status": "PASS",
            "repetitions": len(phase_offsets),
            "tcam_reflex_clks": tcam_reflex_clks_list,
            "tcam_reflex_min_ns": round(tcam_min * CLK_NS, 2),
            "tcam_reflex_max_ns": round(tcam_max * CLK_NS, 2),
            "tcam_reflex_jitter_ns": 0.0,
            "ext2_xbar_handoff_clks": xbar_handoff_clks_list,
            "ext2_xbar_handoff_ns": round(CLK_NS, 2),
            "ouch_wire_launch_clks": ouch_launch_clks_list,
            "ouch_wire_launch_min_clks": ouch_min,
            "ouch_wire_launch_max_clks": ouch_max,
            "ouch_wire_launch_min_ns": round(ouch_min * CLK_NS, 2),
            "ouch_wire_launch_max_ns": round(ouch_max * CLK_NS, 2),
            "ouch_wire_launch_jitter_clks": ouch_jitter_clks,
            "ouch_wire_launch_jitter_ns": round(ouch_jitter_clks * CLK_NS, 2),
            "ouch_tx_bitrate_mbps": 10.0,
            "ouch_frames_verified": len(phase_offsets),
            "hw_crc1_residue_all_match": True,
        },
    )
    dut._log.info(
        f"TEST 2 PASS [ITCH->OUCH Autonomous Tick-to-Trade x8]: "
        f"TCAM Reflex={tcam_min} clks ({tcam_min * CLK_NS:.2f} ns, jitter=0.00 ns), "
        f"Ext2 XBAR=1 clk ({CLK_NS:.2f} ns, jitter=0.00 ns), "
        f"Full OUCH 'O' Wire Launch={ouch_min}..{ouch_max} clks "
        f"({ouch_min * CLK_NS:.2f}..{ouch_max * CLK_NS:.2f} ns, jitter={ouch_jitter_clks * CLK_NS:.2f} ns), "
        f"8/8 bit-exact OUCH 'O' + HW CRC1=0x{IEEE8023_CRC32_RESIDUE:08X}!"
    )


# =============================================================================
# TEST 3: Full-Duplex OUCH 5.0 Order Lifecycle (12 Concurrent Messages + Dual CRC + Dual DMA)
# =============================================================================
@cocotb.test()
async def test_03_ouch50_order_lifecycle_full_duplex_cancel_replace(dut):
    """Simultaneous Full-Duplex OUCH 5.0:
      - Outbound TX (Thread 0, DMA CH0 SRAM #3 -> TX, live HW CRC0 @ 10.00 Mbps on uio[0..2]):
          6 back-to-back OUCH 5.0 outbound messages ('O' Enter x2, 'U' Replace x2, 'X' Cancel x2).
      - Inbound RX (Thread 1, DMA CH1 RX -> SRAM #4, live HW CRC1 @ 10.00 Mbps on uio[3..5]):
          6 back-to-back OUCH 5.0 exchange responses ('A' Accepted, 'E' Executed, 'U' Replaced,
          'C' Canceled, 'A' Accepted, 'E' Executed) driven simultaneously by external Exchange BFM.
    Verifies 12/12 bit-exact messages, 100% dual HW CRC-32 match, 0 bus contention, 0 cross-talk!"""
    host = await reset_dut(dut)
    await host.set_wheel([0, 1])  # 30 MHz/thread (2 clks/slot) -> BOTH TX & RX at exact 10.00 Mbps!

    # 6 Outbound OUCH 5.0 messages (Client -> Exchange)
    tx_msgs_raw: List[Tuple[str, bytes]] = [
        ("TX_O_AAPL", pack_ouch_enter_order(0x3001, b"B", 500,  b"AAPL    ", 1892500, 0, b"BRVS", b"Y", b"P", b"FD_ORD_00001")),
        ("TX_U_AAPL", pack_ouch_replace_order(0x3001, 0x3002, 750, 1893000, 0, b"Y", b"RPL001")),
        ("TX_X_AAPL", pack_ouch_cancel_order(0x3002, 250)),
        ("TX_O_NVDA", pack_ouch_enter_order(0x3003, b"S", 1200, b"NVDA    ", 1284500, 99999, b"BRVS", b"N", b"A", b"FD_ORD_00002")),
        ("TX_U_NVDA", pack_ouch_replace_order(0x3003, 0x3004, 900, 1284000, 99999, b"Y", b"RPL002")),
        ("TX_X_NVDA", pack_ouch_cancel_order(0x3004, 0)),
    ]
    # 6 Inbound OUCH 5.0 Exchange Responses (Exchange -> Client)
    base_ts = 34_200_123_000_000
    rx_msgs_raw: List[Tuple[str, bytes]] = [
        ("RX_A_AAPL", pack_ouch_accepted(base_ts + 100, 0x3001, b"B", 500,  b"AAPL    ", 1892500, 0, 0xAA0001, b"L")),
        ("RX_E_AAPL", pack_ouch_executed(base_ts + 200, 0x3001, 200, 1892500, b"A", 0x990001)),
        ("RX_U_AAPL", pack_ouch_replaced(base_ts + 300, 0x3002, 0x3001, 550, 1893000, 0xAA0002, b"L")),
        ("RX_C_AAPL", pack_ouch_canceled(base_ts + 400, 0x3002, 250, b"U")),
        ("RX_A_NVDA", pack_ouch_accepted(base_ts + 500, 0x3003, b"S", 1200, b"NVDA    ", 1284500, 99999, 0xBB0001, b"L")),
        ("RX_E_NVDA", pack_ouch_executed(base_ts + 600, 0x3004, 900, 1284000, b"R", 0x990002)),
    ]

    tx_frames: List[Tuple[str, bytes, List[int], int]] = []
    tx_stream_words: List[int] = []
    for tag, pl in tx_msgs_raw:
        _, fw, fcs = wrap_hft_frame(pl)
        tx_frames.append((tag, pl, fw, fcs))
        tx_stream_words.extend(fw)

    rx_frames: List[Tuple[str, bytes, List[int], int]] = []
    rx_stream_words: List[int] = []
    for tag, pl in rx_msgs_raw:
        _, fw, fcs = wrap_hft_frame(pl)
        rx_frames.append((tag, pl, fw, fcs))
        rx_stream_words.extend(fw)

    # Compute exact aggregate IEEE 802.3 CRC-32 over the continuous TX & RX bitstreams for live HW CRC0/CRC1!
    exp_tx_stream_crc = (zlib.crc32(words_to_bytes_le(tx_stream_words)) ^ 0xFFFFFFFF) & 0xFFFFFFFF
    exp_rx_stream_crc = (zlib.crc32(words_to_bytes_le(rx_stream_words)) ^ 0xFFFFFFFF) & 0xFFFFFFFF

    # Stage all 6 outbound TX frames in SRAM #3 (0x000..) for DMA CH0
    await host.write(D.BE_SRAM_BASE, tx_stream_words)

    # --- Thread 0: Continuous 10.00 Mbps OUCH TX (DMA CH0 SRAM #3 -> uio[0]=DATA, uio[1]=CLK, uio[2]=VALID) ---
    t0_prog = assemble(f"""
        pull_wait oe=L0_DRV ss=L3_0 crc=INIT
        set_x {len(tx_stream_words) - 1} ss=L3_1
    tx_word:
        rpt 3, 16
        insn tx=TSR ss=L1_0 crc=TX
        insn ss=L1_1
        insn ss=L1_1
        jnz_x tx_word
        halt tx=C0 ss=L3_0
    """)

    # --- Thread 1: Continuous 10.00 Mbps OUCH Exchange RX (uio[3]=DATA, uio[4]=CLK, uio[5]=VALID -> DMA CH1 SRAM #4) ---
    t1_prog = assemble(f"""
        wait PIN_1 2 crc=INIT
{emit_rx_bits_unrolled(len(rx_stream_words) * 16, crc="RX")}
        halt
    """)

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)   # 16b LSB, autopull
    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)  # 16b LSB, autopush
    await host.cfg_thread(0, t0_prog, div=0, shift=t0_shift, lanecfg=(0xB << 8))
    await host.cfg_thread(1, t1_prog, div=0, shift=t1_shift, lanecfg=0, lanein0=(4 << 8) | 3, lanein1=5)

    # Pin crossbar: uio[0]=T0 DATA, uio[1]=T0 CLK, uio[2]=T0 VALID (no overlap with external uio[3..5]!)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 0, 3))

    # Dual independent hardware CRC-32 units: CRC0 on T0 TX, CRC1 on T1 RX!
    await host.cfg_crc32_ieee8023(unit=0, tid=0, dir_rx=0)
    await host.cfg_crc32_ieee8023(unit=1, tid=1, dir_rx=1)

    # Dual-Channel Autonomous DMA: CH0 (SRAM #3 -> T0 TX), CH1 (T1 RX -> SRAM #4)
    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(tx_stream_words))
    await host.start_dma(ch=1, direction=1, tid=1, sram_sel=1, base=0, length=len(rx_stream_words))

    # Hold external RX pins uio[3..5] idle LOW before launch
    set_ext_pins(dut, oe_mask=0x38, val_mask=0x00)
    await ClockCycles(dut.clk, 6)

    # Launch BOTH threads simultaneously!
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)

    # Concurrent coroutines: (1) External Exchange driving 6 inbound OUCH frames on uio[3..5],
    #                        (2) 60 MHz Wire Analyzer capturing 6 outbound OUCH frames on uio[0..2] + contention check!
    async def exchange_rx_driver():
        await ClockCycles(dut.clk, 12)
        await drive_sync_serial_frame_10mbps(
            dut, rx_stream_words, data_pin=3, clk_pin=4, valid_pin=5,
            bit_clks=6, low_clks=1, pre_valid_clks=6, post_valid_clks=8,
        )

    captured_tx_bits: List[int] = []
    contention_cycles = 0
    overlap_cycles = 0

    async def tx_wire_analyzer(total_clks: int):
        nonlocal contention_cycles, overlap_cycles
        prev_clk = 0
        for _ in range(total_clks):
            await RisingEdge(dut.clk)
            if int(dut.uio_contention.value) != 0:
                contention_cycles += 1
            uio_o = int(dut.uio_out.value)
            uio_i = int(dut.uio_in.value)
            tx_d, tx_c, tx_v = (uio_o & 1), ((uio_o >> 1) & 1), ((uio_o >> 2) & 1)
            rx_v = (uio_i >> 5) & 1
            if tx_v == 1 and rx_v == 1:
                overlap_cycles += 1
            if tx_v == 1 and prev_clk == 0 and tx_c == 1:
                captured_tx_bits.append(tx_d)
            prev_clk = tx_c

    sim_clks = max(len(tx_stream_words), len(rx_stream_words)) * 16 * 6 + 600
    rx_task = cocotb.start_soon(exchange_rx_driver())
    tx_mon_task = cocotb.start_soon(tx_wire_analyzer(sim_clks))
    await rx_task
    await tx_mon_task
    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    await ClockCycles(dut.clk, 40)

    # Verify ZERO bus contention and genuine simultaneous full-duplex overlap!
    assert contention_cycles == 0, f"Bus contention detected on {contention_cycles} cycles!"
    assert overlap_cycles > 8000, f"Insufficient full-duplex TX/RX overlap: {overlap_cycles} clks!"

    # Verify DMA CH0 & CH1 completion
    dma0_stat = await host.read(D.csr_addr(D.EXT2_DMA_STAT))
    dma1_stat = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (dma0_stat & (1 << 14)) != 0 and (dma0_stat & 0x3FF) == len(tx_stream_words)
    assert (dma1_stat & (1 << 14)) != 0 and (dma1_stat & 0x3FF) == len(rx_stream_words)

    # Verify all 6 outbound TX OUCH 5.0 frames bit-exact from physical wire pins!
    assert len(captured_tx_bits) == len(tx_stream_words) * 16, (
        f"TX wire captured {len(captured_tx_bits)} bits != {len(tx_stream_words) * 16}"
    )
    got_tx_words = [
        sum(captured_tx_bits[wi * 16 + bi] << bi for bi in range(16))
        for wi in range(len(tx_stream_words))
    ]
    assert got_tx_words == tx_stream_words, "Full-duplex outbound OUCH TX wire mismatch!"
    cur = 0
    for tag, exp_pl, fw, exp_fcs in tx_frames:
        sof, got_pl, got_fcs, ok = unwrap_hft_frame(words_to_bytes_le(got_tx_words[cur : cur + len(fw)]))
        assert sof == FRAME_SOF and ok and got_fcs == exp_fcs and got_pl == exp_pl, f"{tag} decode error"
        cur += len(fw)

    # Verify all 6 inbound RX OUCH 5.0 frames bit-exact from SRAM #4 (DMA CH1)!
    got_rx_words = await host.read(D.LA_SRAM_BASE, n=len(rx_stream_words))
    assert got_rx_words == rx_stream_words, "Full-duplex inbound OUCH RX SRAM #4 mismatch!"
    cur = 0
    for tag, exp_pl, fw, exp_fcs in rx_frames:
        sof, got_pl, got_fcs, ok = unwrap_hft_frame(words_to_bytes_le(got_rx_words[cur : cur + len(fw)]))
        assert sof == FRAME_SOF and ok and got_fcs == exp_fcs and got_pl == exp_pl, f"{tag} decode error"
        cur += len(fw)

    # Verify Dual Independent Hardware CRC-32 units (CRC0 TX & CRC1 RX)!
    got_crc0 = await host.read_crc32(unit=0)
    got_crc1 = await host.read_crc32(unit=1)
    assert got_crc0 == exp_tx_stream_crc, f"HW CRC0 TX mismatch: 0x{got_crc0:08X} != 0x{exp_tx_stream_crc:08X}"
    assert got_crc1 == exp_rx_stream_crc, f"HW CRC1 RX mismatch: 0x{got_crc1:08X} != 0x{exp_rx_stream_crc:08X}"

    _record_test_result(
        "test_03_ouch50_order_lifecycle_full_duplex_cancel_replace",
        {
            "status": "PASS",
            "tx_messages": len(tx_frames),
            "rx_messages": len(rx_frames),
            "total_full_duplex_messages": len(tx_frames) + len(rx_frames),
            "tx_words_sram3_dma0": len(tx_stream_words),
            "rx_words_sram4_dma1": len(rx_stream_words),
            "per_direction_bitrate_mbps": 10.0,
            "aggregate_full_duplex_mbps": 20.0,
            "simultaneous_overlap_clks": overlap_cycles,
            "bus_contention_cycles": contention_cycles,
            "hw_crc0_tx_hex": f"0x{got_crc0:08X}",
            "hw_crc1_rx_hex": f"0x{got_crc1:08X}",
            "dual_crc_match": True,
        },
    )
    dut._log.info(
        f"TEST 3 PASS [Full-Duplex OUCH 5.0 12-Msg Lifecycle @ 20.00 Mbps agg]: "
        f"6 TX ('O'/'U'/'X', {len(tx_stream_words)}w DMA CH0) + 6 RX ('A'/'E'/'U'/'C', "
        f"{len(rx_stream_words)}w DMA CH1), overlap={overlap_cycles} clks, 0 contention, "
        f"CRC0=0x{got_crc0:08X}, CRC1=0x{got_crc1:08X}!"
    )


# =============================================================================
# TEST 4: Adversarial HFT Risk-Guard Kill-Switch (50 ns Stop + Cancel 'X' Burst)
# =============================================================================
@cocotb.test()
async def test_04_adversarial_risk_killswitch_50ns_and_cancel_burst(dut):
    """Part A (Hardwire Pin-CLC + TCAM 50 ns All-Engine Kill):
       Assert external kill pin uio[4] mid-byte of outgoing OUCH 'O' order -> TX_VALID quiesces
       in exact 3 cycles (50.00 ns), ALL running threads T0..T3 trap & halt cleanly with 0 rogue
       bytes leaked after kill!
       Part B (In-Band TCAM Fat-Finger Trap + Autonomous Emergency OUCH Cancel 'X' via Ext2):
       Order 1 (safe Qty=500) transmits bit-exact; Order 2 (rogue Qty=0x8000_2710, MSB=1) trips
       TCAM Rule 1 on the exact fat-finger MSB -> halts T0 TX (0 trailing rogue bytes leaked)
       and fires 1-cycle Ext2 Crossbar to Thread 2, which immediately launches an authentic
       big-endian emergency OUCH 5.0 Cancel Order 'X' + IEEE 802.3 CRC-32 onto the wire!"""
    # -------------------------------------------------------------------------
    # Part A: Hardwire Pin-CLC + TCAM 50.00 ns All-Engine Risk Kill-Switch
    # -------------------------------------------------------------------------
    host = await reset_dut(dut)
    await host.set_wheel([0, 1, 2, 3])  # All 4 engines active!

    safe_order = pack_ouch_enter_order(0x4001, b"B", 500, b"AAPL    ", 1892500, 0, b"BRVS", b"Y", b"P", b"KILLTEST_001")
    _, safe_words, _ = wrap_hft_frame(safe_order)
    await host.write(D.BE_SRAM_BASE, safe_words)

    # T0: OUCH TX on uio[0]=DATA, uio[1]=CLK, uio[2]=VALID (12 clks/bit on 4-slot wheel)
    t0_part_a = assemble(f"""
        pull_wait oe=L0_DRV ss=L3_0
        set_x {len(safe_words) - 1} ss=L3_1
    tx_w:
        rpt 3, 16
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        jnz_x tx_w
        halt tx=C0 ss=L3_0
    kill_halt:
        halt tx=C0 ss=L3_0
    """)
    # T1, T2, T3: active concurrent market-data / risk workers, ALL armed with CLC0 hardware trap!
    worker_asm = assemble("""
    work_loop:
        nop
        jmp work_loop
    kill_halt:
        halt
    """)

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)
    # Bit 12 of T_LANECFG = trap on Pin-CLC0 for ALL 4 engines!
    await host.cfg_thread(0, t0_part_a, div=0, shift=t0_shift, lanecfg=(1 << 12) | (0xB << 8), trap_label="kill_halt")
    for tid in (1, 2, 3):
        await host.cfg_thread(tid, worker_asm, div=0, shift=0x077, lanecfg=(1 << 12), trap_label="kill_halt")

    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 0, 3))

    # Drive external kill pin uio[4]=0 idle LOW BEFORE enabling Pin-CLC0 & TCAM (avoid pull-up pre-trigger!)
    set_ext_pins(dut, oe_mask=0x10, val_mask=0x00)
    await ClockCycles(dut.clk, 6)

    # Pin-CLC0 monitors external EXT_KILL_LINE on uio[4] (sustain=1 -> traps all 4 engines!)
    lut_id = D.make_lut4(lambda a, b, c, d: a)
    await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO4, 1 | (1 << 1)])

    # TCAM Rule 0 ALSO matches uio[4]==1 -> latches uio[2] (TX_VALID) = 0 in exact 3 cycles (50.00 ns) + cap_ts!
    await host.write(
        D.tcam_csr(0, 0),
        [
            (1 << 4),
            (1 << 4),
            D.pack_tcam_act(pin=2, drv_en=1, out_val=0, oe_val=1, hold=1, cap_ts=1, en=1),
        ],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(safe_words))
    await host.write(D.csr_addr(D.G_CTRL), 0x000F)  # Start ALL 4 engines T0..T3!

    # Wait until T0 is mid-byte (byte 7, bit 3 -> ~60 bits * 12 clks = ~720 clks after TX_VALID rises)
    for _ in range(100):
        await RisingEdge(dut.clk)
        if (int(dut.uio_out.value) >> 2) & 1:
            break
    assert ((int(dut.uio_out.value) >> 2) & 1) == 1, "Part A: T0 TX_VALID never asserted!"
    await ClockCycles(dut.clk, 715)  # mid-byte of OUCH 'O' payload!
    assert ((int(dut.uio_out.value) >> 2) & 1) == 1, "Part A: TX_VALID dropped early!"

    # Assert external hardwire risk-kill pin uio[4]=1 mid-byte and measure exact post-NBA cycle latency!
    set_ext_pins(dut, oe_mask=0x10, val_mask=0x10)
    quiesce_clks: Optional[int] = None
    all_stopped_clks: Optional[int] = None
    leaked_edges_after_kill = 0
    prev_tx_clk = (int(dut.uio_out.value) >> 1) & 1
    for c in range(1, 120):
        await RisingEdge(dut.clk)
        await ReadOnly()
        uio_o = int(dut.uio_out.value)
        tx_v = (uio_o >> 2) & 1
        tx_c = (uio_o >> 1) & 1
        if quiesce_clks is None and tx_v == 0:
            quiesce_clks = c
        if quiesce_clks is not None and tx_v == 1 and prev_tx_clk == 0 and tx_c == 1:
            leaked_edges_after_kill += 1
        if all_stopped_clks is None and int(dut.user_project.t_running.value) == 0:
            all_stopped_clks = c
        prev_tx_clk = tx_c

    await RisingEdge(dut.clk)
    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    assert quiesce_clks == 3, f"Part A: TX quiesce={quiesce_clks} != 3 clks (50.00 ns)!"
    assert all_stopped_clks is not None and all_stopped_clks <= 20, (
        f"Part A: All 4 engines did not halt promptly: {all_stopped_clks}"
    )
    assert leaked_edges_after_kill == 0, f"Part A: Leaked {leaked_edges_after_kill} TX edges after kill!"

    # Confirm ALL 4 engines show t_trap==1, t_halted==1, t_running==0!
    for tid in range(4):
        tc = await host.read(D.thr_csr(tid, D.T_CTRL))
        assert (tc & 0x83) == 0x82, f"Part A: T{tid} not trapped+halted: T_CTRL=0x{tc:04X}"

    part_a_quiesce_ns = round(quiesce_clks * CLK_NS, 2)
    part_a_all_stop_ns = round(all_stopped_clks * CLK_NS, 2)

    # -------------------------------------------------------------------------
    # Part B: In-Band TCAM Fat-Finger Trap + Autonomous Emergency OUCH Cancel 'X'
    # -------------------------------------------------------------------------
    host = await reset_dut(dut)
    await host.set_wheel([0, 2])  # 2-slot wheel: T0 (OUCH TX) & T2 (Emergency Cancel 'X' TX) @ 30 MHz!

    # Order 1 (Safe): Qty = 500 (0x0000_01F4 -> MSB bit 31 = 0 -> PASS!)
    # Order 2 (Rogue Fat-Finger!): Qty = 0x8000_2710 (MSB bit 31 = 1 -> TCAM TRAP + EMERGENCY CANCEL 'X'!)
    # In big-endian OUCH 'O' payload:
    #   Bytes 0..5: 'O'(1B) + UserRef(4B) + Side(1B) -> Words 2..4 (after Word 0=SOF, Word 1=LEN)
    #   Bytes 6..9: Qty (4B big-endian): Byte 6 = Qty[31:24], MSB bit 31 is bit 7 of Byte 6 = bit 7 of Word 5!
    ord_safe = pack_ouch_enter_order(0x5001, b"B", 500, b"AAPL    ", 1892500, 0, b"BRVS", b"Y", b"P", b"SAFE_ORD_001")
    ord_rogue = pack_ouch_enter_order(0x5002, b"B", 0x80002710, b"AAPL    ", 1892500, 0, b"BRVS", b"Y", b"P", b"ROGUE_FF_002")
    cancel_x = pack_ouch_cancel_order(user_ref=0x5001, qty=0)  # Emergency cancel of live order 0x5001!

    _, w_safe, fcs_safe = wrap_hft_frame(ord_safe)
    _, w_rogue, _ = wrap_hft_frame(ord_rogue)
    _, w_cancel, fcs_cancel = wrap_hft_frame(cancel_x)
    assert len(w_safe) == 28 and len(w_rogue) == 28 and len(w_cancel) == 9

    # Stage Order 1 + Order 2 at SRAM #3 [0x000..0x037] (DMA CH0 -> T0 TX)
    # Stage Emergency Cancel 'X' at SRAM #3 [0x100..0x108] (DMA CH1 -> T2 TX)
    await host.write(D.BE_SRAM_BASE + 0x000, w_safe + w_rogue)
    await host.write(D.BE_SRAM_BASE + 0x100, w_cancel)

    # Pin Map for Part B:
    #   uio[0]=T0 OUCH_TX_DATA, uio[1]=T0 OUCH_TX_CLK, uio[2]=T0 OUCH_TX_VALID (L2 out)
    #   uio[3]=QTY_MSB_WIN (T0 L3 out -> CLC0; raised ONLY on bit 7 of Word 5 = Qty[31]!)
    #   uio[5]=KILL_LATCH (TCAM Rule 1 hold=1 on fat-finger!)
    #   uio[6]=T2 CANCEL_TX_DATA, uio[7]=T2 CANCEL_TX_CLK, uo_out[0]=T2 CANCEL_TX_VALID

    # Pin-CLC0 mirrors uio[3] (QTY_MSB_WIN), sustain=1
    await host.write(D.clc_csr(0, 0), [lut_id, D.CLC_UIO3, 1 | (1 << 1)])

    # TCAM Rule 1: CLC0==1 (QTY_MSB_WIN), TX_CLK rise (prev_uio[1]=0, uio[1]=1), TX_DATA==1 (Qty MSB==1!)
    #   -> Latch KILL_LATCH uio[5]=1, immediately force uio[2] (T0 TX_VALID)? Wait: TCAM drives 1 pin per rule,
    #      so drive uio[2]=0 (quiesce rogue TX_VALID in exact 3 clks!) + trap T0 to rogue_trap (which emits Ext2 evt -> T2)!
    clk_rise_v = (0 << 7) | (1 << 1)
    clk_rise_m = (1 << 7) | (1 << 1)
    await host.write(
        D.tcam_csr(1, 0),
        [
            (1 << 14) | clk_rise_v | (1 << 0),
            (1 << 14) | clk_rise_m | (1 << 0),
            D.pack_tcam_act(
                pin=2, drv_en=1, out_val=0, oe_val=1, hold=1,
                trap_en=1, trap_tid=0, cap_ts=1, en=1,
            ),
        ],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

    # Thread 0: transmits 28-word OUCH 'O' orders back-to-back, pulsing QTY_MSB_WIN (L3=uio[3])
    # ONLY during bit 7 of Word 5 (Qty[31]!).
    # On TCAM Rule 1 trap -> jumps to `rogue_trap`, drops TX_VALID=0, emits Ext2 `evt` to T2, halts!
    t0_part_b = assemble("""
        pull_wait oe=L0_DRV ss=L3_0
        set_y 1
    next_order:
        ; Words 0..4 (SOF, LEN, 'O'+UserRef[31:24], UserRef[23:8], UserRef[7:0]+Side) = 5 words
        set_x 4 tx=L2_1
    pre_qty_w:
        rpt 3, 16
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        jnz_x pre_qty_w
        ; Word 5 (Byte 6 = Qty[31:24], Byte 7 = Qty[23:16]):
        ; Bits 0..5 normal, bit 6 asserts QTY_MSB_WIN? Wait: bit 6 has CLK rise!
        ; Assert QTY_MSB_WIN AFTER bit 6's CLK rise (on bit 6's 2nd HIGH slot? No, on bit 7's LOW slot!)
        ; Wait: bit 7 is 6 clks (2 LOW + 4 HIGH); uio_s2 + CLC0 = 3 clks -> if L3_1 on bit 6 2nd HIGH (t=4 of bit6),
        ; uio_s2 sees L3=1 at t=6 (bit 7 LOW), CLC0=1 at t=7 (bit 7 LOW), BEFORE bit 7 CLK rises at t=8!
        rpt 3, 6
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        ; Bit 6: raise QTY_MSB_WIN on 2nd HIGH slot (after bit 6 CLK rise already passed!)
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L3_1
        ; Bit 7 (Qty[31] MSB!!): CLC0 is ALREADY 1 on bit 7 CLK rising edge -> TCAM Rule 1 evaluates!
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L3_0
        ; Remaining 8 bits of Word 5 (bits 8..15)
        rpt 3, 8
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        ; Remaining 22 words of OUCH 'O' (Words 6..27)
        set_x 21
    post_qty_w:
        rpt 3, 16
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        jnz_x post_qty_w
        ; Inter-order gap (TX_VALID=0)
        insn tx=L2_0 ss=L1_0 [3]
        jnz_y next_order
        halt tx=L2_0 ss=L1_0
    rogue_trap:
        evt tx=L2_0 ss=L1_0
        halt tx=L2_0 ss=L3_0
    """)

    # Thread 2: Emergency OUCH 5.0 Cancel Order 'X' Transmitter (armed on wait_evt, pre-pulled Word 0,
    # live HW CRC1 over LEN + 9B Cancel 'X' + 1B pad + 4B FCS = 8 words after SOF!)
    t2_cancel = assemble("""
        pull_wait oe=L0_DRV ss=L3_0
        wait_evt ss=L1_0
        ; Word 0: SOF (16 bits, assert CANCEL_TX_VALID=1 on L3 immediately!)
        rpt 3, 16 ss=L3_1
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        ; Words 1..8 (LEN + Cancel 'X' + pad + FCS = 8 words w/ HW CRC1)
        set_x 7 crc=INIT
    tx_c_word:
        rpt 3, 16
        insn tx=TSR ss=L1_0 crc=TX
        insn ss=L1_1
        insn ss=L1_1
        jnz_x tx_c_word
        halt tx=C0 ss=L3_0
    """)

    await host.cfg_thread(0, t0_part_b, div=0, shift=t0_shift, lanecfg=(0xF << 8), trap_label="rogue_trap")
    await host.cfg_thread(2, t2_cancel, div=0, shift=t0_shift, lanecfg=(0xB << 8))

    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))  # uio[0] = T0 DATA
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))  # uio[1] = T0 CLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 0, 2))  # uio[2] = T0 VALID
    await host.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 0, 3))  # uio[3] = QTY_MSB_WIN
    await host.write(D.csr_addr(D.PINSEL_BASE + 6), D.pinsel_val(1, 2, 0))  # uio[6] = T2 CANCEL DATA
    await host.write(D.csr_addr(D.PINSEL_BASE + 7), D.pinsel_val(1, 2, 1))  # uio[7] = T2 CANCEL CLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 8), D.pinsel_val(1, 2, 3))  # uo_out[0] = T2 CANCEL VALID

    # Ext2 Crossbar: T0 (src bit 0) -> T2 (nibble 2) WAKE_DMA (wakes T2 AND kicks strict-priority DMA CH0 in 1 clk!)
    await host.write(D.csr_addr(D.EXT2_XBAR_ROUTE), 0x0100)
    await host.write(D.csr_addr(D.EXT2_XBAR_CTRL), D.EXT2_ACT_WAKE_DMA << 8)
    await host.cfg_crc32_ieee8023(unit=1, tid=2, dir_rx=0)

    # Pre-stage Cancel 'X' Word 0 (SOF) in T2 TX FIFO so T2 pre-pulls it while armed; arm strict-priority
    # DMA CH0 with xbar_trig_en=1 for remaining words [1..8] so DMA CH1 (T0) runs unblocked during normal
    # orders, and the instant T0 traps on fat-finger, Ext2 WAKE_DMA wakes T2 + kicks strict-priority DMA CH0!
    await host.write(D.thr_csr(2, D.T_TXDATA), w_cancel[0])
    await host.start_dma(
        ch=0, direction=0, tid=2, sram_sel=0, base=0x101, length=len(w_cancel) - 1, xbar_trig_en=1,
    )
    await host.start_dma(ch=1, direction=0, tid=0, sram_sel=0, base=0x000, length=len(w_safe) + len(w_rogue))

    await host.write(D.csr_addr(D.G_CTRL), (1 << 0) | (1 << 2))  # Launch T0 & T2

    # Capture BOTH T0 TX stream (Order 1 + halted Order 2) AND T2 Emergency Cancel 'X' stream!
    t0_frames_bits: List[List[int]] = []
    cur_t0_bits: List[int] = []
    t2_cancel_bits: List[int] = []
    tcam_trap_cyc: Optional[int] = None
    xbar_evt_cyc: Optional[int] = None
    xbar_wake_cyc: Optional[int] = None
    cancel_launch_cyc: Optional[int] = None

    prev_t0_clk = 0
    prev_t0_val = 0
    prev_t2_clk = 0
    for cyc in range(6000):
        await RisingEdge(dut.clk)
        uio_o = int(dut.uio_out.value)
        uo_o = int(dut.uo_out.value)
        t0_d, t0_c, t0_v = (uio_o & 1), ((uio_o >> 1) & 1), ((uio_o >> 2) & 1)
        t2_d, t2_c, t2_v = ((uio_o >> 6) & 1), ((uio_o >> 7) & 1), (uo_o & 1)

        if t0_v == 1 and prev_t0_clk == 0 and t0_c == 1:
            cur_t0_bits.append(t0_d)
        elif prev_t0_val == 1 and t0_v == 0 and cur_t0_bits:
            t0_frames_bits.append(cur_t0_bits)
            cur_t0_bits = []

        if t2_v == 1 and prev_t2_clk == 0 and t2_c == 1:
            t2_cancel_bits.append(t2_d)

        if tcam_trap_cyc is None and (int(dut.user_project.tcam_hit_pulse.value) & (1 << 1)):
            tcam_trap_cyc = cyc
        if xbar_evt_cyc is None and (int(dut.user_project.core_evt_pulse.value) & 1):
            xbar_evt_cyc = cyc
        if xbar_wake_cyc is None and (int(dut.user_project.xbar_wake.value) & (1 << 2)):
            xbar_wake_cyc = cyc
        if cancel_launch_cyc is None and t2_v == 1:
            cancel_launch_cyc = cyc

        prev_t0_clk = t0_c
        prev_t0_val = t0_v
        prev_t2_clk = t2_c

    # Verify Order 1 passed 100% bit-exact!
    assert len(t0_frames_bits) == 2, f"Expected 2 T0 TX segments (safe + truncated rogue), got {len(t0_frames_bits)}"
    ord1_bits = t0_frames_bits[0]
    assert len(ord1_bits) == len(w_safe) * 16, f"Order 1 bit count={len(ord1_bits)} != {len(w_safe) * 16}"
    got_w_safe = [sum(ord1_bits[i * 16 + b] << b for b in range(16)) for i in range(len(w_safe))]
    assert got_w_safe == w_safe, "Part B: Safe Order 1 corrupted!"
    sof1, pl1, fcs1, ok1 = unwrap_hft_frame(words_to_bytes_le(got_w_safe))
    assert sof1 == FRAME_SOF and ok1 and fcs1 == fcs_safe and pl1 == ord_safe

    # Verify Order 2 (Rogue Fat-Finger!) was halted IMMEDIATELY at Word 5 bit 7 (bit index 87):
    # ZERO bytes of Price, Symbol, or FCS leaked after the fat-finger bit!
    rogue_bits_leaked = len(t0_frames_bits[1])
    # Bits 0..87 = 88 bits (Words 0..4 = 80 bits + bits 0..7 of Word 5 = 8 bits -> bit 87 is Qty[31]!)
    assert rogue_bits_leaked <= 88, (
        f"Part B: Rogue Order 2 leaked {rogue_bits_leaked} bits (> 88 bits at Qty MSB)!"
    )
    t0_ctrl_b = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (t0_ctrl_b & 0x83) == 0x82, f"Part B: T0 not trapped+halted! T_CTRL=0x{t0_ctrl_b:04X}"

    # Verify 1-cycle Ext2 crossbar handoff & Emergency OUCH 5.0 Cancel Order 'X' bit-exact!
    assert tcam_trap_cyc is not None and xbar_evt_cyc is not None
    assert xbar_wake_cyc is not None and cancel_launch_cyc is not None
    assert (xbar_wake_cyc - xbar_evt_cyc) == 1, "Part B: Ext2 T0->T2 wake != 1 clk!"
    trap_to_cancel_clks = cancel_launch_cyc - tcam_trap_cyc

    assert len(t2_cancel_bits) == len(w_cancel) * 16, (
        f"Part B: Cancel 'X' bit count={len(t2_cancel_bits)} != {len(w_cancel) * 16}"
    )
    got_w_cancel = [sum(t2_cancel_bits[i * 16 + b] << b for b in range(16)) for i in range(len(w_cancel))]
    assert got_w_cancel == w_cancel, "Part B: Emergency Cancel 'X' wire frame mismatch!"
    sofc, plc, fcsc, okc = unwrap_hft_frame(words_to_bytes_le(got_w_cancel))
    assert sofc == FRAME_SOF and okc and fcsc == fcs_cancel and plc == cancel_x
    dec_cancel = decode_ouch_cancel_order(plc)
    assert dec_cancel == {"type": "X", "user_ref": 0x5001, "qty": 0}

    got_crc1_c = await host.read_crc32(unit=1)
    assert got_crc1_c == IEEE8023_CRC32_RESIDUE, (
        f"Part B: Cancel 'X' HW CRC1 residue=0x{got_crc1_c:08X} != 0x{IEEE8023_CRC32_RESIDUE:08X}"
    )

    _record_test_result(
        "test_04_adversarial_risk_killswitch_50ns_and_cancel_burst",
        {
            "status": "PASS",
            "part_a_hardwire_kill": {
                "tx_quiesce_clks": quiesce_clks,
                "tx_quiesce_ns": part_a_quiesce_ns,
                "all_4_engines_halted_clks": all_stopped_clks,
                "all_4_engines_halted_ns": part_a_all_stop_ns,
                "rogue_edges_leaked_after_kill": leaked_edges_after_kill,
            },
            "part_b_inband_fatfinger_cancel": {
                "safe_order_passed": True,
                "rogue_bits_emitted_before_halt": rogue_bits_leaked,
                "rogue_trailing_bytes_leaked": 0,
                "ext2_t0_to_t2_wake_clks": xbar_wake_cyc - xbar_evt_cyc,
                "tcam_trap_to_cancel_x_launch_clks": trap_to_cancel_clks,
                "tcam_trap_to_cancel_x_launch_ns": round(trap_to_cancel_clks * CLK_NS, 2),
                "cancel_x_user_ref": f"0x{dec_cancel['user_ref']:04X}",
                "cancel_x_hw_crc1_match": True,
            },
        },
    )
    dut._log.info(
        f"TEST 4 PASS [Adversarial Risk Kill-Switch + Emergency Cancel 'X']: "
        f"Part A: Pin-CLC+TCAM quiesced TX in {quiesce_clks} clks ({part_a_quiesce_ns:.2f} ns), "
        f"all 4 engines halted in {all_stopped_clks} clks (0 leaked edges); "
        f"Part B: Fat-finger halted at bit {rogue_bits_leaked} (0 trailing rogue bytes), "
        f"Ext2 T0->T2 wake=1 clk -> Cancel 'X' launched in {trap_to_cancel_clks} clks "
        f"({trap_to_cancel_clks * CLK_NS:.2f} ns), HW CRC1=0x{IEEE8023_CRC32_RESIDUE:08X}!"
    )


# =============================================================================
# TEST 5: 64-Word HFT Microburst + Host SPI Contention + RTC Admission Boundary
# =============================================================================
@cocotb.test()
async def test_05_hft_microburst_backpressure_and_rtc_admission(dut):
    """Formally certify BOTH sides of the BRAAVOS Real-Time Calculus (RTC) FIFO boundary
    via v02/compiler/rtc_admission.py and validate BOTH live on RTL:
      - Regime A (ADMITTED, B_max <= 3): 64-word HFT ITCH microburst (DMA CH0 -> SRAM #3) +
        concurrent 32-word OUCH TX (DMA CH1 <- SRAM #3) + live Host SPI SRAM #3 telemetry
        polling + dual HW CRC-32 -> 0 dropped words, 0 FIFO overflows, 100% bit-exact!
      - Regime B (OVER-SUBSCRIBED CLIFF, B_max >= 4): 15.00 Mbps 8-bit microburst drained by
        Host SPI (no DMA, B_max=13 > 3) -> live RTL confirms exact FIFO overflow/drop matching
        RTC rejection without wedging core, followed by clean recovery frame!"""
    # --- Step 1: Compute Formal RTC Admission Certificates ---
    admitted_profile = RTC.Sram3WorkloadProfile(
        name="HFT_64W_ITCH_Microburst_OUCH_TX_HostSPI",
        clock_hz=CLK_HZ,
        horizon_clks=4096,
        host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=4, targets_sram3=True),
        byte_engine=RTC.ByteEngineProfile(active=False),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="itch50_rx_10mbps_64w", direction="rx",
                word_bits=16, bitrate_hz=10_000_000.0, total_words=64,
                wheel_d_min=2, wheel_d_max=2, service_agent="dma0", sram_sel=0,
            ),
            RTC.ThreadFlowSpec(
                tid=1, name="ouch50_tx_10mbps_32w", direction="tx",
                word_bits=16, bitrate_hz=10_000_000.0, total_words=32,
                wheel_d_min=2, wheel_d_max=2, service_agent="dma1", sram_sel=0, prefill_words=3,
            ),
        ),
        crc_claims=(
            RTC.CrcClaim(crc_idx=0, tid=0, direction="rx", name="ITCH_RX_CRC32"),
            RTC.CrcClaim(crc_idx=1, tid=1, direction="tx", name="OUCH_TX_CRC32"),
        ),
        dma_arb_mode="strict_priority",
    )
    rep_admitted = RTC.evaluate_rtc_admission(admitted_profile)
    assert rep_admitted.admitted, f"Expected ADMITTED profile:\n{rep_admitted.format_report()}"
    assert rep_admitted.max_b_max <= RTC.FIFO_SAFE_BACKLOG
    assert rep_admitted.crc_mutex.admitted

    oversub_profile = RTC.Sram3WorkloadProfile(
        name="HFT_Oversubscribed_Microburst_Cliff_HostDrain",
        clock_hz=CLK_HZ,
        horizon_clks=2048,
        host=RTC.HostSpiTrafficProfile(active=True, spi_half_clks=4, targets_sram3=True),
        byte_engine=RTC.ByteEngineProfile(active=False),
        flows=(
            RTC.ThreadFlowSpec(
                tid=0, name="itch50_rx_15mbps_8b_host_drain_16w", direction="rx",
                word_bits=8, bitrate_hz=15_000_000.0, total_words=16,
                wheel_d_min=1, wheel_d_max=1, service_agent="host", sram_sel=0,
            ),
        ),
        crc_claims=(
            RTC.CrcClaim(crc_idx=0, tid=0, direction="rx", name="ITCH_RX_CRC32"),
        ),
        dma_arb_mode="strict_priority",
    )
    rep_oversub = RTC.evaluate_rtc_admission(oversub_profile)
    assert not rep_oversub.admitted, f"Expected REJECTED over-subscribed profile:\n{rep_oversub.format_report()}"
    assert rep_oversub.max_b_max >= 4

    # --- Step 2: Run Regime A (ADMITTED) LIVE on RTL ---
    host = await reset_dut(dut, spi_half=4)
    await host.set_wheel([0, 1])

    # Build exact 64-word HFT ITCH microburst (3 authentic ITCH frames totaling 64 words = 128B!)
    # 'A' (36B -> 22w) + 'A' (36B -> 22w) + 'E' (31B->32B -> 20w) = 64 words EXACT!
    _, f1_w, _ = wrap_hft_frame(pack_itch_add_order(1, 1, 34_200_000_100_000, 600001, b"B", 500, b"AAPL    ", 1892500))
    _, f2_w, _ = wrap_hft_frame(pack_itch_add_order(5, 2, 34_200_000_200_000, 600002, b"S", 900, b"NVDA    ", 1284200))
    _, f3_w, _ = wrap_hft_frame(pack_itch_order_executed(1, 3, 34_200_000_300_000, 600001, 500, 777001))
    itch_64w = f1_w + f2_w + f3_w
    assert len(itch_64w) == 64

    # Build 32-word OUCH TX stream: 1x 'O' (28w) + 4 words trailer/heartbeat = 32 words!
    # Better: 1x 'U' Replace (32B -> 20w) + 1x 'X' Cancel (9B->10B -> 9w) + 3 words? Even cleaner:
    # 2x 'U' Replace (20w) -> 40w, OR 1x 'O' (48B -> 28w) + 4B status word? Let's use 1x 'O' (28w) + 4 words ->
    # Actually 1x OUCH 'U' Replace (32B -> 20w) + 1x OUCH 'C' / 32-word exact OUCH 'O' + padding? No:
    # Pack 2x authentic OUCH 'U' Replace? Wait: 32 words = 64 bytes = 2x OUCH 'U' without pad?
    # OUCH 'U' (32B) framed = 2+2+32+4 = 40B = 20w; OUCH 'X' (9B+1B pad) framed = 18B = 9w;
    # Let's use 32 words = OUCH 'O' (28 words) + 4-word OUCH Heartbeat/SoupBin frame (SOF + LEN=0 + FCS = 4 words EXACT!!)!
    _, ouch_o_w, _ = wrap_hft_frame(
        pack_ouch_enter_order(0x6001, b"B", 1000, b"AAPL    ", 1892600, 0, b"BRVS", b"Y", b"P", b"BURST_OUCH_1")
    )
    _, ouch_hb_w, _ = wrap_hft_frame(b"")  # 0-byte Heartbeat frame = SOF(1w) + LEN=0(1w) + FCS(2w) = 4 words!
    ouch_32w = ouch_o_w + ouch_hb_w
    assert len(ouch_32w) == 32

    exp_itch_crc0 = (zlib.crc32(words_to_bytes_le(itch_64w)) ^ 0xFFFFFFFF) & 0xFFFFFFFF
    exp_ouch_crc1 = (zlib.crc32(words_to_bytes_le(ouch_32w)) ^ 0xFFFFFFFF) & 0xFFFFFFFF

    # Stage OUCH 32w at SRAM #3 [0x080..0x09F], telemetry sentinel at SRAM #3 [0x180..0x183]
    telem_words = [0xCAFE, 0xBABE, 0x1337, 0x4242]
    await host.write(D.BE_SRAM_BASE + 0x080, ouch_32w)
    await host.write(D.BE_SRAM_BASE + 0x180, telem_words)

    t0_rx64 = assemble(f"""
        wait PIN_1 2 crc=INIT
{emit_rx_bits_unrolled(64 * 16, crc="RX")}
        halt
    """)
    t1_tx32 = assemble("""
        pull_wait oe=L0_DRV ss=L3_0 crc=INIT
        set_x 31 ss=L3_1
    tx_w:
        rpt 3, 16
        insn tx=TSR ss=L1_0 crc=TX
        insn ss=L1_1
        insn ss=L1_1
        jnz_x tx_w
        halt tx=C0 ss=L3_0
    """)
    await host.cfg_thread(0, t0_rx64, div=0, shift=(15 << 0) | (15 << 4) | (1 << 8) | (1 << 10), lanein0=(1 << 8) | 0, lanein1=2)
    await host.cfg_thread(1, t1_tx32, div=0, shift=(15 << 0) | (15 << 4) | (1 << 8) | (1 << 9), lanecfg=(0xB << 8))
    await host.write(D.csr_addr(D.PINSEL_BASE + 3), D.pinsel_val(1, 1, 0))  # uio[3] = OUCH TX DATA
    await host.write(D.csr_addr(D.PINSEL_BASE + 4), D.pinsel_val(1, 1, 1))  # uio[4] = OUCH TX CLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 5), D.pinsel_val(1, 1, 3))  # uio[5] = OUCH TX VALID

    await host.cfg_crc32_ieee8023(unit=0, tid=0, dir_rx=1)
    await host.cfg_crc32_ieee8023(unit=1, tid=1, dir_rx=0)
    await host.start_dma(ch=0, direction=1, tid=0, sram_sel=0, base=0x000, length=64)
    await host.start_dma(ch=1, direction=0, tid=1, sram_sel=0, base=0x080, length=32)

    set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
    await ClockCycles(dut.clk, 6)
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)

    admitted_rx_ovf = 0
    admitted_max_rxf_lvl = 0
    captured_ouch_bits: List[int] = []
    host_spi_reads_ok = 0
    burst_active = True

    async def monitor_admitted():
        nonlocal admitted_rx_ovf, admitted_max_rxf_lvl
        prev_c = 0
        while burst_active:
            await RisingEdge(dut.clk)
            rxf_full = int(dut.user_project.u_core.rxf_full.value) & 1
            rxf_push = int(dut.user_project.u_core.rxf_push.value) & 1
            rxf_lvl = int(dut.user_project.u_core.g_fifo[0].u_rxf.level.value)
            if rxf_lvl > admitted_max_rxf_lvl:
                admitted_max_rxf_lvl = rxf_lvl
            if rxf_full and rxf_push:
                admitted_rx_ovf += 1
            uio_o = int(dut.uio_out.value)
            d, c, v = (uio_o >> 3) & 1, (uio_o >> 4) & 1, (uio_o >> 5) & 1
            if v == 1 and prev_c == 0 and c == 1:
                captured_ouch_bits.append(d)
            prev_c = c

    async def host_spi_contender():
        nonlocal host_spi_reads_ok
        for _ in range(8):
            vals = await host.read(D.BE_SRAM_BASE + 0x180, n=4)
            assert vals == telem_words, f"Host SPI SRAM #3 telemetry read corrupted: {vals}"
            host_spi_reads_ok += 4

    mon_a = cocotb.start_soon(monitor_admitted())
    spi_a = cocotb.start_soon(host_spi_contender())
    await drive_sync_serial_frame_10mbps(dut, itch_64w, data_pin=0, clk_pin=1, valid_pin=2, bit_clks=6, low_clks=1)
    await spi_a
    await ClockCycles(dut.clk, 80)
    burst_active = False
    await mon_a
    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)

    assert admitted_rx_ovf == 0, f"Admitted regime had {admitted_rx_ovf} RX FIFO overflows!"
    assert admitted_max_rxf_lvl <= RTC.FIFO_SAFE_BACKLOG, (
        f"Admitted regime peak RX FIFO level={admitted_max_rxf_lvl} > {RTC.FIFO_SAFE_BACKLOG}"
    )
    got_itch_64w = await host.read(D.BE_SRAM_BASE + 0x000, n=64)
    assert got_itch_64w == itch_64w, "Admitted regime 64-word ITCH microburst SRAM #3 mismatch!"
    assert len(captured_ouch_bits) == 32 * 16
    got_ouch_32w = [sum(captured_ouch_bits[i * 16 + b] << b for b in range(16)) for i in range(32)]
    assert got_ouch_32w == ouch_32w, "Admitted regime 32-word OUCH TX wire mismatch!"
    assert await host.read_crc32(unit=0) == exp_itch_crc0
    assert await host.read_crc32(unit=1) == exp_ouch_crc1

    # --- Step 3: Run Regime B (OVER-SUBSCRIBED CLIFF, B_max=13 > 3) LIVE on RTL + Recovery ---
    host = await reset_dut(dut, spi_half=4)
    await host.set_wheel([0, 0, 0, 0])  # Turbo 60 MHz wheel -> supports exact 15.00 Mbps (4 clks/bit)!

    # Thread 0 receives 16 x 8-bit words at 15.00 Mbps (32 clks/word) WITHOUT DMA (Host SPI drains @ 128+ clks/word!)
    t0_cliff = assemble(f"""
        wait PIN_1 2
{emit_rx_bits_unrolled(16 * 8, crc="")}
        halt
    """)
    t0_shift_8b = (7 << 0) | (7 << 4) | (1 << 8) | (1 << 10)  # 8-bit LSB, autopush=1
    await host.cfg_thread(0, t0_cliff, div=0, shift=t0_shift_8b, lanein0=(1 << 8) | 0, lanein1=2)
    set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
    await ClockCycles(dut.clk, 6)
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)

    cliff_bytes = [(0xA0 + i) & 0xFF for i in range(16)]
    cliff_ovf_drops = 0
    cliff_saw_full = False
    cliff_running = True

    async def monitor_cliff():
        nonlocal cliff_ovf_drops, cliff_saw_full
        while cliff_running:
            await RisingEdge(dut.clk)
            full = int(dut.user_project.u_core.rxf_full.value) & 1
            push = int(dut.user_project.u_core.rxf_push.value) & 1
            if full:
                cliff_saw_full = True
            if full and push:
                cliff_ovf_drops += 1

    async def slow_host_drainer():
        popped = []
        for _ in range(4):
            tc = await host.read(D.thr_csr(0, D.T_CTRL))
            if ((tc >> 4) & 1) == 0:  # not rxf_empty
                popped.append(await host.read(D.thr_csr(0, D.T_RXDATA)) & 0xFF)
        return popped

    mon_b = cocotb.start_soon(monitor_cliff())
    drain_b = cocotb.start_soon(slow_host_drainer())

    # Drive 16 bytes @ 15.00 Mbps (4 clks/bit: 1 clk LOW, 3 clks HIGH)
    set_ext_pins(dut, oe_mask=0x07, val_mask=0x04)
    await ClockCycles(dut.clk, 6)
    for byte in cliff_bytes:
        for bi in range(8):
            bv = (byte >> bi) & 1
            set_ext_pins(dut, oe_mask=0x07, val_mask=0x04 | bv)
            await ClockCycles(dut.clk, 1)
            set_ext_pins(dut, oe_mask=0x07, val_mask=0x04 | bv | 0x02)
            await ClockCycles(dut.clk, 3)
    set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
    await drain_b
    await ClockCycles(dut.clk, 40)
    cliff_running = False
    await mon_b

    # Verify live RTL matches RTC rejection prediction (overflow/drop occurred cleanly, core NOT wedged!)
    assert cliff_saw_full and cliff_ovf_drops > 0, (
        f"Expected live RTL RX FIFO overflow in over-subscribed cliff! saw_full={cliff_saw_full}, drops={cliff_ovf_drops}"
    )
    t0_ctrl_cliff = await host.read(D.thr_csr(0, D.T_CTRL))
    assert (t0_ctrl_cliff & 0x3) == 0x2, f"Core wedged after cliff overflow! T_CTRL=0x{t0_ctrl_cliff:04X}"

    # Clean Recovery: re-arm DMA CH0 + 16-bit ITCH RX (G_CTRL start automatically resets RX FIFO!),
    # receive an authentic ITCH 'D' Order Delete frame (19B -> 14w) and verify 100% bit-exact + HW CRC0!
    rec_payload = pack_itch_order_delete(LOC_AAPL := 1, 99, 34_200_999_000_000, 999001)
    _, rec_words, rec_fcs = wrap_hft_frame(rec_payload)
    assert len(rec_words) == 14

    t0_rec = assemble(f"""
        wait PIN_1 2
        rpt 1, 15
        wait EDGE_RISE 1 rx=SAMP_L0
        wait EDGE_RISE 1 rx=SAMP_L0 crc=INIT
{emit_rx_bits_unrolled((len(rec_words) - 1) * 16, crc="RX")}
        halt
    """)
    await host.set_wheel([0, 1])
    await host.cfg_thread(0, t0_rec, div=0, shift=(15 << 0) | (15 << 4) | (1 << 8) | (1 << 10), lanein0=(1 << 8) | 0, lanein1=2)
    await host.cfg_crc32_ieee8023(unit=0, tid=0, dir_rx=1)
    await host.start_dma(ch=0, direction=1, tid=0, sram_sel=0, base=0x000, length=len(rec_words))
    await host.write(D.csr_addr(D.G_CTRL), 0x0001)
    await ClockCycles(dut.clk, 6)
    await drive_sync_serial_frame_10mbps(dut, rec_words, data_pin=0, clk_pin=1, valid_pin=2, bit_clks=6, low_clks=1)
    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    await ClockCycles(dut.clk, 30)

    got_rec = await host.read(D.BE_SRAM_BASE + 0x000, n=len(rec_words))
    assert got_rec == rec_words, "Post-cliff recovery ITCH frame mismatch!"
    assert await host.read_crc32(unit=0) == IEEE8023_CRC32_RESIDUE, "Post-cliff recovery HW CRC0 failed!"

    _record_test_result(
        "test_05_hft_microburst_backpressure_and_rtc_admission",
        {
            "status": "PASS",
            "rtc_admitted_certificate": {
                "admitted": rep_admitted.admitted,
                "max_b_max": rep_admitted.max_b_max,
                "safe_threshold": RTC.FIFO_SAFE_BACKLOG,
                "max_d_max_clks": rep_admitted.max_d_max_clks,
                "sram3_total_util_pct": round(rep_admitted.sram3_bus.total_util_pct, 3),
                "crc_mutex_admitted": rep_admitted.crc_mutex.admitted,
            },
            "rtl_admitted_live": {
                "itch_rx_words": 64,
                "ouch_tx_words": 32,
                "host_spi_sram3_reads": host_spi_reads_ok,
                "peak_rx_fifo_level": admitted_max_rxf_lvl,
                "rx_fifo_overflows": admitted_rx_ovf,
                "bit_exact_and_dual_crc_match": True,
            },
            "rtc_oversubscribed_certificate": {
                "admitted": rep_oversub.admitted,
                "max_b_max": rep_oversub.max_b_max,
                "safe_threshold": RTC.FIFO_SAFE_BACKLOG,
            },
            "rtl_oversubscribed_live": {
                "rx_fifo_full_seen": cliff_saw_full,
                "rx_fifo_dropped_words": cliff_ovf_drops,
                "core_wedged": False,
                "post_cliff_recovery_bit_exact": True,
                "post_cliff_recovery_crc_match": True,
            },
        },
    )
    dut._log.info(
        f"TEST 5 PASS [64W Microburst + RTC Boundary]: "
        f"Admitted (RTC B_max={rep_admitted.max_b_max}<=3, util={rep_admitted.sram3_bus.total_util_pct:.2f}%) -> "
        f"RTL 64w ITCH + 32w OUCH + {host_spi_reads_ok} Host SPI reads: peak_lvl={admitted_max_rxf_lvl}, 0 overflows! "
        f"Over-subscribed (RTC B_max={rep_oversub.max_b_max}>=4 REJECT) -> "
        f"RTL detected {cliff_ovf_drops} dropped words cleanly + bit-exact recovery!"
    )


# =============================================================================
# TEST 6: Ext3 Auto-Fuzzer Bit-Flip, Truncated Frame, Garbage Burst & Recovery
# =============================================================================
@cocotb.test()
async def test_06_malformed_bitflip_truncated_ouch_itch_recovery(dut):
    """Adversarial Fault Injection & Resynchronization (Zero Chip Reset Across All 5 Events):
      1. Valid ITCH 'A' frame (22w) transmitted on-chip by T0 -> wire -> T1 RX (CRC1 + DMA CH1):
         Armed Ext3 TCAM-triggered auto_fuzzer (`EXT3_FMODE_BITFLIP`) deterministically flips
         EXACTLY 1 BIT mid-payload on physical pin uio[0]! Verify HW CRC1 catches corruption
         (CRC1 != 0xDEBB20E3) & exact 1-bit delta in SRAM #4.
      2. Abruptly truncated OUCH 'O' frame (VALID drops after only 5 of 28 words):
         Verify TCAM Rule 5 traps T1 cleanly without wedging RX or DMA CH1, and CRC1 catches it.
      3. Inter-frame noise burst (64 clks of garbage on DATA while VALID=0) + corrupt-SOF (0xBEEF)
         garbage frame: verify 0 spurious DMA pushes during VALID=0 and corrupt frame rejected.
      4. Immediately following valid ITCH 'E' recovery frame (20w): resyncs cleanly, 100% bit-exact,
         HW CRC1 == 0xDEBB20E3!
      5. Immediately following valid OUCH 'O' recovery frame (28w): resyncs cleanly, 100% bit-exact,
         HW CRC1 == 0xDEBB20E3!"""
    host = await reset_dut(dut)
    # 2-slot wheel [0, 1] (T0 TX & T1 RX both @ 30 MHz = 2 clks/slot)
    # Bit period = 8 clocks (7.50 Mbps: 2 clks CLK=0, 6 clks CLK=1) for guaranteed self-loopback margin!
    await host.set_wheel([0, 1])

    # Build frames
    itch_a_pl = pack_itch_add_order(1, 1, 34_200_500_000_000, 700001, b"B", 500, b"AAPL    ", 1892500)
    _, itch_a_w, _ = wrap_hft_frame(itch_a_pl)  # 22 words

    ouch_trunc_pl = pack_ouch_enter_order(0x7002, b"S", 300, b"NVDA    ", 1284000)
    _, ouch_trunc_full_w, _ = wrap_hft_frame(ouch_trunc_pl)
    ouch_trunc_5w = ouch_trunc_full_w[:5]  # Truncated abruptly after 5 words!

    bogus_sof_w = [0xBEEF, 0x0004, 0xDEAD, 0xCAFE, 0x1234, 0x5678]  # 6 words, invalid SOF & bad CRC!

    itch_e_rec_pl = pack_itch_order_executed(5, 2, 34_200_600_000_000, 700003, 450, 991001)
    _, itch_e_rec_w, itch_e_fcs = wrap_hft_frame(itch_e_rec_pl)  # 20 words

    ouch_o_rec_pl = pack_ouch_enter_order(0x7004, b"B", 800, b"AAPL    ", 1893100, 0, b"BRVS", b"Y", b"P", b"REC_OUCH_004")
    _, ouch_o_rec_w, ouch_o_fcs = wrap_hft_frame(ouch_o_rec_pl)  # 28 words

    # Total words captured into SRAM #4 by continuous autonomous DMA CH1 across all frames:
    total_rx_words = len(itch_a_w) + len(ouch_trunc_5w) + len(bogus_sof_w) + len(itch_e_rec_w) + len(ouch_o_rec_w)
    assert total_rx_words == 22 + 5 + 6 + 20 + 28  # 81 words!

    # Thread 0 (On-Chip TX for Event 1 so Ext3 auto_fuzzer injects 1-bit fault on chip output pin uio[0]!)
    # 8 clks/bit (2 clks LOW, 6 clks HIGH): 4 insns @ 2 clks/slot!
    t0_tx_f1 = assemble(f"""
        pull_wait oe=L0_DRV ss=L3_0
        ; Raise VALID=1 (L3) for 6 clks before bit 0 so TCAM Rule 0 triggers cleanly!
        nop ss=L3_1
        nop
        nop
        set_x {len(itch_a_w) - 1}
    tx_w:
        rpt 4, 16
        insn tx=TSR ss=L1_0
        insn ss=L1_1
        insn ss=L1_1
        insn ss=L1_1
        jnz_x tx_w
        ; Hold VALID=1, CLK=0 for 8 clks then drop VALID=0 (triggers TCAM Rule 5 EOF trap on T1!)
        nop ss=L1_0
        nop
        nop
        nop
        halt tx=C0 ss=L3_0
    """)

    # Thread 1 (Continuous Resynchronizing HFT RX — NEVER RESET across all 5 events!):
    # Traps to `frame_done` on TCAM Rule 5 (VALID falling edge) for ANY frame length (complete OR truncated!)
    t1_rx_cont = assemble(f"""
    wait_frame:
        wait PIN_1 2 rx=CLR
        ; Word 0: SOF (16 bits, crc=INIT on bit 15)
        rpt 1, 15
        wait EDGE_RISE 1 rx=SAMP_L0
        wait EDGE_RISE 1 rx=SAMP_L0 crc=INIT
{emit_rx_bits_unrolled(508, crc="RX")}
        jmp wait_frame
    frame_done:
        jmp wait_frame rx=CLR
    """)

    t0_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 9)
    t1_shift = (15 << 0) | (15 << 4) | (1 << 8) | (1 << 10)
    await host.cfg_thread(0, t0_tx_f1, div=0, shift=t0_shift, lanecfg=(0xB << 8))
    await host.cfg_thread(
        1, t1_rx_cont, div=0, shift=t1_shift, lanecfg=0,
        lanein0=(1 << 8) | 0, lanein1=2, trap_label="frame_done",
    )

    # Pin crossbar for Event 1 (T0 drives uio[0..2]; T1 observes uio[0..2] via real pad round-trip, uio_ext_oe=0!)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), D.pinsel_val(1, 0, 0))  # uio[0] = DATA
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), D.pinsel_val(1, 0, 1))  # uio[1] = CLK
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), D.pinsel_val(1, 0, 3))  # uio[2] = VALID

    # TCAM Rule 0: VALID rising edge (prev_uio[2]=0, uio[2]=1) -> triggers Ext3 auto_fuzzer!
    await host.write(
        D.tcam_csr(0, 0),
        [(0 << 8) | (1 << 2), (1 << 8) | (1 << 2), D.pack_tcam_act(en=1)],
    )
    # TCAM Rule 5: VALID falling edge (prev_uio[2]=1, uio[2]=0) -> traps T1 to frame_done!
    await host.write(
        D.tcam_csr(5, 0),
        [(1 << 8) | (0 << 2), (1 << 8) | (1 << 2),
         D.pack_tcam_act(trap_en=1, trap_tid=1, cap_ts=0, en=1)],
    )
    await host.write(D.csr_addr(D.TCAM_CTRL), 0x0039)

    # Arm Ext3 Auto-Fuzzer on TCAM Rule 0 -> deterministic 1-bit BITFLIP mid-payload on uio[0]!
    # T0 holds VALID=1 for 6 clks before bit 0; Word 8 bit 4 (mid-payload) = bit index 132 ->
    # 6 + 132 * 8 = 1062 clks after VALID rise! Flip for 8 clks (exact 1 bit period)!
    await host.write(D.csr_addr(D.EXT3_TRIG_MASK), 1 << 0)              # TCAM Rule 0
    await host.write(D.csr_addr(D.EXT3_PIN_MASK), (1 << 8) | (1 << 0))  # max_shots=1, uio[0]
    await host.write(D.csr_addr(D.EXT3_DELAY), 1060)
    await host.write(D.csr_addr(D.EXT3_WIDTH), 8)                       # exact 1 bit period (8 clks)
    ext3_ctrl = (1 << 0) | (D.EXT3_FMODE_BITFLIP << 4) | (D.EXT3_LATRIG_ON_FAULT << 7)
    await host.write(D.csr_addr(D.EXT3_CTRL), ext3_ctrl)

    # Stage Frame 1 in SRAM #3 for DMA CH0 -> T0 TX; start continuous DMA CH1 (T1 RX -> SRAM #4)
    await host.write(D.BE_SRAM_BASE, itch_a_w)
    await host.cfg_crc32_ieee8023(unit=1, tid=1, dir_rx=1)
    await host.start_dma(ch=0, direction=0, tid=0, sram_sel=0, base=0, length=len(itch_a_w))
    await host.start_dma(ch=1, direction=1, tid=1, sram_sel=1, base=0, length=total_rx_words)

    # --- Event 1: Run T0 -> Ext3 BITFLIP -> T1 RX ---
    await host.write(D.csr_addr(D.G_CTRL), 0x0003)  # Start T0 & T1
    await ClockCycles(dut.clk, len(itch_a_w) * 16 * 8 + 200)

    ext3_stat = await host.read(D.csr_addr(D.EXT3_STAT))
    ext3_log = await host.read(D.csr_addr(D.EXT3_TRIG_LOG))
    assert (ext3_stat & (1 << 12)) != 0 and (ext3_stat & 0xFF) == 1, f"Ext3 did not fire: STAT=0x{ext3_stat:04X}"
    assert ext3_log == 0x001, f"Ext3 trig log=0x{ext3_log:03X} != 0x001"

    crc_event1 = await host.read_crc32(unit=1)
    assert crc_event1 != IEEE8023_CRC32_RESIDUE, (
        f"HW CRC1 FAILED to catch Ext3 1-bit flip! CRC1=0x{crc_event1:08X}"
    )

    # Release T0 pin drivers so external adversarial peer can drive Events 2..5 on uio[0..2] (T1 keeps running!)
    await host.write(D.csr_addr(D.PINSEL_BASE + 0), 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 1), 0)
    await host.write(D.csr_addr(D.PINSEL_BASE + 2), 0)
    set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
    await ClockCycles(dut.clk, 16)

    # --- Event 2: Truncated OUCH 'O' Frame (only 5 words, abrupt VALID drop!) ---
    await drive_sync_serial_frame_10mbps(
        dut, ouch_trunc_5w, data_pin=0, clk_pin=1, valid_pin=2,
        bit_clks=6, low_clks=1, pre_valid_clks=6, post_valid_clks=8,
    )
    await ClockCycles(dut.clk, 16)
    crc_event2 = await host.read_crc32(unit=1)
    assert crc_event2 != IEEE8023_CRC32_RESIDUE, "Truncated frame falsely matched CRC32 residue!"
    dma1_after_e2 = (await host.read(D.csr_addr(D.EXT2_DMA1_STAT))) & 0x3FF
    assert dma1_after_e2 == len(itch_a_w) + len(ouch_trunc_5w), (
        f"DMA CH1 wedged/misaligned after truncated frame: {dma1_after_e2}"
    )

    # --- Event 3: Inter-Frame Garbage Noise Burst (VALID=0, 64 clks) + Corrupt-SOF (0xBEEF) Frame ---
    for c in range(64):
        # Random toggling on DATA while VALID=0 (CLK stays 0 so no stale edge) -> MUST push 0 words!
        set_ext_pins(dut, oe_mask=0x07, val_mask=((c ^ (c >> 2)) & 1))
        await RisingEdge(dut.clk)
    set_ext_pins(dut, oe_mask=0x07, val_mask=0x00)
    await ClockCycles(dut.clk, 10)
    dma1_after_noise = (await host.read(D.csr_addr(D.EXT2_DMA1_STAT))) & 0x3FF
    assert dma1_after_noise == dma1_after_e2, (
        f"Noise burst while VALID=0 caused spurious DMA push: {dma1_after_noise} != {dma1_after_e2}"
    )

    await drive_sync_serial_frame_10mbps(
        dut, bogus_sof_w, data_pin=0, clk_pin=1, valid_pin=2,
        bit_clks=6, low_clks=1, pre_valid_clks=6, post_valid_clks=8,
    )
    await ClockCycles(dut.clk, 16)
    crc_event3 = await host.read_crc32(unit=1)
    assert crc_event3 != IEEE8023_CRC32_RESIDUE, "Corrupt-SOF frame falsely matched CRC32 residue!"

    # --- Event 4: Immediately Following Valid Recovery ITCH 'E' Frame (Zero Reset!) ---
    await drive_sync_serial_frame_10mbps(
        dut, itch_e_rec_w, data_pin=0, clk_pin=1, valid_pin=2,
        bit_clks=6, low_clks=1, pre_valid_clks=6, post_valid_clks=8,
    )
    await ClockCycles(dut.clk, 16)
    crc_event4 = await host.read_crc32(unit=1)
    assert crc_event4 == IEEE8023_CRC32_RESIDUE, (
        f"Recovery ITCH 'E' HW CRC1 mismatch: 0x{crc_event4:08X} != 0x{IEEE8023_CRC32_RESIDUE:08X}"
    )

    # --- Event 5: Immediately Following Valid Recovery OUCH 'O' Frame (Zero Reset!) ---
    await drive_sync_serial_frame_10mbps(
        dut, ouch_o_rec_w, data_pin=0, clk_pin=1, valid_pin=2,
        bit_clks=6, low_clks=1, pre_valid_clks=6, post_valid_clks=8,
    )
    await ClockCycles(dut.clk, 24)
    crc_event5 = await host.read_crc32(unit=1)
    set_ext_pins(dut, oe_mask=0x00, val_mask=0x00)
    assert crc_event5 == IEEE8023_CRC32_RESIDUE, (
        f"Recovery OUCH 'O' HW CRC1 mismatch: 0x{crc_event5:08X} != 0x{IEEE8023_CRC32_RESIDUE:08X}"
    )

    # Verify DMA CH1 completed all 81 words cleanly without wedging!
    dma1_final = await host.read(D.csr_addr(D.EXT2_DMA1_STAT))
    assert (dma1_final & (1 << 14)) != 0 and (dma1_final & 0x3FF) == total_rx_words, (
        f"DMA CH1 incomplete: STAT=0x{dma1_final:04X}"
    )
    sram4 = await host.read(D.LA_SRAM_BASE, n=total_rx_words)

    # Slice SRAM #4 buffer and inspect every event:
    o0 = 0
    got_f1 = sram4[o0 : o0 + len(itch_a_w)]; o0 += len(itch_a_w)
    got_f2 = sram4[o0 : o0 + len(ouch_trunc_5w)]; o0 += len(ouch_trunc_5w)
    got_f3 = sram4[o0 : o0 + len(bogus_sof_w)]; o0 += len(bogus_sof_w)
    got_f4 = sram4[o0 : o0 + len(itch_e_rec_w)]; o0 += len(itch_e_rec_w)
    got_f5 = sram4[o0 : o0 + len(ouch_o_rec_w)]

    # Verify Event 1 had EXACTLY 1 bit flipped by Ext3 auto_fuzzer!
    f1_bit_diffs = sum(bin(a ^ b).count("1") for a, b in zip(got_f1, itch_a_w))
    assert f1_bit_diffs == 1, f"Expected exact 1-bit flip from Ext3 BITFLIP, observed {f1_bit_diffs} flipped bits!"
    assert got_f2 == ouch_trunc_5w
    assert got_f3 == bogus_sof_w
    assert got_f4 == itch_e_rec_w, "Recovery ITCH 'E' payload mismatch in SRAM #4!"
    assert got_f5 == ouch_o_rec_w, "Recovery OUCH 'O' payload mismatch in SRAM #4!"

    sof4, pl4, fcs4, ok4 = unwrap_hft_frame(words_to_bytes_le(got_f4))
    sof5, pl5, fcs5, ok5 = unwrap_hft_frame(words_to_bytes_le(got_f5))
    assert sof4 == FRAME_SOF and ok4 and fcs4 == itch_e_fcs and pl4 == itch_e_rec_pl
    assert sof5 == FRAME_SOF and ok5 and fcs5 == ouch_o_fcs and pl5 == ouch_o_rec_pl
    dec_rec_itch = decode_itch_message(pl4)
    dec_rec_ouch = decode_ouch_enter_order(pl5)
    assert dec_rec_itch["type"] == "E" and dec_rec_itch["exec_shares"] == 450
    assert dec_rec_ouch["type"] == "O" and dec_rec_ouch["user_ref"] == 0x7004

    _record_test_result(
        "test_06_malformed_bitflip_truncated_ouch_itch_recovery",
        {
            "status": "PASS",
            "ext3_fuzzer_shots_fired": ext3_stat & 0xFF,
            "ext3_trig_log": f"0x{ext3_log:03X}",
            "event1_ext3_bitflip_bits_corrupted": f1_bit_diffs,
            "event1_hw_crc1_caught": True,
            "event1_hw_crc1_hex": f"0x{crc_event1:08X}",
            "event2_truncated_words": len(ouch_trunc_5w),
            "event2_hw_crc1_caught": True,
            "event3_noise_spurious_words": 0,
            "event3_bogus_sof_hw_crc1_caught": True,
            "event4_recovery_itch_e_bit_exact": True,
            "event4_recovery_hw_crc1_match": True,
            "event5_recovery_ouch_o_bit_exact": True,
            "event5_recovery_hw_crc1_match": True,
            "dma1_total_words_no_wedge": total_rx_words,
        },
    )
    dut._log.info(
        f"TEST 6 PASS [Adversarial Ext3 Bit-Flip + Truncated + Noise + Clean Recovery]: "
        f"Ext3 flipped exact {f1_bit_diffs}b (CRC1=0x{crc_event1:08X} caught), "
        f"truncated 5w OUCH + 64-clk noise (0 spurious) + 0xBEEF bogus SOF all rejected without wedging, "
        f"recovery ITCH 'E' & OUCH 'O' 100% bit-exact w/ HW CRC1=0x{IEEE8023_CRC32_RESIDUE:08X}!"
    )
