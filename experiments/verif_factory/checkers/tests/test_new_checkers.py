"""Unit tests for the new independent wire-level checkers:
UART, CAN 2.0A, USB 1.1 Low-Speed, and 10BASE-T Ethernet Manchester.
"""

import pytest

from checkers.common import run_checker
from checkers.uart import UartChecker, UartConfig
from checkers.can20a import Can20aChecker, Can20aConfig, can20a_encode_frame
from checkers.usb_ls import UsbLsChecker, UsbLsConfig, usb_ls_encode_packet
from checkers.eth10baset import Eth10BaseTChecker, Eth10BaseTConfig, eth10baset_encode


def _uart_trace(data_bytes, bit_cycles=16, parity="none", stop_bits=1):
    trace = [{"tx": 1}] * (bit_cycles * 2)
    for b in data_bytes:
        bits = [0] + [(b >> i) & 1 for i in range(8)]
        if parity != "none":
            ones = sum(bits[1:])
            bits.append((ones & 1) if parity == "even" else (1 - (ones & 1)))
        bits += [1] * stop_bits
        for lvl in bits:
            trace.extend([{"tx": lvl}] * bit_cycles)
        trace.extend([{"tx": 1}] * (bit_cycles // 2))
    return trace


def test_uart_valid_8n1():
    data = [0x55, 0xA3, 0x00, 0xFF]
    c = run_checker(UartChecker(UartConfig(bit_cycles=16, max_edge_jitter=1)), _uart_trace(data, 16))
    assert c.ok, [str(v) for v in c.violations]
    assert [t.data for t in c.transactions] == data


def test_uart_parity_and_framing_errors():
    tr = _uart_trace([0x3C], bit_cycles=16, parity="even")
    c_ok = run_checker(UartChecker(UartConfig(bit_cycles=16, parity="even")), tr)
    assert c_ok.ok

    # Flip parity bit
    tr_bad_p = [dict(x) for x in tr]
    p_start = 16 * 2 + 16 * 9
    for i in range(p_start, p_start + 16):
        tr_bad_p[i]["tx"] ^= 1
    c_p = run_checker(UartChecker(UartConfig(bit_cycles=16, parity="even")), tr_bad_p)
    assert "U3" in c_p.rules_hit()

    # Corrupt stop bit
    tr_bad_s = [dict(x) for x in tr]
    s_start = 16 * 2 + 16 * 10
    for i in range(s_start, s_start + 16):
        tr_bad_s[i]["tx"] = 0
    c_s = run_checker(UartChecker(UartConfig(bit_cycles=16, parity="even")), tr_bad_s)
    assert "U2" in c_s.rules_hit()


def test_can20a_valid_and_short_stuff_bug():
    # Payload with 5-bit runs triggers multiple stuff bits
    bits = can20a_encode_frame(arb_id=0x123, data=bytes([0x00, 0xFF, 0xA5, 0x3C]), ack=0)
    trace = [{"can": 1}] * 32
    for b in bits:
        trace.extend([{"can": b}] * 16)
    trace.extend([{"can": 1}] * 32)

    c = run_checker(Can20aChecker(Can20aConfig(bit_cycles=16, timing_tol=1, require_ack=True)), trace)
    assert c.ok, [str(v) for v in c.violations]
    assert len(c.transactions) == 1
    f = c.transactions[0]
    assert f.arb_id == 0x123
    assert f.data == [0x00, 0xFF, 0xA5, 0x3C]
    assert f.crc_ok and f.ack and f.stuff_bits > 0

    # Inject BRAAVOS v0.1 half-width stuff bit (8 clks instead of 16 clks)
    bad_trace = [{"can": 1}] * 32
    run_v, run_l = -1, 0
    shortened = False
    for b in bits:
        dur = 16
        if not shortened and run_l == 5:
            dur = 8  # half-width stuff bit!
            shortened = True
        bad_trace.extend([{"can": b}] * dur)
        if b == run_v:
            run_l += 1
        else:
            run_v, run_l = b, 1
    bad_trace.extend([{"can": 1}] * 32)
    c_bad = run_checker(Can20aChecker(Can20aConfig(bit_cycles=16, timing_tol=1)), bad_trace)
    assert "C2" in c_bad.rules_hit()


def test_can20a_crc_and_stuff_violation():
    bits = can20a_encode_frame(arb_id=0x3FF, data=bytes([0xFF]), ack=0)
    # Force 6 consecutive 1s inside arbitration ID
    bad_bits = list(bits)
    for i in range(1, 7):
        bad_bits[i] = 1
    trace = [{"can": 1}] * 16 + [{"can": b} for b in bad_bits for _ in range(16)] + [{"can": 1}] * 16
    c = run_checker(Can20aChecker(Can20aConfig(bit_cycles=16)), trace)
    assert "C1" in c.rules_hit()


def test_usb_ls_valid_token_data_handshake_and_faults():
    def to_trace(syms, bc=16):
        tr = [{"dp": 0, "dm": 1}] * (bc * 2)  # idle J
        for dp, dm in syms:
            tr.extend([{"dp": dp, "dm": dm}] * bc)
        tr.extend([{"dp": 0, "dm": 1}] * (bc * 2))
        return tr

    # DATA0 with 0xFF triggers 6-ones bit stuffing!
    syms = usb_ls_encode_packet(0x3, bytes([0xFF, 0x7E, 0xA5]))
    c = run_checker(UsbLsChecker(UsbLsConfig(bit_cycles=16, timing_tol=1)), to_trace(syms))
    assert c.ok, [str(v) for v in c.violations]
    assert len(c.transactions) == 1
    pkt = c.transactions[0]
    assert pkt.pid_name == "DATA0"
    assert pkt.payload == [0xFF, 0x7E, 0xA5]
    assert pkt.crc_ok and pkt.eop_ok and pkt.stuff_bits >= 2

    # SETUP token (addr=5, endp=2 -> 5 | (2 << 7) = 0x105)
    tok = usb_ls_encode_packet(0xD, (0x105).to_bytes(2, "little"))
    c_tok = run_checker(UsbLsChecker(UsbLsConfig(bit_cycles=16, timing_tol=1)), to_trace(tok))
    assert c_tok.ok, [str(v) for v in c_tok.violations]
    assert c_tok.transactions[0].pid_name == "SETUP"
    assert c_tok.transactions[0].payload == [5, 2]

    # Inject SE1 illegal state
    bad = to_trace(syms)
    bad[50] = {"dp": 1, "dm": 1}
    c_se1 = run_checker(UsbLsChecker(UsbLsConfig(bit_cycles=16)), bad)
    assert "B1" in c_se1.rules_hit()

    # Inject half-width NRZI pulse (v0.1 stuff pulse bug)
    bad_w = [{"dp": 0, "dm": 1}] * 32
    for idx, (dp, dm) in enumerate(syms):
        dur = 8 if idx == 12 else 16
        bad_w.extend([{"dp": dp, "dm": dm}] * dur)
    bad_w.extend([{"dp": 0, "dm": 1}] * 32)
    c_w = run_checker(UsbLsChecker(UsbLsConfig(bit_cycles=16, timing_tol=1)), bad_w)
    assert "B3" in c_w.rules_hit()


def test_eth10baset_valid_and_v01_bugs():
    payload = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x3C, 0xAA])
    halves = eth10baset_encode(payload, include_preamble=True, include_fcs=True, thomas=False)
    trace = [{"td_p": 0, "td_n": 1}] * 15
    for p, n in halves:
        trace.extend([{"td_p": p, "td_n": n}] * 3)
    trace.extend([{"td_p": 1, "td_n": 0}] * 20)  # TP_IDL flat tail

    cfg = Eth10BaseTConfig(half_bit_cycles=3, timing_tol=0, check_sfd=True, check_fcs=True)
    c = run_checker(Eth10BaseTChecker(cfg), trace)
    assert c.ok, [str(v) for v in c.violations]
    assert len(c.transactions) == 1
    f = c.transactions[0]
    assert f.sfd_found and f.fcs_ok
    assert f.payload == list(payload)

    # Inject BRAAVOS v0.1 Test B Phase-0 common-mode violation (td_p == td_n)
    bad_diff = [dict(x) for x in trace]
    bad_diff[20]["td_n"] = bad_diff[20]["td_p"]
    c_diff = run_checker(Eth10BaseTChecker(cfg), bad_diff)
    assert "E1" in c_diff.rules_hit()

    # Inject BRAAVOS v0.1 Test D 33%/67% duty-cycle skew (2 clks phase 0, 4 clks phase 1)
    skew = [{"td_p": 0, "td_n": 1}] * 15
    for idx, (p, n) in enumerate(halves[:32]):
        dur = 2 if (idx % 2 == 0) else 4
        skew.extend([{"td_p": p, "td_n": n}] * dur)
    skew.extend([{"td_p": 1, "td_n": 0}] * 20)
    c_skew = run_checker(Eth10BaseTChecker(Eth10BaseTConfig(half_bit_cycles=3, timing_tol=0)), skew)
    assert "E3" in c_skew.rules_hit()
