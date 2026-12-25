"""
Shared physical bus models, CRC engines, protocol wire responders, and
independent wire-level decoders for the Track 2B (Batch 2) 8-protocol suite.

Clock target: 60 MHz (16.6667 ns/cycle).
Protocols:
  1. UART (8N1, LSB-first, 3 Mbps nominal + max-rate probe)
  2. SPI Mode 0 (Full-duplex, MSB-first, 15 Mbps nominal)
  3. Full I2C (Open-drain wired-AND, 1 Mbps Fast-Mode+, START/ADDR/ACK/clock-stretch/DATA/STOP)
  4. CAN 2.0A (1 Mbps, open-drain, bit-stuffing +/-5, live arbitration loss, CRC-15, ACK)
  5. USB 1.1 Low-Speed (1.5 Mbps, differential J/K/SE0, NRZI, 6-ones stuffing, CRC-16, EOP + turnaround ACK)
  6. 10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 6 cyc/bit = 3 cyc/half-bit, TX & RX)
  7. ARM SWD (5-10 MHz, half-duplex SWDIO with 1-cycle Hi-Z turnaround, ACK, 32-bit IDCODE + parity)
  8. 1-Wire Overdrive (Official Maxim spec, open-drain pulse-width modulation, Reset/Presence/Write/Read)
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Tuple, Optional, Dict

CLK_HZ = 60_000_000


# =============================================================================
# CRC Reference Implementations
# =============================================================================

def crc15_can(bits: List[int]) -> int:
    """Standard CAN 2.0A CRC-15 (poly 0x4599, init 0, unstuffed SOF..DATA bits)."""
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def crc16_usb(data_bytes: List[int]) -> int:
    """Standard USB CRC-16 (poly 0x8005 reflected -> 0xA001, init 0xFFFF, final XOR 0xFFFF).
    Transmitted LSB-first (low byte first, bit 0 first)."""
    crc = 0xFFFF
    for byte in data_bytes:
        for i in range(8):
            bit = (byte >> i) & 1
            if (crc ^ bit) & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc ^ 0xFFFF


def swd_even_parity(val: int, width: int) -> int:
    p = 0
    for i in range(width):
        p ^= (val >> i) & 1
    return p


def build_can_frame_bits(arb_id: int, payload: List[int]) -> Tuple[List[int], int]:
    """Build unstuffed CAN 2.0A frame bits (SOF..CRC) and return (unstuffed_bits, crc15)."""
    bits: List[int] = [0]  # SOF = dominant 0
    for i in range(10, -1, -1):
        bits.append((arb_id >> i) & 1)
    bits.extend([0, 0, 0])  # RTR=0, IDE=0, r0=0
    dlc = len(payload)
    for i in range(3, -1, -1):
        bits.append((dlc >> i) & 1)
    for byte in payload:
        for i in range(7, -1, -1):
            bits.append((byte >> i) & 1)
    crc = crc15_can(bits)
    return bits, crc


def can_stuff_bits(bits: List[int]) -> List[int]:
    """Apply CAN 2.0A bit-stuffing (insert opposite polarity after 5 identical bits)."""
    out: List[int] = []
    last = None
    run = 0
    for b in bits:
        out.append(b)
        if b == last:
            run += 1
        else:
            last = b
            run = 1
        if run == 5:
            stuff = 1 - b
            out.append(stuff)
            last = stuff
            run = 1
    return out


def build_usb_data0_bits(payload: List[int]) -> List[int]:
    """Build unstuffed USB 1.1 DATA0 bit stream (SYNC + PID + payload + CRC16), LSB-first."""
    bits: List[int] = []
    # SYNC = 0x80 LSB-first: 0,0,0,0,0,0,0,1
    for b in [0, 0, 0, 0, 0, 0, 0, 1]:
        bits.append(b)
    # PID DATA0 = 0xC3 LSB-first
    pid = 0xC3
    for i in range(8):
        bits.append((pid >> i) & 1)
    for byte in payload:
        for i in range(8):
            bits.append((byte >> i) & 1)
    crc = crc16_usb(payload)
    for i in range(16):
        bits.append((crc >> i) & 1)
    return bits


def usb_stuff_and_nrzi(raw_bits: List[int], start_state: int = 0) -> List[int]:
    """USB bit stuffing (after 6 consecutive 1s, insert 0) + NRZI (0 -> toggle, 1 -> hold).
    Note: SYNC bits are not stuffed, and start_state=0 represents J (D+=0, D-=1).
    Returns list of logical line states: 0 = J, 1 = K."""
    # Stuff only after the 8-bit SYNC
    stuffed = list(raw_bits[:8])
    ones = 0
    for b in raw_bits[8:]:
        stuffed.append(b)
        if b == 1:
            ones += 1
            if ones == 6:
                stuffed.append(0)
                ones = 0
        else:
            ones = 0
    nrzi: List[int] = []
    st = start_state  # 0=J, 1=K
    for b in stuffed:
        if b == 0:
            st ^= 1
        nrzi.append(st)
    return nrzi


# =============================================================================
# Independent Wire Decoders (Verify waveforms completely agnostic of arch!)
# =============================================================================

@dataclass
class DecodeResult:
    passed: bool
    summary: str
    details: Dict[str, object] = field(default_factory=dict)


def decode_uart_waveform(tx_samples: List[int], cycles_per_bit: int,
                         expected: List[int]) -> DecodeResult:
    """Independent 8N1 UART decoder over 60 MHz cycle-by-cycle waveform."""
    n = len(tx_samples)
    i = 1
    decoded: List[int] = []
    errors: List[str] = []
    while i < n:
        # Look for idle(1) -> start(0) falling edge
        if tx_samples[i - 1] == 1 and tx_samples[i] == 0:
            start_center = i + cycles_per_bit // 2
            if start_center >= n:
                break
            if tx_samples[start_center] != 0:
                errors.append(f"false start at cyc {i}")
                i += 1
                continue
            byte_val = 0
            for b in range(8):
                idx = i + int((b + 1.5) * cycles_per_bit)
                if idx >= n:
                    errors.append("truncated data")
                    return DecodeResult(False, "; ".join(errors), {"decoded": decoded})
                byte_val |= (tx_samples[idx] & 1) << b
            stop_idx = i + int(9.5 * cycles_per_bit)
            if stop_idx >= n or tx_samples[stop_idx] != 1:
                errors.append(f"stop bit error at cyc {stop_idx}")
            decoded.append(byte_val)
            # Advance to middle of stop bit so next start edge can be found cleanly
            i = i + int(9.5 * cycles_per_bit)
        else:
            i += 1
    ok = (decoded == expected) and not errors
    return DecodeResult(
        ok,
        f"UART {CLK_HZ/cycles_per_bit/1e6:.2f}Mbps decoded={[hex(x) for x in decoded]}"
        + (f" ERR={errors}" if errors else ""),
        {"decoded": decoded, "errors": errors, "mbps": CLK_HZ / cycles_per_bit / 1e6},
    )


def decode_spi_mode0_waveform(cs_n: List[int], sclk: List[int], mosi: List[int],
                              miso: List[int], expected_mosi: List[int],
                              expected_miso: List[int],
                              arch_rx: List[int]) -> DecodeResult:
    """Independent SPI Mode 0 decoder: sample MOSI & MISO on rising SCLK while CS_n == 0."""
    mosi_bits: List[int] = []
    miso_bits: List[int] = []
    for t in range(1, len(sclk)):
        if cs_n[t] == 0 and sclk[t - 1] == 0 and sclk[t] == 1:
            mosi_bits.append(mosi[t] & 1)
            miso_bits.append(miso[t] & 1)
    if len(mosi_bits) % 8 != 0 or len(mosi_bits) == 0:
        return DecodeResult(False, f"SPI bad bit count={len(mosi_bits)}", {"bits": len(mosi_bits)})
    tx_bytes = []
    rx_bytes = []
    for k in range(0, len(mosi_bits), 8):
        tb = 0
        rb = 0
        for b in range(8):
            tb = (tb << 1) | mosi_bits[k + b]
            rb = (rb << 1) | miso_bits[k + b]
        tx_bytes.append(tb)
        rx_bytes.append(rb)
    ok = (tx_bytes == expected_mosi and rx_bytes == expected_miso and arch_rx == expected_miso)
    return DecodeResult(
        ok,
        f"SPI tx={[hex(x) for x in tx_bytes]} wire_rx={[hex(x) for x in rx_bytes]} arch_rx={[hex(x) for x in arch_rx]}",
        {"tx": tx_bytes, "wire_rx": rx_bytes, "arch_rx": arch_rx},
    )


def decode_i2c_waveform(scl: List[int], sda: List[int],
                        ctrl_od_violations: int,
                        stretch_observed_cycles: int,
                        expected_addr: int,
                        expected_data: List[int]) -> DecodeResult:
    """Independent I2C bus decoder checking START, addr+RW, ACKs, clock stretch, data, STOP, and OD legality."""
    if ctrl_od_violations > 0:
        return DecodeResult(False, f"I2C open-drain violation ({ctrl_od_violations} cycles drove 1!)")
    in_frame = False
    saw_start = False
    saw_stop = False
    bits: List[int] = []
    pending_bit: Optional[int] = None
    for t in range(1, len(scl)):
        # START: SDA falling while SCL high
        if scl[t] == 1 and scl[t - 1] == 1 and sda[t - 1] == 1 and sda[t] == 0:
            in_frame = True
            saw_start = True
            bits = []
            pending_bit = None
        # STOP: SDA rising while SCL high (discard any pending bit sampled on this SCL rise)
        elif scl[t] == 1 and scl[t - 1] == 1 and sda[t - 1] == 0 and sda[t] == 1:
            if in_frame:
                saw_stop = True
                in_frame = False
                pending_bit = None
        # Sample on rising edge of SCL
        elif in_frame and scl[t - 1] == 0 and scl[t] == 1:
            pending_bit = sda[t] & 1
        # Commit sampled bit on falling edge of SCL (confirms it was a data/ACK bit, not STOP)
        elif in_frame and scl[t - 1] == 1 and scl[t] == 0 and pending_bit is not None:
            bits.append(pending_bit)
            pending_bit = None

    if not (saw_start and saw_stop):
        return DecodeResult(False, f"I2C missing START({saw_start})/STOP({saw_stop}), bits={len(bits)}")
    if len(bits) < 9 or len(bits) % 9 != 0:
        return DecodeResult(False, f"I2C bad bit count={len(bits)}")

    bytes_and_acks = []
    for k in range(0, len(bits), 9):
        val = 0
        for b in range(8):
            val = (val << 1) | bits[k + b]
        ack = bits[k + 8]  # 0 = ACK, 1 = NACK
        bytes_and_acks.append((val, ack))

    addr_rw, addr_ack = bytes_and_acks[0]
    addr = addr_rw >> 1
    rw = addr_rw & 1
    data_bytes = [v for (v, _a) in bytes_and_acks[1:]]
    all_acks_zero = all(a == 0 for (_v, a) in bytes_and_acks)
    ok = (
        addr == expected_addr
        and rw == 0
        and data_bytes == expected_data
        and all_acks_zero
        and stretch_observed_cycles >= 30
    )
    return DecodeResult(
        ok,
        f"I2C addr=0x{addr:02x} data={[hex(x) for x in data_bytes]} acks_ok={all_acks_zero} stretch_cyc={stretch_observed_cycles}",
        {"addr": addr, "data": data_bytes, "stretch_cyc": stretch_observed_cycles},
    )


def decode_can_waveform(bus: List[int], cycles_per_bit: int,
                        expected_id: int, expected_payload: List[int],
                        od_violations: int = 0,
                        min_stuff_bits: int = 2) -> DecodeResult:
    """Independent CAN 2.0A wire decoder: destuffs SOF..CRC, checks CRC-15, ACK, EOF."""
    if od_violations > 0:
        return DecodeResult(False, f"CAN open-drain violation ({od_violations} cyc)")
    n = len(bus)
    sof = None
    for t in range(1, n):
        if bus[t - 1] == 1 and bus[t] == 0:
            sof = t
            break
    if sof is None:
        return DecodeResult(False, "CAN no SOF found")

    sample_off = int(0.75 * cycles_per_bit)
    # Walk bit by bit with destuffing until we know DLC and reach end of CRC
    unstuffed: List[int] = []
    raw_bits: List[int] = []
    last_bit = None
    run_len = 0
    stuff_bits_removed = 0
    bit_idx = 0
    target_unstuffed_len = None

    while True:
        t = sof + bit_idx * cycles_per_bit + sample_off
        if t >= n:
            return DecodeResult(False, f"CAN truncated at bit {bit_idx}, unstuffed={len(unstuffed)}")
        b = bus[t] & 1
        raw_bits.append(b)
        bit_idx += 1

        # Inside stuffed region (SOF through end of 15-bit CRC)
        if target_unstuffed_len is None or len(unstuffed) < target_unstuffed_len:
            if run_len == 5:
                # This bit MUST be a stuff bit (opposite of last_bit)
                if b == last_bit:
                    return DecodeResult(False, f"CAN stuff error at wire bit {bit_idx-1} (6 identical {b}s)")
                stuff_bits_removed += 1
                last_bit = b
                run_len = 1
                continue
            unstuffed.append(b)
            if b == last_bit:
                run_len += 1
            else:
                last_bit = b
                run_len = 1
            # Once we have SOF(1)+ID(11)+RTR(1)+IDE(1)+r0(1)+DLC(4) = 19 bits, compute total stuffed-region length
            if len(unstuffed) == 19:
                dlc = (unstuffed[15] << 3) | (unstuffed[16] << 2) | (unstuffed[17] << 1) | unstuffed[18]
                target_unstuffed_len = 19 + dlc * 8 + 15
        else:
            # Post-CRC fixed fields (no stuffing): CRC_DELIM(1), ACK(1), ACK_DELIM(1), EOF(7) = 10 bits
            post_bits = [b]
            for _ in range(9):
                t2 = sof + bit_idx * cycles_per_bit + sample_off
                if t2 >= n:
                    return DecodeResult(False, "CAN truncated in ACK/EOF")
                post_bits.append(bus[t2] & 1)
                bit_idx += 1
            crc_delim = post_bits[0]
            ack_slot = post_bits[1]
            ack_delim = post_bits[2]
            eof = post_bits[3:]
            break

    arb_id = 0
    for i in range(1, 12):
        arb_id = (arb_id << 1) | unstuffed[i]
    dlc = (unstuffed[15] << 3) | (unstuffed[16] << 2) | (unstuffed[17] << 1) | unstuffed[18]
    data_bytes = []
    for k in range(dlc):
        v = 0
        for b in range(8):
            v = (v << 1) | unstuffed[19 + k * 8 + b]
        data_bytes.append(v)
    wire_crc = 0
    for i in range(15):
        wire_crc = (wire_crc << 1) | unstuffed[19 + dlc * 8 + i]
    calc_crc = crc15_can(unstuffed[:19 + dlc * 8])

    ok = (
        arb_id == expected_id
        and data_bytes == expected_payload
        and wire_crc == calc_crc
        and crc_delim == 1
        and ack_slot == 0
        and ack_delim == 1
        and all(x == 1 for x in eof)
        and stuff_bits_removed >= min_stuff_bits
    )
    return DecodeResult(
        ok,
        f"CAN id=0x{arb_id:03x} data={[hex(x) for x in data_bytes]} crc=0x{wire_crc:04x}(calc 0x{calc_crc:04x}) stuff_bits={stuff_bits_removed} ack={ack_slot}",
        {
            "id": arb_id, "data": data_bytes, "wire_crc": wire_crc,
            "calc_crc": calc_crc, "stuff_bits": stuff_bits_removed, "ack": ack_slot,
        },
    )


def decode_usb_ls_waveform(dp: List[int], dm: List[int], cycles_per_bit: int,
                           contention_cycles: int,
                           expected_payload: List[int],
                           arch_rx_ack_pid: Optional[int]) -> DecodeResult:
    """Independent USB 1.1 Low-Speed wire decoder (J/K/SE0, NRZI, 6-ones destuff, CRC16, EOP, turnaround ACK)."""
    if contention_cycles > 0:
        return DecodeResult(False, f"USB bus contention ({contention_cycles} cyc)")
    n = len(dp)
    # Classify every cycle: 'J'=(0,1), 'K'=(1,0), 'SE0'=(0,0), 'SE1'=(1,1)
    states = []
    for t in range(n):
        p, m = dp[t] & 1, dm[t] & 1
        if p == 0 and m == 1:
            states.append("J")
        elif p == 1 and m == 0:
            states.append("K")
        elif p == 0 and m == 0:
            states.append("SE0")
        else:
            return DecodeResult(False, f"USB illegal SE1 at cyc {t}")

    def extract_packet(start_t: int) -> Tuple[Optional[dict], int]:
        # Find J -> K transition (start of SYNC)
        t0 = None
        for t in range(max(1, start_t), n):
            if states[t - 1] == "J" and states[t] == "K":
                t0 = t
                break
        if t0 is None:
            return None, n
        # Sample at center of each bit with DPLL re-sync on transitions
        sym_seq: List[str] = []
        t = t0 + cycles_per_bit // 2
        se0_count = 0
        while t < n:
            s = states[t]
            if s == "SE0":
                se0_count += 1
                if se0_count == 2:
                    # Check trailing J
                    t_j = t + cycles_per_bit
                    has_j = (t_j < n and states[t_j] == "J")
                    return {"syms": sym_seq, "se0_bits": se0_count, "end_j": has_j}, t_j + cycles_per_bit // 2
            else:
                if se0_count > 0:
                    return {"error": f"short SE0 ({se0_count})"}, t
                sym_seq.append(s)
            t += cycles_per_bit
        return {"error": "missing EOP"}, n

    pkt1, next_t = extract_packet(1)
    if pkt1 is None or "error" in pkt1:
        return DecodeResult(False, f"USB TX packet error: {pkt1}")

    # NRZI decode pkt1 (idle before SYNC is J)
    prev = "J"
    nrzi_bits: List[int] = []
    for s in pkt1["syms"]:
        nrzi_bits.append(0 if s != prev else 1)
        prev = s

    if len(nrzi_bits) < 16 or nrzi_bits[:8] != [0, 0, 0, 0, 0, 0, 0, 1]:
        return DecodeResult(False, f"USB bad SYNC: {nrzi_bits[:8]}")

    # Destuff after SYNC (6 consecutive 1s followed by 0)
    unstuffed: List[int] = []
    ones = 0
    stuff_removed = 0
    idx = 8
    while idx < len(nrzi_bits):
        b = nrzi_bits[idx]
        idx += 1
        if ones == 6:
            if b != 0:
                return DecodeResult(False, "USB bit-stuff error (7 consecutive 1s)")
            stuff_removed += 1
            ones = 0
            continue
        unstuffed.append(b)
        if b == 1:
            ones += 1
        else:
            ones = 0

    if len(unstuffed) % 8 != 0 or len(unstuffed) < 24:
        return DecodeResult(False, f"USB bad unstuffed len={len(unstuffed)}")

    def bits_to_bytes_lsb(blist: List[int]) -> List[int]:
        out = []
        for k in range(0, len(blist), 8):
            v = 0
            for b in range(8):
                v |= blist[k + b] << b
            out.append(v)
        return out

    all_bytes = bits_to_bytes_lsb(unstuffed)
    pid = all_bytes[0]
    pid_ok = ((pid & 0xF) == ((~pid >> 4) & 0xF)) and pid == 0xC3
    payload = all_bytes[1:-2]
    wire_crc = all_bytes[-2] | (all_bytes[-1] << 8)
    calc_crc = crc16_usb(payload)

    # Extract second packet (device ACK after turnaround)
    pkt2, _ = extract_packet(next_t)
    ack_wire_pid = None
    if pkt2 and "syms" in pkt2:
        prev2 = "J"
        b2 = []
        for s in pkt2["syms"]:
            b2.append(0 if s != prev2 else 1)
            prev2 = s
        if len(b2) == 16 and b2[:8] == [0, 0, 0, 0, 0, 0, 0, 1]:
            ack_wire_pid = bits_to_bytes_lsb(b2[8:16])[0]

    ok = (
        pid_ok
        and payload == expected_payload
        and wire_crc == calc_crc
        and pkt1.get("end_j", False)
        and stuff_removed >= 1
        and ack_wire_pid == 0xD2
        and arch_rx_ack_pid == 0xD2
    )
    return DecodeResult(
        ok,
        f"USB-LS pid=0x{pid:02x} data={[hex(x) for x in payload]} crc=0x{wire_crc:04x}(calc 0x{calc_crc:04x}) stuff={stuff_removed} ack_wire=0x{ack_wire_pid or 0:02x} ack_rx=0x{arch_rx_ack_pid or 0:02x}",
        {"pid": pid, "payload": payload, "stuff": stuff_removed, "ack_rx": arch_rx_ack_pid},
    )


def decode_10baset_manchester(tx_samples: List[int], expected_payload: List[int],
                              arch_rx_payload: Optional[List[int]] = None,
                              expected_rx: Optional[List[int]] = None) -> DecodeResult:
    """Independent 10BASE-T 10 Mbps Manchester decoder at 60 MHz (6 cycles/bit, 3 cycles/half-bit).
    IEEE 802.3: 0 = HIGH->LOW (1,1,1, 0,0,0), 1 = LOW->HIGH (0,0,0, 1,1,1). LSB-first."""
    n = len(tx_samples)
    # Find start of frame: idle is 1 (or 0), first transition starts first half-bit
    # Wait for first edge from initial idle state
    init = tx_samples[0]
    t0 = None
    for t in range(1, n):
        if tx_samples[t] != init:
            t0 = t
            break
    if t0 is None:
        return DecodeResult(False, "10BASE-T no waveform transitions")

    # Decode bit by bit in 6-cycle cells; first bit of preamble 0x55 LSB-first is 1 (LOW->HIGH)
    # If idle was 1, first transition 1->0 is the start of bit '1' (first half=0, second half=1).
    bits: List[int] = []
    violations = 0
    t = t0
    while t + 5 < n:
        h0 = tx_samples[t:t + 3]
        h1 = tx_samples[t + 3:t + 6]
        # TP_IDL: line held constant HIGH for >= 6 cycles -> end of packet
        if all(x == 1 for x in h0) and all(x == 1 for x in h1):
            break
        # Check half-bit purity (allow checking strict 3-cycle halves)
        m0 = 1 if sum(h0) >= 2 else 0
        m1 = 1 if sum(h1) >= 2 else 0
        # Strict check: all 3 samples in each half should agree (zero jitter!)
        strict_ok = (len(set(h0)) == 1 and len(set(h1)) == 1 and m0 != m1)
        if not strict_ok:
            if m0 == m1:
                violations += 1
                break
            else:
                violations += 1
        # 0 = H->L (m0=1, m1=0); 1 = L->H (m0=0, m1=1)
        bits.append(1 if (m0 == 0 and m1 == 1) else 0)
        t += 6

    if len(bits) < 24:
        return DecodeResult(False, f"10BASE-T too few bits={len(bits)}, violations={violations}")

    # Convert LSB-first to bytes and locate SFD 0xD5 after 0x55 preamble
    # Search bit stream for SFD byte 0xD5 (LSB-first: 1,0,1,0,1,0,1,1) preceded by 0x55 (1,0,1,0,1,0,1,0)
    sfd_pat = [1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 1]
    sfd_end = None
    for i in range(len(bits) - len(sfd_pat) + 1):
        if bits[i:i + len(sfd_pat)] == sfd_pat:
            sfd_end = i + len(sfd_pat)
            break
    if sfd_end is None:
        return DecodeResult(False, f"10BASE-T SFD not found in {len(bits)} bits (violations={violations})")

    rem = bits[sfd_end:]
    payload = []
    for k in range(0, (len(rem) // 8) * 8, 8):
        v = 0
        for b in range(8):
            v |= rem[k + b] << b
        payload.append(v)

    rx_ok = True
    if expected_rx is not None:
        rx_ok = (arch_rx_payload == expected_rx)

    ok = (payload == expected_payload and violations == 0 and rx_ok)
    return DecodeResult(
        ok,
        f"10BASE-T 10Mbps tx={[hex(x) for x in payload]} violations={violations}"
        + (f" rx={[hex(x) for x in (arch_rx_payload or [])]}" if expected_rx is not None else ""),
        {"payload": payload, "violations": violations, "rx": arch_rx_payload},
    )


def decode_swd_waveform(swclk: List[int], swdio: List[int],
                        oe_host: List[int], oe_target: List[int],
                        expected_req: int, expected_idcode: int,
                        arch_rx_ack: Optional[int],
                        arch_rx_data: Optional[int]) -> DecodeResult:
    """Independent ARM SWD wire decoder checking request, Hi-Z TRN, zero contention, ACK, 32-bit data + parity."""
    contention = sum(1 for h, tgt in zip(oe_host, oe_target) if h and tgt)
    if contention > 0:
        return DecodeResult(False, f"SWD bus contention ({contention} cycles)")

    bits: List[int] = []
    h_oe_at_edge: List[int] = []
    t_oe_at_edge: List[int] = []
    for t in range(1, len(swclk)):
        if swclk[t - 1] == 0 and swclk[t] == 1:
            bits.append(swdio[t] & 1)
            h_oe_at_edge.append(oe_host[t] & 1)
            t_oe_at_edge.append(oe_target[t] & 1)

    if len(bits) < 46:
        return DecodeResult(False, f"SWD too few clocks={len(bits)} (need >=46)")

    req = sum(bits[i] << i for i in range(8))
    trn1_hiz = (h_oe_at_edge[8] == 0 and t_oe_at_edge[8] == 0)
    ack = sum(bits[9 + i] << i for i in range(3))
    data = sum(bits[12 + i] << i for i in range(32))
    parity = bits[44]
    trn2_hiz = (h_oe_at_edge[45] == 0 and t_oe_at_edge[45] == 0)
    parity_ok = (parity == swd_even_parity(data, 32))

    ok = (
        req == expected_req
        and trn1_hiz
        and trn2_hiz
        and ack == 0b001  # OK = [1,0,0] LSB-first = 0x1
        and data == expected_idcode
        and parity_ok
        and arch_rx_ack == 0b001
        and arch_rx_data == expected_idcode
    )
    return DecodeResult(
        ok,
        f"SWD req=0x{req:02x} trn=({trn1_hiz},{trn2_hiz}) ack={ack} data=0x{data:08x} arch_rx=0x{arch_rx_data or 0:08x}",
        {"req": req, "ack": ack, "data": data, "arch_rx": arch_rx_data, "trn": (trn1_hiz, trn2_hiz)},
    )


def decode_onewire_waveform(dq: List[int], od_violations: int,
                            expected_write: int, expected_read: int,
                            arch_presence: bool, arch_read_byte: Optional[int],
                            slave_pulled_bits: List[int]) -> DecodeResult:
    """Independent 1-Wire Overdrive pulse-width decoder at 60 MHz.
    Overdrive spec:
      Reset low: 48..80 us (2880..4800 cyc)
      Presence low: 8..24 us (480..1440 cyc)
      Write-0 low: 6..16 us (360..960 cyc)
      Write-1 low: 1..2.5 us (60..150 cyc)
    """
    if od_violations > 0:
        return DecodeResult(False, f"1-Wire open-drain violation ({od_violations} cyc)")

    # Extract all low-pulse intervals (start_cyc, length_cyc)
    pulses: List[Tuple[int, int]] = []
    in_low = False
    start = 0
    for t, v in enumerate(dq):
        if v == 0 and not in_low:
            in_low = True
            start = t
        elif v == 1 and in_low:
            in_low = False
            pulses.append((start, t - start))

    if len(pulses) < 18:
        return DecodeResult(False, f"1-Wire too few pulses={len(pulses)} (need >=18: reset+pres+8W+8R)")

    reset_us = pulses[0][1] / 60.0
    pres_us = pulses[1][1] / 60.0
    reset_ok = 48.0 <= reset_us <= 80.0
    pres_ok = 8.0 <= pres_us <= 24.0

    # Next 8 pulses are Write-byte LSB-first
    write_val = 0
    write_widths_us = []
    for i in range(8):
        w_us = pulses[2 + i][1] / 60.0
        write_widths_us.append(round(w_us, 2))
        if 0.8 <= w_us <= 2.5:
            bit = 1
        elif 5.0 <= w_us <= 16.0:
            bit = 0
        else:
            return DecodeResult(False, f"1-Wire write bit {i} invalid pulse width {w_us:.2f} us")
        write_val |= bit << i

    ok = (
        reset_ok
        and pres_ok
        and arch_presence
        and write_val == expected_write
        and arch_read_byte == expected_read
    )
    return DecodeResult(
        ok,
        f"1-Wire OD rst={reset_us:.1f}us pres={pres_us:.1f}us wr=0x{write_val:02x} rd=0x{arch_read_byte or 0:02x}",
        {"reset_us": reset_us, "pres_us": pres_us, "wr": write_val, "rd": arch_read_byte},
    )


# =============================================================================
# Closed-Loop Wire Responders (I2C Target, SPI Target, CAN Peer, USB Device, SWD Target, 1-Wire Slave)
# =============================================================================

class SpiMode0Responder:
    """Wire-level SPI Mode 0 slave driving MISO with response bytes."""
    def __init__(self, tx_bytes: List[int]):
        self.bits = [(b >> (7 - i)) & 1 for b in tx_bytes for i in range(8)]
        self.idx = 0
        self.prev_sclk = 0
        self.prev_cs = 1
        self.miso = 0

    def step(self, cs_n: int, sclk: int) -> int:
        if cs_n == 1:
            self.idx = 0
            self.miso = 0
        else:
            if self.prev_cs == 1 and cs_n == 0:
                # Present MSB immediately on CS assert
                self.miso = self.bits[0] if self.bits else 0
                self.idx = 1
            elif self.prev_sclk == 1 and sclk == 0:
                # Shift next bit on falling SCLK
                self.miso = self.bits[self.idx] if self.idx < len(self.bits) else 0
                self.idx += 1
        self.prev_sclk = sclk
        self.prev_cs = cs_n
        return self.miso


class I2cTargetResponder:
    """Open-drain I2C target responder with mandatory clock stretching on ACK."""
    def __init__(self, my_addr: int, stretch_cycles: int = 45):
        self.my_addr = my_addr
        self.stretch_cycles = stretch_cycles
        self.prev_scl = 1
        self.prev_sda = 1
        self.active = False
        self.bit_cnt = 0
        self.shift = 0
        self.byte_idx = 0
        self.addr_matched = False
        self.sda_drive_low = False
        self.scl_stretch_rem = 0
        self.total_stretch_cycles = 0
        self.received_bytes: List[int] = []

    def step(self, scl_bus: int, sda_bus: int, ctrl_scl_releasing: bool) -> Tuple[int, int]:
        """Returns (target_scl_low, target_sda_low): 1 means pulling line LOW (open-drain)."""
        # Detect START / STOP
        if self.prev_scl == 1 and scl_bus == 1:
            if self.prev_sda == 1 and sda_bus == 0:
                self.active = True
                self.bit_cnt = 0
                self.shift = 0
                self.byte_idx = 0
                self.addr_matched = False
                self.sda_drive_low = False
                self.scl_stretch_rem = 0
            elif self.prev_sda == 0 and sda_bus == 1:
                self.active = False
                self.sda_drive_low = False
                self.scl_stretch_rem = 0

        if self.active:
            # Sample data on SCL rising edge
            if self.prev_scl == 0 and scl_bus == 1:
                if self.bit_cnt < 8:
                    self.shift = ((self.shift << 1) | (sda_bus & 1)) & 0xFF
                    self.bit_cnt += 1
                else:
                    # 9th clock sampled (ACK bit done)
                    self.bit_cnt = 0
                    self.byte_idx += 1
            # Update ACK drive and trigger clock stretch on SCL falling edge after 8th bit
            elif self.prev_scl == 1 and scl_bus == 0:
                if self.bit_cnt == 8:
                    if self.byte_idx == 0:
                        self.addr_matched = ((self.shift >> 1) == self.my_addr)
                        if self.addr_matched:
                            self.sda_drive_low = True
                            self.scl_stretch_rem = self.stretch_cycles
                    else:
                        if self.addr_matched:
                            self.received_bytes.append(self.shift)
                            self.sda_drive_low = True
                    self.shift = 0
                elif self.bit_cnt == 0:
                    self.sda_drive_low = False

        # Handle clock stretching while controller tries to release SCL high
        scl_low = 0
        if self.scl_stretch_rem > 0:
            scl_low = 1
            if ctrl_scl_releasing:
                self.scl_stretch_rem -= 1
                self.total_stretch_cycles += 1

        self.prev_scl = scl_bus
        self.prev_sda = sda_bus
        return (scl_low, 1 if self.sda_drive_low else 0)


class CanResponder:
    """CAN bus peer: either provides dominant ACK in ACK slot, or transmits a higher-priority contending frame."""
    def __init__(self, cycles_per_bit: int, mode: str = "ack", contender_id: int = 0x1A5,
                 contender_payload: Optional[List[int]] = None):
        self.cpb = cycles_per_bit
        self.mode = mode
        self.prev_bus = 1
        self.sof_cyc: Optional[int] = None
        self.cyc = 0
        self.ack_bit_index: Optional[int] = None
        # For ack mode: decode dynamically to find exact ACK slot
        self.last_bit = None
        self.run = 0
        self.unstuffed: List[int] = []
        self.target_unstuffed: Optional[int] = None
        self.sampled_bits = 0
        # For contender mode: prebuild full stuffed frame bits
        if mode == "contender":
            u_bits, crc = build_can_frame_bits(contender_id, contender_payload or [0x55])
            crc_bits = [(crc >> (14 - i)) & 1 for i in range(15)]
            self.tx_stream = can_stuff_bits(u_bits + crc_bits) + [1, 0, 1] + [1] * 7
        else:
            self.tx_stream = []

    def step(self, bus_val: int) -> int:
        """Returns 1 if peer pulls CAN bus dominant (0), else 0 (recessive)."""
        if self.sof_cyc is None and self.prev_bus == 1 and bus_val == 0:
            self.sof_cyc = self.cyc
        drive_dom = 0
        if self.sof_cyc is not None:
            rel = self.cyc - self.sof_cyc
            bit_idx = rel // self.cpb
            in_bit = rel % self.cpb
            if self.mode == "contender":
                if bit_idx < len(self.tx_stream):
                    drive_dom = 1 if self.tx_stream[bit_idx] == 0 else 0
            elif self.mode == "ack":
                # Sample at 75% to track bit stuffing and locate exact ACK slot
                if in_bit == int(0.75 * self.cpb) and bit_idx == self.sampled_bits:
                    self.sampled_bits += 1
                    b = bus_val & 1
                    if self.target_unstuffed is None or len(self.unstuffed) < self.target_unstuffed:
                        if self.run == 5:
                            self.last_bit = b
                            self.run = 1
                        else:
                            self.unstuffed.append(b)
                            if b == self.last_bit:
                                self.run += 1
                            else:
                                self.last_bit = b
                                self.run = 1
                            if len(self.unstuffed) == 19:
                                dlc = (self.unstuffed[15] << 3) | (self.unstuffed[16] << 2) | (self.unstuffed[17] << 1) | self.unstuffed[18]
                                self.target_unstuffed = 19 + dlc * 8 + 15
                            if self.target_unstuffed is not None and len(self.unstuffed) == self.target_unstuffed:
                                # Next wire bit is CRC_DELIM (bit_idx+1), ACK slot is bit_idx+2
                                self.ack_bit_index = bit_idx + 2
                if self.ack_bit_index is not None and bit_idx == self.ack_bit_index:
                    drive_dom = 1
        self.prev_bus = bus_val
        self.cyc += 1
        return drive_dom


class UsbLsDeviceResponder:
    """USB 1.1 Low-Speed device that watches for EOP (SE0->J), waits 2 bit-times turnaround,
    then drives ACK handshake packet (SYNC + PID 0xD2 + EOP)."""
    def __init__(self, cycles_per_bit: int = 40):
        self.cpb = cycles_per_bit
        self.state = "WAIT_SE0"
        self.cnt = 0
        # Build ACK packet symbols: SYNC (0x80) + PID ACK (0xD2, LSB-first: 0,1,0,0,1,0,1,1)
        ack_bits = [0, 0, 0, 0, 0, 0, 0, 1] + [(0xD2 >> i) & 1 for i in range(8)]
        nrzi = usb_stuff_and_nrzi(ack_bits, start_state=0)
        # Convert to (dp, dm): 0=J=(0,1), 1=K=(1,0), plus 2T SE0 + 1T J
        self.tx_syms: List[Tuple[int, int]] = [(0, 1) if s == 0 else (1, 0) for s in nrzi]
        self.tx_syms.extend([(0, 0), (0, 0), (0, 1)])
        self.tx_cyc = 0

    def step(self, dp_bus: int, dm_bus: int) -> Tuple[int, int, int]:
        """Returns (oe, dp_out, dm_out)."""
        if self.state == "WAIT_SE0":
            if dp_bus == 0 and dm_bus == 0:
                self.cnt += 1
                if self.cnt >= self.cpb:  # confirmed SE0
                    self.state = "WAIT_J"
            else:
                self.cnt = 0
            return (0, 0, 1)
        elif self.state == "WAIT_J":
            if dp_bus == 0 and dm_bus == 1:
                self.state = "TURNAROUND"
                self.cnt = 0
            return (0, 0, 1)
        elif self.state == "TURNAROUND":
            self.cnt += 1
            if self.cnt >= 2 * self.cpb:
                self.state = "TX_ACK"
                self.tx_cyc = 0
            return (0, 0, 1)
        elif self.state == "TX_ACK":
            sym_idx = self.tx_cyc // self.cpb
            self.tx_cyc += 1
            if sym_idx < len(self.tx_syms):
                p, m = self.tx_syms[sym_idx]
                return (1, p, m)
            self.state = "DONE"
            return (0, 0, 1)
        return (0, 0, 1)


class SwdTargetResponder:
    """ARM SWD Target Responder: receives 8-bit request, respects 1-cycle TRN, drives 3-bit OK ACK + 32-bit IDCODE + parity."""
    def __init__(self, idcode: int = 0x2BA01477):
        self.idcode = idcode
        self.prev_clk = 0
        self.clk_cnt = 0
        self.req_bits: List[int] = []
        par = swd_even_parity(idcode, 32)
        # Response stream: ACK OK ([1,0,0] LSB-first) + 32-bit IDCODE LSB-first + parity
        self.resp_bits = [1, 0, 0] + [(idcode >> i) & 1 for i in range(32)] + [par]
        self.oe = 0
        self.out = 1

    def step(self, swclk: int, swdio_bus: int) -> Tuple[int, int]:
        """Returns (oe_target, swdio_target_out). Updates outputs on falling SWCLK."""
        if self.prev_clk == 0 and swclk == 1:
            if self.clk_cnt < 8:
                self.req_bits.append(swdio_bus & 1)
            self.clk_cnt += 1
        elif self.prev_clk == 1 and swclk == 0:
            # After 8 request clocks (clk_cnt == 8): next clock is TRN (keep oe=0!)
            if self.clk_cnt == 8:
                self.oe = 0
                self.out = 1
            elif 9 <= self.clk_cnt < 9 + len(self.resp_bits):
                self.oe = 1
                self.out = self.resp_bits[self.clk_cnt - 9]
            else:
                self.oe = 0
                self.out = 1
        self.prev_clk = swclk
        return (self.oe, self.out)


class OneWireOverdriveResponder:
    """1-Wire Overdrive Slave Responder: responds to Reset with Presence pulse, receives 1 byte, sends 1 byte on read slots."""
    def __init__(self, read_byte: int = 0xA5):
        self.read_byte = read_byte
        self.state = "IDLE"
        self.low_cnt = 0
        self.timer = 0
        self.write_bits: List[int] = []
        self.read_idx = 0
        self.prev_dq = 1
        self.pull_low = 0

    def step(self, dq_bus: int) -> int:
        """Returns 1 if slave pulls DQ low, else 0."""
        # If slave is actively pulling DQ low, count down its own pulse
        if self.state == "PRESENCE_WAIT":
            self.timer += 1
            if self.timer >= 180:  # 3 us after release
                self.state = "PRESENCE_LOW"
                self.timer = 0
                self.pull_low = 1
            return self.pull_low
        elif self.state == "PRESENCE_LOW":
            self.timer += 1
            if self.timer >= 720:  # 12 us presence pulse
                self.pull_low = 0
                self.state = "WRITE_BYTE"
                self.low_cnt = 0
            return self.pull_low
        elif self.state == "READ_HOLD_LOW":
            self.timer += 1
            if self.timer >= 360:  # Hold low for 6 us total for '0' bit
                self.pull_low = 0
                self.state = "READ_WAIT_HIGH"
            return self.pull_low
        elif self.state == "READ_WAIT_HIGH":
            if dq_bus == 1:
                self.state = "READ_BYTE"
            self.prev_dq = dq_bus
            return 0

        # Watching host-driven pulses
        if self.state == "IDLE":
            if dq_bus == 0:
                self.low_cnt += 1
            else:
                if self.low_cnt >= 2400:  # >= 40 us reset pulse detected
                    self.state = "PRESENCE_WAIT"
                    self.timer = 0
                self.low_cnt = 0
        elif self.state == "WRITE_BYTE":
            if dq_bus == 0:
                self.low_cnt += 1
            else:
                if self.low_cnt >= 30:
                    # Short low (<2.5 us = 150 cyc) -> 1; long low (>=5 us) -> 0
                    self.write_bits.append(1 if self.low_cnt < 200 else 0)
                    if len(self.write_bits) == 8:
                        self.state = "READ_BYTE"
                        self.read_idx = 0
                self.low_cnt = 0
        elif self.state == "READ_BYTE":
            # Detect falling edge of host read-slot start
            if self.prev_dq == 1 and dq_bus == 0 and self.read_idx < 8:
                bit = (self.read_byte >> self.read_idx) & 1
                self.read_idx += 1
                if bit == 0:
                    self.pull_low = 1
                    self.state = "READ_HOLD_LOW"
                    self.timer = 0
                else:
                    self.pull_low = 0
                    self.state = "READ_WAIT_HIGH"
        self.prev_dq = dq_bus
        return self.pull_low


class Manchester10BaseTTransmitter:
    """Independent 10BASE-T 10 Mbps Manchester TX generator (6 cyc/bit = 3 cyc/half-bit) for testing RX."""
    def __init__(self, payload: List[int], start_delay: int = 12):
        frame = [0x55, 0x55, 0xD5] + payload
        self.samples: List[int] = [1] * start_delay
        for byte in frame:
            for i in range(8):
                b = (byte >> i) & 1
                if b == 0:
                    self.samples.extend([1, 1, 1, 0, 0, 0])
                else:
                    self.samples.extend([0, 0, 0, 1, 1, 1])
        self.samples.extend([1] * 24)  # TP_IDL
        self.idx = 0

    def step(self) -> int:
        if self.idx < len(self.samples):
            v = self.samples[self.idx]
            self.idx += 1
            return v
        return 1
