#!/usr/bin/env python3
"""
BRAAVOS v0.2 Architecture Lab — Track 2A (Batch 1) Benchmark Harness.

Executes and verifies ALL 8 protocols across all 3 cycle-accurate 60 MHz simulators:
  1. UART (8N1 TX)
  2. SPI (Mode-0 Full-Duplex MOSI+MISO)
  3. Full I2C (Open-Drain START/STOP/ACK + 25-cycle Clock Stretch + CLC STOP check)
  4. CAN 2.0A (5-bit Dynamic Stuffing + Live Arbitration Win & Loss + Hardware CRC-15)
  5. USB 1.1 Low-Speed (1.5 Mbps NRZI + 6-ones Stuffing + CRC-16 + SE0 + Turnaround + RX ACK)
  6. 10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit + CRC-32)
  7. ARM SWD (8-bit Req + 1-cycle Hi-Z Turnaround + 3-bit ACK + 32-bit RDATA + Parity)
  8. 1-Wire (Real 60 MHz Pulse-Width: 480 us Reset + Presence + Write 0xCC + Read 0x5A)

Plus:
  - Candidate 1: Pin-CLC 1-cycle hardware detection & trap verification
  - Candidate 2: Brutally honest Raw Pure-FSM vs Factored SRAM-FSM & sram_latency=1 vs 2 testing
  - Candidate 3: 2nd-SRAM 512x16 RLE Logic Analyzer bit-exact verification + Glitch Fuzzer tests
  - Max achievable wire Mbps stress tests at 60 MHz for every candidate
"""

import inspect
import json
import sys
from typing import Any, Callable, Dict, List, Optional, Tuple

from wire_bus import (
    CLK_HZ,
    CANPeerNode,
    I2CTargetPeer,
    OneWireSlavePeer,
    SPISlavePeer,
    SWDTargetPeer,
    USBLSDevicePeer,
    WireBus,
    crc15_can,
    crc16_usb,
    crc32_eth,
    decode_can20a,
    decode_eth_10baset,
    decode_i2c,
    decode_onewire,
    decode_spi_full_duplex,
    decode_swd,
    decode_uart,
    decode_usb_ls,
)
from sim_c1_vliw_clc import (
    CLCConfig,
    PinCLCBank,
    VLIWBitEngine,
    build_c1_can20a,
    build_c1_eth_10baset,
    build_c1_i2c,
    build_c1_onewire,
    build_c1_spi,
    build_c1_swd,
    build_c1_uart,
    build_c1_usb_ls,
    make_lut4,
)
from sim_c2_sram_fsm import (
    SRAMFSMEngine,
    analyze_c2_state_explosion,
    build_c2_can20a,
    build_c2_eth_10baset,
    build_c2_i2c,
    build_c2_onewire,
    build_c2_spi,
    build_c2_swd,
    build_c2_uart,
    build_c2_usb_ls,
)
from sim_c3_xmos_la import (
    GlitchRule,
    SRAM512x16GlitchFuzzer,
    SRAM512x16LogicAnalyzer,
    XMOSTimestampEngine,
    build_c3_can20a,
    build_c3_eth_10baset,
    build_c3_i2c,
    build_c3_onewire,
    build_c3_spi,
    build_c3_swd,
    build_c3_uart,
    build_c3_usb_ls,
)


def pack_can_tx_words(can_id: int, data: List[int]) -> List[int]:
    """
    Pack CAN 2.0A fields MSB-first into 8-bit bytes for shifting:
    11-bit ID + RTR(0) + IDE(0) + r0(0) + DLC(4b) = 18 bits, followed by data bytes.
    Wait: since engines shift 11 bits then 7+8*N bits, let's pack a single bit-stream
    as bytes MSB-first cleanly!
    Bits: [ID[10:0] (11b), RTR(0), IDE(0), r0(0), DLC[3:0] (4b), DATA bytes...]
    Total bits before CRC = 11 + 7 + 8*len(data) = 18 + 8*N.
    With 16-bit shift? Easier: pack as 11-bit + 7-bit? No, engines have 8-bit autopull!
    18 + 16 = 34 bits => 5 bytes (40 bits, last 6 bits unused because loop stops at 34 bits!).
    """
    bits: List[int] = []
    for i in range(10, -1, -1):
        bits.append((can_id >> i) & 1)
    bits.extend([0, 0, 0])  # RTR=0, IDE=0, r0=0
    dlc = len(data)
    for i in range(3, -1, -1):
        bits.append((dlc >> i) & 1)
    for byte in data:
        for i in range(7, -1, -1):
            bits.append((byte >> i) & 1)
    while len(bits) % 8 != 0:
        bits.append(0)
    out = []
    for i in range(0, len(bits), 8):
        v = 0
        for j in range(8):
            v = (v << 1) | bits[i + j]
        out.append(v)
    return out


def count_builder_loc(fn) -> int:
    """Count non-empty, non-comment code lines inside a protocol builder function."""
    lines = inspect.getsource(fn).splitlines()
    code_lines = []
    in_doc = False
    for line in lines[1:]:
        s = line.strip()
        if s.startswith('"""') or s.startswith("'''"):
            if s.count('"""') == 1 or s.count("'''") == 1:
                in_doc = not in_doc
            continue
        if in_doc or not s or s.startswith("#"):
            continue
        code_lines.append(s)
    return len(code_lines)


def run_sim_loop(bus: WireBus, dut_step: Callable[[int], None],
                 peer_step: Optional[Callable[[int], None]],
                 done_fn: Callable[[], bool],
                 max_cycles: int,
                 extra_step: Optional[Callable[[int, int], None]] = None,
                 post_step: Optional[Callable[[int], None]] = None,
                 post_cycles: int = 20):
    """Unified cycle-accurate 60 MHz simulation loop."""
    extra_rem = post_cycles
    for cyc in range(max_cycles):
        val = bus.resolve()
        if extra_step is not None:
            extra_step(val, cyc)
        dut_step(val)
        if peer_step is not None:
            peer_step(val)
        bus.record_cycle()
        if post_step is not None:
            post_step(bus.bus_val)
        if done_fn():
            extra_rem -= 1
            if extra_rem <= 0:
                break


# =============================================================================
# CANDIDATE 1: VLIW-DSP Bit-Engine + Pin-CLC Benchmark Suite
# =============================================================================

def test_c1_all() -> Dict[str, Any]:
    results = {}

    # 1. UART (8N1 TX @ 1 Mbps, plus max speed check)
    bus = WireBus(pullup_mask=0xFF)
    drv = bus.register_driver("dut", out=0xFF, oe=0x01)
    clc = PinCLCBank()
    eng = VLIWBitEngine(drv, clc, tx_pin=0, div=60, msb_first=False, shift_bits=8, autopull=True)
    prog = build_c1_uart(2)
    eng.load_program(prog)
    eng.tx_fifo = [0x55, 0xA3]
    run_sim_loop(bus, eng.step, None, lambda: eng.halted, 3000)
    decoded = decode_uart(bus.trace, pin=0, bit_clocks=60)
    assert decoded == [0x55, 0xA3], f"C1 UART mismatch: {decoded}"
    results["UART"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                       "loc": count_builder_loc(build_c1_uart), "rate_mbps": 1.0,
                       "detail": f"TX {[hex(x) for x in decoded]}"}

    # 2. SPI Full-Duplex Mode-0
    bus = WireBus(pullup_mask=0x08)  # CS_n (pin 3) pullup
    drv = bus.register_driver("dut", out=0x08, oe=0x0B)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = SPISlavePeer(pdrv, sck_pin=0, mosi_pin=1, miso_pin=2, cs_pin=3, tx_bytes=[0x5A, 0xC3])
    clc = PinCLCBank()
    eng = VLIWBitEngine(drv, clc, tx_pin=1, rx_pin=2, ss_pin=0, aux_pin=3,
                        div=2, msb_first=True, shift_bits=8, autopull=True, autopush=True)
    prog = build_c1_spi(2)
    eng.load_program(prog)
    eng.tx_fifo = [0xA5, 0x3C]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 500)
    mosi, miso = decode_spi_full_duplex(bus.trace)
    assert mosi == [0xA5, 0x3C], f"C1 SPI MOSI mismatch: {mosi}"
    assert miso == [0x5A, 0xC3], f"C1 SPI MISO mismatch: {miso}"
    assert eng.rx_fifo == [0x5A, 0xC3], f"C1 SPI RX FIFO mismatch: {eng.rx_fifo}"
    # div=2 => 15 MHz SCK (2 clks low, 2 clks high -> clean slave MISO turnaround)
    results["SPI"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                      "loc": count_builder_loc(build_c1_spi), "rate_mbps": 15.0,
                      "detail": f"Full-duplex @ 15 Mbps SCK! RX={[hex(x) for x in eng.rx_fifo]}"}

    # 3. Full I2C (Open-Drain + START/STOP + ACK + 25-cycle Clock Stretch + CLC0 STOP detect!)
    bus = WireBus(pullup_mask=0x03, od_mask=0x03)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = I2CTargetPeer(pdrv, sda_pin=0, scl_pin=1, addr=0x50, stretch_cycles=25)
    clc = PinCLCBank()
    # Program CLC0 to detect I2C_STOP in 1 cycle: SCL==1 & prev_SCL==1 & prev_SDA==0 & SDA==1
    clc.configure(0, CLCConfig(
        enabled=True, name="I2C_STOP",
        inputs=(("pin", 0), ("prev_pin", 0), ("pin", 1), ("prev_pin", 1)),
        lut16=make_lut4(lambda sda, psda, scl, pscl: sda == 1 and psda == 0 and scl == 1 and pscl == 1),
        sustain_cycles=1,
    ))
    eng = VLIWBitEngine(drv, clc, tx_pin=0, rx_pin=0, ss_pin=1, div=15,
                        msb_first=True, shift_bits=8, autopull=True, autopush=False)
    prog = build_c1_i2c(2)
    eng.load_program(prog)
    eng.tx_fifo = [0xA0, 0x5A]  # addr 0x50 + W=0, data 0x5A
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 4000,
                 extra_step=lambda v, c: clc.step(v, c))
    ev = decode_i2c(bus.trace)
    assert bus.od_violations == 0, f"C1 I2C OD violation: {bus.od_violations}"
    assert ev["starts"] == 1 and ev["stops"] == 1, f"C1 I2C framing: {ev}"
    assert ev["bytes"] == [0xA0, 0x5A] and ev["acks"] == [True, True], f"C1 I2C data/acks: {ev}"
    assert peer.rx_bytes == [0x5A], f"C1 I2C peer RX: {peer.rx_bytes}"
    assert len(clc.fire_cycles[0]) == 1, f"C1 CLC0 failed to detect I2C_STOP: {clc.fire_cycles[0]}"
    results["I2C"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                      "loc": count_builder_loc(build_c1_i2c), "rate_mbps": 1.0,
                      "detail": f"OD=clean, Stretch=25cyc OK, CLC0 STOP @ cyc {clc.fire_cycles[0][0]}"}

    # 4. CAN 2.0A (5-bit Stuffing + Arbitration Win & Loss + Hardware CRC-15)
    # 4a: DUT wins arbitration (0x123 vs peer 0x127)
    bus = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = CANPeerNode(pdrv, pin=0, bit_clocks=60, arb_id=0x127, arb_data=[0xAA], send_ack=True)
    clc = PinCLCBank()
    eng = VLIWBitEngine(drv, clc, tx_pin=0, rx_pin=0, div=30, msb_first=True, shift_bits=8, autopull=True)
    eng.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    prog = build_c1_can20a(2)
    eng.load_program(prog)
    eng.tx_fifo = pack_can_tx_words(0x123, [0x00, 0xFF])
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 10000)
    dec = decode_can20a(bus.trace, pin=0, bit_clocks=60)
    assert bus.od_violations == 0
    assert dec["id"] == 0x123 and dec["data"] == [0x00, 0xFF] and dec["ack"], f"C1 CAN win fail: {dec}"
    assert peer.lost_arb and not eng.collision
    assert dec["stuff_bits"] >= 3, f"Expected >=3 CAN stuff bits, got {dec['stuff_bits']}"

    # 4b: DUT loses arbitration (0x127 vs peer 0x123) and releases bus without corrupting peer!
    bus2 = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv2 = bus2.register_driver("dut", out=0x00, oe=0x00)
    pdrv2 = bus2.register_driver("peer", out=0x00, oe=0x00)
    peer2 = CANPeerNode(pdrv2, pin=0, bit_clocks=60, arb_id=0x123, arb_data=[0x55], send_ack=False)
    eng2 = VLIWBitEngine(drv2, PinCLCBank(), tx_pin=0, rx_pin=0, div=30, msb_first=True, shift_bits=8, autopull=True)
    eng2.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    eng2.load_program(prog)
    eng2.tx_fifo = pack_can_tx_words(0x127, [0x00, 0xFF])
    run_sim_loop(bus2, eng2.step, peer2.step, lambda: eng2.halted and not peer2.active, 10000)
    dec2 = decode_can20a(bus2.trace, pin=0, bit_clocks=60)
    assert eng2.collision, "C1 CAN failed to detect arbitration loss!"
    assert dec2["id"] == 0x123 and dec2["data"] == [0x55], f"C1 CAN losing node corrupted winner: {dec2}"
    results["CAN 2.0A"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                           "loc": count_builder_loc(build_c1_can20a), "rate_mbps": 1.0,
                           "detail": f"ID=0x123 CRC=0x{dec['crc']:04x} stuff={dec['stuff_bits']}b ArbWin+Loss OK"}

    # 5. USB 1.1 Low-Speed (1.5 Mbps NRZI + 6-ones stuffing + SE0 + Turnaround + RX ACK via CLC2 trap!)
    bus = WireBus(pullup_mask=0x02)  # LS pullup on D- (pin 1) => idle J=(0,1)
    drv = bus.register_driver("dut", out=0x02, oe=0x03)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = USBLSDevicePeer(pdrv, dp_pin=0, dm_pin=1, bit_clocks=40)
    clc = PinCLCBank()
    # Program CLC2 to detect USB SE0 (D+==0 & D-==0) sustained >= 20 clocks -> 1-cycle trap!
    clc.configure(2, CLCConfig(
        enabled=True, name="USB_SE0",
        inputs=(("pin", 0), ("pin", 1), ("const", 0), ("const", 0)),
        lut16=make_lut4(lambda dp, dm, _a, _b: dp == 0 and dm == 0),
        sustain_cycles=20,
    ))
    eng = VLIWBitEngine(drv, clc, dp_pin=0, dm_pin=1, div=20, msb_first=False, shift_bits=8,
                        autopull=True, autopush=True)
    eng.crc.configure(width=16, poly=0xA001, init=0xFFFF, reflected=True, xor_out=0xFFFF)
    prog = build_c1_usb_ls(2)
    eng.load_program(prog)
    eng.tx_fifo = [0x80, 0xC3, 0xFF, 0x7F]  # SYNC(0x80), DATA0(0xC3), payload [0xFF, 0x7F] (>6 1s!)
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 6000,
                 extra_step=lambda v, c: clc.step(v, c))
    pkts = decode_usb_ls(bus.trace, dp_pin=0, dm_pin=1, bit_clocks=40)
    assert bus.contention_violations == 0, f"C1 USB contention: {bus.contention_violations}"
    assert len(pkts) == 2, f"C1 USB expected 2 packets (DATA0 + ACK), got {len(pkts)}"
    assert pkts[0]["pid"] == 0xC3 and pkts[0]["data"] == [0xFF, 0x7F] and pkts[0]["stuff_bits"] >= 2
    assert pkts[1]["pid"] == 0xD2
    assert eng.rx_fifo == [0x80, 0xD2], f"C1 USB RX ACK mismatch: {[hex(x) for x in eng.rx_fifo]}"
    assert eng.clc_traps_taken == 1, "C1 USB CLC2 SE0 trap did not fire!"
    results["USB 1.1 LS"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                             "loc": count_builder_loc(build_c1_usb_ls), "rate_mbps": 1.5,
                             "detail": f"DATA0 stuff={pkts[0]['stuff_bits']}b + Turnaround + RX ACK(0xD2) via CLC2 trap"}

    # 6. 10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit + CRC-32!)
    bus = WireBus(pullup_mask=0x00)
    drv = bus.register_driver("dut", out=0x00, oe=0x01)
    clc = PinCLCBank()
    eng = VLIWBitEngine(drv, clc, tx_pin=0, div=3, msb_first=False, shift_bits=8, autopull=True)
    eng.crc.configure(width=32, poly=0xEDB88320, init=0xFFFFFFFF, reflected=True, xor_out=0xFFFFFFFF)
    prog = build_c1_eth_10baset(4)
    eng.load_program(prog)
    eng.tx_fifo = [0x55, 0x55, 0xD5, 0xDE, 0xAD, 0xBE, 0xEF]
    run_sim_loop(bus, eng.step, None, lambda: eng.halted, 2000)
    dec = decode_eth_10baset(bus.trace, pin=0, half_bit_clocks=3)
    assert dec["payload"] == [0xDE, 0xAD, 0xBE, 0xEF], f"C1 10BASE-T payload mismatch: {dec}"
    results["10BASE-T"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                           "loc": count_builder_loc(build_c1_eth_10baset), "rate_mbps": 10.0,
                           "detail": f"10 Mbps (3 clk/half-bit) CRC32=0x{dec['crc32']:08x}, 0 hardcoded Manchester!"}

    # 7. ARM SWD (8-bit Req + 1-cycle Hi-Z Turnaround + ACK + 32-bit RDATA + Parity)
    bus = WireBus(pullup_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x03)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = SWDTargetPeer(pdrv, swdio_pin=0, swclk_pin=1, rdata=0x2BA01477)
    clc = PinCLCBank()
    eng = VLIWBitEngine(drv, clc, tx_pin=0, rx_pin=0, ss_pin=1, div=4,
                        msb_first=False, shift_bits=8, autopull=True, autopush=False)
    prog = build_c1_swd()
    eng.load_program(prog)
    eng.tx_fifo = [0xA5]  # Read DP IDCODE request
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 2000)
    dec = decode_swd(bus.trace, bus.oe_trace, swdio_pin=0, swclk_pin=1)
    assert bus.contention_violations == 0
    assert dec["request"] == 0xA5 and dec["ack"] == 0b001 and dec["rdata"] == 0x2BA01477
    assert eng.rx_fifo[1] == 0x2BA01477, f"C1 SWD RX RDATA mismatch: {[hex(x) for x in eng.rx_fifo]}"
    results["ARM SWD"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                          "loc": count_builder_loc(build_c1_swd), "rate_mbps": 7.5,
                          "detail": f"0 contention, ACK=OK, IDCODE=0x{eng.rx_fifo[1]:08x}"}

    # 8. 1-Wire (Real 60 MHz Timing: 480 us Reset + Presence + Write 0xCC + Read 0x5A)
    bus = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = OneWireSlavePeer(pdrv, dq_pin=0, tx_byte=0x5A, clks_per_us=60)
    clc = PinCLCBank()
    eng = VLIWBitEngine(drv, clc, tx_pin=0, rx_pin=0, div=60, msb_first=False,
                        shift_bits=8, autopull=True, autopush=True)
    prog = build_c1_onewire()
    eng.load_program(prog)
    eng.tx_fifo = [0xCC]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 150_000)
    dec = decode_onewire(bus.trace, dq_pin=0, clks_per_us=60)
    assert bus.od_violations == 0
    assert dec["tx_byte"] == 0xCC and dec["rx_byte"] == 0x5A
    assert eng.rx_fifo[0] == 0, f"C1 1-Wire presence bit expected 0, got {eng.rx_fifo[0]}"
    assert eng.rx_fifo[1] == 0x5A, f"C1 1-Wire RX byte mismatch: {[hex(x) for x in eng.rx_fifo]}"
    results["1-Wire"] = {"pass": True, "words": len(prog), "bits": len(prog) * 32,
                         "loc": count_builder_loc(build_c1_onewire), "rate_mbps": 0.015,
                         "detail": f"Reset={dec['reset_us']:.0f}us Pres={dec['presence_us']:.0f}us TX=0xCC RX=0x5A"}

    # Max wire speed stress test: UART/NRZ @ div=1 (60 Mbps) + Manchester @ div=1 (30 Mbps)!
    bus_fast = WireBus(pullup_mask=0xFF)
    drv_fast = bus_fast.register_driver("dut", out=0xFF, oe=0x01)
    eng_fast = VLIWBitEngine(drv_fast, PinCLCBank(), tx_pin=0, div=1, msb_first=False, shift_bits=8, autopull=True)
    eng_fast.load_program(build_c1_uart(2))
    eng_fast.tx_fifo = [0x55, 0xA3]
    run_sim_loop(bus_fast, eng_fast.step, None, lambda: eng_fast.halted, 200)
    assert decode_uart(bus_fast.trace, pin=0, bit_clocks=1) == [0x55, 0xA3]

    bus_m = WireBus(pullup_mask=0x00)
    drv_m = bus_m.register_driver("dut", out=0x00, oe=0x01)
    eng_m = VLIWBitEngine(drv_m, PinCLCBank(), tx_pin=0, div=1, msb_first=False, shift_bits=8, autopull=True)
    eng_m.crc.configure(width=32, poly=0xEDB88320, init=0xFFFFFFFF, reflected=True, xor_out=0xFFFFFFFF)
    eng_m.load_program(build_c1_eth_10baset(4))
    eng_m.tx_fifo = [0x55, 0x55, 0xD5, 0xDE, 0xAD, 0xBE, 0xEF]
    run_sim_loop(bus_m, eng_m.step, None, lambda: eng_m.halted, 400)
    assert decode_eth_10baset(bus_m.trace, pin=0, half_bit_clocks=1)["payload"] == [0xDE, 0xAD, 0xBE, 0xEF]

    return {"protocols": results, "max_wire_mbps": 60.0, "max_spi_mbps": 15.0, "max_manch_mbps": 30.0}


# =============================================================================
# CANDIDATE 2: SRAM-Backed Programmable FSM (Non-CPU!) Benchmark Suite
# =============================================================================

def test_c2_all(sram_latency: int = 1) -> Dict[str, Any]:
    results = {}

    # 1. UART 8N1 TX
    bus = WireBus(pullup_mask=0xFF)
    drv = bus.register_driver("dut", out=0xFF, oe=0x01)
    tbl, nst, nlines, cfg = build_c2_uart(2)
    eng = SRAMFSMEngine(drv, p0=0, msb_first=False, shift_bits=8, autopull=True, sram_latency=sram_latency)
    eng.c_presets = cfg["c"]
    eng.t_presets = [max(0, t - (sram_latency - 1)) for t in cfg["t"]]
    eng.run = cfg["run_init"]
    eng.load_table(tbl)
    eng.tx_fifo = [0x55, 0xA3]
    run_sim_loop(bus, eng.step, None, lambda: eng.halted, 3000)
    dec = decode_uart(bus.trace, pin=0, bit_clocks=60)
    assert dec == [0x55, 0xA3], f"C2 UART mismatch: {dec}"
    results["UART"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                       "loc": nlines, "rate_mbps": 1.0, "detail": f"TX {[hex(x) for x in dec]}, {nst} states"}

    # 2. SPI Full-Duplex Mode-0
    bus = WireBus(pullup_mask=0x08)
    drv = bus.register_driver("dut", out=0x08, oe=0x0B)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = SPISlavePeer(pdrv, sck_pin=1, mosi_pin=0, miso_pin=2, cs_pin=3, tx_bytes=[0x5A, 0xC3])
    tbl, nst, nlines, cfg = build_c2_spi(2)
    eng = SRAMFSMEngine(drv, p0=0, p1=1, p2=2, p3=3, msb_first=True, shift_bits=8,
                        autopull=True, autopush=True, sram_latency=sram_latency)
    eng.c_presets = cfg["c"]
    eng.t_presets = [max(0, t - (sram_latency - 1)) for t in cfg["t"]]
    eng.load_table(tbl)
    eng.tx_fifo = [0xA5, 0x3C]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 1000)
    mosi, miso = decode_spi_full_duplex(bus.trace, sck_pin=1, mosi_pin=0, miso_pin=2, cs_pin=3)
    assert mosi == [0xA5, 0x3C] and miso == [0x5A, 0xC3] and eng.rx_fifo == [0x5A, 0xC3]
    results["SPI"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                      "loc": nlines, "rate_mbps": 7.5, "detail": f"Full-duplex RX={[hex(x) for x in eng.rx_fifo]}, {nst} states"}

    # 3. Full I2C (Open-Drain + START/STOP + ACK + 25-cycle Clock Stretch)
    bus = WireBus(pullup_mask=0x03, od_mask=0x03)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = I2CTargetPeer(pdrv, sda_pin=0, scl_pin=1, addr=0x50, stretch_cycles=25)
    tbl, nst, nlines, cfg = build_c2_i2c(2)
    eng = SRAMFSMEngine(drv, p0=0, p1=1, msb_first=True, shift_bits=8, autopull=True, sram_latency=sram_latency)
    eng.c_presets = cfg["c"]
    eng.t_presets = [max(0, t - (sram_latency - 1)) for t in cfg["t"]]
    eng.run = cfg["run_init"]
    eng.load_table(tbl)
    eng.tx_fifo = [0xA0, 0x5A]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 5000)
    ev = decode_i2c(bus.trace)
    assert bus.od_violations == 0
    assert ev["starts"] == 1 and ev["stops"] == 1 and ev["bytes"] == [0xA0, 0x5A] and ev["acks"] == [True, True]
    assert peer.rx_bytes == [0x5A]
    results["I2C"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                      "loc": nlines, "rate_mbps": 1.0, "detail": f"OD=clean, Stretch=25cyc OK, {nst} states"}

    # 4. CAN 2.0A (5-bit Stuffing + Arbitration Win & Loss + CRC-15, ZERO hardcoded stuffer!)
    bus = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = CANPeerNode(pdrv, pin=0, bit_clocks=60, arb_id=0x127, arb_data=[0xAA], send_ack=True)
    tbl, nst, nlines, cfg = build_c2_can20a(2)
    eng = SRAMFSMEngine(drv, p0=0, msb_first=True, shift_bits=8, autopull=True, sram_latency=sram_latency)
    eng.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    eng.c_presets = cfg["c"]
    # Adjust for sram_latency: 2 transitions per bit => 60 - 2*lat; half-bit => 30 - lat
    eng.t_presets = [60 - 2 * sram_latency, 30 - sram_latency, 0, 0]
    eng.run_limit = cfg["run_limit"]
    eng.load_table(tbl)
    eng.tx_fifo = pack_can_tx_words(0x123, [0x00, 0xFF])
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 10000)
    dec = decode_can20a(bus.trace, pin=0, bit_clocks=60)
    assert bus.od_violations == 0 and dec["id"] == 0x123 and dec["data"] == [0x00, 0xFF] and dec["ack"]
    assert peer.lost_arb and not eng.arb_lost

    # 4b: Arbitration loss check
    bus2 = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv2 = bus2.register_driver("dut", out=0x00, oe=0x00)
    pdrv2 = bus2.register_driver("peer", out=0x00, oe=0x00)
    peer2 = CANPeerNode(pdrv2, pin=0, bit_clocks=60, arb_id=0x123, arb_data=[0x55], send_ack=False)
    eng2 = SRAMFSMEngine(drv2, p0=0, msb_first=True, shift_bits=8, autopull=True, sram_latency=sram_latency)
    eng2.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    eng2.c_presets = cfg["c"]
    eng2.t_presets = [60 - 2 * sram_latency, 30 - sram_latency, 0, 0]
    eng2.run_limit = cfg["run_limit"]
    eng2.load_table(tbl)
    eng2.tx_fifo = pack_can_tx_words(0x127, [0x00, 0xFF])
    run_sim_loop(bus2, eng2.step, peer2.step, lambda: eng2.halted and not peer2.active, 10000)
    dec2 = decode_can20a(bus2.trace, pin=0, bit_clocks=60)
    assert eng2.arb_lost and dec2["id"] == 0x123 and dec2["data"] == [0x55]
    results["CAN 2.0A"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                           "loc": nlines, "rate_mbps": 1.0,
                           "detail": f"0 hardcoded stuffer! {nst} states ({nst*4}/512 entries), stuff={dec['stuff_bits']}b, ArbWin+Loss OK"}

    # 5. USB 1.1 Low-Speed (1.5 Mbps NRZI + 6-ones stuffing + SE0 + Turnaround + RX ACK, ZERO hardcoded NRZI!)
    bus = WireBus(pullup_mask=0x02)
    drv = bus.register_driver("dut", out=0x02, oe=0x03)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = USBLSDevicePeer(pdrv, dp_pin=0, dm_pin=1, bit_clocks=40)
    tbl, nst, nlines, cfg = build_c2_usb_ls(2)
    eng = SRAMFSMEngine(drv, p0=0, p1=1, msb_first=False, shift_bits=8,
                        autopull=True, autopush=True, sram_latency=sram_latency)
    eng.crc.configure(width=16, poly=0xA001, init=0xFFFF, reflected=True, xor_out=0xFFFF)
    eng.c_presets = cfg["c"]
    eng.t_presets = [40 - 2 * sram_latency, 80 - sram_latency, 40 - sram_latency, 20 - sram_latency]
    eng.run_limit = cfg["run_limit"]
    eng.load_table(tbl)
    eng.tx_fifo = [0x80, 0xC3, 0xFF, 0x7F]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 6000)
    pkts = decode_usb_ls(bus.trace, dp_pin=0, dm_pin=1, bit_clocks=40)
    assert bus.contention_violations == 0
    assert len(pkts) == 2 and pkts[0]["data"] == [0xFF, 0x7F] and pkts[1]["pid"] == 0xD2
    assert eng.rx_fifo == [0x80, 0xD2], f"C2 USB RX ACK mismatch: {[hex(x) for x in eng.rx_fifo]}"
    results["USB 1.1 LS"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                             "loc": nlines, "rate_mbps": 1.5,
                             "detail": f"0 hardcoded NRZI/stuff! {nst} states ({nst*4}/512 entries), RX ACK=0xD2"}

    # 6. 10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit!)
    bus = WireBus(pullup_mask=0x00)
    drv = bus.register_driver("dut", out=0x00, oe=0x01)
    tbl, nst, nlines, cfg = build_c2_eth_10baset(4, sram_latency=sram_latency)
    eng = SRAMFSMEngine(drv, p0=0, msb_first=False, shift_bits=8, autopull=True, sram_latency=sram_latency)
    eng.crc.configure(width=32, poly=0xEDB88320, init=0xFFFFFFFF, reflected=True, xor_out=0xFFFFFFFF)
    eng.c_presets = cfg["c"]
    eng.t_presets = cfg["t"]
    eng.load_table(tbl)
    eng.tx_fifo = [0x55, 0x55, 0xD5, 0xDE, 0xAD, 0xBE, 0xEF]
    run_sim_loop(bus, eng.step, None, lambda: eng.halted, 2000)
    try:
        dec = decode_eth_10baset(bus.trace, pin=0, half_bit_clocks=3)
        assert dec["payload"] == [0xDE, 0xAD, 0xBE, 0xEF]
        results["10BASE-T"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                               "loc": nlines, "rate_mbps": 10.0,
                               "detail": f"10 Mbps (lat={sram_latency}), {nst} states, CRC32=0x{dec['crc32']:08x}"}
    except AssertionError as e:
        results["10BASE-T"] = {"pass": False, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                               "loc": nlines, "rate_mbps": 0.0, "detail": f"FAIL (lat={sram_latency}): {e}"}

    # 7. ARM SWD
    bus = WireBus(pullup_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x03)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = SWDTargetPeer(pdrv, swdio_pin=0, swclk_pin=1, rdata=0x2BA01477)
    tbl, nst, nlines, cfg = build_c2_swd()
    eng = SRAMFSMEngine(drv, p0=0, p1=1, msb_first=False, shift_bits=8, autopull=True,
                        autopush=False, sram_latency=sram_latency)
    eng.c_presets = cfg["c"]
    eng.t_presets = [max(0, t - (sram_latency - 1)) for t in cfg["t"]]
    eng.load_table(tbl)
    eng.tx_fifo = [0xA5]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 2000)
    dec = decode_swd(bus.trace, bus.oe_trace, swdio_pin=0, swclk_pin=1)
    assert bus.contention_violations == 0
    assert dec["request"] == 0xA5 and dec["ack"] == 0b001 and dec["rdata"] == 0x2BA01477
    assert eng.rx_fifo[1] == 0x2BA01477, f"C2 SWD RX RDATA mismatch: {[hex(x) for x in eng.rx_fifo]}"
    results["ARM SWD"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                          "loc": nlines, "rate_mbps": 6.0, "detail": f"0 contention, IDCODE=0x{eng.rx_fifo[1]:08x}, {nst} states"}

    # 8. 1-Wire (Real 60 MHz Timing)
    bus = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = OneWireSlavePeer(pdrv, dq_pin=0, tx_byte=0x5A, clks_per_us=60)
    tbl, nst, nlines, cfg = build_c2_onewire()
    eng = SRAMFSMEngine(drv, p0=0, msb_first=False, shift_bits=8, autopull=True,
                        autopush=True, sram_latency=sram_latency)
    eng.c_presets = cfg["c"]
    eng.t_presets = [max(0, t - (sram_latency - 1)) for t in cfg["t"]]
    eng.load_table(tbl)
    eng.tx_fifo = [0xCC]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 150_000)
    dec = decode_onewire(bus.trace, dq_pin=0, clks_per_us=60)
    assert bus.od_violations == 0
    assert dec["tx_byte"] == 0xCC and dec["rx_byte"] == 0x5A
    assert eng.rx_fifo[0] == 0 and eng.rx_fifo[1] == 0x5A
    results["1-Wire"] = {"pass": True, "states": nst, "words": nst * 4, "bits": nst * 4 * 32,
                         "loc": nlines, "rate_mbps": 0.015,
                         "detail": f"Reset={dec['reset_us']:.0f}us TX=0xCC RX=0x5A, {nst} states (needed 4-preset timer chaining)"}

    # Empirical peak Manchester rate check (half_bit = sram_latency => 30 Mbps @ lat=1, 15 Mbps @ lat=2)
    bus_m = WireBus(pullup_mask=0x00)
    drv_m = bus_m.register_driver("dut", out=0x00, oe=0x01)
    tbl_m, _, _, cfg_m = build_c2_eth_10baset(4, sram_latency=sram_latency)
    eng_m = SRAMFSMEngine(drv_m, p0=0, msb_first=False, shift_bits=8, autopull=True, sram_latency=sram_latency)
    eng_m.crc.configure(width=32, poly=0xEDB88320, init=0xFFFFFFFF, reflected=True, xor_out=0xFFFFFFFF)
    eng_m.c_presets = cfg_m["c"]
    eng_m.t_presets = [0, 0, 0, 0]
    eng_m.load_table(tbl_m)
    eng_m.tx_fifo = [0x55, 0x55, 0xD5, 0xDE, 0xAD, 0xBE, 0xEF]
    run_sim_loop(bus_m, eng_m.step, None, lambda: eng_m.halted, 600)
    assert decode_eth_10baset(bus_m.trace, pin=0, half_bit_clocks=sram_latency)["payload"] == [0xDE, 0xAD, 0xBE, 0xEF]

    max_nrz = 60.0 / sram_latency
    max_manch = 30.0 / sram_latency
    return {
        "protocols": results,
        "sram_latency": sram_latency,
        "max_wire_mbps": max_nrz,
        "max_spi_mbps": 15.0,
        "max_manch_mbps": max_manch,
        "explosion_analysis": analyze_c2_state_explosion(),
    }


# =============================================================================
# CANDIDATE 3: XMOS Timestamped Event Engine + 2nd-SRAM LA / Glitch Fuzzer
# =============================================================================

def test_c3_all() -> Dict[str, Any]:
    results = {}
    la_stats = {}

    def verify_la(name: str, bus: WireBus, la: SRAM512x16LogicAnalyzer):
        st = la.stats()
        recon = la.decompress()
        # Verify 100% cycle-for-cycle bit-exact reconstruction of the captured prefix!
        expected = [v & 0xFF for v in bus.trace[:len(recon)]]
        assert recon == expected, f"C3 LA reconstruction mismatch on {name}!"
        la_stats[name] = st
        return st

    # 1. UART 8N1 TX + RLE Logic Analyzer capture
    bus = WireBus(pullup_mask=0xFF)
    drv = bus.register_driver("dut", out=0xFF, oe=0x01)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=0, msb_first=False, shift_bits=8, autopull=True)
    prog = build_c3_uart(60, 2)
    eng.load_program(prog)
    eng.tx_fifo = [0x55, 0xA3]
    run_sim_loop(bus, eng.step, None, lambda: eng.halted, 3000,
                 post_step=la.step)
    dec = decode_uart(bus.trace, pin=0, bit_clocks=60)
    assert dec == [0x55, 0xA3]
    lst = verify_la("UART", bus, la)
    results["UART"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                       "loc": count_builder_loc(build_c3_uart), "rate_mbps": 1.0,
                       "detail": f"TX {[hex(x) for x in dec]}, LA={lst['sram_words_used']}w ({lst['compression_ratio']}x RLE)"}

    # 2. SPI Full-Duplex Mode-0
    bus = WireBus(pullup_mask=0x08)
    drv = bus.register_driver("dut", out=0x08, oe=0x0B)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = SPISlavePeer(pdrv, sck_pin=0, mosi_pin=1, miso_pin=2, cs_pin=3, tx_bytes=[0x5A, 0xC3])
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=1, rx_pin=2, clk_pin=0, aux_pin=3,
                              msb_first=True, shift_bits=8, autopull=True, autopush=True)
    prog = build_c3_spi(3, 2)
    eng.load_program(prog)
    eng.tx_fifo = [0xA5, 0x3C]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 500,
                 post_step=la.step)
    mosi, miso = decode_spi_full_duplex(bus.trace)
    assert mosi == [0xA5, 0x3C] and miso == [0x5A, 0xC3] and eng.rx_fifo == [0x5A, 0xC3]
    lst = verify_la("SPI", bus, la)
    results["SPI"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                      "loc": count_builder_loc(build_c3_spi), "rate_mbps": 10.0,
                      "detail": f"Full-duplex @ 10 Mbps SCK, RX={[hex(x) for x in eng.rx_fifo]}, LA={lst['sram_words_used']}w"}

    # 3. Full I2C (Open-Drain + START/STOP + ACK + 25-cycle Clock Stretch)
    bus = WireBus(pullup_mask=0x03, od_mask=0x03)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = I2CTargetPeer(pdrv, sda_pin=0, scl_pin=1, addr=0x50, stretch_cycles=25)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=0, rx_pin=0, clk_pin=1, msb_first=True,
                              shift_bits=8, autopull=True, autopush=False)
    prog = build_c3_i2c(15, 2)
    eng.load_program(prog)
    eng.tx_fifo = [0xA0, 0x5A]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 4000,
                 post_step=la.step)
    ev = decode_i2c(bus.trace)
    assert bus.od_violations == 0
    assert ev["starts"] == 1 and ev["stops"] == 1 and ev["bytes"] == [0xA0, 0x5A] and ev["acks"] == [True, True]
    assert peer.rx_bytes == [0x5A]
    lst = verify_la("I2C", bus, la)
    results["I2C"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                      "loc": count_builder_loc(build_c3_i2c), "rate_mbps": 1.0,
                      "detail": f"OD=clean, Stretch=25cyc OK, LA={lst['sram_words_used']}w ({lst['compression_ratio']}x RLE)"}

    # 4. CAN 2.0A (5-bit Stuffing + Arbitration Win & Loss + CRC-15)
    bus = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = CANPeerNode(pdrv, pin=0, bit_clocks=60, arb_id=0x127, arb_data=[0xAA], send_ack=True)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=0, rx_pin=0, msb_first=True, shift_bits=8, autopull=True)
    eng.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    prog = build_c3_can20a(60, 2)
    eng.load_program(prog)
    eng.tx_fifo = pack_can_tx_words(0x123, [0x00, 0xFF])
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 10000,
                 post_step=la.step)
    dec = decode_can20a(bus.trace, pin=0, bit_clocks=60)
    assert bus.od_violations == 0 and dec["id"] == 0x123 and dec["data"] == [0x00, 0xFF] and dec["ack"]
    assert peer.lost_arb and not eng.collision
    lst = verify_la("CAN 2.0A", bus, la)

    # 4b: Arbitration loss check
    bus2 = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv2 = bus2.register_driver("dut", out=0x00, oe=0x00)
    pdrv2 = bus2.register_driver("peer", out=0x00, oe=0x00)
    peer2 = CANPeerNode(pdrv2, pin=0, bit_clocks=60, arb_id=0x123, arb_data=[0x55], send_ack=False)
    eng2 = XMOSTimestampEngine(drv2, tx_pin=0, rx_pin=0, msb_first=True, shift_bits=8, autopull=True)
    eng2.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    eng2.load_program(prog)
    eng2.tx_fifo = pack_can_tx_words(0x127, [0x00, 0xFF])
    run_sim_loop(bus2, eng2.step, peer2.step, lambda: eng2.halted and not peer2.active, 10000)
    dec2 = decode_can20a(bus2.trace, pin=0, bit_clocks=60)
    assert eng2.collision and dec2["id"] == 0x123 and dec2["data"] == [0x55]
    results["CAN 2.0A"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                           "loc": count_builder_loc(build_c3_can20a), "rate_mbps": 1.0,
                           "detail": f"CRC=0x{dec['crc']:04x} stuff={dec['stuff_bits']}b ArbWin+Loss OK, LA={lst['sram_words_used']}w ({lst['compression_ratio']}x)"}

    # 5. USB 1.1 Low-Speed (1.5 Mbps NRZI + 6-ones stuffing + SE0 + Turnaround + XMOS SELECT_IN_AT RX!)
    bus = WireBus(pullup_mask=0x02)
    drv = bus.register_driver("dut", out=0x02, oe=0x03)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = USBLSDevicePeer(pdrv, dp_pin=0, dm_pin=1, bit_clocks=40)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, dp_pin=0, dm_pin=1, msb_first=False, shift_bits=8,
                              autopull=True, autopush=True)
    eng.crc.configure(width=16, poly=0xA001, init=0xFFFF, reflected=True, xor_out=0xFFFF)
    prog = build_c3_usb_ls(40, 2)
    eng.load_program(prog)
    eng.tx_fifo = [0x80, 0xC3, 0xFF, 0x7F]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 6000,
                 post_step=la.step)
    pkts = decode_usb_ls(bus.trace, dp_pin=0, dm_pin=1, bit_clocks=40)
    assert bus.contention_violations == 0
    assert len(pkts) == 2 and pkts[0]["data"] == [0xFF, 0x7F] and pkts[1]["pid"] == 0xD2
    assert eng.rx_fifo == [0x80, 0xD2], f"C3 USB RX ACK mismatch: {[hex(x) for x in eng.rx_fifo]}"
    lst = verify_la("USB 1.1 LS", bus, la)
    results["USB 1.1 LS"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                             "loc": count_builder_loc(build_c3_usb_ls), "rate_mbps": 1.5,
                             "detail": f"DATA0+Turnaround+RX ACK(0xD2) via SELECT_IN_AT, LA={lst['sram_words_used']}w ({lst['compression_ratio']}x)"}

    # 6. 10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit!)
    bus = WireBus(pullup_mask=0x00)
    drv = bus.register_driver("dut", out=0x00, oe=0x01)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=0, msb_first=False, shift_bits=8, autopull=True)
    eng.crc.configure(width=32, poly=0xEDB88320, init=0xFFFFFFFF, reflected=True, xor_out=0xFFFFFFFF)
    prog = build_c3_eth_10baset(3, 4)
    eng.load_program(prog)
    eng.tx_fifo = [0x55, 0x55, 0xD5, 0xDE, 0xAD, 0xBE, 0xEF]
    run_sim_loop(bus, eng.step, None, lambda: eng.halted, 2000,
                 post_step=la.step)
    dec = decode_eth_10baset(bus.trace, pin=0, half_bit_clocks=3)
    assert dec["payload"] == [0xDE, 0xAD, 0xBE, 0xEF]
    lst = verify_la("10BASE-T", bus, la)
    results["10BASE-T"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                           "loc": count_builder_loc(build_c3_eth_10baset), "rate_mbps": 10.0,
                           "detail": f"10 Mbps (2-entry timed queue!), CRC32=0x{dec['crc32']:08x}, LA={lst['sram_words_used']}w ({lst['compression_ratio']}x)"}

    # 7. ARM SWD
    bus = WireBus(pullup_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x03)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = SWDTargetPeer(pdrv, swdio_pin=0, swclk_pin=1, rdata=0x2BA01477)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=0, rx_pin=0, clk_pin=1, msb_first=False,
                              shift_bits=8, autopull=True, autopush=False)
    prog = build_c3_swd(5)
    eng.load_program(prog)
    eng.tx_fifo = [0xA5]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 2000,
                 post_step=la.step)
    dec = decode_swd(bus.trace, bus.oe_trace, swdio_pin=0, swclk_pin=1)
    assert bus.contention_violations == 0
    assert dec["request"] == 0xA5 and dec["ack"] == 0b001 and dec["rdata"] == 0x2BA01477
    assert eng.rx_fifo[1] == 0x2BA01477
    lst = verify_la("ARM SWD", bus, la)
    results["ARM SWD"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                          "loc": count_builder_loc(build_c3_swd), "rate_mbps": 6.0,
                          "detail": f"0 contention, IDCODE=0x{eng.rx_fifo[1]:08x}, LA={lst['sram_words_used']}w"}

    # 8. 1-Wire (Real 60 MHz Timing — ZERO delay loops! Just OUT_AT(T + 28800)!)
    bus = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv = bus.register_driver("dut", out=0x00, oe=0x00)
    pdrv = bus.register_driver("peer", out=0x00, oe=0x00)
    peer = OneWireSlavePeer(pdrv, dq_pin=0, tx_byte=0x5A, clks_per_us=60)
    la = SRAM512x16LogicAnalyzer()
    eng = XMOSTimestampEngine(drv, tx_pin=0, rx_pin=0, msb_first=False,
                              shift_bits=8, autopull=True, autopush=True)
    prog = build_c3_onewire(60)
    eng.load_program(prog)
    eng.tx_fifo = [0xCC]
    run_sim_loop(bus, eng.step, peer.step, lambda: eng.halted, 150_000,
                 post_step=la.step)
    dec = decode_onewire(bus.trace, dq_pin=0, clks_per_us=60)
    assert bus.od_violations == 0 and dec["tx_byte"] == 0xCC and dec["rx_byte"] == 0x5A
    assert eng.rx_fifo[0] == 0 and eng.rx_fifo[1] == 0x5A
    lst = verify_la("1-Wire", bus, la)
    results["1-Wire"] = {"pass": True, "words": len(prog), "bits": len(prog) * 24,
                         "loc": count_builder_loc(build_c3_onewire), "rate_mbps": 0.015,
                         "detail": f"0 delay loops! Reset={dec['reset_us']:.0f}us, LA={lst['sram_words_used']}w ({lst['compression_ratio']}x RLE!)"}

    # --- 2nd-SRAM Glitch / Fault Injector Verification (3 deterministic campaigns!) ---
    fuzzer_results = {}

    # Campaign A: Inject 1-bit CRC-15 flip into CAN 2.0A -> verify decoder catches CRC mismatch!
    bus_g1 = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv_g1 = bus_g1.register_driver("dut", out=0x00, oe=0x00)
    # Flip bit during CRC field (around bit 42 * 60 = cycle 2580)
    fuzzer1 = SRAM512x16GlitchFuzzer([GlitchRule(start_cycle=2600, duration=60, pin_mask=0x01, mode="FLIP")])
    bus_g1.glitch_hook = fuzzer1
    eng_g1 = XMOSTimestampEngine(drv_g1, tx_pin=0, rx_pin=0, msb_first=True, shift_bits=8, autopull=True)
    eng_g1.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    eng_g1.load_program(build_c3_can20a(60, 2))
    eng_g1.tx_fifo = pack_can_tx_words(0x123, [0x00, 0xFF])
    run_sim_loop(bus_g1, eng_g1.step, None, lambda: eng_g1.halted, 10000)
    caught_crc = False
    try:
        decode_can20a(bus_g1.trace, pin=0, bit_clocks=60)
    except AssertionError as e:
        caught_crc = ("CRC-15 mismatch" in str(e)) or ("stuff error" in str(e))
    assert caught_crc and fuzzer1.glitches_injected == 1
    fuzzer_results["CAN_CRC_flip"] = {"pass": True, "glitches": fuzzer1.glitches_injected, "detected": True}

    # Campaign B: Inject CAN stuff violation (force 6 consecutive 0s during 0x00 data byte!)
    bus_g2 = WireBus(pullup_mask=0x01, od_mask=0x01)
    drv_g2 = bus_g2.register_driver("dut", out=0x00, oe=0x00)
    # Force bus low for 6 full bits (360 cycles) during data byte 0x00 -> guaranteed 6 consecutive 0s!
    fuzzer2 = SRAM512x16GlitchFuzzer([GlitchRule(start_cycle=1250, duration=360, pin_mask=0x01, mode="FORCE_LOW")])
    bus_g2.glitch_hook = fuzzer2
    eng_g2 = XMOSTimestampEngine(drv_g2, tx_pin=0, rx_pin=0, msb_first=True, shift_bits=8, autopull=True)
    eng_g2.crc.configure(width=15, poly=0x4599, init=0, reflected=False, xor_out=0)
    eng_g2.load_program(build_c3_can20a(60, 2))
    eng_g2.tx_fifo = pack_can_tx_words(0x123, [0x00, 0xFF])
    run_sim_loop(bus_g2, eng_g2.step, None, lambda: eng_g2.halted, 10000)
    caught_stuff = False
    try:
        decode_can20a(bus_g2.trace, pin=0, bit_clocks=60)
    except AssertionError as e:
        caught_stuff = "stuff error" in str(e)
    assert caught_stuff and fuzzer2.glitches_injected == 1
    fuzzer_results["CAN_stuff_fault"] = {"pass": True, "glitches": fuzzer2.glitches_injected, "detected": True}

    # Campaign C: Inject 30-cycle deterministic I2C SCL clock-stretch glitch -> verify controller recovers!
    bus_g3 = WireBus(pullup_mask=0x03, od_mask=0x03)
    drv_g3 = bus_g3.register_driver("dut", out=0x00, oe=0x00)
    pdrv_g3 = bus_g3.register_driver("peer", out=0x00, oe=0x00)
    peer_g3 = I2CTargetPeer(pdrv_g3, sda_pin=0, scl_pin=1, addr=0x50, stretch_cycles=0)
    fuzzer3 = SRAM512x16GlitchFuzzer([GlitchRule(start_cycle=120, duration=30, pin_mask=0x02, mode="FORCE_LOW")])
    bus_g3.glitch_hook = fuzzer3
    eng_g3 = XMOSTimestampEngine(drv_g3, tx_pin=0, rx_pin=0, clk_pin=1, msb_first=True,
                                 shift_bits=8, autopull=True, autopush=False)
    eng_g3.load_program(build_c3_i2c(15, 2))
    eng_g3.tx_fifo = [0xA0, 0x5A]
    run_sim_loop(bus_g3, eng_g3.step, peer_g3.step, lambda: eng_g3.halted, 4000)
    ev3 = decode_i2c(bus_g3.trace)
    assert ev3["bytes"] == [0xA0, 0x5A] and ev3["acks"] == [True, True] and fuzzer3.glitches_injected == 1
    fuzzer_results["I2C_stretch_inject"] = {"pass": True, "glitches": fuzzer3.glitches_injected, "recovered": True}

    # Max wire rate check: OUT_TSR_AT + JCOND = 2 clks/bit => 30 Mbps NRZ; Manchester 3-insn loop => 15 Mbps max (half_clks=2)!
    bus_fast = WireBus(pullup_mask=0xFF)
    drv_fast = bus_fast.register_driver("dut", out=0xFF, oe=0x01)
    eng_fast = XMOSTimestampEngine(drv_fast, tx_pin=0, msb_first=False, shift_bits=8, autopull=True)
    eng_fast.load_program(build_c3_uart(2, 2))
    eng_fast.tx_fifo = [0x55, 0xA3]
    run_sim_loop(bus_fast, eng_fast.step, None, lambda: eng_fast.halted, 200)
    assert decode_uart(bus_fast.trace, pin=0, bit_clocks=2) == [0x55, 0xA3]

    bus_m3 = WireBus(pullup_mask=0x00)
    drv_m3 = bus_m3.register_driver("dut", out=0x00, oe=0x01)
    eng_m3 = XMOSTimestampEngine(drv_m3, tx_pin=0, msb_first=False, shift_bits=8, autopull=True)
    eng_m3.crc.configure(width=32, poly=0xEDB88320, init=0xFFFFFFFF, reflected=True, xor_out=0xFFFFFFFF)
    eng_m3.load_program(build_c3_eth_10baset(2, 4))
    eng_m3.tx_fifo = [0x55, 0x55, 0xD5, 0xDE, 0xAD, 0xBE, 0xEF]
    run_sim_loop(bus_m3, eng_m3.step, None, lambda: eng_m3.halted, 600)
    assert decode_eth_10baset(bus_m3.trace, pin=0, half_bit_clocks=2)["payload"] == [0xDE, 0xAD, 0xBE, 0xEF]

    return {
        "protocols": results,
        "la_stats": la_stats,
        "fuzzer": fuzzer_results,
        "max_wire_mbps": 30.0,
        "max_spi_mbps": 10.0,
        "max_manch_mbps": 15.0,
    }


def main():
    print("=" * 84)
    print("BRAAVOS v0.2 Architecture Lab — Batch 1 (Track 2A) Cycle-Accurate 60 MHz Benchmark")
    print("=" * 84)

    c1 = test_c1_all()
    c2_lat1 = test_c2_all(sram_latency=1)
    c2_lat2 = test_c2_all(sram_latency=2)
    c3 = test_c3_all()

    all_res = {
        "C1_VLIW_CLC": c1,
        "C2_SRAM_FSM_lat1": c2_lat1,
        "C2_SRAM_FSM_lat2": c2_lat2,
        "C3_XMOS_LA": c3,
    }

    for cname, data in all_res.items():
        print(f"\n--- {cname} (Peak NRZ={data['max_wire_mbps']:.1f} Mbps, Manchester={data['max_manch_mbps']:.1f} Mbps) ---")
        passed = sum(1 for v in data["protocols"].values() if v["pass"])
        total = len(data["protocols"])
        print(f"Result: {passed}/{total} protocols PASSED")
        for pname, p in data["protocols"].items():
            status = "PASS" if p["pass"] else "FAIL"
            extra_st = f" ({p['states']}st)" if "states" in p else ""
            print(f"  [{status}] {pname:11s} | {p['words']:3d}w ({p['bits']:4d}b){extra_st:8s} | {p['loc']:2d} LOC | {p['detail']}")

    print("\n--- Candidate 3: 2nd-SRAM (512x16) Glitch Fuzzer Campaigns ---")
    for fname, fres in c3["fuzzer"].items():
        print(f"  [PASS] {fname:20s}: {fres}")

    print("\n--- Candidate 2: Raw Unfactored Pure-FSM State-Space Explosion Check ---")
    for row in c2_lat1["explosion_analysis"]:
        fit = "FITS" if row["raw_fits_512"] else "EXPLODES"
        print(f"  [{fit:8s}] {row['protocol']:26s} | Raw={row['raw_entries']:7d} entries vs 512 SRAM | {row['reason']}")

    with open("batch1_metrics.json", "w") as f:
        json.dump(all_res, f, indent=2)
    print("\nSaved metrics to batch1_metrics.json — ALL ASSERTIONS VERIFIED!")


if __name__ == "__main__":
    main()
