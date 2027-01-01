"""
Unit tests for `v02/sw/rp2350_loader.py` (RP2350 MicroPython Host SPI Driver).

Verifies exact SPI Mode 0 wire byte streams (`0x02` write, `0x03` read + dummy byte),
CHIP_ID 0xC402 check, 512x32 dual-SRAM LO/HI packing, SRAM #3 Byte-Engine loading,
glitch-free T_LANECFG-before-PINSEL ordering, TDM wheel, Pin-CLC, TCAM, CRC,
single-word FIFO pops, 8-ch & 4-ch RLE Logic Analyzer decode + sigrok CSV export,
Glitch Fuzzer programming, and loading all 8 protocols from `v02/examples/protocols.py`.
"""

from __future__ import annotations

import os
import sys

import pytest

_SW_DIR = os.path.dirname(os.path.abspath(__file__))
_V02_DIR = os.path.dirname(_SW_DIR)
_EX_DIR = os.path.join(_V02_DIR, "examples")
for p in (_SW_DIR, _EX_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

import protocols as P  # noqa: E402
import rp2350_loader as L  # noqa: E402


class BehavioralBraavosV02SPI:
    """Bit-accurate behavioral model of `src/braavos_host_spi.v` + v0.2 memory/CSR map."""

    def __init__(self):
        self.mem = {}
        self.mem[L.CSR_BASE + L.G_ID] = L.CHIP_ID
        self.mem[L.CSR_BASE + L.G_CTRL] = 0
        self.tx_fifos = {0: [], 1: [], 2: [], 3: []}
        self.rx_fifos = {0: [], 1: [], 2: [], 3: []}
        self.write_log = []  # list of (addr, word)
        self.read_log = []   # list of (addr, count)

    def handle_spi(self, tx_bytes: bytes) -> bytes:
        assert len(tx_bytes) >= 3
        cmd = tx_bytes[0]
        addr = (tx_bytes[1] << 8) | tx_bytes[2]
        rx = bytearray(len(tx_bytes))

        if cmd == L.CMD_WRITE:
            assert (len(tx_bytes) - 3) % 2 == 0
            n = (len(tx_bytes) - 3) // 2
            for i in range(n):
                w = (tx_bytes[3 + 2 * i] << 8) | tx_bytes[4 + 2 * i]
                a = (addr + i) & 0xFFFF
                self.write_log.append((a, w))
                self._write_word(a, w)
        elif cmd == L.CMD_READ:
            assert len(tx_bytes) >= 6 and (len(tx_bytes) - 4) % 2 == 0
            assert tx_bytes[3] == 0x00, "Missing dummy byte in SPI read"
            n = (len(tx_bytes) - 4) // 2
            self.read_log.append((addr, n))
            for i in range(n):
                a = (addr + i) & 0xFFFF
                val = self._read_word(a, speculative=(i > 0))
                rx[4 + 2 * i] = (val >> 8) & 0xFF
                rx[5 + 2 * i] = val & 0xFF
        else:
            raise AssertionError(f"Unknown SPI command 0x{cmd:02X}")

        return bytes(rx)

    def _write_word(self, addr: int, val: int):
        # Thread TX FIFO push?
        for tid in range(4):
            if addr == L.CSR_BASE + (tid << 5) + L.T_TXDATA:
                self.tx_fifos[tid].append(val)
                return
        if addr == L.CSR_BASE + L.G_CTRL:
            cur = self.mem.get(addr, 0) & 0xF
            cur |= (val & 0xF)
            cur &= ~((val >> 4) & 0xF)
            self.mem[addr] = cur
            return
        self.mem[addr] = val

    def _read_word(self, addr: int, speculative: bool = False) -> int:
        for tid in range(4):
            if addr == L.CSR_BASE + (tid << 5) + L.T_RXDATA:
                if not self.rx_fifos[tid]:
                    return 0
                return self.rx_fifos[tid][0] if speculative else self.rx_fifos[tid].pop(0)
        return self.mem.get(addr, 0)


def _make_loader():
    model = BehavioralBraavosV02SPI()
    csn = L.Pin(23, L.Pin.OUT, value=1)
    spi = L.SPI(0, baudrate=5_000_000, handler=model.handle_spi)
    loader = L.BraavosV02Loader(spi=spi, csn=csn)
    return loader, model, spi, csn


def test_chip_id_and_spi_wire_format():
    default_loader = L.BraavosV02Loader()
    assert isinstance(default_loader.spi, L.SoftSPI)
    assert default_loader.spi.baudrate == 5_000_000
    assert default_loader.spi.sck.pin_id == 24
    assert default_loader.spi.mosi.pin_id == 22
    assert default_loader.spi.miso.pin_id == 40
    assert default_loader.csn.pin_id == 23
    assert default_loader.sck_pin == 24
    assert default_loader.mosi_pin == 22
    assert default_loader.miso_pin == 40
    assert default_loader.cs_pin == 23
    assert {default_loader.sck_pin, default_loader.mosi_pin, default_loader.miso_pin, default_loader.cs_pin}.isdisjoint({0, 1, 2})
    assert L.SPI().baudrate == 5_000_000

    loader, model, spi, csn = _make_loader()
    assert loader.read_chip_id() == 0xC402
    assert loader.verify_chip_id() == 0xC402

    # Check exact SPI wire bytes for read(0x8081, 1): [0x03, 0x80, 0x81, 0x00, 0x00, 0x00]
    tx, rx = spi.transactions[0]
    assert tx == bytes([0x03, 0x80, 0x81, 0x00, 0x00, 0x00])
    assert rx[4:6] == bytes([0xC4, 0x02])
    # Verify CSN toggled 1 -> 0 -> 1 cleanly
    assert csn.history[:3] == [1, 0, 1]


def test_512x32_vliw_and_sram3_be_loading():
    loader, model, _, _ = _make_loader()
    prog = [0x1234_5678, 0xDEAD_BEEF, 0xCAFE_BABE]
    loader.load_vliw_program(tid=2, words32=prog, origin=10)

    # Verify exact dual-SRAM address interleaving: even=LO16, odd=HI16
    base = L.CODE_SRAM_BASE + (((2 << 7) | 10) << 1)
    assert model.mem[base + 0] == 0x5678
    assert model.mem[base + 1] == 0x1234
    assert model.mem[base + 2] == 0xBEEF
    assert model.mem[base + 3] == 0xDEAD
    assert loader.read_vliw_program(tid=2, count=3, origin=10) == prog

    # Verify Byte-Engine SRAM #3
    be_img = [0xB040, 0x6295, 0xF001]
    loader.load_byte_engine(be_img, origin=0)
    assert loader.read_byte_engine(3, origin=0) == be_img


def test_wheel_clc_tcam_fuzzer_and_single_word_fifo_pop():
    loader, model, _, _ = _make_loader()

    loader.configure_wheel([0, 1, 2])
    assert model.mem[L.CSR_BASE + L.TDM_CFG] == ((1 << 3) | 2)
    assert model.mem[L.CSR_BASE + L.TDM_WHEEL0] == 0x0654

    loader.configure_clc(1, lut=0x1234, in_cfg=0x7610, cfg=0x0005)
    assert model.mem[L.CSR_BASE + L.CLC_BASE + 4] == 0x1234
    assert model.mem[L.CSR_BASE + L.CLC_BASE + 5] == 0x7610
    assert model.mem[L.CSR_BASE + L.CLC_BASE + 6] == 0x0005

    act = L.pack_tcam_act(pin=0, drv_en=1, out_val=0, oe_val=0, hold=1, trap_en=1, trap_tid=0, cap_ts=1, en=1)
    loader.configure_tcam_rule(2, val=0x0005, mask=0x0007, act=act)
    assert model.mem[L.CSR_BASE + L.TCAM_BASE + 8] == 0x0005
    assert model.mem[L.CSR_BASE + L.TCAM_BASE + 9] == 0x0007
    assert model.mem[L.CSR_BASE + L.TCAM_BASE + 10] == act

    loader.configure_fuzzer(pin=3, op=L.FUZZ_FORCE_0, width=1, delay=0x01_0020, from_la=True, arm=True)
    assert model.mem[L.CSR_BASE + L.FUZZ_DLY_LO] == 0x0020
    assert model.mem[L.CSR_BASE + L.FUZZ_DLY_HI] == 0x0001
    assert model.mem[L.CSR_BASE + L.FUZZ_CTRL] == (1 | (1 << 2) | (3 << 3) | (0 << 6) | (1 << 8))

    # Multi-word pop_rx MUST issue separate 1-word SPI transactions (no speculative skip!)
    model.rx_fifos[1] = [0xAA01, 0xBB02, 0xCC03]
    model.read_log.clear()
    got = loader.pop_rx(1, count=3)
    assert got == [0xAA01, 0xBB02, 0xCC03]
    assert all(cnt == 1 for _, cnt in model.read_log), "pop_rx must use 1-word transactions!"


def test_rle_la_decode_and_sigrok_csv(tmp_path):
    loader, model, _, _ = _make_loader()

    # Populate SRAM #4 with an 8-ch RLE capture: 3 cycles of 0x05, 2 cycles of 0x0A
    rle_8ch = [((3 - 1) << 8) | 0x05, ((2 - 1) << 8) | 0x0A]
    for i, w in enumerate(rle_8ch):
        model.mem[L.LA_SRAM_BASE + i] = w
    model.mem[L.CSR_BASE + L.LA_CTRL] = 0x0000  # 8-ch mode
    model.mem[L.CSR_BASE + L.LA_STAT] = (1 << 13) | len(rle_8ch)
    model.mem[L.CSR_BASE + L.LA_CYC_LO] = 5
    model.mem[L.CSR_BASE + L.LA_CYC_HI] = 0

    csv_path = tmp_path / "trace.csv"
    csv_text = loader.dump_la_sigrok_csv(filepath=str(csv_path))
    assert csv_path.read_text() == csv_text
    lines = csv_text.strip().splitlines()
    assert lines[1] == "# sample_rate=60000000"
    assert lines[2] == "uio0,uio1,uio2,uio3,uio4,uio5,uio6,uio7"
    assert len(lines) == 3 + 5
    # 0x05 = 1,0,1,0,0,0,0,0 ; 0x0A = 0,1,0,1,0,0,0,0
    assert lines[3] == "1,0,1,0,0,0,0,0"
    assert lines[5] == "1,0,1,0,0,0,0,0"
    assert lines[6] == "0,1,0,1,0,0,0,0"
    assert lines[7] == "0,1,0,1,0,0,0,0"

    # Also verify 4-ch / 12-bit RLE decode
    rle_4ch = [((4 - 1) << 4) | 0x3, ((1 - 1) << 4) | 0xC]
    assert L.decode_rle_words(rle_4ch, mode_4ch=True) == [0x3, 0x3, 0x3, 0x3, 0xC]


@pytest.mark.parametrize("proto_key", sorted(P.ALL_PROTOCOLS.keys()))
def test_load_all_8_protocol_bundles_glitch_free_order(proto_key):
    """Verify every protocol bundle loads cleanly and writes T_LANECFG BEFORE PINSEL."""
    loader, model, _, _ = _make_loader()
    bundle = P.ALL_PROTOCOLS[proto_key]()
    loader.load_protocol(bundle, start=True)

    # Check running mask matches bundle threads
    assert loader.read_running_mask() == bundle.thread_mask

    # Verify glitch-free invariant: every T_LANECFG write occurred BEFORE every PINSEL write!
    lanecfg_indices = [
        idx for idx, (a, _) in enumerate(model.write_log)
        if L.CSR_BASE <= a < L.CSR_BASE + 0x80 and (a & 0x1F) == L.T_LANECFG
    ]
    pinsel_indices = [
        idx for idx, (a, _) in enumerate(model.write_log)
        if L.CSR_BASE + L.PINSEL_BASE <= a <= L.CSR_BASE + L.PINSEL_BASE + 13
    ]
    assert lanecfg_indices and pinsel_indices
    assert max(lanecfg_indices) < min(pinsel_indices), (
        f"{proto_key}: PINSEL written before T_LANECFG! (glitch risk)"
    )
