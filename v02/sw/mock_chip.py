"""Behavioral BRAAVOS v0.4.1 Host SPI chip model and in-process RP2350 mock board.

Extracted from `v02/examples/rp2350_bringup_minimal.py` (A13) so unit tests,
verification harnesses, and bring-up scripts can share a single authoritative
behavioral v0.4.1 mock transport.

Importable either as `v02.sw.mock_chip` or as `mock_chip` (when `v02/sw` is on
`sys.path`).
"""

from __future__ import annotations

import sys
from typing import Dict, List, Optional, Tuple

if __package__:
    if "rp2350_loader" in sys.modules and "v02.sw.rp2350_loader" not in sys.modules:
        import rp2350_loader as L  # type: ignore[import-not-found]
    else:
        from . import rp2350_loader as L
else:
    if "v02.sw.rp2350_loader" in sys.modules and "rp2350_loader" not in sys.modules:
        from v02.sw import rp2350_loader as L
    else:
        import rp2350_loader as L  # type: ignore[import-not-found]

MIN_RST_CLKS = 2
RECOMMENDED_RST_CLKS = 16
DEFAULT_SPI_HZ = 5_000_000
EXPECTED_HW_REV_V041 = 0x0401

__all__ = [
    "BehavioralBraavosV041Chip",
    "MockRP2350Board",
    "MIN_RST_CLKS",
    "RECOMMENDED_RST_CLKS",
    "DEFAULT_SPI_HZ",
    "EXPECTED_HW_REV_V041",
]


class BehavioralBraavosV041Chip:
    """Bit-accurate behavioral model of BRAAVOS v0.4.1 Host SPI & key safety CSRs.

    Models:
      - Synchronous 2-FF reset pulse tracking (`>= 2` clks low, `>= 2` clks high)
      - Strict 4-window bus decode (`0x0000..0x01FF`, `0x4000..0x43FF`,
        `0x6000..0x61FF`, `0x8000..0x81FF`); unmapped reads return `0x0000`
      - `G_ID` (`0x8081` = `0xC402`) and `CSR_HW_REV` (`0x80FA` = `0x0401`)
      - `CSR_PIN_OD_MASK` (`0x80F9`) post-mux hardware open-drain clamp on `uio[7:0]`
      - `CSR_FIFO_DROP_STAT` (`0x80F8`) race-free W1C sticky status
      - `T_LANECFG` + `PINSEL[0..13]` -> live `uio_out` / `uio_oe` / `PIN_OBS` (`0x80BC`)
      - Deselection / volatile state wipe + injectable mid-session SPI transport fault
    """

    def __init__(self, chip_id: int = L.CHIP_ID, hw_rev: int = EXPECTED_HW_REV_V041):
        self.chip_id = chip_id & 0xFFFF
        self.hw_rev = hw_rev & 0xFFFF
        self.reset_events: List[Tuple[int, int]] = []
        self.deselect_count: int = 0
        self.write_log: List[Tuple[int, int]] = []
        self.read_log: List[Tuple[int, int]] = []
        self._inject_next_fault: Optional[str] = None
        self.mem: Dict[int, int] = {}
        self.tx_fifos: Dict[int, List[int]] = {i: [] for i in range(4)}
        self.rx_fifos: Dict[int, List[int]] = {i: [] for i in range(4)}
        self.fifo_drop_stat: int = 0
        self.pin_od_mask: int = 0
        self.t_out: List[int] = [0, 0, 0, 0]
        self.t_oe: List[int] = [0, 0, 0, 0]
        self.ext_pullup_mask: int = 0xFF  # pull-up sees 1 when pad is Hi-Z
        self.apply_sync_reset(RECOMMENDED_RST_CLKS, RECOMMENDED_RST_CLKS)

    def apply_sync_reset(self, low_clks: int = RECOMMENDED_RST_CLKS, high_clks: int = RECOMMENDED_RST_CLKS) -> None:
        if low_clks < MIN_RST_CLKS or high_clks < MIN_RST_CLKS:
            raise RuntimeError(
                f"Insufficient synchronous reset pulse ({low_clks} low / {high_clks} high clks; need >= {MIN_RST_CLKS})"
            )
        self.reset_events.append((low_clks, high_clks))
        # Reset clears all CSRs/FIFOs/crossbar/OD mask; preserves SRAM contents (just like IHP macros).
        for addr in list(self.mem.keys()):
            if L.CSR_BASE <= addr <= L.CSR_BASE + 0x1FF:
                del self.mem[addr]
        self.mem[L.CSR_BASE + L.G_CTRL] = 0
        self.mem[L.CSR_BASE + L.TDM_CFG] = (1 << 3) | 3
        self.mem[L.CSR_BASE + L.TDM_WHEEL0] = 0x7654
        self.mem[L.CSR_BASE + L.TDM_WHEEL1] = 0x0000
        self.tx_fifos = {i: [] for i in range(4)}
        self.rx_fifos = {i: [] for i in range(4)}
        self.fifo_drop_stat = 0
        self.pin_od_mask = 0
        self.t_out = [0, 0, 0, 0]
        self.t_oe = [0, 0, 0, 0]

    def simulate_deselection_and_fault(self, fault_msg: str = "Injected mid-session SPI deselection fault") -> None:
        """Simulate Tiny Tapeout project deselection (wipes volatile SRAMs & CSRs) + next-xfer fault."""
        self.deselect_count += 1
        self.mem.clear()
        self.tx_fifos = {i: [] for i in range(4)}
        self.rx_fifos = {i: [] for i in range(4)}
        self.fifo_drop_stat = 0
        self.pin_od_mask = 0
        self.t_out = [0, 0, 0, 0]
        self.t_oe = [0, 0, 0, 0]
        self._inject_next_fault = fault_msg

    def inject_fifo_drop(self, bitmask: int) -> None:
        """Test helper: latch sticky bit(s) into CSR_FIFO_DROP_STAT."""
        self.fifo_drop_stat |= bitmask & 0x0FFF

    @staticmethod
    def _is_mapped_addr(addr: int) -> bool:
        a = addr & 0xFFFF
        return (
            (0x0000 <= a <= 0x01FF)
            or (0x4000 <= a <= 0x43FF)
            or (0x6000 <= a <= 0x61FF)
            or (0x8000 <= a <= 0x81FF)
        )

    def compute_uio_pads(self) -> Tuple[int, int, int]:
        """Return `(uio_out_8b, uio_oe_8b, uio_obs_8b)` enforcing post-mux CSR_PIN_OD_MASK."""
        final_out = 0
        final_oe = 0
        for pin in range(8):
            ps = self.mem.get(L.CSR_BASE + L.PINSEL_BASE + pin, 0) & 0x1F
            if (ps >> 4) & 1:
                tid = (ps >> 2) & 0x3
                lane = ps & 0x3
                lanecfg = self.mem.get(L.CSR_BASE + (tid << 5) + L.T_LANECFG, 0)
                od_lane = (lanecfg >> lane) & 1
                raw_out = (self.t_out[tid] >> lane) & 1
                raw_oe = (self.t_oe[tid] >> lane) & 1
                lane_out = 0 if od_lane else raw_out
                lane_oe = (raw_oe & (1 ^ raw_out)) if od_lane else raw_oe
                if lane_out:
                    final_out |= 1 << pin
                if lane_oe:
                    final_oe |= 1 << pin

        # Hard post-mux hardware open-drain clamp (braavos_v02_top.v:435-441)
        pad_out = 0
        pad_oe = 0
        for pin in range(8):
            fo = (final_out >> pin) & 1
            fe = (final_oe >> pin) & 1
            if (self.pin_od_mask >> pin) & 1:
                po = 0
                pe = fe & (1 ^ fo)
            else:
                po = fo
                pe = fe
            if po:
                pad_out |= 1 << pin
            if pe:
                pad_oe |= 1 << pin

        # Observed pad level: driven level when oe==1, else external pull-up
        pad_obs = (pad_out & pad_oe) | (self.ext_pullup_mask & (~pad_oe & 0xFF))
        return pad_out, pad_oe, pad_obs

    def handle_spi(self, tx_bytes: bytes) -> bytes:
        if self._inject_next_fault is not None:
            msg = self._inject_next_fault
            self._inject_next_fault = None
            raise IOError(msg)

        assert len(tx_bytes) >= 3, "SPI frame shorter than 3-byte header"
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

    def _write_word(self, addr: int, val: int) -> None:
        if not self._is_mapped_addr(addr):
            return
        val &= 0xFFFF
        # Thread CSRs
        if L.CSR_BASE <= addr < L.CSR_BASE + 0x80:
            tid = (addr - L.CSR_BASE) >> 5
            off = (addr - L.CSR_BASE) & 0x1F
            if off == L.T_TXDATA:
                if len(self.tx_fifos[tid]) >= 4:
                    self.fifo_drop_stat |= 1 << tid
                else:
                    self.tx_fifos[tid].append(val)
                return
            if off == L.T_LANECFG:
                running = (self.mem.get(L.CSR_BASE + L.G_CTRL, 0) >> tid) & 1
                self.mem[addr] = val
                if not running:
                    self.t_out[tid] = (val >> 4) & 0xF
                    self.t_oe[tid] = (val >> 8) & 0xF
                return
            self.mem[addr] = val
            return

        if addr == L.CSR_BASE + L.G_CTRL:
            cur = self.mem.get(addr, 0)
            running = cur & 0xF
            be_run = (cur >> 8) & 1
            running &= ~((val >> 4) & 0xF)
            running |= val & 0xF
            if (val >> 8) & 1:
                be_run = 1
            if (val >> 9) & 1:
                be_run = 0
            self.mem[addr] = (be_run << 8) | running
            return

        if addr == L.CSR_BASE + L.CSR_FIFO_DROP_STAT:
            self.fifo_drop_stat &= ~(val & 0x0FFF)
            return

        if addr == L.CSR_BASE + L.CSR_PIN_OD_MASK:
            self.pin_od_mask = val & 0xFF
            return

        if addr in (L.CSR_BASE + L.G_ID, L.CSR_BASE + L.CSR_HW_REV):
            return  # Read-only

        self.mem[addr] = val

    def _read_word(self, addr: int, speculative: bool = False) -> int:
        if not self._is_mapped_addr(addr):
            return 0x0000
        if addr == L.CSR_BASE + L.G_ID:
            return self.chip_id
        if addr == L.CSR_BASE + L.CSR_HW_REV:
            return self.hw_rev
        if addr == L.CSR_BASE + L.CSR_FIFO_DROP_STAT:
            return self.fifo_drop_stat & 0x0FFF
        if addr == L.CSR_BASE + L.CSR_PIN_OD_MASK:
            return self.pin_od_mask & 0xFF
        if addr == L.CSR_BASE + L.PIN_OBS:
            _, _, uio_obs = self.compute_uio_pads()
            return uio_obs & 0xFF
        if L.CSR_BASE <= addr < L.CSR_BASE + 0x80:
            tid = (addr - L.CSR_BASE) >> 5
            off = (addr - L.CSR_BASE) & 0x1F
            if off == L.T_RXDATA:
                if not self.rx_fifos[tid]:
                    return 0
                return self.rx_fifos[tid][0] if speculative else self.rx_fifos[tid].pop(0)
        return self.mem.get(addr, 0) & 0xFFFF


class MockRP2350Board:
    """In-process RP2350 + BRAAVOS v0.4.1 board harness for `--mock` and pytest."""

    def __init__(
        self,
        baudrate: int = DEFAULT_SPI_HZ,
        chip: Optional[BehavioralBraavosV041Chip] = None,
    ):
        self.baudrate = baudrate
        self.sck_pin = L.TT_DBV3_SCK_PIN
        self.mosi_pin = L.TT_DBV3_MOSI_PIN
        self.miso_pin = L.TT_DBV3_MISO_PIN
        self.cs_pin = L.TT_DBV3_CS_PIN
        self.rst_pin = L.TT_DBV3_RST_PIN
        self.pin_map = {
            "board": "Tiny Tapeout Demo Board v3 (tt-demo-pcb / RP2350 mock)",
            "project": "tt_um_lucasew0_braavos_v02",
            "clk_hz": 60_000_000,
            "sck_pin": self.sck_pin,
            "mosi_pin": self.mosi_pin,
            "miso_pin": self.miso_pin,
            "cs_pin": self.cs_pin,
            "rst_pin": self.rst_pin,
            "transport": "SoftSPI",
        }
        self.chip = chip if chip is not None else BehavioralBraavosV041Chip()
        self.csn = L.Pin(self.cs_pin, L.Pin.OUT, value=1)
        self.spi = L.SoftSPI(
            baudrate=baudrate,
            polarity=0,
            phase=0,
            bits=8,
            firstbit=L.SoftSPI.MSB,
            sck=L.Pin(self.sck_pin),
            mosi=L.Pin(self.mosi_pin),
            miso=L.Pin(self.miso_pin),
            handler=self.chip.handle_spi,
        )
        self.loader = L.BraavosV02Loader(
            spi=self.spi,
            csn=self.csn,
            baudrate=baudrate,
            sck_pin=self.sck_pin,
            mosi_pin=self.mosi_pin,
            miso_pin=self.miso_pin,
            cs_pin=self.cs_pin,
        )

    def reset_chip(self, rst_low_clks: int = RECOMMENDED_RST_CLKS, rst_high_clks: int = RECOMMENDED_RST_CLKS) -> None:
        self.csn.value(1)
        self.chip.apply_sync_reset(low_clks=rst_low_clks, high_clks=rst_high_clks)

    def read_pad_electrical_state(self) -> Optional[Dict[str, int]]:
        pad_out, pad_oe, pad_obs = self.chip.compute_uio_pads()
        return {
            "uio_out": pad_out,
            "uio_oe": pad_oe,
            "uio_obs": pad_obs,
            "od_violation_mask": pad_out & pad_oe & self.chip.pin_od_mask,
        }

    def close(self) -> None:
        return None
