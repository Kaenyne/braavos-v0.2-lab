#!/usr/bin/env python3
"""BRAAVOS v0.4.1 — Minimal Self-Contained RP2350 Hardware Bring-Up Script.

Demonstrates the complete 5-stage bench bring-up & recovery sequence on either
a fast behavioral v0.4.1 SPI mock (`--mock`, for CI/unit verification) or a live
Tiny Tapeout RP2350 demo board over USB serial (`--port /dev/ttyACM0`):

  Stage 1: Synchronous reset release (`>= 16` clocks low, `>= 16` clocks high)
           + conservative `5 MHz` Host SPI Mode 0 startup (`4–6 MHz` window;
           well inside the `7.5 MHz` / `clk/8` 2-FF synchronizer budget).
  Stage 2: Chip identity (`G_ID == 0xC402`) + hardware revision
           (`CSR_HW_REV == 0x0401`) + compiled image `release_profile` check.
  Stage 3: Single-pin electrical & `CSR_PIN_OD_MASK` (`0x80F9`) hardware
           post-mux open-drain clamp test (verifying `!(uio_oe & uio_out)`).
  Stage 4: One-command compile `.bproto` -> save SHA-256 JSON -> re-load
           EXACTLY that verified JSON image -> stage -> read back & verify
           every 32-bit VLIW word -> execute -> assert `CSR_FIFO_DROP_STAT == 0`.
  Stage 5: Explicit recovery after SPI deselection / mid-session fault
           (`reset_chip()` + `loader.invalidate_cache()` + clean replacement
           `.bproto` load, readback verify, and drop/OD hygiene check).

Usage:
  python3 v02/examples/rp2350_bringup_minimal.py --mock
  python3 v02/examples/rp2350_bringup_minimal.py --port /dev/ttyACM0
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

_THIS_FILE = Path(__file__).resolve()
_V02_DIR = _THIS_FILE.parents[1]
_REPO_ROOT = _V02_DIR.parent
_SW_DIR = _V02_DIR / "sw"
for _p in (str(_REPO_ROOT), str(_SW_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from v02.compiler import cli as compiler_cli  # noqa: E402
from v02.compiler.backend import CompiledProtocol  # noqa: E402
import rp2350_loader as L  # noqa: E402

DEFAULT_BPROTO = _V02_DIR / "compiler" / "examples" / "arm_swd.bproto"
DEFAULT_REPLACEMENT_BPROTO = _V02_DIR / "compiler" / "examples" / "uart_fd.bproto"

MIN_RST_CLKS = 2
RECOMMENDED_RST_CLKS = 16
MIN_STARTUP_SPI_HZ = 1_000_000
CONSERVATIVE_SPI_MIN_HZ = 4_000_000
CONSERVATIVE_SPI_MAX_HZ = 6_000_000
DEFAULT_SPI_HZ = 5_000_000
MAX_SAFE_SPI_HZ = 7_500_000  # clk/8 at 60 MHz (CMOS5L pad + 2-FF sync limit)
EXPECTED_HW_REV_V041 = 0x0401


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _validate_bringup_params(spi_baudrate: int, rst_low_clks: int, rst_high_clks: int) -> None:
    if rst_low_clks < MIN_RST_CLKS:
        raise ValueError(
            f"rst_low_clks={rst_low_clks} violates synchronous 2-FF reset minimum (>= {MIN_RST_CLKS} clks)"
        )
    if rst_high_clks < MIN_RST_CLKS:
        raise ValueError(
            f"rst_high_clks={rst_high_clks} violates reset-release minimum (>= {MIN_RST_CLKS} clks)"
        )
    if spi_baudrate < MIN_STARTUP_SPI_HZ or spi_baudrate > MAX_SAFE_SPI_HZ:
        raise ValueError(
            f"spi_baudrate={spi_baudrate} Hz outside safe 60 MHz Host SPI range "
            f"[{MIN_STARTUP_SPI_HZ}, {MAX_SAFE_SPI_HZ}] Hz (recommended 4–6 MHz)"
        )


# ---------------------------------------------------------------------------
# Faithful Behavioral v0.4.1 Mock SPI Transport (for --mock & CI/pytest)
# ---------------------------------------------------------------------------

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


# ---------------------------------------------------------------------------
# Board Transports: Mock Board vs. Real RP2350 USB-Serial Bridge
# ---------------------------------------------------------------------------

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


class _SerialBridgeSPI:
    """Minimal SPI object forwarding `write_readinto` over an RP2350 MicroPython REPL bridge."""

    def __init__(self, board: "RP2350SerialBoard", baudrate: int):
        self._board = board
        self.baudrate = baudrate

    def write_readinto(self, tx_buf: bytes, rx_buf: bytearray) -> None:
        hex_tx = bytes(tx_buf).hex()
        code = (
            f"_tx=bytes.fromhex('{hex_tx}'); _rx=bytearray(len(_tx)); "
            "_csn.value(0); _spi.write_readinto(_tx,_rx); _csn.value(1); "
            "print('RX:'+_rx.hex())"
        )
        out = self._board._exec_repl(code)
        for line in out.splitlines():
            if line.startswith("RX:"):
                data = bytes.fromhex(line[3:].strip())
                if len(data) != len(rx_buf):
                    raise IOError(f"RP2350 SPI length mismatch: got {len(data)}, expected {len(rx_buf)}")
                rx_buf[:] = data
                return
        raise IOError(f"Malformed RP2350 SPI bridge response: {out!r}")


class RP2350SerialBoard:
    """Real RP2350 Tiny Tapeout Demo Board v3 (`tt-demo-pcb`) bridge over USB-Serial Raw REPL.

    Pin map (Tiny Tapeout Demo Board v3 / RP2350):
      - Project enable & 60 MHz clock: `ttboard.demoboard.DemoBoard` (`RPMode.ASIC_RP_CONTROL`,
        `shuttle.tt_um_lucasew0_braavos_v02.enable()`, `clock_project_PWM(60000000)`).
      - Reset (`rst_n`, GPIO 14): `_tt.reset_project(True)` / `_tt.reset_project(False)`.
      - Host SPI Mode 0 via `SoftSPI` (GPIO 24 cannot be RP2350 HW SPI SCK):
          `CS_n = Pin(23)`, `SCK = Pin(24)`, `MOSI = Pin(22)`, `MISO = Pin(40)`.
        Note: `SoftSPI` achieves a lower effective SCLK than the nominal `baudrate` argument;
        a PIO SPI state machine can be used on RP2350 for full 5 MHz throughput.
      - GPIO 0/1/2 (Tiny Tapeout shuttle project selector) are NEVER driven directly.
    """

    def __init__(self, port: str, baudrate: int = DEFAULT_SPI_HZ, serial_baud: int = 115200):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Real RP2350 mode (--port) requires pyserial (`pip install pyserial`). "
                "Use `--mock` to run offline without hardware."
            ) from exc

        self.port = port
        self.baudrate = baudrate
        self.sck_pin = L.TT_DBV3_SCK_PIN    # GPIO 24 -> ui[7] (SCK)
        self.mosi_pin = L.TT_DBV3_MOSI_PIN  # GPIO 22 -> ui[5] (MOSI)
        self.miso_pin = L.TT_DBV3_MISO_PIN  # GPIO 40 -> uo[7] (MISO)
        self.cs_pin = L.TT_DBV3_CS_PIN      # GPIO 23 -> ui[6] (CS_n)
        self.rst_pin = L.TT_DBV3_RST_PIN    # GPIO 14 -> rst_n (via ttboard DemoBoard)
        self.pin_map = {
            "board": "Tiny Tapeout Demo Board v3 (tt-demo-pcb / RP2350)",
            "project": "tt_um_lucasew0_braavos_v02",
            "clk_hz": 60_000_000,
            "sck_pin": self.sck_pin,
            "mosi_pin": self.mosi_pin,
            "miso_pin": self.miso_pin,
            "cs_pin": self.cs_pin,
            "rst_pin": self.rst_pin,
            "transport": "SoftSPI",
            "note": (
                "GPIO 24 (ui[7]) cannot be RP2350 HW SPI SCK; SoftSPI achieves lower effective "
                "SCLK than nominal baudrate (a PIO SPI program can be used for full 5 MHz)."
            ),
        }
        self._ser = serial.Serial(port, baudrate=serial_baud, timeout=2.0)
        # Enter MicroPython Raw REPL (Ctrl-C, Ctrl-C, Ctrl-A)
        self._ser.write(b"\x03\x03\x01")
        time.sleep(0.1)
        self._ser.read_all()
        # Enable BRAAVOS project & 60 MHz PWM clock on TT Demo Board v3, then configure SoftSPI
        # on real ui[7:5]/uo[7] GPIOs (24/23/22/40). SoftSPI achieves lower effective SCLK than
        # nominal baudrate; a PIO SPI program can be used for full 5 MHz.
        self._exec_repl(
            "from machine import Pin, SoftSPI; "
            "from ttboard.demoboard import DemoBoard; "
            "from ttboard.mode import RPMode; "
            "_tt=DemoBoard.get(); "
            "_tt.mode=RPMode.ASIC_RP_CONTROL; "
            "_tt.shuttle.tt_um_lucasew0_braavos_v02.enable(); "
            "_tt.clock_project_PWM(60000000); "
            "_csn=Pin(23, Pin.OUT, value=1); "
            f"_spi=SoftSPI(baudrate={int(baudrate)}, polarity=0, phase=0, bits=8, "
            "firstbit=SoftSPI.MSB, sck=Pin(24), mosi=Pin(22), miso=Pin(40))"
        )
        self.csn = L.Pin(self.cs_pin, L.Pin.OUT, value=1)
        self.spi = _SerialBridgeSPI(self, baudrate=baudrate)
        self.loader = L.BraavosV02Loader(
            spi=self.spi,
            csn=self.csn,
            baudrate=baudrate,
            sck_pin=self.sck_pin,
            mosi_pin=self.mosi_pin,
            miso_pin=self.miso_pin,
            cs_pin=self.cs_pin,
        )

    def _exec_repl(self, code: str) -> str:
        self._ser.write(code.encode("utf-8") + b"\x04")
        raw = self._ser.read_until(b"\x04>").decode("utf-8", errors="replace")
        if "Traceback" in raw or "Error:" in raw:
            raise IOError(f"RP2350 REPL error: {raw.strip()}")
        # Raw REPL returns: OK<stdout>\x04<stderr>\x04>
        if raw.startswith("OK"):
            raw = raw[2:]
        return raw.split("\x04", 1)[0].strip()

    def reset_chip(self, rst_low_clks: int = RECOMMENDED_RST_CLKS, rst_high_clks: int = RECOMMENDED_RST_CLKS) -> None:
        # Hold rst_n low >= 1 ms (>= 60,000 clocks @ 60 MHz, far exceeding >= 16 clks recommendation)
        # via ttboard DemoBoard.reset_project() (GPIO 14), leaving TT project-selector pins untouched.
        low_us = max(1000, int((rst_low_clks * 1_000_000) // 60_000_000) + 10)
        high_us = max(1000, int((rst_high_clks * 1_000_000) // 60_000_000) + 10)
        self.csn.value(1)
        self._exec_repl(
            f"import time; _csn.value(1); _tt.reset_project(True); time.sleep_us({low_us}); "
            f"_tt.reset_project(False); time.sleep_us({high_us})"
        )

    def read_pad_electrical_state(self) -> Optional[Dict[str, int]]:
        return None  # External bench multimeter/scope observes real pads on hardware

    def close(self) -> None:
        try:
            self._ser.write(b"\x02")  # Exit Raw REPL cleanly
            self._ser.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# 5-Stage Bring-Up Core Steps
# ---------------------------------------------------------------------------

def compile_bproto_to_sha256_json(bproto_path: Path, json_out: Path) -> Tuple[Path, str]:
    """Compile a `.bproto` file with v0.4 RTC admission, write JSON, and return `(path, sha256)`."""
    if not bproto_path.is_file():
        raise FileNotFoundError(f".bproto source not found: {bproto_path}")
    json_out.parent.mkdir(parents=True, exist_ok=True)
    rc = compiler_cli.main([str(bproto_path), "--hw-rev", "v0.4", "--rtc", "--json", str(json_out)])
    if rc != 0:
        raise RuntimeError(f"v02.compiler.cli failed (rc={rc}) compiling {bproto_path}")
    digest = _sha256_file(json_out)
    return json_out, digest


def load_verify_and_execute_image(
    loader: L.BraavosV02Loader,
    json_path: Path,
    expected_sha256: str,
) -> Dict[str, Any]:
    """Verify SHA-256 of `json_path` from a single byte buffer, decode those exact bytes, load, readback, execute, and check drops."""
    raw_bytes = Path(json_path).read_bytes()
    actual_sha256 = hashlib.sha256(raw_bytes).hexdigest()
    if actual_sha256 != expected_sha256:
        raise RuntimeError(
            f"Compiled image SHA-256 mismatch: expected {expected_sha256}, got {actual_sha256}"
        )

    proto = CompiledProtocol.from_json(raw_bytes.decode("utf-8"))
    profile_info = loader.verify_profile(proto)

    # Stage inertly (stops threads, cleans stale state, loads VLIW/BE/CSRs with T_LANECFG before PINSEL)
    loader.load_protocol(proto, start=False, clean_state=True, verify_profile=True)

    # Read back and verify EVERY 32-bit VLIW instruction word in dual-SRAM (#1/#2)
    verified_words_by_thread: Dict[int, int] = {}
    for tid, tb in sorted(proto.threads.items()):
        expected_words = [int(w) & 0xFFFFFFFF for w in tb.words32]
        got_words = loader.read_vliw_program(tid, len(expected_words), origin=0)
        if got_words != expected_words:
            for idx, (exp_w, got_w) in enumerate(zip(expected_words, got_words)):
                if exp_w != got_w:
                    raise RuntimeError(
                        f"VLIW readback mismatch on T{tid}[{idx}]: expected 0x{exp_w:08X}, got 0x{got_w:08X}"
                    )
            raise RuntimeError(f"VLIW readback length mismatch on T{tid}")
        verified_words_by_thread[tid] = len(expected_words)

    # Read back Byte-Engine SRAM #3 words if present
    be_verified = 0
    if proto.be_words:
        expected_be = [int(w) & 0xFFFF for w in proto.be_words]
        got_be = loader.read_byte_engine(len(expected_be), origin=0)
        if got_be != expected_be:
            raise RuntimeError("Byte-Engine SRAM #3 readback mismatch")
        be_verified = len(expected_be)

    # Clear sticky drop/error flags, commit execution, check running mask and zero drops
    loader.clear_fifo_drop_status(0x0FFF)
    loader.commit_staged_protocol()

    running_mask = loader.read_running_mask()
    if running_mask != proto.thread_mask:
        raise RuntimeError(
            f"Running thread mask mismatch after commit: expected 0x{proto.thread_mask:X}, got 0x{running_mask:X}"
        )

    drop_stat = loader.read_fifo_drop_status()
    if drop_stat["raw"] != 0:
        raise RuntimeError(f"Non-zero CSR_FIFO_DROP_STAT after execution: {drop_stat}")

    return {
        "protocol_name": proto.name,
        "json_path": str(json_path),
        "sha256": actual_sha256,
        "profile_verified": profile_info,
        "verified_vliw_words": verified_words_by_thread,
        "total_vliw_words": sum(verified_words_by_thread.values()),
        "verified_be_words": be_verified,
        "running_mask": running_mask,
        "fifo_drop_stat": drop_stat,
    }


def run_single_pin_od_test(board: Any) -> Dict[str, Any]:
    """Stage 3: Single-pin electrical & post-mux `CSR_PIN_OD_MASK` (`0x80F9`) open-drain safety check."""
    loader: L.BraavosV02Loader = board.loader
    loader.stop_threads(0xF, stop_be=True)

    # 3a. Push-pull HIGH test on uio[0] (pre-load T_LANECFG idle out=1, oe=1 BEFORE PINSEL!)
    loader.set_pin_od_mask(0x00)
    assert loader.read_pin_od_mask() == 0x00
    lanecfg_pp_hi = (1 << 8) | (1 << 4)  # lane0 init_oe=1, init_out=1, od_mask=0
    loader.write_reg(L.CSR_BASE + L.T_LANECFG, lanecfg_pp_hi)
    loader.write_reg(L.CSR_BASE + L.PINSEL_BASE + 0, L.pack_pinsel(1, 0, 0))
    obs_pp_hi = loader.read_reg(L.CSR_BASE + L.PIN_OBS) & 0xFF
    pp_pad = board.read_pad_electrical_state()
    if pp_pad is not None:
        assert (pp_pad["uio_out"] & 1) == 1 and (pp_pad["uio_oe"] & 1) == 1

    # 3b. Enable post-mux CSR_PIN_OD_MASK on uio[0] (0x01) while T0 still requests push-pull HIGH:
    #     Hardware OD clamp MUST force uio_out[0]=0 and uio_oe[0]=0 (Hi-Z release, zero contention!).
    loader.set_pin_od_mask(0x01)
    if loader.read_pin_od_mask() != 0x01:
        raise RuntimeError("CSR_PIN_OD_MASK readback failed for 0x01")
    od_hi_pad = board.read_pad_electrical_state()
    if od_hi_pad is not None:
        if od_hi_pad["od_violation_mask"] != 0:
            raise RuntimeError(f"Open-drain violation detected: {od_hi_pad}")
        if (od_hi_pad["uio_out"] & 1) != 0 or (od_hi_pad["uio_oe"] & 1) != 0:
            raise RuntimeError(f"Expected Hi-Z release under CSR_PIN_OD_MASK=0x01, got {od_hi_pad}")

    # 3c. Drive logic 0 under CSR_PIN_OD_MASK=0x01 -> pad pulls LOW (out=0, oe=1)
    lanecfg_lo = (1 << 8) | (0 << 4)  # lane0 init_oe=1, init_out=0
    loader.write_reg(L.CSR_BASE + L.T_LANECFG, lanecfg_lo)
    obs_od_lo = loader.read_reg(L.CSR_BASE + L.PIN_OBS) & 0xFF
    od_lo_pad = board.read_pad_electrical_state()
    if od_lo_pad is not None:
        if od_lo_pad["od_violation_mask"] != 0:
            raise RuntimeError(f"Open-drain violation detected on drive-0: {od_lo_pad}")
        if (od_lo_pad["uio_out"] & 1) != 0 or (od_lo_pad["uio_oe"] & 1) != 1:
            raise RuntimeError(f"Expected open-drain drive-LOW, got {od_lo_pad}")

    # 3d. Multi-pin mask readback test (I2C SDA/SCL = 0x03), then clean restore to 0x00
    loader.set_pin_od_mask(0x03)
    if loader.read_pin_od_mask() != 0x03:
        raise RuntimeError("CSR_PIN_OD_MASK readback failed for 0x03")

    loader.write_reg(L.CSR_BASE + L.PINSEL_BASE + 0, 0)
    loader.write_reg(L.CSR_BASE + L.T_LANECFG, 0)
    loader.set_pin_od_mask(0x00)
    if loader.read_pin_od_mask() != 0x00:
        raise RuntimeError("CSR_PIN_OD_MASK failed to clear back to 0x00")

    return {
        "obs_pp_hi": obs_pp_hi,
        "obs_od_lo": obs_od_lo,
        "od_hi_pad": od_hi_pad,
        "od_lo_pad": od_lo_pad,
        "od_mask_restored": 0x00,
    }


def run_minimal_bringup(
    board: Any,
    *,
    bproto_path: Path = DEFAULT_BPROTO,
    replacement_bproto_path: Path = DEFAULT_REPLACEMENT_BPROTO,
    json_out: Optional[Path] = None,
    spi_baudrate: int = DEFAULT_SPI_HZ,
    rst_low_clks: int = RECOMMENDED_RST_CLKS,
    rst_high_clks: int = RECOMMENDED_RST_CLKS,
    simulate_mid_session_fault: bool = True,
    verbose: bool = True,
) -> Dict[str, Any]:
    """Execute the complete 5-stage BRAAVOS v0.4.1 minimal bring-up and recovery sequence."""
    _validate_bringup_params(spi_baudrate, rst_low_clks, rst_high_clks)
    loader: L.BraavosV02Loader = board.loader

    def _log(msg: str) -> None:
        if verbose:
            print(msg)

    with tempfile.TemporaryDirectory(prefix="braavos_bringup_") as tmp_dir:
        tmp_path = Path(tmp_dir)
        primary_json = json_out if json_out is not None else (tmp_path / "primary_image.json")
        replacement_json = tmp_path / "replacement_image.json"

        # ------------------------------------------------------------------
        # Stage 1: Synchronous Reset Release (>= 16 clks) + 5 MHz SPI Startup
        # ------------------------------------------------------------------
        board.reset_chip(rst_low_clks=rst_low_clks, rst_high_clks=rst_high_clks)
        stage1 = {
            "rst_low_clks": rst_low_clks,
            "rst_high_clks": rst_high_clks,
            "spi_baudrate_hz": spi_baudrate,
            "within_conservative_window": CONSERVATIVE_SPI_MIN_HZ <= spi_baudrate <= CONSERVATIVE_SPI_MAX_HZ,
        }
        _log(
            f"[Stage 1/5] PASS: Sync reset ({rst_low_clks} low / {rst_high_clks} high clks) "
            f"+ Host SPI Mode 0 @ {spi_baudrate / 1e6:.2f} MHz"
        )

        # ------------------------------------------------------------------
        # Stage 2: Chip Identity (G_ID=0xC402) + HW Revision (CSR_HW_REV=0x0401)
        # ------------------------------------------------------------------
        chip_id = loader.verify_chip_id()
        hw_rev = loader.read_hw_rev()
        if hw_rev != EXPECTED_HW_REV_V041:
            raise RuntimeError(
                f"Unexpected CSR_HW_REV: 0x{hw_rev:04X} (expected 0x{EXPECTED_HW_REV_V041:04X} for v0.4.1)"
            )
        stage2 = {"chip_id": chip_id, "hw_rev": hw_rev}
        _log(f"[Stage 2/5] PASS: G_ID=0x{chip_id:04X}, CSR_HW_REV=0x{hw_rev:04X} (BRAAVOS v0.4.1)")

        # ------------------------------------------------------------------
        # Stage 3: Single-Pin Electrical & CSR_PIN_OD_MASK Open-Drain Check
        # ------------------------------------------------------------------
        stage3 = run_single_pin_od_test(board)
        _log(
            f"[Stage 3/5] PASS: Single-pin electrical & CSR_PIN_OD_MASK=0x01/0x03/0x00 verified "
            f"(obs_pp_hi=0x{stage3['obs_pp_hi']:02X}, obs_od_lo=0x{stage3['obs_od_lo']:02X})"
        )

        # ------------------------------------------------------------------
        # Stage 4: Compile .bproto -> SHA-256 JSON -> Load Exact Image -> Readback -> Execute -> Drop=0
        # ------------------------------------------------------------------
        saved_json, primary_sha256 = compile_bproto_to_sha256_json(bproto_path, primary_json)
        stage4 = load_verify_and_execute_image(loader, saved_json, primary_sha256)
        _log(
            f"[Stage 4/5] PASS: Compiled {bproto_path.name} -> sha256={primary_sha256[:16]}... -> "
            f"verified {stage4['total_vliw_words']} VLIW words -> running=0x{stage4['running_mask']:X}, "
            f"CSR_FIFO_DROP_STAT=0x{stage4['fifo_drop_stat']['raw']:04X}"
        )

        # ------------------------------------------------------------------
        # Stage 5: Explicit Recovery After SPI Deselection / Mid-Session Fault
        # ------------------------------------------------------------------
        fault_caught = False
        fault_error = ""
        if simulate_mid_session_fault and hasattr(board, "chip") and hasattr(board.chip, "simulate_deselection_and_fault"):
            # Seed stale cached DMA state in loader + dirty OD mask before deselection fault
            loader._dma_cfg[0] = {"dir": 0, "tid": 0, "sram_sel": 0, "wrap": False}
            board.chip.simulate_deselection_and_fault("Simulated Tiny Tapeout deselection / SPI fault")
            try:
                loader.read_chip_id()
            except IOError as exc:
                fault_caught = True
                fault_error = str(exc)
            if not fault_caught:
                raise RuntimeError("Expected simulated mid-session SPI fault to raise IOError")

        # Explicit clean recovery sequence: sync reset -> invalidate_cache -> re-ID -> replacement load
        board.reset_chip(rst_low_clks=rst_low_clks, rst_high_clks=rst_high_clks)
        loader.invalidate_cache()
        if loader._dma_cfg or loader._staged_commit_writes:
            raise RuntimeError("invalidate_cache() failed to clear cached loader state")

        rec_cid = loader.verify_chip_id()
        rec_rev = loader.read_hw_rev()
        if rec_rev != EXPECTED_HW_REV_V041:
            raise RuntimeError(f"Post-recovery CSR_HW_REV mismatch: 0x{rec_rev:04X}")

        rep_json, rep_sha256 = compile_bproto_to_sha256_json(replacement_bproto_path, replacement_json)
        rep_res = load_verify_and_execute_image(loader, rep_json, rep_sha256)
        od_after = loader.read_pin_od_mask()
        if od_after != 0:
            raise RuntimeError(f"Stale CSR_PIN_OD_MASK leaked across recovery load: 0x{od_after:02X}")

        stage5 = {
            "fault_injected_and_caught": fault_caught,
            "fault_error": fault_error,
            "cache_invalidated": True,
            "recovered_chip_id": rec_cid,
            "recovered_hw_rev": rec_rev,
            "replacement": rep_res,
            "pin_od_mask_after": od_after,
        }
        _log(
            f"[Stage 5/5] PASS: Recovery (fault_caught={fault_caught}, invalidate_cache=True) -> "
            f"replacement {replacement_bproto_path.name} (sha256={rep_sha256[:16]}..., "
            f"{rep_res['total_vliw_words']} VLIW words verified, DROP_STAT=0x0000, OD_MASK=0x00)"
        )

        return {
            "status": "PASS",
            "stage1_reset_spi": stage1,
            "stage2_identity": stage2,
            "stage3_pin_od": stage3,
            "stage4_exact_image": stage4,
            "stage5_recovery": stage5,
        }


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="BRAAVOS v0.4.1 minimal 5-stage RP2350 bring-up & fault-recovery verification."
    )
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--mock", action="store_true", help="Run against in-process behavioral v0.4.1 SPI mock")
    mode.add_argument("--port", type=str, help="RP2350 USB serial device (e.g. /dev/ttyACM0)")
    ap.add_argument("--baudrate", type=int, default=DEFAULT_SPI_HZ, help="Host SPI SCK Hz (default: 5000000)")
    ap.add_argument("--rst-clks", type=int, default=RECOMMENDED_RST_CLKS, help="Sync rst_n pulse clocks (default: 16)")
    ap.add_argument("--bproto", type=Path, default=DEFAULT_BPROTO, help="Primary .bproto source to compile & load")
    ap.add_argument(
        "--replacement-bproto",
        type=Path,
        default=DEFAULT_REPLACEMENT_BPROTO,
        help="Replacement .bproto source for Stage 5 recovery load",
    )
    ap.add_argument("--json-out", type=Path, default=None, help="Optional path to save compiled SHA-256 JSON image")
    ap.add_argument("--report-json", type=Path, default=None, help="Optional path to write full bring-up report JSON")
    ap.add_argument("--quiet", action="store_true", help="Suppress stage-by-stage stdout logs")
    args = ap.parse_args(argv)

    try:
        _validate_bringup_params(args.baudrate, args.rst_clks, args.rst_clks)
        if not args.mock and (not args.port or not str(args.port).strip()):
            raise ValueError("--port must be a non-empty serial device path")
        if not args.bproto.is_file():
            raise ValueError(f"--bproto file not found: {args.bproto}")
        if not args.replacement_bproto.is_file():
            raise ValueError(f"--replacement-bproto file not found: {args.replacement_bproto}")
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    board: Any = MockRP2350Board(baudrate=args.baudrate) if args.mock else RP2350SerialBoard(args.port, baudrate=args.baudrate)
    try:
        report = run_minimal_bringup(
            board,
            bproto_path=args.bproto,
            replacement_bproto_path=args.replacement_bproto,
            json_out=args.json_out,
            spi_baudrate=args.baudrate,
            rst_low_clks=args.rst_clks,
            rst_high_clks=args.rst_clks,
            simulate_mid_session_fault=bool(args.mock),
            verbose=not args.quiet,
        )
    finally:
        board.close()

    if args.report_json is not None:
        args.report_json.parent.mkdir(parents=True, exist_ok=True)
        args.report_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    return 0


if __name__ == "__main__":
    sys.exit(main())
