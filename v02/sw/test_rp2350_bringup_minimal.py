"""Unit & integration tests for `v02/examples/rp2350_bringup_minimal.py`.

Verifies all 5 stages of minimal BRAAVOS v0.4.1 RP2350 bring-up:
  1. Synchronous reset release (`>= 16` clks) + conservative `5 MHz` Host SPI startup
  2. Chip identity (`G_ID == 0xC402`) + hardware revision (`CSR_HW_REV == 0x0401`) + profile check
  3. Single-pin electrical & `CSR_PIN_OD_MASK` (`0x80F9`) hardware open-drain clamp test
  4. Compile `.bproto` -> save SHA-256 JSON -> load EXACTLY that image -> readback verify every
     32-bit VLIW word -> execute -> check `CSR_FIFO_DROP_STAT == 0`
  5. Explicit recovery after SPI deselection / mid-session fault (`invalidate_cache()` + clean
     replacement load)
Plus negative-control guard tests (bad reset/SPI speed, wrong ID/rev, tampered JSON SHA-256,
corrupted VLIW readback, and sticky FIFO drop detection).
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest

_SW_DIR = Path(__file__).resolve().parent
_V02_DIR = _SW_DIR.parent
_EX_DIR = _V02_DIR / "examples"
_REPO_ROOT = _V02_DIR.parent
for _p in (str(_REPO_ROOT), str(_SW_DIR), str(_EX_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rp2350_bringup_minimal as B  # noqa: E402
import rp2350_loader as L  # noqa: E402


def test_full_5_stage_bringup_mock_and_cli(tmp_path):
    """End-to-end CLI `--mock` run passes all 5 stages and emits exact JSON artifacts."""
    saved_img = tmp_path / "arm_swd_exact.json"
    report_path = tmp_path / "bringup_report.json"

    rc = B.main([
        "--mock",
        "--baudrate", "5000000",
        "--rst-clks", "16",
        "--json-out", str(saved_img),
        "--report-json", str(report_path),
        "--quiet",
    ])
    assert rc == 0
    assert saved_img.is_file()
    assert report_path.is_file()

    rep = json.loads(report_path.read_text(encoding="utf-8"))
    assert rep["status"] == "PASS"

    # Stage 1: Sync reset >= 16 clks + conservative 5 MHz Host SPI
    s1 = rep["stage1_reset_spi"]
    assert s1["rst_low_clks"] == 16
    assert s1["rst_high_clks"] == 16
    assert s1["spi_baudrate_hz"] == 5_000_000
    assert s1["within_conservative_window"] is True

    # Stage 2: Chip ID & v0.4.1 HW revision
    s2 = rep["stage2_identity"]
    assert s2["chip_id"] == 0xC402
    assert s2["hw_rev"] == 0x0401

    # Stage 3: Single-pin electrical & CSR_PIN_OD_MASK open-drain test
    s3 = rep["stage3_pin_od"]
    assert s3["od_hi_pad"]["od_violation_mask"] == 0
    assert (s3["od_hi_pad"]["uio_out"] & 1) == 0 and (s3["od_hi_pad"]["uio_oe"] & 1) == 0
    assert s3["od_lo_pad"]["od_violation_mask"] == 0
    assert (s3["od_lo_pad"]["uio_out"] & 1) == 0 and (s3["od_lo_pad"]["uio_oe"] & 1) == 1
    assert s3["od_mask_restored"] == 0x00

    # Stage 4: Exact SHA-256 image compiled -> saved -> reloaded -> VLIW readback verified -> executed -> DROP=0
    s4 = rep["stage4_exact_image"]
    assert s4["sha256"] == B._sha256_file(saved_img)
    assert s4["total_vliw_words"] > 0
    assert s4["profile_verified"]["verified"] is True
    assert s4["running_mask"] != 0
    assert s4["fifo_drop_stat"]["raw"] == 0
    assert s4["fifo_drop_stat"]["any_drop"] is False

    # Stage 5: Mid-session deselection/fault caught -> reset + invalidate_cache -> clean replacement load
    s5 = rep["stage5_recovery"]
    assert s5["fault_injected_and_caught"] is True
    assert s5["cache_invalidated"] is True
    assert s5["recovered_chip_id"] == 0xC402
    assert s5["recovered_hw_rev"] == 0x0401
    assert s5["replacement"]["total_vliw_words"] > 0
    assert s5["replacement"]["fifo_drop_stat"]["raw"] == 0
    assert s5["pin_od_mask_after"] == 0x00


def test_stage1_parameter_guards():
    """Verify minimum reset clocks (>= 2) and safe 60 MHz Host SPI rate (<= 7.5 MHz) guards."""
    board = B.MockRP2350Board()
    with pytest.raises(ValueError, match="rst_low_clks"):
        B.run_minimal_bringup(board, rst_low_clks=1, verbose=False)
    with pytest.raises(ValueError, match="rst_high_clks"):
        B.run_minimal_bringup(board, rst_high_clks=1, verbose=False)
    with pytest.raises(ValueError, match="spi_baudrate"):
        B.run_minimal_bringup(board, spi_baudrate=10_000_000, verbose=False)


def test_stage2_rejects_wrong_chip_id_and_older_hw_rev():
    """Reject wrong G_ID or pre-v0.4.1 CSR_HW_REV (0x0000) cleanly."""
    bad_id_board = B.MockRP2350Board(chip=B.BehavioralBraavosV041Chip(chip_id=0xFFFF))
    with pytest.raises(RuntimeError, match="CHIP_ID"):
        B.run_minimal_bringup(bad_id_board, verbose=False)

    old_rev_board = B.MockRP2350Board(chip=B.BehavioralBraavosV041Chip(hw_rev=0x0000))
    with pytest.raises(RuntimeError, match="CSR_HW_REV"):
        B.run_minimal_bringup(old_rev_board, verbose=False)


def test_stage3_single_pin_open_drain_clamp_behavior():
    """Verify post-mux CSR_PIN_OD_MASK prevents push-pull HIGH on masked uio pins."""
    board = B.MockRP2350Board()
    res = B.run_single_pin_od_test(board)
    assert res["obs_pp_hi"] & 1 == 1
    assert res["obs_od_lo"] & 1 == 0
    assert res["od_hi_pad"]["od_violation_mask"] == 0
    assert res["od_lo_pad"]["od_violation_mask"] == 0
    assert board.loader.read_pin_od_mask() == 0x00


def test_stage4_detects_sha256_tamper_vliw_mismatch_and_fifo_drop(tmp_path):
    """Negative controls: tampered JSON hash, SRAM readback bit-flip, and non-zero FIFO drop all fail loud."""
    board = B.MockRP2350Board()
    img_path, digest = B.compile_bproto_to_sha256_json(B.DEFAULT_BPROTO, tmp_path / "swd.json")

    # 1. Tampered SHA-256 rejected before any load
    with pytest.raises(RuntimeError, match="SHA-256 mismatch"):
        B.load_verify_and_execute_image(board.loader, img_path, "0" * 64)

    # 2. Corrupted VLIW SRAM readback detected word-for-word
    orig_read_vliw = board.loader.read_vliw_program

    def _corrupt_read_vliw(tid, count, origin=0):
        words = list(orig_read_vliw(tid, count, origin=origin))
        words[0] ^= 0x0000_0001
        return words

    board.loader.read_vliw_program = _corrupt_read_vliw
    try:
        with pytest.raises(RuntimeError, match="VLIW readback mismatch"):
            B.load_verify_and_execute_image(board.loader, img_path, digest)
    finally:
        board.loader.read_vliw_program = orig_read_vliw

    # 3. Non-zero CSR_FIFO_DROP_STAT caught after commit
    orig_commit = board.loader.commit_staged_protocol

    def _commit_with_drop():
        orig_commit()
        board.chip.inject_fifo_drop(1 << 0)  # TX0 drop

    board.loader.commit_staged_protocol = _commit_with_drop
    try:
        with pytest.raises(RuntimeError, match="CSR_FIFO_DROP_STAT"):
            B.load_verify_and_execute_image(board.loader, img_path, digest)
    finally:
        board.loader.commit_staged_protocol = orig_commit


def test_stage5_deselection_recovery_clears_cache_and_stale_state():
    """Verify deselection wipes volatile chip state and recovery restores clean replacement load."""
    board = B.MockRP2350Board()
    rep = B.run_minimal_bringup(board, verbose=False)

    assert board.chip.deselect_count == 1
    assert len(board.chip.reset_events) >= 3  # init + stage1 + stage5 recovery
    assert rep["stage5_recovery"]["fault_injected_and_caught"] is True
    assert rep["stage5_recovery"]["replacement"]["protocol_name"] == "SPI_MODE0"
    assert board.loader.read_fifo_drop_status()["raw"] == 0
    assert board.loader.read_pin_od_mask() == 0x00
    assert board.loader._dma_cfg == {}
    assert board.loader._staged_commit_writes == []


def test_tt_demo_board_v3_pin_safety_and_serial_port_bringup(tmp_path, monkeypatch):
    """Simulated Tiny Tapeout Demo Board v3 pin-safety test on the real `--port` serial path.

    Models the real TT DBv3 RP2350 pin map inside a fake MicroPython Raw REPL:
      - Asserts GPIO 0/1/2 (TT shuttle project selector pins) are NEVER instantiated or driven
      - Asserts `DemoBoard.get()` sets `RPMode.ASIC_RP_CONTROL`, enables
        `tt_um_lucasew0_braavos_v02`, and starts `clock_project_PWM(60000000)`
      - Asserts reset uses `_tt.reset_project(True/False)` (GPIO 14)
      - Asserts Host SPI uses `SoftSPI` on GPIO 24/22/40 + `CS_n` on GPIO 23 (MSB, Mode 0)
      - Verifies ALL 5 bring-up stages pass end-to-end via `B.main(["--port", ...])`!
    """
    import contextlib
    import io
    import types

    chip = B.BehavioralBraavosV041Chip()
    state = {
        "pins_created": [],
        "pin_writes": [],
        "selector_pins_touched": [],
        "tt_mode": None,
        "enabled_projects": [],
        "pwm_clocks_hz": [],
        "reset_calls": [],
        "softspi_configs": [],
        "sleep_us_calls": [],
        "repl_commands": [],
        "spi_xfer_count": 0,
    }
    selector_pins = {0, 1, 2}

    class _SimPin:
        OUT = 1
        IN = 0

        def __init__(self, pin_id, mode=OUT, value=1):
            self.pin_id = pin_id
            self.mode = mode
            self._val = int(bool(value))
            state["pins_created"].append((pin_id, mode, self._val))
            if pin_id in selector_pins:
                state["selector_pins_touched"].append(("init", pin_id, self._val))

        def value(self, val=None):
            if val is None:
                return self._val
            self._val = int(bool(val))
            state["pin_writes"].append((self.pin_id, self._val))
            if self.pin_id in selector_pins:
                state["selector_pins_touched"].append(("write", self.pin_id, self._val))
            return self._val

    class _SimSoftSPI:
        MSB = 0
        LSB = 1

        def __init__(self, *, baudrate, polarity, phase, bits, firstbit, sck, mosi, miso):
            state["softspi_configs"].append({
                "baudrate": baudrate,
                "polarity": polarity,
                "phase": phase,
                "bits": bits,
                "firstbit": firstbit,
                "sck_pin": sck.pin_id,
                "mosi_pin": mosi.pin_id,
                "miso_pin": miso.pin_id,
            })
            self.sck = sck
            self.mosi = mosi
            self.miso = miso

        def write_readinto(self, tx_buf, rx_buf):
            assert state["enabled_projects"] == ["tt_um_lucasew0_braavos_v02"], (
                "SPI transaction attempted before project enable!"
            )
            assert state["pwm_clocks_hz"] == [60_000_000], (
                "SPI transaction attempted without 60 MHz PWM clock!"
            )
            # Enforce CS_n (GPIO 23) is asserted LOW during transfer
            csn_obj = repl_ns["_csn"]
            assert csn_obj.pin_id == 23 and csn_obj.value() == 0, "CS_n (GPIO 23) must be LOW during SPI xfer"
            rx = chip.handle_spi(bytes(tx_buf))
            rx_buf[:] = rx
            state["spi_xfer_count"] += 1

    class _SimProject:
        def __init__(self, name):
            self._name = name

        def enable(self):
            state["enabled_projects"].append(self._name)

    class _SimShuttle:
        def __init__(self):
            self.tt_um_lucasew0_braavos_v02 = _SimProject("tt_um_lucasew0_braavos_v02")

    class _SimRPMode:
        ASIC_RP_CONTROL = "ASIC_RP_CONTROL"

    class _SimDemoBoard:
        def __init__(self):
            self._mode = None
            self.shuttle = _SimShuttle()
            self._rst_pin = _SimPin(14, _SimPin.OUT, value=1)

        @classmethod
        def get(cls):
            return sim_tt_board

        @property
        def mode(self):
            return self._mode

        @mode.setter
        def mode(self, val):
            self._mode = val
            state["tt_mode"] = val

        def clock_project_PWM(self, freq_hz):
            state["pwm_clocks_hz"].append(freq_hz)

        def reset_project(self, active):
            state["reset_calls"].append(bool(active))
            # Active-low rst_n on GPIO 14
            self._rst_pin.value(0 if active else 1)
            if not active:
                chip.apply_sync_reset(B.RECOMMENDED_RST_CLKS, B.RECOMMENDED_RST_CLKS)

    sim_tt_board = _SimDemoBoard()

    # Fake MicroPython modules (`machine`, `ttboard`, `ttboard.demoboard`, `ttboard.mode`, `time.sleep_us`)
    sim_machine = types.ModuleType("machine")
    sim_machine.Pin = _SimPin
    sim_machine.SoftSPI = _SimSoftSPI

    sim_ttboard = types.ModuleType("ttboard")
    sim_ttboard_demoboard = types.ModuleType("ttboard.demoboard")
    sim_ttboard_demoboard.DemoBoard = _SimDemoBoard
    sim_ttboard_mode = types.ModuleType("ttboard.mode")
    sim_ttboard_mode.RPMode = _SimRPMode
    sim_ttboard.demoboard = sim_ttboard_demoboard
    sim_ttboard.mode = sim_ttboard_mode

    sim_time = types.ModuleType("time")
    sim_time.sleep_us = lambda us: state["sleep_us_calls"].append(us)

    monkeypatch.setitem(sys.modules, "machine", sim_machine)
    monkeypatch.setitem(sys.modules, "ttboard", sim_ttboard)
    monkeypatch.setitem(sys.modules, "ttboard.demoboard", sim_ttboard_demoboard)
    monkeypatch.setitem(sys.modules, "ttboard.mode", sim_ttboard_mode)

    repl_ns = {"__builtins__": __builtins__}

    class _FakeRawREPLSerial:
        def __init__(self, port, baudrate=115200, timeout=2.0):
            self.port = port
            self.baudrate = baudrate
            self.timeout = timeout
            self._rx_buf = bytearray()
            self._raw_mode = False
            self._cmd_buf = bytearray()
            self.closed = False

        def write(self, data: bytes):
            if data == b"\x03\x03\x01":
                self._raw_mode = True
                self._rx_buf.extend(b"raw REPL; CTRL-B to exit\r\n>")
                return len(data)
            if data == b"\x02":
                self._raw_mode = False
                return len(data)
            assert self._raw_mode, "Expected MicroPython Raw REPL before executing code"
            self._cmd_buf.extend(data)
            if self._cmd_buf.endswith(b"\x04"):
                code = self._cmd_buf[:-1].decode("utf-8")
                self._cmd_buf.clear()
                state["repl_commands"].append(code)
                buf = io.StringIO()
                # Temporarily bind `time` inside REPL exec to MicroPython-compatible sim_time
                orig_time = sys.modules.get("time")
                sys.modules["time"] = sim_time
                try:
                    with contextlib.redirect_stdout(buf):
                        exec(code, repl_ns, repl_ns)
                    self._rx_buf.extend(b"OK" + buf.getvalue().encode("utf-8") + b"\x04\x04>")
                except Exception as exc:
                    self._rx_buf.extend(f"OK\x04Traceback: Error: {exc}\x04>".encode("utf-8"))
                finally:
                    if orig_time is not None:
                        sys.modules["time"] = orig_time
            return len(data)

        def read_all(self):
            out = bytes(self._rx_buf)
            self._rx_buf.clear()
            return out

        def read_until(self, expected=b"\x04>"):
            idx = self._rx_buf.find(expected)
            if idx == -1:
                out = bytes(self._rx_buf)
                self._rx_buf.clear()
                return out
            end = idx + len(expected)
            out = bytes(self._rx_buf[:end])
            del self._rx_buf[:end]
            return out

        def close(self):
            self.closed = True

    sim_serial = types.ModuleType("serial")
    sim_serial.Serial = _FakeRawREPLSerial
    monkeypatch.setitem(sys.modules, "serial", sim_serial)
    monkeypatch.setattr(B.time, "sleep", lambda _s: None)

    saved_img = tmp_path / "serial_arm_swd.json"
    report_path = tmp_path / "serial_bringup_report.json"

    rc = B.main([
        "--port", "/dev/ttyACM_TT_DBV3_SIM",
        "--baudrate", "5000000",
        "--rst-clks", "16",
        "--json-out", str(saved_img),
        "--report-json", str(report_path),
        "--quiet",
    ])
    assert rc == 0

    rep = json.loads(report_path.read_text(encoding="utf-8"))
    assert rep["status"] == "PASS"
    assert rep["stage1_reset_spi"]["within_conservative_window"] is True
    assert rep["stage2_identity"]["chip_id"] == 0xC402
    assert rep["stage2_identity"]["hw_rev"] == 0x0401
    assert rep["stage3_pin_od"]["obs_pp_hi"] & 1 == 1
    assert rep["stage3_pin_od"]["obs_od_lo"] & 1 == 0
    assert rep["stage3_pin_od"]["od_mask_restored"] == 0x00
    assert rep["stage4_exact_image"]["total_vliw_words"] > 0
    assert rep["stage4_exact_image"]["fifo_drop_stat"]["raw"] == 0
    assert rep["stage5_recovery"]["cache_invalidated"] is True
    assert rep["stage5_recovery"]["replacement"]["total_vliw_words"] > 0
    assert rep["stage5_recovery"]["pin_od_mask_after"] == 0x00

    # Strict TT Demo Board v3 pin-safety assertions:
    # 1. GPIO 0/1/2 (TT shuttle project selector) NEVER instantiated or driven!
    assert state["selector_pins_touched"] == [], (
        f"TT project selector pins GPIO 0/1/2 must NEVER be driven: {state['selector_pins_touched']}"
    )
    created_pin_ids = {pid for pid, _, _ in state["pins_created"]}
    assert created_pin_ids == {14, 22, 23, 24, 40}, f"Unexpected GPIO set: {sorted(created_pin_ids)}"

    # 2. Project selected & 60 MHz PWM clock started via ttboard DemoBoard
    assert state["tt_mode"] == "ASIC_RP_CONTROL"
    assert state["enabled_projects"] == ["tt_um_lucasew0_braavos_v02"]
    assert state["pwm_clocks_hz"] == [60_000_000]

    # 3. Reset performed cleanly via _tt.reset_project(True) -> False on Stage 1 & Stage 5
    assert state["reset_calls"] == [True, False, True, False]
    assert all(us >= 1000 for us in state["sleep_us_calls"])

    # 4. SoftSPI configured with real TT DBv3 pins (24/22/40), Mode 0, MSB, CS_n=23
    assert len(state["softspi_configs"]) == 1
    cfg = state["softspi_configs"][0]
    assert cfg == {
        "baudrate": 5_000_000,
        "polarity": 0,
        "phase": 0,
        "bits": 8,
        "firstbit": _SimSoftSPI.MSB,
        "sck_pin": 24,
        "mosi_pin": 22,
        "miso_pin": 40,
    }
    assert state["spi_xfer_count"] > 20

    # 5. Also verify BraavosV02Loader default pins match real TT DBv3 map (never GPIO 0/1/2)
    default_loader = L.BraavosV02Loader()
    assert isinstance(default_loader.spi, L.SoftSPI)
    assert default_loader.sck_pin == 24
    assert default_loader.mosi_pin == 22
    assert default_loader.miso_pin == 40
    assert default_loader.cs_pin == 23
    assert default_loader.csn.pin_id == 23
    assert default_loader.spi.sck.pin_id == 24
    assert default_loader.spi.mosi.pin_id == 22
    assert default_loader.spi.miso.pin_id == 40
    assert {default_loader.sck_pin, default_loader.mosi_pin, default_loader.miso_pin, default_loader.cs_pin}.isdisjoint({0, 1, 2})

