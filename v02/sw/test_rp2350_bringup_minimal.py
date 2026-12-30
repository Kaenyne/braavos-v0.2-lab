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
