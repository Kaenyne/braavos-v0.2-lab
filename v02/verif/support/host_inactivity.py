"""Shared external-pin Host SPI inactivity measurement and assertion helpers (ECR T2).

Verifies directly from captured external pin waveforms (`ui_in[6]=CSN`,
`ui_in[7]=SCK`) that the host microcontroller never asserted CSN or toggled SCK
during an autonomous chip session. Supports optional protocol-specific checks
(such as Ethernet session duration and bus contention thresholds).
"""

from __future__ import annotations

from typing import Dict, Mapping, Optional, Sequence


def measure_host_spi_inactivity_detailed(
    samples: Mapping[str, Sequence[int]],
    *,
    csn_bit: int = 6,
    sck_bit: int = 7,
    ui_key: str = "ui_in",
    session_key: str = "session_active",
) -> Dict[str, int]:
    """Measure Host SPI pin activity during ``session_active`` cycles with edge counts."""
    ui = samples[ui_key]
    sess = samples[session_key]
    session_cycles = 0
    csn_low_cycles = 0
    sck_high_cycles = 0
    sck_rise_edges = 0
    sck_fall_edges = 0
    spi_txns = 0
    prev_csn = 1
    prev_sck = 0

    for v, s in zip(ui, sess):
        csn = (v >> csn_bit) & 1
        sck = (v >> sck_bit) & 1
        if not s:
            prev_csn = csn
            prev_sck = sck
            continue
        session_cycles += 1
        if csn == 0:
            csn_low_cycles += 1
            if prev_csn == 1:
                spi_txns += 1
        if sck == 1:
            sck_high_cycles += 1
        if sck == 1 and prev_sck == 0:
            sck_rise_edges += 1
        elif sck == 0 and prev_sck == 1:
            sck_fall_edges += 1
        prev_csn = csn
        prev_sck = sck

    return {
        "session_cycles": session_cycles,
        "host_spi_transactions_during_session": spi_txns,
        "csn_low_cycles_during_session": csn_low_cycles,
        "sck_high_cycles_during_session": sck_high_cycles,
        "sck_rise_edges_during_session": sck_rise_edges,
        "sck_fall_edges_during_session": sck_fall_edges,
    }


def measure_host_spi_inactivity(
    samples: Mapping[str, Sequence[int]],
    *,
    csn_bit: int = 6,
    sck_bit: int = 7,
    ui_key: str = "ui_in",
    session_key: str = "session_active",
) -> Dict[str, int]:
    """Verify purely from external ``ui_in[7:6]`` pins that Host SPI stayed idle during session.

    Returns the canonical 4-key telemetry dictionary expected by autonomous demo,
    HFT risk-bridge, creative demo, and Ethernet responder JSON receipts.
    """
    detailed = measure_host_spi_inactivity_detailed(
        samples,
        csn_bit=csn_bit,
        sck_bit=sck_bit,
        ui_key=ui_key,
        session_key=session_key,
    )
    return {
        "session_cycles": detailed["session_cycles"],
        "host_spi_transactions_during_session": detailed["host_spi_transactions_during_session"],
        "csn_low_cycles_during_session": detailed["csn_low_cycles_during_session"],
        "sck_high_cycles_during_session": detailed["sck_high_cycles_during_session"],
    }


verify_zero_host_spi_from_vcd = measure_host_spi_inactivity


def assert_host_spi_inactive(
    samples_or_stats: Mapping[str, object],
    *,
    min_session_cycles: int = 1,
    csn_bit: int = 6,
    sck_bit: int = 7,
    ui_key: str = "ui_in",
    session_key: str = "session_active",
    max_contention_cycles: Optional[int] = None,
    contention_key: str = "uio_contention",
    context: str = "",
) -> Dict[str, int]:
    """Assert strictly zero Host SPI activity during an autonomous session.

    Accepts either raw VCD sample arrays (dict containing ``ui_key`` and
    ``session_key``) or a precomputed stats dict from
    :func:`measure_host_spi_inactivity`. Returns the canonical 4-key stats dict.
    """
    prefix = f"{context}: " if context else ""
    if ui_key in samples_or_stats and session_key in samples_or_stats:
        detailed = measure_host_spi_inactivity_detailed(
            samples_or_stats,  # type: ignore[arg-type]
            csn_bit=csn_bit,
            sck_bit=sck_bit,
            ui_key=ui_key,
            session_key=session_key,
        )
        stats = {
            "session_cycles": detailed["session_cycles"],
            "host_spi_transactions_during_session": detailed["host_spi_transactions_during_session"],
            "csn_low_cycles_during_session": detailed["csn_low_cycles_during_session"],
            "sck_high_cycles_during_session": detailed["sck_high_cycles_during_session"],
        }
    else:
        detailed = {
            "session_cycles": int(samples_or_stats["session_cycles"]),  # type: ignore[arg-type]
            "host_spi_transactions_during_session": int(
                samples_or_stats["host_spi_transactions_during_session"]  # type: ignore[arg-type]
            ),
            "csn_low_cycles_during_session": int(
                samples_or_stats["csn_low_cycles_during_session"]  # type: ignore[arg-type]
            ),
            "sck_high_cycles_during_session": int(
                samples_or_stats["sck_high_cycles_during_session"]  # type: ignore[arg-type]
            ),
            "sck_rise_edges_during_session": int(
                samples_or_stats.get("sck_rise_edges_during_session", 0)  # type: ignore[arg-type]
            ),
            "sck_fall_edges_during_session": int(
                samples_or_stats.get("sck_fall_edges_during_session", 0)  # type: ignore[arg-type]
            ),
        }
        stats = {
            "session_cycles": detailed["session_cycles"],
            "host_spi_transactions_during_session": detailed["host_spi_transactions_during_session"],
            "csn_low_cycles_during_session": detailed["csn_low_cycles_during_session"],
            "sck_high_cycles_during_session": detailed["sck_high_cycles_during_session"],
        }

    assert stats["session_cycles"] >= min_session_cycles, (
        f"{prefix}Session too short ({stats['session_cycles']} < {min_session_cycles}): {stats}"
    )
    assert stats["host_spi_transactions_during_session"] == 0, (
        f"{prefix}Host SPI touched bus during autonomous session: {stats}"
    )
    assert stats["csn_low_cycles_during_session"] == 0, (
        f"{prefix}Host CSN went low during autonomous session: {stats}"
    )
    assert stats["sck_high_cycles_during_session"] == 0, (
        f"{prefix}Host SCK was high during autonomous session: {stats}"
    )
    assert (
        detailed["sck_rise_edges_during_session"] == 0
        and detailed["sck_fall_edges_during_session"] == 0
    ), f"{prefix}Host SCK edge detected during autonomous session: {detailed}"

    if max_contention_cycles is not None and contention_key in samples_or_stats:
        contention_seq = samples_or_stats[contention_key]
        contention_cycles = sum(1 for c in contention_seq if c != 0)  # type: ignore[union-attr]
        assert contention_cycles <= max_contention_cycles, (
            f"{prefix}Bus contention on {contention_cycles} cycles "
            f"(limit {max_contention_cycles})"
        )

    return stats
