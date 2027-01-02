"""
BRAAVOS v0.2/v0.4 Canonical TDM Wheel Legality & Circular-Gap Arithmetic (A5, A15).

Single source of truth shared across scheduler, backend, RTC admission, and
waveform classifier modules. Preserves exact Phase 1 H9/H8 validation and
wrap-around circular slot-gap semantics.
"""

from __future__ import annotations

import os
import sys
from typing import Any, Iterable, List, Optional, Sequence, Tuple

_COMPILER_DIR = os.path.dirname(os.path.abspath(__file__))
_SW_DIR = os.path.join(os.path.dirname(_COMPILER_DIR), "sw")
if _SW_DIR not in sys.path:
    sys.path.insert(0, _SW_DIR)

import v02_defs as D  # noqa: E402


def validate_wheel(
    wheel: Any,
    active_tids: Optional[Iterable[int]] = None,
    *,
    field_name: str = "wheel",
) -> List[int]:
    """Enforce identical hardware TDM wheel legality across scheduler, backend, RTC, and classifier (H9).

    Rules:
      - Must be a `list` or `tuple`, non-empty, length in `[1, D.WHEEL_MAX]` (`1..8`).
      - Every slot must be an exact `int` in `[0, D.NUM_THREADS - 1]` (`0..3`); `bool` and `float` are rejected.
      - Every active thread ID in `active_tids` (if provided) must be an exact `int` in `0..3`
        and appear at least once in `wheel`.
    """
    if isinstance(wheel, (str, bytes)) or not isinstance(wheel, (list, tuple)):
        raise ValueError(f"{field_name}: expected list/tuple of thread IDs, got {type(wheel).__name__}")
    if not (1 <= len(wheel) <= D.WHEEL_MAX):
        raise ValueError(f"{field_name}: length {len(wheel)} out of hardware range [1, {D.WHEEL_MAX}]")
    out: List[int] = []
    for idx, s in enumerate(wheel):
        if isinstance(s, bool) or not isinstance(s, int):
            raise ValueError(
                f"{field_name}[{idx}]: expected integer thread ID in [0, {D.NUM_THREADS - 1}], "
                f"got {type(s).__name__} ({s!r})"
            )
        if not (0 <= s < D.NUM_THREADS):
            raise ValueError(
                f"{field_name}[{idx}]: thread ID {s} out of hardware range [0, {D.NUM_THREADS - 1}]"
            )
        out.append(s)
    if active_tids is not None:
        for tid in active_tids:
            if isinstance(tid, bool) or not isinstance(tid, int) or not (0 <= tid < D.NUM_THREADS):
                raise ValueError(f"{field_name}: invalid active thread ID {tid!r}")
            if tid not in out:
                raise ValueError(
                    f"{field_name}: active thread T{tid} has no slot in TDM wheel {out}"
                )
    return out


def circular_thread_gaps(
    wheel: Sequence[int],
    tid: int,
    *,
    field_name: str = "wheel",
) -> Tuple[int, ...]:
    """Return exact circular clock gaps between consecutive slots of `tid` on `wheel`.

    Given a repeating TDM wheel of length `L` where thread `tid` occurs at sorted slot
    indices `p_0 < p_1 < ... < p_{w-1}`, the circular gaps (including wrap-around from
    the last occurrence back to the first) are:
        g_k = p_{k+1} - p_k          for 0 <= k < w - 1
        g_{w-1} = L - p_{w-1} + p_0  (wrap-around gap)

    Raises `ValueError` if `wheel` is illegal or `tid` does not appear in `wheel`.
    """
    clean_wheel = validate_wheel(wheel, active_tids=(tid,), field_name=field_name)
    wlen = len(clean_wheel)
    positions = [i for i, s in enumerate(clean_wheel) if s == tid]
    if len(positions) == 1:
        return (wlen,)
    return tuple(
        ((positions[(k + 1) % len(positions)] - positions[k]) % wlen) or wlen
        for k in range(len(positions))
    )


def wheel_gap_bounds(
    wheel: Sequence[int],
    tid: int,
    *,
    field_name: str = "wheel",
) -> Tuple[int, int]:
    """Return circular `(d_min, d_max)` slot-gap bounds for thread `tid` on `wheel`."""
    gaps = circular_thread_gaps(wheel, tid, field_name=field_name)
    return min(gaps), max(gaps)


def wheel_gap_stats(
    wheel: Sequence[int],
    tid: int,
    *,
    field_name: str = "wheel",
) -> Tuple[int, int, List[int]]:
    """Return circular wheel-gap statistics `(d_min, d_max, gaps)` for thread `tid`.

    `d_min = min(gaps)` governs pipeline branch-flush hazard freedom (`d_min >= 3`),
    while `d_max = max(gaps)` governs worst-case single-step edge latency
    `t_edge_max = d_max * (1 + div) / f_clk` and wheel jitter `(d_max - d_min) / f_clk`.
    """
    gaps = circular_thread_gaps(wheel, tid, field_name=field_name)
    return min(gaps), max(gaps), list(gaps)


__all__ = [
    "circular_thread_gaps",
    "validate_wheel",
    "wheel_gap_bounds",
    "wheel_gap_stats",
]
