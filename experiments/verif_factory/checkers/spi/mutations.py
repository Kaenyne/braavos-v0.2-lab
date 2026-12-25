# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Deliberate corruptions of a golden SPI trace.

Each helper takes a single-transfer trace (one CS assertion) and returns a
modified copy. The checker tests feed these to `SpiChecker` and require the
expected rule to fire, which shows the checker really notices that fault.

"Edge index i" below means the i-th SCLK change of the transfer, so even indices
are leading edges and odd indices are trailing edges.
"""
from typing import Dict, List, Optional

from checkers.spi.checker import SpiConfig

Trace = List[Dict[str, Optional[int]]]


def _copy(trace: Trace) -> Trace:
    return [dict(s) for s in trace]


def edge_cycles(trace: Trace, cfg: SpiConfig) -> List[int]:
    """Trace indices at which SCLK changes."""
    out, prev = [], trace[0][cfg.pins.sclk]
    for i, s in enumerate(trace):
        if s[cfg.pins.sclk] != prev:
            out.append(i)
        prev = s[cfg.pins.sclk]
    return out


def sample_edge_index(cfg: SpiConfig, nth: int) -> int:
    """Edge index of the nth sample edge (0 = the first one)."""
    return 2 * nth + (0 if cfg.cpha == 0 else 1)


def _cs_active_run(trace: Trace, cfg: SpiConfig) -> range:
    active = 0 if cfg.cs_active_low else 1
    idx = [i for i, s in enumerate(trace) if s[cfg.pins.cs] == active]
    return range(idx[0], idx[-1] + 1)


def flip_data_on_sample_edge(trace: Trace, cfg: SpiConfig, pin: str = "mosi",
                             nth: int = 1) -> Trace:
    """The data line changes exactly on a sample edge (and changes back at the
    next shift edge)."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    i = sample_edge_index(cfg, nth)
    name = getattr(cfg.pins, pin)
    for j in range(es[i], es[i + 1]):
        out[j][name] = 1 - out[j][name]
    return out


def flip_data_after_sample_edge(trace: Trace, cfg: SpiConfig, pin: str = "mosi",
                                nth: int = 1) -> Trace:
    """The data line changes one cycle after a sample edge (a hold violation if
    `data_hold_cycles` is 2 or more)."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    i = sample_edge_index(cfg, nth)
    name = getattr(cfg.pins, pin)
    for j in range(es[i] + 1, es[i + 1]):
        out[j][name] = 1 - out[j][name]
    return out


def undefine_data_at_sample_edge(trace: Trace, cfg: SpiConfig, pin: str = "miso",
                                 nth: int = 1) -> Trace:
    """The data line is X for the half period around a sample edge."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    i = sample_edge_index(cfg, nth)
    name = getattr(cfg.pins, pin)
    for j in range(es[i - 1], es[i + 1]):
        out[j][name] = None
    return out


def drop_last_edge(trace: Trace, cfg: SpiConfig) -> Trace:
    """The last clock edge never happens; SCLK stays where it was for the rest of
    the trace (so it is still at the active level when CS is released)."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    level = out[es[-1] - 1][cfg.pins.sclk]
    for j in range(es[-1], len(out)):
        out[j][cfg.pins.sclk] = level
    return out


def glitch_clock(trace: Trace, cfg: SpiConfig, after_edge: int = 3, offset: int = 2) -> Trace:
    """One-cycle pulse on SCLK in the middle of a half period (two extra edges)."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    g = es[after_edge] + offset
    out[g][cfg.pins.sclk] = 1 - out[g][cfg.pins.sclk]
    return out


def release_cs_mid_word(trace: Trace, cfg: SpiConfig, after_edge: int = 4,
                        offset: int = 2) -> Trace:
    """CS goes inactive part-way through a word while SCLK keeps running."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    inactive = 1 if cfg.cs_active_low else 0
    for j in _cs_active_run(trace, cfg):
        if j >= es[after_edge] + offset:
            out[j][cfg.pins.cs] = inactive
    return out


def release_cs_with_last_edge(trace: Trace, cfg: SpiConfig) -> Trace:
    """CS is released in the same cycle as the last clock edge."""
    out, es = _copy(trace), edge_cycles(trace, cfg)
    inactive = 1 if cfg.cs_active_low else 0
    for j in _cs_active_run(trace, cfg):
        if j >= es[-1]:
            out[j][cfg.pins.cs] = inactive
    return out


def undefine_cs(trace: Trace, cfg: SpiConfig, at: Optional[int] = None) -> Trace:
    """CS is X for one cycle."""
    out = _copy(trace)
    run = _cs_active_run(trace, cfg)
    out[at if at is not None else run[len(run) // 2]][cfg.pins.cs] = None
    return out
