# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Golden SPI pin traces, built from the reference model (`spi_model.py`).

`spi_trace` returns a list with one pin dictionary per system-clock cycle. Every
trace it produces is legal for the given config, so the checker must accept it.
The mutation helpers in `mutations.py` then break copies of these traces on
purpose, to prove the checker notices.
"""
from typing import Dict, List, Optional, Sequence, Tuple

from checkers.spi.checker import SpiConfig
from checkers.spi.spi_model import spi_transfer

Word = Tuple[int, int]                       # (word on MOSI, word on MISO)
Trace = List[Dict[str, Optional[int]]]


def spi_trace(cfg: SpiConfig, groups: Sequence[Sequence[Word]], *,
              half: int = 4, shift_delay: int = 1, cs_lead: int = 3,
              cs_trail: int = 3, idle_pad: int = 5,
              junk_after_last: bool = False) -> Trace:
    """Cycle-sampled pins for several CS assertions.

    groups          one list of (mosi_word, miso_word) per CS assertion; several
                    words in a group are sent back to back with CS held asserted
    half            system-clock cycles between consecutive SCLK edges
    shift_delay     cycles after a shift edge before the data lines change (0 is
                    "same cycle", the largest legal value is half - 1)
    cs_lead/trail   cycles CS is asserted before the first / after the last edge
    junk_after_last if True, the data lines flip after the final sample of the
                    last word (the value there is a don't-care, rule R8)
    MISO is undriven (None) while CS is inactive, as for a real peripheral.
    """
    if not 0 <= shift_delay < half:
        raise ValueError("shift_delay must be in 0 .. half-1")
    p = cfg.pins
    inactive = 1 if cfg.cs_active_low else 0
    active = 1 - inactive
    state: Dict[str, Optional[int]] = {p.sclk: cfg.cpol, p.cs: inactive, p.mosi: 0, p.miso: None}
    trace: Trace = []

    def emit(n: int) -> None:
        for _ in range(n):
            trace.append(dict(state))

    emit(idle_pad)
    for group in groups:
        models = [spi_transfer(cfg.mode, m, s, cfg.nbits, cfg.msb_first) for m, s in group]
        first = models[0]
        state[p.mosi] = first.initial_mosi if first.initial_mosi is not None else 0
        emit(1)                                   # controller drives MOSI, then selects
        state[p.cs] = active
        state[p.miso] = first.initial_miso        # None for CPHA=1 (peripheral not driving yet)
        emit(cs_lead)
        for w, t in enumerate(models):
            last = len(t.edges) - 1
            for i, e in enumerate(t.edges):
                state[p.sclk] = e.clk
                if e.action == "shift":
                    new_mosi, new_miso = e.mosi, e.miso
                    if i == last and cfg.cpha == 0:
                        # Final shift edge of a CPHA=0 word: the next word's first bit
                        # goes out now; after the last word the value is a don't-care.
                        if w + 1 < len(models):
                            new_mosi = models[w + 1].initial_mosi
                            new_miso = models[w + 1].initial_miso
                        elif junk_after_last:
                            new_mosi, new_miso = 1 - e.mosi, 1 - e.miso
                    emit(shift_delay)
                    state[p.mosi], state[p.miso] = new_mosi, new_miso
                    emit(half - shift_delay)
                else:
                    emit(half)
        emit(cs_trail)
        state[p.cs] = inactive
        state[p.miso] = None
        emit(idle_pad)
    return trace
