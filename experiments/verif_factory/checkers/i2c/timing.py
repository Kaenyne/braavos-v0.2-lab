# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Minimum bus timings for the three I2C speed modes, in nanoseconds.

Source: NXP UM10204 Rev. 7.0, Table 11 (characteristics of the SDA and SCL bus lines).
The Standard-mode, Fast-mode, and Fast-mode Plus minima below were checked against the
NXP table; Fast-mode Plus tHD;STA is 260 ns.

Names (all minimums):
  t_low     SCL low period                     t_high    SCL high period
  t_su_sta  setup, repeated START              t_hd_sta  hold, START (to first clock)
  t_su_dat  data setup before SCL rises        t_su_sto  setup, STOP
  t_buf     bus free time between STOP and START

tHD;DAT (data hold) has a minimum of 0 in all modes, so it cannot be violated.
"""
import math
from typing import Dict

TIMING_NS: Dict[str, Dict[str, int]] = {
    "standard": dict(t_low=4700, t_high=4000, t_su_sta=4700, t_hd_sta=4000,
                     t_su_dat=250, t_su_sto=4000, t_buf=4700),
    "fast": dict(t_low=1300, t_high=600, t_su_sta=600, t_hd_sta=600,
                 t_su_dat=100, t_su_sto=600, t_buf=1300),
    "fast_plus": dict(t_low=500, t_high=260, t_su_sta=260, t_hd_sta=260,
                      t_su_dat=50, t_su_sto=260, t_buf=500),
}
NAMES = tuple(TIMING_NS["standard"])


def timing_cycles(speed: str, clk_hz: float) -> Dict[str, int]:
    """Minimum times in whole system-clock cycles (rounded up). speed 'none' = no limits."""
    if speed == "none":
        return {name: 0 for name in NAMES}
    if speed not in TIMING_NS:
        raise ValueError(f"speed must be one of {sorted(TIMING_NS)} or 'none'")
    return {name: math.ceil(ns * 1e-9 * clk_hz - 1e-9) for name, ns in TIMING_NS[speed].items()}
