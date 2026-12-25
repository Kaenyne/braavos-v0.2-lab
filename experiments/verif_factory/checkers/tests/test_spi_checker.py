# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Tests for the SPI checker.

Three kinds of test:
  * golden   - legal traces built from the reference model; the checker must accept
               them and decode exactly the words that were sent
  * mutation - the same traces deliberately broken; the checker must report the
               expected rule
  * config   - parameters, pin names and edge cases

Run from the repository root:   python -m pytest tests/test_spi_checker.py -q
"""
import pytest

from checkers.common import run_checker
from checkers.spi import mutations as mut
from checkers.spi.checker import SpiChecker, SpiConfig, SpiPins
from checkers.spi.golden import spi_trace

MODES = [0, 1, 2, 3]
ORDERS = [True, False]


def check(cfg, trace):
    return run_checker(SpiChecker(cfg), trace)


def words(chk):
    return ([t.mosi_words for t in chk.transactions],
            [t.miso_words for t in chk.transactions])


def one_word(cfg, mosi=0xA5, miso=0x5A, **kw):
    """Trace with a single CS assertion carrying a single word."""
    top = (1 << cfg.nbits) - 1
    return spi_trace(cfg, [[(mosi & top, miso & top)]], **kw)


# ----------------------------------------------------------------- golden
def test_figure_mode0_0xA5_0xBA():
    cfg = SpiConfig(mode=0)
    chk = check(cfg, spi_trace(cfg, [[(0xA5, 0xBA)]]))
    assert chk.ok, chk.violations
    assert words(chk) == ([[0xA5]], [[0xBA]])
    assert chk.transactions[0].edge_count == 16 and chk.transactions[0].complete


@pytest.mark.parametrize("delay", [0, 2])
@pytest.mark.parametrize("msb", ORDERS)
@pytest.mark.parametrize("mode", MODES)
def test_golden_all_256_bytes(mode, msb, delay):
    """All 256 byte values, 16 words per CS assertion, in every mode and bit order."""
    cfg = SpiConfig(mode=mode, msb_first=msb)
    pairs = [(b, 255 - b) for b in range(256)]
    groups = [pairs[i:i + 16] for i in range(0, 256, 16)]
    chk = check(cfg, spi_trace(cfg, groups, half=3, shift_delay=delay))
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    assert words(chk) == ([[m for m, _ in g] for g in groups], [[s for _, s in g] for g in groups])


@pytest.mark.parametrize("nbits", [1, 4, 8, 16])
@pytest.mark.parametrize("msb", ORDERS)
@pytest.mark.parametrize("mode", MODES)
def test_golden_word_lengths(mode, msb, nbits):
    cfg = SpiConfig(mode=mode, msb_first=msb, nbits=nbits)
    top = (1 << nbits) - 1
    values = sorted({0, 1 & top, top, top // 2, 0xA5A5 & top, 0x5A5A & top, 0x1234 & top})
    groups = [[(v, top - v) for v in values]]
    chk = check(cfg, spi_trace(cfg, groups))
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    assert words(chk) == ([values], [[top - v for v in values]])


@pytest.mark.parametrize("mode", MODES)
def test_golden_cs_toggled_between_words(mode):
    cfg = SpiConfig(mode=mode)
    groups = [[(0x12, 0x34)], [(0xAB, 0xCD)], [(0x00, 0xFF)]]
    chk = check(cfg, spi_trace(cfg, groups))
    assert chk.ok, chk.violations
    assert words(chk) == ([[0x12], [0xAB], [0x00]], [[0x34], [0xCD], [0xFF]])


@pytest.mark.parametrize("mode", MODES)
def test_r8_data_after_final_sample_is_dont_care(mode):
    """The data lines flip after the last bit; the checker must not complain."""
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, one_word(cfg, 0x01, 0x80, junk_after_last=True))
    assert chk.ok, chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_golden_with_zero_and_max_shift_delay(mode):
    cfg = SpiConfig(mode=mode)
    for delay in (0, 3):
        chk = check(cfg, one_word(cfg, 0xC3, 0x3C, shift_delay=delay))
        assert chk.ok, chk.violations


def test_custom_pin_names_and_active_high_cs():
    cfg = SpiConfig(mode=3, cs_active_low=False, pins=SpiPins("clk", "ss", "copi", "cipo"))
    chk = check(cfg, spi_trace(cfg, [[(0x9C, 0x63), (0x01, 0xFE)]]))
    assert chk.ok, chk.violations
    assert words(chk) == ([[0x9C, 0x01]], [[0x63, 0xFE]])


def test_trace_starting_with_cs_already_asserted():
    cfg = SpiConfig(mode=1)
    trace = one_word(cfg, 0x77, 0x88, idle_pad=5)[6:]          # first sample has CS asserted
    chk = check(cfg, trace)
    assert chk.ok, chk.violations
    assert words(chk) == ([[0x77]], [[0x88]])


# -------------------------------------------------------------- mutations
@pytest.mark.parametrize("pin", ["mosi", "miso"])
@pytest.mark.parametrize("mode", MODES)
def test_data_changes_on_sample_edge_is_r3(mode, pin):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.flip_data_on_sample_edge(one_word(cfg), cfg, pin, nth=1))
    assert "R3" in chk.rules_hit(), chk.violations


@pytest.mark.parametrize("pin", ["mosi", "miso"])
@pytest.mark.parametrize("mode", MODES)
def test_data_changes_on_first_edge(mode, pin):
    """CPHA=0: the first bit must already be there (R4). CPHA=1: plain R3."""
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.flip_data_on_sample_edge(one_word(cfg), cfg, pin, nth=0))
    assert ("R4" if cfg.cpha == 0 else "R3") in chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_undefined_data_at_sample_edge_is_r0(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.undefine_data_at_sample_edge(one_word(cfg), cfg, "miso", nth=1))
    assert chk.rules_hit() == {"R0"}, chk.violations
    assert chk.transactions[0].miso_words == [None]


@pytest.mark.parametrize("mode", MODES)
def test_undefined_cs_is_r0(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.undefine_cs(one_word(cfg), cfg))
    assert "R0" in chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_dropped_last_edge_is_r2_and_r7(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.drop_last_edge(one_word(cfg), cfg))
    assert {"R2", "R7"} <= chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_clock_glitch_is_r2(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.glitch_clock(one_word(cfg), cfg))
    assert "R2" in chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_clock_glitch_is_r9_when_spacing_is_limited(mode):
    cfg = SpiConfig(mode=mode, min_half_period=2)
    chk = check(cfg, mut.glitch_clock(one_word(cfg), cfg))
    assert "R9" in chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_cs_released_mid_word(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.release_cs_mid_word(one_word(cfg), cfg))
    assert {"R2", "R7", "R10"} <= chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_cs_released_with_last_edge_is_r10(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, mut.release_cs_with_last_edge(one_word(cfg), cfg))
    assert chk.rules_hit() == {"R10"}, chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_cs_asserted_with_first_edge_is_r10(mode):
    cfg = SpiConfig(mode=mode)
    chk = check(cfg, one_word(cfg, cs_lead=0))
    assert "R10" in chk.rules_hit(), chk.violations


@pytest.mark.parametrize("mode", MODES)
def test_clock_idle_at_wrong_level_is_r1(mode):
    """A design that idles SCLK at the wrong level for the configured mode."""
    golden_cfg = SpiConfig(mode=mode)
    chk = check(SpiConfig(mode=mode ^ 2), one_word(golden_cfg))
    assert "R1" in chk.rules_hit(), chk.violations


def test_clock_not_idle_when_cs_asserted_is_r1():
    cfg = SpiConfig(mode=0)
    rows = [(0, 1), (0, 1), (1, 1), (1, 1), (1, 0), (1, 0), (1, 1)]     # (sclk, cs)
    trace = [{"sclk": s, "cs": c, "mosi": 0, "miso": None} for s, c in rows]
    chk = check(cfg, trace)
    assert {"R10", "R1", "R7"} <= chk.rules_hit(), chk.violations


def test_trace_ending_with_cs_asserted():
    cfg = SpiConfig(mode=0)
    trace = one_word(cfg)
    chk = check(cfg, trace[:len(trace) // 2 + 6])
    assert "R10" in chk.rules_hit()
    assert chk.transactions and not chk.transactions[-1].complete


# ------------------------------------------------------------- parameters
def test_data_hold_parameter():
    """A change one cycle after a sample edge is only a violation if hold >= 2."""
    base = SpiConfig(mode=0)
    trace = mut.flip_data_after_sample_edge(one_word(base), base, "mosi", nth=1)
    assert check(base, trace).ok
    assert "R3" in check(SpiConfig(mode=0, data_hold_cycles=2), trace).rules_hit()


def test_data_setup_parameter_boundary():
    """With half=6 and shift_delay=1, data is stable 5 cycles before a sample edge."""
    cfg_ok = SpiConfig(mode=0, data_setup_cycles=5)
    cfg_bad = SpiConfig(mode=0, data_setup_cycles=6)
    trace = one_word(cfg_ok, half=6, shift_delay=1, cs_lead=6)
    assert check(cfg_ok, trace).ok
    assert "R3" in check(cfg_bad, trace).rules_hit()


def test_half_period_limits():
    trace = one_word(SpiConfig(mode=0), half=4)
    assert check(SpiConfig(mode=0, min_half_period=4, max_half_period=4), trace).ok
    assert "R9" in check(SpiConfig(mode=0, min_half_period=5), trace).rules_hit()
    assert "R9" in check(SpiConfig(mode=0, max_half_period=3), trace).rules_hit()


@pytest.mark.parametrize("bad", [dict(mode=4), dict(nbits=0), dict(data_setup_cycles=0),
                                 dict(data_hold_cycles=0), dict(cs_setup_cycles=-1)])
def test_config_validation(bad):
    with pytest.raises(ValueError):
        SpiConfig(**bad)


# -------------------------------------------------- known limitation
@pytest.mark.parametrize("mode", [0, 2])
def test_wrong_phase_one_cycle_late_is_only_caught_by_hold(mode):
    """
    A CPHA=0 design is checked as if it were CPHA=1. Its data changes one cycle
    after the edge the checker treats as the sample edge, so the lines are stable
    *in* the sample-edge cycle and, at the default 1-cycle hold, no wire-level rule
    fires and the words decode correctly. Raising data_hold_cycles to 2 flags it
    (R3). If the data changes in the same cycle as the edge, R3 fires at defaults.
    The lesson: the defaults are lenient until the real hold time (rule R9) is set.
    """
    actual = SpiConfig(mode=mode)
    checked_as = SpiConfig(mode=mode ^ 1)
    late = one_word(actual, 0xA5, 0x5A, shift_delay=1)
    chk = check(checked_as, late)
    assert chk.ok, chk.violations
    assert words(chk) == ([[0xA5]], [[0x5A]])
    assert "R3" in check(SpiConfig(mode=mode ^ 1, data_hold_cycles=2), late).rules_hit()
    same_cycle = one_word(actual, 0xA5, 0x5A, shift_delay=0)
    assert "R3" in check(checked_as, same_cycle).rules_hit()


@pytest.mark.parametrize("mode", [1, 3])
def test_wrong_phase_other_direction_corrupts_data(mode):
    """
    A CPHA=1 design is checked as if it were CPHA=0. The checker samples at the
    edge where this design is only just shifting, so it reads the previous bit:
    the decoded words are wrong (scoreboard rule R6) and MISO is still undriven
    at the first sample (R0). Same-cycle shifting also fires R4.
    """
    actual = SpiConfig(mode=mode)
    checked_as = SpiConfig(mode=mode ^ 1)
    chk = check(checked_as, one_word(actual, 0xA5, 0x5A, shift_delay=1))
    assert words(chk) != ([[0xA5]], [[0x5A]])
    assert "R0" in chk.rules_hit()
    same_cycle = one_word(actual, 0xA5, 0x5A, shift_delay=0)
    assert "R4" in check(checked_as, same_cycle).rules_hit()
