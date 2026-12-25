# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Tests for the I2C checker.

  * golden   - legal waveforms built from the primitives in golden.py, at the three
               speed modes, at 60 MHz; the checker must accept them and decode them
  * corrupt  - deliberately malformed waveforms; the checker must report the expected rule
  * timing   - each minimum time, exactly at the limit (legal) and one cycle under (I4)
  * chronos  - Aanandii's ACK/NACK simulation, run through the checker

Run from the repository root:   python -m pytest tests/test_i2c_checker.py -q
"""
import pytest

from checkers.common import run_checker
from checkers.i2c.checker import I2cChecker, I2cConfig, I2cPins, I2cTransaction
from checkers.i2c.chronos_capture import PINS as CHRONOS_PINS, capture_ack_nack
from checkers.i2c.golden import I2cWaveform, with_pad_info
from checkers.i2c.timing import timing_cycles

SPEEDS = ["standard", "fast", "fast_plus"]


def check(cfg, trace):
    return run_checker(I2cChecker(cfg), trace)


def wave(cfg, **kw):
    return I2cWaveform(cfg, **kw).idle(20)


def summary(txn: I2cTransaction):
    return (txn.address, txn.read, txn.address_acked, txn.data, txn.ended_by)


# ----------------------------------------------------------------- golden
@pytest.mark.parametrize("speed", SPEEDS)
def test_golden_write(speed):
    cfg = I2cConfig(speed=speed)
    chk = check(cfg, wave(cfg).write(0x50, [0xA5, 0x3C]).idle(10).trace)
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    assert [summary(t) for t in chk.transactions] == [(0x50, False, True, [(0xA5, True), (0x3C, True)], "STOP")]


@pytest.mark.parametrize("speed", SPEEDS)
def test_golden_read_controller_nacks_the_last_byte(speed):
    cfg = I2cConfig(speed=speed)
    chk = check(cfg, wave(cfg).read(0x48, [0x12, 0x34, 0x56]).idle(10).trace)
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    assert [summary(t) for t in chk.transactions] == [
        (0x48, True, True, [(0x12, True), (0x34, True), (0x56, False)], "STOP")]


@pytest.mark.parametrize("speed", SPEEDS)
def test_golden_repeated_start(speed):
    cfg = I2cConfig(speed=speed)
    w = wave(cfg).write(0x50, [0x10], stop=False).restart()
    w.address_byte(0x50, True)
    w.byte(0x99, False)
    chk = check(cfg, w.stop().idle(10).trace)
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    t1, t2 = chk.transactions
    assert summary(t1) == (0x50, False, True, [(0x10, True)], "START") and not t1.repeated_start
    assert summary(t2) == (0x50, True, True, [(0x99, False)], "STOP") and t2.repeated_start


def test_golden_address_nack_then_stop():
    cfg = I2cConfig()
    w = wave(cfg).start()
    w.address_byte(0x2A, False, ack=False)
    chk = check(cfg, w.stop().idle(5).trace)
    assert chk.ok, chk.violations
    assert summary(chk.transactions[0]) == (0x2A, False, False, [], "STOP")


def test_golden_data_nack_then_stop():
    cfg = I2cConfig()
    chk = check(cfg, wave(cfg).write(0x50, [0x01, 0x02], acks=[True, False]).idle(5).trace)
    assert chk.ok, chk.violations
    assert chk.transactions[0].data == [(0x01, True), (0x02, False)]


def test_golden_every_data_byte_value():
    cfg = I2cConfig()
    values = list(range(256))
    chk = check(cfg, wave(cfg).write(0x7F, values).idle(5).trace)
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    assert [b for b, _ in chk.transactions[0].data] == values


@pytest.mark.parametrize("address", [0x00, 0x01, 0x3C, 0x50, 0x7F])
def test_golden_address_and_direction(address):
    cfg = I2cConfig()
    for read in (False, True):
        w = wave(cfg)
        (w.read if read else w.write)(address, [0x55])
        chk = check(cfg, w.idle(3).trace)
        assert chk.ok and (chk.transactions[0].address, chk.transactions[0].read) == (address, read)


def test_golden_back_to_back_transactions():
    cfg = I2cConfig()
    chk = check(cfg, wave(cfg).write(0x10, [1]).write(0x20, [2]).write(0x30, [3]).idle(5).trace)
    assert chk.ok, [str(v) for v in chk.violations[:3]]
    assert [t.address for t in chk.transactions] == [0x10, 0x20, 0x30]


def test_golden_with_no_timing_limits_and_tiny_timing():
    cfg = I2cConfig(speed="none")
    w = I2cWaveform(cfg, t_low=3, t_high=2, t_su_sta=1, t_hd_sta=1, t_su_sto=1, t_buf=1).idle(4)
    chk = check(cfg, w.write(0x44, [0xDE, 0xAD]).idle(3).trace)
    assert chk.ok, chk.violations
    assert chk.transactions[0].data == [(0xDE, True), (0xAD, True)]


def test_golden_pad_level_open_drain_is_legal():
    pins = I2cPins(dut_scl_oe="so", dut_scl_out="sq", dut_sda_oe="do", dut_sda_out="dq")
    cfg = I2cConfig(pins=pins)
    chk = check(cfg, with_pad_info(wave(cfg).write(0x50, [0xFF, 0x00]).idle(5).trace, pins))
    assert chk.ok, chk.violations


def test_golden_clock_stretch_inside_the_limit():
    cfg = I2cConfig(max_scl_low_cycles=500)
    w = wave(cfg).start()
    w.address_byte(0x50, False)
    w.bit(1, stretch=100)
    chk = check(cfg, w.idle(0).trace)
    assert "I5" not in chk.rules_hit()


def test_x_before_the_bus_comes_up_is_reported_once():
    cfg = I2cConfig()
    trace = [{"scl": None, "sda": None}] * 3 + wave(cfg).write(0x50, [1]).idle(3).trace
    chk = check(cfg, trace)
    assert [v.rule for v in chk.violations] == ["I0"]
    assert chk.transactions[0].address == 0x50


# ---------------------------------------------------------------- corrupt
def test_clock_without_start_is_i1():
    cfg = I2cConfig()
    w = wave(cfg)
    w.bit(1)
    w.bit(0)
    chk = check(cfg, w.idle(3).trace)
    assert chk.rules_hit() == {"I1"} and not chk.transactions


@pytest.mark.parametrize("clocks", [1, 3, 8])
def test_stop_before_nine_clocks_is_i2(clocks):
    cfg = I2cConfig()
    w = wave(cfg).start()
    for _ in range(clocks):
        w.bit(1)
    chk = check(cfg, w.stop().idle(3).trace)
    assert chk.rules_hit() == {"I2"}, chk.violations
    assert chk.transactions[0].partial_clocks == clocks


def test_ten_clocks_in_a_byte_is_i2():
    cfg = I2cConfig()
    w = wave(cfg).start()
    w.address_byte(0x50, False)
    w.byte(0xA5)
    w.bit(1)                                   # a tenth clock
    chk = check(cfg, w.stop().idle(3).trace)
    assert "I2" in chk.rules_hit(), chk.violations


def test_start_in_the_middle_of_a_byte_is_i2():
    cfg = I2cConfig()
    w = wave(cfg).start()
    for v in (1, 0, 1):
        w.bit(v)
    w.restart()
    w.address_byte(0x50, True)
    chk = check(cfg, w.stop().idle(3).trace)
    assert "I2" in chk.rules_hit(), chk.violations


def test_misplaced_start_stop_can_be_allowed_for_error_injection():
    cfg = I2cConfig(allow_misplaced_start_stop=True)
    w = wave(cfg).start()
    for v in (1, 0, 1):
        w.bit(v)
    chk = check(cfg, w.stop().idle(3).trace)
    assert chk.ok and chk.transactions[0].partial_clocks == 3


def test_clock_after_nack_is_i3():
    cfg = I2cConfig()
    chk = check(cfg, wave(cfg).write(0x50, [1, 2, 3], acks=[False, True, True]).idle(3).trace)
    assert chk.rules_hit() == {"I3"}, chk.violations


def test_clock_after_nack_allowed_when_not_strict():
    cfg = I2cConfig(strict_nack_end=False)
    chk = check(cfg, wave(cfg).write(0x50, [1, 2], acks=[False, True]).idle(3).trace)
    assert chk.ok, chk.violations


def test_trace_ending_inside_a_transaction_is_i7():
    cfg = I2cConfig()
    w = wave(cfg).start()
    w.address_byte(0x50, False)
    chk = check(cfg, w.trace)
    assert chk.rules_hit() == {"I7"}
    assert chk.transactions[0].ended_by is None


def test_x_inside_a_transaction_is_i0_and_ends_it():
    cfg = I2cConfig()
    trace = wave(cfg).write(0x50, [0x11, 0x22]).idle(3).trace
    trace[len(trace) // 2] = {"scl": 1, "sda": None}
    chk = check(cfg, trace)
    assert "I0" in chk.rules_hit()
    assert chk.transactions and chk.transactions[0].ended_by == "X"


@pytest.mark.parametrize("line", ["scl", "sda"])
def test_driving_a_line_high_is_i6(line):
    pins = I2cPins(dut_scl_oe="so", dut_scl_out="sq", dut_sda_oe="do", dut_sda_out="dq")
    cfg = I2cConfig(pins=pins)
    trace = with_pad_info(wave(cfg).write(0x50, [0x55]).idle(5).trace, pins)
    oe, out = ("so", "sq") if line == "scl" else ("do", "dq")
    for i in range(40, 60):
        trace[i][oe], trace[i][out] = 1, 1
    chk = check(cfg, trace)
    assert chk.rules_hit() == {"I6"} and len(chk.violations) == 1, chk.violations


def test_stretch_longer_than_the_limit_is_i5():
    cfg = I2cConfig(max_scl_low_cycles=200)
    w = wave(cfg).start()
    w.address_byte(0x50, False)
    w.bit(1, stretch=500)
    chk = check(cfg, w.stop().idle(3).trace)
    assert "I5" in chk.rules_hit(), chk.violations


# ----------------------------------------------------------------- timing
def run_with(cfg, **overrides):
    """A write plus a repeated START and a STOP, with the given timings, as I4 results."""
    w = I2cWaveform(cfg, **overrides).idle(200)
    w.write(0x50, [0xA5], stop=False).restart()
    w.address_byte(0x50, True)
    w.byte(0x3C, False)
    w.stop()
    w.start()                                # a second transaction right after the STOP
    w.address_byte(0x51, False)
    w.stop()
    return check(cfg, w.trace)


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("name", ["t_low", "t_high", "t_su_sta", "t_hd_sta", "t_su_sto", "t_buf"])
def test_each_minimum_time_exactly_at_the_limit_is_legal(speed, name):
    cfg = I2cConfig(speed=speed)
    chk = run_with(cfg, **{name: cfg.timing[name]})
    assert "I4" not in chk.rules_hit(), [str(v) for v in chk.violations[:2]]


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("name", ["t_low", "t_high", "t_su_sta", "t_hd_sta", "t_su_sto", "t_buf"])
def test_each_minimum_time_one_cycle_short_is_i4(speed, name):
    cfg = I2cConfig(speed=speed)
    chk = run_with(cfg, **{name: cfg.timing[name] - 1})
    assert "I4" in chk.rules_hit(), f"{speed} {name}"


@pytest.mark.parametrize("speed", SPEEDS)
def test_data_setup_boundary(speed):
    cfg = I2cConfig(speed=speed)
    t_low = I2cWaveform(cfg).t_low
    ok = run_with(cfg, hold=t_low - cfg.timing["t_su_dat"])           # setup exactly at the limit
    bad = run_with(cfg, hold=t_low - cfg.timing["t_su_dat"] + 1)      # one cycle short
    assert "I4" not in ok.rules_hit()
    assert "I4" in bad.rules_hit()


def test_timing_table_at_60_mhz():
    assert timing_cycles("fast", 60e6) == dict(t_low=78, t_high=36, t_su_sta=36, t_hd_sta=36,
                                               t_su_dat=6, t_su_sto=36, t_buf=78)
    assert timing_cycles("standard", 60e6)["t_low"] == 282
    assert timing_cycles("fast_plus", 60e6)["t_su_dat"] == 3
    assert set(timing_cycles("none", 60e6).values()) == {0}


def test_min_cycles_override_and_config_validation():
    cfg = I2cConfig(speed="fast", min_cycles={"t_low": 10})
    assert cfg.timing["t_low"] == 10 and cfg.timing["t_high"] == 36
    for bad in (dict(speed="turbo"), dict(min_cycles={"t_nope": 1}), dict(max_scl_low_cycles=0)):
        with pytest.raises(ValueError):
            I2cConfig(**bad)


# ----------------------------------------------------- Aanandii's simulation
def chronos_cfg(**kw):
    return I2cConfig(pins=I2cPins(**CHRONOS_PINS), **kw)


def test_trace_that_begins_busy_and_never_settles_is_i8():
    cfg = I2cConfig(speed="none")
    trace = [{"scl": 1, "sda": 0}] * 3 + [{"scl": 0, "sda": 0}] * 3 + [{"scl": 1, "sda": 0}] * 3
    assert check(cfg, trace).rules_hit() == {"I8"}


def test_trace_that_begins_mid_transaction_is_fine_once_a_stop_arrives():
    cfg = I2cConfig(speed="none")
    w = I2cWaveform(cfg, t_low=4, t_high=4, t_su_sta=2, t_hd_sta=2, t_su_sto=2, t_buf=3).idle(5)
    w.write(0x50, [0xA5, 0x5A])
    full = w.idle(3).trace
    cut = full[w.t_hd_sta + 5 + 30:]                 # start the capture inside the first byte
    chk = check(cfg, cut)
    assert chk.rules_hit() == set(), chk.violations   # unknown until the STOP, then idle
    assert not chk.transactions


@pytest.mark.parametrize("ack", [True, False])
def test_chronos_ack_nack_sim_obeys_open_drain(ack):
    """Rule I6: his core only ever pulls SCL and SDA low or releases them."""
    chk = check(chronos_cfg(speed="none"), capture_ack_nack(ack))
    assert "I6" not in chk.rules_hit()


def test_chronos_nack_sim_has_no_start_so_the_clock_is_flagged():
    chk = check(chronos_cfg(speed="none"), capture_ack_nack(False))
    assert chk.rules_hit() == {"I1"}
    assert not chk.transactions                # nothing to decode: there was no START


def test_chronos_ack_sim_starts_with_sda_low_so_nothing_can_be_checked():
    chk = check(chronos_cfg(speed="none"), capture_ack_nack(True))
    assert chk.rules_hit() == {"I8"}
    assert not chk.transactions


def test_chronos_ack_sim_target_holds_sda_low_from_the_first_cycle():
    rows = capture_ack_nack(True)
    assert rows[0]["sda"] == 0 and rows[0]["sda_oe"] == 0     # nobody on the chip is driving it
