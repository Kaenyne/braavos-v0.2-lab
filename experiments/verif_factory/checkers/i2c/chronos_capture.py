# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
"""
Capture checker-ready pin samples from Aanandii's CHRONOS ACK/NACK simulation
(ack_nack_simulation.py, included unmodified).

`capture_ack_nack` mirrors the loop in that file's `run_test()` line for line, and adds
one thing: it records, every cycle, the resolved SCL/SDA wires and the chip's own
output and output-enable for SCL and SDA, so the I2C checker can be run on it.
"""
from typing import Dict, List

from checkers.i2c.ack_nack_simulation import (ChronosCore, I2CTargetResponder,
                                               build_ack_nack_program)

PINS = dict(scl="scl", sda="sda", dut_scl_oe="scl_oe", dut_scl_out="scl_out",
            dut_sda_oe="sda_oe", dut_sda_out="sda_out")


def capture_ack_nack(expect_ack: bool, half_bit: int = 10, max_cycles: int = 200) -> List[Dict[str, int]]:
    SCL, SDA, STATUS = 0, 1, 2
    scl_mask, sda_mask, status_mask = 1 << SCL, 1 << SDA, 1 << STATUS
    od_mask = scl_mask | sda_mask
    core = ChronosCore(build_ack_nack_program(SCL, SDA, STATUS, half_bit=half_bit))
    target = I2CTargetResponder(respond_with_ack=expect_ack, sda_pin=SDA)
    rows: List[Dict[str, int]] = []
    for _ in range(max_cycles):
        if core.uio_oe & core.uio_out & od_mask:
            pass        # the original raises here; the checker reports it as rule I6 instead
        scl_high = not (core.uio_oe & scl_mask and not (core.uio_out & scl_mask))
        target.update(scl_high, bool(core.uio_oe & sda_mask))
        chronos_low = core.uio_oe & ~core.uio_out & od_mask
        target_low = target.target_oe & ~target.target_out & sda_mask
        status_bit = core.uio_out & status_mask
        wire_bus = (0xFF & ~(chronos_low | target_low) & ~status_mask) | status_bit
        core.sample_inputs(wire_bus)
        rows.append({
            "scl": (wire_bus >> SCL) & 1, "sda": (wire_bus >> SDA) & 1,
            "scl_oe": (core.uio_oe >> SCL) & 1, "scl_out": (core.uio_out >> SCL) & 1,
            "sda_oe": (core.uio_oe >> SDA) & 1, "sda_out": (core.uio_out >> SDA) & 1,
        })
        core.step()
        if core.halted:
            break
    return rows
