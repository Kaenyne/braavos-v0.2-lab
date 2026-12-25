# Attribution: Imported from upstream/codex/bus-protocol-checker
# (test/protocol-checker/, Pair 3 standalone SPI & I2C bus protocol checkers).
# Package prefix adapted from `protocols.*` to `checkers.*` for verif_factory.
from dataclasses import dataclass
from typing import List, Tuple, Optional


@dataclass(slots=True, frozen=True)
class Instruction:
    op: str          # "SET", "RELEASE", "WAIT", "JMP_PIN_HIGH", "JMP", "HALT"
    pin: int = 0     # Pin index on uio[7:0] (0..7)
    val: int = 0     # Logic value (0/1) for SET, or delay cycles for WAIT
    target: int = 0  # Target PC index for jump instructions


class ChronosCore:
    """Bitmask-based cycle-accurate model of CHRONOS on uio[7:0]."""
    __slots__ = ("program", "pc", "halted", "wait_remaining", "uio_out", "uio_oe", "sync_ff1", "sync_ff2")

    def __init__(self, program: List[Instruction]):
        self.program = program
        self.pc = 0
        self.halted = False
        self.wait_remaining = 0
        self.uio_out = 0x00
        self.uio_oe = 0x00
        self.sync_ff1 = 0xFF
        self.sync_ff2 = 0xFF

    def sample_inputs(self, wire_in: int):
        """2-FF synchronizer on 60 MHz clock using 8-bit bitmasks."""
        self.sync_ff2 = self.sync_ff1
        self.sync_ff1 = wire_in & 0xFF

    def step(self):
        if self.halted:
            return
        if self.wait_remaining > 0:
            self.wait_remaining -= 1
            return
        if self.pc >= len(self.program):
            self.halted = True
            return

        instr = self.program[self.pc]
        op = instr.op
        mask = 1 << instr.pin

        if op == "SET":
            self.uio_oe |= mask
            if instr.val & 1:
                self.uio_out |= mask
            else:
                self.uio_out &= ~mask
            self.pc += 1
        elif op == "RELEASE":
            self.uio_oe &= ~mask
            self.pc += 1
        elif op == "WAIT":
            self.wait_remaining = instr.val - 1 if instr.val > 1 else 0
            self.pc += 1
        elif op == "JMP_PIN_HIGH":
            self.pc = instr.target if (self.sync_ff2 & mask) else (self.pc + 1)
        elif op == "JMP":
            self.pc = instr.target
        elif op == "HALT":
            self.halted = True
        else:
            raise ValueError(f"Unknown opcode: {op}")


class I2CTargetResponder:
    """External I2C target using bitmasks for OE and OUT."""
    __slots__ = ("respond_with_ack", "sda_mask", "target_oe", "target_out")

    def __init__(self, respond_with_ack: bool, sda_pin: int = 1):
        self.respond_with_ack = respond_with_ack
        self.sda_mask = 1 << sda_pin
        self.target_oe = 0x00
        self.target_out = 0x00

    def update(self, scl_high: bool, chronos_sda_oe: bool):
        if not chronos_sda_oe and self.respond_with_ack:
            self.target_oe = self.sda_mask
        elif not scl_high:
            self.target_oe = 0x00


def build_ack_nack_program(scl: int = 0, sda: int = 1, status_pin: int = 2, half_bit: int = 10) -> List[Instruction]:
    return [
        Instruction("SET", pin=scl, val=0),
        Instruction("SET", pin=sda, val=0),
        Instruction("WAIT", val=half_bit),
        Instruction("RELEASE", pin=sda),
        Instruction("WAIT", val=half_bit),
        Instruction("RELEASE", pin=scl),
        Instruction("WAIT", val=half_bit),
        Instruction("JMP_PIN_HIGH", pin=sda, target=12),
        # ACK path (PC 8..11)
        Instruction("SET", pin=status_pin, val=0),
        Instruction("SET", pin=scl, val=0),
        Instruction("WAIT", val=half_bit),
        Instruction("HALT"),
        # NACK path -> STOP condition (PC 12..19)
        Instruction("SET", pin=status_pin, val=1),
        Instruction("SET", pin=scl, val=0),
        Instruction("SET", pin=sda, val=0),
        Instruction("WAIT", val=half_bit),
        Instruction("RELEASE", pin=scl),
        Instruction("WAIT", val=half_bit),
        Instruction("RELEASE", pin=sda),
        Instruction("HALT"),
    ]


def run_test(expect_ack: bool, max_cycles: int = 200, record_trace: bool = True) -> dict:
    SCL, SDA, STATUS = 0, 1, 2
    scl_mask, sda_mask, status_mask = 1 << SCL, 1 << SDA, 1 << STATUS
    od_mask = scl_mask | sda_mask

    core = ChronosCore(build_ack_nack_program(SCL, SDA, STATUS, half_bit=10))
    target = I2CTargetResponder(respond_with_ack=expect_ack, sda_pin=SDA)
    trace: Optional[List[Tuple[int, int, int, int, int, int]]] = [] if record_trace else None

    for cycle in range(max_cycles):
        # Safety check: fail immediately if CHRONOS drives push-pull '1' on SCL or SDA
        if core.uio_oe & core.uio_out & od_mask:
            raise AssertionError(f"[Cycle {cycle}] ILLEGAL PUSH-PULL HIGH on open-drain I2C pin!")

        scl_high = not (core.uio_oe & scl_mask and not (core.uio_out & scl_mask))
        target.update(scl_high, bool(core.uio_oe & sda_mask))

        # Wired-AND bus resolution in one bitwise expression
        chronos_low = core.uio_oe & ~core.uio_out & od_mask
        target_low = target.target_oe & ~target.target_out & sda_mask
        status_bit = core.uio_out & status_mask
        wire_bus = (0xFF & ~(chronos_low | target_low) & ~status_mask) | status_bit

        core.sample_inputs(wire_bus)

        if record_trace:
            trace.append((
                cycle,
                core.pc,
                (wire_bus >> SCL) & 1,
                (wire_bus >> SDA) & 1,
                (core.uio_oe >> SDA) & 1,
                (core.uio_out >> STATUS) & 1,
            ))

        core.step()
        if core.halted:
            break

    assert core.halted, "Simulation timed out before HALT!"
    final_status = (core.uio_out >> STATUS) & 1
    expected_status = 0 if expect_ack else 1
    assert final_status == expected_status, f"Expected status={expected_status}, got {final_status}"

    return {
        "mode": "ACK" if expect_ack else "NACK",
        "cycles": cycle + 1,
        "final_pc": core.pc,
        "status_pin": final_status,
        "trace": trace,
    }


if __name__ == "__main__":
    for ack_mode in (True, False):
        res = run_test(expect_ack=ack_mode, record_trace=True)
        print(f"[{res['mode']} TEST PASSED] cycles={res['cycles']}, final_pc={res['final_pc']}, status={res['status_pin']}")
        for row in res["trace"][:8]:
            print(f"  cyc={row[0]:02d} pc={row[1]:02d} SCL={row[2]} SDA={row[3]} SDA_OE={row[4]} STATUS={row[5]}")
        print("  ...")
