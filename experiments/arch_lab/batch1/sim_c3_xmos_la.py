"""
Candidate 3: XMOS-Style Timestamped Event Engine + 2nd-SRAM Logic Analyzer / Glitch Fuzzer
Cycle-accurate 60 MHz Python behavioral simulator.

Architecture summary (targets Tiny Tapeout ttihp27a, 8x4 tiles, 60 MHz):
  - Shared 16-bit 60 MHz free-running hardware cycle counter (`TIMER`, 16.67 ns/tick, 1.092 ms wrap).
  - 2x Timestamped Event Engines (each 64x24-bit store) with buffered Timed Ports:
      * OUT_AT(T, val, oe): 2-entry hardware timed-output compare queue — drives pin on EXACT
        cycle `TIMER == T` with zero jitter, removing all manual delay-loop counting!
      * WAIT_EDGE(pin, dir -> TS): blocks at 0 overhead until edge, latches exact 16-bit `TIMER`.
      * IN_AT(T, pin): hardware timed-input capture on EXACT cycle `TIMER == T`.
      * SELECT_AT(T, abort_cond -> target): XMOS-style multi-event wait (e.g. sample @ T OR SE0!).
  - Dedicated 2nd IHP 512x16 SRAM macro (4.5% area) Dual-Purpose Peripheral:
      * Mode A: RLE-Compressed 60 MHz Logic Analyzer (8-bit pin state + 8-bit run len = 16b/word)
      * Mode B: Deterministic Cycle-Accurate Glitch / Fault Injector (bit-flip, CRC fault,
        stuff-error injection, I2C clock stretch injection).
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
from wire_bus import BitSerialCRC, PinDriver


# =============================================================================
# 2nd SRAM (512 x 16-bit) Dual-Purpose Engine: RLE Logic Analyzer + Glitch Fuzzer
# =============================================================================

class SRAM512x16LogicAnalyzer:
    """
    Cycle-accurate 60 MHz RLE-compressed Logic Analyzer backed by one 512x16 IHP SRAM.
    Word encoding: [15:8] = 8-bit pin_state, [7:0] = run_length (1..255 clocks).
    Zero lost cycles on long runs (>255 clocks flushes a 255-clock word and continues).
    """

    CAPACITY = 512

    def __init__(self, trigger_mask: int = 0x00, trigger_val: int = 0x00, armed: bool = True):
        self.sram: List[int] = []
        self.trigger_mask = trigger_mask
        self.trigger_val = trigger_val
        self.armed = armed
        self.triggered = (trigger_mask == 0)
        self.cur_state: Optional[int] = None
        self.cur_run: int = 0
        self.total_cycles_captured: int = 0
        self.overflowed: bool = False

    def step(self, bus_val: int):
        if not self.armed or self.overflowed:
            return
        v = bus_val & 0xFF
        if not self.triggered:
            if (v & self.trigger_mask) == (self.trigger_val & self.trigger_mask):
                self.triggered = True
            else:
                return

        self.total_cycles_captured += 1
        if self.cur_state is None:
            self.cur_state = v
            self.cur_run = 1
        elif v == self.cur_state and self.cur_run < 255:
            self.cur_run += 1
        else:
            if len(self.sram) < self.CAPACITY:
                self.sram.append((self.cur_state << 8) | self.cur_run)
                self.cur_state = v
                self.cur_run = 1
            else:
                self.overflowed = True

    def flush(self):
        if self.cur_state is not None and self.cur_run > 0 and len(self.sram) < self.CAPACITY:
            self.sram.append((self.cur_state << 8) | self.cur_run)
            self.cur_run = 0

    def decompress(self) -> List[int]:
        """Reconstruct exact 60 MHz cycle-by-cycle waveform from 512x16 SRAM."""
        out: List[int] = []
        for word in self.sram:
            state = (word >> 8) & 0xFF
            run = word & 0xFF
            out.extend([state] * run)
        return out

    def stats(self) -> Dict:
        self.flush()
        words = len(self.sram)
        ratio = (self.total_cycles_captured / words) if words > 0 else 0.0
        return {
            "sram_words_used": words,
            "sram_capacity": self.CAPACITY,
            "cycles_captured": self.total_cycles_captured,
            "compression_ratio": round(ratio, 2),
            "overflowed": self.overflowed,
        }


@dataclass
class GlitchRule:
    """Stored as 2x 16-bit words in the 512x16 SRAM (up to 256 deterministic fault rules)."""
    start_cycle: int
    duration: int
    pin_mask: int
    mode: str  # "FLIP", "FORCE_LOW", "FORCE_HIGH"


class SRAM512x16GlitchFuzzer:
    """
    Deterministic Cycle-Accurate Glitch / Fault Injector backed by the 2nd 512x16 SRAM.
    Hooks directly into WireBus.glitch_hook to inject bit-flips, bad CRCs, stuff errors,
    or I2C clock stretches at exact 60 MHz cycle offsets!
    """

    MAX_RULES = 256  # 2x 16-bit words per rule in 512x16 SRAM

    def __init__(self, rules: Optional[List[GlitchRule]] = None):
        self.rules: List[GlitchRule] = list(rules or [])
        if len(self.rules) > self.MAX_RULES:
            raise ValueError("Exceeds 512x16 SRAM glitch table capacity")
        self.glitches_injected: int = 0
        self._fired_rules: set = set()

    def __call__(self, cycle: int, bus_val: int) -> int:
        out = bus_val
        for idx, r in enumerate(self.rules):
            if r.start_cycle <= cycle < r.start_cycle + r.duration:
                if r.mode == "FLIP":
                    out ^= r.pin_mask
                elif r.mode == "FORCE_LOW":
                    out &= ~r.pin_mask
                elif r.mode == "FORCE_HIGH":
                    out |= r.pin_mask
                if idx not in self._fired_rules:
                    self._fired_rules.add(idx)
                    self.glitches_injected += 1
        return out


# =============================================================================
# XMOS-Style Timestamped Event Engine (24-bit ISA, 64 words/engine)
# =============================================================================

@dataclass
class XMOSInsn:
    """
    Compact 24-bit Event-Engine instruction:
      op:
        - SYNC_T:      T = TIMER + imm (anchor schedule to current 60 MHz cycle!)
        - ADD_T:       T = (T + imm) & 0xFFFF
        - OUT_AT:      enqueue timed pin op @ T (optionally T += step)
        - OUT_TSR_AT:  shift TSR (with optional CAN/USB stuff replay + CRC tap) and enqueue @ T
        - OUT_MANCH_AT:enqueue 2-half-bit Manchester @ T and T+half (zero hardcoded coder needed, or 2x OUT_TSR_PEEK_AT!)
        - OUT_PEEK_AT: enqueue ~tsr_bit @ T (no shift)
        - OUT_INV_AT:  enqueue tsr_bit @ T (shift + optional CRC tap)
        - OUT_DIFF_AT: enqueue USB NRZI differential bit (with optional 6-ones stuff + CRC tap) @ T
        - IN_AT:       wait until TIMER == T, sample pin (or arb collision / NRZI) into RSR
        - SELECT_IN_AT:XMOS select: wait until (TIMER == T -> sample NRZI) OR (SE0 -> jump target)!
        - WAIT_EDGE:   wait for edge/level (RISE, FALL, HIGH, LOW, DIFF_K), capture TS = TIMER!
        - WAIT_DRAIN:  wait until timed-output queue is empty
        - LOAD_CRC:    load CRC value into TSR
        - CTL:         STUFF, LD_X, SHIFT_BITS, PUSH, PULL, CRC_INIT, RX_SYNC_J, HALT
        - JCOND:       branch on X_NZ, COLLISION, TSR_BIT0, ALWAYS
    """
    op: str
    arg: object = None
    step_t: int = 0       # auto-increment T by step_t after queueing/sampling!
    oe: str = "KEEP"      # KEEP, DRV, HIZ, OD, DIFF_TX, DIFF_RX
    crc: str = "NONE"     # NONE, TX, RX
    pin: Optional[int] = None


@dataclass
class TimedEvent:
    target_t: int
    kind: str    # "PIN", "DIFF", "AUX"
    pin: int
    val: int
    oe: str


class XMOSTimestampEngine:
    """Cycle-accurate 60 MHz XMOS-style Timestamped Event Engine simulator."""

    TIMER_MASK = 0xFFFF
    OUT_QUEUE_DEPTH = 2  # 2-entry hardware timed-output compare buffer (just like XMOS!)

    def __init__(self, driver: PinDriver,
                 tx_pin: int = 0, rx_pin: int = 0, clk_pin: int = 1,
                 dp_pin: int = 0, dm_pin: int = 1, aux_pin: int = 3,
                 msb_first: bool = True, shift_bits: int = 8,
                 autopull: bool = True, autopush: bool = False):
        self.drv = driver
        self.tx_pin = tx_pin
        self.rx_pin = rx_pin
        self.clk_pin = clk_pin
        self.dp_pin = dp_pin
        self.dm_pin = dm_pin
        self.aux_pin = aux_pin
        self.msb_first = msb_first
        self.shift_bits = shift_bits
        self.autopull = autopull
        self.autopush = autopush

        self.prog: List[XMOSInsn] = []
        self.pc: int = 0
        self.halted: bool = False

        # 16-bit 60 MHz hardware timer & timestamp registers
        self.timer: int = 0
        self.t_reg: int = 0         # scheduled timestamp T
        self.ts_reg: int = 0        # last captured edge timestamp TS
        self.ts_prev: int = 0
        self.x_reg: int = 0

        # 2-entry hardware timed-output compare queue
        self.out_q: List[TimedEvent] = []

        # Shift registers & FIFOs
        self.tx_fifo: List[int] = []
        self.rx_fifo: List[int] = []
        self.tsr: int = 0
        self.tsr_rem: int = 0
        self.rsr: int = 0
        self.rsr_cnt: int = 0

        # Optional stream counters for CAN/USB stuffing
        self.stuff_mode: str = "OFF"
        self.tx_last_bit: int = -1
        self.tx_run: int = 0
        self.tx_nrzi_j: bool = True
        self.rx_nrzi_j: bool = True
        self.rx_ones: int = 0

        self.collision: bool = False
        self.prev_bus: int = 0xFF
        self.crc = BitSerialCRC()
        self.cycles_executed: int = 0
        self.insns_executed: int = 0

    def load_program(self, prog: List[XMOSInsn]):
        if len(prog) > 64:
            raise ValueError(f"XMOS engine program exceeds 64-word store: {len(prog)}")
        self.prog = prog
        self.pc = 0
        self.halted = False
        self.out_q = []

    def _pull_tsr(self):
        if self.tx_fifo:
            self.tsr = self.tx_fifo.pop(0)
            self.tsr_rem = self.shift_bits

    def _peek_tsr_bit(self) -> int:
        if self.tsr_rem == 0 and self.autopull and self.tx_fifo:
            self._pull_tsr()
        if self.msb_first:
            return (self.tsr >> (self.shift_bits - 1)) & 1
        return self.tsr & 1

    def _shift_tsr_bit(self) -> int:
        b = self._peek_tsr_bit()
        if self.msb_first:
            self.tsr = (self.tsr << 1) & ((1 << self.shift_bits) - 1)
        else:
            self.tsr >>= 1
        if self.tsr_rem > 0:
            self.tsr_rem -= 1
        return b

    def _push_rsr_bit(self, bit: int):
        b = bit & 1
        if self.msb_first:
            self.rsr = ((self.rsr << 1) | b) & ((1 << self.shift_bits) - 1)
        else:
            self.rsr = (self.rsr >> 1) | (b << (self.shift_bits - 1))
        self.rsr_cnt += 1
        if self.autopush and self.rsr_cnt >= self.shift_bits:
            self.rx_fifo.append(self.rsr)
            self.rsr = 0
            self.rsr_cnt = 0

    def _apply_timed_event(self, ev: TimedEvent):
        if ev.kind == "DIFF":
            mask = (1 << self.dp_pin) | (1 << self.dm_pin)
            if ev.oe == "DIFF_RX":
                self.drv.oe &= ~mask
            else:
                self.drv.oe |= mask
                self.drv.out &= ~mask
                if ev.val & 1:
                    self.drv.out |= (1 << self.dp_pin)
                if ev.val & 2:
                    self.drv.out |= (1 << self.dm_pin)
        else:
            bit = 1 << ev.pin
            if ev.oe == "HIZ":
                self.drv.oe &= ~bit
            elif ev.oe == "OD":
                if ev.val == 0:
                    self.drv.oe |= bit
                    self.drv.out &= ~bit
                else:
                    self.drv.oe &= ~bit
            elif ev.oe == "DRV":
                self.drv.oe |= bit
                if ev.val:
                    self.drv.out |= bit
                else:
                    self.drv.out &= ~bit

    def _time_reached(self, target_t: int) -> bool:
        """Signed 16-bit wrap-safe comparison: True if timer >= target_t (mod 65536)."""
        diff = (self.timer - target_t) & self.TIMER_MASK
        return diff < 0x8000

    def step(self, bus_val: int):
        # 1. Hardware Timed-Output Compare Port runs EVERY 60 MHz cycle autonomously!
        while self.out_q and self._time_reached(self.out_q[0].target_t):
            self._apply_timed_event(self.out_q.pop(0))

        if self.halted:
            self.timer = (self.timer + 1) & self.TIMER_MASK
            self.prev_bus = bus_val
            return

        self.cycles_executed += 1

        if self.pc >= len(self.prog):
            self.halted = True
            self.timer = (self.timer + 1) & self.TIMER_MASK
            self.prev_bus = bus_val
            return

        insn = self.prog[self.pc]
        op = insn.op

        # --- Blocking / Stalling Port Operations ---
        if op in ("OUT_AT", "OUT_TSR_AT", "OUT_PEEK_AT", "OUT_INV_AT", "OUT_DIFF_AT"):
            if len(self.out_q) >= self.OUT_QUEUE_DEPTH:
                # Hardware backpressure: stall 1 cycle until port emits head!
                self.timer = (self.timer + 1) & self.TIMER_MASK
                self.prev_bus = bus_val
                return

        if op == "WAIT_DRAIN":
            if self.out_q:
                self.timer = (self.timer + 1) & self.TIMER_MASK
                self.prev_bus = bus_val
                return
            self.pc += 1
            self.insns_executed += 1
            self.timer = (self.timer + 1) & self.TIMER_MASK
            self.prev_bus = bus_val
            return

        if op == "WAIT_EDGE":
            kind, pin = insn.arg
            cur = (bus_val >> pin) & 1
            prv = (self.prev_bus >> pin) & 1
            hit = False
            if kind == "HIGH":
                hit = (cur == 1)
            elif kind == "LOW":
                hit = (cur == 0)
            elif kind == "RISE":
                hit = (prv == 0 and cur == 1)
            elif kind == "FALL":
                hit = (prv == 1 and cur == 0)
            elif kind == "DIFF_K":
                dp = (bus_val >> self.dp_pin) & 1
                dm = (bus_val >> self.dm_pin) & 1
                hit = (dp == 1 and dm == 0)
            if not hit:
                self.timer = (self.timer + 1) & self.TIMER_MASK
                self.prev_bus = bus_val
                return
            # Capture exact 16-bit cycle timestamp!
            self.ts_prev = self.ts_reg
            self.ts_reg = self.timer
            self.t_reg = (self.timer + insn.step_t) & self.TIMER_MASK
            self.pc += 1
            self.insns_executed += 1
            self.timer = (self.timer + 1) & self.TIMER_MASK
            self.prev_bus = bus_val
            return

        if op == "IN_AT":
            if not self._time_reached(self.t_reg):
                self.timer = (self.timer + 1) & self.TIMER_MASK
                self.prev_bus = bus_val
                return
            mode = insn.arg or "SAMPLE"
            p = insn.pin if insn.pin is not None else self.rx_pin
            b = (bus_val >> p) & 1
            if mode == "SAMPLE":
                self._push_rsr_bit(b)
                if insn.crc == "RX":
                    self.crc.feed_bit(b)
            elif mode == "SAMPLE_ARB":
                driving_low = bool((self.drv.oe >> self.tx_pin) & 1)
                if (not driving_low) and b == 0:
                    self.collision = True
            self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
            self.pc += 1
            self.insns_executed += 1
            self.timer = (self.timer + 1) & self.TIMER_MASK
            self.prev_bus = bus_val
            return

        if op == "SELECT_IN_AT":
            # XMOS select: (SE0 -> jump target) OR (TIMER == T -> sample NRZI bit!)
            abort_target = int(insn.arg)
            dp = (bus_val >> self.dp_pin) & 1
            dm = (bus_val >> self.dm_pin) & 1
            if dp == 0 and dm == 0:
                self.pc = abort_target
                self.insns_executed += 1
                self.timer = (self.timer + 1) & self.TIMER_MASK
                self.prev_bus = bus_val
                return
            if not self._time_reached(self.t_reg):
                self.timer = (self.timer + 1) & self.TIMER_MASK
                self.prev_bus = bus_val
                return
            is_j = (dp == 0 and dm == 1)
            bit = 1 if (is_j == self.rx_nrzi_j) else 0
            self.rx_nrzi_j = is_j
            if self.stuff_mode == "USB_6" and self.rx_ones == 6:
                self.rx_ones = 0
            else:
                self._push_rsr_bit(bit)
                self.rx_ones = (self.rx_ones + 1) if bit == 1 else 0
            self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
            self.pc += 1
            self.insns_executed += 1
            self.timer = (self.timer + 1) & self.TIMER_MASK
            self.prev_bus = bus_val
            return

        # --- Non-Blocking 1-Clock Operations ---
        self.insns_executed += 1
        next_pc = self.pc + 1
        replay = False

        if op == "SYNC_T":
            self.t_reg = (self.timer + int(insn.arg or 0)) & self.TIMER_MASK
        elif op == "ADD_T":
            self.t_reg = (self.t_reg + int(insn.arg)) & self.TIMER_MASK
        elif op == "OUT_AT":
            p = insn.pin if insn.pin is not None else self.tx_pin
            val = int(insn.arg)
            kind = "DIFF" if insn.oe in ("DIFF_TX", "DIFF_RX") else "PIN"
            self.out_q.append(TimedEvent(self.t_reg, kind, p, val, insn.oe))
            if insn.crc == "TX":
                self.crc.feed_bit(val)
            if self.stuff_mode == "CAN_5" and p == self.tx_pin and val == 0 and insn.crc == "TX":
                self.tx_last_bit = 0
                self.tx_run = 1
            self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
        elif op == "OUT_TSR_AT":
            p = insn.pin if insn.pin is not None else self.tx_pin
            if self.stuff_mode == "CAN_5" and self.tx_run == 5:
                stuff_b = 1 - self.tx_last_bit
                self.out_q.append(TimedEvent(self.t_reg, "PIN", p, stuff_b, insn.oe))
                self.tx_last_bit = stuff_b
                self.tx_run = 1
                self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
                replay = True
            else:
                b = self._shift_tsr_bit()
                self.out_q.append(TimedEvent(self.t_reg, "PIN", p, b, insn.oe))
                if insn.crc == "TX":
                    self.crc.feed_bit(b)
                if self.stuff_mode == "CAN_5":
                    if b == self.tx_last_bit:
                        self.tx_run += 1
                    else:
                        self.tx_last_bit = b
                        self.tx_run = 1
                self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
        elif op == "OUT_PEEK_AT":
            b = self._peek_tsr_bit()
            p = insn.pin if insn.pin is not None else self.tx_pin
            self.out_q.append(TimedEvent(self.t_reg, "PIN", p, 1 - b, insn.oe))
            self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
        elif op == "OUT_INV_AT":
            b = self._shift_tsr_bit()
            p = insn.pin if insn.pin is not None else self.tx_pin
            self.out_q.append(TimedEvent(self.t_reg, "PIN", p, b, insn.oe))
            if insn.crc == "TX":
                self.crc.feed_bit(b)
            self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
        elif op == "OUT_DIFF_AT":
            if self.stuff_mode == "USB_6" and self.tx_run == 6:
                self.tx_nrzi_j = not self.tx_nrzi_j
                self.tx_run = 0
                val = 2 if self.tx_nrzi_j else 1  # J=(dp=0,dm=1)=>2, K=(dp=1,dm=0)=>1
                self.out_q.append(TimedEvent(self.t_reg, "DIFF", 0, val, "DIFF_TX"))
                self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
                replay = True
            else:
                b = self._shift_tsr_bit()
                if b == 0:
                    self.tx_nrzi_j = not self.tx_nrzi_j
                    self.tx_run = 0
                else:
                    if self.stuff_mode == "USB_6":
                        self.tx_run += 1
                if insn.crc == "TX":
                    self.crc.feed_bit(b)
                val = 2 if self.tx_nrzi_j else 1
                self.out_q.append(TimedEvent(self.t_reg, "DIFF", 0, val, "DIFF_TX"))
                self.t_reg = (self.t_reg + insn.step_t) & self.TIMER_MASK
        elif op == "LOAD_CRC":
            self.tsr = self.crc.value()
            self.tsr_rem = self.crc.width
            self.shift_bits = self.crc.width
        elif op == "CTL":
            cmd = insn.arg[0]
            val = insn.arg[1] if len(insn.arg) > 1 else None
            if cmd == "LD_X":
                self.x_reg = int(val)
            elif cmd == "PULL":
                self._pull_tsr()
            elif cmd == "PUSH":
                self.rx_fifo.append(self.rsr)
                self.rsr = 0
                self.rsr_cnt = 0
            elif cmd == "CRC_INIT":
                self.crc.reset()
            elif cmd == "STUFF":
                self.stuff_mode = val
                self.tx_run = 0
                self.tx_last_bit = -1
                self.rx_ones = 0
            elif cmd == "SHIFT_BITS":
                self.shift_bits = int(val)
            elif cmd == "RX_SYNC_J":
                self.rx_nrzi_j = True
                self.rx_ones = 0
                self.rsr = 0
                self.rsr_cnt = 0
            elif cmd == "HALT":
                self.halted = True
        elif op == "JCOND":
            cond_name, target = insn.arg
            take = False
            if cond_name == "ALWAYS":
                take = True
            elif cond_name == "X_NZ":
                self.x_reg -= 1
                take = (self.x_reg > 0)
            elif cond_name == "COLLISION":
                take = self.collision
            elif cond_name == "TSR_BIT0":
                take = (self._shift_tsr_bit() == 0)
            elif cond_name == "TX_MORE":
                take = (len(self.tx_fifo) > 0)
            if take:
                next_pc = int(target)

        if not replay:
            self.pc = next_pc

        self.timer = (self.timer + 1) & self.TIMER_MASK
        self.prev_bus = bus_val


# =============================================================================
# All 8 Protocol Programs for Candidate 3 (zero delay loops — pure timestamps!)
# =============================================================================

def build_c3_uart(bit_clks: int = 60, nbytes: int = 2) -> List[XMOSInsn]:
    """UART 8N1 TX: zero delay loops! Just OUT_AT(T) with T += bit_clks! (9 words)"""
    return [
        XMOSInsn("SYNC_T", 4),                                           # 0: T = now + 4
        XMOSInsn("OUT_AT", 1, step_t=bit_clks, oe="DRV"),                # 1: idle high
        XMOSInsn("OUT_AT", 0, step_t=bit_clks, oe="DRV"),                # 2: START bit @ T
        XMOSInsn("CTL", ("LD_X", 8)),                                    # 3: 8 data bits
        XMOSInsn("OUT_TSR_AT", None, step_t=bit_clks, oe="DRV"),         # 4: data bit @ T
        XMOSInsn("JCOND", ("X_NZ", 4)),                                  # 5: loop 8 bits
        XMOSInsn("OUT_AT", 1, step_t=bit_clks, oe="DRV"),                # 6: STOP bit @ T
        XMOSInsn("JCOND", ("TX_MORE", 2)),                               # 7: next byte if TX FIFO non-empty
        XMOSInsn("OUT_AT", 1, step_t=0, oe="DRV"),                       # 8: anchor end-of-STOP before drain!
        XMOSInsn("WAIT_DRAIN"),                                          # 9: wait full STOP bit elapsed
        XMOSInsn("CTL", ("HALT",)),                                      # 10: done
    ]


def build_c3_spi(half_clks: int = 3, nbytes: int = 2) -> List[XMOSInsn]:
    """SPI Mode-0 Full-Duplex: timed MOSI+SCK edges + exact timed MISO capture! (11 words)"""
    return [
        XMOSInsn("SYNC_T", 4),                                           # 0
        XMOSInsn("OUT_AT", 0, step_t=0, oe="DRV", pin=3),                # 1: CS=0 @ T
        XMOSInsn("CTL", ("LD_X", nbytes * 8)),                           # 2: 16 bits
        XMOSInsn("OUT_AT", 0, step_t=0, oe="DRV", pin=0),                # 3: SCK=0 @ T
        XMOSInsn("OUT_TSR_AT", None, step_t=half_clks, oe="DRV", pin=1), # 4: MOSI @ T, T += half
        XMOSInsn("OUT_AT", 1, step_t=1, oe="DRV", pin=0),                # 5: SCK=1 @ T, T += 1 (sample after rise)
        XMOSInsn("IN_AT", "SAMPLE", step_t=half_clks - 1, pin=2),        # 6: sample MISO @ T, T += half-1
        XMOSInsn("JCOND", ("X_NZ", 3)),                                  # 7: next bit
        XMOSInsn("OUT_AT", 0, step_t=2, oe="DRV", pin=0),                # 8: SCK=0
        XMOSInsn("OUT_AT", 1, step_t=2, oe="DRV", pin=3),                # 9: CS=1
        XMOSInsn("WAIT_DRAIN"),                                          # 10
        XMOSInsn("CTL", ("HALT",)),                                      # 11
    ]


def build_c3_i2c(q_clks: int = 15, nbytes: int = 2) -> List[XMOSInsn]:
    """Full Open-Drain I2C Controller with Clock-Stretch WAIT_EDGE + Timestamp re-anchor! (20 words)"""
    return [
        XMOSInsn("SYNC_T", 4),                                           # 0
        XMOSInsn("OUT_AT", 1, step_t=0, oe="OD", pin=0),                 # 1: SDA=1
        XMOSInsn("OUT_AT", 1, step_t=q_clks, oe="OD", pin=1),            # 2: SCL=1
        XMOSInsn("OUT_AT", 0, step_t=q_clks, oe="OD", pin=0),            # 3: START (SDA=0 while SCL=1)
        XMOSInsn("OUT_AT", 0, step_t=q_clks, oe="OD", pin=1),            # 4: SCL=0
        # Byte loop (starts at PC 5):
        XMOSInsn("CTL", ("LD_X", 8)),                                    # 5: 8 bits
        XMOSInsn("OUT_TSR_AT", None, step_t=q_clks, oe="OD", pin=0),     # 6: drive SDA @ T
        XMOSInsn("OUT_AT", 1, step_t=0, oe="OD", pin=1),                 # 7: release SCL @ T
        XMOSInsn("WAIT_DRAIN"),                                          # 8
        XMOSInsn("WAIT_EDGE", ("HIGH", 1), step_t=q_clks),               # 9: wait SCL high (stretch!) & re-anchor T!
        XMOSInsn("OUT_AT", 0, step_t=q_clks, oe="OD", pin=1),            # 10: SCL=0 @ T
        XMOSInsn("JCOND", ("X_NZ", 6)),                                  # 11: next bit
        # 9th clock: ACK + clock-stretch!
        XMOSInsn("OUT_AT", 1, step_t=q_clks, oe="OD", pin=0),            # 12: release SDA
        XMOSInsn("OUT_AT", 1, step_t=0, oe="OD", pin=1),                 # 13: release SCL
        XMOSInsn("WAIT_DRAIN"),                                          # 14
        XMOSInsn("WAIT_EDGE", ("HIGH", 1), step_t=q_clks // 2),          # 15: wait SCL stretch release!
        XMOSInsn("IN_AT", "SAMPLE", step_t=q_clks // 2, pin=0),          # 16: sample ACK mid-high!
        XMOSInsn("OUT_AT", 0, step_t=q_clks, oe="OD", pin=1),            # 17: SCL=0
        XMOSInsn("JCOND", ("TX_MORE", 5)),                               # 18: next byte if TX FIFO has data
        # STOP condition
        XMOSInsn("OUT_AT", 0, step_t=q_clks, oe="OD", pin=0),            # 19: SDA=0 while SCL=0
        XMOSInsn("OUT_AT", 1, step_t=q_clks, oe="OD", pin=1),            # 20: SCL=1
        XMOSInsn("OUT_AT", 1, step_t=q_clks, oe="OD", pin=0),            # 21: STOP (SDA=1 while SCL=1!)
        XMOSInsn("WAIT_DRAIN"),                                          # 22
        XMOSInsn("CTL", ("HALT",)),                                      # 23
    ]


def build_c3_can20a(bit_clks: int = 60, data_bytes: int = 2) -> List[XMOSInsn]:
    """CAN 2.0A TX + 5-bit Stuffing + Mid-Bit Timed Arbitration + CRC-15 (20 words)."""
    half = bit_clks // 2
    return [
        XMOSInsn("CTL", ("CRC_INIT",)),                                  # 0
        XMOSInsn("CTL", ("STUFF", "CAN_5")),                             # 1
        XMOSInsn("SYNC_T", 4),                                           # 2
        XMOSInsn("OUT_AT", 1, step_t=bit_clks, oe="OD"),                 # 3: Idle recessive
        XMOSInsn("OUT_AT", 0, step_t=bit_clks, oe="OD", crc="TX"),       # 4: SOF @ T (CRC tapped!)
        # 11-bit ID with exact mid-bit timed arbitration check!
        XMOSInsn("CTL", ("LD_X", 11)),                                   # 5
        XMOSInsn("OUT_TSR_AT", None, step_t=half, oe="OD", crc="TX"),    # 6: drive ID bit @ T, T += half
        XMOSInsn("IN_AT", "SAMPLE_ARB", step_t=half, pin=0),             # 7: sample arb @ T+half, T += half!
        XMOSInsn("JCOND", ("COLLISION", 19)),                            # 8: arb lost -> abort immediately!
        XMOSInsn("JCOND", ("X_NZ", 6)),                                  # 9: loop 11 ID bits
        # Ctrl + Data (7 + 8*N bits, stuffed + CRC-15)
        XMOSInsn("CTL", ("LD_X", 7 + 8 * data_bytes)),                   # 10
        XMOSInsn("OUT_TSR_AT", None, step_t=bit_clks, oe="OD", crc="TX"),# 11
        XMOSInsn("JCOND", ("X_NZ", 11)),                                 # 12
        # CRC-15 (15 bits, stuffed)
        XMOSInsn("LOAD_CRC"),                                            # 13
        XMOSInsn("CTL", ("LD_X", 15)),                                   # 14
        XMOSInsn("OUT_TSR_AT", None, step_t=bit_clks, oe="OD"),          # 15
        XMOSInsn("JCOND", ("X_NZ", 15)),                                 # 16
        # Trailer (10 recessive bits unstuffed)
        XMOSInsn("CTL", ("STUFF", "OFF")),                               # 17
        XMOSInsn("OUT_AT", 1, step_t=10 * bit_clks, oe="OD"),            # 18: release for delim+ACK+EOF!
        XMOSInsn("OUT_AT", 1, step_t=4, oe="OD"),                        # 19: (also arb-lost target!) release bus
        XMOSInsn("WAIT_DRAIN"),                                          # 20
        XMOSInsn("CTL", ("HALT",)),                                      # 21
    ]


def build_c3_usb_ls(bit_clks: int = 40, payload_bytes: int = 2) -> List[XMOSInsn]:
    """
    USB 1.1 Low-Speed (1.5 Mbps = 40 clks/bit):
    NRZI + 6-ones stuffing + CRC-16 + SE0 EOP + Bus Turnaround + XMOS SELECT_IN_AT RX ACK!
    """
    return [
        XMOSInsn("CTL", ("CRC_INIT",)),                                  # 0
        XMOSInsn("CTL", ("STUFF", "USB_6")),                             # 1
        XMOSInsn("SYNC_T", 4),                                           # 2
        XMOSInsn("OUT_AT", 2, step_t=bit_clks, oe="DIFF_TX"),            # 3: Idle J (dp=0, dm=1 => val=2)
        # SYNC + PID (16 bits)
        XMOSInsn("CTL", ("LD_X", 16)),                                   # 4
        XMOSInsn("OUT_DIFF_AT", None, step_t=bit_clks),                  # 5
        XMOSInsn("JCOND", ("X_NZ", 5)),                                  # 6
        # Payload (16 bits + CRC-16)
        XMOSInsn("CTL", ("LD_X", payload_bytes * 8)),                    # 7
        XMOSInsn("OUT_DIFF_AT", None, step_t=bit_clks, crc="TX"),        # 8
        XMOSInsn("JCOND", ("X_NZ", 8)),                                  # 9
        # CRC-16 (16 bits)
        XMOSInsn("LOAD_CRC"),                                            # 10
        XMOSInsn("CTL", ("LD_X", 16)),                                   # 11
        XMOSInsn("OUT_DIFF_AT", None, step_t=bit_clks),                  # 12
        XMOSInsn("JCOND", ("X_NZ", 12)),                                 # 13
        # EOP: 2 bit-times SE0 (val=0) + 1 bit-time J (val=2), then Hi-Z turnaround!
        XMOSInsn("OUT_AT", 0, step_t=2 * bit_clks, oe="DIFF_TX"),        # 14: 80 clks SE0!
        XMOSInsn("OUT_AT", 2, step_t=bit_clks, oe="DIFF_TX"),            # 15: 40 clks J!
        XMOSInsn("OUT_AT", 0, step_t=0, oe="DIFF_RX"),                   # 16: Hi-Z turnaround!
        XMOSInsn("WAIT_DRAIN"),                                          # 17
        # RX Device ACK using WAIT_EDGE(DIFF_K) + XMOS SELECT_IN_AT (SE0 aborts immediately!)
        XMOSInsn("CTL", ("RX_SYNC_J",)),                                 # 18
        XMOSInsn("CTL", ("SHIFT_BITS", 8)),                              # 19
        XMOSInsn("WAIT_EDGE", ("DIFF_K", 0), step_t=bit_clks // 2),      # 20: anchor T = edge + 20 clks!
        XMOSInsn("SELECT_IN_AT", 23, step_t=bit_clks),                   # 21: sample @ T OR SE0 -> PC 23!
        XMOSInsn("JCOND", ("ALWAYS", 21)),                               # 22: loop until SE0!
        XMOSInsn("CTL", ("HALT",)),                                      # 23: EOP reached!
    ]


def build_c3_eth_10baset(half_clks: int = 3, payload_bytes: int = 4) -> List[XMOSInsn]:
    """
    10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit!):
    2-entry timed output buffer queues 2 half-bits in 3 clocks (OUT_PEEK_AT + OUT_INV_AT + JCOND)
    while the wire consumes 6 clocks/bit => ZERO jitter, 100% cycle-exact 10 Mbps!
    """
    return [
        XMOSInsn("CTL", ("CRC_INIT",)),                                  # 0
        XMOSInsn("SYNC_T", 6),                                           # 1
        XMOSInsn("OUT_AT", 0, step_t=6, oe="DRV"),                       # 2: idle 0
        # Preamble + SFD (24 bits)
        XMOSInsn("CTL", ("LD_X", 24)),                                   # 3
        XMOSInsn("OUT_PEEK_AT", None, step_t=half_clks, oe="DRV"),       # 4: 1st half (~bit) @ T
        XMOSInsn("OUT_INV_AT", None, step_t=half_clks, oe="DRV"),        # 5: 2nd half (bit) @ T+3
        XMOSInsn("JCOND", ("X_NZ", 4)),                                  # 6: 3 clks total < 6 clks wire time!
        # Payload (32 bits + CRC-32)
        XMOSInsn("CTL", ("LD_X", payload_bytes * 8)),                    # 7
        XMOSInsn("OUT_PEEK_AT", None, step_t=half_clks, oe="DRV"),       # 8
        XMOSInsn("OUT_INV_AT", None, step_t=half_clks, oe="DRV", crc="TX"), # 9
        XMOSInsn("JCOND", ("X_NZ", 8)),                                  # 10
        # CRC-32 (32 bits)
        XMOSInsn("LOAD_CRC"),                                            # 11
        XMOSInsn("CTL", ("LD_X", 32)),                                   # 12
        XMOSInsn("OUT_PEEK_AT", None, step_t=half_clks, oe="DRV"),       # 13
        XMOSInsn("OUT_INV_AT", None, step_t=half_clks, oe="DRV"),        # 14
        XMOSInsn("JCOND", ("X_NZ", 13)),                                 # 15
        XMOSInsn("OUT_AT", 0, step_t=6, oe="DRV"),                       # 16: return to idle
        XMOSInsn("WAIT_DRAIN"),                                          # 17
        XMOSInsn("CTL", ("HALT",)),                                      # 18
    ]


def build_c3_swd(half_clks: int = 5) -> List[XMOSInsn]:
    """ARM SWD Read Transaction with Exact Timed 1-Cycle Hi-Z Turnaround (26 words)."""
    return [
        XMOSInsn("SYNC_T", 4),                                           # 0
        XMOSInsn("CTL", ("LD_X", 8)),                                    # 1: 8-bit request
        XMOSInsn("OUT_AT", 0, step_t=0, oe="DRV", pin=1),                # 2: SWCLK=0 @ T
        XMOSInsn("OUT_TSR_AT", None, step_t=half_clks, oe="DRV", pin=0), # 3: SWDIO @ T, T += half
        XMOSInsn("OUT_AT", 1, step_t=half_clks, oe="DRV", pin=1),        # 4: SWCLK=1 @ T, T += half
        XMOSInsn("JCOND", ("X_NZ", 2)),                                  # 5
        # 1-cycle Turnaround (Hi-Z SWDIO at EXACT cycle SWCLK falls!)
        XMOSInsn("OUT_AT", 0, step_t=0, oe="HIZ", pin=0),                # 6: SWDIO=Hi-Z @ T
        XMOSInsn("OUT_AT", 0, step_t=half_clks, oe="DRV", pin=1),        # 7: SWCLK=0 @ T
        XMOSInsn("OUT_AT", 1, step_t=half_clks, oe="DRV", pin=1),        # 8: SWCLK=1 @ T
        # RX 3-bit ACK
        XMOSInsn("CTL", ("LD_X", 3)),                                    # 9
        XMOSInsn("OUT_AT", 0, step_t=half_clks, oe="DRV", pin=1),        # 10: SWCLK=0 (target drives)
        XMOSInsn("OUT_AT", 1, step_t=1, oe="DRV", pin=1),                # 11: SWCLK=1
        XMOSInsn("IN_AT", "SAMPLE", step_t=half_clks - 1, pin=0),        # 12: sample ACK
        XMOSInsn("JCOND", ("X_NZ", 10)),                                 # 13
        XMOSInsn("CTL", ("PUSH",)),                                      # 14: push ACK
        # RX 32-bit RDATA
        XMOSInsn("CTL", ("SHIFT_BITS", 32)),                             # 15
        XMOSInsn("CTL", ("LD_X", 32)),                                   # 16
        XMOSInsn("OUT_AT", 0, step_t=half_clks, oe="DRV", pin=1),        # 17
        XMOSInsn("OUT_AT", 1, step_t=1, oe="DRV", pin=1),                # 18
        XMOSInsn("IN_AT", "SAMPLE", step_t=half_clks - 1, pin=0),        # 19
        XMOSInsn("JCOND", ("X_NZ", 17)),                                 # 20
        XMOSInsn("CTL", ("PUSH",)),                                      # 21: push RDATA
        # RX 1-bit Parity + final turnaround
        XMOSInsn("OUT_AT", 0, step_t=half_clks, oe="DRV", pin=1),        # 22
        XMOSInsn("OUT_AT", 1, step_t=1, oe="DRV", pin=1),                # 23
        XMOSInsn("IN_AT", "SAMPLE", step_t=half_clks - 1, pin=0),        # 24
        XMOSInsn("CTL", ("PUSH",)),                                      # 25
        XMOSInsn("OUT_AT", 0, step_t=half_clks, oe="DRV", pin=1),        # 26
        XMOSInsn("OUT_AT", 1, step_t=half_clks, oe="DRV", pin=1),        # 27
        XMOSInsn("OUT_AT", 0, step_t=4, oe="DRV", pin=1),                # 28
        XMOSInsn("WAIT_DRAIN"),                                          # 29
        XMOSInsn("CTL", ("HALT",)),                                      # 30
    ]


def build_c3_onewire(us: int = 60) -> List[XMOSInsn]:
    """
    1-Wire Open-Drain Pulse-Width Master at REAL 60 MHz timing!
    NOTE (real 16-bit timer wrap boundary!): 480 us + 70 us = 550 us = 33,000 clks,
    which exceeds 2^15 = 32,768 clks (546.1 us) signed half-range of a 16-bit 60 MHz timer!
    Inserting WAIT_DRAIN after queuing Reset+Release keeps lookahead <= 28,800 clks (< 32,768).
    """
    return [
        XMOSInsn("SYNC_T", 10),                                          # 0: T = now + 10
        XMOSInsn("OUT_AT", 0, step_t=480 * us, oe="OD"),                 # 1: 480 us Reset Low!
        XMOSInsn("OUT_AT", 1, step_t=70 * us, oe="OD"),                  # 2: release, schedule +70 us!
        XMOSInsn("WAIT_DRAIN"),                                          # 3: drain Reset so T lookahead stays < 2^15!
        XMOSInsn("IN_AT", "SAMPLE", step_t=350 * us),                    # 4: sample presence @ 70 us, wait 350 us!
        XMOSInsn("CTL", ("PUSH",)),                                      # 5: push presence bit
        # Write 8 bits (LSB-first)
        XMOSInsn("CTL", ("LD_X", 8)),                                    # 6
        XMOSInsn("JCOND", ("TSR_BIT0", 11)),                             # 7: branch if bit==0
        XMOSInsn("OUT_AT", 0, step_t=6 * us, oe="OD"),                   # 8: Write-1: 6 us low!
        XMOSInsn("OUT_AT", 1, step_t=64 * us, oe="OD"),                  # 9: 64 us release!
        XMOSInsn("JCOND", ("ALWAYS", 13)),                               # 10
        XMOSInsn("OUT_AT", 0, step_t=60 * us, oe="OD"),                  # 11: Write-0: 60 us low!
        XMOSInsn("OUT_AT", 1, step_t=10 * us, oe="OD"),                  # 12: 10 us release!
        XMOSInsn("JCOND", ("X_NZ", 7)),                                  # 13: next write bit
        # Read 8 bits: 3 us low -> release -> sample @ 12 us -> wait 58 us!
        XMOSInsn("CTL", ("LD_X", 8)),                                    # 14
        XMOSInsn("OUT_AT", 0, step_t=3 * us, oe="OD"),                   # 15: 3 us low!
        XMOSInsn("OUT_AT", 1, step_t=9 * us, oe="OD"),                   # 16: release, wait 9 us!
        XMOSInsn("IN_AT", "SAMPLE", step_t=58 * us),                     # 17: sample @ 12 us, recover 58 us!
        XMOSInsn("JCOND", ("X_NZ", 15)),                                 # 18: next read bit
        XMOSInsn("OUT_AT", 1, step_t=0, oe="OD"),                        # 19: wait full 58 us slot recovery!
        XMOSInsn("WAIT_DRAIN"),                                          # 20
        XMOSInsn("CTL", ("HALT",)),                                      # 21: done!
    ]
