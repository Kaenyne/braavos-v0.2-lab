"""
Candidate 1: VLIW-DSP Bit-Engine + Pin-CLC (Configurable Logic Cells)
Cycle-accurate 60 MHz Python behavioral simulator.

Architecture summary (targets Tiny Tapeout ttihp27a, 8x4 tiles, 60 MHz):
  - 2x (or 3x) wide 32-bit VLIW Bit-Engines, each with 64x32-bit zero-wait program store
  - One 32-bit VLIW instruction executes simultaneously in 1 tick (down to 1 clock @ 60 MHz):
      {tx_op, rx_op, oe_ctrl, sideset, crc_op, flow/RPT, delay[2:0], imm/arg}
  - Zero-overhead hardware repeat loop (RPT: rpt_start, rpt_end, rpt_cnt) — 0 branch penalty!
  - Lightweight programmable run-length modifier (run_cnt[3:0] + NRZI toggle) for CAN/USB stuffing
  - 4x 4-input LUT Configurable Logic Cells (Pin-CLC) operating at full 60 MHz with
    1-cycle hardware trap/abort into the VLIW engines (I2C_STOP, I2C_START, USB_SE0, bus_idle).
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
from wire_bus import BitSerialCRC, PinDriver, WireBus


# =============================================================================
# 4-Input LUT Configurable Logic Cell (Pin-CLC) — runs every 60 MHz clock
# =============================================================================

@dataclass
class CLCConfig:
    """One 4-input LUT Configurable Logic Cell with optional sustain/timeout counter."""
    enabled: bool = False
    # Each input tuple: ("pin", idx) | ("prev_pin", idx) | ("clc", idx) | ("const", 0|1)
    inputs: Tuple[Tuple[str, int], ...] = (("const", 0), ("const", 0), ("const", 0), ("const", 0))
    lut16: int = 0x0000          # 16-bit truth table: bit (i3<<3 | i2<<2 | i1<<1 | i0)
    sustain_cycles: int = 1      # Must hold LUT==1 for this many consecutive clocks to fire
    name: str = ""


class PinCLCBank:
    """4x Pin-CLC block (~450 standard cells, 1-cycle detection at 60 MHz)."""

    def __init__(self):
        self.cfgs: List[CLCConfig] = [CLCConfig() for _ in range(4)]
        self.prev_bus: int = 0xFF
        self.out: List[int] = [0, 0, 0, 0]
        self.fired: int = 0       # 4-bit mask of CLCs firing on THIS clock
        self.latched: int = 0     # sticky latch of fired CLCs
        self.sustain_cnt: List[int] = [0, 0, 0, 0]
        self.fire_cycles: List[List[int]] = [[], [], [], []]

    def configure(self, idx: int, cfg: CLCConfig):
        self.cfgs[idx] = cfg
        self.sustain_cnt[idx] = 0

    def reset_state(self, init_bus: int = 0xFF):
        self.prev_bus = init_bus
        self.out = [0, 0, 0, 0]
        self.fired = 0
        self.latched = 0
        self.sustain_cnt = [0, 0, 0, 0]
        self.fire_cycles = [[], [], [], []]

    def step(self, bus_val: int, cycle: int) -> int:
        fired_mask = 0
        for idx, cfg in enumerate(self.cfgs):
            if not cfg.enabled:
                self.out[idx] = 0
                self.sustain_cnt[idx] = 0
                continue
            lut_addr = 0
            for bit_pos, (src, sel) in enumerate(cfg.inputs):
                if src == "pin":
                    val = (bus_val >> sel) & 1
                elif src == "prev_pin":
                    val = (self.prev_bus >> sel) & 1
                elif src == "clc":
                    val = self.out[sel]
                else:
                    val = sel & 1
                lut_addr |= (val << bit_pos)
            raw = (cfg.lut16 >> lut_addr) & 1
            if raw:
                self.sustain_cnt[idx] += 1
                if self.sustain_cnt[idx] >= cfg.sustain_cycles:
                    self.out[idx] = 1
                    fired_mask |= (1 << idx)
                    if self.sustain_cnt[idx] == cfg.sustain_cycles:
                        self.fire_cycles[idx].append(cycle)
                else:
                    self.out[idx] = 0
            else:
                self.sustain_cnt[idx] = 0
                self.out[idx] = 0
        self.fired = fired_mask
        self.latched |= fired_mask
        self.prev_bus = bus_val
        return fired_mask


def make_lut4(fn) -> int:
    """Helper to compile a 4-input boolean function f(i0,i1,i2,i3)->bool into a 16-bit LUT."""
    lut = 0
    for idx in range(16):
        if fn((idx >> 0) & 1, (idx >> 1) & 1, (idx >> 2) & 1, (idx >> 3) & 1):
            lut |= (1 << idx)
    return lut


# =============================================================================
# 32-bit VLIW-DSP Instruction & Engine Core
# =============================================================================

@dataclass
class VLIWInsn:
    """
    Exact 32-bit VLIW instruction word:
      [31:28] tx (4b) | [27:25] rx (3b) | [24:22] oe (3b) | [21:19] ss (3b) |
      [18:17] crc (2b) | [16:13] flow (4b) | [12:10] delay (3b) | [9:0] arg (10b)
    All parallel slots execute simultaneously on ONE tick!
    """
    tx: str = "NOP"       # NOP, TSR, TSR_PEEK, TSR_INV_SHIFT, C0, C1, TOG, DIFF_TSR, DIFF_J, DIFF_K, SE0, AUX_0, AUX_1
    rx: str = "NOP"       # NOP, SAMPLE, SAMPLE_ARB, SAMPLE_NRZI, PUSH
    oe: str = "KEEP"      # KEEP, DRV, HIZ, OD, DIFF_TX, DIFF_RX
    ss: str = "NONE"      # NONE, SS0, SS1, SSTOG, SS_OD0, SS_OD1
    crc: str = "NONE"     # NONE, TX, RX, INIT, LOAD_TSR
    flow: str = "NEXT"    # NEXT, RPT, WAIT, JMP, JCOND, CTL
    delay: int = 0        # 0..7 extra ticks
    arg: object = None    # target / condition / RPT tuple / CTL command


class VLIWBitEngine:
    """Cycle-accurate 60 MHz behavioral model of one 32-bit VLIW-DSP Bit-Engine."""

    def __init__(self, driver: PinDriver, clc: PinCLCBank,
                 tx_pin: int = 0, rx_pin: int = 0, ss_pin: int = 1,
                 dp_pin: int = 0, dm_pin: int = 1, aux_pin: int = 3,
                 div: int = 1, msb_first: bool = True,
                 shift_bits: int = 8, autopull: bool = False, autopush: bool = False):
        self.drv = driver
        self.clc = clc
        self.tx_pin = tx_pin
        self.rx_pin = rx_pin
        self.ss_pin = ss_pin
        self.dp_pin = dp_pin
        self.dm_pin = dm_pin
        self.aux_pin = aux_pin

        self.div = max(1, div)
        self.msb_first = msb_first
        self.shift_bits = shift_bits
        self.autopull = autopull
        self.autopush = autopush

        self.prog: List[VLIWInsn] = []
        self.pc: int = 0
        self.halted: bool = False
        self.div_cnt: int = 0
        self.dly_rem: int = 0

        # Hardware zero-overhead repeat loop registers (2-level stack possible; 1-level shown here)
        self.rpt_active: bool = False
        self.rpt_start: int = 0
        self.rpt_end: int = 0
        self.rpt_cnt: int = 0

        # Shift registers & FIFOs
        self.tx_fifo: List[int] = []
        self.rx_fifo: List[int] = []
        self.tsr: int = 0
        self.tsr_rem: int = 0
        self.rsr: int = 0
        self.rsr_cnt: int = 0
        self.x_reg: int = 0

        # Stream modifier (CAN 5-bit / USB 6-ones stuffing + NRZI)
        self.stuff_mode: str = "OFF"   # OFF, CAN_5, USB_6
        self.tx_last_bit: int = -1
        self.tx_run: int = 0
        self.stuff_active: bool = False
        self.tx_nrzi_j: bool = True    # USB LS starts idle at J (D+=0, D-=1)
        self.rx_nrzi_j: bool = True
        self.rx_ones: int = 0

        # Flags & CLC 1-cycle trap
        self.collision: bool = False
        self.clc_trap_mask: int = 0
        self.clc_trap_pc: int = 0
        self.clc_traps_taken: int = 0
        self.prev_bus: int = 0xFF
        self.crc = BitSerialCRC()
        self.waiting: bool = False
        self.cycles_executed: int = 0
        self.insns_executed: int = 0

    def load_program(self, prog: List[VLIWInsn]):
        if len(prog) > 64:
            raise ValueError(f"VLIW program exceeds 64-word store: {len(prog)} words")
        self.prog = prog
        self.pc = 0
        self.halted = False
        self.div_cnt = 0
        self.dly_rem = 0
        self.rpt_active = False
        self.stuff_active = False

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

    def _drive_pin(self, pin: int, val: int, oe_mode: str):
        bit = 1 << pin
        if oe_mode == "OD":
            if val == 0:
                self.drv.oe |= bit
                self.drv.out &= ~bit
            else:
                self.drv.oe &= ~bit  # release (never oe & out!)
        elif oe_mode == "DRV":
            self.drv.oe |= bit
            if val:
                self.drv.out |= bit
            else:
                self.drv.out &= ~bit
        elif oe_mode == "HIZ":
            self.drv.oe &= ~bit
        elif oe_mode == "KEEP":
            if val:
                self.drv.out |= bit
            else:
                self.drv.out &= ~bit

    def _drive_diff(self, dp: int, dm: int, oe_on: bool):
        mask = (1 << self.dp_pin) | (1 << self.dm_pin)
        if oe_on:
            self.drv.oe |= mask
            self.drv.out &= ~mask
            if dp:
                self.drv.out |= (1 << self.dp_pin)
            if dm:
                self.drv.out |= (1 << self.dm_pin)
        else:
            self.drv.oe &= ~mask

    def _check_wait(self, cond: Tuple, bus_val: int) -> bool:
        kind = cond[0]
        if kind == "PIN_LOW":
            return ((bus_val >> cond[1]) & 1) == 0
        elif kind == "PIN_HIGH":
            return ((bus_val >> cond[1]) & 1) == 1
        elif kind == "PIN_FALL":
            p = cond[1]
            return ((self.prev_bus >> p) & 1) == 1 and ((bus_val >> p) & 1) == 0
        elif kind == "PIN_RISE":
            p = cond[1]
            return ((self.prev_bus >> p) & 1) == 0 and ((bus_val >> p) & 1) == 1
        elif kind == "DIFF_K":
            # USB LS K: D+=1, D-=0
            return ((bus_val >> self.dp_pin) & 1) == 1 and ((bus_val >> self.dm_pin) & 1) == 0
        elif kind == "CLC":
            return bool(self.clc.fired & (1 << cond[1]))
        return True

    def step(self, bus_val: int):
        if self.halted:
            self.prev_bus = bus_val
            return
        self.cycles_executed += 1

        # 1-CYCLE HARDWARE CLC TRAP / ABORT (checked EVERY 60 MHz clock!)
        if self.clc_trap_mask and (self.clc.fired & self.clc_trap_mask):
            self.pc = self.clc_trap_pc
            self.clc_trap_mask = 0  # auto-mask on trap entry (prevents re-trigger during sustained SE0)
            self.waiting = False
            self.rpt_active = False
            self.dly_rem = 0
            self.div_cnt = 0
            self.clc_traps_taken += 1
            self.prev_bus = bus_val
            return

        # WAIT instructions poll every 60 MHz clock (independent of divider!)
        if self.pc < len(self.prog) and self.prog[self.pc].flow == "WAIT":
            insn = self.prog[self.pc]
            cond = insn.arg
            if self._check_wait(cond, bus_val):
                # Resync divider to half-period if requested (last element True)
                resync = len(cond) >= 3 and cond[2] is True
                self.div_cnt = (self.div // 2) if resync else 0
                self.dly_rem = insn.delay
                self.pc += 1
                self.waiting = False
                self.insns_executed += 1
            else:
                self.waiting = True
            self.prev_bus = bus_val
            return

        # Fractional/integer divider tick
        if self.div_cnt > 0:
            self.div_cnt -= 1
            self.prev_bus = bus_val
            return
        self.div_cnt = self.div - 1

        # Delay ticks from previous instruction
        if self.dly_rem > 0:
            self.dly_rem -= 1
            self.prev_bus = bus_val
            return

        if self.pc >= len(self.prog):
            self.halted = True
            self.prev_bus = bus_val
            return

        insn = self.prog[self.pc]
        self.insns_executed += 1
        replay = False
        tx_data_bit: Optional[int] = None
        rx_data_bit: Optional[int] = None

        # --- SLOT 1: OE + TX ---
        if insn.oe == "HIZ":
            self.drv.oe &= ~(1 << self.tx_pin)
        elif insn.oe == "DIFF_RX":
            self._drive_diff(0, 0, False)

        if insn.tx == "TSR":
            if self.stuff_mode == "CAN_5" and self.tx_run == 5:
                # Zero-cycle stuff replay: emit inverted stuff bit, do NOT shift TSR or tap CRC!
                stuff_b = 1 - self.tx_last_bit
                self._drive_pin(self.tx_pin, stuff_b, insn.oe)
                self.tx_last_bit = stuff_b
                self.tx_run = 1
                replay = True
            else:
                b = self._shift_tsr_bit()
                tx_data_bit = b
                self._drive_pin(self.tx_pin, b, insn.oe)
                if self.stuff_mode == "CAN_5":
                    if b == self.tx_last_bit:
                        self.tx_run += 1
                    else:
                        self.tx_last_bit = b
                        self.tx_run = 1
        elif insn.tx == "TSR_PEEK":
            b = self._peek_tsr_bit()
            tx_data_bit = b
            # IEEE 802.3 Manchester: 0 -> (1,0), 1 -> (0,1); first half is ~b!
            self._drive_pin(self.tx_pin, 1 - b, insn.oe)
        elif insn.tx == "TSR_INV_SHIFT":
            b = self._shift_tsr_bit()
            tx_data_bit = b
            # Second half of Manchester bit is b!
            self._drive_pin(self.tx_pin, b, insn.oe)
        elif insn.tx == "DIFF_TSR":
            # USB LS NRZI + optional 6-ones stuffing
            if self.stuff_mode == "USB_6" and self.tx_run == 6:
                # Stuff a 0 bit => NRZI toggle! Replay same instruction!
                self.tx_nrzi_j = not self.tx_nrzi_j
                self.tx_run = 0
                dp, dm = (0, 1) if self.tx_nrzi_j else (1, 0)
                self._drive_diff(dp, dm, True)
                replay = True
            else:
                b = self._shift_tsr_bit()
                tx_data_bit = b
                if b == 0:
                    self.tx_nrzi_j = not self.tx_nrzi_j
                    self.tx_run = 0
                else:
                    if self.stuff_mode == "USB_6":
                        self.tx_run += 1
                dp, dm = (0, 1) if self.tx_nrzi_j else (1, 0)
                self._drive_diff(dp, dm, True)
        elif insn.tx == "DIFF_J":
            self.tx_nrzi_j = True
            self._drive_diff(0, 1, True)
        elif insn.tx == "DIFF_K":
            self.tx_nrzi_j = False
            self._drive_diff(1, 0, True)
        elif insn.tx == "SE0":
            self._drive_diff(0, 0, True)
        elif insn.tx == "C0":
            self._drive_pin(self.tx_pin, 0, insn.oe)
            if self.stuff_mode == "CAN_5":
                self.tx_last_bit = 0
                self.tx_run = 1
            tx_data_bit = 0
        elif insn.tx == "C1":
            self._drive_pin(self.tx_pin, 1, insn.oe)
            tx_data_bit = 1
        elif insn.tx == "TOG":
            cur = (self.drv.out >> self.tx_pin) & 1
            self._drive_pin(self.tx_pin, 1 - cur, insn.oe)
        elif insn.tx == "AUX_0":
            self._drive_pin(self.aux_pin, 0, "DRV")
        elif insn.tx == "AUX_1":
            self._drive_pin(self.aux_pin, 1, "DRV")

        # --- SLOT 2: SIDE-SET (simultaneous clock/control pin!) ---
        if insn.ss == "SS0":
            self._drive_pin(self.ss_pin, 0, "DRV")
        elif insn.ss == "SS1":
            self._drive_pin(self.ss_pin, 1, "DRV")
        elif insn.ss == "SSTOG":
            cur = (self.drv.out >> self.ss_pin) & 1
            self._drive_pin(self.ss_pin, 1 - cur, "DRV")
        elif insn.ss == "SS_OD0":
            self._drive_pin(self.ss_pin, 0, "OD")
        elif insn.ss == "SS_OD1":
            self._drive_pin(self.ss_pin, 1, "OD")

        # --- SLOT 3: RX SAMPLE (simultaneous full-duplex / arbitration!) ---
        if insn.rx == "SAMPLE":
            b = (bus_val >> self.rx_pin) & 1
            self._push_rsr_bit(b)
            rx_data_bit = b
        elif insn.rx == "SAMPLE_ARB":
            # Check bus vs our intended open-drain output (if released high but bus==0 => collision!)
            b = (bus_val >> self.tx_pin) & 1
            driving_low = bool((self.drv.oe >> self.tx_pin) & 1)
            if (not driving_low) and b == 0:
                self.collision = True
        elif insn.rx == "SAMPLE_NRZI":
            dp = (bus_val >> self.dp_pin) & 1
            dm = (bus_val >> self.dm_pin) & 1
            if not (dp == 0 and dm == 0):
                is_j = (dp == 0 and dm == 1)
                bit = 1 if (is_j == self.rx_nrzi_j) else 0
                self.rx_nrzi_j = is_j
                if self.stuff_mode == "USB_6" and self.rx_ones == 6:
                    self.rx_ones = 0  # strip stuffed 0
                else:
                    self._push_rsr_bit(bit)
                    rx_data_bit = bit
                    self.rx_ones = (self.rx_ones + 1) if bit == 1 else 0
        elif insn.rx == "PUSH":
            self.rx_fifo.append(self.rsr)
            self.rsr = 0
            self.rsr_cnt = 0

        # --- SLOT 4: CRC TAP (simultaneous zero-cycle!) ---
        if insn.crc == "INIT":
            self.crc.reset()
        elif insn.crc == "TX" and (not replay) and tx_data_bit is not None:
            self.crc.feed_bit(tx_data_bit)
        elif insn.crc == "RX" and rx_data_bit is not None:
            self.crc.feed_bit(rx_data_bit)
        elif insn.crc == "LOAD_TSR":
            val = self.crc.value()
            self.tsr = val
            self.tsr_rem = self.crc.width
            self.shift_bits = self.crc.width

        # --- SLOT 5: FLOW / ZERO-OVERHEAD RPT / CTL ---
        if replay:
            if self.rpt_active and self.rpt_start != self.rpt_end:
                # Multi-instruction RPT loop (e.g. CAN ID + mid-bit arb check):
                # let remaining loop body execute on the stuff bit, then replay without decrementing rpt_cnt!
                self.stuff_active = True
            else:
                self.dly_rem = insn.delay
                self.prev_bus = bus_val
                return

        next_pc = self.pc + 1
        if insn.flow == "RPT":
            # arg = (end_pc, count) where count is int or "X"
            end_pc, cnt = insn.arg
            c = self.x_reg if cnt == "X" else int(cnt)
            self.rpt_start = self.pc + 1
            self.rpt_end = end_pc
            self.rpt_cnt = c
            self.rpt_active = (c > 0)
        elif insn.flow == "JMP":
            next_pc = int(insn.arg)
            self.rpt_active = False
        elif insn.flow == "JCOND":
            cond_name, target = insn.arg
            take = False
            if cond_name == "COLLISION":
                take = self.collision
            elif cond_name == "PIN_LOW":
                take = ((bus_val >> self.rx_pin) & 1) == 0
            elif cond_name == "PIN_HIGH":
                take = ((bus_val >> self.rx_pin) & 1) == 1
            elif cond_name == "TSR_BIT0":
                take = (self._shift_tsr_bit() == 0)
            elif cond_name == "X_NZ":
                self.x_reg -= 1
                take = (self.x_reg > 0)
            if take:
                next_pc = target
                self.rpt_active = False
        elif insn.flow == "CTL":
            cmd = insn.arg[0]
            val = insn.arg[1] if len(insn.arg) > 1 else None
            if cmd == "PULL":
                self._pull_tsr()
            elif cmd == "PUSH":
                self.rx_fifo.append(self.rsr)
                self.rsr = 0
                self.rsr_cnt = 0
            elif cmd == "STUFF":
                self.stuff_mode = val
                self.tx_run = 0
                self.tx_last_bit = -1
                self.rx_ones = 0
            elif cmd == "DIV":
                self.div = max(1, int(val))
                self.div_cnt = self.div - 1
            elif cmd == "SHIFT_BITS":
                self.shift_bits = int(val)
            elif cmd == "TRAP":
                self.clc_trap_mask, self.clc_trap_pc = val
            elif cmd == "LD_X":
                self.x_reg = int(val)
            elif cmd == "RX_SYNC_J":
                self.rx_nrzi_j = True
                self.rx_ones = 0
                self.rsr = 0
                self.rsr_cnt = 0
            elif cmd == "HALT":
                self.halted = True

        # Hardware zero-overhead repeat wrap (0 extra cycles!)
        if self.rpt_active and self.pc == self.rpt_end:
            if self.stuff_active:
                self.stuff_active = False
                next_pc = self.rpt_start
            else:
                self.rpt_cnt -= 1
                if self.rpt_cnt > 0:
                    next_pc = self.rpt_start
                else:
                    self.rpt_active = False

        self.pc = next_pc
        self.dly_rem = insn.delay
        self.prev_bus = bus_val


# =============================================================================
# All 8 Protocol Programs for Candidate 1 (clean, idiomatic VLIW-DSP + Pin-CLC)
# =============================================================================

def build_c1_uart(nbytes: int = 2) -> List[VLIWInsn]:
    """UART 8N1 TX (5 VLIW words — start+RPT+pull fused in 1 word!)."""
    return [
        VLIWInsn(tx="C1", oe="DRV", flow="CTL", arg=("LD_X", nbytes), delay=1),  # 0: idle high
        VLIWInsn(tx="C0", oe="DRV", flow="RPT", arg=(2, 8)),                      # 1: START bit + arm 8x RPT!
        VLIWInsn(tx="TSR", oe="DRV"),                                             # 2: 8 data bits (0-overhead!)
        VLIWInsn(tx="C1", oe="DRV", flow="JCOND", arg=("X_NZ", 1)),               # 3: STOP bit + loop next byte!
        VLIWInsn(tx="C1", oe="DRV", flow="CTL", arg=("HALT",)),                   # 4: done
    ]


def build_c1_spi(nbytes: int = 2) -> List[VLIWInsn]:
    """SPI Mode-0 Full-Duplex (MOSI TX + MISO RX + SCK side-set in 1 tick/half-bit! 6 VLIW words)."""
    return [
        VLIWInsn(tx="AUX_1", ss="SS0", flow="CTL", arg=("PULL",)),          # 0: CS=1, SCK=0, pull byte 0
        VLIWInsn(tx="AUX_0", ss="SS0", flow="RPT", arg=(3, nbytes * 8)),    # 1: CS=0, arm 16-bit RPT
        VLIWInsn(tx="TSR", oe="DRV", ss="SS0"),                             # 2: SCK=0, drive MOSI bit
        VLIWInsn(rx="SAMPLE", ss="SS1"),                                    # 3: SCK=1, sample MISO (autopush!)
        VLIWInsn(tx="AUX_1", ss="SS0", flow="CTL", arg=("HALT",)),          # 4: CS=1, SCK=0, halt
    ]


def build_c1_i2c(nbytes: int = 2) -> List[VLIWInsn]:
    """
    Full Open-Drain I2C Controller: START, addr+data bytes, ACK sample,
    clock-stretch WAIT on SCL_HIGH, and STOP (with Pin-CLC monitoring STOP in 1 cycle!).
    """
    return [
        VLIWInsn(tx="C1", oe="OD", ss="SS_OD1", flow="CTL", arg=("LD_X", nbytes), delay=1),  # 0: bus idle
        VLIWInsn(tx="C0", oe="OD", ss="SS_OD1", delay=1),                                     # 1: START (SDA fall while SCL=1)
        VLIWInsn(tx="C0", oe="OD", ss="SS_OD0", flow="RPT", arg=(6, 8)),                      # 2: SCL=0, arm 8-bit loop
        VLIWInsn(tx="TSR", oe="OD", ss="SS_OD0"),                                             # 3: drive SDA (OD) while SCL=0
        VLIWInsn(ss="SS_OD1"),                                                                # 4: release SCL (rise)
        VLIWInsn(flow="WAIT", arg=("PIN_HIGH", 1)),                                           # 5: handle clock stretching!
        VLIWInsn(ss="SS_OD0"),                                                                # 6: SCL=0
        # 9th clock: release SDA, read ACK, wait SCL stretch!
        VLIWInsn(tx="C1", oe="OD", ss="SS_OD0"),                                              # 7: release SDA
        VLIWInsn(ss="SS_OD1"),                                                                # 8: release SCL for ACK
        VLIWInsn(flow="WAIT", arg=("PIN_HIGH", 1)),                                           # 9: wait SCL high (stretch!)
        VLIWInsn(rx="SAMPLE", ss="SS_OD1"),                                                   # 10: sample ACK into RSR
        VLIWInsn(ss="SS_OD0", flow="JCOND", arg=("X_NZ", 2)),                                 # 11: SCL=0, loop next byte
        # STOP condition: SDA=0 while SCL=0, then SCL=1, then SDA=1!
        VLIWInsn(tx="C0", oe="OD", ss="SS_OD0"),                                              # 12: prep SDA=0
        VLIWInsn(tx="C0", oe="OD", ss="SS_OD1", delay=1),                                     # 13: SCL=1
        VLIWInsn(tx="C1", oe="OD", ss="SS_OD1", delay=1),                                     # 14: STOP (SDA rise!)
        VLIWInsn(flow="CTL", arg=("HALT",)),                                                  # 15: done
    ]


def build_c1_can20a(data_bytes: int = 2) -> List[VLIWInsn]:
    """
    CAN 2.0A TX + 5-bit Dynamic Stuffing + Live Arbitration + Hardware CRC-15!
    Tick = half bit (30 clocks @ 60 MHz -> 1 Mbps CAN). Every VLIW phase transition
    fuses RPT/LOAD_TSR into the active bit's 2nd half-tick for ZERO phase slip!
    """
    ctrl_data_bits = 7 + 8 * data_bytes
    return [
        VLIWInsn(tx="C1", oe="OD", crc="INIT", flow="CTL", arg=("STUFF", "CAN_5"), delay=1),  # 0: idle, CRC init, CAN stuff ON
        VLIWInsn(tx="C0", oe="OD", crc="TX", flow="RPT", arg=(3, 11), delay=1),                # 1: SOF (2 ticks) + arm 11b ID RPT!
        VLIWInsn(tx="TSR", oe="OD", crc="TX"),                                                 # 2: ID bit 1st half (replays on stuff!)
        VLIWInsn(rx="SAMPLE_ARB", flow="JCOND", arg=("COLLISION", 12)),                        # 3: mid-bit arb check (even on stuff bits!)
        VLIWInsn(tx="TSR", oe="OD", crc="TX", flow="RPT", arg=(5, ctrl_data_bits - 2), delay=1),  # 4: 1st ctrl bit + arm loop
        VLIWInsn(tx="TSR", oe="OD", crc="TX", delay=1),                                        # 5: ctrl+data bits (2 ticks/bit)
        VLIWInsn(tx="TSR", oe="OD", crc="TX"),                                                 # 6: LAST data bit 1st half + final CRC tap
        VLIWInsn(crc="LOAD_TSR", flow="RPT", arg=(8, 15)),                                     # 7: 2nd half -> load CRC-15 + arm 15b RPT!
        VLIWInsn(tx="TSR", oe="OD", delay=1),                                                  # 8: send CRC-15 (stuffed, 2 ticks/bit)
        VLIWInsn(tx="C1", oe="OD", flow="CTL", arg=("STUFF", "OFF"), delay=1),                 # 9: CRC delim (1) + stuffing OFF
        VLIWInsn(tx="C1", oe="OD", flow="RPT", arg=(11, 8), delay=1),                          # 10: ACK slot (1) + arm 8 trailer bits
        VLIWInsn(tx="C1", oe="OD", delay=1),                                                   # 11: ACK delim + 7 EOF bits
        VLIWInsn(tx="C1", oe="OD", flow="CTL", arg=("HALT",)),                                 # 12: done (also arb-loss release target!)
    ]


def build_c1_usb_ls(payload_bytes: int = 2) -> List[VLIWInsn]:
    """
    USB 1.1 Low-Speed (1.5 Mbps = 40 clocks/bit @ 60 MHz):
    Runs TX at div=20 (half-bit tick) so CRC-16 LOAD_TSR fuses into the last payload
    bit's 2nd half-tick with 0 phase slip; switches to div=40 for RX + CLC2 SE0 trap!
    """
    return [
        # --- TX Phase (div=20 => 2 ticks = 40 clocks = 1.5 Mbps exact!) ---
        VLIWInsn(tx="DIFF_J", oe="DIFF_TX", crc="INIT", flow="CTL", arg=("STUFF", "USB_6"), delay=1),  # 0: Idle J
        VLIWInsn(tx="DIFF_J", oe="DIFF_TX", flow="RPT", arg=(2, 15), delay=1),                         # 1: Idle J + arm 15b SYNC+PID
        VLIWInsn(tx="DIFF_TSR", oe="DIFF_TX", delay=1),                                                # 2: SYNC+PID bits 0..14
        VLIWInsn(tx="DIFF_TSR", oe="DIFF_TX", flow="RPT", arg=(4, payload_bytes * 8 - 1), delay=1),    # 3: last PID bit + arm payload
        VLIWInsn(tx="DIFF_TSR", oe="DIFF_TX", crc="TX", delay=1),                                      # 4: payload bits 0..N-2 + CRC16
        VLIWInsn(tx="DIFF_TSR", oe="DIFF_TX", crc="TX"),                                               # 5: last payload bit 1st half + CRC16
        VLIWInsn(crc="LOAD_TSR", flow="RPT", arg=(7, 16)),                                             # 6: 2nd half -> load CRC16 + arm 16b!
        VLIWInsn(tx="DIFF_TSR", oe="DIFF_TX", delay=1),                                                # 7: send 16-bit CRC (stuffed!)
        VLIWInsn(tx="SE0", oe="DIFF_TX", delay=3),                                                     # 8: EOP SE0 for 2 bit-times (80 clks!)
        VLIWInsn(tx="DIFF_J", oe="DIFF_TX", flow="CTL", arg=("SHIFT_BITS", 8)),                        # 9: EOP J 1st half (20 clks) + restore 8b shift
        VLIWInsn(tx="DIFF_J", oe="DIFF_TX", flow="CTL", arg=("RX_SYNC_J",)),                           # 10: EOP J 2nd half (20 clks) + init RX NRZI=J
        # --- Bus Turnaround & RX Device ACK (CLC2 SE0 1-cycle trap!) ---
        VLIWInsn(oe="DIFF_RX", flow="CTL", arg=("TRAP", (1 << 2, 16))),                                # 11: release D+/D-, arm CLC2 SE0 trap -> 16!
        VLIWInsn(oe="DIFF_RX", flow="CTL", arg=("DIV", 40)),                                           # 12: set 40 clks/bit (WAIT polls next clk!)
        VLIWInsn(flow="WAIT", arg=("DIFF_K", 0, True)),                                                # 13: wait J->K, resync mid-bit (20 clks)!
        VLIWInsn(rx="SAMPLE_NRZI", flow="RPT", arg=(15, 31)),                                          # 14: sample SYNC bit 0 + arm 31b loop!
        VLIWInsn(rx="SAMPLE_NRZI"),                                                                    # 15: sample bits until CLC2 SE0 trap!
        # 16: CLC2 SE0 Trap Handler (reached in 1 clock cycle on EOP!)
        VLIWInsn(flow="CTL", arg=("TRAP", (0, 0))),                                                    # 16: disarm trap
        VLIWInsn(flow="CTL", arg=("HALT",)),                                                           # 17: done!
    ]


def build_c1_eth_10baset(payload_bytes: int = 4) -> List[VLIWInsn]:
    """
    10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit!):
    ZERO hardcoded Manchester hardware, ZERO dead ticks!
    Taps CRC-32 on 1st half-bit (TSR_PEEK) so the last payload bit's 2nd half-bit
    fuses TSR_INV_SHIFT + LOAD_TSR + RPT(32) in ONE 32-bit VLIW word!
    Total: 12 VLIW instructions!
    """
    return [
        VLIWInsn(tx="C0", oe="DRV", crc="INIT", flow="RPT", arg=(2, 23)),                    # 0: idle 0 + arm 23b preamble+SFD
        VLIWInsn(tx="TSR_PEEK", oe="DRV"),                                                   # 1: Manchester 1st half (3 clks!)
        VLIWInsn(tx="TSR_INV_SHIFT", oe="DRV"),                                              # 2: Manchester 2nd half (3 clks!)
        VLIWInsn(tx="TSR_PEEK", oe="DRV"),                                                   # 3: 24th bit (last SFD bit) 1st half
        VLIWInsn(tx="TSR_INV_SHIFT", oe="DRV", flow="RPT", arg=(6, payload_bytes * 8 - 1)),  # 4: 2nd half + arm payload RPT!
        VLIWInsn(tx="TSR_PEEK", oe="DRV", crc="TX"),                                         # 5: payload 1st half + CRC-32 tap!
        VLIWInsn(tx="TSR_INV_SHIFT", oe="DRV"),                                              # 6: payload 2nd half
        VLIWInsn(tx="TSR_PEEK", oe="DRV", crc="TX"),                                         # 7: LAST payload bit 1st half + final CRC tap
        VLIWInsn(tx="TSR_INV_SHIFT", oe="DRV", crc="LOAD_TSR", flow="RPT", arg=(10, 32)),    # 8: shift last bit + load CRC32 + arm 32b RPT!
        VLIWInsn(tx="TSR_PEEK", oe="DRV"),                                                   # 9: CRC-32 1st half
        VLIWInsn(tx="TSR_INV_SHIFT", oe="DRV"),                                              # 10: CRC-32 2nd half
        VLIWInsn(tx="C0", oe="DRV", flow="CTL", arg=("HALT",)),                              # 11: idle + halt
    ]


def build_c1_swd() -> List[VLIWInsn]:
    """
    ARM SWD Read Transaction: 8-bit TX Request -> 1-cycle Hi-Z Turnaround ->
    3-bit ACK + 32-bit RDATA + 1-bit Parity RX -> Turnaround.
    Dynamic OE + SWCLK side-set execute on the EXACT same tick (zero contention!).
    """
    return [
        VLIWInsn(tx="C0", oe="DRV", ss="SS0", flow="RPT", arg=(2, 8)),       # 0: arm 8-bit request TX
        VLIWInsn(tx="TSR", oe="DRV", ss="SS0"),                              # 1: drive SWDIO while SWCLK=0
        VLIWInsn(ss="SS1"),                                                  # 2: SWCLK rise (target samples)
        # 1-cycle Turnaround: set OE=HIZ simultaneously with SWCLK=0!
        VLIWInsn(oe="HIZ", ss="SS0"),                                        # 3: release SWDIO immediately!
        VLIWInsn(oe="HIZ", ss="SS1"),                                        # 4: turnaround clock rise
        # RX 3-bit ACK (pushed as 3-bit value)
        VLIWInsn(flow="RPT", arg=(7, 3)),                                    # 5: 3-bit ACK
        VLIWInsn(oe="HIZ", ss="SS0"),                                        # 6: SWCLK fall (target drives)
        VLIWInsn(rx="SAMPLE", ss="SS1"),                                     # 7: SWCLK rise (sample ACK)
        VLIWInsn(flow="CTL", arg=("PUSH",)),                                 # 8: push ACK to RX FIFO
        # RX 32-bit RDATA (autopushed as 4 bytes or 32b word)
        VLIWInsn(flow="CTL", arg=("SHIFT_BITS", 32)),                        # 9: 32-bit RX word
        VLIWInsn(flow="RPT", arg=(12, 32)),                                  # 10: 32 data bits
        VLIWInsn(ss="SS0"),                                                  # 11: SWCLK fall
        VLIWInsn(rx="SAMPLE", ss="SS1"),                                     # 12: SWCLK rise + sample
        VLIWInsn(flow="CTL", arg=("PUSH",)),                                 # 13: push 32-bit RDATA
        # RX 1-bit Parity + final turnaround
        VLIWInsn(ss="SS0"),                                                  # 14: SWCLK fall
        VLIWInsn(rx="SAMPLE", ss="SS1"),                                     # 15: sample parity
        VLIWInsn(ss="SS0", flow="CTL", arg=("PUSH",)),                       # 16: push parity
        VLIWInsn(ss="SS1"),                                                  # 17: final turnaround clock
        VLIWInsn(ss="SS0", flow="CTL", arg=("HALT",)),                       # 18: done
    ]


def build_c1_onewire() -> List[VLIWInsn]:
    """1-Wire Open-Drain Master (Reset+Presence + Write 1B + Read 1B) at 60 MHz (div=60 = 1 us/tick)."""
    return [
        # 0..7: Reset (480 us low) + Presence sample (70 us) + Recovery (350 us)
        VLIWInsn(tx="C1", oe="OD", flow="CTL", arg=("DIV", 60)),             # 0: 1 us/tick
        VLIWInsn(tx="C0", oe="OD", flow="RPT", arg=(2, 480)),                # 1: 480 us low
        VLIWInsn(tx="C0", oe="OD"),                                          # 2
        VLIWInsn(tx="C1", oe="OD", flow="RPT", arg=(4, 70)),                 # 3: 70 us wait
        VLIWInsn(tx="C1", oe="OD"),                                          # 4
        VLIWInsn(rx="SAMPLE", flow="CTL", arg=("PUSH",)),                    # 5: sample presence
        VLIWInsn(flow="RPT", arg=(7, 350)),                                  # 6: 350 us recovery
        VLIWInsn(tx="C1", oe="OD"),                                          # 7
        # 8..18: Write 8 bits
        VLIWInsn(flow="CTL", arg=("LD_X", 8)),                               # 8: X=8
        VLIWInsn(flow="JCOND", arg=("TSR_BIT0", 14)),                        # 9: if bit==0 goto 14
        VLIWInsn(tx="C0", oe="OD", delay=5),                                 # 10: Write-1: 6 us low
        VLIWInsn(tx="C1", oe="OD", flow="RPT", arg=(12, 64)),                # 11: 64 us release
        VLIWInsn(tx="C1", oe="OD"),                                          # 12
        VLIWInsn(flow="JMP", arg=18),                                        # 13: to loop check
        VLIWInsn(tx="C0", oe="OD", flow="RPT", arg=(15, 60)),                # 14: Write-0: 60 us low
        VLIWInsn(tx="C0", oe="OD"),                                          # 15
        VLIWInsn(tx="C1", oe="OD", flow="RPT", arg=(17, 10)),                # 16: 10 us release
        VLIWInsn(tx="C1", oe="OD"),                                          # 17
        VLIWInsn(flow="JCOND", arg=("X_NZ", 9)),                             # 18: loop write bits
        # 19..25: Read 8 bits (3 us low, wait 9 us, sample @ 12 us, wait 58 us)
        VLIWInsn(flow="CTL", arg=("LD_X", 8)),                               # 19: X=8 read bits
        VLIWInsn(tx="C0", oe="OD", delay=2),                                 # 20: 3 us low
        VLIWInsn(tx="C1", oe="OD", delay=7),                                 # 21: 8 us release (total 11 us)
        VLIWInsn(rx="SAMPLE"),                                               # 22: sample @ 12 us!
        VLIWInsn(flow="RPT", arg=(24, 58)),                                  # 23: 58 us slot recovery
        VLIWInsn(tx="C1", oe="OD"),                                          # 24
        VLIWInsn(flow="JCOND", arg=("X_NZ", 20)),                            # 25: next read bit
        VLIWInsn(flow="CTL", arg=("HALT",)),                                 # 26: done
    ]
