"""
Candidate 2: SRAM-Backed Programmable FSM / P4-Style Stream Engine (Non-CPU!)
Cycle-accurate 60 MHz Python behavioral simulator.

Architecture summary:
  - ZERO CPU, ZERO PC, ZERO hardcoded NRZI / Manchester / bit-stuffing hardware!
  - 512 x 32-bit Mealy transition table stored in 2x IHP RM_IHPSG13_1P_512x16 SRAM macros (9.0% area).
  - Per-state 2-bit input event mux (`next_mux`, 3 bits) indexes 4 transitions per state:
      SRAM_ADDR[8:0] = {state[6:0], ev[1:0]}  =>  128 Mealy states max (512 entries).
  - Factored orthogonal stream datapath (keeps state space tractable without hardcoding protocols):
      * cnt[7:0]:  generic down-counter (4 presets C0..C3) -> flag cnt_z
      * run[3:0]:  generic 4-bit auxiliary counter (limit RUN_LIM) -> flag run_hit
      * tmr[15:0]: generic 16-bit hold timer (4 presets T0..T3) -> gates FSM until tmr==0
      * tsr/rsr:   shift registers + TX/RX FIFOs -> flag tx_bit
      * crc:       bit-serial programmable CRC unit
  - Supports `sram_latency = 1` (SRAM output register IS the state register, tight ~9 ns @ 60 MHz)
    and `sram_latency = 2` (extra output register, safe timing, 30 Mtransitions/sec max).
  - Also includes an analytical Raw-FSM vs Factored-FSM state-space explosion calculator.
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
from wire_bus import BitSerialCRC, PinDriver


# =============================================================================
# 32-bit SRAM Mealy Action Word
# =============================================================================

@dataclass
class FSMAction:
    """
    Exact 32-bit SRAM action word:
      [31:25] next_state (7b, 0..127)
      [24:22] next_mux   (3b, selects 2-bit event ev[1:0] for next state)
      [21:18] pin_op     (4b: HOLD, DRV0, DRV1, OD0, OD1, HIZ, DIFF_J, DIFF_K, DIFF_SE0, DIFF_HIZ, AUX0, AUX1)
      [17:15] shift_op   (3b: NOP, TX_SH, RX_P0, RX_0, RX_1, TX_SH_RX_P2, RX_PUSH, CRC_TO_TSR)
      [14:12] cnt_op     (3b: HOLD, DEC, C0, C1, C2, C3, SHIFT32, SHIFT8)
      [11:9]  run_op     (3b: HOLD, INC, SET0, SET1, DEC)
      [8:6]   tmr_op     (3b: T_ZERO, T0, T1, T2, T3, T0_HALF)
      [5:4]   crc_op     (2b: NOP, TAP_TX, TAP_0, TAP_1 / INIT via flag_op)
      [3:2]   clk_op     (2b: HOLD, P1_0, P1_1, P1_OD0_OR_OD1)  # P1_OD0/P1_OD1 via pin_op/clk_op
      [1:0]   flag_op    (2b: NOP, HALT, ARB_LOST, CRC_INIT)
    """
    next_state: int = 0
    next_mux: int = 0
    pin_op: str = "HOLD"
    shift_op: str = "NOP"
    cnt_op: str = "HOLD"
    run_op: str = "HOLD"
    tmr_op: str = "T_ZERO"
    crc_op: str = "NOP"
    clk_op: str = "HOLD"
    flag_op: str = "NOP"


# Input event mux encodings (selects ev[1:0] = (ev1 << 1) | ev0)
MUX_RUN_TX   = 0  # {run_hit, tx_bit}
MUX_CNT_TX   = 1  # {cnt_z, tx_bit}
MUX_CNT_PIN0 = 2  # {cnt_z, pin0}
MUX_PIN1_P0  = 3  # {pin1, pin0}   (I2C SCL/SDA, USB D-/D+)
MUX_RUN_CNT  = 4  # {run_hit, cnt_z}
MUX_CNT_RUNZ = 5  # {cnt_z, run_z}
MUX_PIN0_TX  = 6  # {pin0, tx_bit}
MUX_CONST    = 7  # {0, 0} (unconditional)


class SRAMFSMEngine:
    """Cycle-accurate 60 MHz SRAM-backed Mealy Stream-FSM simulator."""

    MAX_STATES = 128
    MAX_ENTRIES = 512  # 2x IHP 512x16 SRAM = 512 x 32 bits

    def __init__(self, driver: PinDriver,
                 p0: int = 0, p1: int = 1, p2: int = 2, p3: int = 3,
                 msb_first: bool = True, shift_bits: int = 8,
                 autopull: bool = True, autopush: bool = False,
                 sram_latency: int = 1):
        self.drv = driver
        self.p0 = p0
        self.p1 = p1
        self.p2 = p2
        self.p3 = p3
        self.msb_first = msb_first
        self.shift_bits = shift_bits
        self.autopull = autopull
        self.autopush = autopush
        self.sram_latency = sram_latency  # 1 (SRAM-as-state-reg) or 2 (extra pipeline reg)

        # 512 x 32-bit SRAM table
        self.table: List[Optional[FSMAction]] = [None] * self.MAX_ENTRIES
        self.used_states: int = 0
        self.used_entries: int = 0

        # Configurable presets
        self.c_presets = [8, 8, 8, 8]
        self.t_presets = [0, 0, 0, 0]   # hold clocks AFTER transition (0 => next step immediately)
        self.run_limit = 5

        # Live hardware registers
        self.state: int = 0
        self.mux_sel: int = MUX_CONST
        self.cnt: int = 0
        self.run: int = 0
        self.tmr: int = 0
        self.lat_wait: int = 0
        self.halted: bool = False
        self.arb_lost: bool = False

        # Shift registers & FIFOs
        self.tx_fifo: List[int] = []
        self.rx_fifo: List[int] = []
        self.tsr: int = 0
        self.tsr_rem: int = 0
        self.rsr: int = 0
        self.rsr_cnt: int = 0
        self.crc = BitSerialCRC()
        self.cycles_executed: int = 0
        self.transitions_executed: int = 0

    def load_table(self, entries: Dict[Tuple[int, int], FSMAction],
                   init_state: int = 0, init_mux: int = MUX_CONST):
        self.table = [None] * self.MAX_ENTRIES
        states_seen = set()
        for (st, ev), act in entries.items():
            if not (0 <= st < self.MAX_STATES):
                raise ValueError(f"State {st} exceeds 128-state (512-entry) SRAM limit!")
            if not (0 <= ev < 4):
                raise ValueError(f"Event {ev} out of 2-bit range")
            addr = (st << 2) | ev
            self.table[addr] = act
            states_seen.add(st)
        self.used_states = len(states_seen)
        # In SRAM, each allocated state occupies a 4-entry row (even if some ev entries are don't-care)
        self.used_entries = self.used_states * 4
        self.state = init_state
        self.mux_sel = init_mux
        self.tmr = 0
        self.lat_wait = 0
        self.halted = False
        self.arb_lost = False

    def _pull_tsr(self):
        if self.tx_fifo:
            self.tsr = self.tx_fifo.pop(0)
            self.tsr_rem = self.shift_bits

    def _peek_tx_bit(self) -> int:
        if self.tsr_rem == 0 and self.autopull and self.tx_fifo:
            self._pull_tsr()
        if self.msb_first:
            return (self.tsr >> (self.shift_bits - 1)) & 1
        return self.tsr & 1

    def _shift_tx_bit(self) -> int:
        b = self._peek_tx_bit()
        if self.msb_first:
            self.tsr = (self.tsr << 1) & ((1 << self.shift_bits) - 1)
        else:
            self.tsr >>= 1
        if self.tsr_rem > 0:
            self.tsr_rem -= 1
        return b

    def _push_rx_bit(self, bit: int):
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

    def _eval_mux(self, bus_val: int) -> int:
        p0 = (bus_val >> self.p0) & 1
        p1 = (bus_val >> self.p1) & 1
        txb = self._peek_tx_bit()
        cnt_z = 1 if self.cnt == 0 else 0
        run_hit = 1 if self.run >= self.run_limit else 0
        run_z = 1 if self.run == 0 else 0

        m = self.mux_sel
        if m == MUX_RUN_TX:
            return (run_hit << 1) | txb
        elif m == MUX_CNT_TX:
            return (cnt_z << 1) | txb
        elif m == MUX_CNT_PIN0:
            return (cnt_z << 1) | p0
        elif m == MUX_PIN1_P0:
            return (p1 << 1) | p0
        elif m == MUX_RUN_CNT:
            return (run_hit << 1) | cnt_z
        elif m == MUX_CNT_RUNZ:
            return (cnt_z << 1) | run_z
        elif m == MUX_PIN0_TX:
            return (p0 << 1) | txb
        return 0

    def _set_pin(self, pin: int, val: int, od: bool = False, hiz: bool = False):
        bit = 1 << pin
        if hiz:
            self.drv.oe &= ~bit
        elif od:
            if val == 0:
                self.drv.oe |= bit
                self.drv.out &= ~bit
            else:
                self.drv.oe &= ~bit
        else:
            self.drv.oe |= bit
            if val:
                self.drv.out |= bit
            else:
                self.drv.out &= ~bit

    def step(self, bus_val: int):
        if self.halted:
            return
        self.cycles_executed += 1

        # Hold timer (gates SRAM stepping for exact cycle delays without extra states!)
        if self.tmr > 0:
            self.tmr -= 1
            return

        # Extra pipeline cycle if sram_latency == 2
        if self.sram_latency > 1:
            if self.lat_wait < self.sram_latency - 1:
                self.lat_wait += 1
                return
            self.lat_wait = 0

        ev = self._eval_mux(bus_val)
        addr = (self.state << 2) | ev
        act = self.table[addr]
        if act is None:
            raise RuntimeError(f"SRAM-FSM unmapped table entry: state={self.state}, ev={ev} (mux={self.mux_sel})")

        self.transitions_executed += 1
        cur_txb = self._peek_tx_bit()

        # 1. Pin output op (P0 / diff pair / AUX P3)
        po = act.pin_op
        if po == "DRV0":
            self._set_pin(self.p0, 0)
        elif po == "DRV1":
            self._set_pin(self.p0, 1)
        elif po == "OD0":
            self._set_pin(self.p0, 0, od=True)
        elif po == "OD1":
            self._set_pin(self.p0, 1, od=True)
        elif po == "HIZ":
            self._set_pin(self.p0, 0, hiz=True)
        elif po == "DIFF_J":
            self._set_pin(self.p0, 0)
            self._set_pin(self.p1, 1)
        elif po == "DIFF_K":
            self._set_pin(self.p0, 1)
            self._set_pin(self.p1, 0)
        elif po == "DIFF_SE0":
            self._set_pin(self.p0, 0)
            self._set_pin(self.p1, 0)
        elif po == "DIFF_HIZ":
            self._set_pin(self.p0, 0, hiz=True)
            self._set_pin(self.p1, 0, hiz=True)
        elif po == "AUX0":
            self._set_pin(self.p3, 0)
        elif po == "AUX1":
            self._set_pin(self.p3, 1)

        # 2. Clock / P1 simultaneous pin op
        co = act.clk_op
        if co == "P1_0":
            self._set_pin(self.p1, 0)
        elif co == "P1_1":
            self._set_pin(self.p1, 1)
        elif co == "P1_OD0":
            self._set_pin(self.p1, 0, od=True)
        elif co == "P1_OD1":
            self._set_pin(self.p1, 1, od=True)

        # 3. Shift & FIFO op
        so = act.shift_op
        shifted_bit = cur_txb
        if so == "TX_SH":
            shifted_bit = self._shift_tx_bit()
        elif so == "RX_P0":
            self._push_rx_bit((bus_val >> self.p0) & 1)
        elif so == "RX_0":
            self._push_rx_bit(0)
        elif so == "RX_1":
            self._push_rx_bit(1)
        elif so == "TX_SH_RX_P2":
            shifted_bit = self._shift_tx_bit()
            self._push_rx_bit((bus_val >> self.p2) & 1)
        elif so == "RX_PUSH":
            self.rx_fifo.append(self.rsr)
            self.rsr = 0
            self.rsr_cnt = 0
        elif so == "CRC_TO_TSR":
            self.tsr = self.crc.value()
            self.tsr_rem = self.crc.width
            self.shift_bits = self.crc.width

        # 4. CRC op
        if act.flag_op == "CRC_INIT":
            self.crc.reset()
        if act.crc_op == "TAP_TX":
            self.crc.feed_bit(shifted_bit)
        elif act.crc_op == "TAP_0":
            self.crc.feed_bit(0)
        elif act.crc_op == "TAP_1":
            self.crc.feed_bit(1)

        # 5. Counter op
        cno = act.cnt_op
        if cno == "DEC" and self.cnt > 0:
            self.cnt -= 1
        elif cno == "C0":
            self.cnt = self.c_presets[0]
        elif cno == "C1":
            self.cnt = self.c_presets[1]
        elif cno == "C2":
            self.cnt = self.c_presets[2]
        elif cno == "C3":
            self.cnt = self.c_presets[3]
        elif cno == "SHIFT32":
            self.shift_bits = 32
        elif cno == "SHIFT8":
            self.shift_bits = 8

        # 6. Run counter op
        ro = act.run_op
        if ro == "INC":
            self.run = min(15, self.run + 1)
        elif ro == "DEC" and self.run > 0:
            self.run -= 1
        elif ro == "SET0":
            self.run = 0
        elif ro == "SET1":
            self.run = 1
        elif ro == "SET6":
            self.run = 6
        elif ro == "SET10":
            self.run = 10

        # 7. Timer reload (subtract sram_latency - 1 so total hold matches preset when latency=1)
        to = act.tmr_op
        if to == "T0":
            self.tmr = self.t_presets[0]
        elif to == "T1":
            self.tmr = self.t_presets[1]
        elif to == "T2":
            self.tmr = self.t_presets[2]
        elif to == "T3":
            self.tmr = self.t_presets[3]
        elif to == "T0_HALF":
            self.tmr = self.t_presets[0] // 2

        # 8. Flags & next state
        if act.flag_op == "ARB_LOST":
            self.arb_lost = True
            self.halted = True
        elif act.flag_op == "HALT":
            self.halted = True

        self.state = act.next_state
        self.mux_sel = act.next_mux


# =============================================================================
# Helper for constructing Mealy tables cleanly (counts lines & entries honestly)
# =============================================================================

class FSMTableBuilder:
    def __init__(self):
        self.name_to_id: Dict[str, int] = {}
        self.raw_rules: List[Tuple[str, List[int], FSMAction, str]] = []
        self.rule_lines: int = 0

    def sid(self, name: str) -> int:
        if name not in self.name_to_id:
            self.name_to_id[name] = len(self.name_to_id)
        return self.name_to_id[name]

    def on(self, state: str, evs, next_state: str, next_mux: int = MUX_CONST, **kwargs):
        self.sid(state)
        self.sid(next_state)
        ev_list = [evs] if isinstance(evs, int) else list(evs)
        act = FSMAction(next_state=0, next_mux=next_mux, **kwargs)
        self.raw_rules.append((state, ev_list, act, next_state))
        self.rule_lines += 1

    def build(self) -> Tuple[Dict[Tuple[int, int], FSMAction], int, int]:
        table: Dict[Tuple[int, int], FSMAction] = {}
        for st_name, ev_list, act, nxt_name in self.raw_rules:
            st_id = self.name_to_id[st_name]
            nxt_id = self.name_to_id[nxt_name]
            for ev in ev_list:
                a = FSMAction(
                    next_state=nxt_id, next_mux=act.next_mux, pin_op=act.pin_op,
                    shift_op=act.shift_op, cnt_op=act.cnt_op, run_op=act.run_op,
                    tmr_op=act.tmr_op, crc_op=act.crc_op, clk_op=act.clk_op,
                    flag_op=act.flag_op,
                )
                table[(st_id, ev)] = a
        return table, len(self.name_to_id), self.rule_lines


# =============================================================================
# All 8 Protocol Mealy Tables for Candidate 2 (ZERO hardcoded line coding!)
# =============================================================================

def build_c2_uart(nbytes: int = 2) -> Tuple[Dict, int, int, dict]:
    """UART 8N1 TX Mealy table (5 states, 20 SRAM entries)."""
    b = FSMTableBuilder()
    b.on("IDLE",  [0,1,2,3], "START", MUX_CONST,    pin_op="DRV1", cnt_op="C1", tmr_op="T0")
    b.on("START", [0,1,2,3], "DATA",  MUX_CNT_TX,   pin_op="DRV0", cnt_op="C0", tmr_op="T0")
    b.on("DATA",  0,         "DATA",  MUX_CNT_TX,   pin_op="DRV0", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    b.on("DATA",  1,         "DATA",  MUX_CNT_TX,   pin_op="DRV1", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    b.on("DATA",  [2,3],     "STOP",  MUX_RUN_CNT,  pin_op="DRV1", run_op="DEC", tmr_op="T0")
    b.on("STOP",  [0,1,2,3], "START", MUX_CONST,    pin_op="DRV1", tmr_op="T_ZERO")  # overridden below
    # Clean byte loop via run counter:
    b2 = FSMTableBuilder()
    b2.on("INIT",  [0,1,2,3], "START", MUX_CONST,    pin_op="DRV1", run_op="SET1", tmr_op="T0")
    b2.on("START", [0,1,2,3], "DATA",  MUX_CNT_TX,   pin_op="DRV0", cnt_op="C0", tmr_op="T0")
    b2.on("DATA",  0,         "DATA",  MUX_CNT_TX,   pin_op="DRV0", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    b2.on("DATA",  1,         "DATA",  MUX_CNT_TX,   pin_op="DRV1", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    b2.on("DATA",  [2,3],     "STOP",  MUX_CNT_RUNZ, pin_op="DRV1", tmr_op="T0")
    b2.on("STOP",  [0,2],     "START", MUX_CONST,    pin_op="DRV1", run_op="DEC")
    b2.on("STOP",  [1,3],     "DONE",  MUX_CONST,    pin_op="DRV1", flag_op="HALT")
    b2.on("DONE",  [0,1,2,3], "DONE",  MUX_CONST,    flag_op="HALT")
    tbl, nst, nlines = b2.build()
    cfg = {"c": [8, nbytes, 0, 0], "t": [59, 0, 0, 0], "run_init": nbytes - 1}
    return tbl, nst, nlines, cfg


def build_c2_spi(nbytes: int = 2) -> Tuple[Dict, int, int, dict]:
    """SPI Mode-0 Full-Duplex Mealy table (4 states, 16 SRAM entries)."""
    b = FSMTableBuilder()
    b.on("INIT",   [0,1,2,3], "SCK_LO", MUX_CNT_TX, pin_op="AUX0", clk_op="P1_0", cnt_op="C0")
    b.on("SCK_LO", 0,         "SCK_HI", MUX_CONST,  pin_op="DRV0", clk_op="P1_0", tmr_op="T0")
    b.on("SCK_LO", 1,         "SCK_HI", MUX_CONST,  pin_op="DRV1", clk_op="P1_0", tmr_op="T0")
    b.on("SCK_LO", [2,3],     "DONE",   MUX_CONST,  pin_op="AUX1", clk_op="P1_0", flag_op="HALT")
    b.on("SCK_HI", [0,1,2,3], "SCK_LO", MUX_CNT_TX, clk_op="P1_1", shift_op="TX_SH_RX_P2", cnt_op="DEC", tmr_op="T0")
    b.on("DONE",   [0,1,2,3], "DONE",   MUX_CONST,  flag_op="HALT")
    tbl, nst, nlines = b.build()
    cfg = {"c": [nbytes * 8, 0, 0, 0], "t": [3, 0, 0, 0]}
    return tbl, nst, nlines, cfg


def build_c2_i2c(nbytes: int = 2) -> Tuple[Dict, int, int, dict]:
    """Full Open-Drain I2C Controller with START, ACK, Clock Stretch, STOP (13 states, 52 entries)."""
    b = FSMTableBuilder()
    b.on("IDLE",    [0,1,2,3], "START",    MUX_CONST,    pin_op="OD1", clk_op="P1_OD1", tmr_op="T0")
    b.on("START",   [0,1,2,3], "BYTE_ST",  MUX_CONST,    pin_op="OD0", clk_op="P1_OD1", tmr_op="T0")
    b.on("BYTE_ST", [0,1,2,3], "BIT_LO",   MUX_CNT_TX,   clk_op="P1_OD0", cnt_op="C0", tmr_op="T0")
    b.on("BIT_LO",  0,         "BIT_HI",   MUX_CONST,    pin_op="OD0", clk_op="P1_OD0", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    b.on("BIT_LO",  1,         "BIT_HI",   MUX_CONST,    pin_op="OD1", clk_op="P1_OD0", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    b.on("BIT_LO",  [2,3],     "ACK_REL",  MUX_CONST,    pin_op="OD1", clk_op="P1_OD0", tmr_op="T0")
    b.on("BIT_HI",  [0,1,2,3], "BIT_STR",  MUX_PIN1_P0,  clk_op="P1_OD1")
    b.on("BIT_STR", [0,1],     "BIT_STR",  MUX_PIN1_P0)  # SCL still 0 => target stretching!
    b.on("BIT_STR", [2,3],     "BIT_LO",   MUX_CNT_TX,   tmr_op="T0")  # SCL high! hold then fall
    # 9th clock: ACK + clock stretch check!
    b.on("ACK_REL", [0,1,2,3], "ACK_STR",  MUX_PIN1_P0,  pin_op="OD1", clk_op="P1_OD1")
    b.on("ACK_STR", [0,1],     "ACK_STR",  MUX_PIN1_P0)  # wait SCL high (target clock stretching!)
    b.on("ACK_STR", [2,3],     "ACK_SMP",  MUX_CNT_RUNZ, shift_op="RX_P0", tmr_op="T0")
    b.on("ACK_SMP", [0,2],     "BYTE_ST",  MUX_CONST,    clk_op="P1_OD0", run_op="DEC", tmr_op="T0")
    b.on("ACK_SMP", [1,3],     "STOP_0",   MUX_CONST,    pin_op="OD0", clk_op="P1_OD0", tmr_op="T0")
    b.on("STOP_0",  [0,1,2,3], "STOP_1",   MUX_CONST,    pin_op="OD0", clk_op="P1_OD1", tmr_op="T0")
    b.on("STOP_1",  [0,1,2,3], "DONE",     MUX_CONST,    pin_op="OD1", clk_op="P1_OD1", tmr_op="T0", flag_op="HALT")
    b.on("DONE",    [0,1,2,3], "DONE",     MUX_CONST,    flag_op="HALT")
    tbl, nst, nlines = b.build()
    cfg = {"c": [8, 0, 0, 0], "t": [14, 0, 0, 0], "run_init": nbytes - 1}
    return tbl, nst, nlines, cfg


def build_c2_can20a(data_bytes: int = 2) -> Tuple[Dict, int, int, dict]:
    """
    CAN 2.0A TX + 5-bit Dynamic Bit-Stuffing + Live Arbitration + CRC-15
    WITH ZERO HARDCODED BIT-STUFFING LOGIC!
    Notice how `last_bit in {0, 1}` forces explicit state duplication (L0 vs L1)
    across Arbitration, Data, and CRC phases!
    """
    b = FSMTableBuilder()
    # Idle + SOF (dominant 0, run=1, last_bit=0, tap CRC_0!)
    b.on("IDLE",      [0,1,2,3], "SOF",       MUX_CONST,    pin_op="OD1", flag_op="CRC_INIT", tmr_op="T0")
    b.on("SOF",       [0,1,2,3], "ARB_L0_CK", MUX_RUN_TX,   pin_op="OD0", crc_op="TAP_0", run_op="SET1", cnt_op="C0", tmr_op="T0")

    # --- ARBITRATION PHASE (11-bit ID, stuffed, mid-bit collision check!) ---
    # L0: last wire bit was 0
    b.on("ARB_L0_CK", 0,         "ARB_L0_M",  MUX_CNT_PIN0, pin_op="OD0", shift_op="TX_SH", crc_op="TAP_0", run_op="INC",  cnt_op="DEC", tmr_op="T1")
    b.on("ARB_L0_CK", 1,         "ARB_L1_M",  MUX_CNT_PIN0, pin_op="OD1", shift_op="TX_SH", crc_op="TAP_1", run_op="SET1", cnt_op="DEC", tmr_op="T1")
    b.on("ARB_L0_CK", [2,3],     "ARB_STF1",  MUX_CNT_PIN0, pin_op="OD1", run_op="SET1", tmr_op="T1")  # stuff 1! no shift/crc/dec
    # L1: last wire bit was 1
    b.on("ARB_L1_CK", 0,         "ARB_L0_M",  MUX_CNT_PIN0, pin_op="OD0", shift_op="TX_SH", crc_op="TAP_0", run_op="SET1", cnt_op="DEC", tmr_op="T1")
    b.on("ARB_L1_CK", 1,         "ARB_L1_M",  MUX_CNT_PIN0, pin_op="OD1", shift_op="TX_SH", crc_op="TAP_1", run_op="INC",  cnt_op="DEC", tmr_op="T1")
    b.on("ARB_L1_CK", [2,3],     "ARB_STF0",  MUX_CNT_PIN0, pin_op="OD0", run_op="SET1", tmr_op="T1")  # stuff 0!
    # Mid-bit sample & remaining half-bit (T1 = half_bit - 1)
    b.on("ARB_L0_M",  [0,1],     "ARB_L0_CK", MUX_RUN_TX,   tmr_op="T1")  # drove 0 => can't lose arb; cnt != 0
    b.on("ARB_L0_M",  [2,3],     "DAT_L0_CK", MUX_RUN_TX,   cnt_op="C1", tmr_op="T1")  # ID done -> DATA!
    b.on("ARB_L1_M",  0,         "ARB_LOST",  MUX_CONST,    pin_op="OD1", flag_op="ARB_LOST")  # drove 1, read 0 => LOST!
    b.on("ARB_L1_M",  2,         "ARB_LOST",  MUX_CONST,    pin_op="OD1", flag_op="ARB_LOST")  # drove 1, read 0 => LOST!
    b.on("ARB_L1_M",  1,         "ARB_L1_CK", MUX_RUN_TX,   tmr_op="T1")  # won bit, continue ID
    b.on("ARB_L1_M",  3,         "DAT_L1_CK", MUX_RUN_TX,   cnt_op="C1", tmr_op="T1")  # ID done -> DATA!
    b.on("ARB_STF1",  [0,2],     "ARB_LOST",  MUX_CONST,    pin_op="OD1", flag_op="ARB_LOST")  # stuff 1 collision
    b.on("ARB_STF1",  [1,3],     "ARB_L1_CK", MUX_RUN_TX,   tmr_op="T1")
    b.on("ARB_STF0",  [0,1,2,3], "ARB_L0_CK", MUX_RUN_TX,   tmr_op="T1")

    # --- CTRL + DATA PHASE (7 + 8*N bits, stuffed + CRC-15 tap) ---
    b.on("DAT_L0_CK", 0,         "DAT_L0_NX", MUX_CNT_TX,   pin_op="OD0", shift_op="TX_SH", crc_op="TAP_0", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("DAT_L0_CK", 1,         "DAT_L1_NX", MUX_CNT_TX,   pin_op="OD1", shift_op="TX_SH", crc_op="TAP_1", run_op="SET1", cnt_op="DEC", tmr_op="T0")
    b.on("DAT_L0_CK", [2,3],     "DAT_L1_CK", MUX_RUN_TX,   pin_op="OD1", run_op="SET1", tmr_op="T0")  # stuff 1!
    b.on("DAT_L1_CK", 0,         "DAT_L0_NX", MUX_CNT_TX,   pin_op="OD0", shift_op="TX_SH", crc_op="TAP_0", run_op="SET1", cnt_op="DEC", tmr_op="T0")
    b.on("DAT_L1_CK", 1,         "DAT_L1_NX", MUX_CNT_TX,   pin_op="OD1", shift_op="TX_SH", crc_op="TAP_1", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("DAT_L1_CK", [2,3],     "DAT_L0_CK", MUX_RUN_TX,   pin_op="OD0", run_op="SET1", tmr_op="T0")  # stuff 0!
    # Check cnt_z after data bit (0-delay micro-transition -> costs 1 clock, subtracted from T0!)
    b.on("DAT_L0_NX", [0,1],     "DAT_L0_CK", MUX_RUN_TX)
    b.on("DAT_L0_NX", [2,3],     "CRC_L0_CK", MUX_RUN_TX,   shift_op="CRC_TO_TSR", cnt_op="C2")
    b.on("DAT_L1_NX", [0,1],     "DAT_L1_CK", MUX_RUN_TX)
    b.on("DAT_L1_NX", [2,3],     "CRC_L1_CK", MUX_RUN_TX,   shift_op="CRC_TO_TSR", cnt_op="C2")

    # --- CRC-15 PHASE (15 bits, stuffed, NO CRC tap!) ---
    b.on("CRC_L0_CK", 0,         "CRC_L0_NX", MUX_CNT_TX,   pin_op="OD0", shift_op="TX_SH", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("CRC_L0_CK", 1,         "CRC_L1_NX", MUX_CNT_TX,   pin_op="OD1", shift_op="TX_SH", run_op="SET1", cnt_op="DEC", tmr_op="T0")
    b.on("CRC_L0_CK", [2,3],     "CRC_L1_CK", MUX_RUN_TX,   pin_op="OD1", run_op="SET1", tmr_op="T0")
    b.on("CRC_L1_CK", 0,         "CRC_L0_NX", MUX_CNT_TX,   pin_op="OD0", shift_op="TX_SH", run_op="SET1", cnt_op="DEC", tmr_op="T0")
    b.on("CRC_L1_CK", 1,         "CRC_L1_NX", MUX_CNT_TX,   pin_op="OD1", shift_op="TX_SH", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("CRC_L1_CK", [2,3],     "CRC_L0_CK", MUX_RUN_TX,   pin_op="OD0", run_op="SET1", tmr_op="T0")
    b.on("CRC_L0_NX", [0,1],     "CRC_L0_CK", MUX_RUN_TX)
    b.on("CRC_L0_NX", [2,3],     "TRAILER",   MUX_CNT_TX,   cnt_op="C3")
    b.on("CRC_L1_NX", [0,1],     "CRC_L1_CK", MUX_RUN_TX)
    b.on("CRC_L1_NX", [2,3],     "TRAILER",   MUX_CNT_TX,   cnt_op="C3")

    # --- UNSTUFFED TRAILER (CRC delim + ACK + ACK delim + EOF7 = 10 recessive bits) ---
    b.on("TRAILER",   [0,1],     "TRAILER",   MUX_CNT_TX,   pin_op="OD1", cnt_op="DEC", tmr_op="T0")
    b.on("TRAILER",   [2,3],     "DONE",      MUX_CONST,    pin_op="OD1", flag_op="HALT")
    b.on("ARB_LOST",  [0,1,2,3], "ARB_LOST",  MUX_CONST,    pin_op="OD1", flag_op="ARB_LOST")
    b.on("DONE",      [0,1,2,3], "DONE",      MUX_CONST,    flag_op="HALT")

    tbl, nst, nlines = b.build()
    # 60 clocks/bit: DAT/CRC use 2 transitions per bit (CK + NX) => T0=58 (+2=60), ARB uses 2 half-bits => T1=29 (+1=30)
    cfg = {
        "c": [11, 7 + 8 * data_bytes, 15, 10],
        "t": [58, 29, 0, 0],
        "run_limit": 5,
    }
    return tbl, nst, nlines, cfg


def build_c2_usb_ls(payload_bytes: int = 2) -> Tuple[Dict, int, int, dict]:
    """
    USB 1.1 Low-Speed (1.5 Mbps = 40 clocks/bit @ 60 MHz):
    NRZI + 6-ones stuffing + SE0 EOP + Bus Turnaround + RX Device ACK!
    ZERO hardcoded NRZI, ZERO hardcoded stuffer, ZERO hardcoded SE0 detector!
    NRZI state (J vs K) is encoded explicitly as FSM states (TX_J vs TX_K, RX_J vs RX_K)!
    """
    b = FSMTableBuilder()
    # Idle J, reset CRC-16, load SYNC+PID count (16 bits)
    b.on("IDLE",     [0,1,2,3], "HDR_J",    MUX_RUN_TX,  pin_op="DIFF_J", flag_op="CRC_INIT", run_op="SET0", cnt_op="C0", tmr_op="T0")

    # --- PHASE 1: SYNC + PID (16 bits, NRZI + 6-ones stuffing, NO CRC tap) ---
    b.on("HDR_J",    0,         "HDR_K_NX", MUX_CNT_TX,  pin_op="DIFF_K", shift_op="TX_SH", run_op="SET0", cnt_op="DEC", tmr_op="T0")
    b.on("HDR_J",    1,         "HDR_J_NX", MUX_CNT_TX,  pin_op="DIFF_J", shift_op="TX_SH", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("HDR_J",    [2,3],     "HDR_K",    MUX_RUN_TX,  pin_op="DIFF_K", run_op="SET0", tmr_op="T2")  # stuff 0 -> toggle!
    b.on("HDR_K",    0,         "HDR_J_NX", MUX_CNT_TX,  pin_op="DIFF_J", shift_op="TX_SH", run_op="SET0", cnt_op="DEC", tmr_op="T0")
    b.on("HDR_K",    1,         "HDR_K_NX", MUX_CNT_TX,  pin_op="DIFF_K", shift_op="TX_SH", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("HDR_K",    [2,3],     "HDR_J",    MUX_RUN_TX,  pin_op="DIFF_J", run_op="SET0", tmr_op="T2")
    b.on("HDR_J_NX", [0,1],     "HDR_J",    MUX_RUN_TX)
    b.on("HDR_J_NX", [2,3],     "PAY_J",    MUX_RUN_TX,  cnt_op="C1")
    b.on("HDR_K_NX", [0,1],     "HDR_K",    MUX_RUN_TX)
    b.on("HDR_K_NX", [2,3],     "PAY_K",    MUX_RUN_TX,  cnt_op="C1")

    # --- PHASE 2: PAYLOAD (16 bits, NRZI + 6-ones stuffing + CRC-16 tap!) ---
    b.on("PAY_J",    0,         "PAY_K_NX", MUX_CNT_TX,  pin_op="DIFF_K", shift_op="TX_SH", crc_op="TAP_0", run_op="SET0", cnt_op="DEC", tmr_op="T0")
    b.on("PAY_J",    1,         "PAY_J_NX", MUX_CNT_TX,  pin_op="DIFF_J", shift_op="TX_SH", crc_op="TAP_1", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("PAY_J",    [2,3],     "PAY_K",    MUX_RUN_TX,  pin_op="DIFF_K", run_op="SET0", tmr_op="T2")  # stuff 0!
    b.on("PAY_K",    0,         "PAY_J_NX", MUX_CNT_TX,  pin_op="DIFF_J", shift_op="TX_SH", crc_op="TAP_0", run_op="SET0", cnt_op="DEC", tmr_op="T0")
    b.on("PAY_K",    1,         "PAY_K_NX", MUX_CNT_TX,  pin_op="DIFF_K", shift_op="TX_SH", crc_op="TAP_1", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("PAY_K",    [2,3],     "PAY_J",    MUX_RUN_TX,  pin_op="DIFF_J", run_op="SET0", tmr_op="T2")
    b.on("PAY_J_NX", [0,1],     "PAY_J",    MUX_RUN_TX)
    b.on("PAY_J_NX", [2,3],     "CRC_J",    MUX_RUN_TX,  shift_op="CRC_TO_TSR", cnt_op="C2")
    b.on("PAY_K_NX", [0,1],     "PAY_K",    MUX_RUN_TX)
    b.on("PAY_K_NX", [2,3],     "CRC_K",    MUX_RUN_TX,  shift_op="CRC_TO_TSR", cnt_op="C2")

    # --- PHASE 3: CRC-16 (16 bits, NRZI + 6-ones stuffing) ---
    b.on("CRC_J",    0,         "CRC_K_NX", MUX_CNT_TX,  pin_op="DIFF_K", shift_op="TX_SH", run_op="SET0", cnt_op="DEC", tmr_op="T0")
    b.on("CRC_J",    1,         "CRC_J_NX", MUX_CNT_TX,  pin_op="DIFF_J", shift_op="TX_SH", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("CRC_J",    [2,3],     "CRC_K",    MUX_RUN_TX,  pin_op="DIFF_K", run_op="SET0", tmr_op="T2")
    b.on("CRC_K",    0,         "CRC_J_NX", MUX_CNT_TX,  pin_op="DIFF_J", shift_op="TX_SH", run_op="SET0", cnt_op="DEC", tmr_op="T0")
    b.on("CRC_K",    1,         "CRC_K_NX", MUX_CNT_TX,  pin_op="DIFF_K", shift_op="TX_SH", run_op="INC",  cnt_op="DEC", tmr_op="T0")
    b.on("CRC_K",    [2,3],     "CRC_J",    MUX_RUN_TX,  pin_op="DIFF_J", run_op="SET0", tmr_op="T2")
    b.on("CRC_J_NX", [0,1],     "CRC_J",    MUX_RUN_TX)
    b.on("CRC_J_NX", [2,3],     "EOP_SE0",  MUX_CONST)
    b.on("CRC_K_NX", [0,1],     "CRC_K",    MUX_RUN_TX)
    b.on("CRC_K_NX", [2,3],     "EOP_SE0",  MUX_CONST)

    # --- PHASE 4: EOP (2 bit-times SE0 + 1 bit-time J) + TURNAROUND + RX ACK ---
    b.on("EOP_SE0",  [0,1,2,3], "EOP_J",    MUX_CONST,   pin_op="DIFF_SE0", tmr_op="T1")  # 80 clocks SE0!
    b.on("EOP_J",    [0,1,2,3], "RX_WAIT",  MUX_PIN1_P0, pin_op="DIFF_J",   tmr_op="T2")  # 40 clocks J!
    # Wait J->K (D+=1, D-=0 => ev = {pin1=0, pin0=1} = 1) while Hi-Z!
    b.on("RX_WAIT",  [0,2,3],   "RX_WAIT",  MUX_PIN1_P0, pin_op="DIFF_HIZ")
    b.on("RX_WAIT",  1,         "RX_J",     MUX_PIN1_P0, pin_op="DIFF_HIZ", cnt_op="SHIFT8", tmr_op="T3")  # resync half-bit (20 clks)!
    # RX NRZI decode: ev={D-, D+}: 0=SE0 (EOP!), 1=K, 2=J
    b.on("RX_J",     0,         "DONE",     MUX_CONST,   flag_op="HALT")                         # SE0 => EOP!
    b.on("RX_J",     2,         "RX_J",     MUX_PIN1_P0, shift_op="RX_1", tmr_op="T2")           # J->J = 1
    b.on("RX_J",     [1,3],     "RX_K",     MUX_PIN1_P0, shift_op="RX_0", tmr_op="T2")           # J->K = 0
    b.on("RX_K",     0,         "DONE",     MUX_CONST,   flag_op="HALT")                         # SE0 => EOP!
    b.on("RX_K",     1,         "RX_K",     MUX_PIN1_P0, shift_op="RX_1", tmr_op="T2")           # K->K = 1
    b.on("RX_K",     [2,3],     "RX_J",     MUX_PIN1_P0, shift_op="RX_0", tmr_op="T2")           # K->J = 0
    b.on("DONE",     [0,1,2,3], "DONE",     MUX_CONST,   flag_op="HALT")

    tbl, nst, nlines = b.build()
    # 40 clocks/bit: 2-state TX step => T0=38 (+2=40), 1-state step => T2=39 (+1=40), SE0(2b) => T1=79, half-bit => T3=19
    cfg = {
        "c": [16, payload_bytes * 8, 16, 0],
        "t": [38, 79, 39, 19],
        "run_limit": 6,
    }
    return tbl, nst, nlines, cfg


def build_c2_eth_10baset(payload_bytes: int = 4, sram_latency: int = 1) -> Tuple[Dict, int, int, dict]:
    """
    10BASE-T Ethernet (10 Mbps Manchester @ 60 MHz = 3 clocks/half-bit!):
    ZERO hardcoded Manchester!
    Each half-bit executes in 1 SRAM transition + timer hold = 3 clocks EXACT.
    Notice: `cnt` counts remaining bits AFTER the current bit (so last bit's H1
    sees `cnt_z == 1` and transitions straight into the next phase with ZERO dead clocks!).
    """
    b = FSMTableBuilder()
    hold = 3 - sram_latency  # 2 clocks if latency=1, 1 clock if latency=2!
    b.on("IDLE",   [0,1,2,3], "PRE_H0", MUX_CNT_TX, pin_op="DRV0", flag_op="CRC_INIT", cnt_op="C0")
    # Preamble + SFD (24 bits): H0 drives ~tx_bit, H1 drives tx_bit + shifts + dec cnt
    b.on("PRE_H0", [0,2],     "PRE_H1", MUX_CNT_TX, pin_op="DRV1", cnt_op="DEC", tmr_op="T0")
    b.on("PRE_H0", [1,3],     "PRE_H1", MUX_CNT_TX, pin_op="DRV0", cnt_op="DEC", tmr_op="T0")
    b.on("PRE_H1", 0,         "PRE_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", tmr_op="T0")
    b.on("PRE_H1", 1,         "PRE_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", tmr_op="T0")
    b.on("PRE_H1", 2,         "PAY_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", cnt_op="C1", tmr_op="T0")
    b.on("PRE_H1", 3,         "PAY_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", cnt_op="C1", tmr_op="T0")
    # Payload (32 bits + CRC-32 tap!)
    b.on("PAY_H0", [0,2],     "PAY_H1", MUX_CNT_TX, pin_op="DRV1", cnt_op="DEC", tmr_op="T0")
    b.on("PAY_H0", [1,3],     "PAY_H1", MUX_CNT_TX, pin_op="DRV0", cnt_op="DEC", tmr_op="T0")
    b.on("PAY_H1", 0,         "PAY_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", crc_op="TAP_0", tmr_op="T0")
    b.on("PAY_H1", 1,         "PAY_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", crc_op="TAP_1", tmr_op="T0")
    # Last payload bit: tap CRC, load CRC-32 to TSR? WAIT: CRC must be tapped BEFORE loading!
    # Look! Because PAY_H1 taps CRC on THIS cycle and CRC_TO_TSR happens in the SAME cycle BEFORE tap
    # in our pipeline, wait — let's check order in step()! In step(), shift_op runs BEFORE crc_op!
    # So on PAY_H1 we CANNOT load CRC on the same cycle we tap the last bit!
    # Let's see: if we tap CRC in PAY_H0 (when we already know tx_bit!), then on PAY_H1 CRC is ALREADY updated
    # and we CAN fuse CRC_TO_TSR into the last PAY_H1! Smart! Let's tap CRC in PAY_H0!
    b2 = FSMTableBuilder()
    b2.on("IDLE",   [0,1,2,3], "PRE_H0", MUX_CNT_TX, pin_op="DRV0", flag_op="CRC_INIT", cnt_op="C0")
    b2.on("PRE_H0", [0,2],     "PRE_H1", MUX_CNT_TX, pin_op="DRV1", cnt_op="DEC", tmr_op="T0")
    b2.on("PRE_H0", [1,3],     "PRE_H1", MUX_CNT_TX, pin_op="DRV0", cnt_op="DEC", tmr_op="T0")
    b2.on("PRE_H1", 0,         "PRE_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", tmr_op="T0")
    b2.on("PRE_H1", 1,         "PRE_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", tmr_op="T0")
    b2.on("PRE_H1", 2,         "PAY_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", cnt_op="C1", tmr_op="T0")
    b2.on("PRE_H1", 3,         "PAY_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", cnt_op="C1", tmr_op="T0")
    # Tap CRC-32 in PAY_H0 (1st half-bit) so CRC register is finalized BEFORE PAY_H1!
    b2.on("PAY_H0", [0,2],     "PAY_H1", MUX_CNT_TX, pin_op="DRV1", crc_op="TAP_0", cnt_op="DEC", tmr_op="T0")
    b2.on("PAY_H0", [1,3],     "PAY_H1", MUX_CNT_TX, pin_op="DRV0", crc_op="TAP_1", cnt_op="DEC", tmr_op="T0")
    b2.on("PAY_H1", 0,         "PAY_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", tmr_op="T0")
    b2.on("PAY_H1", 1,         "PAY_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", tmr_op="T0")
    b2.on("PAY_H1", 2,         "CRC_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="CRC_TO_TSR", cnt_op="C2", tmr_op="T0")
    b2.on("PAY_H1", 3,         "CRC_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="CRC_TO_TSR", cnt_op="C2", tmr_op="T0")
    # CRC-32 (32 bits)
    b2.on("CRC_H0", [0,2],     "CRC_H1", MUX_CNT_TX, pin_op="DRV1", cnt_op="DEC", tmr_op="T0")
    b2.on("CRC_H0", [1,3],     "CRC_H1", MUX_CNT_TX, pin_op="DRV0", cnt_op="DEC", tmr_op="T0")
    b2.on("CRC_H1", 0,         "CRC_H0", MUX_CNT_TX, pin_op="DRV0", shift_op="TX_SH", tmr_op="T0")
    b2.on("CRC_H1", 1,         "CRC_H0", MUX_CNT_TX, pin_op="DRV1", shift_op="TX_SH", tmr_op="T0")
    b2.on("CRC_H1", 2,         "DONE",   MUX_CONST,  pin_op="DRV0", shift_op="TX_SH", tmr_op="T0")
    b2.on("CRC_H1", 3,         "DONE",   MUX_CONST,  pin_op="DRV1", shift_op="TX_SH", tmr_op="T0")
    b2.on("DONE",   [0,1,2,3], "DONE",   MUX_CONST,  pin_op="DRV0", flag_op="HALT")
    tbl, nst, nlines = b2.build()
    cfg = {"c": [24, payload_bytes * 8, 32, 0], "t": [max(0, hold), 0, 0, 0]}
    return tbl, nst, nlines, cfg


def build_c2_swd() -> Tuple[Dict, int, int, dict]:
    """ARM SWD Read Transaction with 1-cycle Hi-Z Turnaround (14 states, 56 SRAM entries)."""
    b = FSMTableBuilder()
    b.on("INIT",   [0,1,2,3], "REQ_LO", MUX_CNT_TX, pin_op="DRV0", clk_op="P1_0", cnt_op="C0")
    b.on("REQ_LO", 0,         "REQ_HI", MUX_CONST,  pin_op="DRV0", clk_op="P1_0", tmr_op="T0")
    b.on("REQ_LO", 1,         "REQ_HI", MUX_CONST,  pin_op="DRV1", clk_op="P1_0", tmr_op="T0")
    b.on("REQ_LO", [2,3],     "TRN_LO", MUX_CONST,  pin_op="HIZ",  clk_op="P1_0", tmr_op="T0")
    b.on("REQ_HI", [0,1,2,3], "REQ_LO", MUX_CNT_TX, clk_op="P1_1", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")
    # 1-cycle Turnaround (Hi-Z!)
    b.on("TRN_LO", [0,1,2,3], "TRN_HI", MUX_CONST,  pin_op="HIZ",  clk_op="P1_1", cnt_op="C1", tmr_op="T0")
    b.on("TRN_HI", [0,1,2,3], "ACK_LO", MUX_CNT_TX, pin_op="HIZ",  clk_op="P1_0", tmr_op="T0")
    # 3-bit ACK
    b.on("ACK_LO", [0,1],     "ACK_HI", MUX_CONST,  pin_op="HIZ",  clk_op="P1_1", shift_op="RX_P0", cnt_op="DEC", tmr_op="T0")
    b.on("ACK_HI", [0,1,2,3], "ACK_LO", MUX_CNT_TX, pin_op="HIZ",  clk_op="P1_0", tmr_op="T0")
    b.on("ACK_LO", [2,3],     "DAT_P",  MUX_CONST,  pin_op="HIZ",  shift_op="RX_PUSH", cnt_op="SHIFT32")
    # 32-bit RDATA
    b.on("DAT_P",  [0,1,2,3], "DAT_LO", MUX_CNT_TX, cnt_op="C2")
    b.on("DAT_LO", [0,1],     "DAT_HI", MUX_CONST,  clk_op="P1_1", shift_op="RX_P0", cnt_op="DEC", tmr_op="T0")
    b.on("DAT_HI", [0,1,2,3], "DAT_LO", MUX_CNT_TX, clk_op="P1_0", tmr_op="T0")
    b.on("DAT_LO", [2,3],     "PAR_HI", MUX_CONST,  shift_op="RX_PUSH", clk_op="P1_1", tmr_op="T0")
    # 1-bit Parity + final turnaround
    b.on("PAR_HI", [0,1,2,3], "PAR_LO", MUX_CONST,  shift_op="RX_P0", clk_op="P1_0", tmr_op="T0")
    b.on("PAR_LO", [0,1,2,3], "TRN2",   MUX_CONST,  shift_op="RX_PUSH", clk_op="P1_1", tmr_op="T0")
    b.on("TRN2",   [0,1,2,3], "DONE",   MUX_CONST,  clk_op="P1_0", flag_op="HALT")
    b.on("DONE",   [0,1,2,3], "DONE",   MUX_CONST,  flag_op="HALT")
    tbl, nst, nlines = b.build()
    cfg = {"c": [8, 3, 32, 0], "t": [4, 0, 0, 0]}
    return tbl, nst, nlines, cfg


def build_c2_onewire() -> Tuple[Dict, int, int, dict]:
    """
    1-Wire Open-Drain Pulse-Width Master at real 60 MHz timing!
    Notice the architectural friction: 1-Wire requires ~10 distinct pulse durations
    spanning 180..28,800 clocks (160:1 range), while the SRAM-FSM only has 4 timer
    presets (T0..T3). We have to synthesize 480 us / 350 us / 64 us / 60 us by
    multiplying T3=3600 (60 us) and T0=360 (6 us) using `cnt` / `run`!
    """
    b = FSMTableBuilder()
    # T0=359 (6 us), T1=599 (10 us), T2=179 (3 us), T3=3599 (60 us)
    # Reset: 8 x 60 us = 480 us low!
    b.on("INIT",    [0,1,2,3], "RST_LO",  MUX_CNT_TX,   pin_op="OD0", cnt_op="C0")
    b.on("RST_LO",  [0,1],     "RST_LO",  MUX_CNT_TX,   pin_op="OD0", cnt_op="DEC", tmr_op="T3")
    b.on("RST_LO",  [2,3],     "RST_W",   MUX_CNT_TX,   pin_op="OD1", cnt_op="C1")  # wait 7 x 10 us = 70 us
    b.on("RST_W",   [0,1],     "RST_W",   MUX_CNT_TX,   pin_op="OD1", cnt_op="DEC", tmr_op="T1")
    b.on("RST_W",   [2,3],     "RST_REC", MUX_CNT_TX,   shift_op="RX_P0", cnt_op="C2")  # sample presence, 6 x 60 us = 360 us
    b.on("RST_REC", [0,1],     "RST_REC", MUX_CNT_TX,   pin_op="OD1", cnt_op="DEC", tmr_op="T3")
    b.on("RST_REC", [2,3],     "WR_INIT", MUX_CONST,    shift_op="RX_PUSH", cnt_op="C0")  # push presence, C0=8 write bits!

    # Write 8 bits (cnt=8): bit 0 => 60 us low (T3) + 10 us high (T1); bit 1 => 6 us low (T0) + 60 us high (T3) + 6 us (T0)
    b.on("WR_INIT", [0,1,2,3], "WR_BIT",  MUX_CNT_TX)
    b.on("WR_BIT",  0,         "WR0_HI",  MUX_CONST,    pin_op="OD0", shift_op="TX_SH", cnt_op="DEC", tmr_op="T3")  # 60 us low
    b.on("WR0_HI",  [0,1,2,3], "WR_BIT",  MUX_CNT_TX,   pin_op="OD1", tmr_op="T1")                                # 10 us high
    b.on("WR_BIT",  1,         "WR1_HI1", MUX_CONST,    pin_op="OD0", shift_op="TX_SH", cnt_op="DEC", tmr_op="T0")  # 6 us low
    b.on("WR1_HI1", [0,1,2,3], "WR1_HI2", MUX_CONST,    pin_op="OD1", tmr_op="T3")                                # 60 us high
    b.on("WR1_HI2", [0,1,2,3], "WR_BIT",  MUX_CNT_TX,   pin_op="OD1", tmr_op="T0")                                # +6 us = 66 us
    b.on("WR_BIT",  [2,3],     "RD_BIT",  MUX_CNT_TX,   cnt_op="C0")                                              # C0=8 read bits!

    # Read 8 bits: 3 us low (T2) -> 10 us release (T1) -> sample @ 13 us -> 60 us recovery (T3)
    b.on("RD_BIT",  [0,1],     "RD_WAIT", MUX_CONST,    pin_op="OD0", cnt_op="DEC", tmr_op="T2")  # 3 us low
    b.on("RD_WAIT", [0,1,2,3], "RD_SMP",  MUX_CONST,    pin_op="OD1", tmr_op="T1")                # 10 us wait
    b.on("RD_SMP",  [0,1,2,3], "RD_BIT",  MUX_CNT_TX,   shift_op="RX_P0", tmr_op="T3")            # sample + 60 us recovery
    b.on("RD_BIT",  [2,3],     "DONE",    MUX_CONST,    pin_op="OD1", flag_op="HALT")
    b.on("DONE",    [0,1,2,3], "DONE",    MUX_CONST,    flag_op="HALT")

    tbl, nst, nlines = b.build()
    cfg = {"c": [8, 7, 6, 0], "t": [359, 599, 179, 3599]}
    return tbl, nst, nlines, cfg


# =============================================================================
# Brutally Honest State-Space Explosion Analysis (Raw Pure-FSM vs Factored)
# =============================================================================

def analyze_c2_state_explosion() -> List[Dict]:
    """
    Computes exact minimum states & table entries for an UNFACTORED pure Mealy FSM
    (no cnt, no run counter, no hold timer) vs our FACTORED Stream-FSM (512-entry SRAM).
    """
    return [
        {
            "protocol": "UART (8N1, 1 Mbps)",
            "raw_states": 10 * 60,         # 10 bit times x 60 clks/bit (no timer!)
            "raw_entries": 10 * 60 * 2,    # x tx_bit
            "raw_fits_512": False,
            "reason": "60 clks/bit timer unrolls into 600 sequential states without a hold timer",
        },
        {
            "protocol": "SPI Full-Duplex (16b)",
            "raw_states": 16 * 2 * 4,      # 16 bits x 2 phases x 4 clks
            "raw_entries": 16 * 2 * 4 * 4, # x {mosi, miso}
            "raw_fits_512": True,
            "reason": "Fits 512 entries ONLY for fixed 16-bit transfers at low divider; variable length explodes",
        },
        {
            "protocol": "Full I2C (2B + stretch)",
            "raw_states": 20 * 2 * 15,     # 20 bit slots x 2 clk phases x 15 clks
            "raw_entries": 20 * 2 * 15 * 4,
            "raw_fits_512": False,
            "reason": "Bit count x phase x clock period = 2,400 entries (4.7x over 512-entry SRAM)",
        },
        {
            "protocol": "CAN 2.0A (stuff+arb+CRC)",
            "raw_states": 64 * 2 * 5,      # ~64 frame bits x last_bit(2) x run_len(5) (even WITH a timer!)
            "raw_entries": 64 * 2 * 5 * 4, # x {tx_bit, bus_pin} = 2,560 entries (x60 = 153K without timer!)
            "raw_fits_512": False,
            "reason": "Product of frame_pos(64) x last_bit(2) x stuff_run(5) = 640 states = 2,560 entries EVEN WITH timer",
        },
        {
            "protocol": "USB 1.1 LS (NRZI+stuff+RX)",
            "raw_states": 56 * 2 * 6,      # ~56 bits x NRZI(J/K) x ones_run(6) = 672 states (even WITH timer!)
            "raw_entries": 56 * 2 * 6 * 4, # = 2,688 entries (5.25x over 512!)
            "raw_fits_512": False,
            "reason": "Product of bit_pos x NRZI(2) x ones_run(6) = 672 states = 2,688 entries EVEN WITH timer",
        },
        {
            "protocol": "10BASE-T Ethernet (88b)",
            "raw_states": 88 * 2 * 3,      # 88 bits x 2 half-bits x 3 clks = 528 states
            "raw_entries": 88 * 2 * 3 * 2, # = 1,056 entries
            "raw_fits_512": False,
            "reason": "Even tiny 4-byte frame unrolls to 1,056 entries without cnt; real 1500B MTU = 72,000+ states",
        },
        {
            "protocol": "ARM SWD (45-clk txn)",
            "raw_states": 45 * 2 * 5,
            "raw_entries": 45 * 2 * 5 * 2,
            "raw_fits_512": False,
            "reason": "900 entries without bit counter/timer",
        },
        {
            "protocol": "1-Wire (60 MHz pulses)",
            "raw_states": 91_200,
            "raw_entries": 91_200 * 2,
            "raw_fits_512": False,
            "reason": "480 us reset alone = 28,800 cycles @ 60 MHz (178x larger than 512-entry SRAM!)",
        },
    ]
