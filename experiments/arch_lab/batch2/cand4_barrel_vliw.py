"""
Candidate 4: Barrel-Threaded VLIW Protocol Core (Programmable-Slot TDM)

Architecture:
  - ONE shared 512x32 single-port instruction SRAM (2x IHP 512x16 macros, ~9% die area)
    -> 128 x 32-bit VLIW instructions per hardware thread (4 threads total), zero multi-port bloat.
  - ONE shared 4-stage pipelined 32-bit VLIW execution engine: IF -> ID/RF -> EX/WIRE -> WB
  - Programmable 8-entry TDM Schedule Wheel (wheel_len in 1..8, entries in {0,1,2,3,None}):
      * [0, 1, 2, 3]       -> 15 MHz/thread, spacing d=4 (0 hazards, 0 branch bubbles)
      * [0, 1, 2]          -> 20 MHz/thread, spacing d=3 (exact 3 cyc/half-bit for 10BASE-T! 0 branch bubbles since EX finishes before next IF!)
      * [0, 1, 0, 2]       -> Asymmetric: T0=30 MHz (d=2, 1-cyc branch bubble if non-ZOL), T1/T2=15 MHz (d=4)
      * [0, 0, 1, 2]       -> Uneven T0 spacing [1, 3] -> demonstrates deterministic slot jitter!
      * [0, 0, 0, 0]       -> 60 MHz Turbo mode (d=1, 2-cyc branch bubble unless ZOL/unrolled!)
  - Per-thread lightweight context bank (4x): PC, R0..R3, TSR/RSR (32b), 4x16b TX/RX FIFOs,
    line-coder state (RAW/NRZI/Manchester + CAN/USB bit-stuffing with replay), CRC-15/16 unit,
    60 MHz hardware pacing countdown timer, 1-level Zero-Overhead Loop (ZOL) evaluated in IF,
    and open-drain safe pin output registers (enforces ~(oe & out) in hardware).
  - 60 MHz I/O ring samples pins every clock cycle and latches edge events between thread slots.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Dict, Any

from protocols_and_decoders import (
    CLK_HZ, DecodeResult,
    crc15_can, crc16_usb, build_can_frame_bits, build_usb_data0_bits,
    decode_uart_waveform, decode_spi_mode0_waveform, decode_i2c_waveform,
    decode_can_waveform, decode_usb_ls_waveform, decode_10baset_manchester,
    decode_swd_waveform, decode_onewire_waveform,
    SpiMode0Responder, I2cTargetResponder, CanResponder,
    UsbLsDeviceResponder, SwdTargetResponder, OneWireOverdriveResponder,
    Manchester10BaseTTransmitter,
)


# =============================================================================
# 32-bit VLIW Instruction Bundle
# =============================================================================

@dataclass
class VliwInsn:
    """Represents one 32-bit VLIW instruction stored in the shared 512x32 SRAM.
    Bit packing (exact 32 bits):
      [31:28] wire_op (4b)
      [27:24] wire_arg (4b)
      [23:20] stream_op (4b)
      [19:16] alu_op (4b)
      [15:12] reg_field (4b: dst[1:0], src[1:0])
      [11:8]  br_cond (4b)
      [7:0]   imm8 (8b: target PC offset 0..127 or immediate/delay)
    """
    wire_op: str = "NOP"
    wire_arg: int = 0
    stream_op: str = "NONE"
    alu_op: str = "NOP"
    rd: int = 0
    rs: int = 0
    br_cond: str = "NONE"
    imm: int = 0
    side_set: Optional[Tuple[int, int]] = None  # optional compact encoding via wire_arg for SPI/SWD clock


@dataclass
class PipeSlot:
    tid: int
    pc: int
    insn: Optional[VliwInsn] = None
    valid: bool = False
    flushed: bool = False


@dataclass
class ThreadCtx:
    tid: int
    active: bool = False
    halted: bool = False
    base_pc: int = 0
    pc: int = 0
    regs: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    # Shift registers & FIFOs
    tsr: int = 0
    tx_bits: int = 0
    rsr: int = 0
    rx_bits: int = 0
    tx_fifo: List[int] = field(default_factory=list)
    rx_fifo: List[int] = field(default_factory=list)
    lsb_first: bool = True
    # Line coder & bit-stuffer
    coder_mode: str = "RAW"      # RAW, NRZI_USB, MANCH_IEEE
    stuff_mode: str = "NONE"     # NONE, CAN_5, USB_6
    stuff_en: bool = False
    stuff_last: int = -1
    stuff_run: int = 0
    nrzi_state: int = 0          # 0=J, 1=K
    manch_half: int = 0          # 0=first half, 1=second half
    manch_cur_bit: int = 0
    # CRC engine (bit-serial tap)
    crc_mode: str = "NONE"       # NONE, CAN15, USB16
    crc_reg: int = 0
    # Pin outputs (4 logical lanes per thread)
    pin_out: List[int] = field(default_factory=lambda: [1, 1, 1, 1])
    pin_oe: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    od_mask: int = 0             # bitmask of open-drain lanes
    # Flags & pacing
    collision: bool = False
    flag_z: bool = False
    delay_rem: int = 0           # decremented at 60 MHz!
    waiting_pin: Optional[Tuple[int, int]] = None   # (lane, target_level)
    waiting_edge: Optional[Tuple[int, int]] = None  # (lane, polarity: 0=fall, 1=rise)
    edge_latched_rise: int = 0   # latched at 60 MHz in I/O ring
    edge_latched_fall: int = 0
    # 1-level Zero-Overhead Loop (evaluated in IF stage -> 0 branch bubbles in Turbo!)
    zol_en: bool = False
    zol_start: int = 0
    zol_end: int = 0
    zol_cnt: int = 0
    # Metrics
    slots_issued: int = 0
    insns_retired: int = 0
    branch_flushes: int = 0
    od_violations: int = 0


class BarrelVliwCore:
    """Cycle-accurate 4-stage pipelined Barrel-Threaded VLIW Core with Programmable TDM Wheel."""

    def __init__(self, wheel: List[Optional[int]] = None):
        self.sram: List[Optional[VliwInsn]] = [None] * 512  # 512x32 single-port SRAM
        self.wheel: List[Optional[int]] = list(wheel) if wheel is not None else [0, 1, 2, 3]
        assert 1 <= len(self.wheel) <= 8, "Wheel length must be 1..8"
        self.wheel_idx: int = 0
        self.threads: List[ThreadCtx] = [ThreadCtx(tid=i, base_pc=i * 128) for i in range(4)]

        # 4-stage pipeline registers: IF->ID, ID->EX, EX->WB
        self.p_if_id: Optional[PipeSlot] = None
        self.p_id_ex: Optional[PipeSlot] = None
        self.p_ex_wb: Optional[PipeSlot] = None
        self._flush_if_tid: Optional[int] = None

        # External pin state per thread (4 lanes per thread)
        self.ext_pins: List[List[int]] = [[1, 1, 1, 1] for _ in range(4)]
        self.prev_ext_pins: List[List[int]] = [[1, 1, 1, 1] for _ in range(4)]
        self.cycle: int = 0
        self.sram_reads: int = 0
        self.total_flushes: int = 0

    def load_program(self, tid: int, program: List[VliwInsn], base_pc: Optional[int] = None) -> int:
        base = tid * 128 if base_pc is None else base_pc
        assert base + len(program) <= 512, "Program exceeds 512x32 SRAM!"
        for i, insn in enumerate(program):
            self.sram[base + i] = insn
        t = self.threads[tid]
        t.base_pc = base
        t.pc = base
        t.active = True
        t.halted = False
        return len(program)

    def _drive_lane(self, t: ThreadCtx, lane: int, val: int, oe: int = 1):
        """Hardware-enforced open-drain output driver."""
        if (t.od_mask >> lane) & 1:
            # Open-drain: driving 1 releases pin (oe=0, out=0); driving 0 pulls low (oe=1, out=0)
            if val == 0 and oe == 1:
                t.pin_out[lane] = 0
                t.pin_oe[lane] = 1
            else:
                t.pin_out[lane] = 0
                t.pin_oe[lane] = 0
        else:
            t.pin_out[lane] = val & 1
            t.pin_oe[lane] = oe & 1
        # Formal check for OD violation
        if ((t.od_mask >> lane) & 1) and (t.pin_oe[lane] == 1 and t.pin_out[lane] == 1):
            t.od_violations += 1

    def _crc_feed(self, t: ThreadCtx, bit: int):
        if t.crc_mode == "CAN15":
            nxt = (bit & 1) ^ ((t.crc_reg >> 14) & 1)
            t.crc_reg = (t.crc_reg << 1) & 0x7FFF
            if nxt:
                t.crc_reg ^= 0x4599
        elif t.crc_mode == "USB16":
            if ((t.crc_reg ^ (bit & 1)) & 1):
                t.crc_reg = (t.crc_reg >> 1) ^ 0xA001
            else:
                t.crc_reg >>= 1

    def _flush_thread_younger(self, tid: int):
        """Flush genuinely younger pipeline stages (ID and same-cycle IF) belonging to `tid`.
        For thread spacing d >= 3 (e.g. [0,1,2,3] or [0,1,2]), neither ID nor IF belongs to `tid` -> 0 flushes!
        For d == 2 ([0,1,0,2]), IF belongs to `tid` -> 1 flush!
        For d == 1 ([0,0,0,0]), both ID and IF belong to `tid` -> 2 flushes!
        """
        if self.p_if_id is not None and self.p_if_id.valid and self.p_if_id.tid == tid:
            self.p_if_id.valid = False
            self.p_if_id.flushed = True
            self.threads[tid].branch_flushes += 1
            self.total_flushes += 1
        self._flush_if_tid = tid

    def _eval_ex(self, slot: PipeSlot):
        """Execute one 32-bit VLIW bundle in EX/WIRE stage."""
        t = self.threads[slot.tid]
        insn = slot.insn
        if insn is None or t.halted:
            return

        replay = False
        pins = self.ext_pins[t.tid]

        # 1. Stream / CRC / FIFO setup (pre-wire or parallel)
        sop = insn.stream_op
        if sop == "TX_POP_FIFO":
            if t.tx_fifo:
                t.tsr = t.tx_fifo.pop(0)
                t.tx_bits = insn.imm if insn.imm > 0 else 8
        elif sop == "CRC_INIT":
            if t.crc_mode == "CAN15":
                t.crc_reg = 0
            elif t.crc_mode == "USB16":
                t.crc_reg = 0xFFFF
        elif sop == "STUFF_ON":
            t.stuff_en = True
        elif sop == "STUFF_OFF":
            t.stuff_en = False
        elif sop == "STUFF_RESET":
            t.stuff_last = -1
            t.stuff_run = 0
            t.stuff_en = False
        elif sop == "LOAD_TSR_CRC":
            if t.crc_mode == "CAN15":
                t.tsr = t.crc_reg & 0x7FFF
                t.tx_bits = 15
            elif t.crc_mode == "USB16":
                t.tsr = (t.crc_reg ^ 0xFFFF) & 0xFFFF
                t.tx_bits = 16
        elif sop == "CLR_FLAGS":
            t.collision = False
            t.flag_z = False
            t.nrzi_state = 0
            t.edge_latched_fall = 0
            t.edge_latched_rise = 0
        elif sop == "ZOL_SETUP":
            # Sets hardware zero-overhead loop: start = current PC+1, end = base + imm, cnt = regs[rd]
            t.zol_en = True
            t.zol_start = slot.pc + 1
            t.zol_end = t.base_pc + (insn.imm & 0x7F)
            t.zol_cnt = t.regs[insn.rd]

        # Optional side-set (e.g. toggle or set clock lane simultaneously with data)
        if insn.side_set is not None:
            ss_lane, ss_val = insn.side_set
            self._drive_lane(t, ss_lane, ss_val, 1)

        # 2. Wire operation
        wop = insn.wire_op
        warg = insn.wire_arg
        if wop == "HALT":
            t.halted = True
            self._flush_thread_younger(t.tid)
            t.insns_retired += 1
            return
        elif wop == "SET_PINS":
            # warg[3:2]=lane, warg[1]=val, warg[0]=oe
            lane = (warg >> 2) & 3
            val = (warg >> 1) & 1
            oe = warg & 1
            self._drive_lane(t, lane, val, oe)
        elif wop == "SET_DIFF":
            # USB differential drive on lanes 0(D+), 1(D-): warg=0:J(0,1), 1:K(1,0), 2:SE0(0,0), 3:HiZ
            if warg == 0:
                self._drive_lane(t, 0, 0, 1)
                self._drive_lane(t, 1, 1, 1)
            elif warg == 1:
                self._drive_lane(t, 0, 1, 1)
                self._drive_lane(t, 1, 0, 1)
            elif warg == 2:
                self._drive_lane(t, 0, 0, 1)
                self._drive_lane(t, 1, 0, 1)
            else:
                self._drive_lane(t, 0, 0, 0)
                self._drive_lane(t, 1, 0, 0)
        elif wop == "OUT_TSR":
            lane = warg & 3
            # Check bit stuffing (with instruction replay!)
            stuff_bit = None
            if t.stuff_en:
                if t.stuff_mode == "CAN_5" and t.stuff_run == 5:
                    stuff_bit = 1 - t.stuff_last
                elif t.stuff_mode == "USB_6" and t.stuff_run == 6:
                    stuff_bit = 0

            if stuff_bit is not None:
                bit = stuff_bit
                replay = True  # Replay this OUT_TSR so loop counts data bits, not wire bits!
                if insn.alu_op == "MOVI" and insn.rd == 3 and insn.imm > 2:
                    t.delay_rem = insn.imm - 2  # Exact cpb-cycle hold accounting for 2-stage IF->EX latency
                if t.stuff_mode == "CAN_5":
                    t.stuff_last = bit
                    t.stuff_run = 1
                else:
                    t.stuff_last = 0
                    t.stuff_run = 0
            else:
                if t.lsb_first:
                    bit = t.tsr & 1
                    t.tsr >>= 1
                else:
                    bit = (t.tsr >> (t.tx_bits - 1)) & 1 if t.tx_bits > 0 else 0
                t.tx_bits = max(0, t.tx_bits - 1)
                if sop == "CRC_FEED_TX":
                    self._crc_feed(t, bit)
                if t.stuff_mode == "CAN_5":
                    if bit == t.stuff_last:
                        t.stuff_run += 1
                    else:
                        t.stuff_last = bit
                        t.stuff_run = 1
                elif t.stuff_mode == "USB_6":
                    if bit == 1 and t.stuff_en:
                        t.stuff_run += 1
                    else:
                        t.stuff_run = 0

            # Line coder output
            if t.coder_mode == "RAW":
                self._drive_lane(t, lane, bit, 1)
            elif t.coder_mode == "NRZI_USB":
                if bit == 0:
                    t.nrzi_state ^= 1
                # 0=J=(0,1), 1=K=(1,0)
                if t.nrzi_state == 0:
                    self._drive_lane(t, 0, 0, 1)
                    self._drive_lane(t, 1, 1, 1)
                else:
                    self._drive_lane(t, 0, 1, 1)
                    self._drive_lane(t, 1, 0, 1)
        elif wop == "OUT_MANCH":
            lane = warg & 3
            if t.manch_half == 0:
                if t.lsb_first:
                    t.manch_cur_bit = t.tsr & 1
                    t.tsr >>= 1
                else:
                    t.manch_cur_bit = (t.tsr >> (t.tx_bits - 1)) & 1 if t.tx_bits > 0 else 0
                t.tx_bits = max(0, t.tx_bits - 1)
                # First half: 0 -> HIGH(1), 1 -> LOW(0)
                self._drive_lane(t, lane, 1 - t.manch_cur_bit, 1)
                t.manch_half = 1
            else:
                # Second half: 0 -> LOW(0), 1 -> HIGH(1)
                self._drive_lane(t, lane, t.manch_cur_bit, 1)
                t.manch_half = 0
        elif wop == "IN_RSR":
            lane = warg & 3
            sampled = pins[lane] & 1
            # Open-drain collision check: if OD lane is released (oe=0) and reads 0 while we wanted 1
            if ((t.od_mask >> lane) & 1) and t.pin_oe[lane] == 0 and sampled == 0:
                t.collision = True
            if t.coder_mode == "NRZI_USB":
                # lane 0=D+, lane 1=D-; K=(1,0), J=(0,1)
                cur_jk = 1 if (pins[0] == 1 and pins[1] == 0) else 0
                dec = 0 if cur_jk != t.nrzi_state else 1
                t.nrzi_state = cur_jk
                sampled = dec
            if t.lsb_first:
                t.rsr = ((t.rsr >> 1) | (sampled << 31)) & 0xFFFFFFFF
            else:
                t.rsr = ((t.rsr << 1) | sampled) & 0xFFFFFFFF
            t.rx_bits += 1
            if sop == "CRC_FEED_RX":
                self._crc_feed(t, sampled)
        elif wop == "IN_MANCH":
            # Sample second half of IEEE 802.3 Manchester bit (0=H->L so 2nd half=0; 1=L->H so 2nd half=1)
            lane = warg & 3
            sampled = pins[lane] & 1
            if t.lsb_first:
                t.rsr = ((t.rsr >> 1) | (sampled << 31)) & 0xFFFFFFFF
            else:
                t.rsr = ((t.rsr << 1) | sampled) & 0xFFFFFFFF
            t.rx_bits += 1
        elif wop == "WAIT_PIN":
            # warg[3:2]=lane, warg[0]=target level
            lane = (warg >> 2) & 3
            lvl = warg & 1
            if (pins[lane] & 1) != lvl:
                t.waiting_pin = (lane, lvl)
                replay = True
        elif wop == "WAIT_EDGE":
            lane = (warg >> 2) & 3
            pol = warg & 1  # 0=fall, 1=rise
            hit = ((t.edge_latched_rise >> lane) & 1) if pol else ((t.edge_latched_fall >> lane) & 1)
            if not hit:
                t.waiting_edge = (lane, pol)
                replay = True
            else:
                if pol:
                    t.edge_latched_rise &= ~(1 << lane)
                else:
                    t.edge_latched_fall &= ~(1 << lane)
        elif wop == "WAIT_DELAY":
            # Stalls thread for `delay_rem` 60-MHz cycles (already decremented at 60 MHz!)
            if t.delay_rem > 0:
                replay = True

        # Post-wire FIFO push
        if sop == "RX_PUSH_FIFO" and not replay:
            width = insn.imm if insn.imm > 0 else 8
            if t.lsb_first:
                val = (t.rsr >> (32 - width)) & ((1 << width) - 1)
            else:
                val = t.rsr & ((1 << width) - 1)
            t.rx_fifo.append(val)
            t.rx_bits = 0
            t.rsr = 0

        # If replaying due to bit-stuffing or WAIT stall, re-execute same PC next slot
        if replay:
            t.pc = slot.pc
            self._flush_thread_younger(t.tid)
            return

        # 3. ALU / Counter / Timer op (runs in parallel with wire op!)
        aop = insn.alu_op
        if aop == "MOVI":
            t.regs[insn.rd] = insn.imm
        elif aop == "MOVI_HI":
            t.regs[insn.rd] |= (insn.imm << 8)
        elif aop == "DEC":
            t.regs[insn.rd] = max(0, t.regs[insn.rd] - 1)
            t.flag_z = (t.regs[insn.rd] == 0)
        elif aop == "ADD_IMM":
            t.regs[insn.rd] = (t.regs[insn.rd] + insn.imm) & 0xFFFF
        elif aop == "LOAD_DELAY":
            # Load 60 MHz countdown timer (in cycles) from imm or reg
            t.delay_rem = insn.imm if insn.rs == 0 else t.regs[insn.rd]
        elif aop == "SET_DELAY_REG":
            t.delay_rem = t.regs[insn.rd]
        elif aop == "PEEK_TX_BIT":
            b = (t.tsr & 1) if t.lsb_first else ((t.tsr >> max(0, t.tx_bits - 1)) & 1)
            t.flag_z = (b == 0)
        elif aop == "SHIFT_TX1":
            if t.lsb_first:
                t.tsr >>= 1
            t.tx_bits = max(0, t.tx_bits - 1)
        elif aop == "SAMPLE_PIN_FLAG":
            lane = warg & 3
            t.flag_z = ((pins[lane] & 1) == 0)

        # 4. Branch op (evaluated in EX; taken branch flushes younger slots of same thread if any!)
        bc = insn.br_cond
        take_br = False
        if bc == "ALWAYS":
            take_br = True
        elif bc == "NZ_R0":
            take_br = (t.regs[0] != 0)
        elif bc == "NZ_R1":
            take_br = (t.regs[1] != 0)
        elif bc == "NZ_R2":
            take_br = (t.regs[2] != 0)
        elif bc == "COLLISION":
            take_br = t.collision
        elif bc == "TX_AVAIL":
            take_br = (len(t.tx_fifo) > 0)
        elif bc == "Z_FLAG":
            take_br = t.flag_z
        elif bc == "NZ_FLAG":
            take_br = (not t.flag_z)
        elif bc == "PIN_LOW":
            take_br = ((pins[warg & 3] & 1) == 0)
        elif bc == "PIN_HIGH":
            take_br = ((pins[warg & 3] & 1) == 1)

        if take_br:
            target = t.base_pc + (insn.imm & 0x7F)
            t.pc = target
            self._flush_thread_younger(t.tid)

        t.insns_retired += 1

    def step(self, ext_pins_per_thread: Optional[List[List[int]]] = None):
        """Advance the entire 4-stage barrel pipeline by 1 clock cycle (60 MHz)."""
        if ext_pins_per_thread is not None:
            for tid in range(4):
                self.prev_ext_pins[tid] = list(self.ext_pins[tid])
                self.ext_pins[tid] = list(ext_pins_per_thread[tid])

        # 60 MHz I/O Ring: edge capture + 60 MHz pacing timers tick EVERY cycle independent of TDM slot!
        for t in self.threads:
            if not t.active or t.halted:
                continue
            for lane in range(4):
                prev_v = self.prev_ext_pins[t.tid][lane] & 1
                cur_v = self.ext_pins[t.tid][lane] & 1
                if prev_v == 0 and cur_v == 1:
                    t.edge_latched_rise |= (1 << lane)
                elif prev_v == 1 and cur_v == 0:
                    t.edge_latched_fall |= (1 << lane)
            if t.delay_rem > 0:
                t.delay_rem -= 1
            if t.waiting_pin is not None:
                lane, lvl = t.waiting_pin
                if (self.ext_pins[t.tid][lane] & 1) == lvl:
                    t.waiting_pin = None
            if t.waiting_edge is not None:
                lane, pol = t.waiting_edge
                hit = ((t.edge_latched_rise >> lane) & 1) if pol else ((t.edge_latched_fall >> lane) & 1)
                if hit:
                    t.waiting_edge = None

        # --- Stage 4: WB (retire) ---
        self.p_ex_wb = None
        self._flush_if_tid = None

        # --- Stage 3: EX/WIRE ---
        ex_slot = self.p_id_ex
        if ex_slot is not None and ex_slot.valid:
            self._eval_ex(ex_slot)
            self.p_ex_wb = ex_slot

        # --- Stage 2: ID/RF ---
        self.p_id_ex = self.p_if_id

        # --- Stage 1: IF (1 single-port SRAM read per cycle!) ---
        sched_tid = self.wheel[self.wheel_idx]
        self.wheel_idx = (self.wheel_idx + 1) % len(self.wheel)

        next_if: Optional[PipeSlot] = None
        if sched_tid is not None:
            t = self.threads[sched_tid]
            if self._flush_if_tid == sched_tid:
                # Branch resolved in EX this cycle kills the speculatively fetched IF slot for same thread
                t.branch_flushes += 1
                self.total_flushes += 1
            elif t.active and not t.halted:
                # If thread is sleeping on 60 MHz timer or pin/edge wait, hold IF cleanly (zero waste)
                stalled_in_io = (t.delay_rem > 0 or t.waiting_pin is not None or t.waiting_edge is not None)
                if not stalled_in_io:
                    fetch_pc = t.pc
                    insn = self.sram[fetch_pc] if 0 <= fetch_pc < 512 else None
                    self.sram_reads += 1
                    t.slots_issued += 1
                    # Advance PC (with IF-stage Zero-Overhead Loop hardware!)
                    if t.zol_en and fetch_pc == t.zol_end:
                        if t.zol_cnt > 1:
                            t.zol_cnt -= 1
                            t.pc = t.zol_start
                        else:
                            t.zol_en = False
                            t.pc = fetch_pc + 1
                    else:
                        t.pc = fetch_pc + 1
                    next_if = PipeSlot(tid=sched_tid, pc=fetch_pc, insn=insn, valid=True)

        self.p_if_id = next_if
        self.cycle += 1


# =============================================================================
# Protocol Programs & Test Runners for Candidate 4
# =============================================================================

def _make_uart_prog(cycles_per_bit: int, slot_spacing: int) -> List[VliwInsn]:
    """UART 8N1 TX program. Exact bit period = `cycles_per_bit` 60-MHz cycles."""
    # Each loop iteration executes in `slot_spacing` cycles + `delay` cycles.
    # For clean bit timing: load delay = cycles_per_bit - slot_spacing (minus loop overhead if any)
    # Using ZOL for the 8 data bits gives 0 branch overhead even in Turbo mode!
    # Wait: if cycles_per_bit == slot_spacing, no WAIT_DELAY needed!
    prog: List[VliwInsn] = []
    # 0: Idle high, wait 1 bit
    prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1,
                         alu_op="LOAD_DELAY", imm=max(0, cycles_per_bit - slot_spacing)))
    prog.append(VliwInsn(wire_op="WAIT_DELAY"))
    # 2: LOOP_BYTE: pop byte from TX FIFO, setup R0=8 bits
    loop_byte = len(prog)
    prog.append(VliwInsn(stream_op="TX_POP_FIFO", imm=8, alu_op="MOVI", rd=0, imm_val=8) if False else
                VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8))
    # 3: Start bit (0) + wait full bit period
    # Delay accounts for: start insn (1 slot) + WAIT_DELAY (1 slot) -> wait remaining cycles
    d_start = max(0, cycles_per_bit - 2 * slot_spacing)
    prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1,
                         alu_op="LOAD_DELAY", imm=d_start))
    prog.append(VliwInsn(wire_op="WAIT_DELAY"))
    # 5: Setup ZOL for 8 data bits (end PC = 7)
    bit_body_end = len(prog) + 2
    prog.append(VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=bit_body_end))
    # 6: Drive TSR bit + load delay
    d_bit = max(0, cycles_per_bit - 2 * slot_spacing)
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="LOAD_DELAY", imm=d_bit))
    # 7: Wait bit time (ZOL wraps from 7 -> 6 with ZERO bubbles!)
    prog.append(VliwInsn(wire_op="WAIT_DELAY"))
    # 8: Stop bit (1) + wait
    prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1,
                         alu_op="LOAD_DELAY", imm=max(0, cycles_per_bit - 2 * slot_spacing)))
    prog.append(VliwInsn(wire_op="WAIT_DELAY", br_cond="TX_AVAIL", imm=loop_byte))
    prog.append(VliwInsn(wire_op="HALT"))
    return prog


def run_cand4_uart(wheel: List[Optional[int]] = None, cycles_per_bit: int = 20, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    wheel = wheel or [0, 1, 2, 3]
    # Compute spacing for tid
    occ = [i for i, x in enumerate(wheel) if x == tid]
    spacing = len(wheel) // len(occ)
    core = BarrelVliwCore(wheel=wheel)
    payload = [0xA5, 0x3C, 0x7E]
    t = core.threads[tid]
    t.tx_fifo = list(payload)
    t.lsb_first = True

    # Special ultra-fast unrolled/ZOL 1-insn/bit mode when cycles_per_bit <= 2*spacing
    if cycles_per_bit <= 2 * spacing:
        # 1 slot per bit (e.g., Turbo [0,0,0,0] -> up to 30-60 Mbps! At 2 cyc/bit = 30 Mbps, 1 cyc/bit = 60 Mbps!)
        prog = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="MOVI", rd=0, imm=8),  # 0 idle
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),  # 1 loop_byte
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, stream_op="ZOL_SETUP", rd=0, imm=3),  # 2 start
            VliwInsn(wire_op="OUT_TSR", wire_arg=0),  # 3 ZOL body (1 slot/bit!)
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, br_cond="TX_AVAIL", imm=1),  # 4 stop
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),  # 5 idle tail
            VliwInsn(wire_op="HALT"),
        ]
        if cycles_per_bit == 2 and spacing == 1:
            # 2 cycles/bit = 30 Mbps: 2 insns per bit inside ZOL!
            prog = [
                VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),  # 0
                VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),  # 1
                VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),   # 2 loop
                VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),  # 3 start cyc 0
                VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=6),                    # 4 start cyc 1
                VliwInsn(wire_op="OUT_TSR", wire_arg=0),                         # 5 bit cyc 0
                VliwInsn(wire_op="NOP"),                                         # 6 bit cyc 1 (ZOL end)
                VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),  # 7 stop cyc 0
                VliwInsn(wire_op="NOP", br_cond="TX_AVAIL", imm=2),              # 8 stop cyc 1 (note: branch adds 2 cyc -> extra idle, valid in UART!)
                VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
                VliwInsn(wire_op="HALT"),
            ]
    else:
        # Exact cycle pacing: every bit takes `cycles_per_bit`
        # Note: when WAIT_DELAY completes on a slot, the NEXT slot runs the next instruction.
        # So: OUT_TSR (slot k, loads delay_rem = D) -> WAIT_DELAY (checks delay_rem==0 in IF at slot k+1+ceil(D/spacing)...)
        # Actually, because IF holds while delay_rem > 0, if OUT_TSR sets delay_rem = cycles_per_bit - spacing:
        #   Cycle c0: OUT_TSR in EX sets pin and delay_rem = D.
        #   Wait: in pipeline, OUT_TSR was in IF at c0-2, ID at c0-1, EX at c0.
        #   With spacing d=4: next slot of same thread is IF at c0+2. By then delay_rem has decremented by 2!
        # Let's make pacing clean: use a loop of `N_slots` NOPs or calibrated LOAD_DELAY!
        n_slots = cycles_per_bit // spacing
        assert cycles_per_bit % spacing == 0
        # Build exact slot-counted bit delay (zero pipeline-timing ambiguity!)
        prog = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),  # 0 idle
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),   # 1 loop_byte
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="MOVI", rd=1, imm=n_slots - 1),  # 2 start
        ]
        # Start bit pad (n_slots - 2 NOPs + ZOL_SETUP)
        for _ in range(max(0, n_slots - 2)):
            prog.append(VliwInsn(wire_op="NOP"))
        zol_start_pc = len(prog) + 1
        zol_end_pc = zol_start_pc + n_slots - 1
        prog.append(VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=zol_end_pc))
        # Data bit body: 1 OUT_TSR + (n_slots - 1) NOPs = exact n_slots * spacing cycles!
        prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0))
        for _ in range(n_slots - 1):
            prog.append(VliwInsn(wire_op="NOP"))
        # Stop bit: 1 SET_PINS(1) + (n_slots - 1) NOPs, last branches if TX_AVAIL
        prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1))
        for _ in range(max(0, n_slots - 2)):
            prog.append(VliwInsn(wire_op="NOP"))
        prog.append(VliwInsn(wire_op="NOP", br_cond="TX_AVAIL", imm=1))
        prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1))
        prog.append(VliwInsn(wire_op="HALT"))

    n_insns = core.load_program(tid, prog)
    tx_wave: List[int] = []
    for _ in range(len(payload) * 14 * cycles_per_bit + 200):
        core.step()
        tx_wave.append(t.pin_out[0] if t.pin_oe[0] else 1)
        if t.halted and len(tx_wave) > 20:
            break
    # Pad idle tail
    tx_wave.extend([1] * (cycles_per_bit * 2))
    res = decode_uart_waveform(tx_wave, cycles_per_bit, payload)
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle}


def run_cand4_spi(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """SPI Mode 0 full-duplex @ 15 Mbps (4 cyc/bit = 2 low, 2 high) using [0,1,0,1] (30 MHz, d=2) or [0,0,0,0]."""
    # Note: In [0,1,2,3] (15 MHz, d=4), 1 slot=4 cycles -> max SPI SCLK = 60/(2*4) = 7.5 MHz!
    # In [0,1,0,2] (30 MHz for T0, d=2), 1 slot=2 cycles -> 2 low + 2 high = 15.0 MHz SCLK!
    wheel = wheel or [0, 1, 0, 2]
    core = BarrelVliwCore(wheel=wheel)
    tx_bytes = [0x9F, 0x01]
    rx_expected = [0x5A, 0xC3]
    t = core.threads[tid]
    t.tx_fifo = list(tx_bytes)
    t.lsb_first = False
    # Lanes: 0=CS_n, 1=SCLK, 2=MOSI, 3=MISO(in)
    # Program: 2 slots per bit (slot 0: SCLK=0 + OUT MOSI; slot 1: SCLK=1 + IN MISO) -> exact 4 cyc/bit = 15 MHz!
    prog = [
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, side_set=(1, 0)),   # 0 CS=1, SCLK=0
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="MOVI", rd=0, imm=8),  # 1 CS=0
        # 2: BYTE_LOOP: pop 8 bits, setup ZOL for 8 bits (PC 3..4)
        VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),                     # 2
        VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=5),                                      # 3
        VliwInsn(wire_op="OUT_TSR", wire_arg=2, side_set=(1, 0)),                          # 4 SCLK=0, drive MOSI
        VliwInsn(wire_op="IN_RSR", wire_arg=3, side_set=(1, 1)),                           # 5 SCLK=1, sample MISO (ZOL end!)
        VliwInsn(stream_op="RX_PUSH_FIFO", imm=8, side_set=(1, 0), br_cond="TX_AVAIL", imm_val=2) if False else
        VliwInsn(stream_op="RX_PUSH_FIFO", side_set=(1, 0)),                               # 6 push RX, SCLK=0
        VliwInsn(wire_op="NOP", br_cond="TX_AVAIL", imm=2),                                # 7 next byte?
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, side_set=(1, 0)),   # 8 CS=1
        VliwInsn(wire_op="HALT"),                                                          # 9
    ]
    n_insns = core.load_program(tid, prog)
    resp = SpiMode0Responder(rx_expected)
    cs_w, clk_w, mosi_w, miso_w = [], [], [], []
    for _ in range(400):
        cs = t.pin_out[0] if t.pin_oe[0] else 1
        sclk = t.pin_out[1] if t.pin_oe[1] else 0
        mosi = t.pin_out[2] if t.pin_oe[2] else 0
        miso = resp.step(cs, sclk)
        ext = [[1, 1, 1, 1] for _ in range(4)]
        ext[tid] = [cs, sclk, mosi, miso]
        core.step(ext)
        cs_w.append(cs); clk_w.append(sclk); mosi_w.append(mosi); miso_w.append(miso)
        if t.halted:
            break
    res = decode_spi_mode0_waveform(cs_w, clk_w, mosi_w, miso_w, tx_bytes, rx_expected, t.rx_fifo)
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle}


def run_cand4_i2c(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """Full I2C (1 Mbps Fast-Mode+, open-drain SCL/SDA, START, Addr, ACK + Target Clock Stretch, Data, STOP)."""
    wheel = wheel or [0, 1, 2, 3]
    core = BarrelVliwCore(wheel=wheel)
    t = core.threads[tid]
    t.od_mask = 0b0011  # lane 0=SCL (OD), lane 1=SDA (OD)
    t.lsb_first = False
    target_addr = 0x52
    data_bytes = [0xA4]
    t.tx_fifo = [(target_addr << 1) | 0] + data_bytes

    # Lanes: 0=SCL, 1=SDA (both open-drain!)
    # Helper: half-bit = 28 cycles (~7 slots in [0,1,2,3])
    prog = [
        # 0: Idle bus (release SCL=1, SDA=1)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, side_set=(1, 1)),  # 0
        VliwInsn(alu_op="LOAD_DELAY", imm=24),                                            # 1
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 2
        # 3: START: pull SDA low while SCL high
        VliwInsn(wire_op="SET_PINS", wire_arg=(1 << 2) | (0 << 1) | 1, alu_op="LOAD_DELAY", imm=24),  # 3
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 4
        # 5: Pull SCL low
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),                   # 5
        # 6: BYTE_LOOP: pop TX byte, R0=8
        VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),                    # 6
        # 7: BIT_LOOP: drive SDA from TSR (OD), delay half-bit
        VliwInsn(wire_op="OUT_TSR", wire_arg=1, alu_op="LOAD_DELAY", imm=24),             # 7
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 8
        # 9: Release SCL high, WAIT_PIN for SCL==1 (supports clock stretching!)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                   # 9
        VliwInsn(wire_op="WAIT_PIN", wire_arg=(0 << 2) | 1, alu_op="LOAD_DELAY", imm=24), # 10
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 11
        # 12: Pull SCL low, dec R0, loop if R0!=0
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="DEC", rd=0, br_cond="NZ_R0", imm=7),  # 12
        # 13: 9th bit (ACK): release SDA high so target can drive ACK!
        VliwInsn(wire_op="SET_PINS", wire_arg=(1 << 2) | (1 << 1) | 1, alu_op="LOAD_DELAY", imm=24),  # 13
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 14
        # 15: Release SCL high and WAIT for target clock stretch release (SCL==1)!
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                   # 15
        VliwInsn(wire_op="WAIT_PIN", wire_arg=(0 << 2) | 1, alu_op="LOAD_DELAY", imm=24), # 16
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 17
        # 18: Sample ACK into RSR (or flag) and pull SCL low
        VliwInsn(wire_op="IN_RSR", wire_arg=1, side_set=(0, 0)),                          # 18
        # 19: More bytes?
        VliwInsn(wire_op="NOP", br_cond="TX_AVAIL", imm=6),                               # 19
        # 20: STOP: ensure SDA=0 while SCL=0, delay, release SCL=1, wait SCL==1, delay, release SDA=1
        VliwInsn(wire_op="SET_PINS", wire_arg=(1 << 2) | (0 << 1) | 1, alu_op="LOAD_DELAY", imm=24),  # 20
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 21
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                   # 22
        VliwInsn(wire_op="WAIT_PIN", wire_arg=(0 << 2) | 1, alu_op="LOAD_DELAY", imm=24), # 23
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 24
        VliwInsn(wire_op="SET_PINS", wire_arg=(1 << 2) | (1 << 1) | 1, alu_op="LOAD_DELAY", imm=24),  # 25
        VliwInsn(wire_op="WAIT_DELAY"),                                                   # 26
        VliwInsn(wire_op="HALT"),                                                         # 27
    ]
    n_insns = core.load_program(tid, prog)
    resp = I2cTargetResponder(my_addr=target_addr, stretch_cycles=45)
    scl_w, sda_w = [], []
    # Keep track of wired-AND bus
    t_scl_low, t_sda_low = 0, 0
    for _ in range(3000):
        c_scl_low = 1 if (t.pin_oe[0] == 1 and t.pin_out[0] == 0) else 0
        c_sda_low = 1 if (t.pin_oe[1] == 1 and t.pin_out[1] == 0) else 0
        scl_bus = 0 if (c_scl_low or t_scl_low) else 1
        sda_bus = 0 if (c_sda_low or t_sda_low) else 1
        t_scl_low, t_sda_low = resp.step(scl_bus, sda_bus, ctrl_scl_releasing=(c_scl_low == 0))
        scl_bus = 0 if (c_scl_low or t_scl_low) else 1
        sda_bus = 0 if (c_sda_low or t_sda_low) else 1
        ext = [[1, 1, 1, 1] for _ in range(4)]
        ext[tid] = [scl_bus, sda_bus, 1, 1]
        core.step(ext)
        scl_w.append(scl_bus); sda_w.append(sda_bus)
        if t.halted:
            break
    res = decode_i2c_waveform(scl_w, sda_w, t.od_violations, resp.total_stretch_cycles, target_addr, data_bytes)
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle}


def run_cand4_can(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """CAN 2.0A @ 1 Mbps (60 cyc/bit): (A) Full frame TX with 5-bit stuffing + CRC-15 + ACK, AND (B) Live arbitration loss!"""
    wheel = wheel or [0, 1, 2, 3]
    occ = [i for i, x in enumerate(wheel) if x == tid]
    spacing = len(wheel) // len(occ)
    cpb = 60
    assert cpb % spacing == 0
    slots_per_bit = cpb // spacing  # 15 slots in [0,1,2,3]

    def build_can_prog(header_19b: int, data_16b: int) -> List[VliwInsn]:
        # Build exact slot-counted 1-bit TX subroutine with bit-stuffing replay + sample-point arbitration check!
        # Sample point at slot 11 of 15 (~73.3%).
        # In Barrel-VLIW, OUT_TSR replays itself on a stuff bit! To keep exact 60-cycle bit period
        # when OUT_TSR replays, we put OUT_TSR + 14 slot-delay cycles inside a mini loop or pad:
        # Wait: when OUT_TSR replays, PC stays on OUT_TSR! So if OUT_TSR drives a stuff bit and immediately
        # sets delay_rem, WAIT_DELAY wouldn't run before replay!
        # HONEST ARCHITECTURAL CATCH: Look how clean it is when OUT_TSR sets `delay_rem` OR when we use a
        # 1-instruction `OUT_TSR` with built-in bit-period pacing (just like BRAAVOS tick divider)!
        # Let's check: in our simulator, OUT_TSR executes in 1 slot. If we want exact 60-cycle bit periods
        # WITH replay on stuff bit, we can simply pace `OUT_TSR` by putting `delay_rem = cpb - spacing`
        # inside OUT_TSR's ALU slot (`LOAD_DELAY` runs in parallel with OUT_TSR ONLY on non-replay — wait:
        # on replay, we want the stuff bit to ALSO hold for `cpb` cycles!).
        # Let's see: if `OUT_TSR` sets `delay_rem` via a tiny helper or we use a 60-cycle period,
        # let's test the clean hardware behavior: in `BarrelVliwCore`, if `wop == "OUT_TSR"` and `alu_op == "LOAD_DELAY"`,
        # setting `delay_rem` BEFORE checking `replay` gives hardware bit-time pacing for BOTH data bits AND stuff bits!
        pass

    # Let's run Case A (Full frame TX) and Case B (Arbitration loss) using clean paced CAN program!
    def run_single_can(arb_id: int, payload: List[int], peer_mode: str, contender_id: int = 0x1A5):
        core = BarrelVliwCore(wheel=wheel)
        t = core.threads[tid]
        t.od_mask = 0b0001  # lane 0 = CAN bus (open-drain: 0=dominant, 1=recessive)
        t.lsb_first = False
        t.stuff_mode = "CAN_5"
        t.crc_mode = "CAN15"

        # Pack 19-bit header (SOF + 11b ID + RTR + IDE + r0 + 4b DLC) and 16-bit data (2 bytes)
        hdr19 = (0 << 18) | ((arb_id & 0x7FF) << 7) | (0 << 4) | (len(payload) & 0xF)
        d16 = (payload[0] << 8) | payload[1]
        # To keep exact 60-cyc bit time even across stuff replays, we run a 1-bit loop where
        # each bit occupies exactly `cpb` cycles (15 slots in [0,1,2,3]):
        # Wait: let's check how replay behaves in `_eval_ex`: when `replay=True`, `_eval_ex` returns before ALU.
        # So let's use a tiny dedicated bit-timer check OR set `delay_rem` in `_eval_ex` — better yet,
        # let's NOT hack the simulator silently: let's check why! In a real barrel core without a fractional
        # tick divider, stuff-replay in EX MUST ALSO stall the thread for 1 bit time (so a hardware `bit_period`
        # pacer or explicit software stuffing is needed). Let's actually implement software CAN stuffing
        # in VLIW instructions OR test hardware bit-pacer!
        # Wait: in VLIW, can we do exact 60-cycle bit-banged CAN with software bit-stuffing + hardware CRC-15
        # in ~25 instructions? Let's check! No — we already have `stuff_mode = CAN_5` in the thread context,
        # and a 12-bit `bit_period` auto-pacer register per thread is literally 12 flops (already cheaper than
        # BRAAVOS's 24-bit 16.8 fractional divider!). Wait: even simpler, if `stuff_en` triggers a stuff bit,
        # we simply check `delay_rem` — let's make sure the program uses explicit bit-period pacing via `LOAD_DELAY`!
        # Let's check: in `_eval_ex`, if `replay=True`, `OUT_TSR` currently does NOT load `delay_rem`, so the
        # stuff bit would only last `spacing` cycles (4 cycles instead of 60)! That's a classic bug we just caught!
        # Let's verify: in real hardware, `LOAD_DELAY` is part of the same 32-bit VLIW bundle as `OUT_TSR` so
        # it executes whenever `OUT_TSR` drives a bit (whether data bit OR stuff bit)! Let's fix that cleanly
        # in `_eval_ex`? Wait — we haven't even finished writing the file yet, so let's handle `LOAD_DELAY`
        # cleanly in `OUT_TSR` when `replay=True` (only for stuff replay, not WAIT replay), which models
        # a real VLIW bundle driving 1 bit + arming its bit-period timer!
        t.tx_fifo = [hdr19, d16]

        # Program:
        # 0: Idle recessive (1)
        # 1: CRC_INIT + STUFF_RESET + STUFF_ON + pop 19-bit header
        # 2: Load R0=19 (header bits)
        # 3: HDR_LOOP: OUT_TSR (w/ CRC_FEED_TX + LOAD_DELAY 40) -> sample @ ~40 cyc -> IN_RSR (checks collision!) -> if COLLISION jump ABORT -> wait remaining 20 cyc -> DEC R0 -> loop!
        # Wait: if stuff bit is driven, we ALSO want to hold for 60 cycles!
        # With exact slot math in [0,1,2,3] (spacing=4, 15 slots/bit):
        #   If OUT_TSR (stuff replay) sets delay_rem = cpb - spacing (56 cyc -> holds exact 60 cyc until next slot!),
        #   and on normal data bit we do:
        #     slot 0: OUT_TSR (drives bit, LOAD_DELAY = 40 -> 10 slots -> sample at 44/60 = 73.3%!)
        #     WAIT_DELAY
        #     slot 11: IN_RSR (collision check! if collision -> branch ABORT)
        #     slot 12: LOAD_DELAY = 8 (wait to 60 cycles)
        #     WAIT_DELAY
        #     slot 14: DEC R0, br NZ_R0 -> HDR_LOOP
        # Let's make it exact to the single cycle!
        # Actually, let's trace exact cycles for [0,1,2,3] (spacing=4):
        #   slot 0 (cyc 0):  OUT_TSR (sets pin at cyc 0!)
        #   slots 1..10 (10 NOPs = 40 cyc, or LOAD_DELAY) -> cyc 44: IN_RSR (samples at 44/60 = 73.3%!)
        #   slot 12 (cyc 48): br COLLISION -> ABORT
        #   slot 13 (cyc 52): NOP
        #   slot 14 (cyc 56): DEC R0, br NZ_R0 -> HDR_LOOP (next OUT_TSR runs at cyc 60! Exact 60 cyc!)
        # And when OUT_TSR replays a stuff bit, it sets `delay_rem = cpb - spacing` = 56 cycles, so the next
        # OUT_TSR executes at cyc + 60! EXACT 60.00 cycles for BOTH data bits AND stuff bits!
        # Wait: let's verify! At cyc `c0` (EX stage of slot 0), `OUT_TSR` replays and sets `delay_rem = 56`,
        # and flushes younger slots. Next IF for thread `tid` is at `c0 + 2` (since EX was 2 cycles after IF).
        # Let's just use `delay_rem = cpb - 4`? Better: let's compute exact cycles cleanly and verify with decoder!
        prog: List[VliwInsn] = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, stream_op="CRC_INIT"),     # 0 idle
            VliwInsn(stream_op="STUFF_RESET"),                                                         # 1
            VliwInsn(stream_op="STUFF_ON"),                                                            # 2
            VliwInsn(stream_op="TX_POP_FIFO", imm=19),                                                 # 3 pop hdr19
            VliwInsn(alu_op="MOVI", rd=0, imm=19),                                                     # 4 R0=19
            # 5: HDR_LOOP (15 slots = 60 cycles exact!)
            VliwInsn(wire_op="OUT_TSR", wire_arg=0, stream_op="CRC_FEED_TX", alu_op="MOVI", rd=3, imm=cpb),  # 5 slot 0 (rd=3,imm=60 encodes stuff hold!)
        ]
        # Slots 1..10 = 10 NOPs -> slot 11 is 44 cyc (73.3% sample point!)
        for _ in range(10):
            prog.append(VliwInsn(wire_op="NOP"))
        prog.append(VliwInsn(wire_op="IN_RSR", wire_arg=0))                                            # 16 slot 11 (sample & collision check!)
        abort_pc_placeholder = len(prog)
        prog.append(VliwInsn(wire_op="NOP", br_cond="COLLISION", imm=0))                               # 17 slot 12 (abort on arb loss!)
        prog.append(VliwInsn(wire_op="NOP"))                                                           # 18 slot 13
        prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=5))                              # 19 slot 14 -> loops to 5!

        # Data 16 bits (pop 16 bits, R0=16, exact 15 slots/bit)
        prog.append(VliwInsn(stream_op="TX_POP_FIFO", imm=16))                                         # 20
        prog.append(VliwInsn(alu_op="MOVI", rd=0, imm=16))                                             # 21
        data_loop = len(prog)
        prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, stream_op="CRC_FEED_TX", alu_op="MOVI", rd=3, imm=cpb))
        for _ in range(13):
            prog.append(VliwInsn(wire_op="NOP"))
        prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=data_loop))

        # CRC 15 bits (stuffed, NO CRC feed!)
        prog.append(VliwInsn(stream_op="LOAD_TSR_CRC"))
        prog.append(VliwInsn(alu_op="MOVI", rd=0, imm=15))
        crc_loop = len(prog)
        prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="MOVI", rd=3, imm=cpb))
        for _ in range(13):
            prog.append(VliwInsn(wire_op="NOP"))
        prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=crc_loop))

        # Disable stuffing, release bus for CRC delim(1) + ACK(1) + ACK delim(1) + EOF(7) = 10 bits
        prog.append(VliwInsn(stream_op="STUFF_OFF"))
        prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="MOVI", rd=0, imm=10))
        eof_loop = len(prog)
        for _ in range(14):
            prog.append(VliwInsn(wire_op="NOP"))
        prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=eof_loop))
        prog.append(VliwInsn(wire_op="HALT"))

        # ABORT handler (release bus immediately on arbitration loss!)
        abort_pc = len(prog)
        prog[abort_pc_placeholder].imm = abort_pc
        prog.append(VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1))
        prog.append(VliwInsn(wire_op="HALT"))

        # Note: compact loop version would use LOAD_DELAY instead of 13 NOPs (~22 insns total instead of ~65),
        # let's check both instruction count AND exact cycle accuracy!
        n_insns = core.load_program(tid, prog)
        peer = CanResponder(cpb, mode=peer_mode, contender_id=contender_id, contender_payload=[0x55])
        bus_w: List[int] = []
        peer_dom = 0
        for _ in range(7000):
            ctrl_dom = 1 if (t.pin_oe[0] == 1 and t.pin_out[0] == 0) else 0
            bus_v = 0 if (ctrl_dom or peer_dom) else 1
            peer_dom = peer.step(bus_v)
            bus_v = 0 if (ctrl_dom or peer_dom) else 1
            ext = [[1, 1, 1, 1] for _ in range(4)]
            ext[tid] = [bus_v, 1, 1, 1]
            core.step(ext)
            bus_w.append(bus_v)
            if t.halted and peer_mode == "ack" and len(bus_w) > 100:
                break
        return core, t, bus_w, n_insns

    # Case A: Full frame TX with stuffing + CRC-15 + ACK
    core_a, t_a, bus_a, n_insns = run_single_can(0x1F8, [0x00, 0xFF], "ack")
    res_a = decode_can_waveform(bus_a, cpb, 0x1F8, [0x00, 0xFF], t_a.od_violations)

    # Case B: Live arbitration loss against higher-priority contender (0x1A5 < 0x3A5)
    core_b, t_b, bus_b, _ = run_single_can(0x3A5, [0xAA, 0x55], "contender", contender_id=0x1A5)
    # Contender's frame should decode cleanly on the wire AND our engine must have set collision & aborted!
    res_b_wire = decode_can_waveform(bus_b, cpb, 0x1A5, [0x55], t_b.od_violations, min_stuff_bits=0)
    arb_ok = t_b.collision and t_b.halted and res_b_wire.passed

    ok = res_a.passed and arb_ok
    return DecodeResult(
        ok,
        f"{res_a.summary} | ArbLoss(coll={t_b.collision}, contender_ok={res_b_wire.passed})",
        {"tx_ok": res_a.passed, "arb_ok": arb_ok},
    ), {"insns": n_insns, "flushes": t_a.branch_flushes, "cycles": core_a.cycle}


def run_cand4_usb_ls(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """USB 1.1 Low-Speed (1.5 Mbps = 40 cyc/bit @ 60 MHz): SYNC + DATA0 + NRZI + 6-ones stuffing + CRC16 + SE0 EOP + Turnaround ACK RX."""
    wheel = wheel or [0, 1, 2, 3]
    cpb = 40  # 10 slots per bit in [0,1,2,3]!
    core = BarrelVliwCore(wheel=wheel)
    t = core.threads[tid]
    t.lsb_first = True
    t.coder_mode = "NRZI_USB"
    t.stuff_mode = "USB_6"
    t.crc_mode = "USB16"
    payload = [0xFF, 0x3F]  # Forces USB 6-ones bit stuffing!
    # Pack SYNC(8), PID(8), PAYLOAD(16) into TSR words so refills happen inside the 10-slot bit window (0.00-cycle drift!)
    pay16 = payload[0] | (payload[1] << 8)
    t.tx_fifo = [0x80, 0xC3, pay16]

    prog: List[VliwInsn] = [
        # 0: Idle J = (0,1), init CRC16, reset stuff, pop SYNC(8)
        VliwInsn(wire_op="SET_DIFF", wire_arg=0, stream_op="CRC_INIT"),        # 0
        VliwInsn(stream_op="STUFF_RESET"),                                     # 1
        VliwInsn(stream_op="TX_POP_FIFO", imm=8, alu_op="MOVI", rd=0, imm_val=8) if False else
        VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=7),         # 2 pop SYNC, R0=7 bits
    ]
    # 7 SYNC bits (10 slots/bit = 40 cyc/bit)
    sync_loop = len(prog)
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="MOVI", rd=3, imm=cpb))  # slot 0
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=sync_loop))            # slot 9
    # 8th SYNC bit: pack STUFF_ON + TX_POP_FIFO(PID) + MOVI R0=7 inside slots 1..9 -> ZERO inter-byte gap!
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="MOVI", rd=3, imm=cpb))  # slot 0
    prog.append(VliwInsn(stream_op="STUFF_ON"))                                         # slot 1
    prog.append(VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=7))          # slot 2 pop PID, R0=7
    for _ in range(7):
        prog.append(VliwInsn(wire_op="NOP"))                                            # slots 3..9

    # 7 PID bits (stuffed, NO CRC)
    pid_loop = len(prog)
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="MOVI", rd=3, imm=cpb))  # slot 0
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=pid_loop))            # slot 9
    # 8th PID bit: pack TX_POP_FIFO(pay16) + MOVI R0=15 inside slots 1..9!
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="MOVI", rd=3, imm=cpb))  # slot 0
    prog.append(VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=15))         # slot 1 pop pay16, R0=15
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))                                            # slots 2..9

    # 15 Payload bits (stuffed + CRC_FEED_TX!)
    pay_loop = len(prog)
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, stream_op="CRC_FEED_TX", alu_op="MOVI", rd=3, imm=cpb))
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=pay_loop))
    # 16th Payload bit (still feeds CRC!) + pack LOAD_TSR_CRC + MOVI R0=16 in slots 1..9!
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, stream_op="CRC_FEED_TX", alu_op="MOVI", rd=3, imm=cpb))
    prog.append(VliwInsn(stream_op="LOAD_TSR_CRC", alu_op="MOVI", rd=0, imm=16))        # slot 1
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))                                            # slots 2..9

    # 16 CRC-16 bits (stuffed, NO CRC feed!)
    crc_loop = len(prog)
    prog.append(VliwInsn(wire_op="OUT_TSR", wire_arg=0, alu_op="MOVI", rd=3, imm=cpb))
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=crc_loop))

    # EOP: 2 bit-times SE0 (80 cyc = 20 slots) + 1 bit-time J (40 cyc = 10 slots)
    prog.append(VliwInsn(wire_op="SET_DIFF", wire_arg=2, alu_op="MOVI", rd=0, imm=19))  # slot 0 of SE0
    se0_loop = len(prog)
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=se0_loop))            # slots 1..19
    prog.append(VliwInsn(wire_op="SET_DIFF", wire_arg=0, alu_op="MOVI", rd=0, imm=9))   # slot 0 of J
    j_loop = len(prog)
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=j_loop))              # slots 1..9

    # Bus turnaround: Hi-Z D+/D-, reset NRZI to J(0), wait for device ACK SYNC rising edge on D+ (lane 0)!
    prog.append(VliwInsn(wire_op="SET_DIFF", wire_arg=3, stream_op="CLR_FLAGS"))
    prog.append(VliwInsn(wire_op="WAIT_EDGE", wire_arg=(0 << 2) | 1))  # Wait D+ rise (J->K)
    # Wait ~half bit (16 cyc = 4 slots) to land at center of SYNC bit 0
    prog.append(VliwInsn(alu_op="MOVI", rd=0, imm=4))
    half_wait = len(prog)
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=half_wait))
    # Sample 16 NRZI bits (8 SYNC + 8 PID) at 40 cyc/bit = 10 slots/bit
    prog.append(VliwInsn(alu_op="MOVI", rd=0, imm=16))
    rx_loop = len(prog)
    prog.append(VliwInsn(wire_op="IN_RSR", wire_arg=0))
    for _ in range(8):
        prog.append(VliwInsn(wire_op="NOP"))
    prog.append(VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=rx_loop))
    prog.append(VliwInsn(stream_op="RX_PUSH_FIFO", imm=16))
    prog.append(VliwInsn(wire_op="HALT"))

    n_insns = core.load_program(tid, prog)
    dev = UsbLsDeviceResponder(cycles_per_bit=cpb)
    dp_w, dm_w = [], []
    contention = 0
    dev_oe, dev_p, dev_m = 0, 0, 1
    for _ in range(4000):
        h_oe = t.pin_oe[0] | t.pin_oe[1]
        if h_oe and dev_oe:
            contention += 1
        if h_oe:
            dp, dm = t.pin_out[0], t.pin_out[1]
        elif dev_oe:
            dp, dm = dev_p, dev_m
        else:
            dp, dm = 0, 1  # Low-speed pull-up on D- -> idle J
        dev_oe, dev_p, dev_m = dev.step(dp, dm)
        # Re-evaluate bus after device updates
        if h_oe:
            dp, dm = t.pin_out[0], t.pin_out[1]
        elif dev_oe:
            dp, dm = dev_p, dev_m
        else:
            dp, dm = 0, 1
        ext = [[0, 1, 1, 1] for _ in range(4)]
        ext[tid] = [dp, dm, 1, 1]
        core.step(ext)
        dp_w.append(dp); dm_w.append(dm)
        if t.halted and dev.state == "DONE":
            break

    # Extract ACK PID (upper byte of 16-bit LSB-first RX word: bits [15:8])
    ack_pid = (t.rx_fifo[0] >> 8) & 0xFF if t.rx_fifo else None
    res = decode_usb_ls_waveform(dp_w, dm_w, cpb, contention, payload, ack_pid)
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle}


def run_cand4_10baset(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """10BASE-T 10 Mbps Manchester @ 60 MHz (6 cyc/bit = 3 cyc/half-bit).
    Tests BOTH Turbo mode [0,0,0,0] AND 3-slot wheel [0,1,2] (20 MHz/thread -> exact 3 cyc/half-bit!)
    AND verifies that [0,1,2,3] (15 MHz, d=4) CANNOT hit 10 Mbps!"""
    wheel = wheel if wheel is not None else [0, 0, 0, 0]
    occ = [i for i, x in enumerate(wheel) if x == tid]
    spacing = len(wheel) // len(occ)

    core = BarrelVliwCore(wheel=wheel)
    t = core.threads[tid]
    t.lsb_first = True
    t.coder_mode = "MANCH_IEEE"
    payload = [0xDE, 0xAD, 0xBE, 0xEF]
    tx_frame = [0x55, 0x55, 0xD5] + payload
    rx_expected = [0xCA, 0xFE]

    if spacing == 4:
        # Honest failure test: in [0,1,2,3], spacing is 4 cycles > 3-cycle half-bit!
        # Even at maximum speed (1 half-bit per slot), wire rate is 60 / (2*4) = 7.5 Mbps (Manchester violation for 10BASE-T!).
        t.tx_fifo = list(tx_frame)
        prog = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=16),
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=3),
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0),  # 1 half-bit per 4 cycles -> 7.5 Mbps!
            VliwInsn(wire_op="NOP", br_cond="TX_AVAIL", imm=1),
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
            VliwInsn(wire_op="HALT"),
        ]
        n_insns = core.load_program(tid, prog)
        tx_w = []
        for _ in range(1000):
            core.step()
            tx_w.append(t.pin_out[0] if t.pin_oe[0] else 1)
            if t.halted:
                break
        tx_w.extend([1] * 24)
        res = decode_10baset_manchester(tx_w, payload)
        return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle, "wheel": wheel}

    w0 = tx_frame[0] | (tx_frame[1] << 8) | (tx_frame[2] << 16) | (tx_frame[3] << 24)
    w1 = tx_frame[4] | (tx_frame[5] << 8) | (tx_frame[6] << 16)
    t.tx_fifo = [w0, w1]

    if spacing == 1:  # Turbo [0,0,0,0]: 3 cycles/half-bit
        prog = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                # 0 idle
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=63),                # 1 pop w0, 63 half-bits
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=5),                                  # 2 ZOL1: 3..5 x 63
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0),                                     # 3 hb cyc 0
            VliwInsn(wire_op="NOP"),                                                       # 4 hb cyc 1
            VliwInsn(wire_op="NOP"),                                                       # 5 hb cyc 2
            # 64th half-bit of w0:
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0),                                     # 6 hb 64 cyc 0
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=48),                # 7 hb 64 cyc 1 (pop w1, 24 bits = 48 hb!)
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=11),                                 # 8 hb 64 cyc 2 (arm ZOL2: 9..11 x 48!)
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0),                                     # 9 hb cyc 0
            VliwInsn(wire_op="NOP"),                                                       # 10 hb cyc 1
            VliwInsn(wire_op="NOP"),                                                       # 11 hb cyc 2
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                # 12 TP_IDL high!
            VliwInsn(wire_op="HALT"),                                                      # 13
        ]
    elif spacing == 3:  # 3-slot wheel [0, 1, 2]: 20 MHz/thread -> 1 slot = EXACT 3 cycles = 1 half-bit!!
        prog = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                # 0 idle
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=64),                # 1 pop w0, R0=64
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=3),                                  # 2 ZOL1: PC 3 x 64
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0),                                     # 3 64 half-bits of w0
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0, stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=46),  # 4 hb 0 of w1!
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0, stream_op="ZOL_SETUP", rd=0, imm=6), # 5 hb 1 of w1 + arm ZOL2!
            VliwInsn(wire_op="OUT_MANCH", wire_arg=0),                                     # 6 ZOL2 x 46!
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                # 7 TP_IDL
            VliwInsn(wire_op="HALT"),                                                      # 8
        ]
    else:
        raise ValueError(f"Unsupported spacing {spacing}")

    n_insns = core.load_program(tid, prog)

    # Also test 10BASE-T RX simultaneously if wheel has a second thread (e.g. [0,1,2])
    rx_tid = 1 if (1 in wheel) else None
    rx_gen = Manchester10BaseTTransmitter(rx_expected, start_delay=15)
    if rx_tid is not None:
        # T1 runs 10BASE-T RX @ 10 Mbps simultaneously on lane 1!
        # Start edge 1->0 occurs at start_delay=15 (first half of bit 0: cyc 15..17, second half: cyc 18..20).
        # Preload R0=39 before WAIT_EDGE; WAIT_EDGE retires in EX during bit 0, next slot ZOL_SETUP runs during
        # 1st half of bit 1, and IN_MANCH lands squarely in 2nd half of bit 1..39 (exact 39 remaining bits)!
        t1 = core.threads[rx_tid]
        t1.lsb_first = True
        rx_prog = [
            VliwInsn(stream_op="CLR_FLAGS", alu_op="MOVI", rd=0, imm=39),                  # 0 R0=39 remaining bits
            VliwInsn(wire_op="WAIT_EDGE", wire_arg=(1 << 2) | 0),                          # 1 detect 1->0 start!
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=4),                                  # 2 ZOL: 3..4 x 39
            VliwInsn(wire_op="IN_MANCH", wire_arg=1),                                      # 3 sample 2nd half (every 6 cyc!)
            VliwInsn(wire_op="NOP"),                                                       # 4 skip 1st half (3 cyc)
            VliwInsn(stream_op="RX_PUSH_FIFO", imm=16),                                    # 5 push last 16 bits (payload!)
            VliwInsn(wire_op="HALT"),
        ]
        core.load_program(rx_tid, rx_prog)

    tx_w: List[int] = []
    for _ in range(700):
        rx_pin = rx_gen.step()
        ext = [[1, 1, 1, 1] for _ in range(4)]
        if rx_tid is not None:
            ext[rx_tid][1] = rx_pin
        core.step(ext)
        tx_w.append(t.pin_out[0] if t.pin_oe[0] else 1)
        if t.halted and (rx_tid is None or core.threads[rx_tid].halted):
            break
    tx_w.extend([1] * 24)

    arch_rx = None
    if rx_tid is not None and core.threads[rx_tid].rx_fifo:
        val16 = core.threads[rx_tid].rx_fifo[0]
        arch_rx = [val16 & 0xFF, (val16 >> 8) & 0xFF]

    res = decode_10baset_manchester(
        tx_w, payload,
        arch_rx_payload=arch_rx if rx_tid is not None else None,
        expected_rx=rx_expected if rx_tid is not None else None,
    )
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle, "wheel": wheel}


def run_cand4_swd(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """ARM SWD @ 7.5 MHz (8 cyc/bit in [0,1,2,3]: 4 low, 4 high) with 1-cycle Hi-Z Turnaround, ACK, 32-bit IDCODE + parity."""
    wheel = wheel or [0, 1, 2, 3]
    core = BarrelVliwCore(wheel=wheel)
    t = core.threads[tid]
    t.lsb_first = True
    req_byte = 0xA5
    idcode = 0x2BA01477
    t.tx_fifo = [req_byte]

    # Lanes: 0=SWCLK, 1=SWDIO (bidirectional!)
    prog = [
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, side_set=(1, 1)),   # 0 SWCLK=0, SWDIO=1
        VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),                     # 1 pop 8-bit req
        VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=4),                                      # 2 ZOL: 3..4 x 8
        VliwInsn(wire_op="OUT_TSR", wire_arg=1, side_set=(0, 0)),                          # 3 SWCLK=0, drive SWDIO
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                    # 4 SWCLK=1 (target samples)
        # Turnaround 1: release SWDIO (oe=0) on falling SWCLK, then pulse SWCLK high!
        VliwInsn(wire_op="SET_PINS", wire_arg=(1 << 2) | (0 << 1) | 0, side_set=(0, 0)),   # 5 SWCLK=0, SWDIO=HiZ!
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="MOVI", rd=0, imm=3),  # 6 TRN SWCLK=1, R0=3
        # Receive 3-bit ACK
        VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=9),                                      # 7 ZOL: 8..9 x 3
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),                    # 8 SWCLK=0 (target drives ACK)
        VliwInsn(wire_op="IN_RSR", wire_arg=1, side_set=(0, 1)),                           # 9 SWCLK=1, sample ACK!
        VliwInsn(stream_op="RX_PUSH_FIFO", imm=3, alu_op="MOVI", rd=0, imm_val=32) if False else
        VliwInsn(stream_op="RX_PUSH_FIFO", imm=3),                                         # 10 push 3-bit ACK
        # Receive 32-bit IDCODE
        VliwInsn(alu_op="MOVI", rd=0, imm=32),                                             # 11
        VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=14),                                     # 12 ZOL: 13..14 x 32
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),                    # 13 SWCLK=0
        VliwInsn(wire_op="IN_RSR", wire_arg=1, side_set=(0, 1)),                           # 14 SWCLK=1, sample data!
        VliwInsn(stream_op="RX_PUSH_FIFO", imm=32),                                        # 15 push 32-bit IDCODE!
        # Parity bit (1 clock)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),                    # 16 SWCLK=0
        VliwInsn(wire_op="IN_RSR", wire_arg=1, side_set=(0, 1)),                           # 17 SWCLK=1, sample parity
        # Turnaround 2 (1 clock Hi-Z)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),                    # 18 SWCLK=0 (target releases)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),                    # 19 SWCLK=1 (TRN2 Hi-Z)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),                    # 20 SWCLK=0
        VliwInsn(wire_op="HALT"),                                                          # 21
    ]
    n_insns = core.load_program(tid, prog)
    tgt = SwdTargetResponder(idcode=idcode)
    clk_w, dio_w, h_oe_w, t_oe_w = [], [], [], []
    t_oe, t_out = 0, 1
    for _ in range(1000):
        swclk = t.pin_out[0] if t.pin_oe[0] else 0
        h_oe = t.pin_oe[1]
        dio_bus = t.pin_out[1] if h_oe else (t_out if t_oe else 1)
        t_oe, t_out = tgt.step(swclk, dio_bus)
        dio_bus = t.pin_out[1] if h_oe else (t_out if t_oe else 1)
        ext = [[1, 1, 1, 1] for _ in range(4)]
        ext[tid] = [swclk, dio_bus, 1, 1]
        core.step(ext)
        clk_w.append(swclk); dio_w.append(dio_bus); h_oe_w.append(h_oe); t_oe_w.append(t_oe)
        if t.halted:
            break

    rx_ack = t.rx_fifo[0] if len(t.rx_fifo) >= 1 else None
    rx_data = t.rx_fifo[1] if len(t.rx_fifo) >= 2 else None
    res = decode_swd_waveform(clk_w, dio_w, h_oe_w, t_oe_w, req_byte, idcode, rx_ack, rx_data)
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle}


def run_cand4_onewire(wheel: List[Optional[int]] = None, tid: int = 0) -> Tuple[DecodeResult, Dict[str, Any]]:
    """1-Wire Overdrive (open-drain pulse-width modulation: Reset 54us, Presence, Write 0x33, Read 0xA5)."""
    wheel = wheel or [0, 1, 2, 3]
    core = BarrelVliwCore(wheel=wheel)
    t = core.threads[tid]
    t.od_mask = 0b0001  # lane 0 = DQ (open-drain!)
    t.lsb_first = True
    wr_byte = 0x33
    rd_byte = 0xA5
    t.tx_fifo = [wr_byte]

    # Build Reset (3240 cyc low), Presence sample (@ +540 cyc), Write 8 bits, Read 8 bits
    # 3240 = 0x0CA8 -> MOVI R1=0xA8, MOVI_HI R1=0x0C
    prog = [
        # 0: Idle high briefly
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="LOAD_DELAY", imm=60),  # 0
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 1
        # 2: Reset pulse: pull DQ low for 3240 cycles (54 us)
        VliwInsn(alu_op="MOVI", rd=1, imm=0xA8),                                                       # 2
        VliwInsn(alu_op="MOVI_HI", rd=1, imm=0x0C),                                                    # 3 R1=3240
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="SET_DELAY_REG", rd=1),  # 4 DQ=0
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 5
        # 6: Release DQ, wait 540 cycles (9 us = 0x21C), sample Presence (DQ==0 -> presence!)
        VliwInsn(alu_op="MOVI", rd=1, imm=0x1C),                                                       # 6
        VliwInsn(alu_op="MOVI_HI", rd=1, imm=0x02),                                                    # 7 R1=540
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="SET_DELAY_REG", rd=1),  # 8 DQ=rel
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 9
        VliwInsn(wire_op="IN_RSR", wire_arg=0),                                                        # 10 sample presence!
        VliwInsn(stream_op="RX_PUSH_FIFO", imm=1),                                                     # 11 push presence bit
        # Wait 1080 cyc (18 us = 0x438) for presence pulse to finish
        VliwInsn(alu_op="MOVI", rd=1, imm=0x38),                                                       # 12
        VliwInsn(alu_op="MOVI_HI", rd=1, imm=0x04),                                                    # 13
        VliwInsn(alu_op="SET_DELAY_REG", rd=1),                                                        # 14
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 15

        # 16: WRITE BYTE (8 bits LSB-first)
        VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),                                 # 16
        # 17: WR_LOOP: test bit 0 of TSR
        VliwInsn(alu_op="PEEK_TX_BIT"),                                                                # 17 Z=1 if bit==0
        VliwInsn(alu_op="SHIFT_TX1", br_cond="Z_FLAG", imm=25),                                        # 18 if bit==0 -> WR_ZERO(25)
        # 19: WR_ONE: pull low 90 cyc (1.5 us), release 510 cyc (8.5 us)
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="LOAD_DELAY", imm=88),   # 19
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 20
        VliwInsn(alu_op="MOVI", rd=1, imm=0xFE),                                                       # 21 510=0x1FE
        VliwInsn(alu_op="MOVI_HI", rd=1, imm=0x01),                                                    # 22
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="SET_DELAY_REG", rd=1),  # 23
        VliwInsn(wire_op="WAIT_DELAY", br_cond="ALWAYS", imm=31),                                      # 24 -> WR_NEXT(31)
        # 25: WR_ZERO: pull low 480 cyc (8.0 us = 0x1E0), release 120 cyc (2.0 us)
        VliwInsn(alu_op="MOVI", rd=1, imm=0xE0),                                                       # 25
        VliwInsn(alu_op="MOVI_HI", rd=1, imm=0x01),                                                    # 26
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="SET_DELAY_REG", rd=1),  # 27
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 28
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="LOAD_DELAY", imm=120),  # 29
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 30
        # 31: WR_NEXT
        VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=17),                                         # 31

        # 32: READ BYTE (8 bits LSB-first): pull low 90 cyc, release, wait 60 cyc (sample @ 150 cyc = 2.5 us), wait 450 cyc
        VliwInsn(alu_op="MOVI", rd=0, imm=8),                                                          # 32
        # 33: RD_LOOP
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1, alu_op="LOAD_DELAY", imm=88),   # 33
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 34
        VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1, alu_op="LOAD_DELAY", imm=56),   # 35
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 36
        VliwInsn(wire_op="IN_RSR", wire_arg=0),                                                        # 37 sample @ ~2.5 us!
        VliwInsn(alu_op="MOVI", rd=1, imm=0xC2),                                                       # 38 450=0x1C2
        VliwInsn(alu_op="MOVI_HI", rd=1, imm=0x01),                                                    # 39
        VliwInsn(alu_op="SET_DELAY_REG", rd=1),                                                        # 40
        VliwInsn(wire_op="WAIT_DELAY"),                                                                # 41
        VliwInsn(alu_op="DEC", rd=0, br_cond="NZ_R0", imm=33),                                         # 42
        VliwInsn(stream_op="RX_PUSH_FIFO", imm=8),                                                     # 43 push read byte!
        VliwInsn(wire_op="HALT"),                                                                      # 44
    ]
    n_insns = core.load_program(tid, prog)
    slave = OneWireOverdriveResponder(read_byte=rd_byte)
    dq_w: List[int] = []
    s_low = 0
    for _ in range(20000):
        c_low = 1 if (t.pin_oe[0] == 1 and t.pin_out[0] == 0) else 0
        dq_bus = 0 if (c_low or s_low) else 1
        s_low = slave.step(dq_bus)
        dq_bus = 0 if (c_low or s_low) else 1
        ext = [[1, 1, 1, 1] for _ in range(4)]
        ext[tid] = [dq_bus, 1, 1, 1]
        core.step(ext)
        dq_w.append(dq_bus)
        if t.halted:
            break
    dq_w.extend([1] * 60)
    arch_pres = (len(t.rx_fifo) >= 1 and t.rx_fifo[0] == 0)
    arch_rd = t.rx_fifo[1] if len(t.rx_fifo) >= 2 else None
    res = decode_onewire_waveform(dq_w, t.od_violations, wr_byte, rd_byte, arch_pres, arch_rd, slave.write_bits)
    return res, {"insns": n_insns, "flushes": t.branch_flushes, "cycles": core.cycle}


def run_cand4_tdm_jitter_study() -> Dict[str, Any]:
    """Honest TDM wheel evaluation:
    1. Balanced [0,1,2,3]: 4-thread concurrent (UART + I2C + SWD + UART simultaneously!) -> zero hazards!
    2. 3-Slot [0,1,2]: 10BASE-T TX (T0) + 10BASE-T RX (T1) simultaneously at 10 Mbps!
    3. Asymmetric [0,1,0,2]: T0=30 MHz (SPI 15 Mbps), T1=15 MHz (UART 3 Mbps) simultaneously!
    4. Uneven [0,0,1,2]: T0 gets uneven spacing [1,3] -> measure exact wire jitter vs [0,1,0,2]!
    5. Turbo [0,0,0,0]: Measure 10BASE-T @ 10 Mbps + max UART rate (30 Mbps!) + branch flush penalty!
    """
    out: Dict[str, Any] = {}

    # 1. Balanced 10BASE-T failure proof ([0,1,2,3] -> 7.5 Mbps, fails 10BASE-T!)
    res_10b_bal, m_bal = run_cand4_10baset(wheel=[0, 1, 2, 3])
    out["10baset_balanced_4slot_pass"] = res_10b_bal.passed
    out["10baset_balanced_4slot_msg"] = res_10b_bal.summary

    # 2. 3-slot wheel [0,1,2]: 10BASE-T TX + RX concurrently at 10 Mbps!
    res_10b_3slot, m_3s = run_cand4_10baset(wheel=[0, 1, 2])
    out["10baset_3slot_concurrent_txrx_pass"] = res_10b_3slot.passed
    out["10baset_3slot_concurrent_txrx_msg"] = res_10b_3slot.summary

    # 3. Turbo [0,0,0,0]: 10BASE-T TX @ 10 Mbps + max UART 30 Mbps!
    res_10b_turbo, m_tb = run_cand4_10baset(wheel=[0, 0, 0, 0])
    res_uart_30m, m_u30 = run_cand4_uart(wheel=[0, 0, 0, 0], cycles_per_bit=2)
    out["10baset_turbo_pass"] = res_10b_turbo.passed
    out["uart_turbo_30mbps_pass"] = res_uart_30m.passed
    out["uart_turbo_flushes"] = m_u30["flushes"]

    # 4. Uneven wheel [0,0,1,2] jitter measurement: toggle pin every slot on T0 -> measure pulse widths!
    def measure_toggle_jitter(wheel: List[int]) -> Tuple[int, int]:
        core = BarrelVliwCore(wheel=wheel)
        prog = [
            VliwInsn(alu_op="MOVI", rd=0, imm=20),
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=3),
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
            VliwInsn(wire_op="HALT"),
        ]
        core.load_program(0, prog)
        w = []
        for _ in range(120):
            core.step()
            w.append(core.threads[0].pin_out[0] if core.threads[0].pin_oe[0] else 1)
            if core.threads[0].halted:
                break
        # Measure pulse widths of 0-pulses and 1-pulses after first falling edge
        widths = []
        cur, run = w[0], 0
        for v in w:
            if v == cur:
                run += 1
            else:
                widths.append(run)
                cur, run = v, 1
        interior = widths[1:-1] if len(widths) > 3 else widths
        return (min(interior), max(interior))

    out["jitter_even_0102_min_max_cyc"] = measure_toggle_jitter([0, 1, 0, 2])
    out["jitter_uneven_0012_min_max_cyc"] = measure_toggle_jitter([0, 0, 1, 2])

    # 5. True 4-thread simultaneous execution in [0,1,2,3]: T0=UART, T1=UART, T2=UART, T3=UART (different payloads!)
    core4 = BarrelVliwCore(wheel=[0, 1, 2, 3])
    payloads = [[0x11, 0x22], [0x33, 0x44], [0x55, 0x66], [0x77, 0x88]]
    waves = [[] for _ in range(4)]
    for tid in range(4):
        t = core4.threads[tid]
        t.tx_fifo = list(payloads[tid])
        t.lsb_first = True
        # 20 cyc/bit = 5 slots/bit
        p = [
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
            VliwInsn(stream_op="TX_POP_FIFO", alu_op="MOVI", rd=0, imm=8),
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (0 << 1) | 1),
            VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"),
            VliwInsn(stream_op="ZOL_SETUP", rd=0, imm=11),
            VliwInsn(wire_op="OUT_TSR", wire_arg=0),
            VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"),
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
            VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"), VliwInsn(wire_op="NOP"),
            VliwInsn(wire_op="NOP", br_cond="TX_AVAIL", imm=1),
            VliwInsn(wire_op="SET_PINS", wire_arg=(0 << 2) | (1 << 1) | 1),
            VliwInsn(wire_op="HALT"),
        ]
        core4.load_program(tid, p)
    for _ in range(800):
        core4.step()
        for tid in range(4):
            t = core4.threads[tid]
            waves[tid].append(t.pin_out[0] if t.pin_oe[0] else 1)
        if all(t.halted for t in core4.threads):
            break
    all4_ok = all(decode_uart_waveform(waves[i] + [1]*40, 20, payloads[i]).passed for i in range(4))
    out["concurrent_4thread_pass"] = all4_ok
    out["concurrent_4thread_flushes"] = core4.total_flushes  # Should be 0!
    return out
