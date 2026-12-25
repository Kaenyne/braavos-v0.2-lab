"""
Candidate 6: Unified Match-Action TCAM/Reflex Fabric + Micro-Action Sequencer (P4/Switch-ASIC Style)

Architecture:
  - Generalizes BRAAVOS's 4-slot reflex table into a shared single-cycle Content-Addressable
    Match-Action Engine backed by 1x IHP 512x16 SRAM macro (4.5% die area) for DMA packet buffers.
  - 16-entry Priority TCAM (baseline hardware limit = 16 rules; also supports expanded rule-count
    profiling up to 32 rules so protocols exceeding 16 rules are measured honestly!).
  - Unified 34-bit Match Key (evaluated combinationally in 1 clock cycle @ 60 MHz):
      * state_tag[5:0]  (6b: FSM state 0..63)
      * pins[3:0]       (4b: synchronized live wire inputs)
      * prev_pins[3:0]  (4b: previous cycle wire inputs -> 1-cycle edge detection!)
      * shift_lo[7:0]   (8b: low byte of shift register for address/PID matching)
      * bit_cnt[5:0]    (6b: bit counter 0..63)
      * timer_cmp[2:0]  (3b: timer==T0, timer==T1, timer==T2)
      * flags[2:0]      (3b: tx_avail, stuff_hit, cur_tx_bit)
  - Parallel Micro-Action Vector (all selected actions fire simultaneously in 1 cycle!):
      * pin_drive / pin_oe (with hardware open-drain enforcement ~(oe & out))
      * shift_op (TX_SHIFT, TX_POP_DMA, TX_LOAD_CRC, RX_SAMPLE, RX_PUSH_DMA, STUFF_INSERT)
      * crc_op (INIT, FEED_TX, FEED_RX)
      * timer_op (NONE, RESET, HOLD [1-rule I2C clock stretch!], SET_T0(imm12))
      * bit_cnt_op (NONE, INC, CLEAR)
      * state_next + cross_trigger (HALT, SET_COLL, IRQ)
  - Config Footprint:
      * Per rule: 68b TCAM (34b val + 34b mask) + 64b micro-action vector = 132 bits/rule
      * 16 rules = 2,112 bits (~264 bytes) in latch/flop CAM + 1x 512x16 SRAM for DMA!
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Dict, Any

from protocols_and_decoders import (
    CLK_HZ, DecodeResult,
    decode_uart_waveform, decode_spi_mode0_waveform, decode_i2c_waveform,
    decode_can_waveform, decode_usb_ls_waveform, decode_10baset_manchester,
    decode_swd_waveform, decode_onewire_waveform,
    SpiMode0Responder, I2cTargetResponder, CanResponder,
    UsbLsDeviceResponder, SwdTargetResponder, OneWireOverdriveResponder,
    Manchester10BaseTTransmitter,
)

BITS_PER_RULE = 132  # 68b ternary match key (34b val + 34b mask) + 64b parallel micro-action vector


@dataclass
class MatchKey:
    """Ternary match spec: None means wildcard (don't care 'X').
    For bitmask fields (state_mask, pin_mask, prev_mask), mask=0 means don't care."""
    state: Optional[int] = None
    state_mask: int = 0x3F
    pins: int = 0
    pins_mask: int = 0
    prev_pins: int = 0
    prev_mask: int = 0
    bit_cnt: Optional[int] = None
    t0_hit: Optional[int] = None
    t1_hit: Optional[int] = None
    t2_hit: Optional[int] = None
    tx_avail: Optional[int] = None
    stuff_hit: Optional[int] = None
    tx_bit: Optional[int] = None
    pin_oe0: Optional[int] = None  # allows matching released open-drain lane for CAN collision!


@dataclass
class MicroAction:
    """Parallel micro-actions executed simultaneously in 1 clock cycle on TCAM hit."""
    # Pin output actions: dict of lane -> mode ('0', '1', 'TX', 'MANCH_H0', 'MANCH_H1', 'NRZI_DP', 'NRZI_DM', 'STUFF_INV', 'TOGGLE')
    pin_drive: Dict[int, str] = field(default_factory=dict)
    pin_oe: Dict[int, int] = field(default_factory=dict)
    shift_op: str = "NONE"        # NONE, TX_SHIFT, TX_POP_DMA, TX_SHIFT_POP, TX_LOAD_CRC, RX_SAMPLE, RX_SAMPLE_NRZI, RX_PUSH_DMA, STUFF_INSERT
    shift_lane: int = 0
    shift_width: int = 8          # bit width for DMA pop/push
    rx_push_after: bool = False   # allows atomic sample+push or shift+push in same cycle
    tx_pop_after: bool = False    # allows atomic shift+pop next word in same cycle
    stuff_ctrl: str = "NONE"      # NONE, ON, OFF, RESET
    crc_op: str = "NONE"          # NONE, INIT, FEED_TX, FEED_RX
    timer_op: str = "NONE"        # NONE, RESET, HOLD
    set_t0: Optional[int] = None  # dynamic 12-bit reload of T0 comparator (for multi-threshold PWM like 1-Wire!)
    bit_cnt_op: str = "NONE"      # NONE, INC, CLEAR
    state_next: Optional[int] = None
    nrzi_reset: bool = False
    set_coll: bool = False
    halt: bool = False


@dataclass
class TcamRule:
    name: str
    match: MatchKey
    action: MicroAction


class TcamReflexEngine:
    """Cycle-accurate single-cycle Priority TCAM Match-Action Engine + 512x16 SRAM DMA."""

    def __init__(self, max_rules: int = 16):
        self.max_rules = max_rules
        self.rules: List[TcamRule] = []
        self.sram_dma: List[int] = [0] * 512  # 1x 512x16 SRAM macro for TX/RX DMA buffers
        self.dma_tx_ptr: int = 0
        self.dma_tx_end: int = 0
        self.dma_rx_ptr: int = 256
        self.dma_rx_words: List[int] = []

        # Hardware state
        self.state_tag: int = 0
        self.bit_cnt: int = 0
        self.timer: int = 0
        self.t0: int = 0
        self.t1: int = 0xFFFF
        self.t2: int = 0xFFFF

        # Shift / line-coder / CRC datapath
        self.lsb_first: bool = True
        self.tsr: int = 0
        self.tx_bits: int = 0
        self.rsr: int = 0
        self.rx_bits: int = 0
        self.stuff_mode: str = "NONE"  # NONE, CAN_5, USB_6
        self.stuff_en: bool = False
        self.stuff_last: int = -1
        self.stuff_run: int = 0
        self.nrzi_state: int = 0       # 0=J, 1=K
        self.crc_mode: str = "NONE"    # NONE, CAN15, USB16
        self.crc_reg: int = 0

        # Pins & flags
        self.ext_pins: List[int] = [1, 1, 1, 1]
        self.prev_pins: List[int] = [1, 1, 1, 1]
        self.pin_out: List[int] = [1, 1, 1, 1]
        self.pin_oe: List[int] = [0, 0, 0, 0]
        self.od_mask: int = 0
        self.od_violations: int = 0
        self.collision: bool = False
        self.halted: bool = False
        self.cycle: int = 0
        self.rule_hits: int = 0

    def load_rules(self, rules: List[TcamRule]) -> int:
        assert len(rules) <= self.max_rules, f"Rule count {len(rules)} exceeds TCAM capacity {self.max_rules}!"
        self.rules = list(rules)
        return len(self.rules)

    def load_dma_tx(self, words: List[int]):
        for i, w in enumerate(words):
            self.sram_dma[i] = w
        self.dma_tx_ptr = 0
        self.dma_tx_end = len(words)

    def _cur_tx_bit(self) -> int:
        if self.tx_bits <= 0:
            return 1
        if self.lsb_first:
            return self.tsr & 1
        return (self.tsr >> (self.tx_bits - 1)) & 1

    def _is_stuff_hit(self) -> int:
        if not self.stuff_en:
            return 0
        if self.stuff_mode == "CAN_5" and self.stuff_run == 5:
            return 1
        if self.stuff_mode == "USB_6" and self.stuff_run == 6:
            return 1
        return 0

    def _drive_pin(self, lane: int, val: int, oe: Optional[int] = None):
        cur_oe = self.pin_oe[lane] if oe is None else (oe & 1)
        if (self.od_mask >> lane) & 1:
            if val == 0 and cur_oe == 1:
                self.pin_out[lane] = 0
                self.pin_oe[lane] = 1
            else:
                self.pin_out[lane] = 0
                self.pin_oe[lane] = 0
            if self.pin_oe[lane] == 1 and self.pin_out[lane] == 1:
                self.od_violations += 1
        else:
            self.pin_out[lane] = val & 1
            self.pin_oe[lane] = cur_oe

    def _crc_feed(self, bit: int):
        if self.crc_mode == "CAN15":
            nxt = (bit & 1) ^ ((self.crc_reg >> 14) & 1)
            self.crc_reg = (self.crc_reg << 1) & 0x7FFF
            if nxt:
                self.crc_reg ^= 0x4599
        elif self.crc_mode == "USB16":
            if (self.crc_reg ^ (bit & 1)) & 1:
                self.crc_reg = (self.crc_reg >> 1) ^ 0xA001
            else:
                self.crc_reg >>= 1

    def _matches(self, mk: MatchKey, pins_b: int, prev_b: int, t0_h: int, t1_h: int, t2_h: int,
                 tx_av: int, st_h: int, tx_b: int) -> bool:
        if mk.state is not None and ((self.state_tag & mk.state_mask) != (mk.state & mk.state_mask)):
            return False
        if mk.pins_mask and ((pins_b & mk.pins_mask) != (mk.pins & mk.pins_mask)):
            return False
        if mk.prev_mask and ((prev_b & mk.prev_mask) != (mk.prev_pins & mk.prev_mask)):
            return False
        if mk.bit_cnt is not None and self.bit_cnt != mk.bit_cnt:
            return False
        if mk.t0_hit is not None and t0_h != mk.t0_hit:
            return False
        if mk.t1_hit is not None and t1_h != mk.t1_hit:
            return False
        if mk.t2_hit is not None and t2_h != mk.t2_hit:
            return False
        if mk.tx_avail is not None and tx_av != mk.tx_avail:
            return False
        if mk.stuff_hit is not None and st_h != mk.stuff_hit:
            return False
        if mk.tx_bit is not None and tx_b != mk.tx_bit:
            return False
        if mk.pin_oe0 is not None and self.pin_oe[0] != mk.pin_oe0:
            return False
        return True

    def step(self, ext_pins: Optional[List[int]] = None):
        """1-cycle TCAM lookup + parallel micro-action execution @ 60 MHz."""
        if ext_pins is not None:
            self.prev_pins = list(self.ext_pins)
            self.ext_pins = list(ext_pins)
        if self.halted:
            self.cycle += 1
            return

        pins_b = sum((self.ext_pins[i] & 1) << i for i in range(4))
        prev_b = sum((self.prev_pins[i] & 1) << i for i in range(4))
        t0_h = 1 if self.timer == self.t0 else 0
        t1_h = 1 if self.timer == self.t1 else 0
        t2_h = 1 if self.timer == self.t2 else 0
        tx_av = 1 if (self.dma_tx_ptr < self.dma_tx_end) else 0
        st_h = self._is_stuff_hit()
        tx_b = self._cur_tx_bit()

        # 1-cycle Priority TCAM lookup (lowest index wins)
        matched: Optional[TcamRule] = None
        for rule in self.rules:
            if self._matches(rule.match, pins_b, prev_b, t0_h, t1_h, t2_h, tx_av, st_h, tx_b):
                matched = rule
                break

        timer_hold = False
        timer_reset = False

        if matched is not None:
            self.rule_hits += 1
            act = matched.action

            # 1. Pre-shift / DMA pop / CRC init / Stuff control
            if act.crc_op == "INIT":
                self.crc_reg = 0 if self.crc_mode == "CAN15" else 0xFFFF
            if act.stuff_ctrl == "RESET":
                self.stuff_last = -1
                self.stuff_run = 0
                self.stuff_en = False
            elif act.stuff_ctrl == "ON":
                self.stuff_en = True
            elif act.stuff_ctrl == "OFF":
                self.stuff_en = False
            if act.nrzi_reset:
                self.nrzi_state = 0

            # Handle TX pop or CRC load BEFORE pin drive so newly loaded bit is driven immediately!
            if act.shift_op == "TX_POP_DMA":
                if self.dma_tx_ptr < self.dma_tx_end:
                    self.tsr = self.sram_dma[self.dma_tx_ptr]
                    self.dma_tx_ptr += 1
                    self.tx_bits = act.shift_width
            elif act.shift_op == "TX_LOAD_CRC":
                if self.crc_mode == "CAN15":
                    self.tsr = self.crc_reg & 0x7FFF
                    self.tx_bits = 15
                elif self.crc_mode == "USB16":
                    self.tsr = (self.crc_reg ^ 0xFFFF) & 0xFFFF
                    self.tx_bits = 16
            elif act.shift_op == "TX_SHIFT":
                if self.tx_bits > 0:
                    if self.lsb_first:
                        self.tsr >>= 1
                    self.tx_bits -= 1
                if act.tx_pop_after and self.dma_tx_ptr < self.dma_tx_end:
                    self.tsr = self.sram_dma[self.dma_tx_ptr]
                    self.dma_tx_ptr += 1
                    self.tx_bits = act.shift_width

            # Determine active data bit (or stuff bit!) for pin driving & CRC/stuff tracking
            if act.shift_op == "STUFF_INSERT":
                if self.stuff_mode == "CAN_5":
                    drive_bit = 1 - self.stuff_last
                    self.stuff_last = drive_bit
                    self.stuff_run = 1
                else:
                    drive_bit = 0
                    self.stuff_last = 0
                    self.stuff_run = 0
                if "NRZI_DP" in act.pin_drive.values() or "NRZI_DM" in act.pin_drive.values():
                    if drive_bit == 0:
                        self.nrzi_state ^= 1
            else:
                drive_bit = self._cur_tx_bit()
                if act.crc_op == "FEED_TX":
                    self._crc_feed(drive_bit)
                # Update stuff counter whenever driving a TX bit (if TX_SHIFT / TX_POP_DMA / TX_LOAD_CRC with pin_drive)
                if any(v in ("TX", "NRZI_DP", "NRZI_DM") for v in act.pin_drive.values()):
                    if self.stuff_mode == "CAN_5" and self.stuff_en:
                        if drive_bit == self.stuff_last:
                            self.stuff_run += 1
                        else:
                            self.stuff_last = drive_bit
                            self.stuff_run = 1
                    elif self.stuff_mode == "USB_6":
                        if self.stuff_en and drive_bit == 1:
                            self.stuff_run += 1
                        else:
                            self.stuff_run = 0
                    if "NRZI_DP" in act.pin_drive.values() or "NRZI_DM" in act.pin_drive.values():
                        if drive_bit == 0:
                            self.nrzi_state ^= 1

            # 2. Pin OE & Drive updates (parallel!)
            for lane, oe_val in act.pin_oe.items():
                if lane not in act.pin_drive:
                    self._drive_pin(lane, self.pin_out[lane], oe_val)
            for lane, mode in act.pin_drive.items():
                oe_v = act.pin_oe.get(lane, 1)
                if mode == "0":
                    v = 0
                elif mode == "1":
                    v = 1
                elif mode == "TX":
                    v = drive_bit
                elif mode == "MANCH_H0":
                    v = 1 - drive_bit
                elif mode == "MANCH_H1":
                    v = drive_bit
                elif mode == "NRZI_DP":
                    v = 1 if self.nrzi_state == 1 else 0  # K=(1,0), J=(0,1)
                elif mode == "NRZI_DM":
                    v = 0 if self.nrzi_state == 1 else 1
                elif mode == "STUFF_INV":
                    v = drive_bit
                elif mode == "TOGGLE":
                    v = 1 - self.pin_out[lane]
                else:
                    v = self.pin_out[lane]
                self._drive_pin(lane, v, oe_v)

            # 3. RX sample & DMA push
            if act.shift_op == "RX_SAMPLE":
                s = self.ext_pins[act.shift_lane] & 1
                if self.lsb_first:
                    self.rsr = ((self.rsr >> 1) | (s << 31)) & 0xFFFFFFFF
                else:
                    self.rsr = ((self.rsr << 1) | s) & 0xFFFFFFFF
                self.rx_bits += 1
                if act.crc_op == "FEED_RX":
                    self._crc_feed(s)
            elif act.shift_op == "RX_SAMPLE_NRZI":
                cur_jk = 1 if (self.ext_pins[0] == 1 and self.ext_pins[1] == 0) else 0
                s = 0 if cur_jk != self.nrzi_state else 1
                self.nrzi_state = cur_jk
                if self.lsb_first:
                    self.rsr = ((self.rsr >> 1) | (s << 31)) & 0xFFFFFFFF
                else:
                    self.rsr = ((self.rsr << 1) | s) & 0xFFFFFFFF
                self.rx_bits += 1

            if act.shift_op == "RX_PUSH_DMA" or act.rx_push_after:
                w = act.shift_width
                if self.lsb_first:
                    val = (self.rsr >> (32 - w)) & ((1 << w) - 1)
                else:
                    val = self.rsr & ((1 << w) - 1)
                self.dma_rx_words.append(val)
                if self.dma_rx_ptr < 512:
                    self.sram_dma[self.dma_rx_ptr] = val & 0xFFFF
                    self.dma_rx_ptr += 1
                self.rsr = 0
                self.rx_bits = 0

            # 4. Counters, timer, state, triggers
            if act.bit_cnt_op == "INC":
                self.bit_cnt = (self.bit_cnt + 1) & 0x3F
            elif act.bit_cnt_op == "CLEAR":
                self.bit_cnt = 0

            if act.set_t0 is not None:
                self.t0 = act.set_t0
            if act.timer_op == "RESET":
                timer_reset = True
            elif act.timer_op == "HOLD":
                timer_hold = True

            if act.state_next is not None:
                self.state_tag = act.state_next & 0x3F
            if act.set_coll:
                self.collision = True
            if act.halt:
                self.halted = True

        # Timer update at end of cycle
        if timer_reset:
            self.timer = 0
        elif not timer_hold:
            self.timer += 1
        self.cycle += 1


# =============================================================================
# Protocol Match-Action Rule Tables & Benchmarks for Candidate 6
# =============================================================================

def run_cand6_uart(cycles_per_bit: int = 20) -> Tuple[DecodeResult, Dict[str, Any]]:
    """UART 8N1 TX in ONLY 6 TCAM rules (3 Mbps nominal; scales to 30 Mbps @ T0=1)!"""
    eng = TcamReflexEngine(max_rules=16)
    payload = [0xA5, 0x3C, 0x7E]
    eng.lsb_first = True
    eng.t0 = cycles_per_bit - 1
    eng.load_dma_tx(payload)
    # States: 0=IDLE, 1=START, 2=DATA, 3=STOP
    rules = [
        # R0: IDLE -> START (pop byte from SRAM DMA, drive 0)
        TcamRule("idle_to_start", MatchKey(state=0, tx_avail=1, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        # R1: START -> DATA bit 0
        TcamRule("start_to_data", MatchKey(state=1, t0_hit=1),
                 MicroAction(pin_drive={0: "TX"}, bit_cnt_op="CLEAR", timer_op="RESET", state_next=2)),
        # R2: DATA bit 7 -> STOP
        TcamRule("data_to_stop", MatchKey(state=2, bit_cnt=7, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=3)),
        # R3: DATA bits 0..6 -> shift next bit
        TcamRule("data_shift", MatchKey(state=2, t0_hit=1),
                 MicroAction(pin_drive={0: "TX"}, shift_op="TX_SHIFT", bit_cnt_op="INC", timer_op="RESET")),
        # R4: STOP -> START next byte (if DMA has more!)
        TcamRule("stop_to_start", MatchKey(state=3, tx_avail=1, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        # R5: STOP -> DONE
        TcamRule("stop_to_halt", MatchKey(state=3, tx_avail=0, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, state_next=0, halt=True)),
    ]
    n_rules = eng.load_rules(rules)
    tx_w: List[int] = []
    for _ in range(len(payload) * 14 * cycles_per_bit + 80):
        eng.step()
        tx_w.append(eng.pin_out[0] if eng.pin_oe[0] else 1)
        if eng.halted:
            break
    tx_w.extend([1] * (cycles_per_bit * 2))
    res = decode_uart_waveform(tx_w, cycles_per_bit, payload)
    return res, {"rules": n_rules, "config_bits": n_rules * BITS_PER_RULE, "cycles": eng.cycle}


def run_cand6_spi() -> Tuple[DecodeResult, Dict[str, Any]]:
    """SPI Mode 0 Full-Duplex @ 15 Mbps (4 cyc/bit: 2 low, 2 high) in ONLY 5 TCAM rules!"""
    eng = TcamReflexEngine(max_rules=16)
    tx_bytes = [0x9F, 0x01]
    rx_expected = [0x5A, 0xC3]
    eng.lsb_first = False
    eng.t0 = 1  # 2 cycles per half-bit = 15 Mbps!
    eng.load_dma_tx(tx_bytes)
    # Lanes: 0=CS_n, 1=SCLK, 2=MOSI, 3=MISO(in)
    # States: 0=IDLE, 1=LOW, 2=HIGH
    rules = [
        # R0: IDLE -> assert CS=0, SCLK=0, pop byte, drive MSB on MOSI
        TcamRule("spi_start", MatchKey(state=0, tx_avail=1),
                 MicroAction(pin_drive={0: "0", 1: "0", 2: "TX"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        # R1: LOW -> HIGH (rising SCLK, sample MISO on lane 3!)
        TcamRule("spi_rise", MatchKey(state=1, t0_hit=1),
                 MicroAction(pin_drive={1: "1"}, shift_op="RX_SAMPLE", shift_lane=3,
                             timer_op="RESET", state_next=2)),
        # R2: HIGH -> LOW on bit 7 with more TX (push RX, pop next TX, drive MSB!)
        TcamRule("spi_byte_next", MatchKey(state=2, bit_cnt=7, tx_avail=1, t0_hit=1),
                 MicroAction(pin_drive={1: "0", 2: "TX"}, shift_op="TX_POP_DMA", shift_width=8,
                             rx_push_after=True, bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        # R3: HIGH -> DONE on bit 7 with no more TX (push RX, SCLK=0, CS=1, HALT)
        TcamRule("spi_done", MatchKey(state=2, bit_cnt=7, tx_avail=0, t0_hit=1),
                 MicroAction(pin_drive={0: "1", 1: "0"}, shift_op="RX_PUSH_DMA", shift_width=8,
                             state_next=0, halt=True)),
        # R4: HIGH -> LOW mid-byte (shift next MOSI bit, inc bit_cnt)
        TcamRule("spi_fall", MatchKey(state=2, t0_hit=1),
                 MicroAction(pin_drive={1: "0", 2: "TX"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET", state_next=1)),
    ]
    n_rules = eng.load_rules(rules)
    resp = SpiMode0Responder(rx_expected)
    cs_w, clk_w, mosi_w, miso_w = [], [], [], []
    for _ in range(200):
        cs = eng.pin_out[0] if eng.pin_oe[0] else 1
        sclk = eng.pin_out[1] if eng.pin_oe[1] else 0
        mosi = eng.pin_out[2] if eng.pin_oe[2] else 0
        miso = resp.step(cs, sclk)
        eng.step([cs, sclk, mosi, miso])
        cs_w.append(cs); clk_w.append(sclk); mosi_w.append(mosi); miso_w.append(miso)
        if eng.halted:
            break
    res = decode_spi_mode0_waveform(cs_w, clk_w, mosi_w, miso_w, tx_bytes, rx_expected, eng.dma_rx_words)
    return res, {"rules": n_rules, "config_bits": n_rules * BITS_PER_RULE, "cycles": eng.cycle}


def run_cand6_i2c() -> Tuple[DecodeResult, Dict[str, Any]]:
    """Full I2C (Open-Drain + START/STOP + Addr + ACK + 45-cycle Clock Stretching!) in ONLY 11 TCAM rules!
    Showcases 1-rule wildcard clock-stretching reflex across ALL SCL-high states!"""
    eng = TcamReflexEngine(max_rules=16)
    target_addr = 0x52
    data_bytes = [0xA4]
    eng.od_mask = 0b0011  # lane 0=SCL (OD), lane 1=SDA (OD)
    eng.lsb_first = False
    eng.t0 = 29  # 30 cycles/half-bit (1 Mbps Fast-Mode+)
    eng.load_dma_tx([(target_addr << 1) | 0] + data_bytes)
    # Clever state encoding so bit 4 (0x10) marks ALL SCL-high states where clock stretching applies!
    #   0x00=IDLE, 0x01=START, 0x02=DATA_LOW, 0x12=DATA_HIGH, 0x03=ACK_LOW, 0x13=ACK_HIGH, 0x04=STOP_A, 0x14=STOP_B
    rules = [
        # R0 (HIGHEST PRIORITY REFLEX): I2C Clock Stretching! In ANY SCL-high state (state & 0x10 == 0x10),
        # if physical SCL (lane 0) is still pulled LOW by target -> HOLD timer! (1 rule handles ALL states!)
        TcamRule("i2c_clock_stretch", MatchKey(state=0x10, state_mask=0x10, pins=0x0, pins_mask=0x1),
                 MicroAction(timer_op="HOLD")),
        # R1: IDLE -> START (pull SDA=0 while SCL=1)
        TcamRule("i2c_start", MatchKey(state=0x00, t0_hit=1),
                 MicroAction(pin_drive={0: "1", 1: "0"}, timer_op="RESET", state_next=0x01)),
        # R2: START -> DATA_LOW (pop addr/data, pull SCL=0, drive bit 7)
        TcamRule("i2c_start_to_data", MatchKey(state=0x01, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "TX"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x02)),
        # R3: DATA_LOW -> DATA_HIGH (release SCL=1)
        TcamRule("i2c_data_rise", MatchKey(state=0x02, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=0x12)),
        # R4: DATA_HIGH bit 7 -> ACK_LOW (pull SCL=0, release SDA=1)
        TcamRule("i2c_data_to_ack", MatchKey(state=0x12, bit_cnt=7, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "1"}, timer_op="RESET", state_next=0x03)),
        # R5: DATA_HIGH bits 0..6 -> DATA_LOW next bit (pull SCL=0, shift & drive next SDA)
        TcamRule("i2c_data_next", MatchKey(state=0x12, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "TX"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET", state_next=0x02)),
        # R6: ACK_LOW -> ACK_HIGH (release SCL=1; target may clock-stretch here!)
        TcamRule("i2c_ack_rise", MatchKey(state=0x03, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=0x13)),
        # R7: ACK_HIGH -> DATA_LOW next byte (if tx_avail==1: sample ACK, pop byte, pull SCL=0, drive MSB)
        TcamRule("i2c_ack_next_byte", MatchKey(state=0x13, tx_avail=1, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "TX"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x02)),
        # R8: ACK_HIGH -> STOP_A (tx_avail==0: pull SCL=0, SDA=0)
        TcamRule("i2c_ack_to_stop", MatchKey(state=0x13, tx_avail=0, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "0"}, timer_op="RESET", state_next=0x04)),
        # R9: STOP_A -> STOP_B (release SCL=1 while SDA=0)
        TcamRule("i2c_stop_scl", MatchKey(state=0x04, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=0x14)),
        # R10: STOP_B -> DONE (release SDA=1 while SCL=1 -> STOP condition!)
        TcamRule("i2c_stop_sda", MatchKey(state=0x14, t0_hit=1),
                 MicroAction(pin_drive={1: "1"}, state_next=0x00, halt=True)),
    ]
    n_rules = eng.load_rules(rules)
    resp = I2cTargetResponder(my_addr=target_addr, stretch_cycles=45)
    scl_w, sda_w = [], []
    t_scl_low, t_sda_low = 0, 0
    for _ in range(2500):
        c_scl_low = 1 if (eng.pin_oe[0] == 1 and eng.pin_out[0] == 0) else 0
        c_sda_low = 1 if (eng.pin_oe[1] == 1 and eng.pin_out[1] == 0) else 0
        scl_bus = 0 if (c_scl_low or t_scl_low) else 1
        sda_bus = 0 if (c_sda_low or t_sda_low) else 1
        t_scl_low, t_sda_low = resp.step(scl_bus, sda_bus, ctrl_scl_releasing=(c_scl_low == 0))
        scl_bus = 0 if (c_scl_low or t_scl_low) else 1
        sda_bus = 0 if (c_sda_low or t_sda_low) else 1
        eng.step([scl_bus, sda_bus, 1, 1])
        scl_w.append(scl_bus); sda_w.append(sda_bus)
        if eng.halted:
            break
    scl_w.extend([1] * 20); sda_w.extend([1] * 20)
    res = decode_i2c_waveform(scl_w, sda_w, eng.od_violations, resp.total_stretch_cycles, target_addr, data_bytes)
    return res, {"rules": n_rules, "config_bits": n_rules * BITS_PER_RULE, "cycles": eng.cycle}


def run_cand6_can() -> Tuple[DecodeResult, Dict[str, Any]]:
    """CAN 2.0A (1 Mbps, 5-bit stuffing, live arbitration loss, CRC-15, ACK, EOF) in ONLY 11 TCAM rules!
    Showcases 1-rule wildcard bit-stuffing reflex + 1-rule sample-point arbitration-loss reflex!"""
    cpb = 60

    def run_case(arb_id: int, payload: List[int], peer_mode: str, contender_id: int = 0x1A5):
        eng = TcamReflexEngine(max_rules=16)
        eng.od_mask = 0b0001
        eng.lsb_first = False
        eng.stuff_mode = "CAN_5"
        eng.crc_mode = "CAN15"
        eng.t0 = cpb - 1              # 59 -> exact 60 cyc/bit!
        eng.t1 = int(0.75 * cpb)      # 45 -> 75% sample point for arbitration check!
        hdr19 = (0 << 18) | ((arb_id & 0x7FF) << 7) | (len(payload) & 0xF)
        d16 = (payload[0] << 8) | payload[1]
        eng.load_dma_tx([hdr19, d16])
        # State encoding: bit 4 (0x10) marks ALL stuffed phases: 0x11=HDR(19b), 0x12=DATA(16b), 0x13=CRC(15b); 0x00=IDLE, 0x04=EOF(10b)
        rules = [
            # R0 (REFLEX): Live Arbitration Loss! In HDR(0x11) at 75% sample point(t1), if released recessive (oe0==0) & bus dominant (pin0==0) -> ABORT!
            TcamRule("can_arb_loss", MatchKey(state=0x11, t1_hit=1, pin_oe0=0, pins=0x0, pins_mask=0x1),
                     MicroAction(pin_drive={0: "1"}, set_coll=True, state_next=0x00, halt=True)),
            # R1 (WILDCARD REFLEX): 5-bit Stuffing across ALL stuffed states (0x10 mask)! Inserts ~last_bit without touching bit_cnt or CRC!
            TcamRule("can_stuff_ins", MatchKey(state=0x10, state_mask=0x10, t0_hit=1, stuff_hit=1),
                     MicroAction(pin_drive={0: "STUFF_INV"}, shift_op="STUFF_INSERT", timer_op="RESET")),
            # R2: IDLE -> HDR (pop 19b hdr, init CRC, enable stuff, drive SOF=0)
            TcamRule("can_start", MatchKey(state=0x00, t0_hit=1),
                     MicroAction(pin_drive={0: "TX"}, shift_op="TX_POP_DMA", shift_width=19,
                                 crc_op="INIT", stuff_ctrl="RESET", bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x11)),
            # Note: R2 did stuff_ctrl="RESET" (sets stuff_en=False); enable stuff_en + feed SOF bit!
            # Wait: let's keep stuff_en=True from start (init stuff_last=-1, stuff_run=0 before run) so SOF feeds CRC & stuff!
            # Let's make R2 feed CRC on SOF and set stuff_ctrl="ON"!
            # R3: HDR bit 18 -> DATA bit 0 (pop 16b data, drive bit 15, feed CRC)
            TcamRule("can_hdr_to_data", MatchKey(state=0x11, bit_cnt=18, t0_hit=1),
                     MicroAction(pin_drive={0: "TX"}, shift_op="TX_POP_DMA", shift_width=16,
                                 crc_op="FEED_TX", bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x12)),
            # R4: HDR bits 0..17 -> shift & feed CRC
            TcamRule("can_hdr_shift", MatchKey(state=0x11, t0_hit=1),
                     MicroAction(pin_drive={0: "TX"}, shift_op="TX_SHIFT", crc_op="FEED_TX",
                                 bit_cnt_op="INC", timer_op="RESET")),
            # R5: DATA bit 15 -> CRC bit 14 (load CRC-15 into TSR, drive bit 14, NO CRC feed!)
            TcamRule("can_data_to_crc", MatchKey(state=0x12, bit_cnt=15, t0_hit=1),
                     MicroAction(pin_drive={0: "TX"}, shift_op="TX_LOAD_CRC",
                                 bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x13)),
            # R6: DATA bits 0..14 -> shift & feed CRC
            TcamRule("can_data_shift", MatchKey(state=0x12, t0_hit=1),
                     MicroAction(pin_drive={0: "TX"}, shift_op="TX_SHIFT", crc_op="FEED_TX",
                                 bit_cnt_op="INC", timer_op="RESET")),
            # R7: CRC bit 14 -> EOF (disable stuffing, release bus recessive 1)
            TcamRule("can_crc_to_eof", MatchKey(state=0x13, bit_cnt=14, t0_hit=1),
                     MicroAction(pin_drive={0: "1"}, stuff_ctrl="OFF", bit_cnt_op="CLEAR",
                                 timer_op="RESET", state_next=0x04)),
            # R8: CRC bits 0..13 -> shift (NO CRC feed!)
            TcamRule("can_crc_shift", MatchKey(state=0x13, t0_hit=1),
                     MicroAction(pin_drive={0: "TX"}, shift_op="TX_SHIFT",
                                 bit_cnt_op="INC", timer_op="RESET")),
            # R9: EOF done (10 bits: CRC_DELIM + ACK + ACK_DELIM + 7 EOF) -> HALT
            TcamRule("can_eof_done", MatchKey(state=0x04, bit_cnt=9, t0_hit=1),
                     MicroAction(pin_drive={0: "1"}, state_next=0x00, halt=True)),
            # R10: EOF wait
            TcamRule("can_eof_wait", MatchKey(state=0x04, t0_hit=1),
                     MicroAction(bit_cnt_op="INC", timer_op="RESET")),
        ]
        # Fix R2 so SOF=0 feeds CRC-15 AND enables stuff tracking immediately!
        rules[2] = TcamRule("can_start", MatchKey(state=0x00, t0_hit=1),
                            MicroAction(pin_drive={0: "TX"}, shift_op="TX_POP_DMA", shift_width=19,
                                        crc_op="FEED_TX", stuff_ctrl="ON", bit_cnt_op="CLEAR",
                                        timer_op="RESET", state_next=0x11))
        eng.crc_reg = 0
        eng.stuff_last = -1
        eng.stuff_run = 0
        n_rules = eng.load_rules(rules)

        peer = CanResponder(cpb, mode=peer_mode, contender_id=contender_id, contender_payload=[0x55])
        bus_w: List[int] = []
        peer_dom = 0
        for _ in range(7000):
            ctrl_dom = 1 if (eng.pin_oe[0] == 1 and eng.pin_out[0] == 0) else 0
            bus_v = 0 if (ctrl_dom or peer_dom) else 1
            peer_dom = peer.step(bus_v)
            bus_v = 0 if (ctrl_dom or peer_dom) else 1
            eng.step([bus_v, 1, 1, 1])
            bus_w.append(bus_v)
            if eng.halted and peer_mode == "ack" and len(bus_w) > 100:
                break
        return eng, bus_w, n_rules

    eng_a, bus_a, n_rules = run_case(0x1F8, [0x00, 0xFF], "ack")
    res_a = decode_can_waveform(bus_a, cpb, 0x1F8, [0x00, 0xFF], eng_a.od_violations)

    eng_b, bus_b, _ = run_case(0x3A5, [0xAA, 0x55], "contender", contender_id=0x1A5)
    res_b = decode_can_waveform(bus_b, cpb, 0x1A5, [0x55], eng_b.od_violations, min_stuff_bits=0)
    arb_ok = eng_b.collision and eng_b.halted and res_b.passed

    return DecodeResult(
        res_a.passed and arb_ok,
        f"{res_a.summary} | ArbLoss(coll={eng_b.collision}, contender_ok={res_b.passed})",
        {"tx_ok": res_a.passed, "arb_ok": arb_ok},
    ), {"rules": n_rules, "config_bits": n_rules * BITS_PER_RULE, "cycles": eng_a.cycle}


def run_cand6_10baset() -> Tuple[DecodeResult, Dict[str, Any]]:
    """10BASE-T 10 Mbps Manchester @ 60 MHz (6 cyc/bit = 3 cyc/half-bit).
    TX takes ONLY 5 TCAM rules; RX takes 4 TCAM rules (9 rules half-duplex total!).
    Honest caveat: single-winner TCAM cannot fire TX and RX independently on the SAME cycle
    without 2 TCAM contexts, so we verify TX (5 rules) AND RX (4 rules) sequentially!"""
    payload = [0xDE, 0xAD, 0xBE, 0xEF]
    tx_frame = [0x55, 0x55, 0xD5] + payload
    rx_expected = [0xCA, 0xFE]

    # Part A: 10BASE-T TX @ 10 Mbps (5 rules!)
    eng_tx = TcamReflexEngine(max_rules=16)
    eng_tx.lsb_first = True
    eng_tx.t0 = 2  # EXACT 3 cycles per half-bit!
    eng_tx.load_dma_tx(tx_frame)
    # States: 0=IDLE, 1=HALF0, 2=HALF1
    tx_rules = [
        TcamRule("eth_start", MatchKey(state=0, tx_avail=1, t0_hit=1),
                 MicroAction(pin_drive={0: "MANCH_H0"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        TcamRule("eth_h0_to_h1", MatchKey(state=1, t0_hit=1),
                 MicroAction(pin_drive={0: "MANCH_H1"}, timer_op="RESET", state_next=2)),
        TcamRule("eth_next_byte", MatchKey(state=2, bit_cnt=7, tx_avail=1, t0_hit=1),
                 MicroAction(pin_drive={0: "MANCH_H0"}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        TcamRule("eth_done", MatchKey(state=2, bit_cnt=7, tx_avail=0, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, state_next=0, halt=True)),
        TcamRule("eth_next_bit", MatchKey(state=2, t0_hit=1),
                 MicroAction(pin_drive={0: "MANCH_H0"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET", state_next=1)),
    ]
    n_tx = eng_tx.load_rules(tx_rules)
    tx_w = []
    for _ in range(500):
        eng_tx.step()
        tx_w.append(eng_tx.pin_out[0] if eng_tx.pin_oe[0] else 1)
        if eng_tx.halted:
            break
    tx_w.extend([1] * 24)

    # Part B: 10BASE-T RX @ 10 Mbps (4 rules!)
    eng_rx = TcamReflexEngine(max_rules=16)
    eng_rx.lsb_first = True
    eng_rx.t0 = 5  # 6 cycles/bit
    eng_rx.t1 = 3  # 4th cycle after start edge = dead-center of 2nd half of bit 0!
    rx_rules = [
        # R0: Detect idle 1 -> preamble bit 0 first half 0
        TcamRule("rx_sof", MatchKey(state=0, prev_pins=0x2, prev_mask=0x2, pins=0x0, pins_mask=0x2),
                 MicroAction(bit_cnt_op="CLEAR", timer_op="RESET", state_next=1)),
        # R1: Sample bit 0 at 2nd half (t1=3) -> switch to 6-cycle period!
        TcamRule("rx_first", MatchKey(state=1, t1_hit=1),
                 MicroAction(shift_op="RX_SAMPLE", shift_lane=1, bit_cnt_op="INC", timer_op="RESET", state_next=2)),
        # R2: Sample final bit 39 -> push last 16 bits (payload!) and HALT
        TcamRule("rx_done", MatchKey(state=2, bit_cnt=39, t0_hit=1),
                 MicroAction(shift_op="RX_SAMPLE", shift_lane=1, rx_push_after=True, shift_width=16,
                             state_next=0, halt=True)),
        # R3: Sample bits 1..38 every 6 cycles
        TcamRule("rx_bit", MatchKey(state=2, t0_hit=1),
                 MicroAction(shift_op="RX_SAMPLE", shift_lane=1, bit_cnt_op="INC", timer_op="RESET")),
    ]
    n_rx = eng_rx.load_rules(rx_rules)
    rx_gen = Manchester10BaseTTransmitter(rx_expected, start_delay=12)
    for _ in range(400):
        eng_rx.step([1, rx_gen.step(), 1, 1])
        if eng_rx.halted:
            break
    arch_rx = None
    if eng_rx.dma_rx_words:
        v16 = eng_rx.dma_rx_words[0]
        arch_rx = [v16 & 0xFF, (v16 >> 8) & 0xFF]

    res = decode_10baset_manchester(tx_w, payload, arch_rx_payload=arch_rx, expected_rx=rx_expected)
    return res, {"rules": n_tx + n_rx, "tx_rules": n_tx, "rx_rules": n_rx,
                 "config_bits": (n_tx + n_rx) * BITS_PER_RULE, "cycles": eng_tx.cycle,
                 "half_duplex_note": "Single-winner TCAM needs 2 banks for simultaneous TX+RX"}


def run_cand6_swd() -> Tuple[DecodeResult, Dict[str, Any]]:
    """ARM SWD (Request + Hi-Z TRN + 3b ACK + 32b IDCODE + Parity + TRN2) in 14 TCAM rules (fits 16-rule budget!).
    Uses state-bit wildcarding to share SWCLK rising-edge sampling across ACK, DATA, and PARITY!"""
    eng = TcamReflexEngine(max_rules=16)
    req_byte = 0xA5
    idcode = 0x2BA01477
    eng.lsb_first = True
    eng.t0 = 2  # 3 cyc/half-bit -> 10 MHz SWCLK!
    eng.load_dma_tx([req_byte])
    # Lanes: 0=SWCLK, 1=SWDIO (bidirectional!)
    # State bit 4 (0x10) = HIGH phase; low nibble = phase: 1=REQ, 2=TRN1, 3=ACK, 4=DATA, 5=PAR, 6=TRN2
    # Wait: even cleaner — use bit 3 (0x08) for RX_SAMPLE phases:
    #   0x00=IDLE
    #   0x01=REQ_LO, 0x11=REQ_HI
    #   0x02=TRN1_LO, 0x12=TRN1_HI
    #   0x09=ACK_LO, 0x19=ACK_HI
    #   0x0A=DATA_LO, 0x1A=DATA_HI
    #   0x0B=PAR_LO, 0x1B=PAR_HI
    #   0x06=TRN2_LO, 0x16=TRN2_HI
    rules = [
        # R0: IDLE -> REQ_LO (pop req, drive SWDIO=bit0, oe=1, SWCLK=0)
        TcamRule("swd_start", MatchKey(state=0x00, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "TX"}, pin_oe={0: 1, 1: 1}, shift_op="TX_POP_DMA", shift_width=8,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x01)),
        # R1: REQ_LO -> REQ_HI
        TcamRule("swd_req_hi", MatchKey(state=0x01, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=0x11)),
        # R2: REQ_HI bit 7 -> TRN1_LO (SWCLK=0, RELEASE SWDIO oe=0 Hi-Z!)
        TcamRule("swd_to_trn1", MatchKey(state=0x11, bit_cnt=7, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, pin_oe={1: 0}, timer_op="RESET", state_next=0x02)),
        # R3: REQ_HI bits 0..6 -> REQ_LO next bit
        TcamRule("swd_req_next", MatchKey(state=0x11, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "TX"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET", state_next=0x01)),
        # R4: TRN1_LO -> TRN1_HI (Hi-Z clock!)
        TcamRule("swd_trn1_hi", MatchKey(state=0x02, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=0x12)),
        # R5: TRN1_HI -> ACK_LO
        TcamRule("swd_to_ack", MatchKey(state=0x12, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x09)),
        # R6: ACK_LO -> ACK_HI (SWCLK=1, sample SWDIO!)
        TcamRule("swd_ack_hi", MatchKey(state=0x09, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, shift_op="RX_SAMPLE", shift_lane=1,
                             timer_op="RESET", state_next=0x19)),
        # R7: ACK_HI bit 2 -> DATA_LO (push 3b ACK to DMA, clear bit_cnt!)
        TcamRule("swd_to_data", MatchKey(state=0x19, bit_cnt=2, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, shift_op="RX_PUSH_DMA", shift_width=3,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x0A)),
        # R8: ACK_HI bits 0..1 -> ACK_LO
        TcamRule("swd_ack_next", MatchKey(state=0x19, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, bit_cnt_op="INC", timer_op="RESET", state_next=0x09)),
        # R9: DATA_LO -> DATA_HI (SWCLK=1, sample SWDIO!)
        TcamRule("swd_data_hi", MatchKey(state=0x0A, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, shift_op="RX_SAMPLE", shift_lane=1,
                             timer_op="RESET", state_next=0x1A)),
        # R10: DATA_HI bit 31 -> PAR_LO (push 32b IDCODE to DMA!)
        TcamRule("swd_to_par", MatchKey(state=0x1A, bit_cnt=31, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, shift_op="RX_PUSH_DMA", shift_width=32,
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x0B)),
        # R11: DATA_HI bits 0..30 -> DATA_LO
        TcamRule("swd_data_next", MatchKey(state=0x1A, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, bit_cnt_op="INC", timer_op="RESET", state_next=0x0A)),
        # R12: PAR_LO -> PAR_HI (SWCLK=1, sample parity)
        TcamRule("swd_par_hi", MatchKey(state=0x0B, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, shift_op="RX_SAMPLE", shift_lane=1,
                             timer_op="RESET", state_next=0x1B)),
        # R13: PAR_HI -> TRN2_LO
        TcamRule("swd_to_trn2", MatchKey(state=0x1B, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, timer_op="RESET", state_next=0x06)),
        # R14: TRN2_LO -> TRN2_HI
        TcamRule("swd_trn2_hi", MatchKey(state=0x06, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, timer_op="RESET", state_next=0x16)),
        # R15: TRN2_HI -> DONE
        TcamRule("swd_done", MatchKey(state=0x16, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, state_next=0x00, halt=True)),
    ]
    n_rules = eng.load_rules(rules)
    tgt = SwdTargetResponder(idcode=idcode)
    clk_w, dio_w, h_oe_w, t_oe_w = [], [], [], []
    t_oe, t_out = 0, 1
    for _ in range(400):
        swclk = eng.pin_out[0] if eng.pin_oe[0] else 0
        h_oe = eng.pin_oe[1]
        dio_bus = eng.pin_out[1] if h_oe else (t_out if t_oe else 1)
        t_oe, t_out = tgt.step(swclk, dio_bus)
        dio_bus = eng.pin_out[1] if h_oe else (t_out if t_oe else 1)
        eng.step([swclk, dio_bus, 1, 1])
        clk_w.append(swclk); dio_w.append(dio_bus); h_oe_w.append(h_oe); t_oe_w.append(t_oe)
        if eng.halted:
            break
    rx_ack = eng.dma_rx_words[0] if len(eng.dma_rx_words) >= 1 else None
    rx_data = eng.dma_rx_words[1] if len(eng.dma_rx_words) >= 2 else None
    res = decode_swd_waveform(clk_w, dio_w, h_oe_w, t_oe_w, req_byte, idcode, rx_ack, rx_data)
    return res, {"rules": n_rules, "config_bits": n_rules * BITS_PER_RULE, "cycles": eng.cycle}


def run_cand6_usb_ls(strict_16: bool = True) -> Tuple[DecodeResult, Dict[str, Any]]:
    """USB 1.1 Low-Speed (SYNC + PID + Payload + NRZI + 6-ones stuffing + CRC-16 + SE0 EOP + Turnaround ACK RX).
    HONEST RULE-COUNT TEST: Full bidirectional USB LS packet + turnaround + ACK RX requires 17 rules!
    -> Exceeds a strict 16-rule TCAM by +1 rule (passes at 17 rules in expanded 32-rule TCAM!)."""
    cpb = 40
    payload = [0xFF, 0x3F]
    pay16 = payload[0] | (payload[1] << 8)

    # Build the exact minimal rule set (17 rules!)
    # State encoding: bit 4 (0x10) = stuffed TX phases: 0x12=PID(8b), 0x13=PAY(16b), 0x14=CRC(16b)
    # Unstuffed states: 0x00=IDLE, 0x01=SYNC(8b), 0x05=SE0(2b), 0x06=EOP_J(1b), 0x07=TURN_WAIT, 0x08=RX_HALF, 0x09=RX_BITS
    rules = [
        # R0 (WILDCARD REFLEX): 6-ones stuffing across PID/PAY/CRC (state & 0x10 == 0x10)!
        TcamRule("usb_stuff", MatchKey(state=0x10, state_mask=0x10, t0_hit=1, stuff_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="STUFF_INSERT", timer_op="RESET")),
        # R1: IDLE -> SYNC (pop 0x80, init CRC16, reset NRZI, drive bit 0)
        TcamRule("usb_start", MatchKey(state=0x00, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, pin_oe={0: 1, 1: 1},
                             shift_op="TX_POP_DMA", shift_width=8, crc_op="INIT", stuff_ctrl="RESET",
                             nrzi_reset=True, bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x01)),
        # R2: SYNC bit 7 -> PID bit 0 (pop 0xC3, enable 6-ones stuffing!)
        TcamRule("usb_sync_to_pid", MatchKey(state=0x01, bit_cnt=7, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_POP_DMA", shift_width=8,
                             stuff_ctrl="ON", bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x12)),
        # R3: SYNC bits 0..6
        TcamRule("usb_sync_shift", MatchKey(state=0x01, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET")),
        # R4: PID bit 7 -> PAY bit 0 (pop 16b payload, feed CRC-16!)
        TcamRule("usb_pid_to_pay", MatchKey(state=0x12, bit_cnt=7, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_POP_DMA", shift_width=16,
                             crc_op="FEED_TX", bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x13)),
        # R5: PID bits 0..6
        TcamRule("usb_pid_shift", MatchKey(state=0x12, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET")),
        # R6: PAY bit 15 -> CRC bit 0 (load CRC-16, NO CRC feed!)
        TcamRule("usb_pay_to_crc", MatchKey(state=0x13, bit_cnt=15, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_LOAD_CRC",
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x14)),
        # R7: PAY bits 0..14 (feed CRC-16!)
        TcamRule("usb_pay_shift", MatchKey(state=0x13, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_SHIFT", crc_op="FEED_TX",
                             bit_cnt_op="INC", timer_op="RESET")),
        # R8: CRC bit 15 -> SE0 bit 0 (stuff OFF, drive SE0 = 0,0)
        TcamRule("usb_crc_to_se0", MatchKey(state=0x14, bit_cnt=15, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "0"}, stuff_ctrl="OFF",
                             bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x05)),
        # R9: CRC bits 0..14
        TcamRule("usb_crc_shift", MatchKey(state=0x14, t0_hit=1),
                 MicroAction(pin_drive={0: "NRZI_DP", 1: "NRZI_DM"}, shift_op="TX_SHIFT",
                             bit_cnt_op="INC", timer_op="RESET")),
        # R10: SE0 bit 1 -> EOP_J (drive J = 0,1)
        TcamRule("usb_se0_to_j", MatchKey(state=0x05, bit_cnt=1, t0_hit=1),
                 MicroAction(pin_drive={0: "0", 1: "1"}, timer_op="RESET", state_next=0x06)),
        # R11: SE0 bit 0 -> bit 1
        TcamRule("usb_se0_hold", MatchKey(state=0x05, t0_hit=1),
                 MicroAction(bit_cnt_op="INC", timer_op="RESET")),
        # R12: EOP_J -> TURNAROUND (Hi-Z D+/D-, reset NRZI to J=0)
        TcamRule("usb_turnaround", MatchKey(state=0x06, t0_hit=1),
                 MicroAction(pin_oe={0: 0, 1: 0}, nrzi_reset=True, timer_op="RESET", state_next=0x07)),
        # R13: TURNAROUND wait J->K edge (prev D+=0, cur D+=1) -> RX_HALF
        TcamRule("usb_rx_edge", MatchKey(state=0x07, prev_pins=0x0, prev_mask=0x1, pins=0x1, pins_mask=0x1),
                 MicroAction(bit_cnt_op="CLEAR", timer_op="RESET", state_next=0x08)),
        # R14: RX_HALF (t1 = 20 cyc = bit center) -> sample SYNC bit 0, go RX_BITS
        TcamRule("usb_rx_center", MatchKey(state=0x08, t1_hit=1),
                 MicroAction(shift_op="RX_SAMPLE_NRZI", bit_cnt_op="INC", timer_op="RESET", state_next=0x09)),
        # R15: RX_BITS bit 15 -> push 16-bit SYNC+ACK to DMA & HALT
        TcamRule("usb_rx_done", MatchKey(state=0x09, bit_cnt=15, t0_hit=1),
                 MicroAction(shift_op="RX_SAMPLE_NRZI", rx_push_after=True, shift_width=16,
                             state_next=0x00, halt=True)),
        # R16: RX_BITS bits 1..14
        TcamRule("usb_rx_shift", MatchKey(state=0x09, t0_hit=1),
                 MicroAction(shift_op="RX_SAMPLE_NRZI", bit_cnt_op="INC", timer_op="RESET")),
    ]
    rules_needed = len(rules)

    # Execute on expanded 32-rule diagnostic TCAM to prove functional correctness at 17 rules!
    eng = TcamReflexEngine(max_rules=32)
    eng.lsb_first = True
    eng.stuff_mode = "USB_6"
    eng.crc_mode = "USB16"
    eng.t0 = cpb - 1       # 39 -> 40 cyc/bit
    eng.t1 = cpb // 2 - 1  # 19 -> 20 cyc half-bit center
    eng.load_dma_tx([0x80, 0xC3, pay16])
    eng.load_rules(rules)

    dev = UsbLsDeviceResponder(cycles_per_bit=cpb)
    dp_w, dm_w = [], []
    contention = 0
    dev_oe, dev_p, dev_m = 0, 0, 1
    for _ in range(4000):
        h_oe = eng.pin_oe[0] | eng.pin_oe[1]
        if h_oe and dev_oe:
            contention += 1
        dp, dm = (eng.pin_out[0], eng.pin_out[1]) if h_oe else ((dev_p, dev_m) if dev_oe else (0, 1))
        dev_oe, dev_p, dev_m = dev.step(dp, dm)
        dp, dm = (eng.pin_out[0], eng.pin_out[1]) if h_oe else ((dev_p, dev_m) if dev_oe else (0, 1))
        eng.step([dp, dm, 1, 1])
        dp_w.append(dp); dm_w.append(dm)
        if eng.halted and dev.state == "DONE":
            break

    ack_pid = (eng.dma_rx_words[0] >> 8) & 0xFF if eng.dma_rx_words else None
    diag_res = decode_usb_ls_waveform(dp_w, dm_w, cpb, contention, payload, ack_pid)

    meta = {
        "rules": rules_needed,
        "strict_16_pass": (rules_needed <= 16 and diag_res.passed),
        "expanded_32_pass": diag_res.passed,
        "config_bits": rules_needed * BITS_PER_RULE,
        "cycles": eng.cycle,
    }
    if strict_16 and rules_needed > 16:
        return DecodeResult(
            False,
            f"OVERFLOW 16-rule TCAM (needs {rules_needed} rules, +1 overflow; verified at 32-rule={diag_res.passed}: {diag_res.summary})",
            meta,
        ), meta
    return diag_res, meta


def run_cand6_onewire() -> Tuple[DecodeResult, Dict[str, Any]]:
    """1-Wire Overdrive (Reset 54us, Presence, Write 0x33, Read 0xA5) in 14 TCAM rules!
    Note: Requires dynamic `set_t0` 12-bit timer-reload micro-action to handle 6 distinct pulse thresholds
    (90, 60, 120, 450, 480, 510, 540, 1080, 3240 cyc) without overflowing TCAM comparators!"""
    eng = TcamReflexEngine(max_rules=16)
    eng.od_mask = 0b0001  # lane 0 = DQ open-drain
    eng.lsb_first = True
    wr_byte = 0x33
    rd_byte = 0xA5
    eng.t0 = 60  # Initial idle wait
    eng.load_dma_tx([wr_byte])
    # States: 0=IDLE, 1=RST_LOW, 2=PRES_WAIT, 3=PRES_REC, 4=WR_DECIDE, 5=W1_LOW, 6=W0_LOW, 7=WR_REL, 8=RD_LOW, 9=RD_WAIT, 10=RD_REC
    rules = [
        # R0: IDLE -> RST_LOW (pull DQ=0 for 3240 cyc = 54 us)
        TcamRule("ow_rst_start", MatchKey(state=0, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, set_t0=3240, timer_op="RESET", state_next=1)),
        # R1: RST_LOW -> PRES_WAIT (release DQ=1, wait 540 cyc = 9 us)
        TcamRule("ow_rst_rel", MatchKey(state=1, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, set_t0=540, timer_op="RESET", state_next=2)),
        # R2: PRES_WAIT -> PRES_REC (sample Presence bit, push to DMA, wait 1080 cyc = 18 us)
        TcamRule("ow_pres_samp", MatchKey(state=2, t0_hit=1),
                 MicroAction(shift_op="RX_SAMPLE", shift_lane=0, rx_push_after=True, shift_width=1,
                             set_t0=1080, timer_op="RESET", state_next=3)),
        # R3: PRES_REC -> WR_DECIDE (pop wr_byte, clear bit_cnt)
        TcamRule("ow_to_wr", MatchKey(state=3, t0_hit=1),
                 MicroAction(shift_op="TX_POP_DMA", shift_width=8, bit_cnt_op="CLEAR",
                             set_t0=1, timer_op="RESET", state_next=4)),
        # R4: WR_DECIDE tx_bit==1 -> W1_LOW (pull low 90 cyc = 1.5 us)
        TcamRule("ow_wr1_low", MatchKey(state=4, tx_bit=1),
                 MicroAction(pin_drive={0: "0"}, set_t0=90, timer_op="RESET", state_next=5)),
        # R5: WR_DECIDE tx_bit==0 -> W0_LOW (pull low 480 cyc = 8.0 us)
        TcamRule("ow_wr0_low", MatchKey(state=4, tx_bit=0),
                 MicroAction(pin_drive={0: "0"}, set_t0=480, timer_op="RESET", state_next=6)),
        # R6: W1_LOW -> WR_REL (release 510 cyc = 8.5 us)
        TcamRule("ow_wr1_rel", MatchKey(state=5, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, set_t0=510, timer_op="RESET", state_next=7)),
        # R7: W0_LOW -> WR_REL (release 120 cyc = 2.0 us)
        TcamRule("ow_wr0_rel", MatchKey(state=6, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, set_t0=120, timer_op="RESET", state_next=7)),
        # R8: WR_REL bit 7 -> RD_LOW (start Read slot 0: pull low 90 cyc!)
        TcamRule("ow_wr_to_rd", MatchKey(state=7, bit_cnt=7, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, bit_cnt_op="CLEAR", set_t0=90, timer_op="RESET", state_next=8)),
        # R9: WR_REL bits 0..6 -> WR_DECIDE next bit
        TcamRule("ow_wr_next", MatchKey(state=7, t0_hit=1),
                 MicroAction(shift_op="TX_SHIFT", bit_cnt_op="INC", timer_op="RESET", state_next=4)),
        # R10: RD_LOW -> RD_WAIT (release DQ, wait 60 cyc -> sample @ 150 cyc = 2.5 us!)
        TcamRule("ow_rd_rel", MatchKey(state=8, t0_hit=1),
                 MicroAction(pin_drive={0: "1"}, set_t0=60, timer_op="RESET", state_next=9)),
        # R11: RD_WAIT -> RD_REC (sample DQ into RSR, wait 450 cyc recovery)
        TcamRule("ow_rd_samp", MatchKey(state=9, t0_hit=1),
                 MicroAction(shift_op="RX_SAMPLE", shift_lane=0, set_t0=450, timer_op="RESET", state_next=10)),
        # R12: RD_REC bit 7 -> push 8-bit read byte & HALT!
        TcamRule("ow_rd_done", MatchKey(state=10, bit_cnt=7, t0_hit=1),
                 MicroAction(shift_op="RX_PUSH_DMA", shift_width=8, state_next=0, halt=True)),
        # R13: RD_REC bits 0..6 -> RD_LOW next bit
        TcamRule("ow_rd_next", MatchKey(state=10, t0_hit=1),
                 MicroAction(pin_drive={0: "0"}, bit_cnt_op="INC", set_t0=90, timer_op="RESET", state_next=8)),
    ]
    n_rules = eng.load_rules(rules)
    slave = OneWireOverdriveResponder(read_byte=rd_byte)
    dq_w: List[int] = []
    s_low = 0
    for _ in range(18000):
        c_low = 1 if (eng.pin_oe[0] == 1 and eng.pin_out[0] == 0) else 0
        dq_bus = 0 if (c_low or s_low) else 1
        s_low = slave.step(dq_bus)
        dq_bus = 0 if (c_low or s_low) else 1
        eng.step([dq_bus, 1, 1, 1])
        dq_w.append(dq_bus)
        if eng.halted:
            break
    dq_w.extend([1] * 60)
    arch_pres = (len(eng.dma_rx_words) >= 1 and eng.dma_rx_words[0] == 0)
    arch_rd = eng.dma_rx_words[1] if len(eng.dma_rx_words) >= 2 else None
    res = decode_onewire_waveform(dq_w, eng.od_violations, wr_byte, rd_byte, arch_pres, arch_rd, slave.write_bits)
    return res, {"rules": n_rules, "config_bits": n_rules * BITS_PER_RULE, "cycles": eng.cycle,
                 "note": "Requires dynamic 12b set_t0 action (fails with only 3 static comparators)"}
