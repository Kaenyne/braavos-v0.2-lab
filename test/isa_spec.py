"""
BRAAVOS v0.2 Hybrid — Single Source of Truth ISA, CSR, and Peripheral Specification.

This declarative specification is the single source of truth for:
  - v02/rtl/braavos_v02_defs.vh  (Verilog-2005 localparams)
  - v02/sw/v02_defs.py           (Python register/opcode constants)
  - v02/sw/v02_asm.py            (32-bit VLIW assembler)

Architecture:
  - 4-stage pipelined Barrel-Threaded 32-bit VLIW Core (4 thread contexts)
  - Programmable 8-entry TDM Schedule Wheel ([0,1,2,3], [0,1,2], [0,1,0,2], [0,0,0,0])
  - Shared 512x32 single-port code SRAM (2x RM_IHPSG13_1P_512x16_c2_bm_bist)
  - 60 MHz Pin Front-End: Crossbar + 4x LUT4 Pin-CLC + 6-rule Wildcard TCAM Reflex
    + 24-bit Hardware Timestamp Capture
  - 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer (dedicated 512x16 SRAM #4)
  - Retained BRAAVOS mid-plane: Host SPI, Byte-Engine + SRAM #3, 2x CRC, Mailbox, FIFOs
"""

from __future__ import annotations

# =============================================================================
# Top-Level Architectural Parameters
# =============================================================================
PARAMS = {
    "CHIP_ID":        0xC402,   # BRAAVOS v0.2 Hybrid (preserved for backward compatibility)
    "HW_REV":         0x0401,   # BRAAVOS v0.4.1 hardware revision ID
    "NUM_THREADS":    4,
    "CODE_DEPTH":     512,      # 512 x 32-bit instructions (128 per thread)
    "THREAD_CODE":    128,
    "WHEEL_MAX":      8,        # 8-entry programmable TDM schedule wheel
    "NUM_CLCS":       4,        # 4x 4-input LUT Pin-CLCs
    "NUM_TCAM_RULES": 6,        # 6-rule 1-cycle Wildcard TCAM Reflex
    "NUM_OUT_PINS":   14,       # uio[7:0] (0..7) + uo[5:0] (8..13)
    "LA_DEPTH":       512,      # 512 x 16-bit RLE capture SRAM
    "TIMER_BITS":     24,       # 24-bit 60 MHz timestamp counter (~279.6 ms)
}

# =============================================================================
# 16-bit Shared Bus Address Regions (Host SPI & Byte-Engine)
# =============================================================================
MEM_MAP = {
    "BE_SRAM_BASE":   0x0000,   # 0x0000..0x01FF : Byte-Engine 512x16 SRAM (#3)
    "CODE_SRAM_BASE": 0x4000,   # 0x4000..0x43FF : Barrel Core 512x32 SRAM (#1 LO, #2 HI)
    "LA_SRAM_BASE":   0x6000,   # 0x6000..0x61FF : RLE LA 512x16 SRAM (#4)
    "CSR_BASE":       0x8000,   # 0x8000..0x81FF : Control & Status Registers
}

# =============================================================================
# Per-Thread CSR Offsets (base = CSR_BASE + 0x20 * tid, tid in 0..3)
# =============================================================================
THREAD_CSRS = {
    "T_CTRL":    0x00,  # [0] run, [1] halted(RO), [2] tx_empty(RO), [3] tx_full(RO),
                        # [4] rx_empty(RO), [5] rx_full(RO), [6] irq(W1C), [7] trap(W1C), [14:8] pc(RO)
    "T_PC_CFG":  0x01,  # [6:0] start_pc, [14:8] trap_pc
    "T_DIV":     0x02,  # [15:0] slot divider (0 = every thread slot)
    "T_SHIFT":   0x03,  # [3:0] tx_bits_m1, [7:4] rx_bits_m1, [8] lsb_first, [9] autopull, [10] autopush
    "T_LANECFG": 0x04,  # [3:0] od_mask, [7:4] init_out, [11:8] init_oe, [15:12] trap_clc_mask
    "T_LANEIN0": 0x05,  # [4:0] lane0_sel, [12:8] lane1_sel
    "T_LANEIN1": 0x06,  # [4:0] lane2_sel, [12:8] lane3_sel
    "T_TXDATA":  0x07,  # W: push 16b TX FIFO; R: {10'd0, tx_lvl[2:0], rx_lvl[2:0]}
    "T_RXDATA":  0x08,  # R: pop 16b RX FIFO
    "T_XREG":    0x09,  # 16-bit scratch/counter X
    "T_YREG":    0x0A,  # 16-bit scratch/counter Y
    "T_STATUS":  0x0B,  # [4:0] tx_cnt, [9:5] rx_cnt, [10] rpt_act, [11] wait_act, [12] flag_eof, [13] flag_arb, [14] irq, [15] trap
}

# =============================================================================
# Global, Crossbar, CRC, Mailbox, TDM, Timestamp, Pin-CLC, TCAM, LA/Fuzzer CSRs
# (9-bit offsets from CSR_BASE 0x8000)
# =============================================================================
GLOBAL_CSRS = {
    # Global Control & ID (v0.1 compatible offsets)
    "G_CTRL":       0x080,  # W: [3:0] start, [7:4] stop, [8] be_start, [9] be_stop, [10] be_rst, [11] tmr_rst
    "G_ID":         0x081,  # RO: 0xC402
    "PINSEL_BASE":  0x082,  # 0x082..0x08F : 14 output pins ([4] en, [3:2] tid, [1:0] lane)

    # CRC Units (v0.1 compatible offsets)
    "CRC0_BASE":    0x090,  # 0x090..0x097
    "CRC1_BASE":    0x0A0,  # 0x0A0..0x0A7

    # Mailbox & Byte-Engine (v0.1 compatible offsets)
    "MB_DATA":      0x0B0,
    "MB_STAT":      0x0B1,
    "HOST_IRQ":     0x0B2,
    "BE_STAT":      0x0B3,

    # Programmable 8-entry TDM Schedule Wheel
    "TDM_CFG":      0x0B4,  # [2:0] wheel_len_m1 (0..7 => len 1..8), [3] wheel_en, [10:8] wheel_idx(RO)
    "TDM_WHEEL0":   0x0B5,  # Slots 0..3: 4 bits each = {1'b0, valid, tid[1:0]}
    "TDM_WHEEL1":   0x0B6,  # Slots 4..7: 4 bits each = {1'b0, valid, tid[1:0]}

    # 24-bit 60 MHz Hardware Timestamp & Capture (atomic LO-read latches HI snapshot)
    "TMR_LO":       0x0B8,  # timer[15:0] (read latches timer[23:16] into tmr_hi_snap)
    "TMR_HI":       0x0B9,  # {8'd0, tmr_hi_snap or live timer[23:16]}
    "TCAP_LO":      0x0BA,  # captured timestamp[15:0] (read latches {cap_src, tcap[23:16]} into tcap_hi_snap)
    "TCAP_HI":      0x0BB,  # {cap_src[7:0], captured timestamp[23:16]} (atomic snap after TCAP_LO read)
    "PIN_OBS":      0x0BC,  # {2'd0, uo_proto[5:0], uio_s2[7:0]}

    # 4x Pin-CLC LUT4 Bank (0x0C0 + 4*c + r, c=0..3)
    #   +0: CLC_LUT (16-bit truth table)
    #   +1: CLC_IN  ({in3[3:0], in2[3:0], in1[3:0], in0[3:0]})
    #   +2: CLC_CFG ([0] en, [7:1] sustain_cycles, [8] edge_only)
    "CLC_BASE":     0x0C0,
    "CLC_STRIDE":   0x004,
    "CLC_STAT":     0x0CF,  # R: {8'd0, latched[3:0], out[3:0]}; W: [7:4] W1C clear latched

    # 6-Rule Wildcard TCAM Reflex Accelerator (0x0D0 + 4*r + k, r=0..5)
    #   +0: TCAM_VAL  (16-bit key value)
    #   +1: TCAM_MASK (16-bit key mask, 1=compare, 0=wildcard X)
    #   +2: TCAM_ACT  (16-bit action + [15] rule_en)
    "TCAM_BASE":    0x0D0,
    "TCAM_STRIDE":  0x004,
    "TCAM_CTRL":    0x0E8,  # [0] global_en, [2:1] state, [3] set_state(W), [4] clr_ovr(W), [5] clr_stat(W), [15:8] ovr_en(RO)
    "TCAM_STAT":    0x0E9,  # [5:0] hit_mask, [13:6] fire_cnt, [15:14] tcam_state

    # v0.4.1 Hardware Safety, Diagnostics & Revision CSRs (0x0F8..0x0FA)
    "FIFO_DROP_STAT": 0x0F8,  # RO/W1C: [3:0] tx_drop, [7:4] rx_drop, [8] h2b_drop, [9] b2h_drop, [11:10] dma_cfg_err[1:0]
    "PIN_OD_MASK":    0x0F9,  # RW: [7:0] hard post-mux open-drain clamp mask for uio[7:0] (default 8'h00)
    "HW_REV":         0x0FA,  # RO: 0x0401 (v0.4.1 hardware revision ID)

    # 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer (SRAM #4)
    "LA_CTRL":      0x100,  # [0] arm(W), [1] stop(W), [2] mode_4ch, [3] trig_en, [4] trig_clc, [5] src_uo, [6] wrap
    "LA_STAT":      0x101,  # [9:0] wptr (0..512), [10] armed, [11] running, [12] full, [13] done, [15] wrapped
    "LA_TRIG":      0x102,  # [7:0] trig_val, [15:8] trig_mask
    "LA_CYC_LO":    0x103,  # total captured cycles[15:0]
    "LA_CYC_HI":    0x104,  # total captured cycles[23:16]
    "FUZZ_CTRL":    0x108,  # [0] arm(W), [1] use_tmr, [2] from_la, [5:3] pin, [7:6] op, [15:8] width
    "FUZZ_DLY_LO":  0x109,  # delay or timer match [15:0]
    "FUZZ_DLY_HI":  0x10A,  # [7:0] delay/match[23:16], [8] armed(RO), [9] active(RO), [10] fired(RO)

    # Ext 1: 60 MHz Majority-3 Oversampling Voter + Symmetric Deglitcher (0x110..0x117)
    "EXT1_BYPASS":      0x110,  # [12:0] per-pin 0-cycle bypass (reset: 0x1FFF)
    "EXT1_MAJ3_EN":     0x111,  # [12:0] per-pin majority-3 voter enable
    "EXT1_DEGL_EN":     0x112,  # [12:0] per-pin symmetric deglitcher enable
    "EXT1_THRESH0":     0x113,  # [14:0] pins 0..4 thresholds (3b each, 2..7)
    "EXT1_THRESH1":     0x114,  # [14:0] pins 5..9 thresholds (3b each, 2..7)
    "EXT1_THRESH2":     0x115,  # [8:0]  pins 10..12 thresholds (3b each, 2..7)
    "EXT1_GLITCH_CNT":  0x116,  # [15:0] saturating rejected-glitch counter (W: clear)
    "EXT1_GLITCH_FLG":  0x117,  # [12:0] per-pin sticky glitch flags (W1C)

    # Ext 2: 1-Cycle 4x4 Thread Crossbar + Dual-Channel Autonomous Burst DMA (0x120..0x12C)
    "EXT2_XBAR_ROUTE":   0x120,  # [15:0] 4x4 matrix: bits[4*j+:4] = source mask for dest j
    "EXT2_XBAR_CTRL":    0x121,  # [11:4] per-dest 2b action mode, [3:0] SW doorbell pulse (W1P)
    "EXT2_XBAR_STAT":    0x122,  # [11:4] last-sender ID (2b x 4), [3:0] sticky pending (W1C)
    "EXT2_DMA_CTRL":     0x123,  # CH0: [0] start, [1] abort, [2] dir, [4:3] tid, [5] sram_sel, [6] wrap, [7] xbar_trig_en
    "EXT2_DMA_BASE":     0x124,  # CH0: [8:0] start SRAM address (0..511)
    "EXT2_DMA_LEN":      0x125,  # CH0: [9:0] burst length in 16b words (1..512; 0=512)
    "EXT2_DMA_STAT":     0x126,  # CH0: [15] busy, [14] done, [13] armed_xbar, [9:0] words_done
    "EXT2_DMA_CUR_ADDR": 0x127,  # CH0: [8:0] current SRAM address pointer
    "EXT2_DMA1_CTRL":    0x128,  # CH1: [0] start, [1] abort, [2] dir, [4:3] tid, [5] sram_sel, [6] wrap, [7] xbar_trig_en
    "EXT2_DMA1_BASE":    0x129,  # CH1: [8:0] start SRAM address (0..511)
    "EXT2_DMA1_LEN":     0x12A,  # CH1: [9:0] burst length in 16b words (1..512; 0=512)
    "EXT2_DMA1_STAT":    0x12B,  # CH1: [15] busy, [14] done, [13] armed_xbar, [9:0] words_done
    "EXT2_DMA1_CUR_ADDR":0x12C,  # CH1: [8:0] current SRAM address pointer

    # Ext 3: TCAM/CLC-Triggered Autonomous Compliance Fuzzer (0x130..0x136)
    "EXT3_CTRL":        0x130,  # [0] arm, [1] disarm, [2] auto_rearm, [3] idle_pol, [6:4] mode, [8:7] la_trig, [9] sw_trig, [10] trig_all, [11] stretch_sync
    "EXT3_TRIG_MASK":   0x131,  # [5:0] TCAM rule mask, [9:6] Pin-CLC mask
    "EXT3_PIN_MASK":    0x132,  # [7:0] uio pin mask, [15:8] max_shots
    "EXT3_DELAY":       0x133,  # [15:0] delay cycles from trigger to fault
    "EXT3_WIDTH":       0x134,  # [7:0] fault duration (1..255), [15:8] rearm holdoff
    "EXT3_STAT":        0x135,  # [15] armed, [14] counting, [13] active, [12] done, [11] wait_sync, [7:0] shots_fired
    "EXT3_TRIG_LOG":    0x136,  # [9:0] latched trigger vector from last firing

    # 2x 60 MHz Continuous Fractional Phase-Nudge Hardware DPLL (0x140..0x14F)
    #   Unit u in {0, 1} at DPLL_BASE + 8*u + reg
    "DPLL_BASE":        0x140,
    "DPLL_STRIDE":      0x008,
    "DPLL0_CTRL":       0x140,  # [0] en, [1] manchester, [2] diff_en, [4:3] start_mode, [6:5] kp_shift, [7] ki_en, [9:8] ki_shift, [10] inv_in, [11] clr_stat
    "DPLL0_STEP":       0x141,  # [15:0] nominal phase step = round(65536 * bitrate / 60e6)
    "DPLL0_PINS":       0x142,  # [3:0] pin_p, [7:4] pin_n, [11:8] eof_thresh, [13:12] win_cfg
    "DPLL0_PHASE":      0x143,  # [15:0] live phase accumulator (R/W)
    "DPLL0_STAT":       0x144,  # [0] active, [1] locked, [2] eof, [3] overflow, [6:4] bit_cnt, [7] last_bit, [15:8] edge_cnt
    "DPLL0_TRIM":       0x145,  # [15:0] sign-extended 10-bit integral frequency trim
    "DPLL0_NUDGE":      0x146,  # [7:0] early_cnt, [15:8] late_cnt
    "DPLL1_CTRL":       0x148,
    "DPLL1_STEP":       0x149,
    "DPLL1_PINS":       0x14A,
    "DPLL1_PHASE":      0x14B,
    "DPLL1_STAT":       0x14C,
    "DPLL1_TRIM":       0x14D,
    "DPLL1_NUDGE":      0x14E,

    # Paired VLIW Lockstep Comparator (0x150..0x154, from codex/braavos-paired-vliw)
    "PAIR_CTRL":        0x150,  # W: [0] enable, [15:8] skew window minus 1 (write clears evidence)
    "PAIR_STATUS":      0x151,  # RO: {age[7:0], 3'b0, first_tid, pending, enabled, fault[1:0]}
    "PAIR_COUNT":       0x152,  # RO: saturating 16-bit matched pair count
    "PAIR_FIRST":       0x153,  # RO: first arriving operand on capture/mismatch
    "PAIR_SECOND":      0x154,  # RO: second arriving operand on capture/mismatch
}

# =============================================================================
# 32-bit VLIW Instruction Bitfields
#   [31:28] TX_OP   (4b)
#   [27:25] RX_OP   (3b)
#   [24:22] OE_OP   (3b)
#   [21:19] SS_OP   (3b)
#   [18:17] CRC_OP  (2b)
#   [16:13] FLOW_OP (4b)
#   [12:10] DLY     (3b)
#   [9:0]   IMM     (10b)
# =============================================================================
VLIW_FIELDS = {
    "TX":   (31, 28),
    "RX":   (27, 25),
    "OE":   (24, 22),
    "SS":   (21, 19),
    "CRC":  (18, 17),
    "FLOW": (16, 13),
    "DLY":  (12, 10),
    "IMM":  (9,  0),
}

TX_OP = {
    "TX_NOP":        0x0,
    "TX_TSR":        0x1,  # lane0 <= tsr_bit; shift TSR
    "TX_TSR_PEEK":   0x2,  # lane0 <= tsr_bit (no shift)
    "TX_TSR_INV":    0x3,  # lane0 <= ~tsr_bit; shift TSR
    "TX_DIFF_PEEK":  0x4,  # IEEE 10BASE-T phase 1: l0 <= ~tsr_bit, l1 <= tsr_bit (no shift)
    "TX_DIFF_SHIFT": 0x5,  # IEEE 10BASE-T phase 2: l0 <= tsr_bit, l1 <= ~tsr_bit; shift TSR
    "TX_C0":         0x6,  # lane0 <= 0
    "TX_C1":         0x7,  # lane0 <= 1
    "TX_TOG":        0x8,  # lane0 <= ~lane0
    "TX_SE0":        0x9,  # lane0 <= 0, lane1 <= 0 (drive SE0)
    "TX_DIFF_J":     0xA,  # lane0 <= 1, lane1 <= 0
    "TX_DIFF_K":     0xB,  # lane0 <= 0, lane1 <= 1
    "TX_PULL":       0xC,  # pull TX FIFO -> TSR (if non-empty)
    "TX_L2_0":       0xD,  # lane2 <= 0
    "TX_L2_1":       0xE,  # lane2 <= 1
    "TX_IDLE_DIFF":  0xF,  # lane0 <= 0, lane1 <= 0, oe[1:0] <= 2'b00 (clean 10BASE-T EOF)
}

RX_OP = {
    "RX_NOP":        0x0,
    "RX_SAMP_L0":    0x1,  # sample lane_in[0] into RSR & shift
    "RX_SAMP_L2":    0x2,  # sample lane_in[2] into RSR & shift
    "RX_SAMP_DIFF":  0x3,  # diff RX: if l2==l3 -> flag_eof=1; else shift l2 into RSR, flag_eof=0
    "RX_PUSH":       0x4,  # push RSR -> RX FIFO & clear rx_cnt
    "RX_SAMP_L0_INV":0x5,  # sample ~lane_in[0] into RSR & shift
    "RX_CLR":        0x6,  # clear RSR & rx_cnt
    "RX_ARB_CHK":    0x7,  # flag_arb <= (lane_in[0] != lane_out[0])
}

OE_OP = {
    "OE_KEEP":       0x0,
    "OE_L0_DRV":     0x1,  # lane_oe[0] <= 1
    "OE_L0_HIZ":     0x2,  # lane_oe[0] <= 0
    "OE_DIFF_DRV":   0x3,  # lane_oe[1:0] <= 2'b11
    "OE_DIFF_HIZ":   0x4,  # lane_oe[1:0] <= 2'b00
    "OE_L1_DRV":     0x5,  # lane_oe[1] <= 1
    "OE_L1_HIZ":     0x6,  # lane_oe[1] <= 0
    "OE_ALL_HIZ":    0x7,  # lane_oe[3:0] <= 4'b0000
}

SS_OP = {
    "SS_NONE":       0x0,
    "SS_L1_0":       0x1,  # lane1 <= 0, oe1 <= 1
    "SS_L1_1":       0x2,  # lane1 <= 1, oe1 <= 1
    "SS_L1_TOG":     0x3,  # lane1 <= ~lane1, oe1 <= 1
    "SS_L3_0":       0x4,  # lane3 <= 0, oe3 <= 1
    "SS_L3_1":       0x5,  # lane3 <= 1, oe3 <= 1
    "SS_L1_HIZ":     0x6,  # oe1 <= 0
    "SS_L1_OD0":     0x7,  # lane1 <= 0, oe1 <= 1 (OD low)
}

CRC_OP = {
    "CRC_NONE":      0x0,
    "CRC_TX":        0x1,  # strobe TX CRC tap with tsr_bit
    "CRC_RX":        0x2,  # strobe RX CRC tap with rx_bit
    "CRC_INIT":      0x3,  # init TX and RX CRC taps
}

FLOW_OP = {
    "FLOW_NEXT":     0x0,  # pc + 1 (or RPT loop-back in IF)
    "FLOW_JMP":      0x1,  # pc <= imm[6:0]
    "FLOW_JNZ_X":    0x2,  # if X!=0: X<=X-1, pc<=imm[6:0]
    "FLOW_JNZ_Y":    0x3,  # if Y!=0: Y<=Y-1, pc<=imm[6:0]
    "FLOW_JPIN":     0x4,  # if lane_in[imm[8:7]] == imm[9]: pc <= imm[6:0]
    "FLOW_JFLAG":    0x5,  # if flag(imm[9:7]): pc <= imm[6:0]
    "FLOW_RPT":      0x6,  # zero-overhead loop: start=pc+1, end=pc+1+imm[9:7], cnt=(imm[6:0]?imm[6:0]:X[6:0])-1
    "FLOW_WAIT":     0x7,  # stall thread until wait condition(imm[9:7], imm[6:0]) met
    "FLOW_SET_X":    0x8,  # X <= {6'd0, imm[9:0]}
    "FLOW_SET_Y":    0x9,  # Y <= {6'd0, imm[9:0]}
    "FLOW_IRQ":      0xA,  # set thread irq_flag (and host_irq if imm[0])
    "FLOW_PULL_WAIT":0xB,  # stall until !tx_empty, then pull TSR
    "FLOW_HALT":     0xC,  # stop thread (running<=0, halted<=1)
    "FLOW_WAIT_60":  0xD,  # wait imm[9:0] cycles at 60 MHz
    "FLOW_WAIT_DPLL":0xE,  # stall until DPLL imm[0] has recovered bit (or EOF if imm[1]==1)
    "FLOW_EVT":      0xF,  # imm[9]==0: pulse 1-cycle crossbar event; imm[9]==1: wait for crossbar wake
}

JFLAG_COND = {
    "JF_EOF":        0x0,  # flag_eof == 1
    "JF_NOT_EOF":    0x1,  # flag_eof == 0
    "JF_ARB":        0x2,  # flag_arb == 1
    "JF_TX_EMPTY":   0x3,  # tx_fifo_empty == 1
    "JF_TX_NEMPTY":  0x4,  # tx_fifo_empty == 0
    "JF_TSR_HAS":    0x5,  # post-shift/autopull next_tx_cnt != 0
    "JF_DIFF_IDLE":  0x6,  # lane_in[2] == lane_in[3] (live differential idle/EOF)
    "JF_CLC_HIT":    0x7,  # (clc_out & trap_clc_mask) != 0
}

WAIT_MODE = {
    "WM_PIN_0":      0x0,  # lane_in[imm[1:0]] == 0
    "WM_PIN_1":      0x1,  # lane_in[imm[1:0]] == 1
    "WM_DIFF_ACT":   0x2,  # lane_in[2] != lane_in[3] (10BASE-T carrier start)
    "WM_TX_NEMPTY":  0x3,  # !tx_fifo_empty
    "WM_CLC":        0x4,  # (clc_out & imm[3:0]) != 0
    "WM_EDGE_RISE":  0x5,  # 60 MHz latched rising edge on lane imm[1:0]
    "WM_EDGE_FALL":  0x6,  # 60 MHz latched falling edge on lane imm[1:0]
    "WM_DIFF_IDLE":  0x7,  # lane_in[2] == lane_in[3]
}

# Pin-CLC 4-bit input source selectors
CLC_IN_SRC = {
    "CLC_UIO0":      0x0,
    "CLC_UIO1":      0x1,
    "CLC_UIO2":      0x2,
    "CLC_UIO3":      0x3,
    "CLC_UIO4":      0x4,
    "CLC_UIO5":      0x5,
    "CLC_PREV_UIO0": 0x6,
    "CLC_PREV_UIO1": 0x7,
    "CLC_PREV_UIO2": 0x8,
    "CLC_PREV_UIO3": 0x9,
    "CLC_PREV_UIO4": 0xA,
    "CLC_PREV_UIO5": 0xB,
    "CLC_UIO6":      0xC,
    "CLC_UIO7":      0xD,
    "CLC_CHAIN0":    0xE,  # clc_out[0]
    "CLC_CONST1":    0xF,
}

# Glitch Fuzzer operations (FUZZ_CTRL[7:6])
FUZZ_OP = {
    "FUZZ_FORCE_0":  0x0,  # out=0, oe=1
    "FUZZ_FORCE_1":  0x1,  # out=1, oe=1
    "FUZZ_INVERT":   0x2,  # out=~out, oe=1
    "FUZZ_FORCE_Z":  0x3,  # oe=0 (Hi-Z)
}

# Pin Front-End lane input source indices for DPLL recovered outputs (src_vec[31:24])
DPLL_IN_SRC = {
    "LANE_DPLL0_BIT":    24,
    "LANE_DPLL0_LAST":   25,
    "LANE_DPLL0_EOF":    26,
    "LANE_DPLL0_LOCKED": 27,
    "LANE_DPLL1_BIT":    28,
    "LANE_DPLL1_LAST":   29,
    "LANE_DPLL1_EOF":    30,
    "LANE_DPLL1_LOCKED": 31,
}

# DPLL Start / Arming Modes (DPLL_CTRL[4:3])
DPLL_START_MODE = {
    "DPLL_START_FREE":    0,  # Always active while enabled (supports preloaded non-zero initial phase)
    "DPLL_START_ANY":     1,  # Arm until first edge on pin_p while diff_act
    "DPLL_START_FALL":    2,  # Arm until first falling edge on pin_p while diff_act (USB J->K / UART / CAN)
    "DPLL_START_CARRIER": 3,  # Arm until diff_act 0->1 (10BASE-T carrier start, phase=0x8000+step)
}

# Ext 2 Thread-to-Thread Crossbar per-destination actions (EXT2_XBAR_CTRL[11:4])
EXT2_XBAR_ACT = {
    "EXT2_ACT_WAKE":     0,
    "EXT2_ACT_START":    1,
    "EXT2_ACT_TRAP":     2,
    "EXT2_ACT_WAKE_DMA": 3,
}

# Ext 2 v0.4 Transactional DMA Control / Status bitmasks (EXT2_DMA*_CTRL / STAT)
EXT2_DMA_TXN = {
    "EXT2_DMA_TXN_HOLD":        (1 << 8),   # CTRL[8]:  1-cycle checkpoint snapshot
    "EXT2_DMA_TXN_KEEP":        (1 << 9),   # CTRL[9]:  1-cycle commit (keep pointers)
    "EXT2_DMA_TXN_UNDO":        (1 << 10),  # CTRL[10]: 1-cycle atomic rollback + FIFO flush
    "EXT2_DMA_TXN_RESUME":      (1 << 11),  # CTRL[11]: mid-stream resume from cur_addr/issue_rem
    "EXT2_DMA_STAT_TXN_UNDONE": (1 << 11),  # STAT[11]: rolled back via TXN_UNDO (RO)
    "EXT2_DMA_STAT_TXN_HELD":   (1 << 12),  # STAT[12]: checkpoint active (RO)
}

# Ext 3 Autonomous Fuzzer fault modes (EXT3_CTRL[6:4])
EXT3_FMODE = {
    "EXT3_FMODE_BITFLIP":       0,
    "EXT3_FMODE_STUCK0":        1,
    "EXT3_FMODE_STUCK1":        2,
    "EXT3_FMODE_CLK_STRETCH":   3,
    "EXT3_FMODE_PULSE_SHORTEN": 4,
    "EXT3_FMODE_FORCE_Z":       5,
}

# Ext 3 Simultaneous LA trigger modes (EXT3_CTRL[8:7])
EXT3_LATRIG = {
    "EXT3_LATRIG_OFF":      0,
    "EXT3_LATRIG_ON_COND":  1,
    "EXT3_LATRIG_ON_FAULT": 2,
    "EXT3_LATRIG_BOTH":     3,
}

# Logic Analyzer CSR_LA_STAT status bitmasks
LA_STAT_FLAGS = {
    "LA_STAT_ARMED":    (1 << 10),
    "LA_STAT_RUNNING":  (1 << 11),
    "LA_STAT_FULL":     (1 << 12),
    "LA_STAT_DONE":     (1 << 13),
    "LA_STAT_WRAPPED":  (1 << 15),
}

# CSR_FIFO_DROP_STAT (0x0F8) sticky RO/W1C bitmasks
FIFO_DROP_FLAGS = {
    "DROP_TX0":         (1 << 0),
    "DROP_TX1":         (1 << 1),
    "DROP_TX2":         (1 << 2),
    "DROP_TX3":         (1 << 3),
    "DROP_RX0":         (1 << 4),
    "DROP_RX1":         (1 << 5),
    "DROP_RX2":         (1 << 6),
    "DROP_RX3":         (1 << 7),
    "DROP_H2B":         (1 << 8),
    "DROP_B2H":         (1 << 9),
    "DMA_CFG_ERR0":     (1 << 10),
    "DMA_CFG_ERR1":     (1 << 11),
}


def encode_vliw(
    tx: int = 0,
    rx: int = 0,
    oe: int = 0,
    ss: int = 0,
    crc: int = 0,
    flow: int = 0,
    dly: int = 0,
    imm: int = 0,
) -> int:
    """Pack VLIW fields into an exact 32-bit instruction word."""
    assert 0 <= tx <= 0xF, f"tx out of range: {tx}"
    assert 0 <= rx <= 0x7, f"rx out of range: {rx}"
    assert 0 <= oe <= 0x7, f"oe out of range: {oe}"
    assert 0 <= ss <= 0x7, f"ss out of range: {ss}"
    assert 0 <= crc <= 0x3, f"crc out of range: {crc}"
    assert 0 <= flow <= 0xF, f"flow out of range: {flow}"
    assert 0 <= dly <= 0x7, f"dly out of range: {dly}"
    assert 0 <= imm <= 0x3FF, f"imm out of range: {imm}"
    return (
        ((tx & 0xF) << 28)
        | ((rx & 0x7) << 25)
        | ((oe & 0x7) << 22)
        | ((ss & 0x7) << 19)
        | ((crc & 0x3) << 17)
        | ((flow & 0xF) << 13)
        | ((dly & 0x7) << 10)
        | (imm & 0x3FF)
    )
