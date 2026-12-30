/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Hybrid — 4-Stage Pipelined Barrel-Threaded 32-bit VLIW Core
 *
 * Pipeline stages:
 *   IF  : Programmable 8-entry TDM wheel selects thread; fetches 32-bit VLIW
 *         instruction from dual 512x16 IHP SRAM macros (#1 LO + #2 HI);
 *         evaluates zero-overhead hardware RPT loop-back in IF (0 bubbles!).
 *   ID  : Captures SRAM A_DOUT instruction and advances to EX.
 *   EX  : Executes parallel {TX, RX, OE, SS, CRC, FLOW, DLY} VLIW bundle,
 *         updates per-thread TSR/RSR/X/Y/pins/flags, resolves branches/waits,
 *         and drives TX/RX FIFO pop/push.
 *   WB  : Pipelined CRC tap strobes and thread/host IRQ commit (off EX critical path).
 *
 * Supports:
 *   - 4 hardware thread contexts (128 x 32-bit instructions each = 512 x 32 total)
 *   - Programmable TDM wheel: [0,1,2,3] (15 MHz), [0,1,2] (20 MHz 10BASE-T FD),
 *     [0,1,0,2] (30/15/15 MHz), [0,0,0,0] (60 MHz Turbo)
 *   - 1-cycle hardware traps from Pin-CLC and Wildcard TCAM Reflex
 *   - Hardware open-drain enforcement per lane (~(oe & out))
 */
`default_nettype none

module braavos_v02_barrel_core (
    input  wire        clk,
    input  wire        rst,

    // Shared Bus — Thread CSRs (0x8000..0x807F) & TDM CSRs (0x80B4..0x80B6)
    input  wire        tcsr_we,
    input  wire        tcsr_re,
    input  wire [1:0]  tcsr_tid,
    input  wire [4:0]  tcsr_addr,
    input  wire [15:0] tcsr_wdata,
    output reg  [15:0] tcsr_rdata,

    input  wire        tdm_we,
    input  wire [1:0]  tdm_addr,     // 0=TDM_CFG, 1=TDM_WHEEL0, 2=TDM_WHEEL1
    input  wire [15:0] tdm_wdata,
    output reg  [15:0] tdm_rdata,

    // Global thread start / stop pulses
    input  wire [3:0]  g_start,
    input  wire [3:0]  g_stop,
    output wire [3:0]  t_running_o,

    // Shared Bus — Host Code SRAM R/W (0x4000..0x43FF, registered 1-cycle port)
    input  wire        host_code_en,
    input  wire        host_code_we,
    input  wire        host_code_hi,
    input  wire [8:0]  host_code_addr,
    input  wire [15:0] host_code_din,
    output wire [15:0] code_lo_dout,
    output wire [15:0] code_hi_dout,

    // Pin Front-End interface (4 threads x 4 lanes flattened)
    input  wire [15:0] lane_in_flat,
    output wire [15:0] lane_out_flat,
    output wire [15:0] lane_oe_flat,
    output wire [79:0] lane_in_sel_flat,

    // 1-cycle hardware trap inputs from Pin-CLC & TCAM Reflex
    input  wire [3:0]  clc_out,
    input  wire [3:0]  clc_fire,
    input  wire        tcam_trap_en,
    input  wire [1:0]  tcam_trap_tid,

    // CRC tap outputs (to braavos_crc 0 & 1)
    output reg  [3:0]  tx_crc_v,
    output reg  [3:0]  tx_crc_bit,
    output reg  [3:0]  rx_crc_v,
    output reg  [3:0]  rx_crc_bit,
    output reg  [3:0]  crc_init_tx,
    output reg  [3:0]  crc_init_rx,

    // Status / Event outputs for Byte-Engine & Host IRQ
    output wire [3:0]  t_irq_o,
    output wire [3:0]  t_rx_avail_o,
    output wire [3:0]  t_tx_space_o,
    output reg         core_host_irq_pulse,

    // Hardware Clock Recovery DPLL interface (2 units)
    input  wire [1:0]  dpll_avail,
    input  wire [1:0]  dpll_eof,
    output reg  [1:0]  dpll_pop,

    // Ext 2: 1-Cycle Thread Crossbar interface
    output reg  [3:0]  t_evt_pulse_o,
    input  wire [3:0]  xbar_wake,
    input  wire [3:0]  xbar_start,
    input  wire [3:0]  xbar_trap,

    // Ext 2: Autonomous Burst DMA <-> Thread TX/RX FIFO interface
    input  wire [3:0]  dma_tx_push,
    input  wire [15:0] dma_tx_wdata,
    output wire [3:0]  dma_tx_full,
    input  wire [3:0]  dma_rx_pop,
    output wire [3:0]  dma_rx_empty,
    output wire [63:0] dma_rx_rdata_flat,
    input  wire [3:0]  rxf_flush_i,
    input  wire [3:0]  txf_flush_i,
    output wire [11:0] txf_cnt_o,

    // v0.4.1 FIFO drop diagnostics (push & full per thread)
    output wire [3:0]  tx_drop_pulse_o,
    output wire [3:0]  rx_drop_pulse_o
);

`define V02_DEFS_SCOPED
`define V02_DEFS_CORE
`include "braavos_v02_defs.vh"
`undef V02_DEFS_CORE
`undef V02_DEFS_SCOPED

  // =========================================================================
  // Programmable 8-Entry TDM Schedule Wheel
  // =========================================================================
  reg [2:0]  wheel_len_m1;
  reg        wheel_en;
  reg [15:0] wheel0;         // slots 0..3: 4 bits each = {1'b0, valid, tid[1:0]}
  reg [15:0] wheel1;         // slots 4..7
  reg [2:0]  wheel_idx;

  reg [2:0]  cur_slot_enc;
  always @* begin
    case (wheel_idx)
      3'd0: cur_slot_enc = wheel0[2:0];
      3'd1: cur_slot_enc = wheel0[6:4];
      3'd2: cur_slot_enc = wheel0[10:8];
      3'd3: cur_slot_enc = wheel0[14:12];
      3'd4: cur_slot_enc = wheel1[2:0];
      3'd5: cur_slot_enc = wheel1[6:4];
      3'd6: cur_slot_enc = wheel1[10:8];
      default: cur_slot_enc = wheel1[14:12];
    endcase
  end

  wire       if_slot_valid = cur_slot_enc[2];
  wire [1:0] if_tid        = cur_slot_enc[1:0];

  always @* begin
    case (tdm_addr)
      2'd0: tdm_rdata = {5'd0, wheel_idx, 4'd0, wheel_en, wheel_len_m1};
      2'd1: tdm_rdata = wheel0;
      2'd2: tdm_rdata = wheel1;
      default: tdm_rdata = 16'd0;
    endcase
  end

  // =========================================================================
  // Per-Thread Architectural Contexts (4 Hardware Threads)
  // =========================================================================
  reg [3:0]  t_running;
  reg [3:0]  t_halted;
  reg [3:0]  t_irq;
  reg [3:0]  t_trap;
  reg [3:0]  t_flag_eof;
  reg [3:0]  t_flag_arb;
  reg [3:0]  t_rpt_en;
  reg [3:0]  t_rpt_en_arch;
  reg [3:0]  t_wait60_armed;
  reg [3:0]  t_wake_pend;

  wire [3:0] eff_start = g_start | xbar_start;

  reg [6:0]  t_pc       [0:3];
  reg [6:0]  t_start_pc [0:3];
  reg [6:0]  t_trap_pc  [0:3];
  reg [15:0] t_div      [0:3];
  reg [15:0] t_div_cnt  [0:3];
  reg [10:0] t_shift    [0:3];
  reg [15:0] t_lanecfg  [0:3];
  reg [9:0]  t_lanein0  [0:3];   // {lane1[4:0], lane0[4:0]}
  reg [9:0]  t_lanein1  [0:3];   // {lane3[4:0], lane2[4:0]}
  reg [15:0] t_tsr      [0:3];
  reg [15:0] t_rsr      [0:3];
  reg [4:0]  t_tx_cnt   [0:3];
  reg [4:0]  t_rx_cnt   [0:3];
  reg [15:0] t_x        [0:3];
  reg [15:0] t_y        [0:3];
  reg [3:0]  t_out      [0:3];
  reg [3:0]  t_oe       [0:3];
  reg [2:0]  t_dly_slots[0:3];
  reg [9:0]  t_wait60   [0:3];
  reg [6:0]  t_rpt_start[0:3];
  reg [6:0]  t_rpt_end  [0:3];
  reg [6:0]  t_rpt_cnt  [0:3];
  reg [6:0]  t_rpt_cnt_arch[0:3];
  reg [3:0]  t_prev_in  [0:3];
  reg [3:0]  t_edge_rise[0:3];
  reg [3:0]  t_edge_fall[0:3];

  assign t_running_o = t_running;
  assign t_irq_o     = t_irq;

  // =========================================================================
  // Per-Thread 4x16 TX & RX FIFOs (reusing braavos_fifo)
  // =========================================================================
  wire [15:0] txf_rdata [0:3];
  wire [3:0]  txf_empty, txf_full;
  wire [2:0]  txf_lvl   [0:3];
  reg  [3:0]  txf_pop;

  wire [15:0] rxf_rdata [0:3];
  wire [3:0]  rxf_empty, rxf_full;
  wire [2:0]  rxf_lvl   [0:3];
  reg  [3:0]  rxf_push;
  reg  [15:0] rxf_wdata;

  genvar gf;
  generate
    for (gf = 0; gf < 4; gf = gf + 1) begin : g_fifo
      wire        csr_tx_push  = tcsr_we & (tcsr_tid == gf) & (tcsr_addr == CSR_T_TXDATA);
      wire        csr_rx_pop   = tcsr_re & (tcsr_tid == gf) & (tcsr_addr == CSR_T_RXDATA);
      wire        eff_tx_push  = csr_tx_push | dma_tx_push[gf];
      wire [15:0] eff_tx_wdata = csr_tx_push ? tcsr_wdata : dma_tx_wdata;
      wire        eff_rx_pop   = csr_rx_pop  | dma_rx_pop[gf];

      braavos_fifo u_txf (
          .clk(clk), .rst(rst), .flush_i(txf_flush_i[gf]),
          .push(eff_tx_push), .wdata(eff_tx_wdata),
          .pop(txf_pop[gf]),  .rdata(txf_rdata[gf]),
          .empty(txf_empty[gf]), .full(txf_full[gf]), .level(txf_lvl[gf])
      );

      braavos_fifo u_rxf (
          .clk(clk), .rst(rst | eff_start[gf]), .flush_i(rxf_flush_i[gf]),
          .push(rxf_push[gf]), .wdata(rxf_wdata),
          .pop(eff_rx_pop),    .rdata(rxf_rdata[gf]),
          .empty(rxf_empty[gf]), .full(rxf_full[gf]), .level(rxf_lvl[gf])
      );

      assign t_rx_avail_o[gf]             = ~rxf_empty[gf];
      assign t_tx_space_o[gf]             = ~txf_full[gf];
      assign dma_tx_full[gf]              = txf_full[gf];
      assign txf_cnt_o[gf*3 +: 3]         = txf_lvl[gf];
      assign dma_rx_empty[gf]             = rxf_empty[gf];
      assign dma_rx_rdata_flat[gf*16 +: 16] = rxf_rdata[gf];
      assign tx_drop_pulse_o[gf]          = eff_tx_push & txf_full[gf];
      assign rx_drop_pulse_o[gf]          = rxf_push[gf] & rxf_full[gf];

      // Hardware open-drain enforcement per lane: ~(oe & out) when od_mask[k]==1
      wire [3:0] od_m = t_lanecfg[gf][3:0];
      assign lane_out_flat[gf*4 +: 4] = t_out[gf] & ~od_m;
      assign lane_oe_flat[gf*4 +: 4]  = (od_m & (t_oe[gf] & ~t_out[gf])) | (~od_m & t_oe[gf]);
      assign lane_in_sel_flat[gf*20 +: 20] = {t_lanein1[gf], t_lanein0[gf]};
    end
  endgenerate

  // =========================================================================
  // 1-Cycle Hardware Traps (from 60 MHz Pin-CLC, Wildcard TCAM, & Ext2 Crossbar)
  // =========================================================================
  wire [3:0] trap_req;
  genvar gt;
  generate
    for (gt = 0; gt < 4; gt = gt + 1) begin : g_trap
      assign trap_req[gt] = t_running[gt] & (
          ((clc_fire & t_lanecfg[gt][15:12]) != 4'd0) |
          (tcam_trap_en & (tcam_trap_tid == gt)) |
          xbar_trap[gt]
      );
    end
  endgenerate

  // =========================================================================
  // 512 x 32 Dual-SRAM Code Store (2x RM_IHPSG13_1P_512x16_c2_bm_bist)
  // =========================================================================
  // Pipeline registers (IF -> ID -> EX -> WB)
  reg        id_valid;
  reg [1:0]  id_tid;
  reg [6:0]  id_pc;

  reg        ex_valid;
  reg [1:0]  ex_tid;
  reg [6:0]  ex_pc;
  reg [31:0] ex_ir;

  // Forward declarations of EX control signals used by IF/ID flush & stall
  reg        ex_redirect;
  reg [6:0]  ex_redirect_pc;
  reg        ex_halt_now;
  reg        ex_flush_same;

  wire if_killed_by_ex = ex_flush_same && (ex_tid == if_tid);
  // Speculative code-SRAM read (A_WEN=0 never mutates SRAM): keep A_MEN shallow (~4 CMOS)
  // by omitting EX-stage flush, divider/delay compare, and trap muxes; Stage 1 gates id_valid
  // with full (!dly && !div && !trap_req && !if_killed_by_ex) so unused reads are squashed.
  wire if_can_fetch = wheel_en && (|t_running) && !host_code_en;

  wire [8:0] sram_code_addr = host_code_en ? host_code_addr : {if_tid, t_pc[if_tid]};
  wire       sram_lo_men    = host_code_en ? (~host_code_hi | ~host_code_we) : if_can_fetch;
  wire       sram_lo_wen    = host_code_en & host_code_we & ~host_code_hi;
  wire       sram_hi_men    = host_code_en ? ( host_code_hi | ~host_code_we) : if_can_fetch;
  wire       sram_hi_wen    = host_code_en & host_code_we &  host_code_hi;

  wire [15:0] sram_lo_dout, sram_hi_dout;

  RM_IHPSG13_1P_512x16_c2_bm_bist u_code_sram_lo (
      .A_CLK      (clk),
      .A_MEN      (sram_lo_men),
      .A_WEN      (sram_lo_wen),
      .A_REN      (~sram_lo_wen),
      .A_ADDR     (sram_code_addr),
      .A_DIN      (host_code_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_lo_dout),
      .A_BM       (16'hFFFF),
      .A_BIST_CLK (1'b0), .A_BIST_EN (1'b0), .A_BIST_MEN(1'b0),
      .A_BIST_WEN (1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (16'd0),.A_BIST_BM (16'd0)
  );

  RM_IHPSG13_1P_512x16_c2_bm_bist u_code_sram_hi (
      .A_CLK      (clk),
      .A_MEN      (sram_hi_men),
      .A_WEN      (sram_hi_wen),
      .A_REN      (~sram_hi_wen),
      .A_ADDR     (sram_code_addr),
      .A_DIN      (host_code_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_hi_dout),
      .A_BM       (16'hFFFF),
      .A_BIST_CLK (1'b0), .A_BIST_EN (1'b0), .A_BIST_MEN(1'b0),
      .A_BIST_WEN (1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (16'd0),.A_BIST_BM (16'd0)
  );

  assign code_lo_dout = sram_lo_dout;
  assign code_hi_dout = sram_hi_dout;

  wire [31:0] id_ir = {sram_hi_dout, sram_lo_dout};

  // =========================================================================
  // EX Stage Combinational Decode & Execution Datapath
  // =========================================================================
  wire [3:0] ex_tx   = ex_ir[31:28];
  wire [2:0] ex_rx   = ex_ir[27:25];
  wire [2:0] ex_oe   = ex_ir[24:22];
  wire [2:0] ex_ss   = ex_ir[21:19];
  wire [1:0] ex_crc  = ex_ir[18:17];
  wire [3:0] ex_flow = ex_ir[16:13];
  wire [2:0] ex_dly  = ex_ir[12:10];
  wire [9:0] ex_imm  = ex_ir[9:0];

  wire       ex_active = ex_valid && t_running[ex_tid] && !trap_req[ex_tid] && !eff_start[ex_tid];

  // Read active EX thread's state
  wire [3:0]  ex_lin       = lane_in_flat[ex_tid*4 +: 4];
  wire [10:0] ex_shift_cfg = t_shift[ex_tid];
  wire [3:0]  ex_tx_bm1    = ex_shift_cfg[3:0];
  wire [3:0]  ex_rx_bm1    = ex_shift_cfg[7:4];
  wire        ex_lsb       = ex_shift_cfg[8];
  wire        ex_autopull  = ex_shift_cfg[9];
  wire        ex_autopush  = ex_shift_cfg[10];

  wire [15:0] ex_tsr_cur   = t_tsr[ex_tid];
  wire [15:0] ex_rsr_cur   = t_rsr[ex_tid];
  wire [4:0]  ex_txc_cur   = t_tx_cnt[ex_tid];
  wire [4:0]  ex_rxc_cur   = t_rx_cnt[ex_tid];
  wire [15:0] ex_x_cur     = t_x[ex_tid];
  wire [15:0] ex_y_cur     = t_y[ex_tid];
  wire [3:0]  ex_out_cur   = t_out[ex_tid];
  wire [3:0]  ex_oe_cur    = t_oe[ex_tid];
  wire [3:0]  eff_txf_empty = txf_empty | txf_flush_i;
  wire [15:0] ex_txf_hd    = txf_rdata[ex_tid];
  wire        ex_txf_emp   = eff_txf_empty[ex_tid];
  wire [3:0]  ex_erise     = t_edge_rise[ex_tid];
  wire [3:0]  ex_efall     = t_edge_fall[ex_tid];
  wire [3:0]  ex_clc_mask  = t_lanecfg[ex_tid][15:12];
  wire [9:0]  ex_wait60_cur = t_wait60[ex_tid];

  wire        ex_tsr_bit   = ex_lsb ? ex_tsr_cur[0] : ex_tsr_cur[ex_tx_bm1];

  // Evaluate WAIT condition
  reg wait_met;
  always @* begin
    wait_met = 1'b1;
    case (ex_imm[9:7])
      WM_PIN_0:     wait_met = (ex_lin[ex_imm[1:0]] == 1'b0);
      WM_PIN_1:     wait_met = (ex_lin[ex_imm[1:0]] == 1'b1);
      WM_DIFF_ACT:  wait_met = (ex_lin[2] != ex_lin[3]);
      WM_TX_NEMPTY: wait_met = ~ex_txf_emp;
      WM_CLC:       wait_met = ((clc_out & ex_imm[3:0]) != 4'd0);
      WM_EDGE_RISE: wait_met = ex_erise[ex_imm[1:0]];
      WM_EDGE_FALL: wait_met = ex_efall[ex_imm[1:0]];
      WM_DIFF_IDLE: wait_met = (ex_lin[2] == ex_lin[3]);
    endcase
  end

  wire ex_dpll_u        = ex_imm[0];
  wire ex_dpll_have_bit = dpll_avail[ex_dpll_u];
  wire ex_dpll_is_eof   = ex_imm[1] && !ex_dpll_have_bit && dpll_eof[ex_dpll_u];
  wire ex_wake_ready    = t_wake_pend[ex_tid] | xbar_wake[ex_tid];

  reg ex_stall;
  reg ex_start_wait60;
  reg ex_clr_wait60;
  always @* begin
    ex_stall        = 1'b0;
    ex_start_wait60 = 1'b0;
    ex_clr_wait60   = 1'b0;
    if (ex_active) begin
      if (ex_flow == FLOW_WAIT && !wait_met) begin
        ex_stall = 1'b1;
      end else if (ex_flow == FLOW_PULL_WAIT && ex_txf_emp) begin
        ex_stall = 1'b1;
      end else if (ex_flow == FLOW_WAIT_60) begin
        if (!t_wait60_armed[ex_tid]) begin
          if (ex_imm != 10'd0) begin
            ex_stall        = 1'b1;
            ex_start_wait60 = 1'b1;
          end
        end else if (ex_wait60_cur != 10'd0) begin
          ex_stall = 1'b1;
        end else begin
          ex_clr_wait60 = 1'b1;
        end
      end else if (ex_flow == FLOW_WAIT_DPLL && !(ex_dpll_have_bit || ex_dpll_is_eof)) begin
        ex_stall = 1'b1;
      end else if (ex_flow == FLOW_EVT && ex_imm[9] && !ex_wake_ready) begin
        ex_stall = 1'b1;
      end
    end
  end

  wire ex_commit = ex_active && !ex_stall;

  // Next TX / OE / SS / TSR state
  reg [3:0]  next_out, next_oe;
  reg [15:0] next_tsr;
  reg [4:0]  next_txc;
  reg        do_tx_pop;

  wire [15:0] tsr_shifted = ex_lsb ? {1'b0, ex_tsr_cur[15:1]} : {ex_tsr_cur[14:0], 1'b0};
  wire [4:0]  txc_dec     = (ex_txc_cur != 5'd0) ? (ex_txc_cur - 5'd1) : 5'd0;

  always @* begin
    next_out  = ex_out_cur;
    next_oe   = ex_oe_cur;
    next_tsr  = ex_tsr_cur;
    next_txc  = ex_txc_cur;
    do_tx_pop = 1'b0;

    // 1. OE_OP (applied first, can be overridden by SS_OP or TX_IDLE_DIFF)
    case (ex_oe)
      OE_KEEP:     ;
      OE_L0_DRV:   next_oe[0]   = 1'b1;
      OE_L0_HIZ:   next_oe[0]   = 1'b0;
      OE_DIFF_DRV: next_oe[1:0] = 2'b11;
      OE_DIFF_HIZ: next_oe[1:0] = 2'b00;
      OE_L1_DRV:   next_oe[1]   = 1'b1;
      OE_L1_HIZ:   next_oe[1]   = 1'b0;
      OE_ALL_HIZ:  next_oe      = 4'b0000;
    endcase

    // 2. TX_OP
    case (ex_tx)
      TX_NOP: ;
      TX_TSR: begin
        next_out[0] = ex_tsr_bit;
        if (txc_dec == 5'd0 && ex_autopull && !ex_txf_emp) begin
          next_tsr  = ex_txf_hd;
          next_txc  = {1'b0, ex_tx_bm1} + 5'd1;
          do_tx_pop = 1'b1;
        end else begin
          next_tsr  = tsr_shifted;
          next_txc  = txc_dec;
        end
      end
      TX_TSR_PEEK: begin
        next_out[0] = ex_tsr_bit;
      end
      TX_TSR_INV: begin
        next_out[0] = ~ex_tsr_bit;
        if (txc_dec == 5'd0 && ex_autopull && !ex_txf_emp) begin
          next_tsr  = ex_txf_hd;
          next_txc  = {1'b0, ex_tx_bm1} + 5'd1;
          do_tx_pop = 1'b1;
        end else begin
          next_tsr  = tsr_shifted;
          next_txc  = txc_dec;
        end
      end
      TX_DIFF_PEEK: begin
        // IEEE 802.3 10BASE-T phase 1: 0->(1,0), 1->(0,1); guaranteed l1 == ~l0
        next_out[0] = ~ex_tsr_bit;
        next_out[1] =  ex_tsr_bit;
      end
      TX_DIFF_SHIFT: begin
        // IEEE 802.3 10BASE-T phase 2: 0->(0,1), 1->(1,0); guaranteed l1 == ~l0
        next_out[0] =  ex_tsr_bit;
        next_out[1] = ~ex_tsr_bit;
        if (txc_dec == 5'd0 && ex_autopull && !ex_txf_emp) begin
          next_tsr  = ex_txf_hd;
          next_txc  = {1'b0, ex_tx_bm1} + 5'd1;
          do_tx_pop = 1'b1;
        end else begin
          next_tsr  = tsr_shifted;
          next_txc  = txc_dec;
        end
      end
      TX_C0:       next_out[0] = 1'b0;
      TX_C1:       next_out[0] = 1'b1;
      TX_TOG:      next_out[0] = ~ex_out_cur[0];
      TX_SE0:      next_out[1:0] = 2'b00;
      TX_DIFF_J:   next_out[1:0] = 2'b01; // l0=1, l1=0
      TX_DIFF_K:   next_out[1:0] = 2'b10; // l0=0, l1=1
      TX_PULL: begin
        if (!ex_txf_emp) begin
          next_tsr  = ex_txf_hd;
          next_txc  = {1'b0, ex_tx_bm1} + 5'd1;
          do_tx_pop = 1'b1;
        end
      end
      TX_L2_0:     next_out[2] = 1'b0;
      TX_L2_1:     next_out[2] = 1'b1;
      TX_IDLE_DIFF: begin
        next_out[1:0] = 2'b00;
        next_oe[1:0]  = 2'b00;
      end
    endcase

    // FLOW_PULL_WAIT also pulls TSR when FIFO non-empty
    if (ex_flow == FLOW_PULL_WAIT && !ex_txf_emp) begin
      next_tsr  = ex_txf_hd;
      next_txc  = {1'b0, ex_tx_bm1} + 5'd1;
      do_tx_pop = 1'b1;
    end

    // 3. SS_OP (simultaneous side-set on lane 1 or lane 3)
    case (ex_ss)
      SS_NONE:   ;
      SS_L1_0:   begin next_out[1] = 1'b0; next_oe[1] = 1'b1; end
      SS_L1_1:   begin next_out[1] = 1'b1; next_oe[1] = 1'b1; end
      SS_L1_TOG: begin next_out[1] = ~ex_out_cur[1]; next_oe[1] = 1'b1; end
      SS_L3_0:   begin next_out[3] = 1'b0; next_oe[3] = 1'b1; end
      SS_L3_1:   begin next_out[3] = 1'b1; next_oe[3] = 1'b1; end
      SS_L1_HIZ: begin next_oe[1]  = 1'b0; end
      SS_L1_OD0: begin next_out[1] = 1'b0; next_oe[1] = 1'b1; end
    endcase
  end

  // Next RX / RSR / EOF / ARB state
  reg [15:0] next_rsr;
  reg [4:0]  next_rxc;
  reg        next_eof, next_arb;
  reg        do_rx_push;
  reg [15:0] rx_push_val;
  reg        rx_samp_bit;
  reg        rx_did_samp;

  wire [15:0] rsr_lsb_mask = (16'd1 << ex_rx_bm1);
  wire [4:0]  rx_target_cnt = {1'b0, ex_rx_bm1} + 5'd1;

  always @* begin
    next_rsr    = ex_rsr_cur;
    next_rxc    = ex_rxc_cur;
    next_eof    = t_flag_eof[ex_tid];
    next_arb    = t_flag_arb[ex_tid];
    do_rx_push  = 1'b0;
    rx_push_val = ex_rsr_cur;
    rx_samp_bit = 1'b0;
    rx_did_samp = 1'b0;

    case (ex_rx)
      RX_NOP: ;
      RX_SAMP_L0: begin
        rx_samp_bit = ex_lin[0];
        rx_did_samp = 1'b1;
      end
      RX_SAMP_L2: begin
        rx_samp_bit = ex_lin[2];
        rx_did_samp = 1'b1;
      end
      RX_SAMP_DIFF: begin
        if (ex_lin[2] == ex_lin[3]) begin
          next_eof = 1'b1;
        end else begin
          next_eof    = 1'b0;
          rx_samp_bit = ex_lin[2];
          rx_did_samp = 1'b1;
        end
      end
      RX_PUSH: begin
        do_rx_push  = 1'b1;
        rx_push_val = ex_rsr_cur;
        next_rsr    = 16'd0;
        next_rxc    = 5'd0;
      end
      RX_SAMP_L0_INV: begin
        rx_samp_bit = ~ex_lin[0];
        rx_did_samp = 1'b1;
      end
      RX_CLR: begin
        next_rsr = 16'd0;
        next_rxc = 5'd0;
      end
      RX_ARB_CHK: begin
        next_arb = (ex_lin[0] != ex_out_cur[0]);
      end
    endcase

    if (ex_flow == FLOW_WAIT_DPLL) begin
      if (ex_dpll_have_bit) begin
        next_eof = 1'b0;
      end else if (ex_dpll_is_eof) begin
        next_eof    = 1'b1;
        rx_did_samp = 1'b0;
      end
    end

    if (rx_did_samp) begin
      if (ex_lsb) begin
        next_rsr = ({1'b0, ex_rsr_cur[15:1]} & ~rsr_lsb_mask) | (rx_samp_bit ? rsr_lsb_mask : 16'd0);
      end else begin
        next_rsr = {ex_rsr_cur[14:0], rx_samp_bit};
      end
      if ((ex_rxc_cur + 5'd1) >= rx_target_cnt && ex_autopush) begin
        do_rx_push  = 1'b1;
        rx_push_val = next_rsr;
        next_rsr    = 16'd0;
        next_rxc    = 5'd0;
      end else begin
        next_rxc = ex_rxc_cur + 5'd1;
      end
    end
  end

  // Evaluate JFLAG & FLOW control
  reg jflag_hit;
  always @* begin
    case (ex_imm[9:7])
      JF_EOF:       jflag_hit = next_eof;
      JF_NOT_EOF:   jflag_hit = ~next_eof;
      JF_ARB:       jflag_hit = next_arb;
      JF_TX_EMPTY:  jflag_hit = ex_txf_emp;
      JF_TX_NEMPTY: jflag_hit = ~ex_txf_emp;
      JF_TSR_HAS:   jflag_hit = (next_txc != 5'd0);
      JF_DIFF_IDLE: jflag_hit = (ex_lin[2] == ex_lin[3]);
      JF_CLC_HIT:   jflag_hit = ((clc_out & ex_clc_mask) != 4'd0);
    endcase
  end

  reg        ex_branch_taken;
  reg [6:0]  ex_branch_tgt;
  reg [15:0] next_x, next_y;
  reg        ex_set_rpt;
  reg        ex_set_irq;
  reg        ex_set_host_irq;

  always @* begin
    ex_branch_taken = 1'b0;
    ex_branch_tgt   = ex_imm[6:0];
    next_x          = ex_x_cur;
    next_y          = ex_y_cur;
    ex_set_rpt      = 1'b0;
    ex_set_irq      = 1'b0;
    ex_set_host_irq = 1'b0;
    ex_halt_now     = 1'b0;

    if (ex_commit) begin
      case (ex_flow)
        FLOW_NEXT: ;
        FLOW_JMP: begin
          ex_branch_taken = 1'b1;
        end
        FLOW_JNZ_X: begin
          if (ex_x_cur != 16'd0) begin
            next_x          = ex_x_cur - 16'd1;
            ex_branch_taken = 1'b1;
          end
        end
        FLOW_JNZ_Y: begin
          if (ex_y_cur != 16'd0) begin
            next_y          = ex_y_cur - 16'd1;
            ex_branch_taken = 1'b1;
          end
        end
        FLOW_JPIN: begin
          if (ex_lin[ex_imm[8:7]] == ex_imm[9]) begin
            ex_branch_taken = 1'b1;
          end
        end
        FLOW_JFLAG: begin
          if (jflag_hit) begin
            ex_branch_taken = 1'b1;
          end
        end
        FLOW_RPT: ;
        FLOW_SET_X: begin
          next_x = {6'd0, ex_imm};
        end
        FLOW_SET_Y: begin
          next_y = {6'd0, ex_imm};
        end
        FLOW_IRQ: begin
          ex_set_irq      = 1'b1;
          ex_set_host_irq = ex_imm[0];
        end
        FLOW_HALT: ;
        default: ;
      endcase
    end
    // FLOW_RPT and FLOW_HALT never stall, so ex_active implies ex_commit (keeps RPT off ex_stall cone)
    if (ex_active) begin
      ex_set_rpt  = (ex_flow == FLOW_RPT);
      ex_halt_now = (ex_flow == FLOW_HALT);
    end
  end

  // Architectural FLOW_RPT parameters and rollback controls
  wire [6:0] rpt_cnt_src     = (ex_imm[6:0] != 7'd0) ? ex_imm[6:0] : ex_x_cur[6:0];
  wire [6:0] ex_rpt_start_w  = ex_pc + 7'd1;
  wire [6:0] ex_rpt_end_w    = ex_pc + 7'd1 + {4'd0, ex_imm[9:7]};
  wire [6:0] ex_rpt_cnt_init = (rpt_cnt_src > 7'd1) ? (rpt_cnt_src - 7'd1) : 7'd0;
  wire       ex_rpt_en_init  = (rpt_cnt_src > 7'd1);

  wire       arch_rpt_en_cur  = t_rpt_en_arch[ex_tid];
  wire [6:0] arch_rpt_cnt_cur = t_rpt_cnt_arch[ex_tid];
  wire [6:0] ex_rpt_start_cur = t_rpt_start[ex_tid];
  wire       ex_rpt_end_hit   = arch_rpt_en_cur && (ex_pc == t_rpt_end[ex_tid]);
  wire       arch_rpt_dec_en  = (arch_rpt_cnt_cur > 7'd1);
  wire [6:0] arch_rpt_dec_cnt = arch_rpt_dec_en ? (arch_rpt_cnt_cur - 7'd1) : 7'd0;

  wire       commit_arch_rpt_en  = (ex_halt_now || ex_branch_taken) ? 1'b0 :
                                   ex_set_rpt                       ? ex_rpt_en_init :
                                   ex_rpt_end_hit                   ? arch_rpt_dec_en :
                                                                      arch_rpt_en_cur;
  wire [6:0] commit_arch_rpt_cnt = ex_set_rpt     ? ex_rpt_cnt_init :
                                   ex_rpt_end_hit ? arch_rpt_dec_cnt :
                                                    arch_rpt_cnt_cur;
  wire       next_arch_rpt_en    = ex_stall ? arch_rpt_en_cur  : commit_arch_rpt_en;
  wire [6:0] next_arch_rpt_cnt   = ex_stall ? arch_rpt_cnt_cur : commit_arch_rpt_cnt;

  wire ex_dly_flush       = (ex_dly != 3'd0) && ((id_valid && (id_tid == ex_tid)) || (if_tid == ex_tid));
  wire ex_rpt_1inst_flush = ex_set_rpt && ex_rpt_en_init && (ex_imm[9:7] == 3'd0) &&
                            id_valid && (id_tid == ex_tid) && (id_pc == ex_rpt_start_w);

  // Determine redirect / flush signals for IF & ID (needed in d=1 Turbo or d=2)
  always @* begin
    ex_redirect    = 1'b0;
    ex_redirect_pc = ex_pc;
    ex_flush_same  = 1'b0;
    if (ex_active) begin
      if (ex_stall) begin
        ex_redirect    = 1'b1;
        ex_redirect_pc = ex_pc;
        ex_flush_same  = 1'b1;
      end else if (ex_branch_taken) begin
        ex_redirect    = 1'b1;
        ex_redirect_pc = ex_branch_tgt;
        ex_flush_same  = 1'b1;
      end else if (ex_halt_now) begin
        ex_flush_same  = 1'b1;
      end else if (ex_dly_flush) begin
        // In fast wheel modes (d<=2), flush younger same-thread insns before delay
        ex_redirect    = 1'b1;
        ex_redirect_pc = (!ex_set_rpt && ex_rpt_end_hit) ? ex_rpt_start_cur : (ex_pc + 7'd1);
        ex_flush_same  = 1'b1;
      end else if (ex_rpt_1inst_flush) begin
        // In d=1 Turbo, 1-instruction RPT body was already fetched in ID before FLOW_RPT reached EX
        ex_redirect    = 1'b1;
        ex_redirect_pc = ex_rpt_start_w;
        ex_flush_same  = 1'b1;
      end
    end
  end

  // Drive FIFO pop/push, DPLL pop, and Crossbar event pulses combinationally from EX commit
  always @* begin
    txf_pop       = 4'b0000;
    rxf_push      = 4'b0000;
    rxf_wdata     = rx_push_val;
    dpll_pop      = 2'b00;
    t_evt_pulse_o = 4'b0000;
    if (ex_commit) begin
      txf_pop[ex_tid]  = do_tx_pop & ~txf_flush_i[ex_tid];
      rxf_push[ex_tid] = do_rx_push;
      if (ex_flow == FLOW_WAIT_DPLL && ex_dpll_have_bit)
        dpll_pop[ex_dpll_u] = 1'b1;
      if (ex_flow == FLOW_EVT && !ex_imm[9])
        t_evt_pulse_o[ex_tid] = 1'b1;
    end
  end

  // =========================================================================
  // Thread CSR Read Mux
  // =========================================================================
  wire [6:0]  r_pc       = t_pc[tcsr_tid];
  wire [6:0]  r_trap_pc  = t_trap_pc[tcsr_tid];
  wire [6:0]  r_start_pc = t_start_pc[tcsr_tid];
  wire [15:0] r_div      = t_div[tcsr_tid];
  wire [10:0] r_shift    = t_shift[tcsr_tid];
  wire [15:0] r_lanecfg  = t_lanecfg[tcsr_tid];
  wire [9:0]  r_lanein0  = t_lanein0[tcsr_tid];
  wire [9:0]  r_lanein1  = t_lanein1[tcsr_tid];
  wire [2:0]  r_txf_lvl  = txf_lvl[tcsr_tid];
  wire [2:0]  r_rxf_lvl  = rxf_lvl[tcsr_tid];
  wire [15:0] r_rxf_rd   = rxf_rdata[tcsr_tid];
  wire [15:0] r_x        = t_x[tcsr_tid];
  wire [15:0] r_y        = t_y[tcsr_tid];
  wire [4:0]  r_rx_cnt   = t_rx_cnt[tcsr_tid];
  wire [4:0]  r_tx_cnt   = t_tx_cnt[tcsr_tid];

  always @* begin
    tcsr_rdata = 16'd0;
    case (tcsr_addr)
      CSR_T_CTRL:    tcsr_rdata = {1'b0, r_pc, t_trap[tcsr_tid], t_irq[tcsr_tid],
                                   rxf_full[tcsr_tid], rxf_empty[tcsr_tid],
                                   txf_full[tcsr_tid], txf_empty[tcsr_tid],
                                   t_halted[tcsr_tid], t_running[tcsr_tid]};
      CSR_T_PC_CFG:  tcsr_rdata = {1'b0, r_trap_pc, 1'b0, r_start_pc};
      CSR_T_DIV:     tcsr_rdata = r_div;
      CSR_T_SHIFT:   tcsr_rdata = {5'd0, r_shift};
      CSR_T_LANECFG: tcsr_rdata = r_lanecfg;
      CSR_T_LANEIN0: tcsr_rdata = {3'd0, r_lanein0[9:5], 3'd0, r_lanein0[4:0]};
      CSR_T_LANEIN1: tcsr_rdata = {3'd0, r_lanein1[9:5], 3'd0, r_lanein1[4:0]};
      CSR_T_TXDATA:  tcsr_rdata = {10'd0, r_txf_lvl, r_rxf_lvl};
      CSR_T_RXDATA:  tcsr_rdata = r_rxf_rd;
      CSR_T_XREG:    tcsr_rdata = r_x;
      CSR_T_YREG:    tcsr_rdata = r_y;
      CSR_T_STATUS:  tcsr_rdata = {t_trap[tcsr_tid], t_irq[tcsr_tid],
                                   t_flag_arb[tcsr_tid], t_flag_eof[tcsr_tid],
                                   t_wait60_armed[tcsr_tid], t_rpt_en[tcsr_tid],
                                   r_rx_cnt, r_tx_cnt};
      default:       tcsr_rdata = 16'd0;
    endcase
  end

  // =========================================================================
  // Sequential Pipeline & Thread Context Updates
  // =========================================================================
  integer i;
  wire       if_fwd_rpt      = ex_set_rpt && (ex_tid == if_tid);
  wire       eff_rpt_en      = if_fwd_rpt ? ex_rpt_en_init  : t_rpt_en[if_tid];
  wire [6:0] eff_rpt_start   = if_fwd_rpt ? ex_rpt_start_w  : t_rpt_start[if_tid];
  wire [6:0] eff_rpt_end     = if_fwd_rpt ? ex_rpt_end_w    : t_rpt_end[if_tid];
  wire [6:0] eff_rpt_cnt     = if_fwd_rpt ? ex_rpt_cnt_init : t_rpt_cnt[if_tid];
  wire       if_will_fetch   = wheel_en && if_slot_valid && t_running[if_tid] &&
                               !host_code_en && !trap_req[if_tid] && !if_killed_by_ex &&
                               (t_dly_slots[if_tid] == 3'd0) && (t_div_cnt[if_tid] == 16'd0);
  wire       if_used_fwd_rpt = if_will_fetch && if_fwd_rpt && eff_rpt_en && (t_pc[if_tid] == eff_rpt_end);

  always @(posedge clk) begin
    if (rst) begin
      wheel_len_m1 <= 3'd3;           // default 4-slot wheel [0,1,2,3]
      wheel_en     <= 1'b1;
      wheel0       <= 16'h7654;       // slot0=T0(v), slot1=T1(v), slot2=T2(v), slot3=T3(v)
      wheel1       <= 16'h0000;
      wheel_idx    <= 3'd0;

      id_valid     <= 1'b0; id_tid <= 2'd0; id_pc <= 7'd0;
      ex_valid     <= 1'b0; ex_tid <= 2'd0; ex_pc <= 7'd0; ex_ir <= 32'd0;

      tx_crc_v     <= 4'd0; tx_crc_bit  <= 4'd0;
      rx_crc_v     <= 4'd0; rx_crc_bit  <= 4'd0;
      crc_init_tx  <= 4'd0; crc_init_rx <= 4'd0;
      core_host_irq_pulse <= 1'b0;

      t_running      <= 4'd0;
      t_halted       <= 4'd0;
      t_irq          <= 4'd0;
      t_trap         <= 4'd0;
      t_flag_eof     <= 4'd0;
      t_flag_arb     <= 4'd0;
      t_rpt_en       <= 4'd0;
      t_rpt_en_arch  <= 4'd0;
      t_wait60_armed <= 4'd0;
      t_wake_pend    <= 4'd0;

      for (i = 0; i < 4; i = i + 1) begin
        t_pc[i]        <= 7'd0;
        t_start_pc[i]  <= 7'd0;
        t_trap_pc[i]   <= 7'd0;
        t_div[i]       <= 16'd0;
        t_div_cnt[i]   <= 16'd0;
        t_shift[i]     <= 11'h077;    // default 8b TX/RX, MSB-first
        t_lanecfg[i]   <= 16'd0;
        t_lanein0[i]   <= 10'd0;
        t_lanein1[i]   <= 10'd0;
        t_tsr[i]       <= 16'd0;
        t_rsr[i]       <= 16'd0;
        t_tx_cnt[i]    <= 5'd0;
        t_rx_cnt[i]    <= 5'd0;
        t_x[i]         <= 16'd0;
        t_y[i]         <= 16'd0;
        t_out[i]       <= 4'd0;
        t_oe[i]        <= 4'd0;
        t_dly_slots[i] <= 3'd0;
        t_wait60[i]    <= 10'd0;
        t_rpt_start[i] <= 7'd0;
        t_rpt_end[i]   <= 7'd0;
        t_rpt_cnt[i]   <= 7'd0;
        t_rpt_cnt_arch[i] <= 7'd0;
        t_prev_in[i]   <= 4'd0;
        t_edge_rise[i] <= 4'd0;
        t_edge_fall[i] <= 4'd0;
      end
    end else begin
      // ---------------------------------------------------------------------
      // WB Stage defaults (1-cycle pulses for CRC tap & host IRQ)
      // ---------------------------------------------------------------------
      tx_crc_v    <= 4'd0;
      rx_crc_v    <= 4'd0;
      crc_init_tx <= 4'd0;
      crc_init_rx <= 4'd0;
      core_host_irq_pulse <= 1'b0;

      // ---------------------------------------------------------------------
      // TDM Wheel advance
      // ---------------------------------------------------------------------
      if (wheel_en) begin
        if (wheel_idx >= wheel_len_m1)
          wheel_idx <= 3'd0;
        else
          wheel_idx <= wheel_idx + 3'd1;
      end

      // ---------------------------------------------------------------------
      // 60 MHz per-thread background services (edges + wait60 timers + wake)
      // ---------------------------------------------------------------------
      t_wake_pend <= t_wake_pend | xbar_wake;
      for (i = 0; i < 4; i = i + 1) begin
        t_prev_in[i]   <= lane_in_flat[i*4 +: 4];
        t_edge_rise[i] <= t_edge_rise[i] | ( lane_in_flat[i*4 +: 4] & ~t_prev_in[i]);
        t_edge_fall[i] <= t_edge_fall[i] | (~lane_in_flat[i*4 +: 4] &  t_prev_in[i]);
        if (t_wait60[i] != 10'd0)
          t_wait60[i] <= t_wait60[i] - 10'd1;
      end

      // ---------------------------------------------------------------------
      // Stage 1 (IF -> ID)
      // ---------------------------------------------------------------------
      if (wheel_en && if_slot_valid && t_running[if_tid] && !host_code_en && !trap_req[if_tid] && !eff_start[if_tid] && !if_killed_by_ex) begin
        if (t_dly_slots[if_tid] != 3'd0) begin
          t_dly_slots[if_tid] <= t_dly_slots[if_tid] - 3'd1;
          id_valid <= 1'b0;
        end else if (t_div_cnt[if_tid] != 16'd0) begin
          t_div_cnt[if_tid] <= t_div_cnt[if_tid] - 16'd1;
          id_valid <= 1'b0;
        end else begin
          // Issue fetch!
          id_valid <= 1'b1;
          id_tid   <= if_tid;
          id_pc    <= t_pc[if_tid];
          t_div_cnt[if_tid] <= t_div[if_tid];
          // Zero-overhead RPT loop-back in IF (with EX-to-IF forwarding for d=1 Turbo!)
          if (eff_rpt_en && (t_pc[if_tid] == eff_rpt_end)) begin
            t_pc[if_tid] <= eff_rpt_start;
            if (eff_rpt_cnt <= 7'd1) begin
              t_rpt_en[if_tid]  <= 1'b0;
              t_rpt_cnt[if_tid] <= 7'd0;
            end else begin
              t_rpt_cnt[if_tid] <= eff_rpt_cnt - 7'd1;
            end
          end else begin
            t_pc[if_tid] <= t_pc[if_tid] + 7'd1;
          end
        end
      end else begin
        id_valid <= 1'b0;
      end

      // ---------------------------------------------------------------------
      // Stage 2 (ID -> EX)
      // ---------------------------------------------------------------------
      if (id_valid && t_running[id_tid] && !trap_req[id_tid] && !eff_start[id_tid] && !(ex_flush_same && ex_tid == id_tid)) begin
        ex_valid <= 1'b1;
        ex_tid   <= id_tid;
        ex_pc    <= id_pc;
        ex_ir    <= id_ir;
      end else begin
        ex_valid <= 1'b0;
      end

      // ---------------------------------------------------------------------
      // Stage 3 (EX -> WB)
      // ---------------------------------------------------------------------
      if (ex_active) begin
        if (ex_start_wait60) begin
          t_wait60[ex_tid]       <= ex_imm;
          t_wait60_armed[ex_tid] <= 1'b1;
        end else if (ex_clr_wait60) begin
          t_wait60_armed[ex_tid] <= 1'b0;
        end

        // Update architectural repeat state strictly on EX commit (preserved on stall)
        t_rpt_en_arch[ex_tid]  <= next_arch_rpt_en;
        t_rpt_cnt_arch[ex_tid] <= next_arch_rpt_cnt;

        if (ex_redirect) begin
          t_pc[ex_tid] <= ex_redirect_pc;
        end

        // Restore speculative RPT state from committed architectural state on EX stall/redirect/flush
        if (ex_flush_same) begin
          t_rpt_en[ex_tid] <= next_arch_rpt_en;
        end
        if (ex_stall || ex_dly_flush || ex_rpt_1inst_flush) begin
          t_rpt_cnt[ex_tid] <= next_arch_rpt_cnt;
        end

        if (ex_commit) begin
          t_out[ex_tid]      <= next_out;
          t_oe[ex_tid]       <= next_oe;
          t_tsr[ex_tid]      <= next_tsr;
          t_tx_cnt[ex_tid]   <= next_txc;
          t_rsr[ex_tid]      <= next_rsr;
          t_rx_cnt[ex_tid]   <= next_rxc;
          t_flag_eof[ex_tid] <= next_eof;
          t_flag_arb[ex_tid] <= next_arb;
          t_x[ex_tid]        <= next_x;
          t_y[ex_tid]        <= next_y;

          // Clear latched edge consumed by FLOW_WAIT / wake consumed by FLOW_EVT
          if (ex_flow == FLOW_WAIT && ex_imm[9:7] == WM_EDGE_RISE)
            t_edge_rise[ex_tid][ex_imm[1:0]] <= 1'b0;
          if (ex_flow == FLOW_WAIT && ex_imm[9:7] == WM_EDGE_FALL)
            t_edge_fall[ex_tid][ex_imm[1:0]] <= 1'b0;
          if (ex_flow == FLOW_EVT && ex_imm[9])
            t_wake_pend[ex_tid] <= 1'b0;

          if (ex_dly != 3'd0)
            t_dly_slots[ex_tid] <= ex_dly;

          if (ex_set_rpt) begin
            t_rpt_start[ex_tid] <= ex_rpt_start_w;
            t_rpt_end[ex_tid]   <= ex_rpt_end_w;
            if (!ex_flush_same) begin
              if (if_used_fwd_rpt) begin
                // IF already consumed the 1st loop-back this cycle!
                t_rpt_en[ex_tid]  <= (ex_rpt_cnt_init > 7'd1);
                t_rpt_cnt[ex_tid] <= (ex_rpt_cnt_init > 7'd1) ? (ex_rpt_cnt_init - 7'd1) : 7'd0;
              end else if (ex_rpt_en_init) begin
                t_rpt_en[ex_tid]  <= 1'b1;
                t_rpt_cnt[ex_tid] <= ex_rpt_cnt_init;
              end else begin
                t_rpt_en[ex_tid]  <= 1'b0;
                t_rpt_cnt[ex_tid] <= 7'd0;
              end
            end
          end

          if (ex_set_irq) begin
            t_irq[ex_tid] <= 1'b1;
            if (ex_set_host_irq) core_host_irq_pulse <= 1'b1;
          end

          if (ex_halt_now) begin
            t_running[ex_tid] <= 1'b0;
            t_halted[ex_tid]  <= 1'b1;
            t_rpt_en[ex_tid]  <= 1'b0;
          end

          // WB stage registered CRC tap strobes
          case (ex_crc)
            CRC_NONE: ;
            CRC_TX: begin
              tx_crc_v[ex_tid]   <= 1'b1;
              tx_crc_bit[ex_tid] <= ex_tsr_bit;
            end
            CRC_RX: begin
              if (rx_did_samp) begin
                rx_crc_v[ex_tid]   <= 1'b1;
                rx_crc_bit[ex_tid] <= rx_samp_bit;
              end
            end
            CRC_INIT: begin
              crc_init_tx[ex_tid] <= 1'b1;
              crc_init_rx[ex_tid] <= 1'b1;
            end
          endcase
        end
      end

      // ---------------------------------------------------------------------
      // 1-Cycle Hardware Trap Override (highest priority over EX/IF!)
      // ---------------------------------------------------------------------
      for (i = 0; i < 4; i = i + 1) begin
        if (trap_req[i]) begin
          t_trap[i]         <= 1'b1;
          t_pc[i]           <= t_trap_pc[i];
          t_rpt_en[i]       <= 1'b0;
          t_rpt_cnt[i]      <= 7'd0;
          t_rpt_en_arch[i]  <= 1'b0;
          t_rpt_cnt_arch[i] <= 7'd0;
          t_dly_slots[i]    <= 3'd0;
          t_wait60[i]       <= 10'd0;
          t_wait60_armed[i] <= 1'b0;
        end
      end

      // ---------------------------------------------------------------------
      // Global Start / Stop
      // ---------------------------------------------------------------------
      for (i = 0; i < 4; i = i + 1) begin
        if (g_stop[i]) begin
          t_running[i] <= 1'b0;
        end
        if (eff_start[i]) begin
          t_running[i]      <= 1'b1;
          t_halted[i]       <= 1'b0;
          t_irq[i]          <= 1'b0;
          t_trap[i]         <= 1'b0;
          t_flag_eof[i]     <= 1'b0;
          t_flag_arb[i]     <= 1'b0;
          t_pc[i]           <= t_start_pc[i];
          t_div_cnt[i]      <= 16'd0;
          t_dly_slots[i]    <= 3'd0;
          t_wait60[i]       <= 10'd0;
          t_wait60_armed[i] <= 1'b0;
          t_wake_pend[i]    <= 1'b0;
          t_rpt_en[i]       <= 1'b0;
          t_rpt_cnt[i]      <= 7'd0;
          t_rpt_en_arch[i]  <= 1'b0;
          t_rpt_cnt_arch[i] <= 7'd0;
          t_tsr[i]          <= 16'd0;
          t_rsr[i]          <= 16'd0;
          t_tx_cnt[i]       <= 5'd0;
          t_rx_cnt[i]       <= 5'd0;
          t_out[i]          <= t_lanecfg[i][7:4];
          t_oe[i]           <= t_lanecfg[i][11:8];
          t_edge_rise[i]    <= 4'd0;
          t_edge_fall[i]    <= 4'd0;
        end
      end

      // ---------------------------------------------------------------------
      // Host / Byte-Engine CSR Writes
      // ---------------------------------------------------------------------
      if (tdm_we) begin
        case (tdm_addr)
          2'd0: begin
            wheel_len_m1 <= tdm_wdata[2:0];
            wheel_en     <= tdm_wdata[3];
            wheel_idx    <= 3'd0;
          end
          2'd1: wheel0 <= tdm_wdata;
          2'd2: wheel1 <= tdm_wdata;
          default: ;
        endcase
      end

      if (tcsr_we) begin
        case (tcsr_addr)
          CSR_T_CTRL: begin
            t_running[tcsr_tid] <= tcsr_wdata[0];
            if (tcsr_wdata[6]) t_irq[tcsr_tid]  <= (ex_set_irq && (ex_tid == tcsr_tid));             // W1C (preserves same-cycle FLOW_IRQ)
            if (tcsr_wdata[7]) t_trap[tcsr_tid] <= (trap_req[tcsr_tid] && !eff_start[tcsr_tid]);     // W1C (preserves same-cycle HW trap)
          end
          CSR_T_PC_CFG: begin
            t_start_pc[tcsr_tid] <= tcsr_wdata[6:0];
            t_trap_pc[tcsr_tid]  <= tcsr_wdata[14:8];
          end
          CSR_T_DIV:     t_div[tcsr_tid]     <= tcsr_wdata;
          CSR_T_SHIFT:   t_shift[tcsr_tid]   <= tcsr_wdata[10:0];
          CSR_T_LANECFG: begin
            t_lanecfg[tcsr_tid] <= tcsr_wdata;
            if (!t_running[tcsr_tid]) begin
              t_out[tcsr_tid] <= tcsr_wdata[7:4];
              t_oe[tcsr_tid]  <= tcsr_wdata[11:8];
            end
          end
          CSR_T_LANEIN0: t_lanein0[tcsr_tid] <= {tcsr_wdata[12:8], tcsr_wdata[4:0]};
          CSR_T_LANEIN1: t_lanein1[tcsr_tid] <= {tcsr_wdata[12:8], tcsr_wdata[4:0]};
          CSR_T_XREG:    t_x[tcsr_tid]       <= tcsr_wdata;
          CSR_T_YREG:    t_y[tcsr_tid]       <= tcsr_wdata;
          default: ;
        endcase
      end
    end
  end

endmodule
