/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Hybrid — 60 MHz Pin Front-End
 *   - Programmable Pin Crossbar (4 threads x 4 lanes <-> 14 output pins + 24 inputs)
 *   - 4x 4-Input LUT Pin-CLC with sustain counter & 1-cycle trap pulses
 *   - 6-Rule Wildcard TCAM Reflex Accelerator (16-bit ternary key, 1-cycle pin override,
 *     mini-state machine, thread trap, and timestamp capture — bypasses TDM slot latency!)
 *   - 24-bit 60 MHz Hardware Timestamp Counter & Event Capture
 */
`default_nettype none

module braavos_v02_pin_fe (
    input  wire        clk,
    input  wire        rst,
    input  wire        tmr_rst,

    // Synchronised / filtered pin inputs & DPLL recovered input vector
    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,
    input  wire [7:0]  dpll_in,

    // Barrel Core lane interface (4 threads x 4 lanes)
    input  wire [15:0] lane_out_flat,
    input  wire [15:0] lane_oe_flat,
    input  wire [79:0] lane_in_sel_flat,
    output wire [15:0] lane_in_flat,

    // CSR bus (9-bit offset from 0x8000)
    input  wire        csr_we,
    input  wire        csr_re,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit,

    // Trap & status outputs to Barrel Core / Top / Ext 3
    output wire [3:0]  clc_out_o,
    output wire [3:0]  clc_fire_o,
    output reg         tcam_trap_en_o,
    output reg  [1:0]  tcam_trap_tid_o,
    output reg  [5:0]  tcam_hit_pulse_o,
    output wire [23:0] timer_o,

    // Final pin outputs (before Glitch Fuzzer layer)
    output wire [7:0]  fe_uio_out,
    output wire [7:0]  fe_uio_oe,
    output wire [5:0]  fe_uo_proto
);

`define V02_DEFS_SCOPED
`define V02_DEFS_FE
`include "braavos_v02_defs.vh"
`undef V02_DEFS_FE
`undef V02_DEFS_SCOPED

  // =========================================================================
  // Pin Crossbar (14 output pins: uio[7:0] = 0..7, uo_proto[5:0] = 8..13)
  // =========================================================================
  reg  [4:0]  pinsel [0:13];
  wire [13:0] xbar_out, xbar_oe;

  genvar gp;
  generate
    for (gp = 0; gp < 14; gp = gp + 1) begin : g_xbar_out
      wire       en = pinsel[gp][4];
      wire [3:0] idx = pinsel[gp][3:0];   // {tid[1:0], lane[1:0]}
      assign xbar_out[gp] = en & lane_out_flat[idx];
      assign xbar_oe[gp]  = en & lane_oe_flat[idx];
    end
  endgenerate

  // Output-only pins idle high when enabled & released (like v0.1)
  assign fe_uo_proto = (xbar_out[13:8] & xbar_oe[13:8]) |
                       (~xbar_oe[13:8] & {pinsel[13][4], pinsel[12][4], pinsel[11][4],
                                          pinsel[10][4], pinsel[9][4],  pinsel[8][4]});

  // Registered observation of fe_uo_proto (matching uio_s2) to break combinational loopback
  reg [5:0] uo_obs_r;

  // Input source vector (bits 0..20 exact v0.1 indices; bits 24..31 DPLL0/1 outputs)
  wire [31:0] src_vec = {dpll_in, 3'd0, ui_s2[4:0], 2'd0, uo_obs_r, uio_s2};

  genvar gl;
  generate
    for (gl = 0; gl < 16; gl = gl + 1) begin : g_xbar_in
      wire [4:0] sel = lane_in_sel_flat[gl*5 +: 5];
      assign lane_in_flat[gl] = src_vec[sel];
    end
  endgenerate

  // =========================================================================
  // Previous-cycle pin state for 60 MHz edge detection
  // =========================================================================
  reg [5:0] prev_uio;

  // =========================================================================
  // 4x 4-Input LUT Pin-CLC Bank (60 MHz)
  // =========================================================================
  reg [15:0] clc_lut     [0:3];
  reg [15:0] clc_in_cfg  [0:3];
  reg [8:0]  clc_cfg     [0:3];  // [0] en, [7:1] sustain, [8] edge_only
  reg [6:0]  clc_scnt    [0:3];
  reg [3:0]  clc_out_r;
  reg [3:0]  clc_latched;
  reg [3:0]  clc_fire_r;

  assign clc_out_o  = clc_out_r;
  assign clc_fire_o = clc_fire_r;

  // 16-entry input mux table for Pin-CLC
  wire [15:0] clc_src_bus = {
      1'b1,              // 15: CLC_CONST1
      clc_out_r[0],      // 14: CLC_CHAIN0
      uio_s2[7],         // 13: CLC_UIO7
      uio_s2[6],         // 12: CLC_UIO6
      prev_uio[5:0],     // 11..6: CLC_PREV_UIO5..0
      uio_s2[5:0]        //  5..0: CLC_UIO5..0
  };

  wire [3:0] clc_raw;
  genvar gc;
  generate
    for (gc = 0; gc < 4; gc = gc + 1) begin : g_clc
      wire [3:0] s0 = clc_in_cfg[gc][3:0];
      wire [3:0] s1 = clc_in_cfg[gc][7:4];
      wire [3:0] s2 = clc_in_cfg[gc][11:8];
      wire [3:0] s3 = clc_in_cfg[gc][15:12];
      wire [3:0] lut_idx = {clc_src_bus[s3], clc_src_bus[s2], clc_src_bus[s1], clc_src_bus[s0]};
      assign clc_raw[gc] = clc_cfg[gc][0] & clc_lut[gc][lut_idx];
    end
  endgenerate

  // =========================================================================
  // 6-Rule Wildcard TCAM Reflex Accelerator (60 MHz, 1-cycle response)
  // =========================================================================
  reg        tcam_en;
  reg [1:0]  tcam_state;
  reg [15:0] tcam_val  [0:5];
  reg [15:0] tcam_mask [0:5];
  reg [15:0] tcam_act  [0:5];
  reg [5:0]  tcam_hit_mask;
  reg [7:0]  tcam_fire_cnt;

  // Registered 1-cycle & latched pin overrides (zero comb loop uio_in -> uio_out!)
  reg [7:0]  ovr_hold_en, ovr_hold_out, ovr_hold_oe;
  reg [7:0]  ovr_pulse_en, ovr_pulse_out, ovr_pulse_oe;

  wire [15:0] tcam_key = {clc_out_r[1:0], tcam_state, prev_uio, uio_s2[5:0]};
  wire [5:0]  tcam_match;

  genvar gr;
  generate
    for (gr = 0; gr < 6; gr = gr + 1) begin : g_tcam
      assign tcam_match[gr] = tcam_en & tcam_act[gr][15] &
                              (((tcam_key ^ tcam_val[gr]) & tcam_mask[gr]) == 16'd0);
    end
  endgenerate

  // 6:1 Priority Encoder (Rule 0 = highest priority)
  wire [14:0] tcam_act0 = tcam_act[0][14:0];
  wire [14:0] tcam_act1 = tcam_act[1][14:0];
  wire [14:0] tcam_act2 = tcam_act[2][14:0];
  wire [14:0] tcam_act3 = tcam_act[3][14:0];
  wire [14:0] tcam_act4 = tcam_act[4][14:0];
  wire [14:0] tcam_act5 = tcam_act[5][14:0];

  reg        tcam_win;
  reg [2:0]  tcam_win_idx;
  reg [14:0] tcam_win_act;

  always @* begin
    tcam_win     = 1'b0;
    tcam_win_idx = 3'd0;
    tcam_win_act = 15'd0;
    if      (tcam_match[0]) begin tcam_win = 1'b1; tcam_win_idx = 3'd0; tcam_win_act = tcam_act0; end
    else if (tcam_match[1]) begin tcam_win = 1'b1; tcam_win_idx = 3'd1; tcam_win_act = tcam_act1; end
    else if (tcam_match[2]) begin tcam_win = 1'b1; tcam_win_idx = 3'd2; tcam_win_act = tcam_act2; end
    else if (tcam_match[3]) begin tcam_win = 1'b1; tcam_win_idx = 3'd3; tcam_win_act = tcam_act3; end
    else if (tcam_match[4]) begin tcam_win = 1'b1; tcam_win_idx = 3'd4; tcam_win_act = tcam_act4; end
    else if (tcam_match[5]) begin tcam_win = 1'b1; tcam_win_idx = 3'd5; tcam_win_act = tcam_act5; end
  end

  // Final Pin Front-End uio[7:0] mux: Pulse override > Hold override > Crossbar
  genvar go;
  generate
    for (go = 0; go < 8; go = go + 1) begin : g_ovr_mux
      assign fe_uio_out[go] = ovr_pulse_en[go] ? ovr_pulse_out[go] :
                              ovr_hold_en[go]  ? ovr_hold_out[go]  : xbar_out[go];
      assign fe_uio_oe[go]  = ovr_pulse_en[go] ? ovr_pulse_oe[go]  :
                              ovr_hold_en[go]  ? ovr_hold_oe[go]   : xbar_oe[go];
    end
  endgenerate

  // =========================================================================
  // 24-bit 60 MHz Hardware Timestamp Counter & Event Capture
  // =========================================================================
  reg [23:0] timer;
  reg [23:0] tcap;
  reg [7:0]  tcap_src;
  reg [7:0]  tmr_hi_snap;
  reg        tmr_snap_valid;
  reg [15:0] tcap_hi_snap;
  reg        tcap_snap_valid;

  assign timer_o = timer;

  // =========================================================================
  // CSR Read Mux
  // =========================================================================
  wire [3:0] pin_idx   = ca[3:0] - 4'd2;
  wire [1:0] clc_idx   = ca[3:2];
  wire [1:0] clc_reg   = ca[1:0];
  wire [2:0] tcam_ridx = (ca >= CSR_TCAM_BASE && ca < 9'h0E8) ? (ca[4:2] - CSR_TCAM_BASE[4:2]) : 3'd0;
  wire [1:0] tcam_reg  = ca[1:0];

  wire [4:0]  pinsel_rd    = (pin_idx < 4'd14) ? pinsel[pin_idx] : 5'd0;
  wire [15:0] clc_lut_rd   = clc_lut[clc_idx];
  wire [15:0] clc_in_rd    = clc_in_cfg[clc_idx];
  wire [8:0]  clc_cfg_rd   = clc_cfg[clc_idx];
  wire [15:0] tcam_val_rd  = (tcam_ridx < 3'd6) ? tcam_val[tcam_ridx]  : 16'd0;
  wire [15:0] tcam_mask_rd = (tcam_ridx < 3'd6) ? tcam_mask[tcam_ridx] : 16'd0;
  wire [15:0] tcam_act_rd  = (tcam_ridx < 3'd6) ? tcam_act[tcam_ridx]  : 16'd0;

  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;

    if (ca >= CSR_PINSEL_BASE && ca <= 9'h08F) begin
      csr_hit   = 1'b1;
      csr_rdata = {11'd0, pinsel_rd};
    end else if (ca == CSR_TMR_LO) begin
      csr_hit   = 1'b1;
      csr_rdata = timer[15:0];
    end else if (ca == CSR_TMR_HI) begin
      csr_hit   = 1'b1;
      csr_rdata = {8'd0, tmr_snap_valid ? tmr_hi_snap : timer[23:16]};
    end else if (ca == CSR_TCAP_LO) begin
      csr_hit   = 1'b1;
      csr_rdata = tcap[15:0];
    end else if (ca == CSR_TCAP_HI) begin
      csr_hit   = 1'b1;
      csr_rdata = tcap_snap_valid ? tcap_hi_snap : {tcap_src, tcap[23:16]};
    end else if (ca == CSR_PIN_OBS) begin
      csr_hit   = 1'b1;
      csr_rdata = {2'd0, fe_uo_proto, uio_s2};
    end else if (ca >= CSR_CLC_BASE && ca <= 9'h0CE) begin
      csr_hit = 1'b1;
      case (clc_reg)
        2'd0: csr_rdata = clc_lut_rd;
        2'd1: csr_rdata = clc_in_rd;
        2'd2: csr_rdata = {7'd0, clc_cfg_rd};
        default: csr_rdata = 16'd0;
      endcase
    end else if (ca == CSR_CLC_STAT) begin
      csr_hit   = 1'b1;
      csr_rdata = {8'd0, clc_latched, clc_out_r};
    end else if (ca >= CSR_TCAM_BASE && ca <= 9'h0E7) begin
      csr_hit = 1'b1;
      case (tcam_reg)
        2'd0: csr_rdata = tcam_val_rd;
        2'd1: csr_rdata = tcam_mask_rd;
        2'd2: csr_rdata = tcam_act_rd;
        default: csr_rdata = 16'd0;
      endcase
    end else if (ca == CSR_TCAM_CTRL) begin
      csr_hit   = 1'b1;
      csr_rdata = {ovr_hold_en | ovr_pulse_en, 5'd0, tcam_state, tcam_en};
    end else if (ca == CSR_TCAM_STAT) begin
      csr_hit   = 1'b1;
      csr_rdata = {tcam_state, tcam_fire_cnt, tcam_hit_mask};
    end
  end

  // =========================================================================
  // Sequential Logic (60 MHz Pin-CLC, TCAM Reflex, Timer & CSR Writes)
  // =========================================================================
  integer i;
  wire [2:0] win_pin = tcam_win_act[2:0];
  wire [5:0] tcam_win_onehot = tcam_win ? (6'd1 << tcam_win_idx) : 6'd0;
  wire [3:0] clc_fire_now;

  genvar gcf;
  generate
    for (gcf = 0; gcf < 4; gcf = gcf + 1) begin : g_clc_fire_now
      assign clc_fire_now[gcf] = clc_cfg[gcf][0] & clc_raw[gcf] & (~clc_out_r[gcf]) &
          ((clc_cfg[gcf][7:1] <= 7'd1) | ({1'b0, clc_scnt[gcf]} + 8'd1 >= {1'b0, clc_cfg[gcf][7:1]}));
    end
  endgenerate

  always @(posedge clk) begin
    if (rst) begin
      for (i = 0; i < 14; i = i + 1) pinsel[i] <= 5'd0;
      prev_uio <= 6'd0;
      uo_obs_r <= 6'd0;

      for (i = 0; i < 4; i = i + 1) begin
        clc_lut[i]    <= 16'd0;
        clc_in_cfg[i] <= 16'd0;
        clc_cfg[i]    <= 9'd0;
        clc_scnt[i]   <= 7'd0;
      end
      clc_out_r   <= 4'd0;
      clc_latched <= 4'd0;
      clc_fire_r  <= 4'd0;

      tcam_en       <= 1'b0;
      tcam_state    <= 2'd0;
      tcam_hit_mask <= 6'd0;
      tcam_fire_cnt <= 8'd0;
      for (i = 0; i < 6; i = i + 1) begin
        tcam_val[i]  <= 16'd0;
        tcam_mask[i] <= 16'd0;
        tcam_act[i]  <= 16'd0;
      end
      ovr_hold_en   <= 8'd0; ovr_hold_out  <= 8'd0; ovr_hold_oe  <= 8'd0;
      ovr_pulse_en  <= 8'd0; ovr_pulse_out <= 8'd0; ovr_pulse_oe <= 8'd0;
      tcam_trap_en_o   <= 1'b0;
      tcam_trap_tid_o  <= 2'd0;
      tcam_hit_pulse_o <= 6'd0;

      timer           <= 24'd0;
      tcap            <= 24'd0;
      tcap_src        <= 8'd0;
      tmr_hi_snap     <= 8'd0;
      tmr_snap_valid  <= 1'b0;
      tcap_hi_snap    <= 16'd0;
      tcap_snap_valid <= 1'b0;
    end else begin
      prev_uio         <= uio_s2[5:0];
      uo_obs_r         <= fe_uo_proto;
      ovr_pulse_en     <= 8'd0;
      tcam_trap_en_o   <= 1'b0;
      tcam_hit_pulse_o <= 6'd0;
      clc_fire_r       <= 4'd0;

      // 24-bit 60 MHz timestamp counter
      if (tmr_rst) begin
        timer          <= 24'd0;
        tmr_snap_valid <= 1'b0;
      end else begin
        timer <= timer + 24'd1;
      end

      // Atomic read-latching: reading LO snapshots matching HI/SRC before rollover or new event
      if (csr_re) begin
        if (ca == CSR_TMR_LO) begin
          tmr_hi_snap    <= timer[23:16];
          tmr_snap_valid <= 1'b1;
        end else if (ca == CSR_TMR_HI) begin
          tmr_snap_valid <= 1'b0;
        end else if (ca == CSR_TCAP_LO) begin
          tcap_hi_snap    <= {tcap_src, tcap[23:16]};
          tcap_snap_valid <= 1'b1;
        end else if (ca == CSR_TCAP_HI) begin
          tcap_snap_valid <= 1'b0;
        end
      end

      // ---------------------------------------------------------------------
      // 4x Pin-CLC Evaluation
      // ---------------------------------------------------------------------
      for (i = 0; i < 4; i = i + 1) begin
        if (!clc_cfg[i][0]) begin
          clc_scnt[i]  <= 7'd0;
          clc_out_r[i] <= 1'b0;
        end else if (clc_raw[i]) begin
          if ((clc_cfg[i][7:1] <= 7'd1) || ({1'b0, clc_scnt[i]} + 8'd1 >= {1'b0, clc_cfg[i][7:1]})) begin
            clc_out_r[i] <= 1'b1;
            if (!clc_out_r[i]) begin
              clc_fire_r[i]  <= 1'b1;
              clc_latched[i] <= 1'b1;
              tcap           <= timer;
              tcap_src       <= {4'hC, 4'd0} | (8'd1 << i);
            end
            if (clc_scnt[i] != 7'h7F)
              clc_scnt[i] <= clc_scnt[i] + 7'd1;
          end else begin
            clc_scnt[i]  <= clc_scnt[i] + 7'd1;
            clc_out_r[i] <= 1'b0;
          end
        end else begin
          clc_scnt[i]  <= 7'd0;
          clc_out_r[i] <= 1'b0;
        end
      end

      // ---------------------------------------------------------------------
      // 6-Rule Wildcard TCAM Reflex Execution (1 clock cycle = 16.7 ns!)
      // ---------------------------------------------------------------------
      if (tcam_win) begin
        tcam_hit_pulse_o[tcam_win_idx] <= 1'b1;
        tcam_hit_mask[tcam_win_idx]    <= 1'b1;
        if (tcam_fire_cnt != 8'hFF)
          tcam_fire_cnt <= tcam_fire_cnt + 8'd1;

        if (tcam_win_act[3]) begin // act_drv_en
          if (tcam_win_act[6]) begin // act_hold
            ovr_hold_en[win_pin]  <= 1'b1;
            ovr_hold_out[win_pin] <= tcam_win_act[4];
            ovr_hold_oe[win_pin]  <= tcam_win_act[5];
          end else begin
            ovr_pulse_en[win_pin]  <= 1'b1;
            ovr_pulse_out[win_pin] <= tcam_win_act[4];
            ovr_pulse_oe[win_pin]  <= tcam_win_act[5];
          end
        end
        if (tcam_win_act[7]) begin // act_clr_hold
          ovr_hold_en[win_pin] <= 1'b0;
        end
        if (tcam_win_act[10]) begin // act_upd_state
          tcam_state <= tcam_win_act[9:8];
        end
        if (tcam_win_act[11]) begin // act_trap_en
          tcam_trap_en_o  <= 1'b1;
          tcam_trap_tid_o <= tcam_win_act[13:12];
        end
        if (tcam_win_act[14]) begin // act_cap_ts
          tcap     <= timer;
          tcap_src <= {5'b10100, tcam_win_idx};
        end
      end

      // ---------------------------------------------------------------------
      // CSR Writes
      // ---------------------------------------------------------------------
      if (csr_we) begin
        if (ca >= CSR_PINSEL_BASE && ca <= 9'h08F) begin
          pinsel[pin_idx] <= csr_wdata[4:0];
        end else if (ca == CSR_TMR_LO) begin
          timer[15:0]    <= csr_wdata;
          tmr_snap_valid <= 1'b0;
        end else if (ca == CSR_TMR_HI) begin
          timer[23:16]   <= csr_wdata[7:0];
          tmr_snap_valid <= 1'b0;
        end else if (ca >= CSR_CLC_BASE && ca <= 9'h0CE) begin
          case (clc_reg)
            2'd0: clc_lut[clc_idx]    <= csr_wdata;
            2'd1: clc_in_cfg[clc_idx] <= csr_wdata;
            2'd2: begin
              clc_cfg[clc_idx]  <= csr_wdata[8:0];
              clc_scnt[clc_idx] <= 7'd0;
              clc_out_r[clc_idx]<= 1'b0;
            end
            default: ;
          endcase
        end else if (ca == CSR_CLC_STAT) begin
          clc_latched <= (clc_latched & ~csr_wdata[7:4]) | clc_fire_now; // W1C (preserves same-cycle CLC fire)
        end else if (ca >= CSR_TCAM_BASE && ca <= 9'h0E7) begin
          case (tcam_reg)
            2'd0: tcam_val[tcam_ridx]  <= csr_wdata;
            2'd1: tcam_mask[tcam_ridx] <= csr_wdata;
            2'd2: tcam_act[tcam_ridx]  <= csr_wdata;
            default: ;
          endcase
        end else if (ca == CSR_TCAM_CTRL) begin
          tcam_en <= csr_wdata[0];
          if (csr_wdata[3]) tcam_state <= csr_wdata[2:1];
          if (csr_wdata[4]) begin ovr_hold_en <= 8'd0; ovr_pulse_en <= 8'd0; end
          if (csr_wdata[5]) begin
            // Preserve simultaneous TCAM hit when clearing sticky status
            tcam_hit_mask <= tcam_win_onehot;
            tcam_fire_cnt <= tcam_win ? 8'd1 : 8'd0;
          end
        end
      end
    end
  end

  wire _unused_fe = &{ui_s2[7:5], 1'b0};

endmodule
