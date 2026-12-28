/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Extension 1 — 60 MHz Majority-3 Oversampling Voter + Programmable Deglitcher
 *
 * Covers all 13 protocol input pins:
 *   pin_in[7:0]  = uio_in[7:0]
 *   pin_in[12:8] = ui_in[4:0]   (ui_in[7:5] are reserved for Host SPI SCK/CSN/MOSI)
 *
 * Per-pin independent configurability:
 *   - bypass[i]      : 1 = zero-latency combinational bypass (reset default)
 *   - maj3_en[i]     : 1 = 3-tap majority voter (rejects 1-cycle spikes, +1 clk latency)
 *   - deglitch_en[i] : 1 = symmetric 2..7-cycle deglitcher (requires N consecutive identical
 *                          samples to toggle output for zero pulse-width distortion)
 *   - thresh[i]      : 3-bit per-pin deglitch threshold (2..7 cycles; values <2 clamp to 2)
 *
 * CSR Map (9-bit offset from 0x8000, range 0x110..0x117):
 *   0x110 : EXT1_BYPASS     [12:0]  per-pin bypass (reset: 13'h1FFF = all bypass)
 *   0x111 : EXT1_MAJ3_EN    [12:0]  per-pin majority-3 enable
 *   0x112 : EXT1_DEGL_EN    [12:0]  per-pin symmetric deglitcher enable
 *   0x113 : EXT1_THRESH0    [14:0]  pins 0..4  thresholds (3 bits each)
 *   0x114 : EXT1_THRESH1    [14:0]  pins 5..9  thresholds (3 bits each)
 *   0x115 : EXT1_THRESH2    [8:0]   pins 10..12 thresholds (3 bits each)
 *   0x116 : EXT1_GLITCH_CNT [15:0]  saturating rejected-glitch count (write any to clear)
 *   0x117 : EXT1_GLITCH_FLG [12:0]  per-pin sticky glitch flags (write-1-to-clear)
 */
`default_nettype none

module ext1_pin_glitch_filter (
    input  wire        clk,
    input  wire        rst,

    // Raw (2-FF synchronized) 60 MHz protocol input pins
    input  wire [7:0]  uio_in_raw,
    input  wire [4:0]  ui_in_raw,

    // Filtered protocol input pins (zero-cycle bypass when bypass[i]=1)
    output wire [7:0]  uio_in_filt,
    output wire [4:0]  ui_in_filt,

    // Diagnostic pulse when any pin rejects a glitch
    output wire        glitch_event_o,

    // Shared 16-bit CSR bus (9-bit offset from 0x8000)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit
);

`define V02_DEFS_SCOPED
`define V02_DEFS_EXT1
`include "braavos_v02_defs.vh"
`undef V02_DEFS_EXT1
`undef V02_DEFS_SCOPED

  localparam integer N_PINS = 13;

  // Pack / unpack 13 protocol input pins
  wire [N_PINS-1:0] pin_in = {ui_in_raw, uio_in_raw};
  wire [N_PINS-1:0] pin_out;
  assign uio_in_filt = pin_out[7:0];
  assign ui_in_filt  = pin_out[12:8];

  // Configuration registers
  reg [N_PINS-1:0] cfg_bypass;
  reg [N_PINS-1:0] cfg_maj3_en;
  reg [N_PINS-1:0] cfg_degl_en;
  reg [2:0]        cfg_thresh [0:N_PINS-1];

  // Per-pin filter state
  reg [N_PINS-1:0] sr1;
  reg [N_PINS-1:0] sr2;
  reg [N_PINS-1:0] filt_q;
  reg [2:0]        degl_cnt [0:N_PINS-1];

  // Diagnostics
  reg [15:0]       glitch_cnt;
  reg [N_PINS-1:0] glitch_sticky;

  // Per-pin combinational voter & stage selection
  wire [N_PINS-1:0] maj3_raw;
  wire [N_PINS-1:0] stage_a;
  wire [N_PINS-1:0] maj3_rejected;
  wire [N_PINS-1:0] degl_rejected;
  wire [N_PINS-1:0] pin_glitch_det;

  wire [2:0]        eff_th_m1 [0:N_PINS-1];

  genvar g;
  generate
    for (g = 0; g < N_PINS; g = g + 1) begin : gen_pin
      wire [2:0] eff_th_w = (cfg_thresh[g] < 3'd2) ? 3'd2 : cfg_thresh[g];
      assign eff_th_m1[g] = eff_th_w - 3'd1;

      assign maj3_raw[g] = (pin_in[g] & sr1[g]) |
                           (sr1[g]    & sr2[g]) |
                           (pin_in[g] & sr2[g]);

      assign stage_a[g] = cfg_maj3_en[g] ? maj3_raw[g] : pin_in[g];

      assign maj3_rejected[g] = (~cfg_bypass[g]) & cfg_maj3_en[g] &
                                (pin_in[g] == sr2[g]) & (sr1[g] != sr2[g]);

      assign degl_rejected[g] = (~cfg_bypass[g]) & cfg_degl_en[g] &
                                (degl_cnt[g] != 3'd0) & (stage_a[g] == filt_q[g]);

      assign pin_glitch_det[g] = maj3_rejected[g] | degl_rejected[g];

      assign pin_out[g] = cfg_bypass[g] ? pin_in[g] : filt_q[g];
    end
  endgenerate

  assign glitch_event_o = |pin_glitch_det;

  wire [15:0] rd_thresh0 = {1'b0, cfg_thresh[4], cfg_thresh[3], cfg_thresh[2], cfg_thresh[1], cfg_thresh[0]};
  wire [15:0] rd_thresh1 = {1'b0, cfg_thresh[9], cfg_thresh[8], cfg_thresh[7], cfg_thresh[6], cfg_thresh[5]};
  wire [15:0] rd_thresh2 = {7'd0, cfg_thresh[12], cfg_thresh[11], cfg_thresh[10]};

  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;
    case (ca)
      CSR_EXT1_BYPASS: begin
        csr_hit   = 1'b1;
        csr_rdata = {3'd0, cfg_bypass};
      end
      CSR_EXT1_MAJ3_EN: begin
        csr_hit   = 1'b1;
        csr_rdata = {3'd0, cfg_maj3_en};
      end
      CSR_EXT1_DEGL_EN: begin
        csr_hit   = 1'b1;
        csr_rdata = {3'd0, cfg_degl_en};
      end
      CSR_EXT1_THRESH0: begin
        csr_hit   = 1'b1;
        csr_rdata = rd_thresh0;
      end
      CSR_EXT1_THRESH1: begin
        csr_hit   = 1'b1;
        csr_rdata = rd_thresh1;
      end
      CSR_EXT1_THRESH2: begin
        csr_hit   = 1'b1;
        csr_rdata = rd_thresh2;
      end
      CSR_EXT1_GLITCH_CNT: begin
        csr_hit   = 1'b1;
        csr_rdata = glitch_cnt;
      end
      CSR_EXT1_GLITCH_FLG: begin
        csr_hit   = 1'b1;
        csr_rdata = {3'd0, glitch_sticky};
      end
      default: ;
    endcase
  end

  integer i;

  always @(posedge clk) begin
    if (rst) begin
      cfg_bypass    <= {N_PINS{1'b1}};
      cfg_maj3_en   <= {N_PINS{1'b0}};
      cfg_degl_en   <= {N_PINS{1'b0}};
      sr1           <= {N_PINS{1'b0}};
      sr2           <= {N_PINS{1'b0}};
      filt_q        <= {N_PINS{1'b0}};
      glitch_cnt    <= 16'd0;
      glitch_sticky <= {N_PINS{1'b0}};
      for (i = 0; i < N_PINS; i = i + 1) begin
        cfg_thresh[i] <= 3'd2;
        degl_cnt[i]   <= 3'd0;
      end
    end else begin
      sr1 <= pin_in;
      sr2 <= sr1;

      for (i = 0; i < N_PINS; i = i + 1) begin
        if (cfg_bypass[i]) begin
          filt_q[i]   <= pin_in[i];
          degl_cnt[i] <= 3'd0;
        end else if (!cfg_degl_en[i]) begin
          filt_q[i]   <= stage_a[i];
          degl_cnt[i] <= 3'd0;
        end else begin
          if (stage_a[i] == filt_q[i]) begin
            degl_cnt[i] <= 3'd0;
          end else if (degl_cnt[i] >= eff_th_m1[i]) begin
            filt_q[i]   <= stage_a[i];
            degl_cnt[i] <= 3'd0;
          end else begin
            degl_cnt[i] <= degl_cnt[i] + 3'd1;
          end
        end
      end

      glitch_sticky <= glitch_sticky | pin_glitch_det;
      if (|pin_glitch_det) begin
        if (glitch_cnt != 16'hFFFF)
          glitch_cnt <= glitch_cnt + 16'd1;
      end

      if (csr_we) begin
        case (ca)
          CSR_EXT1_BYPASS:  cfg_bypass  <= csr_wdata[N_PINS-1:0];
          CSR_EXT1_MAJ3_EN: cfg_maj3_en <= csr_wdata[N_PINS-1:0];
          CSR_EXT1_DEGL_EN: cfg_degl_en <= csr_wdata[N_PINS-1:0];
          CSR_EXT1_THRESH0: begin
            cfg_thresh[0] <= csr_wdata[2:0];
            cfg_thresh[1] <= csr_wdata[5:3];
            cfg_thresh[2] <= csr_wdata[8:6];
            cfg_thresh[3] <= csr_wdata[11:9];
            cfg_thresh[4] <= csr_wdata[14:12];
          end
          CSR_EXT1_THRESH1: begin
            cfg_thresh[5] <= csr_wdata[2:0];
            cfg_thresh[6] <= csr_wdata[5:3];
            cfg_thresh[7] <= csr_wdata[8:6];
            cfg_thresh[8] <= csr_wdata[11:9];
            cfg_thresh[9] <= csr_wdata[14:12];
          end
          CSR_EXT1_THRESH2: begin
            cfg_thresh[10] <= csr_wdata[2:0];
            cfg_thresh[11] <= csr_wdata[5:3];
            cfg_thresh[12] <= csr_wdata[8:6];
          end
          CSR_EXT1_GLITCH_CNT: glitch_cnt    <= (|pin_glitch_det) ? 16'd1 : 16'd0;
          CSR_EXT1_GLITCH_FLG: glitch_sticky <= (glitch_sticky & ~csr_wdata[N_PINS-1:0]) | pin_glitch_det;
          default: ;
        endcase
      end
    end
  end

  wire _unused_ext1 = &{csr_wdata[15], 1'b0};

endmodule
