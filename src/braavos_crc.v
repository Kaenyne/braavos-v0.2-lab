/*
 * SPDX-License-Identifier: Apache-2.0
 * BRAAVOS mid-plane CRC/LFSR unit. Width 1..32, any polynomial, normal or reflected.
 * Updated one bit per strobe from a bit-engine tap, or one bit per clock for 8 clocks
 * after the byte-engine/host writes FEED (CFG bit 15 reads 1 while busy).
 * Reflected mode expects the reflected polynomial.
 *   +0 CFG   [4:0] width-1, [5] reflect, [6] enable tap, [8:7] engine, [9] 0 tx / 1 rx tap,
 *            [10] feed LSB first
 *   +1/+2 POLY lo/hi   +3/+4 INIT lo/hi   +5/+6 VALUE lo/hi (write sets)   +7 FEED byte
 */
`default_nettype none

module braavos_crc (
    input  wire        clk,
    input  wire        rst,
    input  wire        csr_we,
    input  wire [2:0]  csr_addr,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,

    input  wire [3:0]  tx_v, tx_bit, rx_v, rx_bit, init_tx, init_rx
);
  reg [10:0] cfg;
  reg [31:0] poly, init, crc;

  wire [4:0] wm1     = cfg[4:0];
  wire       reflect = cfg[5];
  wire       tap_en  = cfg[6];
  wire [1:0] eng     = cfg[8:7];
  wire       dir_rx  = cfg[9];

  wire [31:0] mask = (wm1 == 5'd31) ? 32'hFFFF_FFFF : ((32'd1 << (wm1 + 5'd1)) - 32'd1);

  // Everything it uses is an argument, so that a simulator re-evaluates it when only the setup changes
  function [31:0] step;
    input [31:0] c, pol, msk;
    input [4:0]  top;
    input        refl, bitv;
    reg          fb;
    begin
      if (refl) begin
        fb   = c[0] ^ bitv;
        step = ({1'b0, c[31:1]} ^ (fb ? pol : 32'd0)) & msk;
      end else begin
        fb   = c[top] ^ bitv;
        step = ((c << 1) ^ (fb ? pol : 32'd0)) & msk;
      end
    end
  endfunction

  // The tap is registered: the CRC follows the engine by one clock, off its critical path
  reg  tap_v, tap_bit, tap_ini;
  always @(posedge clk) begin
    if (rst) begin
      tap_v <= 1'b0; tap_bit <= 1'b0; tap_ini <= 1'b0;
    end else begin
      tap_v   <= tap_en & (dir_rx ? rx_v[eng]    : tx_v[eng]);
      tap_bit <=           dir_rx ? rx_bit[eng]  : tx_bit[eng];
      tap_ini <= tap_en & (dir_rx ? init_rx[eng] : init_tx[eng]);
    end
  end

  // One shared step: the engine tap has priority, a byte feed proceeds when the tap is idle
  reg  [7:0] feed_sr;
  reg  [3:0] feed_cnt;
  wire       feed_bit = cfg[10] ? feed_sr[0] : feed_sr[7];
  wire       feed_go  = (feed_cnt != 4'd0) & ~tap_v;
  wire [31:0] crc_next = step(crc, poly, mask, wm1, reflect, tap_v ? tap_bit : feed_bit);

  always @(posedge clk) begin
    if (rst) begin
      cfg <= 11'd0; poly <= 32'd0; init <= 32'd0; crc <= 32'd0;
      feed_sr <= 8'd0; feed_cnt <= 4'd0;
    end else begin
      if (tap_ini)                crc <= init & mask;
      else if (tap_v || feed_go)  crc <= crc_next;
      if (feed_go) begin
        feed_cnt <= feed_cnt - 4'd1;
        feed_sr  <= cfg[10] ? {1'b0, feed_sr[7:1]} : {feed_sr[6:0], 1'b0};
      end
      if (csr_we) begin
        case (csr_addr)
          3'd0: cfg <= csr_wdata[10:0];
          3'd1: poly[15:0]  <= csr_wdata;
          3'd2: poly[31:16] <= csr_wdata;
          3'd3: init[15:0]  <= csr_wdata;
          3'd4: init[31:16] <= csr_wdata;
          3'd5: crc[15:0]   <= csr_wdata;
          3'd6: crc[31:16]  <= csr_wdata;
          default: begin feed_sr <= csr_wdata[7:0]; feed_cnt <= 4'd8; end
        endcase
      end
    end
  end

  always @* begin
    case (csr_addr)
      3'd0: csr_rdata = {(feed_cnt != 4'd0), 4'd0, cfg};
      3'd1: csr_rdata = poly[15:0];
      3'd2: csr_rdata = poly[31:16];
      3'd3: csr_rdata = init[15:0];
      3'd4: csr_rdata = init[31:16];
      3'd5: csr_rdata = crc[15:0];
      3'd6: csr_rdata = crc[31:16];
      default: csr_rdata = 16'd0;
    endcase
  end
endmodule
