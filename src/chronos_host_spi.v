/*
 * SPDX-License-Identifier: Apache-2.0
 * CHRONOS host port: SPI target (mode 0), oversampled by clk (SCK <= clk/4).
 *   0x02 aH aL  dH dL  dH dL ...   write 16-bit words, address auto-increments
 *   0x03 aH aL  xx     dH dL ...   read 16-bit words after one dummy byte
 * Only the first word of a read burst has side effects (FIFO pops); later words are
 * prefetched speculatively, so read FIFOs one word per transaction.
 * Inputs must already be synchronised to clk.
 */
`default_nettype none

module chronos_host_spi (
    input  wire        clk,
    input  wire        rst,
    input  wire        sck,
    input  wire        csn,
    input  wire        mosi,
    output wire        miso,

    output reg         bus_req,
    output reg         bus_we,
    output reg  [15:0] bus_addr,
    output reg  [15:0] bus_wdata,
    output reg         bus_spec,      // speculative read (burst prefetch): no side effects
    input  wire        bus_rvalid,
    input  wire [15:0] bus_rdata
);
  reg       sck_d;
  reg [2:0] bit_cnt;
  reg [7:0] sr_in;
  reg [7:0] sr_out;
  reg [7:0] cmd;
  reg [7:0] hi_byte;
  reg [3:0] bidx;          // completed bytes, saturates at 15 (parity kept by the low bit)
  reg [15:0] addr;
  reg [15:0] rbuf, cur;

  wire rise = sck & ~sck_d;
  wire fall = ~sck & sck_d;
  wire [7:0] byte_in = {sr_in[6:0], mosi};
  wire _unused = &{sr_in[7], cur[15:8], 1'b0};

  assign miso = sr_out[7];

  always @(posedge clk) begin
    if (rst) begin
      sck_d <= 1'b0; bit_cnt <= 3'd0; sr_in <= 8'd0; sr_out <= 8'd0; cmd <= 8'd0;
      hi_byte <= 8'd0; bidx <= 4'd0; addr <= 16'd0; rbuf <= 16'd0; cur <= 16'd0;
      bus_req <= 1'b0; bus_we <= 1'b0; bus_addr <= 16'd0; bus_wdata <= 16'd0;
      bus_spec <= 1'b0;
    end else begin
      sck_d   <= sck;
      bus_req <= 1'b0;
      if (bus_rvalid) rbuf <= bus_rdata;

      if (csn) begin
        bit_cnt <= 3'd0;
        bidx    <= 4'd0;
        sr_out  <= 8'd0;
      end else begin
        if (rise) begin
          sr_in   <= byte_in;
          bit_cnt <= bit_cnt + 3'd1;
          if (bit_cnt == 3'd7) begin
            bidx <= (bidx == 4'd15) ? 4'd14 : bidx + 4'd1;   // saturate, keeping parity
            case (bidx)
              4'd0: cmd <= byte_in;
              4'd1: addr[15:8] <= byte_in;
              4'd2: begin
                addr[7:0] <= byte_in;
                if (cmd == 8'h03) begin
                  bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {addr[15:8], byte_in}; bus_spec <= 1'b0;
                  addr <= {addr[15:8], byte_in} + 16'd1;
                end
              end
              default: begin
                if (cmd == 8'h02) begin
                  if (bidx[0]) hi_byte <= byte_in;           // 3, 5, 7 ...: high byte
                  else begin                                  // 4, 6, 8 ...: low byte, write
                    bus_req <= 1'b1; bus_we <= 1'b1; bus_addr <= addr;
                    bus_wdata <= {hi_byte, byte_in};
                    addr <= addr + 16'd1;
                  end
                end
              end
            endcase
          end
        end
        if (fall) begin
          if (bit_cnt == 3'd0 && cmd == 8'h03 && bidx >= 4'd4) begin
            if (!bidx[0]) begin
              // next byte is a high byte: take the prefetched word, fetch the following one
              cur    <= rbuf;
              sr_out <= rbuf[15:8];
              bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= addr; bus_spec <= 1'b1;
              addr   <= addr + 16'd1;
            end else begin
              sr_out <= cur[7:0];
            end
          end else begin
            sr_out <= {sr_out[6:0], 1'b0};
          end
        end
      end
    end
  end
endmodule
