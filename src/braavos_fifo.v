/*
 * SPDX-License-Identifier: Apache-2.0
 * BRAAVOS mid-plane FIFO: 4 x 16-bit, synchronous, first-word-fall-through.
 * Push when full and pop when empty are ignored (callers check the flags).
 */
`default_nettype none

module braavos_fifo (
    input  wire        clk,
    input  wire        rst,
    input  wire        flush_i,
    input  wire        push,
    input  wire [15:0] wdata,
    input  wire        pop,
    output wire [15:0] rdata,
    output wire        empty,
    output wire        full,
    output wire [2:0]  level
);
  reg [15:0] mem0, mem1, mem2, mem3;
  reg [1:0]  rp, wp;
  reg [2:0]  cnt;

  wire do_push = push && (cnt != 3'd4);
  wire do_pop  = pop  && (cnt != 3'd0);

  assign empty = (cnt == 3'd0);
  assign full  = (cnt == 3'd4);
  assign level = cnt;
  assign rdata = (rp == 2'd0) ? mem0 : (rp == 2'd1) ? mem1 : (rp == 2'd2) ? mem2 : mem3;

  always @(posedge clk) begin
    if (do_push) begin
      case (wp)
        2'd0: mem0 <= wdata;
        2'd1: mem1 <= wdata;
        2'd2: mem2 <= wdata;
        default: mem3 <= wdata;
      endcase
    end
    if (rst || flush_i) begin
      rp  <= 2'd0;
      wp  <= 2'd0;
      cnt <= 3'd0;
    end else begin
      if (do_push) wp <= wp + 2'd1;
      if (do_pop)  rp <= rp + 2'd1;
      cnt <= cnt + {2'b00, do_push} - {2'b00, do_pop};
    end
  end
endmodule
