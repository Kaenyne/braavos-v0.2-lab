/*
 * SPDX-License-Identifier: Apache-2.0
 * CHRONOS bit-program store of one engine: 32 x 16 flops, one write port, one read port.
 */
`default_nettype none

module chronos_store (
    input  wire        clk,
    input  wire        we,
    input  wire [4:0]  waddr,
    input  wire [15:0] wdata,
    input  wire [4:0]  raddr,
    output wire [15:0] rdata
);
  wire [15:0] mem [0:31];
  assign rdata = mem[raddr];

  genvar w;
  generate
    for (w = 0; w < 32; w = w + 1) begin : g_word
      reg [15:0] word;
      always @(posedge clk) if (we & (waddr == w)) word <= wdata;
      assign mem[w] = word;
    end
  endgenerate
endmodule
