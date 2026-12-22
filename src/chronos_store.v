/*
 * SPDX-License-Identifier: Apache-2.0
 * CHRONOS bit-program store of one engine: 32 x 16, one write port, one read port.
 * Built from latches with one clock gate per word. A write is readable one
 * clock later than it would be with flops.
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

  // The write is registered, then the word opens for the high phase of the next cycle.
  // wdata_l only follows wdata_q while clk is low, so data is stable whenever a word is open,
  // even for back-to-back writes.
  reg        we_q;
  reg [4:0]  waddr_q;
  reg [15:0] wdata_q, wdata_l;
  always @(posedge clk) begin
    we_q <= we;
    if (we) begin waddr_q <= waddr; wdata_q <= wdata; end
  end
  /* verilator lint_off LATCH */
  always @* if (!clk) wdata_l = wdata_q;
  /* verilator lint_on LATCH */
  genvar w;
  generate
    for (w = 0; w < 32; w = w + 1) begin : g_word
      wire       gclk;
      reg [15:0] word;
      chronos_clkgate u_cg (.clk(clk), .en(we_q & (waddr_q == w)), .gclk(gclk));
      /* verilator lint_off LATCH */
      always @* if (gclk) word = wdata_l;
      /* verilator lint_on LATCH */
      assign mem[w] = word;
    end
  endgenerate
endmodule

module chronos_clkgate (
    input  wire clk,
    input  wire en,
    output wire gclk
);
`ifdef SCL_sg13cmos5l_stdcell
  sg13cmos5l_lgcp_1 cg (.CLK(clk), .GATE(en), .GCLK(gclk));
`else
  reg en_l;
  /* verilator lint_off LATCH */
  always @* if (!clk) en_l = en;
  /* verilator lint_on LATCH */
  assign gclk = clk & en_l;
`endif
endmodule
