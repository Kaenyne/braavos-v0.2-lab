/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal-verification SRAM stub for RM_IHPSG13_1P_512x16_c2_bm_bist.
 *
 * Modes (selected via -D macro):
 *   -DFORMAL_TINY_RAM : Synthesizable 4x16 synchronous RAM (64 FFs) matching
 *                       the exact 1-cycle read/write interface of the IHP macro
 *                       (for compact bounded model checking of fixed programs).
 *   default           : Blackbox/symbolic SRAM whose A_DOUT is unconstrained
 *                       (for unbounded/universal proofs over all 2^32 opcodes).
 */
`default_nettype none

`ifdef FORMAL_TINY_RAM
module RM_IHPSG13_1P_512x16_c2_bm_bist (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [8:0]  A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,
    output reg  [15:0] A_DOUT,
    input  wire [15:0] A_BM,
    input  wire        A_BIST_CLK,
    input  wire        A_BIST_EN,
    input  wire        A_BIST_MEN,
    input  wire        A_BIST_WEN,
    input  wire        A_BIST_REN,
    input  wire [8:0]  A_BIST_ADDR,
    input  wire [15:0] A_BIST_DIN,
    input  wire [15:0] A_BIST_BM
);
  reg [15:0] mem [0:3];
  wire [1:0] idx = A_ADDR[1:0];

  always @(posedge A_CLK) begin
    if (A_MEN) begin
      if (A_WEN) begin
        mem[idx] <= (mem[idx] & ~A_BM) | (A_DIN & A_BM);
      end else if (A_REN) begin
        A_DOUT <= mem[idx];
      end
    end
  end

  wire _unused = &{A_ADDR[8:2], A_DLY, A_BIST_CLK, A_BIST_EN, A_BIST_MEN,
                   A_BIST_WEN, A_BIST_REN, A_BIST_ADDR, A_BIST_DIN, A_BIST_BM, 1'b0};
endmodule
`else
(* blackbox *)
module RM_IHPSG13_1P_512x16_c2_bm_bist (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [8:0]  A_ADDR,
    input  wire [15:0] A_DIN,
    input  wire        A_DLY,
    output wire [15:0] A_DOUT,
    input  wire [15:0] A_BM,
    input  wire        A_BIST_CLK,
    input  wire        A_BIST_EN,
    input  wire        A_BIST_MEN,
    input  wire        A_BIST_WEN,
    input  wire        A_BIST_REN,
    input  wire [8:0]  A_BIST_ADDR,
    input  wire [15:0] A_BIST_DIN,
    input  wire [15:0] A_BIST_BM
);
endmodule
`endif
