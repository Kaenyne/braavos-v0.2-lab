/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Synthesizable FPGA Block-RAM Drop-In Replacement for IHP SG13CMOS5L
 * 512x16 Single-Port SRAM Macro (`RM_IHPSG13_1P_512x16_c2_bm_bist`).
 *
 * Timing & Functional Contract:
 *   - Exact 1-cycle synchronous read timing matching the IHP behavioral model
 *     (`test/sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v`):
 *       * When `A_MEN && !A_WEN && A_REN`: `A_DOUT` updates on posedge `A_CLK`
 *         with `mem[A_ADDR]`.
 *       * When `A_MEN && A_WEN`: masked write to `mem[A_ADDR]` (`A_BM` bit-exact
 *         in simulation; byte-lane write-enable in FPGA BRAM synthesis where all
 *         four BRAAVOS macros tie `A_BM = 16'hFFFF` and `A_REN = ~A_WEN`).
 *       * Otherwise (`!A_MEN` or idle): `A_DOUT` holds its registered value.
 *   - Compatible with Yosys `synth_ecp5` (DP16KD), `synth_ice40` (SB_RAM40_4K),
 *     `synth_xilinx` (RAMB18E1), generic `synth`, Icarus Verilog (`-g2005`),
 *     and Verilator (`--lint-only`).
 *   - Zero inferred latches; BIST manufacturing test ports are unused on FPGA
 *     and cleanly sunk so strict linters report zero warnings.
 *   - NOTE: Replace `src/sram_bb.v` and `test/sram_model/` with this file ONLY
 *     for FPGA bench builds (`ENVIRONMENT = FPGA_BENCH`). Never use for ASIC
 *     LibreLane hardening.
 */
`default_nettype none
/* verilator lint_off DECLFILENAME */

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

  (* ram_style = "block" *)
  reg [15:0] mem [0:511];
  reg [15:0] dout_r = 16'd0;

  integer idx;
  initial begin
    for (idx = 0; idx < 512; idx = idx + 1) begin
      mem[idx] = 16'd0;
    end
  end

`ifdef SYNTHESIS
  // Standard single-port synchronous BRAM template with byte write-enables.
  // Infers native DP16KD (ECP5), SB_RAM40_4K (iCE40), and RAMB18E1 (Xilinx).
  wire we_lo = A_MEN & A_WEN & (|A_BM[7:0]);
  wire we_hi = A_MEN & A_WEN & (|A_BM[15:8]);
  wire rd_en = A_MEN & A_REN & ~A_WEN;

  always @(posedge A_CLK) begin
    if (we_lo) begin
      mem[A_ADDR][7:0] <= A_DIN[7:0];
    end
    if (we_hi) begin
      mem[A_ADDR][15:8] <= A_DIN[15:8];
    end
    if (rd_en) begin
      dout_r <= mem[A_ADDR];
    end
  end
`else
  // Bit-exact behavioral match to IHP RM_IHPSG13_1P_core_behavioral_bm_bist
  // (including arbitrary per-bit A_BM masks and A_WEN && A_REN write-through).
  integer b;
  always @(posedge A_CLK) begin
    if (A_MEN) begin
      if (A_WEN) begin
        for (b = 0; b < 16; b = b + 1) begin
          if (A_BM[b]) begin
            mem[A_ADDR][b] <= A_DIN[b];
          end
        end
        if (A_REN) begin
          for (b = 0; b < 16; b = b + 1) begin
            dout_r[b] <= A_BM[b] ? A_DIN[b] : mem[A_ADDR][b];
          end
        end
      end else if (A_REN) begin
        dout_r <= mem[A_ADDR];
      end
    end
  end
`endif

  assign A_DOUT = dout_r;

  // ASIC delay-tap & manufacturing BIST ports are unused in FPGA BRAM mode.
  wire _unused_fpga_sram = &{
      1'b0,
      A_DLY,
      A_BIST_CLK,
      A_BIST_EN,
      A_BIST_MEN,
      A_BIST_WEN,
      A_BIST_REN,
      A_BIST_ADDR,
      A_BIST_DIN,
      A_BIST_BM
  };

endmodule

/* verilator lint_on DECLFILENAME */
`default_nettype wire
