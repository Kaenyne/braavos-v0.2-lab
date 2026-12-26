/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 8: Hardware Clock-Recovery DPLL Safety
 * on BRAAVOS v0.2 (`braavos_v02_dpll_ch`).
 *
 * Pure black-box formal harness (zero hierarchical references):
 *   1. Clean Synchronous Reset:
 *      - `rst == 1` cleanly clears `dpll_avail_o`, `dpll_locked_o`, `dpll_eof_o`,
 *        and status fields (`active`, `q_cnt`, `ovf_flag`, `edge_cnt`) to 0.
 *   2. Disabled Gating & Spurious Tick Prevention:
 *      - Whenever `cfg_en == 0` (after reset or CSR disable), `active == 0`,
 *        `dpll_avail_o == 0`, `q_cnt == 0`, and `edge_cnt == 0` (zero spurious
 *        ticks, pushes, or tracking updates under arbitrary pin activity).
 *   3. 4-Entry Sample Queue Depth Bound:
 *      - `q_cnt <= 3'd4` always under arbitrary symbolic pushes & pops.
 *   4. Integral Frequency Trim Bounds:
 *      - `trim_sext` observed via CSR offset 5 is always sign-extended 10-bit
 *        signed in `[-512, +511]` (`trim_sext[15:9]` all identical).
 */
`default_nettype none

module formal_v02_dpll_safety (
    input  wire        clk,
    input  wire        rst,

    input  wire [12:0] pin_bus,
    input  wire        dpll_pop_i,

    input  wire        reg_we,
    input  wire [2:0]  reg_off,
    input  wire [15:0] csr_wdata,
    input  wire        obs_trim_sel,

    output wire        dpll_avail_o,
    output wire        dpll_bit_o,
    output wire        dpll_last_bit_o,
    output wire        dpll_eof_o,
    output wire        dpll_locked_o,
    output wire [15:0] csr_rdata,

    output wire        prop_reset_clean,
    output wire        prop_disable_gated,
    output wire        prop_q_bounded,
    output wire        prop_trim_sext_valid
);

  // When not writing CSRs, read STAT (3'd4) or TRIM (3'd5) combinationally
  wire [2:0] eff_off = reg_we ? reg_off : (obs_trim_sel ? 3'd5 : 3'd4);

  braavos_v02_dpll_ch u_dut (
      .clk             (clk),
      .rst             (rst),
      .pin_bus         (pin_bus),
      .dpll_avail_o    (dpll_avail_o),
      .dpll_bit_o      (dpll_bit_o),
      .dpll_last_bit_o (dpll_last_bit_o),
      .dpll_eof_o      (dpll_eof_o),
      .dpll_locked_o   (dpll_locked_o),
      .dpll_pop_i      (dpll_pop_i),
      .reg_we          (reg_we),
      .reg_off         (eff_off),
      .csr_wdata       (csr_wdata),
      .csr_rdata       (csr_rdata)
  );

  // Black-box mirror of cfg_en and previous reset
  reg prev_rst;
  reg cfg_en_m;

  always @(posedge clk) begin
    prev_rst <= rst;
    if (rst) begin
      cfg_en_m <= 1'b0;
    end else if (reg_we && (reg_off == 3'd0)) begin
      cfg_en_m <= csr_wdata[0];
    end
  end

  // STAT (off=4): {edge_cnt[7:0], last_bit, q_cnt[2:0], ovf_flag, eof_flag, locked, active}
  wire       reading_stat = !reg_we && !obs_trim_sel;
  wire       reading_trim = !reg_we &&  obs_trim_sel;
  wire       obs_active   = csr_rdata[0];
  wire       obs_ovf      = csr_rdata[3];
  wire [2:0] obs_q_cnt    = csr_rdata[6:4];
  wire [7:0] obs_edge_cnt = csr_rdata[15:8];

  assign prop_reset_clean = !prev_rst || (
      !dpll_avail_o && !dpll_locked_o && !dpll_eof_o &&
      (!reading_stat || (!obs_active && !obs_ovf && (obs_q_cnt == 3'd0) && (obs_edge_cnt == 8'd0))) &&
      (!reading_trim || (csr_rdata == 16'd0))
  );

  assign prop_disable_gated = cfg_en_m || (
      !dpll_avail_o && !dpll_locked_o && !dpll_eof_o &&
      (!reading_stat || (!obs_active && (obs_q_cnt == 3'd0) && (obs_edge_cnt == 8'd0)))
  );

  assign prop_q_bounded = !reading_stat || (obs_q_cnt <= 3'd4);

  // Valid sign-extended 10-bit trim in [-512, +511]: upper 7 bits [15:9] are all 0 or all 1
  assign prop_trim_sext_valid = !reading_trim ||
                                (csr_rdata[15:9] == 7'b0000000) ||
                                (csr_rdata[15:9] == 7'b1111111);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    if (f_past_valid) begin
      assert (prop_reset_clean);
      assert (prop_disable_gated);
      assert (prop_q_bounded);
      assert (prop_trim_sext_valid);
    end
  end
`endif

endmodule
