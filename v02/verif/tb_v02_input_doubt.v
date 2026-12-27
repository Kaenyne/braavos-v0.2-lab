`default_nettype none
`timescale 1ns / 1ps

/*
 * Random 1-Clock Input Uncertainty ("Metastability / Sampling-Edge Doubt")
 * Testbench Wrapper for unmodified BRAAVOS v0.3 (`tt_um_lucasew0_braavos_v02`).
 *
 * Every external protocol input pin transition on `uio_in[7:0]` (masked by
 * `+DOUBT_MASK=<hex>`) is independently (or bus-correlated via `+DOUBT_CORR=1`)
 * delayed by 0 or 1 full 60 MHz clock cycle (16.67 ns sampling-edge doubt)
 * right before entering the chip's 2-FF input synchronizer!
 *
 * Plusargs:
 *   +DOUBT_EN=<0|1>    : enable random 0/1-clk input doubt (default 1)
 *   +DOUBT_SEED=<int>  : deterministic xorshift32 PRNG seed (default 1)
 *   +DOUBT_MASK=<hex>  : 8-bit pin mask on uio_in (default ff)
 *   +DOUBT_CORR=<0|1>  : 0 = independent per-pin skew (worst case), 1 = shared-bus edge doubt
 */
module tb_v02 ();

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);

  // True wire state exposed to cocotb protocol monitors & peers
  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

  // -------------------------------------------------------------------------
  // Hardware Random 0/1-Clock Sampling-Edge Doubt Channel (60 MHz = 16.67 ns)
  // -------------------------------------------------------------------------
  reg        doubt_en;
  reg        doubt_corr;
  reg  [7:0] doubt_mask;
  reg [31:0] prng;
  reg  [7:0] prev_raw;
  reg [31:0] doubt_edges_total;
  reg [31:0] doubt_edges_delayed;
  integer    seed_arg;
  integer    tmp_int;

  initial begin
    doubt_en   = 1'b1;
    doubt_corr = 1'b0;
    doubt_mask = 8'hFF;
    seed_arg   = 1;
    if ($value$plusargs("DOUBT_EN=%d", tmp_int))   doubt_en   = (tmp_int != 0);
    if ($value$plusargs("DOUBT_CORR=%d", tmp_int)) doubt_corr = (tmp_int != 0);
    if ($value$plusargs("DOUBT_MASK=%h", tmp_int)) doubt_mask = tmp_int[7:0];
    if ($value$plusargs("DOUBT_SEED=%d", seed_arg)) begin end
    prng = (seed_arg ^ 32'h9E3779B9);
    if (prng == 32'd0) prng = 32'hA5A55A5A;
    prev_raw            = 8'hFF;
    doubt_edges_total   = 32'd0;
    doubt_edges_delayed = 32'd0;
  end

  wire [7:0] edge_now   = (rst_n && doubt_en) ? (doubt_mask & (uio_in ^ prev_raw)) : 8'd0;
  wire [7:0] coin_eff   = doubt_corr ? {8{prng[0]}} : prng[7:0];
  wire [7:0] delay_mask = edge_now & coin_eff;

  // Signal entering unmodified BRAAVOS v0.3 pad input:
  //   delay_mask[k]==0 -> 0-clock delay (uio_in[k] sampled on THIS posedge clk)
  //   delay_mask[k]==1 -> 1-clock delay (prev_raw[k] sampled on THIS posedge, uio_in[k] on NEXT posedge!)
  wire [7:0] dut_uio_in = (delay_mask & prev_raw) | (~delay_mask & uio_in);

  function [31:0] xorshift32;
    input [31:0] x;
    reg   [31:0] t;
    begin
      t = x;
      t = t ^ (t << 13);
      t = t ^ (t >> 17);
      t = t ^ (t << 5);
      xorshift32 = (t == 32'd0) ? 32'h13579BDF : t;
    end
  endfunction

  integer k;
  always @(posedge clk) begin
    if (!rst_n) begin
      prev_raw <= uio_in;
    end else begin
      prev_raw <= uio_in;
      prng     <= xorshift32(prng);
      for (k = 0; k < 8; k = k + 1) begin
        if (edge_now[k] === 1'b1) begin
          doubt_edges_total <= doubt_edges_total + 32'd1;
          if (delay_mask[k] === 1'b1)
            doubt_edges_delayed <= doubt_edges_delayed + 32'd1;
        end
      end
    end
  end

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (dut_uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
