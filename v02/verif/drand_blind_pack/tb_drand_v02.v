`default_nettype none
`timescale 1ns / 1ps

/*
 * Fast native-clock testbench wrapper for BRAAVOS v0.2/v0.3.3 frozen RTL
 * (tt_um_lucasew0_braavos_v02). Identical external pull-up, open-drain, and
 * contention wiring to v02/test/tb_v02.v, with a native Verilog 60 MHz clock
 * generator so multi-millisecond real-world protocols (DALI 1200 bps,
 * Wiegand-26 500 bps) simulate at full native iverilog speed.
 */
module tb_drand_v02 ();

  reg        clk = 1'b0;
  always #8.334 clk = ~clk;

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

  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

  tt_um_lucasew0_braavos_v02 user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
