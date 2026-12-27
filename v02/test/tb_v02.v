`default_nettype none
`timescale 1ns / 1ps

/*
 * Testbench for BRAAVOS v0.2 Hybrid (tt_um_lucasew0_braavos_v02).
 * Supports both open-drain pull-up peers (uio_ext_low) and active push-pull
 * bidirectional peers (uio_ext_oe / uio_ext_val), exposing uio_contention
 * so cocotb tests can assert zero bus contention on every clock cycle.
 */
module tb_v02 ();

`ifdef DUMP_FST
  initial begin
    $dumpfile("tb_v02.fst");
    $dumpvars(0, tb_v02);
    #1;
  end
`endif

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

  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

`ifdef USE_POWER_PINS
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_lucasew0_braavos_v02 user_project (
`ifdef USE_POWER_PINS
      .VPWR   (VPWR),
      .VGND   (VGND),
`endif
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
