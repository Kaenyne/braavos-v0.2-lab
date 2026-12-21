`default_nettype none
`timescale 1ns / 1ps

/* Testbench for CHRONOS. The bidirectional pins are modelled as pulled-up wires:
   a pin reads 0 when the chip drives 0 or when the test pulls it low (uio_ext_low). */
module tb ();

  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  reg clk;
  reg rst_n;
  reg ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  assign uio_in = ((uio_oe & uio_out) | ~uio_oe) & ~uio_ext_low;

  tt_um_lucasew0_chronos user_project (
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
