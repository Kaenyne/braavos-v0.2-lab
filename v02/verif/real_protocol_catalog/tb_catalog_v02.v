`default_nettype none
`timescale 1ns / 1ps

/*
 * Fast native-clock testbench wrapper for BRAAVOS v0.3.3 frozen RTL
 * (tt_um_lucasew0_braavos_v02). Models external pull-ups, open-drain
 * responders, push-pull external peers, optional PCB loopback jumpers
 * (uio[0]->uio[1] for MIDI THRU, uio[0]->uio[3] for I2S loopback), and
 * exact pin-level bus contention detection (`uio_oe & uio_ext_oe`).
 */
module tb_catalog_v02 ();

  reg        clk = 1'b0;
  always #8.334 clk = ~clk;

  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_low;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;
  reg        loop_0_to_1;
  reg        loop_0_to_3;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  wire [7:0] uio_contention;

  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low);
  wire [7:0] raw_in   = chip_drv & ext_drv;

  assign uio_in[0]      = raw_in[0];
  assign uio_in[1]      = loop_0_to_1 ? chip_drv[0] : raw_in[1];
  assign uio_in[2]      = raw_in[2];
  assign uio_in[3]      = loop_0_to_3 ? chip_drv[0] : raw_in[3];
  assign uio_in[7:4]    = raw_in[7:4];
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
