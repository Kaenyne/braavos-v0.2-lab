`default_nettype none
`timescale 1ns / 1ps

/*
 * Native 60 MHz Verilog testbench for BRAAVOS v0.4.1 Blind External Programmer Benchmark.
 * Instantiates unmodified src/braavos_v02_top.v (tt_um_lucasew0_braavos_v02) with
 * behavioral IHP 512x16 SRAM macros, bitwise pull-up/bidir/open-drain modeling,
 * and every-cycle contention & open-drain violation hardware counters.
 */
module tb_blind_stranger ();

  reg        clk = 1'b0;
  always #8.334 clk = ~clk;

  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [7:0] uio_ext_oe;
  reg  [7:0] uio_ext_val;
  reg  [7:0] uio_pullup;
  reg  [7:0] uio_od_check_mask;
  reg        mon_clear;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  wire [7:0] both_drv  = uio_oe & uio_ext_oe;
  wire [7:0] only_chip = uio_oe & ~uio_ext_oe;
  wire [7:0] only_ext  = ~uio_oe & uio_ext_oe;
  wire [7:0] neither   = ~uio_oe & ~uio_ext_oe;

  assign uio_in = (only_chip & uio_out)
                | (only_ext  & uio_ext_val)
                | (both_drv  & (uio_out & uio_ext_val))
                | (neither   & uio_pullup);

  wire [7:0] uio_contention = both_drv;
  wire [7:0] uio_od_viol    = uio_oe & uio_out & uio_od_check_mask;

  reg [31:0] cycle_cnt;
  reg [31:0] contention_cnt;
  reg [31:0] od_viol_cnt;

  always @(posedge clk) begin
    if (!rst_n || mon_clear) begin
      cycle_cnt      <= 32'd0;
      contention_cnt <= 32'd0;
      od_viol_cnt    <= 32'd0;
    end else begin
      cycle_cnt <= cycle_cnt + 32'd1;
      if (|uio_contention)
        contention_cnt <= contention_cnt + 32'd1;
      if (|uio_od_viol)
        od_viol_cnt <= od_viol_cnt + 32'd1;
    end
  end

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
