`default_nettype none
`timescale 1ns / 1ps

/*
 * Gate-Level Full-Chip Testbench with Native Cycle-by-Cycle X-Leakage Watchdog
 * for unmodified 28,559-cell flat post-ABC BRAAVOS v0.3 (`tt_um_lucasew0_braavos_v02`).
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

  assign uio_in         = chip_drv & ext_drv;
  assign uio_contention = uio_oe & uio_ext_oe;

  // Native 0-overhead cycle-by-cycle X/Z leakage watchdog (active after 4 post-reset clocks)
  reg [3:0]  rst_settle;
  reg [31:0] cycles_checked;
  reg [31:0] x_leak_cycles;

  initial begin
    rst_settle     = 4'd0;
    cycles_checked = 32'd0;
    x_leak_cycles  = 32'd0;
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      rst_settle <= 4'd0;
    end else if (rst_settle < 4'd8) begin
      rst_settle <= rst_settle + 4'd1;
    end else begin
      cycles_checked <= cycles_checked + 32'd1;
      if (((^uo_out) === 1'bx) || ((^uio_out) === 1'bx) || ((^uio_oe) === 1'bx)) begin
        if (x_leak_cycles < 32'd12)
          $display("[GL_XLEAK] cyc=%0d uo=%b uio_out=%b uio_oe=%b", cycles_checked, uo_out, uio_out, uio_oe);
        x_leak_cycles <= x_leak_cycles + 32'd1;
      end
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
