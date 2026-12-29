/*
 * SPDX-License-Identifier: Apache-2.0
 * Formal Property Pack 2: FIFO Integrity & Strict Ordering for braavos_fifo.
 *
 * Instantiates `braavos_fifo` (4 x 16-bit FWFT) alongside an independent
 * shift-register reference queue and proves across all push/pop sequences:
 *   1. Flag consistency: empty == (level == 0), full == (level == 4),
 *      level <= 4, !(empty && full).
 *   2. No overflow corruption: push when full is ignored without corrupting data.
 *   3. No underflow corruption: pop when empty is ignored without corrupting count/ptr.
 *   4. Strict FIFO ordering & data integrity: whenever !empty, rdata == ref_head
 *      and level == ref_cnt.
 */
`default_nettype none

module formal_fifo (
    input  wire        clk,
    input  wire        rst,
    input  wire        push,
    input  wire [15:0] wdata,
    input  wire        pop,
    output wire        prop_flags_ok,
    output wire        prop_no_ovf_udf_ok,
    output wire        prop_order_data_ok,
    output wire        prop_all_ok
);
  wire [15:0] rdata;
  wire        empty, full;
  wire [2:0]  level;

  braavos_fifo dut (
      .clk(clk), .rst(rst), .flush_i(1'b0),
      .push(push), .wdata(wdata), .pop(pop),
      .rdata(rdata), .empty(empty), .full(full), .level(level)
  );

  // Independent shift-register golden reference queue (slot 0 = head)
  reg [15:0] ref_q [0:3];
  reg [2:0]  ref_cnt;
  reg        f_seen_rst;
  reg [2:0]  prev_level;
  reg        prev_push, prev_pop, prev_rst, prev_full, prev_empty;
  reg [15:0] prev_head;

  wire ref_do_push = push && (ref_cnt != 3'd4);
  wire ref_do_pop  = pop  && (ref_cnt != 3'd0);

  always @(posedge clk) begin
    prev_level <= level;
    prev_push  <= push;
    prev_pop   <= pop;
    prev_rst   <= rst;
    prev_full  <= full;
    prev_empty <= empty;
    prev_head  <= rdata;

    if (rst) begin
      f_seen_rst <= 1'b1;
      ref_cnt    <= 3'd0;
      ref_q[0]   <= 16'd0;
      ref_q[1]   <= 16'd0;
      ref_q[2]   <= 16'd0;
      ref_q[3]   <= 16'd0;
    end else if (f_seen_rst) begin
      case ({ref_do_push, ref_do_pop})
        2'b10: begin
          ref_q[ref_cnt[1:0]] <= wdata;
          ref_cnt <= ref_cnt + 3'd1;
        end
        2'b01: begin
          ref_q[0] <= ref_q[1];
          ref_q[1] <= ref_q[2];
          ref_q[2] <= ref_q[3];
          ref_cnt  <= ref_cnt - 3'd1;
        end
        2'b11: begin
          // Simultaneous pop from head + push to tail (only occurs when 1 <= cnt <= 3)
          ref_q[0] <= (ref_cnt == 3'd1) ? wdata : ref_q[1];
          ref_q[1] <= (ref_cnt == 3'd2) ? wdata : ref_q[2];
          ref_q[2] <= (ref_cnt == 3'd3) ? wdata : ref_q[3];
          ref_cnt  <= ref_cnt;
        end
        default: ;
      endcase
    end
  end

  // Properties (gated by f_seen_rst so post-reset reachable states are verified)
  assign prop_flags_ok = !f_seen_rst || (
      (empty == (level == 3'd0)) &&
      (full  == (level == 3'd4)) &&
      (level <= 3'd4) &&
      !(empty && full)
  );

  // Overflow/underflow non-corruption check against previous cycle
  wire ovf_ignored_ok = !(prev_full  && prev_push && !prev_pop && !prev_rst) || (level == 3'd4 && rdata == prev_head);
  wire udf_ignored_ok = !(prev_empty && prev_pop  && !prev_push && !prev_rst) || (level == 3'd0);
  assign prop_no_ovf_udf_ok = !f_seen_rst || (ovf_ignored_ok && udf_ignored_ok);

  // Strict FIFO ordering & data integrity
  assign prop_order_data_ok = !f_seen_rst || (
      (level == ref_cnt) &&
      (empty || (rdata == ref_q[0]))
  );

  assign prop_all_ok = prop_flags_ok && prop_no_ovf_udf_ok && prop_order_data_ok;

`ifdef FORMAL
  initial begin
    f_seen_rst = 1'b0;
    ref_cnt    = 3'd0;
    prev_rst   = 1'b1;
    prev_full  = 1'b0;
    prev_empty = 1'b1;
    prev_push  = 1'b0;
    prev_pop   = 1'b0;
    prev_level = 3'd0;
    prev_head  = 16'd0;
  end

  always @(posedge clk) begin
    if (f_seen_rst) begin
      assert(prop_flags_ok);
      assert(prop_no_ovf_udf_ok);
      assert(prop_order_data_ok);
      // Cover: full overflow attempt, empty underflow attempt, simultaneous push+pop
      cover(full && push && !pop);
      cover(empty && pop && !push);
      cover(!empty && !full && push && pop);
    end
  end
`endif
endmodule
