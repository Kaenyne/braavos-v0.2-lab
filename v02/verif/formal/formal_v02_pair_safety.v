/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 11: Paired VLIW Lockstep Comparator Safety
 * on BRAAVOS v0.2/v0.3 (`braavos_pair`).
 *
 * Pure black-box formal harness (uses `status = {age, 3'b000, first_tid, pending, enabled, fault}`):
 *   1. Counter Saturation & Monotonicity (Unbounded):
 *      - Absent `rst || configure`, `count` is monotonically non-decreasing,
 *        advances by at most 1 per cycle, and saturates cleanly at `16'hFFFF`
 *        (NEVER wraps back to `16'h0000`).
 *   2. First-Divergence / Fault-Freeze Latch Integrity (Unbounded):
 *      - Once any fault (`1` data mismatch, `2` same-thread overrun, `3` skew
 *        deadline) latches, `fault`, `count`, `first_word`, `second_word`,
 *        `first_tid`, `pending`, and `age` are 100% FROZEN and NEVER overwritten
 *        by any subsequent events until explicit `rst || configure`.
 *      - Exact Fault 1 (data mismatch), Fault 2 (same-thread overrun), and
 *        Fault 3 (window deadline) capture without incrementing `count`.
 *   3. Disabled Quiescence & Skew-Window Age Bound (Unbounded + BMC):
 *      - When `enabled == 0` (and `!rst && !configure`), no state ever mutates.
 *      - Whenever `pending == 1`, `age <= window` always.
 */
`default_nettype none

module formal_v02_pair_safety (
    input  wire        clk,
    input  wire        rst,
    input  wire        configure,
    input  wire [15:0] config_word,
    input  wire [1:0]  event_valid,
    input  wire [15:0] event_word,

    output wire        enabled,
    output wire [15:0] status,
    output wire [15:0] count,
    output wire [15:0] first_word,
    output wire [15:0] second_word,

    output wire        prop_count_sat_mono,
    output wire        prop_fault_freeze,
    output wire        prop_fault1_mismatch,
    output wire        prop_fault2_overrun,
    output wire        prop_fault3_deadline,
    output wire        prop_disabled_quiescent,
    output wire        prop_age_bounded
);

  braavos_pair u_dut (
      .clk         (clk),
      .rst         (rst),
      .configure   (configure),
      .config_word (config_word),
      .event_valid (event_valid),
      .event_word  (event_word),
      .enabled     (enabled),
      .status      (status),
      .count       (count),
      .first_word  (first_word),
      .second_word (second_word)
  );

  // Decode black-box status output: {age[7:0], 3'b000, first_tid, pending, enabled, fault[1:0]}
  wire [1:0] obs_fault     = status[1:0];
  wire       obs_pending   = status[3];
  wire       obs_first_tid = status[4];
  wire [7:0] obs_age       = status[15:8];

  reg [7:0]  window_m;
  reg        prev_rst_or_cfg;
  reg        prev_enabled;
  reg [1:0]  prev_fault;
  reg [15:0] prev_count;
  reg [15:0] prev_first_word;
  reg [15:0] prev_second_word;
  reg        prev_first_tid;
  reg        prev_pending;
  reg [7:0]  prev_age;
  reg [7:0]  prev_window;
  reg [1:0]  prev_evt_valid;
  reg [15:0] prev_evt_word;

  always @(posedge clk) begin
    if (rst)
      window_m <= 8'd0;
    else if (configure)
      window_m <= config_word[15:8];

    prev_rst_or_cfg  <= rst || configure;
    prev_enabled     <= enabled;
    prev_fault       <= obs_fault;
    prev_count       <= count;
    prev_first_word  <= first_word;
    prev_second_word <= second_word;
    prev_first_tid   <= obs_first_tid;
    prev_pending     <= obs_pending;
    prev_age         <= obs_age;
    prev_window      <= window_m;
    prev_evt_valid   <= event_valid;
    prev_evt_word    <= event_word;
  end

  // 1. Monotonicity & saturation at 0xFFFF (never wraps to 0!)
  assign prop_count_sat_mono =
      prev_rst_or_cfg || (
          (count >= prev_count) &&
          ((count == prev_count) || (count == (prev_count + 16'd1))) &&
          ((prev_count != 16'hFFFF) || (count == 16'hFFFF))
      );

  // 2. Sticky fault-freeze: once fault != 0, ALL latched diagnostics stay frozen
  assign prop_fault_freeze =
      prev_rst_or_cfg || (prev_fault == 2'd0) || (
          (obs_fault == prev_fault) &&
          (count == prev_count) &&
          (first_word == prev_first_word) &&
          (second_word == prev_second_word) &&
          (obs_first_tid == prev_first_tid) &&
          (obs_pending == prev_pending) &&
          (obs_age == prev_age)
      );

  // 3. Exact Fault 1 (data mismatch) capture
  wire trig_f1 = !prev_rst_or_cfg && prev_enabled && (prev_fault == 2'd0) &&
                 prev_pending && (|prev_evt_valid) &&
                 (prev_evt_valid[1] != prev_first_tid) &&
                 (prev_evt_word != prev_first_word);
  assign prop_fault1_mismatch =
      !trig_f1 || (
          (obs_fault == 2'd1) &&
          (first_word == prev_first_word) &&
          (second_word == prev_evt_word) &&
          (count == prev_count) &&
          !obs_pending
      );

  // 4. Exact Fault 2 (same-thread overrun) capture
  wire trig_f2 = !prev_rst_or_cfg && prev_enabled && (prev_fault == 2'd0) &&
                 prev_pending && (|prev_evt_valid) &&
                 (prev_evt_valid[1] == prev_first_tid);
  assign prop_fault2_overrun =
      !trig_f2 || (
          (obs_fault == 2'd2) &&
          (first_word == prev_first_word) &&
          (second_word == prev_evt_word) &&
          (count == prev_count) &&
          !obs_pending
      );

  // 5. Exact Fault 3 (skew-window deadline) capture
  wire trig_f3 = !prev_rst_or_cfg && prev_enabled && (prev_fault == 2'd0) &&
                 prev_pending && !(|prev_evt_valid) &&
                 (prev_age == prev_window);
  assign prop_fault3_deadline =
      !trig_f3 || (
          (obs_fault == 2'd3) &&
          (first_word == prev_first_word) &&
          (second_word == 16'd0) &&
          (count == prev_count) &&
          !obs_pending
      );

  // 6. Disabled quiescence
  assign prop_disabled_quiescent =
      prev_rst_or_cfg || prev_enabled || (
          (obs_fault == prev_fault) &&
          (count == prev_count) &&
          (first_word == prev_first_word) &&
          (second_word == prev_second_word) &&
          (obs_pending == prev_pending) &&
          (obs_age == prev_age)
      );

  // 7. Skew-window age bound (reachable invariant from reset)
  assign prop_age_bounded = !obs_pending || (obs_age <= window_m);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    assert (prop_age_bounded);
    if (f_past_valid) begin
      assert (prop_count_sat_mono);
      assert (prop_fault_freeze);
      assert (prop_fault1_mismatch);
      assert (prop_fault2_overrun);
      assert (prop_fault3_deadline);
      assert (prop_disabled_quiescent);
    end
  end
`endif

endmodule
