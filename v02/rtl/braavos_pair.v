// SPDX-License-Identifier: Apache-2.0
//
// Paired VLIW Lockstep Comparator (integrated from upstream codex/braavos-paired-vliw).
// One execute port supplies at most one event per clock. Count saturates.
// Window W accepts gaps of 1..W+1 clocks, measured at instruction commit.
`default_nettype none

module braavos_pair (
    input  wire        clk,
    input  wire        rst,
    input  wire        configure,
    input  wire [15:0] config_word,
    input  wire [1:0]  event_valid,
    input  wire [15:0] event_word,
    output reg         enabled,
    output wire [15:0] status,
    output reg  [15:0] count,
    output reg  [15:0] first_word,
    output reg  [15:0] second_word
);
  reg       pending;
  reg       first_tid;
  reg [1:0] fault; // 1 data mismatch, 2 second event from same thread, 3 deadline
  reg [7:0] window;
  reg [7:0] age;

  assign status = {age, 3'b000, first_tid, pending, enabled, fault};

  always @(posedge clk) begin
    if (rst || configure) begin
      enabled     <= !rst && config_word[0];
      window      <= rst ? 8'd0 : config_word[15:8];
      age         <= 8'd0;
      pending     <= 1'b0;
      first_tid   <= 1'b0;
      fault       <= 2'd0;
      count       <= 16'd0;
      first_word  <= 16'd0;
      second_word <= 16'd0;
    end else if (enabled && (fault == 2'd0)) begin
      if (|event_valid) begin
        if (!pending) begin
          pending    <= 1'b1;
          first_tid  <= event_valid[1];
          first_word <= event_word;
          age        <= 8'd0;
        end else begin
          second_word <= event_word;
          pending     <= 1'b0;
          if (event_valid[1] == first_tid)
            fault <= 2'd2;
          else if (event_word != first_word)
            fault <= 2'd1;
          else if (!(&count))
            count <= count + 16'd1;
        end
      end else if (pending) begin
        if (age == window) begin
          fault       <= 2'd3;
          pending     <= 1'b0;
          second_word <= 16'd0;
        end else begin
          age <= age + 8'd1;
        end
      end
    end
  end

  wire _unused_pair = &{config_word[7:1], 1'b0};
endmodule
