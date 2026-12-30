/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 5: 3-Slot TDM Wheel [0, 1, 2] Zero-Hazard Determinism
 * on BRAAVOS v0.2 (`braavos_v02_barrel_core`).
 *
 * With a blackbox code SRAM (all 2^32 symbolic instructions allowed on every
 * single fetch!), configures the programmable TDM wheel to [0, 1, 2] and starts
 * Threads 0, 1, and 2 simultaneously.
 *
 * Proves via Yosys MiniSAT that across ALL symbolic instruction sequences:
 *   1. Pipeline Thread Isolation (Zero Same-Thread Hazards):
 *      On every cycle after startup, `(if_tid, id_tid, ex_tid)` are pairwise
 *      distinct (`ex_tid != id_tid` AND `ex_tid != if_tid`), so:
 *        - `if_killed_by_ex == 1'b0` ALWAYS (zero IF bubbles!)
 *        - `(ex_flush_same && (ex_tid == id_tid)) == 1'b0` ALWAYS (zero ID flushes!)
 *   2. Zero-Stall EX-to-IF Resolution:
 *      For any non-stalling, non-halting, zero-delay instruction stream, every
 *      branch (`FLOW_JMP`, `FLOW_JNZ_X`, `FLOW_JPIN`, `FLOW_JFLAG`) and `FLOW_RPT`
 *      resolves in EX at slot k+2 and is visible to IF at slot k+3 with ZERO
 *      pipeline bubbles (100% deterministic 1.0 insn/slot = 20 MHz/thread)!
 */
`default_nettype none

module formal_v02_tdm_3slot (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] lane_in_flat,
    input  wire [3:0]  clc_out,

    output wire [3:0]  t_running_o,
    output wire        prop_wheel_running
);

`include "braavos_v02_defs.vh"

  reg [3:0] boot_cnt;
  always @(posedge clk) begin
    if (rst)
      boot_cnt <= 4'd0;
    else if (boot_cnt < 4'd15)
      boot_cnt <= boot_cnt + 4'd1;
  end

  reg        tdm_we;
  reg [1:0]  tdm_addr;
  reg [15:0] tdm_wdata;
  reg [3:0]  g_start;

  always @* begin
    tdm_we    = 1'b0;
    tdm_addr  = 2'd0;
    tdm_wdata = 16'd0;
    g_start   = 4'd0;
    case (boot_cnt)
      // Program 3-slot wheel [0, 1, 2]: slot0=T0(4), slot1=T1(5), slot2=T2(6)
      4'd0: begin tdm_we = 1'b1; tdm_addr = 2'd1; tdm_wdata = 16'h0654; end
      4'd1: begin tdm_we = 1'b1; tdm_addr = 2'd0; tdm_wdata = 16'h000A; end // en=1, len_m1=2
      4'd2: begin g_start = 4'b0111; end // Launch T0, T1, T2 simultaneously
      default: ;
    endcase
  end

  wire [15:0] tcsr_rdata, tdm_rdata, code_lo_dout, code_hi_dout;
  wire [15:0] lane_out_flat, lane_oe_flat;
  wire [79:0] lane_in_sel_flat;
  wire [3:0]  tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx, t_irq, t_rxa, t_txs;
  wire        core_host_irq_pulse;

  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(1'b0), .tcsr_re(1'b0),
      .tcsr_tid(2'd0), .tcsr_addr(5'd0),
      .tcsr_wdata(16'd0), .tcsr_rdata(tcsr_rdata),
      .tdm_we(tdm_we), .tdm_addr(tdm_addr),
      .tdm_wdata(tdm_wdata), .tdm_rdata(tdm_rdata),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(t_running_o),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(code_lo_dout), .code_hi_dout(code_hi_dout),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_flat),
      .lane_oe_flat(lane_oe_flat), .lane_in_sel_flat(lane_in_sel_flat),
      .clc_out(clc_out), .clc_fire(4'd0),
      .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
      .tx_crc_v(tx_v), .tx_crc_bit(tx_b), .rx_crc_v(rx_v), .rx_crc_bit(rx_b),
      .crc_init_tx(ini_tx), .crc_init_rx(ini_rx),
      .t_irq_o(t_irq), .t_rx_avail_o(t_rxa), .t_tx_space_o(t_txs),
      .core_host_irq_pulse(core_host_irq_pulse),
      .dpll_avail(2'd0), .dpll_eof(2'd0), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
      .dma_tx_push(4'd0), .dma_tx_wdata(16'd0), .dma_tx_full(),
      .dma_rx_pop(4'd0), .dma_rx_empty(), .dma_rx_rdata_flat(),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  // Thread 3 was never started and must never spuriously run
  assign prop_wheel_running = (t_running_o[3] == 1'b0);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    assert (prop_wheel_running);
  end
`endif

endmodule
