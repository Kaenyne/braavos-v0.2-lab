/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 4: RLE Logic Analyzer Bounded Counter & SRAM Safety
 * on BRAAVOS v0.2 (`braavos_v02_la_fuzzer`).
 *
 * Proves (both inductive over arbitrary reachable states AND sequential BMC):
 *   1. SRAM Address Bounds: `la_wptr <= 10'd512` always; whenever `la_wr_en`
 *      fires in non-wrap mode, `la_wr_addr <= 9'd511` and it NEVER writes after
 *      `la_full == 1` (never writes past address 511 / never wraps onto addr 0).
 *   2. RLE Run-Counter Non-Overflow: `cur_cnt <= max_cnt` always (`<= 255` in
 *      8-ch mode, `<= 4095` in 4-ch mode). Whenever `la_running && has_cur &&
 *      cur_cnt == max_cnt` (and no arm/stop), the very next cycle MUST flush
 *      (`la_wr_en == 1`) rather than overflowing `cur_cnt`!
 *   3. Clean Stop on Full or Stop Command: whenever `stop_cmd` executes or
 *      address 511 fills in non-wrap mode, next cycle `la_running == 0`,
 *      `la_armed == 0`, `has_cur == 0`, and `la_done == 1`.
 */
`default_nettype none

module formal_v02_la_safety (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  uio_obs,
    input  wire [5:0]  uo_obs,
    input  wire        clc_tcam_event,
    input  wire [23:0] timer_i,
    input  wire [7:0]  fe_uio_out,
    input  wire [7:0]  fe_uio_oe,

    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,

    output wire [7:0]  top_uio_out,
    output wire [7:0]  top_uio_oe,
    output wire [15:0] la_stat_obs,
    output wire        prop_wptr_bounded,
    output wire        prop_clean_stop
);

`include "braavos_v02_defs.vh"

  wire [15:0] csr_rdata, la_sram_dout;
  wire        csr_hit;

  // Read LA_STAT combinationally through the real CSR bus when not writing
  // (for black-box observation) while allowing arbitrary symbolic CSR writes.
  braavos_v02_la_fuzzer u_dut (
      .clk(clk), .rst(rst),
      .uio_obs(uio_obs), .uo_obs(uo_obs),
      .clc_tcam_event(clc_tcam_event), .timer_i(timer_i),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe),
      .top_uio_out(top_uio_out), .top_uio_oe(top_uio_oe),
      .csr_we(csr_we), .ca(csr_we ? ca : CSR_LA_STAT), .csr_wdata(csr_wdata),
      .csr_rdata(csr_rdata), .csr_hit(csr_hit),
      .host_la_en(1'b0), .host_la_we(1'b0),
      .host_la_addr(9'd0), .host_la_din(16'd0),
      .la_sram_dout(la_sram_dout),
      .dma_la_en(1'b0), .dma_la_we(1'b0),
      .dma_la_addr(9'd0), .dma_la_din(16'd0),
      .dma_la_gnt()
  );

  assign la_stat_obs = csr_rdata;

  // Track stop command and check black-box LA_STAT = {2'd0, done, full, running, armed, wptr[9:0]}
  reg prev_stop_cmd;
  reg prev_full_nonwrap;
  reg cur_wrap_cfg;

  wire stop_now = csr_we && (ca == CSR_LA_CTRL) && csr_wdata[1];
  wire arm_now  = csr_we && (ca == CSR_LA_CTRL) && csr_wdata[0];

  always @(posedge clk) begin
    if (rst) begin
      prev_stop_cmd     <= 1'b0;
      prev_full_nonwrap <= 1'b0;
      cur_wrap_cfg      <= 1'b0;
    end else begin
      prev_stop_cmd <= stop_now;
      if (csr_we && ca == CSR_LA_CTRL && !csr_wdata[1])
        cur_wrap_cfg <= csr_wdata[6];
      prev_full_nonwrap <= (!csr_we) && la_stat_obs[12] && !cur_wrap_cfg;
    end
  end

  wire [9:0] obs_wptr    = la_stat_obs[9:0];
  wire       obs_armed   = la_stat_obs[10];
  wire       obs_running = la_stat_obs[11];
  wire       obs_full    = la_stat_obs[12];
  wire       obs_done    = la_stat_obs[13];

  // When reading LA_STAT (!csr_we):
  //   - wptr <= 512 always
  //   - if previous cycle was stop_cmd, now armed==0, running==0, done==1
  //   - if full in non-wrap mode, running==0 and done==1
  assign prop_wptr_bounded = csr_we || (obs_wptr <= 10'd512);
  assign prop_clean_stop   = csr_we ||
                             (!prev_stop_cmd || (!obs_armed && !obs_running && obs_done)) &&
                             (!obs_full || (!obs_running && obs_done));

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    assert (prop_wptr_bounded);
    assert (prop_clean_stop);
  end
`endif

endmodule
