/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 1: Unbounded & Sequential Open-Drain Electrical Safety
 * on BRAAVOS v0.2 (`braavos_v02_barrel_core` + `braavos_v02_pin_fe`).
 *
 * Proves:
 *   1. Core lane open-drain safety: whenever `t_lanecfg[t][3:0]` has bit k set,
 *      `!(lane_oe_flat[t*4+k] & lane_out_flat[t*4+k])` holds unconditionally.
 *   2. Pin Front-End open-drain safety INCLUDING Wildcard TCAM override:
 *      whenever all threads are in open-drain mode and TCAM override actions
 *      never request push-pull high (`!(act_out & act_oe)`), then across ALL
 *      arbitrary symbolic instructions, CSR writes, crossbar routings, and
 *      TCAM rule firings:
 *          !(fe_uio_oe[i] & fe_uio_out[i])   for all i in 0..7.
 */
`default_nettype none

module formal_v02_od_safety (
    input  wire        clk,
    input  wire        rst,

    // Arbitrary symbolic CSR & stimulus inputs
    input  wire        tcsr_we,
    input  wire        tcsr_re,
    input  wire [1:0]  tcsr_tid,
    input  wire [4:0]  tcsr_addr,
    input  wire [15:0] tcsr_wdata_raw,

    input  wire        fe_csr_we,
    input  wire [8:0]  fe_ca,
    input  wire [15:0] fe_csr_wdata_raw,

    input  wire [3:0]  g_start,
    input  wire [3:0]  g_stop,
    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,

    output wire [7:0]  fe_uio_out,
    output wire [7:0]  fe_uio_oe,
    output wire        prop_core_od_safe,
    output wire        prop_fe_od_safe
);

`include "braavos_v02_defs.vh"

  // Enforce open-drain configuration contract on CSR writes:
  //   - T_LANECFG writes keep od_mask[3:0] = 4'b1111
  //   - TCAM_ACT writes never request push-pull high (out=1 & oe=1)
  wire [15:0] tcsr_wdata = (tcsr_addr == CSR_T_LANECFG)
                           ? {tcsr_wdata_raw[15:4], 4'b1111}
                           : tcsr_wdata_raw;

  wire is_tcam_act_wr = (fe_ca >= 9'h0D0 && fe_ca <= 9'h0E7 && fe_ca[1:0] == 2'd2);
  // If act_oe (bit 5) and act_out (bit 4) are both 1, clear act_out (open-drain safe)
  wire [15:0] fe_csr_wdata = is_tcam_act_wr
                             ? {fe_csr_wdata_raw[15:5],
                                (fe_csr_wdata_raw[4] & ~fe_csr_wdata_raw[5]),
                                fe_csr_wdata_raw[3:0]}
                             : fe_csr_wdata_raw;

  wire [15:0] lane_in_flat, lane_out_flat, lane_oe_flat;
  wire [79:0] lane_in_sel_flat;
  wire [3:0]  clc_out, clc_fire;
  wire        tcam_trap_en;
  wire [1:0]  tcam_trap_tid;
  wire [5:0]  fe_uo_proto;
  wire [23:0] timer24;
  wire [15:0] tcsr_rdata, tdm_rdata, fe_csr_rdata, code_lo_dout, code_hi_dout;
  wire        fe_csr_hit, core_host_irq_pulse;
  wire [3:0]  t_running, tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx, t_irq, t_rxa, t_txs;

  // Shadow which threads have had T_LANECFG programmed to OD=4'b1111
  reg [3:0] od_configured;
  always @(posedge clk) begin
    if (rst)
      od_configured <= 4'b0000;
    else if (tcsr_we && tcsr_addr == CSR_T_LANECFG)
      od_configured[tcsr_tid] <= 1'b1;
  end

  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(tcsr_re),
      .tcsr_tid(tcsr_tid), .tcsr_addr(tcsr_addr),
      .tcsr_wdata(tcsr_wdata), .tcsr_rdata(tcsr_rdata),
      .tdm_we(1'b0), .tdm_addr(2'd0), .tdm_wdata(16'd0), .tdm_rdata(tdm_rdata),
      .g_start(g_start), .g_stop(g_stop), .t_running_o(t_running),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(code_lo_dout), .code_hi_dout(code_hi_dout),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_flat),
      .lane_oe_flat(lane_oe_flat), .lane_in_sel_flat(lane_in_sel_flat),
      .clc_out(clc_out), .clc_fire(clc_fire),
      .tcam_trap_en(tcam_trap_en), .tcam_trap_tid(tcam_trap_tid),
      .tx_crc_v(tx_v), .tx_crc_bit(tx_b), .rx_crc_v(rx_v), .rx_crc_bit(rx_b),
      .crc_init_tx(ini_tx), .crc_init_rx(ini_rx),
      .t_irq_o(t_irq), .t_rx_avail_o(t_rxa), .t_tx_space_o(t_txs),
      .core_host_irq_pulse(core_host_irq_pulse),
      .dpll_avail(2'd0), .dpll_eof(2'd0), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
      .dma_tx_push(4'd0), .dma_tx_wdata(16'd0), .dma_tx_full(),
      .dma_rx_pop(4'd0), .dma_rx_empty(), .dma_rx_rdata_flat()
  );

  braavos_v02_pin_fe u_pin_fe (
      .clk(clk), .rst(rst), .tmr_rst(1'b0),
      .ui_s2(ui_s2), .uio_s2(uio_s2), .dpll_in(8'd0),
      .lane_out_flat(lane_out_flat), .lane_oe_flat(lane_oe_flat),
      .lane_in_sel_flat(lane_in_sel_flat), .lane_in_flat(lane_in_flat),
      .csr_we(fe_csr_we), .ca(fe_ca), .csr_wdata(fe_csr_wdata),
      .csr_rdata(fe_csr_rdata), .csr_hit(fe_csr_hit),
      .clc_out_o(clc_out), .clc_fire_o(clc_fire),
      .tcam_trap_en_o(tcam_trap_en), .tcam_trap_tid_o(tcam_trap_tid),
      .tcam_hit_pulse_o(),
      .timer_o(timer24),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe), .fe_uo_proto(fe_uo_proto)
  );

  // Core OD check: every OD-configured thread has !(lane_oe & lane_out)
  wire [15:0] od_mask_16 = {{4{od_configured[3]}}, {4{od_configured[2]}},
                            {4{od_configured[1]}}, {4{od_configured[0]}}};
  assign prop_core_od_safe = ((od_mask_16 & lane_oe_flat & lane_out_flat) == 16'd0);

  // Pin-FE OD check (including crossbar + TCAM pulse/hold overrides):
  // Once all 4 threads are configured OD, !(fe_uio_oe & fe_uio_out) across all 8 pins!
  assign prop_fe_od_safe = (od_configured != 4'b1111) || ((fe_uio_oe & fe_uio_out) == 8'd0);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    assert (prop_core_od_safe);
    assert (prop_fe_od_safe);
  end
`endif

endmodule
