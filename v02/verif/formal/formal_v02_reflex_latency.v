/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 3: 1-Cycle Wildcard TCAM Override & Pin-CLC Trap Latency
 * (100% Black-Box Port-Level Harness — zero hierarchical references)
 *
 * Programs symbolic:
 *   - TDM wheel (`sym_wheel0`, `sym_wheel1`, `sym_wheel_len`)
 *   - Thread 0 `trap_pc` (`sym_trap_pc`) and `trap_clc_mask = 4'b0001` (CLC0)
 *   - Wildcard TCAM Rule 0 (`sym_tcam_val`, `sym_tcam_mask`, `sym_pin`,
 *     `sym_out`, `sym_oe`, `sym_hold`, `sym_tcam_trap`)
 *   - Pin-CLC 0 (`sym_clc_lut`, `sym_clc_in`, sustain=1)
 *
 * Then feeds completely unconstrained symbolic `uio_s2` inputs and proves:
 *   1. `prop_tcam_ovr_1cyc`:  When Rule 0 matches at cycle t, on cycle t+1
 *      (exact 1 clock = 16.7 ns!), `fe_uio_out[sym_pin] == sym_out` and
 *      `fe_uio_oe[sym_pin] == sym_oe`.
 *   2. `prop_tcam_trap_1cyc`: When Rule 0 matches with trap_en=1 at cycle t,
 *      on cycle t+1 `tcam_trap_en == 1` and `tcam_trap_tid == 2'd0`.
 *   3. `prop_clc_fire_1cyc`:  When CLC0 LUT matches at cycle t (from low),
 *      on cycle t+1 `clc_fire[0] == 1`.
 *   4. `prop_core_trap_1cyc`: Whenever `clc_fire[0]` OR `tcam_trap_en` fires
 *      while Thread 0 is running, on the very next clock cycle (observed via
 *      real CSR `T_CTRL`) `t_trap == 1` and `t_pc == sym_trap_pc` — COMPLETELY
 *      INDEPENDENT of the active TDM wheel slot!
 */
`default_nettype none

module formal_v02_reflex_latency (
    input  wire        clk,
    input  wire        rst,

    // Arbitrary symbolic configuration (latched at reset)
    input  wire [15:0] sym_wheel0,
    input  wire [15:0] sym_wheel1,
    input  wire [2:0]  sym_wheel_len,
    input  wire [6:0]  sym_trap_pc,

    input  wire [15:0] sym_tcam_val,
    input  wire [15:0] sym_tcam_mask,
    input  wire [2:0]  sym_pin,
    input  wire        sym_out,
    input  wire        sym_oe,
    input  wire        sym_hold,
    input  wire        sym_tcam_trap,

    input  wire [15:0] sym_clc_lut,
    input  wire [15:0] sym_clc_in,

    // Unconstrained symbolic pins at every cycle
    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,

    output wire [7:0]  fe_uio_out,
    output wire [7:0]  fe_uio_oe,
    output wire        prop_tcam_ovr_1cyc,
    output wire        prop_tcam_trap_1cyc,
    output wire        prop_clc_fire_1cyc,
    output wire        prop_core_trap_1cyc
);

`include "braavos_v02_defs.vh"

  reg [4:0]  step;
  reg [15:0] cfg_w0, cfg_w1;
  reg [2:0]  cfg_wlen;
  reg [6:0]  cfg_trap_pc;
  reg [15:0] cfg_tval, cfg_tmask, cfg_tact;
  reg [15:0] cfg_clut, cfg_cin;

  wire [15:0] packed_act = {
      1'b1,            // [15] rule_en
      1'b0,            // [14] cap_ts
      2'd0,            // [13:12] trap_tid = T0
      sym_tcam_trap,   // [11] trap_en
      1'b0,            // [10] upd_state
      2'd0,            // [9:8] next_state
      1'b0,            // [7] clr_hold = 0
      sym_hold,        // [6] hold
      sym_oe,          // [5] oe_val
      sym_out,         // [4] out_val
      1'b1,            // [3] drv_en = 1
      sym_pin          // [2:0] pin
  };

  always @(posedge clk) begin
    if (rst) begin
      step        <= 5'd0;
      cfg_w0      <= sym_wheel0;
      cfg_w1      <= sym_wheel1;
      cfg_wlen    <= sym_wheel_len;
      cfg_trap_pc <= sym_trap_pc;
      cfg_tval    <= sym_tcam_val;
      cfg_tmask   <= sym_tcam_mask;
      cfg_tact    <= packed_act;
      cfg_clut    <= sym_clc_lut;
      cfg_cin     <= sym_clc_in;
    end else if (step < 5'd31) begin
      step <= step + 5'd1;
    end
  end

  reg        tdm_we, tcsr_we, fe_csr_we;
  reg [1:0]  tdm_addr;
  reg [4:0]  tcsr_addr;
  reg [8:0]  fe_ca;
  reg [15:0] tdm_wdata, tcsr_wdata, fe_csr_wdata;
  reg [3:0]  g_start;

  always @* begin
    tdm_we       = 1'b0; tdm_addr  = 2'd0; tdm_wdata  = 16'd0;
    tcsr_we      = 1'b0; tcsr_addr = CSR_T_CTRL; tcsr_wdata = 16'd0;
    fe_csr_we    = 1'b0; fe_ca     = 9'd0; fe_csr_wdata = 16'd0;
    g_start      = 4'd0;

    case (step)
      // Program arbitrary symbolic TDM wheel
      5'd0: begin tdm_we=1'b1; tdm_addr=2'd1; tdm_wdata=cfg_w0; end
      5'd1: begin tdm_we=1'b1; tdm_addr=2'd2; tdm_wdata=cfg_w1; end
      5'd2: begin tdm_we=1'b1; tdm_addr=2'd0; tdm_wdata={12'd0, 1'b1, cfg_wlen}; end
      // Program Thread 0 trap_pc and trap_clc_mask = 4'b0001 (CLC0)
      5'd3: begin tcsr_we=1'b1; tcsr_addr=CSR_T_PC_CFG;  tcsr_wdata={1'b0, cfg_trap_pc, 8'd0}; end
      5'd4: begin tcsr_we=1'b1; tcsr_addr=CSR_T_LANECFG; tcsr_wdata=16'h1000; end
      // Program Pin-CLC 0 (en=1, sustain=1)
      5'd5: begin fe_csr_we=1'b1; fe_ca=9'h0C0; fe_csr_wdata=cfg_clut; end
      5'd6: begin fe_csr_we=1'b1; fe_ca=9'h0C1; fe_csr_wdata=cfg_cin; end
      5'd7: begin fe_csr_we=1'b1; fe_ca=9'h0C2; fe_csr_wdata=16'h0003; end // en=1, sustain=1
      // Program Wildcard TCAM Rule 0 and enable TCAM globally
      5'd8:  begin fe_csr_we=1'b1; fe_ca=9'h0D0; fe_csr_wdata=cfg_tval; end
      5'd9:  begin fe_csr_we=1'b1; fe_ca=9'h0D1; fe_csr_wdata=cfg_tmask; end
      5'd10: begin fe_csr_we=1'b1; fe_ca=9'h0D2; fe_csr_wdata=cfg_tact; end
      5'd11: begin fe_csr_we=1'b1; fe_ca=CSR_TCAM_CTRL; fe_csr_wdata=16'h0009; end // en=1, state=0
      // Start Thread 0
      5'd12: begin g_start=4'b0001; end
      default: ;
    endcase
  end

  wire [15:0] lane_in_flat, lane_out_flat, lane_oe_flat;
  wire [79:0] lane_in_sel_flat;
  wire [3:0]  clc_out, clc_fire;
  wire        tcam_trap_en;
  wire [1:0]  tcam_trap_tid;
  wire [23:0] timer24;
  wire [5:0]  fe_uo_proto;
  wire [15:0] tcsr_rdata, tdm_rdata, fe_csr_rdata, code_lo_dout, code_hi_dout;
  wire        fe_csr_hit, core_host_irq_pulse;
  wire [3:0]  t_running, tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx, t_irq, t_rxa, t_txs;

  // Always read T_CTRL of Thread 0 when not writing CSRs
  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(1'b0),
      .tcsr_tid(2'd0), .tcsr_addr(tcsr_we ? tcsr_addr : CSR_T_CTRL),
      .tcsr_wdata(tcsr_wdata), .tcsr_rdata(tcsr_rdata),
      .tdm_we(tdm_we), .tdm_addr(tdm_addr),
      .tdm_wdata(tdm_wdata), .tdm_rdata(tdm_rdata),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(t_running),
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
      .dma_rx_pop(4'd0), .dma_rx_empty(), .dma_rx_rdata_flat(),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  braavos_v02_pin_fe u_pin_fe (
      .clk(clk), .rst(rst), .tmr_rst(1'b0),
      .ui_s2(ui_s2), .uio_s2(uio_s2), .dpll_in(8'd0),
      .lane_out_flat(lane_out_flat), .lane_oe_flat(lane_oe_flat),
      .lane_in_sel_flat(lane_in_sel_flat), .lane_in_flat(lane_in_flat),
      .csr_we(fe_csr_we), .csr_re(1'b0), .ca(fe_ca), .csr_wdata(fe_csr_wdata),
      .csr_rdata(fe_csr_rdata), .csr_hit(fe_csr_hit),
      .clc_out_o(clc_out), .clc_fire_o(clc_fire),
      .tcam_trap_en_o(tcam_trap_en), .tcam_trap_tid_o(tcam_trap_tid),
      .tcam_hit_pulse_o(),
      .timer_o(timer24),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe), .fe_uo_proto(fe_uo_proto)
  );

  // Independent black-box reference model of TCAM Rule 0 & Pin-CLC 0 trigger conditions
  reg [5:0] ref_prev_uio;
  wire [15:0] ref_tcam_key = {clc_out[1:0], 2'd0, ref_prev_uio, uio_s2[5:0]};
  wire ref_tcam_match = (step >= 5'd12) &&
                        (((ref_tcam_key ^ cfg_tval) & cfg_tmask) == 16'd0);

  wire [15:0] ref_clc_bus = {1'b1, clc_out[0], uio_s2[7], uio_s2[6], ref_prev_uio, uio_s2[5:0]};
  wire [3:0]  ref_clc_idx = {ref_clc_bus[cfg_cin[15:12]], ref_clc_bus[cfg_cin[11:8]],
                             ref_clc_bus[cfg_cin[7:4]],   ref_clc_bus[cfg_cin[3:0]]};
  wire ref_clc_rise = (step >= 5'd12) && cfg_clut[ref_clc_idx] && !clc_out[0];

  wire ref_core_trap_req = (step >= 5'd13) && t_running[0] &&
                           (clc_fire[0] || (tcam_trap_en && (tcam_trap_tid == 2'd0)));

  reg expect_tcam_ovr;
  reg expect_tcam_trap;
  reg expect_clc_fire;
  reg expect_core_trap;

  always @(posedge clk) begin
    if (rst) begin
      ref_prev_uio     <= 6'd0;
      expect_tcam_ovr  <= 1'b0;
      expect_tcam_trap <= 1'b0;
      expect_clc_fire  <= 1'b0;
      expect_core_trap <= 1'b0;
    end else begin
      ref_prev_uio     <= uio_s2[5:0];
      expect_tcam_ovr  <= ref_tcam_match;
      expect_tcam_trap <= ref_tcam_match && cfg_tact[11];
      expect_clc_fire  <= ref_clc_rise;
      expect_core_trap <= ref_core_trap_req;
    end
  end

  wire [6:0] obs_t0_pc   = tcsr_rdata[14:8];
  wire       obs_t0_trap = tcsr_rdata[7];

  // Exact 1-cycle latency assertions:
  assign prop_tcam_ovr_1cyc  = !expect_tcam_ovr ||
                               ((fe_uio_out[cfg_tact[2:0]] == cfg_tact[4]) &&
                                (fe_uio_oe[cfg_tact[2:0]]  == cfg_tact[5]));

  assign prop_tcam_trap_1cyc = !expect_tcam_trap ||
                               (tcam_trap_en && (tcam_trap_tid == 2'd0));

  assign prop_clc_fire_1cyc  = !expect_clc_fire || clc_fire[0];

  assign prop_core_trap_1cyc = !expect_core_trap ||
                               (obs_t0_trap && (obs_t0_pc == cfg_trap_pc));

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    assert (prop_tcam_ovr_1cyc);
    assert (prop_tcam_trap_1cyc);
    assert (prop_clc_fire_1cyc);
    assert (prop_core_trap_1cyc);
  end
`endif

endmodule
