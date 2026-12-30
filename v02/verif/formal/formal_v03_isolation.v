/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.3 Formal Thread Non-Interference & Hardware Isolation SAT Harnesses
 * (100% pure Yosys-synthesizable Verilog-2005, zero hierarchical dot-refs).
 */
`default_nettype none

// ============================================================================
// Proof 1a: Halted Thread T0 Architectural Invariance under Arbitrary Tj != T0
// ============================================================================
module formal_v03_iso_p1a_halted (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] lane_in_flat,
    input  wire [3:0]  clc_out,
    input  wire [1:0]  dpll_avail,
    input  wire [1:0]  dpll_eof,
    input  wire [15:0] init_t0_txword,
    input  wire [6:0]  init_t0_start_pc,
    input  wire [4:0]  audit_csr_addr,
    input  wire        ext2_csr_we_sym,
    input  wire [8:0]  ext2_ca_sym,
    input  wire [15:0] ext2_wdata_sym,

    output wire [3:0]  t_running_o,
    output wire [3:0]  t0_lane_out_o,
    output wire [3:0]  t0_lane_oe_o,
    output wire [15:0] t0_csr_obs,
    output wire [63:0] dma_rx_rdata_o
);

`include "braavos_v02_defs.vh"

  reg [3:0] cyc;
  always @(posedge clk) begin
    if (rst) cyc <= 4'd0;
    else if (cyc < 4'd15) cyc <= cyc + 4'd1;
  end

  reg        tcsr_we;
  reg [1:0]  tcsr_tid;
  reg [4:0]  tcsr_addr;
  reg [15:0] tcsr_wdata;
  reg [3:0]  g_start;

  always @* begin
    tcsr_we    = 1'b0;
    tcsr_tid   = 2'd0;
    tcsr_addr  = audit_csr_addr;
    tcsr_wdata = 16'd0;
    g_start    = 4'd0;
    case (cyc)
      4'd0: begin
        tcsr_we    = 1'b1;
        tcsr_tid   = 2'd0;
        tcsr_addr  = CSR_T_TXDATA;
        tcsr_wdata = init_t0_txword;
      end
      4'd1: begin
        tcsr_we    = 1'b1;
        tcsr_tid   = 2'd0;
        tcsr_addr  = CSR_T_PC_CFG;
        tcsr_wdata = {9'd0, init_t0_start_pc};
      end
      4'd2: begin
        g_start = 4'b1110; // Start T1, T2, T3 ONLY (T0 remains halted!)
      end
      default: ;
    endcase
  end

  wire [15:0] safe_ext2_wdata =
      (ext2_ca_sym == CSR_EXT2_XBAR_ROUTE) ? (ext2_wdata_sym & 16'hFFF0) :
      ext2_wdata_sym;
  wire safe_ext2_we = ext2_csr_we_sym &&
                      ((ext2_ca_sym == CSR_EXT2_XBAR_ROUTE) || (ext2_ca_sym == CSR_EXT2_XBAR_CTRL));

  wire [3:0]  core_evt_pulse;
  wire [3:0]  xbar_wake, xbar_start, xbar_trap, xbar_doorbell;
  wire [3:0]  dma_tx_full, dma_rx_empty;

  ext2_thread_xbar_dma u_ext2 (
      .clk(clk), .rst(rst),
      .t_evt_pulse(core_evt_pulse),
      .t_wake_o(xbar_wake), .t_start_o(xbar_start), .t_trap_o(xbar_trap),
      .doorbell_pend_o(xbar_doorbell),
      .tx_fifo_full(dma_tx_full), .txf_cnt_i(12'd0), .tx_fifo_push(), .tx_fifo_wdata(),
      .rx_fifo_empty(dma_rx_empty), .rx_fifo_rdata_flat(dma_rx_rdata_o), .rx_fifo_pop(),
      .rxf_flush_o(), .txf_flush_o(),
      .sram_req(), .sram_we(), .sram_sel(), .sram_addr(), .sram_wdata(),
      .sram_gnt(1'b0), .sram4_gnt(1'b0), .sram_rdata(16'd0),
      .dma_done_irq_o(), .pair_mode_i(1'b0), .dma_cfg_err_o(),
      .csr_we(safe_ext2_we), .ca(ext2_ca_sym), .csr_wdata(safe_ext2_wdata),
      .csr_rdata(), .csr_hit()
  );

  wire [15:0] lane_out_flat, lane_oe_flat;

  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(1'b0),
      .tcsr_tid(tcsr_tid), .tcsr_addr(tcsr_addr),
      .tcsr_wdata(tcsr_wdata), .tcsr_rdata(t0_csr_obs),
      .tdm_we(1'b0), .tdm_addr(2'd0), .tdm_wdata(16'd0), .tdm_rdata(),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(t_running_o),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(), .code_hi_dout(),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_flat),
      .lane_oe_flat(lane_oe_flat), .lane_in_sel_flat(),
      .clc_out(clc_out), .clc_fire(4'd0),
      .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
      .tx_crc_v(), .tx_crc_bit(), .rx_crc_v(), .rx_crc_bit(),
      .crc_init_tx(), .crc_init_rx(),
      .t_irq_o(), .t_rx_avail_o(), .t_tx_space_o(),
      .core_host_irq_pulse(),
      .dpll_avail(dpll_avail), .dpll_eof(dpll_eof), .dpll_pop(),
      .t_evt_pulse_o(core_evt_pulse),
      .xbar_wake(xbar_wake), .xbar_start(xbar_start), .xbar_trap(xbar_trap),
      .dma_tx_push(4'd0), .dma_tx_wdata(16'd0), .dma_tx_full(dma_tx_full),
      .dma_rx_pop(4'd0), .dma_rx_empty(dma_rx_empty), .dma_rx_rdata_flat(dma_rx_rdata_o),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  assign t0_lane_out_o = lane_out_flat[3:0];
  assign t0_lane_oe_o  = lane_oe_flat[3:0];

endmodule


// ============================================================================
// Proof 1b: 2-Safety Twin-Core Relational Non-Interference (ACTIVE Victim T0!)
// ============================================================================
module formal_v03_iso_p1b_active_miter (
    input  wire        clk,
    input  wire        rst,
    input  wire [3:0]  t0_lane_in,
    input  wire [15:0] t0_init_txword,
    input  wire [4:0]  audit_csr_addr,
    input  wire [3:0]  clc_out,
    input  wire [1:0]  dpll_avail,
    input  wire [1:0]  dpll_eof,
    // Completely INDEPENDENT attacker inputs & DMA pushes in Core A vs Core B
    input  wire [11:0] atk_lane_in_a,
    input  wire [11:0] atk_lane_in_b,
    input  wire [2:0]  atk_dma_tx_push_a,
    input  wire [15:0] atk_dma_tx_wdata_a,
    input  wire [2:0]  atk_dma_tx_push_b,
    input  wire [15:0] atk_dma_tx_wdata_b,

    output wire        code_eq_now,
    output wire        t0_obs_eq
);

`include "braavos_v02_defs.vh"

  reg [3:0] cyc;
  always @(posedge clk) begin
    if (rst) cyc <= 4'd0;
    else if (cyc < 4'd15) cyc <= cyc + 4'd1;
  end

  wire       tcsr_we   = (cyc == 4'd0);
  wire [4:0] tcsr_addr = (cyc == 4'd0) ? CSR_T_TXDATA : audit_csr_addr;
  wire [3:0] g_start   = (cyc == 4'd1) ? 4'b1111 : 4'b0000;

  wire [15:0] lane_in_a = {atk_lane_in_a, t0_lane_in};
  wire [15:0] lane_in_b = {atk_lane_in_b, t0_lane_in};

  wire [15:0] lane_out_a, lane_oe_a, code_lo_a, code_hi_a, tcsr_rd_a;
  wire [15:0] lane_out_b, lane_oe_b, code_lo_b, code_hi_b, tcsr_rd_b;
  wire [63:0] rxf_rd_a, rxf_rd_b;
  wire [3:0]  run_a, run_b, irq_a, irq_b, rxa_a, rxa_b, txs_a, txs_b;
  wire [3:0]  txv_a, txb_a, rxv_a, rxb_a, txv_b, txb_b, rxv_b, rxb_b;

  braavos_v02_barrel_core u_core_a (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(1'b0),
      .tcsr_tid(2'd0), .tcsr_addr(tcsr_addr),
      .tcsr_wdata(t0_init_txword), .tcsr_rdata(tcsr_rd_a),
      .tdm_we(1'b0), .tdm_addr(2'd0), .tdm_wdata(16'd0), .tdm_rdata(),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(run_a),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(code_lo_a), .code_hi_dout(code_hi_a),
      .lane_in_flat(lane_in_a), .lane_out_flat(lane_out_a),
      .lane_oe_flat(lane_oe_a), .lane_in_sel_flat(),
      .clc_out(clc_out), .clc_fire(4'd0),
      .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
      .tx_crc_v(txv_a), .tx_crc_bit(txb_a), .rx_crc_v(rxv_a), .rx_crc_bit(rxb_a),
      .crc_init_tx(), .crc_init_rx(),
      .t_irq_o(irq_a), .t_rx_avail_o(rxa_a), .t_tx_space_o(txs_a),
      .core_host_irq_pulse(),
      .dpll_avail(dpll_avail), .dpll_eof(dpll_eof), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
      .dma_tx_push({atk_dma_tx_push_a, 1'b0}), .dma_tx_wdata(atk_dma_tx_wdata_a), .dma_tx_full(),
      .dma_rx_pop(4'd0), .dma_rx_empty(), .dma_rx_rdata_flat(rxf_rd_a),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  braavos_v02_barrel_core u_core_b (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(1'b0),
      .tcsr_tid(2'd0), .tcsr_addr(tcsr_addr),
      .tcsr_wdata(t0_init_txword), .tcsr_rdata(tcsr_rd_b),
      .tdm_we(1'b0), .tdm_addr(2'd0), .tdm_wdata(16'd0), .tdm_rdata(),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(run_b),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(code_lo_b), .code_hi_dout(code_hi_b),
      .lane_in_flat(lane_in_b), .lane_out_flat(lane_out_b),
      .lane_oe_flat(lane_oe_b), .lane_in_sel_flat(),
      .clc_out(clc_out), .clc_fire(4'd0),
      .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
      .tx_crc_v(txv_b), .tx_crc_bit(txb_b), .rx_crc_v(rxv_b), .rx_crc_bit(rxb_b),
      .crc_init_tx(), .crc_init_rx(),
      .t_irq_o(irq_b), .t_rx_avail_o(rxa_b), .t_tx_space_o(txs_b),
      .core_host_irq_pulse(),
      .dpll_avail(dpll_avail), .dpll_eof(dpll_eof), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
      .dma_tx_push({atk_dma_tx_push_b, 1'b0}), .dma_tx_wdata(atk_dma_tx_wdata_b), .dma_tx_full(),
      .dma_rx_pop(4'd0), .dma_rx_empty(), .dma_rx_rdata_flat(rxf_rd_b),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  assign code_eq_now = (code_lo_a == code_lo_b) && (code_hi_a == code_hi_b);
  assign t0_obs_eq =
      (tcsr_rd_a       == tcsr_rd_b)       &&
      (rxf_rd_a[15:0]  == rxf_rd_b[15:0])  &&
      (lane_out_a[3:0] == lane_out_b[3:0]) &&
      (lane_oe_a[3:0]  == lane_oe_b[3:0])  &&
      (run_a[0]        == run_b[0])        &&
      (irq_a[0]        == irq_b[0])        &&
      (rxa_a[0]        == rxa_b[0])        &&
      (txs_a[0]        == txs_b[0])        &&
      (txv_a[0]        == txv_b[0])        &&
      (txb_a[0]        == txb_b[0])        &&
      (rxv_a[0]        == rxv_b[0])        &&
      (rxb_a[0]        == rxb_b[0]);

endmodule


// ============================================================================
// Proof 2: Pin-Crossbar Non-Interference (braavos_v02_pin_fe, ALL 14 Pins)
// ============================================================================
module formal_v03_iso_p2_pin_xbar (
    input  wire        clk,
    input  wire        rst,
    input  wire [1:0]  victim_tid_in,
    input  wire [3:0]  probe_pin_in,   // symbolic physical pin index 0..13
    input  wire [1:0]  probe_lane_in,  // symbolic lane 0..3 of victim_tid
    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,
    input  wire [7:0]  dpll_in,
    // Identical lane_out/lane_oe for locked victim_tid, arbitrary DIFFERENT for all Tj != victim_tid
    input  wire [15:0] lane_out_a,
    input  wire [15:0] lane_oe_a,
    input  wire [15:0] lane_out_b,
    input  wire [15:0] lane_oe_b,

    output wire        prop_pin_xbar_ni
);

`include "braavos_v02_defs.vh"

  reg        cfg_done;
  reg [1:0]  locked_tid;
  reg [3:0]  locked_pin;

  wire        do_cfg    = !cfg_done && (probe_pin_in < 4'd14);
  wire [8:0]  ca        = CSR_PINSEL_BASE + {5'd0, probe_pin_in};
  wire [15:0] csr_wdata = {11'd0, 1'b1, victim_tid_in, probe_lane_in};

  always @(posedge clk) begin
    if (rst) begin
      cfg_done   <= 1'b0;
      locked_tid <= 2'd0;
      locked_pin <= 4'd0;
    end else if (do_cfg) begin
      cfg_done   <= 1'b1;
      locked_tid <= victim_tid_in;
      locked_pin <= probe_pin_in;
    end
  end

  wire [15:0] eff_out_b = {
      (locked_tid == 2'd3) ? lane_out_a[15:12] : lane_out_b[15:12],
      (locked_tid == 2'd2) ? lane_out_a[11:8]  : lane_out_b[11:8],
      (locked_tid == 2'd1) ? lane_out_a[7:4]   : lane_out_b[7:4],
      (locked_tid == 2'd0) ? lane_out_a[3:0]   : lane_out_b[3:0]
  };
  wire [15:0] eff_oe_b = {
      (locked_tid == 2'd3) ? lane_oe_a[15:12] : lane_oe_b[15:12],
      (locked_tid == 2'd2) ? lane_oe_a[11:8]  : lane_oe_b[11:8],
      (locked_tid == 2'd1) ? lane_oe_a[7:4]   : lane_oe_b[7:4],
      (locked_tid == 2'd0) ? lane_oe_a[3:0]   : lane_oe_b[3:0]
  };

  wire [7:0] fe_uio_out_a, fe_uio_oe_a, fe_uio_out_b, fe_uio_oe_b;
  wire [5:0] fe_uo_a, fe_uo_b;

  braavos_v02_pin_fe u_fe_a (
      .clk(clk), .rst(rst), .tmr_rst(1'b0),
      .ui_s2(ui_s2), .uio_s2(uio_s2), .dpll_in(dpll_in),
      .lane_out_flat(lane_out_a), .lane_oe_flat(lane_oe_a),
      .lane_in_sel_flat(80'd0), .lane_in_flat(),
      .csr_we(do_cfg), .csr_re(1'b0), .ca(ca), .csr_wdata(csr_wdata), .csr_rdata(), .csr_hit(),
      .clc_out_o(), .clc_fire_o(),
      .tcam_trap_en_o(), .tcam_trap_tid_o(), .tcam_hit_pulse_o(), .timer_o(),
      .fe_uio_out(fe_uio_out_a), .fe_uio_oe(fe_uio_oe_a), .fe_uo_proto(fe_uo_a)
  );

  braavos_v02_pin_fe u_fe_b (
      .clk(clk), .rst(rst), .tmr_rst(1'b0),
      .ui_s2(ui_s2), .uio_s2(uio_s2), .dpll_in(dpll_in),
      .lane_out_flat(eff_out_b), .lane_oe_flat(eff_oe_b),
      .lane_in_sel_flat(80'd0), .lane_in_flat(),
      .csr_we(do_cfg), .csr_re(1'b0), .ca(ca), .csr_wdata(csr_wdata), .csr_rdata(), .csr_hit(),
      .clc_out_o(), .clc_fire_o(),
      .tcam_trap_en_o(), .tcam_trap_tid_o(), .tcam_hit_pulse_o(), .timer_o(),
      .fe_uio_out(fe_uio_out_b), .fe_uio_oe(fe_uio_oe_b), .fe_uo_proto(fe_uo_b)
  );

  wire pin_eq = (locked_pin < 4'd8)
      ? ((fe_uio_out_a[locked_pin[2:0]] == fe_uio_out_b[locked_pin[2:0]]) &&
         (fe_uio_oe_a[locked_pin[2:0]]  == fe_uio_oe_b[locked_pin[2:0]]))
      : (fe_uo_a[locked_pin - 4'd8] == fe_uo_b[locked_pin - 4'd8]);

  assign prop_pin_xbar_ni = (!cfg_done) || pin_eq;

endmodule


// ============================================================================
// Proof 3a: Unconfigured Ext3 Auto-Fuzzer (arm=0) 100% Transparency
// ============================================================================
module formal_v03_iso_p3a_ext3_transp (
    input  wire        clk,
    input  wire        rst,
    input  wire [5:0]  tcam_hit_vec,
    input  wire [3:0]  clc_fire_vec,
    input  wire [7:0]  uio_obs,
    input  wire [7:0]  fe_uio_out,
    input  wire [7:0]  fe_uio_oe,
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,

    output wire        prop_ext3_transparent
);

`include "braavos_v02_defs.vh"

  wire [15:0] masked_wdata = (ca == CSR_EXT3_CTRL) ? (csr_wdata & 16'hFFFE) : csr_wdata;

  wire [7:0] top_uio_out, top_uio_oe;
  wire       la_trig_o, fuzz_active_o;

  ext3_tcam_auto_fuzzer u_ext3 (
      .clk(clk), .rst(rst),
      .tcam_hit_vec(tcam_hit_vec), .clc_fire_vec(clc_fire_vec),
      .uio_obs(uio_obs),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe),
      .top_uio_out(top_uio_out), .top_uio_oe(top_uio_oe),
      .la_trig_o(la_trig_o), .fuzz_active_o(fuzz_active_o),
      .csr_we(csr_we), .ca(ca), .csr_wdata(masked_wdata),
      .csr_rdata(), .csr_hit()
  );

  assign prop_ext3_transparent =
      (top_uio_out   == fe_uio_out) &&
      (top_uio_oe    == fe_uio_oe)  &&
      (fuzz_active_o == 1'b0)       &&
      (la_trig_o     == 1'b0);

endmodule


// ============================================================================
// Proof 3b: Unconfigured TCAM (tcam_en=0 OR all rules en=0) 100% Transparency
// ============================================================================
module formal_v03_iso_p3b_tcam_transp (
    input  wire        clk,
    input  wire        rst,
    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,
    input  wire [7:0]  dpll_in,
    input  wire [15:0] lane_out_flat,
    input  wire [15:0] lane_oe_flat,
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    input  wire        mode_rules_disabled,

    output wire        prop_tcam_no_hit_or_trap,
    output wire [7:0]  fe_uio_out_o,
    output wire [7:0]  fe_uio_oe_o
);

`include "braavos_v02_defs.vh"

  wire is_tcam_act = (ca >= CSR_TCAM_BASE) && (ca <= 9'h0E7) && (ca[1:0] == 2'd2);
  wire [15:0] safe_wdata =
      (!mode_rules_disabled && (ca == CSR_TCAM_CTRL)) ? (csr_wdata & 16'hFFFE) :
      ( mode_rules_disabled && is_tcam_act)           ? (csr_wdata & 16'h7FFF) :
      csr_wdata;

  wire       tcam_trap_en_o;
  wire [5:0] tcam_hit_pulse_o;

  braavos_v02_pin_fe u_fe (
      .clk(clk), .rst(rst), .tmr_rst(1'b0),
      .ui_s2(ui_s2), .uio_s2(uio_s2), .dpll_in(dpll_in),
      .lane_out_flat(lane_out_flat), .lane_oe_flat(lane_oe_flat),
      .lane_in_sel_flat(80'd0), .lane_in_flat(),
      .csr_we(csr_we), .csr_re(1'b0), .ca(ca), .csr_wdata(safe_wdata), .csr_rdata(), .csr_hit(),
      .clc_out_o(), .clc_fire_o(),
      .tcam_trap_en_o(tcam_trap_en_o), .tcam_trap_tid_o(),
      .tcam_hit_pulse_o(tcam_hit_pulse_o), .timer_o(),
      .fe_uio_out(fe_uio_out_o), .fe_uio_oe(fe_uio_oe_o), .fe_uo_proto()
  );

  assign prop_tcam_no_hit_or_trap = (tcam_hit_pulse_o == 6'd0) && (tcam_trap_en_o == 1'b0);

endmodule


// ============================================================================
// Proof 4: braavos_pair Comparator Strict Passivity (en=0 AND en=1)
// ============================================================================
module formal_v03_iso_p4_pair_passive (
    input  wire        clk,
    input  wire        rst,
    input  wire        pair_cfg_we,
    input  wire [15:0] pair_cfg_wdata,
    input  wire        force_pair_disabled,
    input  wire [1:0]  audit_tid,
    input  wire [4:0]  audit_csr_addr,
    input  wire [15:0] lane_in_flat,
    input  wire [3:0]  clc_out,
    input  wire [3:0]  dma_tx_push,
    input  wire [15:0] dma_tx_wdata,

    output wire        code_eq_now,
    output wire        pins_and_ctrl_eq,
    output wire        t23_rxf_eq,
    output wire        all_rxf_eq
);

  reg [3:0] cyc;
  always @(posedge clk) begin
    if (rst) cyc <= 4'd0;
    else if (cyc < 4'd15) cyc <= cyc + 4'd1;
  end

  wire [3:0] g_start = (cyc == 4'd0) ? 4'b1111 : 4'b0000;

  // --- System A: WITH braavos_pair wired identically to braavos_v02_top.v:276-312 ---
  wire        pair_mode;
  wire [15:0] pair_status, pair_count, pair_first, pair_second;
  wire [3:0]  t_running_a, t_running_b, dma_rx_empty_a, dma_rx_empty_b;
  wire [3:0]  dma_tx_full_a, dma_tx_full_b, t_irq_a, t_irq_b, t_txs_a, t_txs_b;
  wire [63:0] dma_rx_rdata_a, dma_rx_rdata_b;
  reg  [1:0]  t_running_d1;

  always @(posedge clk) begin
    if (rst) t_running_d1 <= 2'b00;
    else     t_running_d1 <= t_running_a[1:0];
  end

  wire        pair_t0_has   = pair_mode & ~dma_rx_empty_a[0];
  wire        pair_t1_has   = pair_mode &  dma_rx_empty_a[0] & ~dma_rx_empty_a[1];
  wire [1:0]  pair_rx_pop   = {pair_t1_has, pair_t0_has};
  wire [1:0]  pair_evt_val  = {pair_t1_has & t_running_d1[1], pair_t0_has & t_running_d1[0]};
  wire [15:0] pair_evt_word = pair_t0_has ? dma_rx_rdata_a[15:0] : dma_rx_rdata_a[31:16];

  wire [15:0] eff_pair_wdata = force_pair_disabled ? (pair_cfg_wdata & 16'hFFFE) : pair_cfg_wdata;

  braavos_pair u_pair (
      .clk(clk), .rst(rst),
      .configure(pair_cfg_we), .config_word(eff_pair_wdata),
      .event_valid(pair_evt_val), .event_word(pair_evt_word),
      .enabled(pair_mode), .status(pair_status), .count(pair_count),
      .first_word(pair_first), .second_word(pair_second)
  );

  wire [3:0]  core_a_rx_pop = {2'b00, pair_mode ? pair_rx_pop : 2'b00};
  wire [15:0] lane_out_a, lane_oe_a, code_lo_a, code_hi_a, tcsr_rd_a;
  wire [15:0] lane_out_b, lane_oe_b, code_lo_b, code_hi_b, tcsr_rd_b;

  braavos_v02_barrel_core u_core_a (
      .clk(clk), .rst(rst),
      .tcsr_we(1'b0), .tcsr_re(1'b0), .tcsr_tid(audit_tid), .tcsr_addr(audit_csr_addr),
      .tcsr_wdata(16'd0), .tcsr_rdata(tcsr_rd_a),
      .tdm_we(1'b0), .tdm_addr(2'd0), .tdm_wdata(16'd0), .tdm_rdata(),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(t_running_a),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(code_lo_a), .code_hi_dout(code_hi_a),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_a),
      .lane_oe_flat(lane_oe_a), .lane_in_sel_flat(),
      .clc_out(clc_out), .clc_fire(4'd0),
      .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
      .tx_crc_v(), .tx_crc_bit(), .rx_crc_v(), .rx_crc_bit(),
      .crc_init_tx(), .crc_init_rx(),
      .t_irq_o(t_irq_a), .t_rx_avail_o(), .t_tx_space_o(t_txs_a),
      .core_host_irq_pulse(),
      .dpll_avail(2'd0), .dpll_eof(2'd0), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
      .dma_tx_push(dma_tx_push), .dma_tx_wdata(dma_tx_wdata), .dma_tx_full(dma_tx_full_a),
      .dma_rx_pop(core_a_rx_pop), .dma_rx_empty(dma_rx_empty_a), .dma_rx_rdata_flat(dma_rx_rdata_a),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  braavos_v02_barrel_core u_core_b (
      .clk(clk), .rst(rst),
      .tcsr_we(1'b0), .tcsr_re(1'b0), .tcsr_tid(audit_tid), .tcsr_addr(audit_csr_addr),
      .tcsr_wdata(16'd0), .tcsr_rdata(tcsr_rd_b),
      .tdm_we(1'b0), .tdm_addr(2'd0), .tdm_wdata(16'd0), .tdm_rdata(),
      .g_start(g_start), .g_stop(4'd0), .t_running_o(t_running_b),
      .host_code_en(1'b0), .host_code_we(1'b0), .host_code_hi(1'b0),
      .host_code_addr(9'd0), .host_code_din(16'd0),
      .code_lo_dout(code_lo_b), .code_hi_dout(code_hi_b),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_b),
      .lane_oe_flat(lane_oe_b), .lane_in_sel_flat(),
      .clc_out(clc_out), .clc_fire(4'd0),
      .tcam_trap_en(1'b0), .tcam_trap_tid(2'd0),
      .tx_crc_v(), .tx_crc_bit(), .rx_crc_v(), .rx_crc_bit(),
      .crc_init_tx(), .crc_init_rx(),
      .t_irq_o(t_irq_b), .t_rx_avail_o(), .t_tx_space_o(t_txs_b),
      .core_host_irq_pulse(),
      .dpll_avail(2'd0), .dpll_eof(2'd0), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(4'd0), .xbar_start(4'd0), .xbar_trap(4'd0),
      .dma_tx_push(dma_tx_push), .dma_tx_wdata(dma_tx_wdata), .dma_tx_full(dma_tx_full_b),
      .dma_rx_pop(4'd0), .dma_rx_empty(dma_rx_empty_b), .dma_rx_rdata_flat(dma_rx_rdata_b),
      .rxf_flush_i(4'd0), .txf_flush_i(4'd0), .txf_cnt_o(),
      .tx_drop_pulse_o(), .rx_drop_pulse_o()
  );

  assign code_eq_now = (code_lo_a == code_lo_b) && (code_hi_a == code_hi_b);
  assign pins_and_ctrl_eq =
      (lane_out_a    == lane_out_b)    &&
      (lane_oe_a     == lane_oe_b)     &&
      (t_running_a   == t_running_b)   &&
      (t_irq_a       == t_irq_b)       &&
      (t_txs_a       == t_txs_b)       &&
      (dma_tx_full_a == dma_tx_full_b);
  assign t23_rxf_eq =
      (dma_rx_empty_a[3:2]    == dma_rx_empty_b[3:2])    &&
      (dma_rx_rdata_a[63:32]  == dma_rx_rdata_b[63:32]);
  assign all_rxf_eq =
      (dma_rx_empty_a == dma_rx_empty_b) &&
      (dma_rx_rdata_a == dma_rx_rdata_b) &&
      (tcsr_rd_a      == tcsr_rd_b);

endmodule
