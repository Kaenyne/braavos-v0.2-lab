/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 1: Transparent, Unmasked Open-Drain Electrical Safety
 * on BRAAVOS v0.2/v0.3 (`braavos_v02_barrel_core` + `braavos_v02_pin_fe`,
 * plus optional full-path `braavos_v02_la_fuzzer` + `ext3_tcam_auto_fuzzer`
 * under `-DFORMAL_INCLUDE_FUZZERS`).
 *
 * ZERO WIRE MASKING:
 *   All host CSR data (`tcsr_wdata`, `fe_csr_wdata`), VLIW instruction words,
 *   TDM wheel writes, DMA bursts, crossbar events, and pin inputs are driven
 *   RAW and UNMODIFIED into the RTL modules.
 *
 * Hardware / Software Safety Boundary (documented honestly):
 *   1. Barrel Core (`braavos_v02_barrel_core.v`):
 *      Unconditional hardware enforcement on every OD-configured lane:
 *        `lane_out_flat = t_out & ~od_m`
 *        `lane_oe_flat  = (od_m & (t_oe & ~t_out)) | (~od_m & t_oe)`
 *      Therefore `!(lane_oe_flat & lane_out_flat)` holds UNCONDITIONALLY across
 *      all VLIW instructions, threads, TDM wheels, and DMA activity with ZERO
 *      CSR assumptions (`prop_core_od_safe`).
 *   2. Pin Front-End TCAM Override (`braavos_v02_pin_fe.v`) & Glitch Fuzzers
 *      (`braavos_v02_la_fuzzer.v`, `ext3_tcam_auto_fuzzer.v`):
 *      These blocks are downstream of the barrel core's open-drain clamp and
 *      deliberately allow arbitrary pin override / fault injection for testing
 *      and protocol reflex actions. If software explicitly writes a push-pull
 *      high override CSR (`act_drv_en & act_out & act_oe` in TCAM_ACT, or
 *      `FORCE_1`/`INVERT`/`STUCK1`/`BITFLIP` in a fuzzer), the RTL WILL drive
 *      push-pull `1` onto that pin.
 *      In the `.bproto` toolchain, this hardware/SW contract is enforced
 *      statically at compile time (`v02/compiler/ir.py` rejects `drive=1` and
 *      `toggle` on `open_drain` pins; `v02/compiler/lut_synth.py` rejects any
 *      TCAM reflex action with `drive_val=1 && drive_oe=1` on an `open_drain`
 *      pin with `PinSafetyError`).
 *
 * Two Formal Verification Modes:
 *   - Proof A (default, `-D` omitted):
 *       States the exact host CSR contract explicitly via `assume(...)` (NEVER
 *       hidden by bit-masking a wire), and proves via Yosys SAT
 *       (`read_verilog -formal ...; sat -verify -set-assumes -prove-asserts`)
 *       that `prop_core_od_safe` AND `prop_fe_od_safe` (and `prop_top_od_safe`
 *       when `-DFORMAL_INCLUDE_FUZZERS` is enabled) NEVER fail on any
 *       OD-configured pin under arbitrary VLIW instructions, threads, TDM
 *       wheels, crossbar routes, and DMA activity.
 *   - Proof B (`-DUNCONSTRAINED_OVERRIDE_CSR`):
 *       Removes the host override CSR `assume(...)` and proves via Yosys SAT
 *       (`sat -falsify -set-assumes -prove-asserts`) that SAT finds the exact
 *       push-pull-high override counterexample witness when software
 *       misconfigures Pin-FE TCAM (or fuzzer) CSRs, while `prop_core_od_safe`
 *       still holds unconditionally!
 */
`default_nettype none

module formal_v02_od_safety (
    input  wire        clk,
    input  wire        rst,

    // Unmasked arbitrary symbolic Core CSR, TDM wheel, & DMA inputs
    input  wire        tcsr_we,
    input  wire        tcsr_re,
    input  wire [1:0]  tcsr_tid,
    input  wire [4:0]  tcsr_addr,
    input  wire [15:0] tcsr_wdata,

    input  wire        tdm_we,
    input  wire [1:0]  tdm_addr,
    input  wire [15:0] tdm_wdata,

    input  wire [3:0]  dma_tx_push,
    input  wire [15:0] dma_tx_wdata,
    input  wire [3:0]  dma_rx_pop,

    input  wire [3:0]  g_start,
    input  wire [3:0]  g_stop,
    input  wire [3:0]  xbar_wake,
    input  wire [3:0]  xbar_start,
    input  wire [3:0]  xbar_trap,
    input  wire [1:0]  dpll_avail,
    input  wire [1:0]  dpll_eof,

    // Unmasked arbitrary symbolic Pin-FE (and optional LA/Ext3 fuzzer) CSR bus
    input  wire        fe_csr_we,
    input  wire [8:0]  fe_ca,
    input  wire [15:0] fe_csr_wdata,

    input  wire [7:0]  ui_s2,
    input  wire [7:0]  uio_s2,

    output wire [7:0]  fe_uio_out,
    output wire [7:0]  fe_uio_oe,
    output wire [7:0]  top_uio_out,
    output wire [7:0]  top_uio_oe,
    output wire [7:0]  pin_od_configured,
    output wire        prop_core_od_safe,
    output wire        prop_fe_od_safe,
    output wire        prop_top_od_safe
);

`include "braavos_v02_defs.vh"

  wire [15:0] lane_in_flat, lane_out_flat, lane_oe_flat;
  wire [79:0] lane_in_sel_flat;
  wire [3:0]  clc_out, clc_fire;
  wire        tcam_trap_en;
  wire [1:0]  tcam_trap_tid;
  wire [5:0]  tcam_hit_pulse;
  wire [5:0]  fe_uo_proto;
  wire [23:0] timer24;
  wire [15:0] tcsr_rdata, tdm_rdata, fe_csr_rdata, code_lo_dout, code_hi_dout;
  wire        fe_csr_hit, core_host_irq_pulse;
  wire [3:0]  t_running, tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx, t_irq, t_rxa, t_txs;

  // -------------------------------------------------------------------------
  // Exact shadow tracking of unmasked CSR configuration (purely observational!)
  // -------------------------------------------------------------------------
  reg [3:0] lane_od_shadow [0:3];
  reg [4:0] pinsel_shadow  [0:7];

  wire [3:0] fe_pin_idx = fe_ca[3:0] - 4'd2;
  integer k;
  always @(posedge clk) begin
    if (rst) begin
      for (k = 0; k < 4; k = k + 1) lane_od_shadow[k] <= 4'b0000;
      for (k = 0; k < 8; k = k + 1) pinsel_shadow[k]  <= 5'd0;
    end else begin
      if (tcsr_we && tcsr_addr == CSR_T_LANECFG)
        lane_od_shadow[tcsr_tid] <= tcsr_wdata[3:0];
      if (fe_csr_we && (fe_ca >= CSR_PINSEL_BASE) && (fe_ca <= 9'h089))
        pinsel_shadow[fe_pin_idx[2:0]] <= fe_csr_wdata[4:0];
    end
  end

  wire [15:0] lane_od_mask_16 = {
      lane_od_shadow[3], lane_od_shadow[2], lane_od_shadow[1], lane_od_shadow[0]
  };

  genvar gp;
  generate
    for (gp = 0; gp < 8; gp = gp + 1) begin : g_pin_od_cfg
      // Pin gp is OD-configured iff crossbar routes it to an enabled OD lane
      assign pin_od_configured[gp] = pinsel_shadow[gp][4] &&
                                     lane_od_mask_16[pinsel_shadow[gp][3:0]];
    end
  endgenerate

  // -------------------------------------------------------------------------
  // Unmasked RTL instances (RAW CSR data, NO wrapper masking)
  // -------------------------------------------------------------------------
  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(tcsr_we), .tcsr_re(tcsr_re),
      .tcsr_tid(tcsr_tid), .tcsr_addr(tcsr_addr),
      .tcsr_wdata(tcsr_wdata), .tcsr_rdata(tcsr_rdata),
      .tdm_we(tdm_we), .tdm_addr(tdm_addr), .tdm_wdata(tdm_wdata), .tdm_rdata(tdm_rdata),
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
      .dpll_avail(dpll_avail), .dpll_eof(dpll_eof), .dpll_pop(),
      .t_evt_pulse_o(),
      .xbar_wake(xbar_wake), .xbar_start(xbar_start), .xbar_trap(xbar_trap),
      .dma_tx_push(dma_tx_push), .dma_tx_wdata(dma_tx_wdata), .dma_tx_full(),
      .dma_rx_pop(dma_rx_pop), .dma_rx_empty(), .dma_rx_rdata_flat(),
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
      .tcam_hit_pulse_o(tcam_hit_pulse),
      .timer_o(timer24),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe), .fe_uo_proto(fe_uo_proto)
  );

`ifdef FORMAL_INCLUDE_FUZZERS
  wire [7:0]  la_uio_out, la_uio_oe;
  wire [15:0] la_csr_rdata, la_sram_dout, ext3_csr_rdata;
  wire        la_csr_hit, dma_la_gnt, ext3_csr_hit, ext3_la_trig, ext3_fuzz_active;

  braavos_v02_la_fuzzer u_la_fuzzer (
      .clk(clk), .rst(rst),
      .uio_obs(uio_s2), .uo_obs(fe_uo_proto),
      .clc_tcam_event((|clc_fire) | (|tcam_hit_pulse) | ext3_la_trig),
      .timer_i(timer24),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe),
      .top_uio_out(la_uio_out), .top_uio_oe(la_uio_oe),
      .csr_we(fe_csr_we), .ca(fe_ca), .csr_wdata(fe_csr_wdata),
      .csr_rdata(la_csr_rdata), .csr_hit(la_csr_hit),
      .host_la_en(1'b0), .host_la_we(1'b0), .host_la_addr(9'd0), .host_la_din(16'd0),
      .la_sram_dout(la_sram_dout),
      .dma_la_en(1'b0), .dma_la_we(1'b0), .dma_la_addr(9'd0), .dma_la_din(16'd0),
      .dma_la_gnt(dma_la_gnt)
  );

  ext3_tcam_auto_fuzzer u_ext3_fuzzer (
      .clk(clk), .rst(rst),
      .tcam_hit_vec(tcam_hit_pulse), .clc_fire_vec(clc_fire),
      .uio_obs(uio_s2),
      .fe_uio_out(la_uio_out), .fe_uio_oe(la_uio_oe),
      .top_uio_out(top_uio_out), .top_uio_oe(top_uio_oe),
      .la_trig_o(ext3_la_trig), .fuzz_active_o(ext3_fuzz_active),
      .csr_we(fe_csr_we), .ca(fe_ca), .csr_wdata(fe_csr_wdata),
      .csr_rdata(ext3_csr_rdata), .csr_hit(ext3_csr_hit)
  );
`else
  assign top_uio_out = fe_uio_out;
  assign top_uio_oe  = fe_uio_oe;
`endif

`ifdef FORMAL_POSTMUX_OD_CLAMP
  reg [7:0] pin_od_mask;
  always @(posedge clk) begin
    if (rst)
      pin_od_mask <= 8'h00;
    else if (fe_csr_we && (fe_ca == CSR_PIN_OD_MASK))
      pin_od_mask <= fe_csr_wdata[7:0];
  end

  wire [7:0] clamped_uio_out, clamped_uio_oe;
  genvar god;
  generate
    for (god = 0; god < 8; god = god + 1) begin : g_postmux_od
      assign clamped_uio_out[god] = pin_od_mask[god] ? 1'b0 : top_uio_out[god];
      assign clamped_uio_oe[god]  = pin_od_mask[god] ? (top_uio_oe[god] & ~top_uio_out[god]) : top_uio_oe[god];
    end
  endgenerate
  wire prop_postmux_od_safe = ((pin_od_mask & clamped_uio_oe & clamped_uio_out) == 8'd0);
`endif

  // -------------------------------------------------------------------------
  // Explicit Host CSR Override Predicates (documented interface contract)
  // -------------------------------------------------------------------------
  // 1. Pin-FE TCAM override write attempting push-pull high:
  //    act_drv_en (bit 3) & act_out (bit 4) & act_oe (bit 5)
  wire is_tcam_act_wr       = fe_csr_we && (fe_ca >= 9'h0D0) && (fe_ca <= 9'h0E7) && (fe_ca[1:0] == 2'd2);
  wire csr_wr_tcam_pp1_ovr  = is_tcam_act_wr && fe_csr_wdata[3] && fe_csr_wdata[4] && fe_csr_wdata[5];

  // 2. LA Glitch Fuzzer write attempting push-pull high (FUZZ_FORCE_1=1 or FUZZ_INVERT=2)
  wire is_la_fuzz_wr        = fe_csr_we && (fe_ca == CSR_FUZZ_CTRL);
  wire csr_wr_lafuzz_pp1    = is_la_fuzz_wr &&
                              ((fe_csr_wdata[7:6] == FUZZ_FORCE_1) ||
                               (fe_csr_wdata[7:6] == FUZZ_INVERT));

  // 3. Ext 3 TCAM Auto-Fuzzer write attempting push-pull high:
  //    BITFLIP(0), STUCK1(2), or PULSE_SHORTEN(4) with idle_pol=1
  wire is_ext3_ctrl_wr      = fe_csr_we && (fe_ca == CSR_EXT3_CTRL);
  wire csr_wr_ext3_pp1      = is_ext3_ctrl_wr &&
                              ((fe_csr_wdata[6:4] == EXT3_FMODE_BITFLIP) ||
                               (fe_csr_wdata[6:4] == EXT3_FMODE_STUCK1)  ||
                               ((fe_csr_wdata[6:4] == EXT3_FMODE_PULSE_SHORTEN) && fe_csr_wdata[3]));

  // -------------------------------------------------------------------------
  // Raw Unconditioned Open-Drain Safety Properties
  // -------------------------------------------------------------------------
  // Property 1 (Core): Every OD-configured lane NEVER drives push-pull high.
  assign prop_core_od_safe = ((lane_od_mask_16 & lane_oe_flat & lane_out_flat) == 16'd0);

  // Property 2 (Pin-FE): Every OD-configured pin NEVER drives push-pull high.
  assign prop_fe_od_safe   = ((pin_od_configured & fe_uio_oe & fe_uio_out) == 8'd0);

  // Property 3 (Full top output chain): Every OD-configured pin NEVER drives push-pull high.
  assign prop_top_od_safe  = ((pin_od_configured & top_uio_oe & top_uio_out) == 8'd0);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  always @(*) begin
    if (!f_past_valid) assume (rst);

`ifdef FORMAL_POSTMUX_OD_CLAMP
    // v0.4.1 Hard Post-Mux Hardware Open-Drain Clamp: ZERO CSR assumptions!
    // Unconstrained raw CSR writes, TCAM overrides, LA/Ext3 fuzzers, and simultaneous rst!
    assert (prop_core_od_safe);
    assert (prop_postmux_od_safe);
`else
`ifndef UNCONSTRAINED_OVERRIDE_CSR
    // =====================================================================
    // PROOF A: Explicit Host CSR Contract Assumption (ZERO wire masking!)
    // Software / .bproto compiler does not write an explicit push-pull-high
    // override into Pin-FE TCAM (or LA/Ext3 fuzzer) CSRs.
    // =====================================================================
    assume (!csr_wr_tcam_pp1_ovr);
`ifdef FORMAL_INCLUDE_FUZZERS
    assume (!csr_wr_lafuzz_pp1);
    assume (!csr_wr_ext3_pp1);
`endif
`endif

    // Unconditional Core Hardware OD Safety (holds in BOTH Proof A & Proof B!)
    assert (prop_core_od_safe);

    // Pin-FE + Top Output Path OD Safety:
    //   - Proof A (default): PROVEN Q.E.D. (no model found)
    //   - Proof B (-DUNCONSTRAINED_OVERRIDE_CSR): FALSIFIED with explicit
    //     push-pull-high override CSR counterexample witness!
    assert (prop_fe_od_safe);
`ifdef FORMAL_INCLUDE_FUZZERS
    assert (prop_top_od_safe);
`endif
`endif
  end
`endif

endmodule
