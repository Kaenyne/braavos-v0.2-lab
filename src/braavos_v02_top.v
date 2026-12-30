/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Hybrid — Top-Level Tiny Tapeout Module (tt_um_lucasew0_braavos_v02)
 *
 * Integrates:
 *   - Host SPI Target (reused src/braavos_host_spi.v)
 *   - Byte-Engine + SRAM #3 (reused src/braavos_byte_engine.v + 512x16 IHP SRAM)
 *   - 4-Stage Barrel-Threaded 32-bit VLIW Core + 512x32 Code Store (SRAM #1 & #2)
 *   - 60 MHz Pin Front-End: Crossbar + 4x LUT4 Pin-CLC + 6-Rule Wildcard TCAM Reflex
 *     + 24-bit Hardware Timestamp Capture
 *   - 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer + SRAM #4
 *   - 2x 60 MHz Continuous Fractional Phase-Nudge Hardware Clock Recovery DPLLs
 *   - Ext 1: 60 MHz Majority-3 Oversampling Voter + Symmetric Pin Deglitcher
 *   - Ext 2: 1-Cycle 4x4 Thread Event Crossbar + Dual-Channel Autonomous Burst DMA
 *   - Ext 3: TCAM/CLC-Triggered Autonomous Compliance Fuzzer w/ Simultaneous LA Trigger
 *   - Paired VLIW Lockstep Comparator (0x150..0x154, from codex/braavos-paired-vliw)
 *   - 2x Programmable CRC-1..32 Units (reused src/braavos_crc.v)
 *   - Host <-> Byte-Engine Mailbox (reused src/braavos_fifo.v)
 */
`default_nettype none

module tt_um_lucasew0_braavos_v02 (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

`define V02_DEFS_SCOPED
`define V02_DEFS_TOP
`include "braavos_v02_defs.vh"
`undef V02_DEFS_TOP
`undef V02_DEFS_SCOPED

  // =========================================================================
  // Reset and 2-FF Input Synchronisers
  // =========================================================================
  reg rst_a, rst;
  always @(posedge clk) begin
    rst_a <= ~rst_n;
    rst   <= rst_a;
  end

  reg [7:0] ui_s1, ui_s2, uio_s1, uio_s2;
  always @(posedge clk) begin
    ui_s1  <= ui_in;  ui_s2  <= ui_s1;
    uio_s1 <= uio_in; uio_s2 <= uio_s1;
  end

  // =========================================================================
  // Host SPI Port (reusing v0.1 braavos_host_spi)
  // =========================================================================
  wire        h_req, h_we, h_spec;
  wire [15:0] h_addr, h_wdata;
  wire        h_miso;
  wire        bus_rvalid;
  wire [15:0] bus_rdata;
  reg         rd_by_be2;

  braavos_host_spi u_host (
      .clk(clk), .rst(rst),
      .sck(ui_s2[7]), .csn(ui_s2[6]), .mosi(ui_s2[5]), .miso(h_miso),
      .bus_req(h_req), .bus_we(h_we), .bus_addr(h_addr), .bus_wdata(h_wdata), .bus_spec(h_spec),
      .bus_rvalid(bus_rvalid & ~rd_by_be2), .bus_rdata(bus_rdata)
  );

  // =========================================================================
  // Byte-Engine (reusing v0.1 braavos_byte_engine)
  // =========================================================================
  wire        be_req, be_we;
  wire [15:0] be_addr, be_wdata;
  reg         be_run, be_rst_req;
  wire        be_gnt = be_req & ~h_req & ~be_rst_req;
  wire [7:0]  be_events;
  wire        be_halted;
  wire [8:0]  be_pc;
  reg  [3:0]  dma_sram3_holdoff;
  wire        dma_sram3_busy = (dma_sram3_holdoff != 4'd0);

  braavos_byte_engine u_be (
      .clk(clk), .rst(rst | be_rst_req), .run(be_run),
      .bus_req(be_req), .bus_we(be_we), .bus_addr(be_addr), .bus_wdata(be_wdata),
      .bus_gnt(be_gnt), .bus_rvalid(bus_rvalid & rd_by_be2), .bus_rdata(bus_rdata),
      .events(be_events), .dma_busy_i(dma_sram3_busy), .halted(be_halted), .pc_o(be_pc)
  );

  // =========================================================================
  // Shared 16-bit Bus (fixed 2-cycle read latency across all 4 regions)
  // =========================================================================
  wire        b_req   = h_req | be_gnt;
  wire        b_we    = h_req ? h_we    : be_we;
  wire [15:0] b_addr  = h_req ? h_addr  : be_addr;
  wire [15:0] b_wdata = h_req ? h_wdata : be_wdata;
  wire        b_by_be = ~h_req;

  wire sel_be_sram = (b_addr[15:9]  == 7'b0000_000);  // 0x0000..0x01FF (512 words)
  wire sel_code    = (b_addr[15:10] == 6'b0100_00);   // 0x4000..0x43FF (512x32 dual-SRAM)
  wire sel_la_sram = (b_addr[15:9]  == 7'b0110_000);  // 0x6000..0x61FF (512 words)
  wire sel_csr     = (b_addr[15:9]  == 7'b1000_000);  // 0x8000..0x81FF (512 CSRs)

  wire       csr_we = b_req &  b_we & sel_csr;
  wire       csr_re = b_req & ~b_we & sel_csr & ~(h_req & h_spec);
  wire [8:0] ca     = b_addr[8:0];

  // =========================================================================
  // Ext 1: 60 MHz Pin Glitch Filter (defaults to 0-cycle bypass on reset)
  // =========================================================================
  wire [7:0]  uio_filt;
  wire [4:0]  ui_filt;
  wire        ext1_glitch_evt;
  wire [15:0] ext1_csr_rdata;
  wire        ext1_csr_hit;

  ext1_pin_glitch_filter u_ext1 (
      .clk            (clk),
      .rst            (rst),
      .uio_in_raw     (uio_s2),
      .ui_in_raw      (ui_s2[4:0]),
      .uio_in_filt    (uio_filt),
      .ui_in_filt     (ui_filt),
      .glitch_event_o (ext1_glitch_evt),
      .csr_we         (csr_we),
      .ca             (ca),
      .csr_wdata      (b_wdata),
      .csr_rdata      (ext1_csr_rdata),
      .csr_hit        (ext1_csr_hit)
  );

  // =========================================================================
  // Ext 2 DMA Wires (Arbitration: Host/BE > DMA on SRAM #3; LA > Host/BE > DMA on SRAM #4)
  // =========================================================================
  wire        dma_sram_req, dma_sram_we, dma_sram_sel;
  wire [8:0]  dma_sram_addr;
  wire [15:0] dma_sram_wdata;
  wire        dma_la_gnt;
  wire        dma_done_irq;

  // =========================================================================
  // Byte-Engine SRAM #3 (512 x 16, registered Host/BE port + 1-cycle DMA mux)
  // =========================================================================
  reg         be_sram_men, be_sram_wen;
  reg  [8:0]  be_sram_addr;
  reg  [15:0] be_sram_din;
  wire [15:0] be_sram_dout;

  // Registered Host -> Code SRAM (#1 & #2) and Host -> LA SRAM (#4) ports
  reg         host_code_en, host_code_we, host_code_hi;
  reg  [8:0]  host_code_addr;
  reg  [15:0] host_code_din;

  reg         host_la_en, host_la_we;
  reg  [8:0]  host_la_addr;
  reg  [15:0] host_la_din;

  reg         dma_rd_sram_sel_q;

  wire        dma_gnt_sram3 = ~be_sram_men;
  wire        dma_sram_gnt  = dma_sram_sel ? dma_la_gnt : dma_gnt_sram3;
  wire        dma_sram3_act = dma_sram_req & ~dma_sram_sel & dma_gnt_sram3;
  wire        dma_sram4_act = dma_sram_req &  dma_sram_sel & dma_la_gnt;

  always @(posedge clk) begin
    if (rst) begin
      be_sram_men       <= 1'b0; be_sram_wen  <= 1'b0; be_sram_addr  <= 9'd0; be_sram_din  <= 16'd0;
      host_code_en      <= 1'b0; host_code_we <= 1'b0; host_code_hi  <= 1'b0; host_code_addr <= 9'd0; host_code_din <= 16'd0;
      host_la_en        <= 1'b0; host_la_we   <= 1'b0; host_la_addr  <= 9'd0; host_la_din  <= 16'd0;
      dma_rd_sram_sel_q <= 1'b0;
      dma_sram3_holdoff <= 4'd0;
    end else begin
      be_sram_men    <= b_req & sel_be_sram;
      be_sram_wen    <= b_req & sel_be_sram & b_we;
      be_sram_addr   <= b_addr[8:0];
      be_sram_din    <= b_wdata;

      host_code_en   <= b_req & sel_code;
      host_code_we   <= b_req & sel_code & b_we;
      host_code_hi   <= b_addr[0];
      host_code_addr <= b_addr[9:1];
      host_code_din  <= b_wdata;

      host_la_en     <= b_req & sel_la_sram;
      host_la_we     <= b_req & sel_la_sram & b_we;
      host_la_addr   <= b_addr[8:0];
      host_la_din    <= b_wdata;

      if (dma_sram_req && !dma_sram_we && dma_sram_gnt)
        dma_rd_sram_sel_q <= dma_sram_sel;

      if (dma_sram3_act)
        dma_sram3_holdoff <= 4'hF;
      else if (dma_sram3_holdoff != 4'd0)
        dma_sram3_holdoff <= dma_sram3_holdoff - 4'd1;
    end
  end

  wire        sram3_men  = be_sram_men | dma_sram3_act;
  wire        sram3_wen  = be_sram_men ? be_sram_wen  : dma_sram_we;
  wire [8:0]  sram3_addr = be_sram_men ? be_sram_addr : dma_sram_addr;
  wire [15:0] sram3_din  = be_sram_men ? be_sram_din  : dma_sram_wdata;

  RM_IHPSG13_1P_512x16_c2_bm_bist u_be_sram (
      .A_CLK      (clk),
      .A_MEN      (sram3_men),
      .A_WEN      (sram3_wen),
      .A_REN      (~sram3_wen),
      .A_ADDR     (sram3_addr),
      .A_DIN      (sram3_din),
      .A_DLY      (1'b1),
      .A_DOUT     (be_sram_dout),
      .A_BM       (16'hFFFF),
      .A_BIST_CLK (1'b0), .A_BIST_EN (1'b0), .A_BIST_MEN(1'b0),
      .A_BIST_WEN (1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (16'd0),.A_BIST_BM (16'd0)
  );

  // =========================================================================
  // 2x 60 MHz Continuous Fractional Phase-Nudge Hardware DPLLs
  // =========================================================================
  wire [1:0]  dpll_avail, dpll_bit, dpll_last_bit, dpll_eof, dpll_locked, dpll_pop;
  wire [15:0] dpll_csr_rdata;
  wire        dpll_csr_hit;

  braavos_v02_dpll u_dpll (
      .clk             (clk),
      .rst             (rst),
      .pin_bus         ({ui_filt, uio_filt}),
      .dpll_avail_o    (dpll_avail),
      .dpll_bit_o      (dpll_bit),
      .dpll_last_bit_o (dpll_last_bit),
      .dpll_eof_o      (dpll_eof),
      .dpll_locked_o   (dpll_locked),
      .dpll_pop_i      (dpll_pop),
      .csr_we          (csr_we),
      .ca              (ca),
      .csr_wdata       (b_wdata),
      .csr_rdata       (dpll_csr_rdata),
      .csr_hit         (dpll_csr_hit)
  );

  wire [7:0] dpll_pin_vec = {
      dpll_locked[1], dpll_eof[1], dpll_last_bit[1], dpll_bit[1],
      dpll_locked[0], dpll_eof[0], dpll_last_bit[0], dpll_bit[0]
  };

  // =========================================================================
  // 4-Stage Barrel-Threaded 32-bit VLIW Core + 512x32 Code Store (SRAM #1 & #2)
  // =========================================================================
  wire        tcsr_sel = (ca[8:7] == 2'b00);           // 0x000..0x07F
  wire        tdm_sel  = (ca >= CSR_TDM_CFG) && (ca <= CSR_TDM_WHEEL1);
  wire [1:0]  tdm_off  = ca[1:0];                      // 0xB4->0, 0xB5->1, 0xB6->2

  wire [15:0] tcsr_rdata, tdm_rdata;
  wire [15:0] code_lo_dout, code_hi_dout;
  wire [15:0] lane_in_flat, lane_out_flat, lane_oe_flat;
  wire [79:0] lane_in_sel_flat;
  wire [3:0]  clc_out, clc_fire;
  wire        tcam_trap_en;
  wire [1:0]  tcam_trap_tid;
  wire [5:0]  tcam_hit_pulse;
  wire [3:0]  tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx;
  wire [3:0]  t_running, t_irq, t_rxa, t_txs;
  wire        core_host_irq_pulse;
  wire [3:0]  core_evt_pulse;
  wire [3:0]  xbar_wake, xbar_start, xbar_trap, xbar_doorbell_pend;
  wire [3:0]  dma_tx_push, dma_tx_full, dma_rx_pop, dma_rx_empty;
  wire [3:0]  dma_rx_flush, dma_tx_flush;
  wire [11:0] dma_tx_cnt_flat;
  wire [15:0] dma_tx_wdata;
  wire [63:0] dma_rx_rdata_flat;
  wire [3:0]  tx_drop_pulse, rx_drop_pulse;
  wire [1:0]  dma_cfg_err;
  reg  [3:0]  g_start, g_stop;
  reg         tmr_rst_req;
  reg  [7:0]  pin_od_mask;

  // =========================================================================
  // Paired VLIW Lockstep Comparator (0x150..0x154, from codex/braavos-paired-vliw)
  // =========================================================================
  // Defaults to disabled (pair_mode == 0) after reset so T0/T1 RX FIFOs and
  // Ext 2 DMA behave identically to non-paired mode. When pair_mode == 1,
  // committed T0/T1 RX PUSH words are drained on the immediately following
  // cycle into braavos_pair (preserving exact 1..W+1 commit-skew semantics
  // and keeping T2/T3 RX FIFOs and Ext 2 DMA unaffected).
  wire        pair_mode;
  wire [15:0] pair_status, pair_count, pair_first, pair_second;
  reg  [1:0]  t_running_d1;

  always @(posedge clk) begin
    if (rst)
      t_running_d1 <= 2'b00;
    else
      t_running_d1 <= t_running[1:0];
  end

  wire        pair_t0_has   = pair_mode & ~dma_rx_empty[0];
  wire        pair_t1_has   = pair_mode &  dma_rx_empty[0] & ~dma_rx_empty[1];
  wire [1:0]  pair_rx_pop   = {pair_t1_has, pair_t0_has};
  wire [1:0]  pair_evt_val  = {pair_t1_has & t_running_d1[1], pair_t0_has & t_running_d1[0]};
  wire [15:0] pair_evt_word = pair_t0_has ? dma_rx_rdata_flat[15:0] : dma_rx_rdata_flat[31:16];

  wire        pair_csr_sel  = (ca[8:4] == 5'h15);  // 0x150..0x15F
  wire        pair_cfg_we   = csr_we & pair_csr_sel & (ca[3:0] == 4'h0);

  braavos_pair u_pair (
      .clk         (clk),
      .rst         (rst),
      .configure   (pair_cfg_we),
      .config_word (b_wdata),
      .event_valid (pair_evt_val),
      .event_word  (pair_evt_word),
      .enabled     (pair_mode),
      .status      (pair_status),
      .count       (pair_count),
      .first_word  (pair_first),
      .second_word (pair_second)
  );

  wire [3:0] core_dma_rx_pop   = {dma_rx_pop[3:2],   pair_mode ? pair_rx_pop : dma_rx_pop[1:0]};
  wire [3:0] core_dma_rx_flush = {dma_rx_flush[3:2], pair_mode ? 2'b00       : dma_rx_flush[1:0]};
  wire [3:0] ext2_rx_empty     = {dma_rx_empty[3:2], pair_mode ? 2'b11       : dma_rx_empty[1:0]};

  braavos_v02_barrel_core u_core (
      .clk(clk), .rst(rst),
      .tcsr_we(csr_we & tcsr_sel), .tcsr_re(csr_re & tcsr_sel),
      .tcsr_tid(ca[6:5]), .tcsr_addr(ca[4:0]),
      .tcsr_wdata(b_wdata), .tcsr_rdata(tcsr_rdata),
      .tdm_we(csr_we & tdm_sel), .tdm_addr(tdm_off),
      .tdm_wdata(b_wdata), .tdm_rdata(tdm_rdata),
      .g_start(g_start), .g_stop(g_stop), .t_running_o(t_running),
      .host_code_en(host_code_en), .host_code_we(host_code_we),
      .host_code_hi(host_code_hi), .host_code_addr(host_code_addr),
      .host_code_din(host_code_din),
      .code_lo_dout(code_lo_dout), .code_hi_dout(code_hi_dout),
      .lane_in_flat(lane_in_flat), .lane_out_flat(lane_out_flat),
      .lane_oe_flat(lane_oe_flat), .lane_in_sel_flat(lane_in_sel_flat),
      .clc_out(clc_out), .clc_fire(clc_fire),
      .tcam_trap_en(tcam_trap_en), .tcam_trap_tid(tcam_trap_tid),
      .tx_crc_v(tx_v), .tx_crc_bit(tx_b),
      .rx_crc_v(rx_v), .rx_crc_bit(rx_b),
      .crc_init_tx(ini_tx), .crc_init_rx(ini_rx),
      .t_irq_o(t_irq), .t_rx_avail_o(t_rxa), .t_tx_space_o(t_txs),
      .core_host_irq_pulse(core_host_irq_pulse),
      .dpll_avail(dpll_avail), .dpll_eof(dpll_eof), .dpll_pop(dpll_pop),
      .t_evt_pulse_o(core_evt_pulse),
      .xbar_wake(xbar_wake), .xbar_start(xbar_start), .xbar_trap(xbar_trap),
      .dma_tx_push(dma_tx_push), .dma_tx_wdata(dma_tx_wdata), .dma_tx_full(dma_tx_full),
      .dma_rx_pop(core_dma_rx_pop), .dma_rx_empty(dma_rx_empty), .dma_rx_rdata_flat(dma_rx_rdata_flat),
      .rxf_flush_i(core_dma_rx_flush), .txf_flush_i(dma_tx_flush),
      .txf_cnt_o(dma_tx_cnt_flat),
      .tx_drop_pulse_o(tx_drop_pulse), .rx_drop_pulse_o(rx_drop_pulse)
  );

  // =========================================================================
  // 60 MHz Pin Front-End (Crossbar + 4x LUT4 Pin-CLC + 6-Rule TCAM + 24b Timer)
  // =========================================================================
  wire [15:0] fe_csr_rdata;
  wire        fe_csr_hit;
  wire [23:0] timer24;
  wire [7:0]  fe_uio_out, fe_uio_oe;
  wire [5:0]  uo_proto;

  braavos_v02_pin_fe u_pin_fe (
      .clk(clk), .rst(rst), .tmr_rst(tmr_rst_req),
      .ui_s2({ui_s2[7:5], ui_filt}), .uio_s2(uio_filt),
      .dpll_in(dpll_pin_vec),
      .lane_out_flat(lane_out_flat), .lane_oe_flat(lane_oe_flat),
      .lane_in_sel_flat(lane_in_sel_flat), .lane_in_flat(lane_in_flat),
      .csr_we(csr_we), .csr_re(csr_re), .ca(ca), .csr_wdata(b_wdata),
      .csr_rdata(fe_csr_rdata), .csr_hit(fe_csr_hit),
      .clc_out_o(clc_out), .clc_fire_o(clc_fire),
      .tcam_trap_en_o(tcam_trap_en), .tcam_trap_tid_o(tcam_trap_tid),
      .tcam_hit_pulse_o(tcam_hit_pulse),
      .timer_o(timer24),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe), .fe_uo_proto(uo_proto)
  );

  // =========================================================================
  // 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer (SRAM #4)
  // =========================================================================
  wire [15:0] la_csr_rdata, la_sram_dout;
  wire        la_csr_hit;
  wire [7:0]  la_uio_out, la_uio_oe;
  wire        ext3_la_trig, ext3_fuzz_active;

  braavos_v02_la_fuzzer u_la_fuzz (
      .clk(clk), .rst(rst),
      .uio_obs(uio_filt), .uo_obs(uo_proto),
      .clc_tcam_event((|clc_fire) | tcam_trap_en | ext3_la_trig),
      .timer_i(timer24),
      .fe_uio_out(fe_uio_out), .fe_uio_oe(fe_uio_oe),
      .top_uio_out(la_uio_out), .top_uio_oe(la_uio_oe),
      .csr_we(csr_we), .ca(ca), .csr_wdata(b_wdata),
      .csr_rdata(la_csr_rdata), .csr_hit(la_csr_hit),
      .host_la_en(host_la_en), .host_la_we(host_la_we),
      .host_la_addr(host_la_addr), .host_la_din(host_la_din),
      .la_sram_dout(la_sram_dout),
      .dma_la_en(dma_sram4_act), .dma_la_we(dma_sram_we),
      .dma_la_addr(dma_sram_addr), .dma_la_din(dma_sram_wdata),
      .dma_la_gnt(dma_la_gnt)
  );

  // =========================================================================
  // Ext 3: TCAM/CLC-Triggered Autonomous Compliance Fuzzer (after u_la_fuzz)
  // =========================================================================
  wire [15:0] ext3_csr_rdata;
  wire        ext3_csr_hit;
  wire [7:0]  final_uio_out, final_uio_oe;

  ext3_tcam_auto_fuzzer u_ext3 (
      .clk           (clk),
      .rst           (rst),
      .tcam_hit_vec  (tcam_hit_pulse),
      .clc_fire_vec  (clc_fire),
      .uio_obs       (uio_filt),
      .fe_uio_out    (la_uio_out),
      .fe_uio_oe     (la_uio_oe),
      .top_uio_out   (final_uio_out),
      .top_uio_oe    (final_uio_oe),
      .la_trig_o     (ext3_la_trig),
      .fuzz_active_o (ext3_fuzz_active),
      .csr_we        (csr_we),
      .ca            (ca),
      .csr_wdata     (b_wdata),
      .csr_rdata     (ext3_csr_rdata),
      .csr_hit       (ext3_csr_hit)
  );

  // Hard post-mux hardware open-drain clamp (AFTER u_pin_fe, u_la_fuzz, AND u_ext3):
  // when pin_od_mask[i]==1, push-pull HIGH (uio_out[i] && uio_oe[i]) is physically impossible.
  genvar god;
  generate
    for (god = 0; god < 8; god = god + 1) begin : g_pin_od
      assign uio_out[god] = pin_od_mask[god] ? 1'b0 : final_uio_out[god];
      assign uio_oe[god]  = pin_od_mask[god] ? (final_uio_oe[god] & ~final_uio_out[god]) : final_uio_oe[god];
    end
  endgenerate

  // =========================================================================
  // Ext 2: 1-Cycle 4x4 Thread Event Crossbar + Dual-Channel Autonomous DMA
  // =========================================================================
  wire [15:0] ext2_csr_rdata;
  wire        ext2_csr_hit;
  wire [15:0] dma_sram_rdata = dma_rd_sram_sel_q ? la_sram_dout : be_sram_dout;

  ext2_thread_xbar_dma u_ext2 (
      .clk                (clk),
      .rst                (rst),
      .t_evt_pulse        (core_evt_pulse),
      .t_wake_o           (xbar_wake),
      .t_start_o          (xbar_start),
      .t_trap_o           (xbar_trap),
      .doorbell_pend_o    (xbar_doorbell_pend),
      .tx_fifo_full       (dma_tx_full),
      .txf_cnt_i          (dma_tx_cnt_flat),
      .tx_fifo_push       (dma_tx_push),
      .tx_fifo_wdata      (dma_tx_wdata),
      .rx_fifo_empty      (ext2_rx_empty),
      .rx_fifo_rdata_flat (dma_rx_rdata_flat),
      .rx_fifo_pop        (dma_rx_pop),
      .rxf_flush_o        (dma_rx_flush),
      .txf_flush_o        (dma_tx_flush),
      .sram_req           (dma_sram_req),
      .sram_we            (dma_sram_we),
      .sram_sel           (dma_sram_sel),
      .sram_addr          (dma_sram_addr),
      .sram_wdata         (dma_sram_wdata),
      .sram_gnt           (dma_gnt_sram3),
      .sram4_gnt          (dma_la_gnt),
      .sram_rdata         (dma_sram_rdata),
      .dma_done_irq_o     (dma_done_irq),
      .pair_mode_i        (pair_mode),
      .dma_cfg_err_o      (dma_cfg_err),
      .csr_we             (csr_we),
      .ca                 (ca),
      .csr_wdata          (b_wdata),
      .csr_rdata          (ext2_csr_rdata),
      .csr_hit            (ext2_csr_hit)
  );

  // =========================================================================
  // 2x Programmable CRC Units (reusing v0.1 braavos_crc)
  // =========================================================================
  wire [15:0] crc0_rdata, crc1_rdata;
  wire        crc0_sel = (ca[8:3] == 6'b0_10010);  // 0x090..0x097
  wire        crc1_sel = (ca[8:3] == 6'b0_10100);  // 0x0A0..0x0A7

  braavos_crc u_crc0 (
      .clk(clk), .rst(rst), .csr_we(csr_we & crc0_sel),
      .csr_addr(ca[2:0]), .csr_wdata(b_wdata), .csr_rdata(crc0_rdata),
      .tx_v(tx_v), .tx_bit(tx_b), .rx_v(rx_v), .rx_bit(rx_b),
      .init_tx(ini_tx), .init_rx(ini_rx)
  );

  braavos_crc u_crc1 (
      .clk(clk), .rst(rst), .csr_we(csr_we & crc1_sel),
      .csr_addr(ca[2:0]), .csr_wdata(b_wdata), .csr_rdata(crc1_rdata),
      .tx_v(tx_v), .tx_bit(tx_b), .rx_v(rx_v), .rx_bit(rx_b),
      .init_tx(ini_tx), .init_rx(ini_rx)
  );

  // =========================================================================
  // Mailbox: Host <-> Byte-Engine (reusing v0.1 braavos_fifo)
  // =========================================================================
  wire        mb_acc   = (ca == CSR_MB_DATA);
  wire        h2b_push = csr_we & mb_acc & ~b_by_be;
  wire        h2b_pop  = csr_re & mb_acc &  b_by_be;
  wire        b2h_push = csr_we & mb_acc &  b_by_be;
  wire        b2h_pop  = csr_re & mb_acc & ~b_by_be;
  wire [15:0] h2b_head, b2h_head;
  wire        h2b_empty, h2b_full, b2h_empty, b2h_full;
  wire [2:0]  h2b_lvl, b2h_lvl;

  braavos_fifo u_h2b (
      .clk(clk), .rst(rst), .flush_i(1'b0), .push(h2b_push), .wdata(b_wdata), .pop(h2b_pop),
      .rdata(h2b_head), .empty(h2b_empty), .full(h2b_full), .level(h2b_lvl)
  );
  braavos_fifo u_b2h (
      .clk(clk), .rst(rst), .flush_i(1'b0), .push(b2h_push), .wdata(b_wdata), .pop(b2h_pop),
      .rdata(b2h_head), .empty(b2h_empty), .full(b2h_full), .level(b2h_lvl)
  );

  // =========================================================================
  // Global CSRs
  // =========================================================================
  reg        host_irq;
  reg [11:0] fifo_drop_stat;
  wire [11:0] fifo_drop_events = {
      dma_cfg_err,
      b2h_push & b2h_full,
      h2b_push & h2b_full,
      rx_drop_pulse,
      tx_drop_pulse
  };
  wire be_rst_now = csr_we & (ca == CSR_G_CTRL) & b_wdata[10];

  always @(posedge clk) begin
    g_start     <= 4'd0;
    g_stop      <= 4'd0;
    be_rst_req  <= 1'b0;
    tmr_rst_req <= 1'b0;
    if (rst) begin
      be_run         <= 1'b0;
      host_irq       <= 1'b0;
      fifo_drop_stat <= 12'd0;
      pin_od_mask    <= 8'h00;
    end else begin
      if (be_halted) be_run <= 1'b0;
      if (core_host_irq_pulse) host_irq <= 1'b1;
      if (csr_we && (ca == CSR_FIFO_DROP_STAT))
        fifo_drop_stat <= (fifo_drop_stat & ~b_wdata[11:0]) | fifo_drop_events;
      else
        fifo_drop_stat <= fifo_drop_stat | fifo_drop_events;
      if (csr_we) begin
        if (ca == CSR_G_CTRL) begin
          g_start     <= b_wdata[3:0];
          g_stop      <= b_wdata[7:4];
          if (b_wdata[8]) be_run <= 1'b1;
          if (b_wdata[9]) be_run <= 1'b0;
          be_rst_req  <= b_wdata[10];
          tmr_rst_req <= b_wdata[11];
        end
        if (ca == CSR_HOST_IRQ)    host_irq    <= b_wdata[0] | core_host_irq_pulse;
        if (ca == CSR_PIN_OD_MASK) pin_od_mask <= b_wdata[7:0];
      end
    end
  end

  // Balanced 2-level CSR read mux (keeps b_addr -> rd_q1 shallow)
  reg [15:0] csr_rd_b1;
  always @* begin
    csr_rd_b1 = 16'd0;
    if      (tdm_sel)                   csr_rd_b1 = tdm_rdata;
    else if (ca == CSR_G_CTRL)          csr_rd_b1 = {7'd0, be_run, 4'd0, t_running};
    else if (ca == CSR_G_ID)            csr_rd_b1 = V02_CHIP_ID;
    else if (crc0_sel)                  csr_rd_b1 = crc0_rdata;
    else if (crc1_sel)                  csr_rd_b1 = crc1_rdata;
    else if (ca == CSR_MB_DATA)         csr_rd_b1 = b_by_be ? h2b_head : b2h_head;
    else if (ca == CSR_MB_STAT)         csr_rd_b1 = {8'd0, ~b2h_empty, ~h2b_empty, b2h_lvl, h2b_lvl};
    else if (ca == CSR_HOST_IRQ)        csr_rd_b1 = {15'd0, host_irq};
    else if (ca == CSR_BE_STAT)         csr_rd_b1 = {6'd0, be_run, be_pc};
    else if (ca == CSR_FIFO_DROP_STAT)  csr_rd_b1 = {4'd0, fifo_drop_stat};
    else if (ca == CSR_PIN_OD_MASK)     csr_rd_b1 = {8'd0, pin_od_mask};
    else if (ca == CSR_HW_REV)          csr_rd_b1 = V02_HW_REV;
    else if (fe_csr_hit)                csr_rd_b1 = fe_csr_rdata;
  end

  reg [15:0] pair_csr_rdata;
  always @* begin
    case (ca[3:0])
      4'h1:    pair_csr_rdata = pair_status;
      4'h2:    pair_csr_rdata = pair_count;
      4'h3:    pair_csr_rdata = pair_first;
      4'h4:    pair_csr_rdata = pair_second;
      default: pair_csr_rdata = 16'd0;
    endcase
  end

  reg [15:0] csr_rd_b2;
  always @* begin
    case (ca[6:4])
      3'h0: csr_rd_b2 = la_csr_rdata;
      3'h1: csr_rd_b2 = ext1_csr_rdata;
      3'h2: csr_rd_b2 = ext2_csr_rdata;
      3'h3: csr_rd_b2 = ext3_csr_rdata;
      3'h4: csr_rd_b2 = dpll_csr_rdata;
      3'h5: csr_rd_b2 = pair_csr_rdata;
      default: csr_rd_b2 = 16'd0;
    endcase
  end

  reg [15:0] csr_rd;
  always @* begin
    case (ca[8:7])
      2'b00: csr_rd = tcsr_rdata;
      2'b01: csr_rd = csr_rd_b1;
      2'b10: csr_rd = csr_rd_b2;
      default: csr_rd = 16'd0;
    endcase
  end

  // =========================================================================
  // 2-Cycle Unified Read Pipeline
  // =========================================================================
  localparam [1:0] RD_CSR = 2'd0, RD_BE = 2'd1, RD_CODE = 2'd2, RD_LA = 2'd3;

  reg        rd1, rd2, rd_by_be1, rd_code_hi1, rd_code_hi2;
  reg [1:0]  rd_src1, rd_src2;
  reg [15:0] rd_q1, rd_q2;

  always @(posedge clk) begin
    if (rst) begin
      rd1 <= 1'b0; rd2 <= 1'b0;
      rd_by_be1 <= 1'b0; rd_by_be2 <= 1'b0;
      rd_code_hi1 <= 1'b0; rd_code_hi2 <= 1'b0;
      rd_src1 <= RD_CSR; rd_src2 <= RD_CSR;
      rd_q1 <= 16'd0; rd_q2 <= 16'd0;
    end else begin
      rd1         <= (be_rst_req && b_by_be) ? 1'b0 : (b_req & ~b_we);
      rd2         <= ((be_rst_req || be_rst_now) && rd_by_be1) ? 1'b0 : rd1;
      rd_by_be1   <= be_rst_req ? 1'b0 : b_by_be;
      rd_by_be2   <= (be_rst_req || be_rst_now) ? 1'b0 : rd_by_be1;
      rd_code_hi1 <= b_addr[0];
      rd_code_hi2 <= rd_code_hi1;
      rd_src1     <= sel_be_sram ? RD_BE :
                     sel_code    ? RD_CODE :
                     sel_la_sram ? RD_LA : RD_CSR;
      rd_src2     <= rd_src1;
      rd_q1       <= sel_csr ? csr_rd : 16'd0;
      rd_q2       <= rd_q1;
    end
  end

  assign bus_rvalid = rd2;
  assign bus_rdata  = (rd_src2 == RD_BE)   ? be_sram_dout :
                      (rd_src2 == RD_CODE) ? (rd_code_hi2 ? code_hi_dout : code_lo_dout) :
                      (rd_src2 == RD_LA)   ? la_sram_dout : rd_q2;

  // =========================================================================
  // Byte-Engine Events & Top Outputs
  // =========================================================================
  wire [3:0] eff_t_rxa = {t_rxa[3:2], pair_mode ? 2'b00 : t_rxa[1:0]};
  assign be_events = {(timer24[15:0] == 16'hFFFF), (|t_irq) | (|clc_fire) | dma_done_irq, ~h2b_empty, |t_txs, eff_t_rxa};
  assign uo_out    = {h_miso, host_irq, uo_proto};

  wire _unused_top = &{ena, timer24[23:16],
                       ext1_glitch_evt, ext1_csr_hit, ext2_csr_hit, ext3_csr_hit,
                       la_csr_hit, dpll_csr_hit, ext3_fuzz_active, xbar_doorbell_pend, 1'b0};

endmodule
