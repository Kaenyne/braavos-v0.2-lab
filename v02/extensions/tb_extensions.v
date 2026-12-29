/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Cocotb Simulation Harness for Wave 4C — All 4 BRAAVOS v0.2 Silicon Extensions
 *
 * Instantiates:
 *   - Ext 1: ext1_pin_glitch_filter
 *   - Ext 2: ext2_thread_xbar_dma wired to REAL src/braavos_fifo (TX & RX)
 *            and a REAL IHP RM_IHPSG13_1P_512x16_c2_bm_bist SRAM macro!
 *   - Ext 3: ext3_tcam_auto_fuzzer wired directly to REAL v02/rtl/braavos_v02_la_fuzzer
 *            (with its REAL IHP SRAM #4) so simultaneous 60 MHz RLE capture is tested end-to-end!
 *   - Ext 4: ext4_stream_codec_lut
 */
`default_nettype none
`timescale 1ns/1ps

module tb_extensions (
    input  wire        clk,
    input  wire        rst,

    // Shared 16-bit CSR bus (covers 0x100..0x14F: LA + Ext1..Ext4)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output wire [15:0] csr_rdata,
    output wire        csr_hit,

    // --- Ext 1: Pin Glitch Filter ---
    input  wire [7:0]  e1_uio_raw,
    input  wire [4:0]  e1_ui_raw,
    output wire [7:0]  e1_uio_filt,
    output wire [4:0]  e1_ui_filt,
    output wire        e1_glitch_evt,

    // --- Ext 2: Thread XBAR + Autonomous Burst DMA ---
    input  wire [3:0]  e2_t_evt_pulse,
    output wire [3:0]  e2_t_wake,
    output wire [3:0]  e2_t_start,
    output wire [3:0]  e2_t_trap,
    output wire [3:0]  e2_doorbell_pend,
    output wire        e2_dma_done_irq,
    // Testbench host/thread side of real FIFOs & real IHP SRAM
    input  wire        e2_sram_gnt_en,     // Allow injecting bus contention stalls
    input  wire        e2_host_sram_en,
    input  wire        e2_host_sram_we,
    input  wire [8:0]  e2_host_sram_addr,
    input  wire [15:0] e2_host_sram_din,
    output wire [15:0] e2_sram_dout,
    input  wire        e2_tb_tx_pop,       // Thread 0 popping from TX FIFO
    output wire [15:0] e2_tb_tx_rdata,
    output wire        e2_tb_tx_empty,
    output wire [2:0]  e2_tb_tx_level,
    input  wire        e2_tb_rx_push,      // Thread 0 pushing into RX FIFO
    input  wire [15:0] e2_tb_rx_wdata,
    output wire        e2_tb_rx_full,
    output wire [2:0]  e2_tb_rx_level,

    // --- Ext 3: TCAM-Triggered Auto-Fuzzer + Live v0.2 RLE Logic Analyzer (SRAM #4) ---
    input  wire [5:0]  e3_tcam_hit_vec,
    input  wire [3:0]  e3_clc_fire_vec,
    input  wire [7:0]  e3_uio_obs_in,      // External bus / victim state
    input  wire [7:0]  e3_fe_uio_out,
    input  wire [7:0]  e3_fe_uio_oe,
    output wire [7:0]  e3_top_uio_out,
    output wire [7:0]  e3_top_uio_oe,
    output wire        e3_la_trig,
    output wire        e3_fuzz_active,
    // Host readback port for real LA SRAM #4
    input  wire        e3_host_la_en,
    input  wire        e3_host_la_we,
    input  wire [8:0]  e3_host_la_addr,
    input  wire [15:0] e3_host_la_din,
    output wire [15:0] e3_la_sram_dout,

    // --- Ext 4: Zero-Cycle Bit-Reverser + 4B/5B Codec / LUT / PRBS Scrambler ---
    input  wire        e4_fast_sel,
    input  wire [2:0]  e4_fast_op,
    input  wire [15:0] e4_fast_din,
    output wire [15:0] e4_fast_dout,
    input  wire        e4_bt_scram_en,
    input  wire        e4_bt_scram_din,
    output wire        e4_bt_scram_dout
);

  // =========================================================================
  // Extension 1 Instance
  // =========================================================================
  wire [15:0] e1_rdata;
  wire        e1_hit;

  ext1_pin_glitch_filter u_ext1 (
      .clk            (clk),
      .rst            (rst),
      .uio_in_raw     (e1_uio_raw),
      .ui_in_raw      (e1_ui_raw),
      .uio_in_filt    (e1_uio_filt),
      .ui_in_filt     (e1_ui_filt),
      .glitch_event_o (e1_glitch_evt),
      .csr_we         (csr_we),
      .ca             (ca),
      .csr_wdata      (csr_wdata),
      .csr_rdata      (e1_rdata),
      .csr_hit        (e1_hit)
  );

  // =========================================================================
  // Extension 2 Instance + Real braavos_fifo + Real IHP SRAM Macro
  // =========================================================================
  wire [15:0] e2_rdata;
  wire        e2_hit;

  wire [3:0]  e2_tx_push;
  wire [15:0] e2_tx_wdata;
  wire        e2_tx_full_t0;
  wire [3:0]  e2_rx_pop;
  wire [15:0] e2_rx_rdata_t0;
  wire        e2_rx_empty_t0;

  wire        e2_sram_req;
  wire        e2_sram_we;
  wire        e2_sram_sel;
  wire [8:0]  e2_sram_addr;
  wire [15:0] e2_sram_wdata;
  wire        e2_sram_gnt = e2_sram_gnt_en & ~e2_host_sram_en;

  braavos_fifo u_tx_fifo_t0 (
      .clk     (clk),
      .rst     (rst),
      .flush_i (1'b0),
      .push    (e2_tx_push[0]),
      .wdata   (e2_tx_wdata),
      .pop     (e2_tb_tx_pop),
      .rdata   (e2_tb_tx_rdata),
      .empty   (e2_tb_tx_empty),
      .full    (e2_tx_full_t0),
      .level   (e2_tb_tx_level)
  );

  braavos_fifo u_rx_fifo_t0 (
      .clk     (clk),
      .rst     (rst),
      .flush_i (1'b0),
      .push    (e2_tb_rx_push),
      .wdata   (e2_tb_rx_wdata),
      .pop     (e2_rx_pop[0]),
      .rdata   (e2_rx_rdata_t0),
      .empty   (e2_rx_empty_t0),
      .full    (e2_tb_rx_full),
      .level   (e2_tb_rx_level)
  );

  // Arbitrate real IHP SRAM between testbench host and DMA
  wire        dma_sram_men  = e2_host_sram_en | (e2_sram_req & e2_sram_gnt);
  wire        dma_sram_wen  = e2_host_sram_en ? e2_host_sram_we   : e2_sram_we;
  wire [8:0]  dma_sram_addr = e2_host_sram_en ? e2_host_sram_addr : e2_sram_addr;
  wire [15:0] dma_sram_din  = e2_host_sram_en ? e2_host_sram_din  : e2_sram_wdata;

  RM_IHPSG13_1P_512x16_c2_bm_bist u_dma_sram (
      .A_CLK      (clk),
      .A_MEN      (dma_sram_men),
      .A_WEN      (dma_sram_wen),
      .A_REN      (~dma_sram_wen),
      .A_ADDR     (dma_sram_addr),
      .A_DIN      (dma_sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (e2_sram_dout),
      .A_BM       (16'hFFFF),
      .A_BIST_CLK (1'b0), .A_BIST_EN (1'b0), .A_BIST_MEN(1'b0),
      .A_BIST_WEN (1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (16'd0),.A_BIST_BM (16'd0)
  );

  ext2_thread_xbar_dma u_ext2 (
      .clk                (clk),
      .rst                (rst),
      .t_evt_pulse        (e2_t_evt_pulse),
      .t_wake_o           (e2_t_wake),
      .t_start_o          (e2_t_start),
      .t_trap_o           (e2_t_trap),
      .doorbell_pend_o    (e2_doorbell_pend),
      .tx_fifo_full       ({3'b000, e2_tx_full_t0}),
      .txf_cnt_i          ({9'd0, e2_tb_tx_level}),
      .tx_fifo_push       (e2_tx_push),
      .tx_fifo_wdata      (e2_tx_wdata),
      .rx_fifo_empty      ({3'b111, e2_rx_empty_t0}),
      .rx_fifo_rdata_flat ({48'd0, e2_rx_rdata_t0}),
      .rx_fifo_pop        (e2_rx_pop),
      .rxf_flush_o        (),
      .txf_flush_o        (),
      .sram_req           (e2_sram_req),
      .sram_we            (e2_sram_we),
      .sram_sel           (e2_sram_sel),
      .sram_addr          (e2_sram_addr),
      .sram_wdata         (e2_sram_wdata),
      .sram_gnt           (e2_sram_gnt),
      .sram4_gnt          (e2_sram_gnt),
      .sram_rdata         (e2_sram_dout),
      .dma_done_irq_o     (e2_dma_done_irq),
      .csr_we             (csr_we),
      .ca                 (ca),
      .csr_wdata          (csr_wdata),
      .csr_rdata          (e2_rdata),
      .csr_hit            (e2_hit)
  );

  // =========================================================================
  // Extension 3 Instance + Real v0.2 RLE Logic Analyzer (SRAM #4)
  // =========================================================================
  wire [15:0] e3_rdata, la_rdata;
  wire        e3_hit, la_hit;

  // Bus model for LA observation: driven pin overrides external bus when oe=1
  wire [7:0]  e3_bus_live = (e3_top_uio_oe & e3_top_uio_out) | (~e3_top_uio_oe & e3_uio_obs_in);

  ext3_tcam_auto_fuzzer u_ext3 (
      .clk           (clk),
      .rst           (rst),
      .tcam_hit_vec  (e3_tcam_hit_vec),
      .clc_fire_vec  (e3_clc_fire_vec),
      .uio_obs       (e3_uio_obs_in),
      .fe_uio_out    (e3_fe_uio_out),
      .fe_uio_oe     (e3_fe_uio_oe),
      .top_uio_out   (e3_top_uio_out),
      .top_uio_oe    (e3_top_uio_oe),
      .la_trig_o     (e3_la_trig),
      .fuzz_active_o (e3_fuzz_active),
      .csr_we        (csr_we),
      .ca            (ca),
      .csr_wdata     (csr_wdata),
      .csr_rdata     (e3_rdata),
      .csr_hit       (e3_hit)
  );

  // Real v0.2 RLE Logic Analyzer triggered simultaneously by Ext 3's la_trig_o!
  // Observes {fuzz_active, top_uio_oe[0], bus_live[5:0]} on uio_obs so trace captures
  // exact pin waveform + fault marker + victim reaction!
  wire [7:0] la_unused_out, la_unused_oe;
  braavos_v02_la_fuzzer u_real_la (
      .clk            (clk),
      .rst            (rst),
      .uio_obs        ({e3_fuzz_active, e3_top_uio_oe[0], e3_bus_live[5:0]}),
      .uo_obs         (6'd0),
      .clc_tcam_event (e3_la_trig),
      .timer_i        (24'd0),
      .fe_uio_out     (8'd0),
      .fe_uio_oe      (8'd0),
      .top_uio_out    (la_unused_out),
      .top_uio_oe     (la_unused_oe),
      .csr_we         (csr_we),
      .ca             (ca),
      .csr_wdata      (csr_wdata),
      .csr_rdata      (la_rdata),
      .csr_hit        (la_hit),
      .host_la_en     (e3_host_la_en),
      .host_la_we     (e3_host_la_we),
      .host_la_addr   (e3_host_la_addr),
      .host_la_din    (e3_host_la_din),
      .la_sram_dout   (e3_la_sram_dout)
  );

  // =========================================================================
  // Extension 4 Instance
  // =========================================================================
  wire [15:0] e4_rdata;
  wire        e4_hit;

  ext4_stream_codec_lut u_ext4 (
      .clk           (clk),
      .rst           (rst),
      .fast_sel      (e4_fast_sel),
      .fast_op       (e4_fast_op),
      .fast_din      (e4_fast_din),
      .fast_dout     (e4_fast_dout),
      .bt_scram_en   (e4_bt_scram_en),
      .bt_scram_din  (e4_bt_scram_din),
      .bt_scram_dout (e4_bt_scram_dout),
      .csr_we        (csr_we),
      .ca            (ca),
      .csr_wdata     (csr_wdata),
      .csr_rdata     (e4_rdata),
      .csr_hit       (e4_hit)
  );

  // Shared CSR readback mux
  assign csr_hit   = la_hit | e1_hit | e2_hit | e3_hit | e4_hit;
  assign csr_rdata = la_hit ? la_rdata :
                     e1_hit ? e1_rdata :
                     e2_hit ? e2_rdata :
                     e3_hit ? e3_rdata :
                     e4_hit ? e4_rdata : 16'd0;

endmodule
`default_nettype wire
