/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Hybrid + All 4 Next-Gen Silicon Extensions — Combined Synthesis Wrapper
 *
 * Instantiates unmodified `tt_um_lucasew0_braavos_v02` alongside all 4 experimental
 * extensions wired realistically so Yosys synthesizes the full combined bundle with
 * zero dead-logic pruning and measures exact combined area (GE, % of 8x4 die) and
 * worst-case combinational logic depth (`ltp` NAND & CMOS).
 *
 *   - Ext 1 (`ext1_pin_glitch_filter`) sits directly on the 13 input pins feeding v0.2.
 *   - Ext 3 (`ext3_tcam_auto_fuzzer`) sits directly on v0.2's `uio_out`/`uio_oe` outputs.
 *   - Ext 2 (`ext2_thread_xbar_dma`) and Ext 4 (`ext4_stream_codec_lut`) attach to the
 *     shared extension CSR bus and sideband hooks (exposed on wrapper ports so every gate
 *     and critical path is preserved faithfully during flattened Yosys synthesis).
 */
`default_nettype none

module braavos_v02_ext_bundle_top (
    // Standard Tiny Tapeout pins
    input  wire [7:0]  ui_in,
    output wire [7:0]  uo_out,
    input  wire [7:0]  uio_in,
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe,
    input  wire        ena,
    input  wire        clk,
    input  wire        rst_n,

    // Shared Extension CSR bus (mirrors internal v0.2 0x8110..0x814F window)
    input  wire        ext_csr_we,
    input  wire [8:0]  ext_ca,
    input  wire [15:0] ext_csr_wdata,
    output wire [15:0] ext_csr_rdata,
    output wire        ext_csr_hit,

    // Ext 1 diagnostics
    output wire        ext1_glitch_event_o,

    // Ext 2 Thread Crossbar + DMA internal hooks
    input  wire [3:0]  ext2_t_evt_pulse,
    output wire [3:0]  ext2_t_wake_o,
    output wire [3:0]  ext2_t_start_o,
    output wire [3:0]  ext2_t_trap_o,
    output wire [3:0]  ext2_doorbell_pend_o,
    input  wire [3:0]  ext2_tx_fifo_full,
    output wire [3:0]  ext2_tx_fifo_push,
    output wire [15:0] ext2_tx_fifo_wdata,
    input  wire [3:0]  ext2_rx_fifo_empty,
    input  wire [63:0] ext2_rx_fifo_rdata_flat,
    output wire [3:0]  ext2_rx_fifo_pop,
    output wire        ext2_sram_req,
    output wire        ext2_sram_we,
    output wire        ext2_sram_sel,
    output wire [8:0]  ext2_sram_addr,
    output wire [15:0] ext2_sram_wdata,
    input  wire        ext2_sram_gnt,
    input  wire [15:0] ext2_sram_rdata,
    output wire        ext2_dma_done_irq_o,

    // Ext 3 TCAM/CLC Auto-Fuzzer internal hooks
    input  wire [5:0]  ext3_tcam_hit_vec,
    input  wire [3:0]  ext3_clc_fire_vec,
    output wire        ext3_la_trig_o,
    output wire        ext3_fuzz_active_o,

    // Ext 4 Zero-Cycle Codec + PRBS Scrambler Bit-Thread fast ports
    input  wire        ext4_fast_sel,
    input  wire [2:0]  ext4_fast_op,
    input  wire [15:0] ext4_fast_din,
    output wire [15:0] ext4_fast_dout,
    input  wire        ext4_bt_scram_en,
    input  wire        ext4_bt_scram_din,
    output wire        ext4_bt_scram_dout
);

  reg rst_a, rst;
  always @(posedge clk) begin
    rst_a <= ~rst_n;
    rst   <= rst_a;
  end

  // =========================================================================
  // Extension 1: 60 MHz Pin Glitch Filter on 13 protocol input pins
  // =========================================================================
  wire [7:0]  uio_in_filt;
  wire [4:0]  ui_in_filt;
  wire [15:0] ext1_rdata;
  wire        ext1_hit;

  ext1_pin_glitch_filter u_ext1 (
      .clk            (clk),
      .rst            (rst),
      .uio_in_raw     (uio_in),
      .ui_in_raw      (ui_in[4:0]),
      .uio_in_filt    (uio_in_filt),
      .ui_in_filt     (ui_in_filt),
      .glitch_event_o (ext1_glitch_event_o),
      .csr_we         (ext_csr_we),
      .ca             (ext_ca),
      .csr_wdata      (ext_csr_wdata),
      .csr_rdata      (ext1_rdata),
      .csr_hit        (ext1_hit)
  );

  // =========================================================================
  // Unmodified Baseline BRAAVOS v0.2 Hybrid Core
  // =========================================================================
  wire [7:0] v02_uio_out;
  wire [7:0] v02_uio_oe;

  tt_um_lucasew0_braavos_v02 u_v02 (
      .ui_in  ({ui_in[7:5], ui_in_filt}),
      .uo_out (uo_out),
      .uio_in (uio_in_filt),
      .uio_out(v02_uio_out),
      .uio_oe (v02_uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  // =========================================================================
  // Extension 2: 1-Cycle Thread Event/Doorbell Crossbar + Burst DMA
  // =========================================================================
  wire [15:0] ext2_rdata;
  wire        ext2_hit;

  ext2_thread_xbar_dma u_ext2 (
      .clk                (clk),
      .rst                (rst),
      .t_evt_pulse        (ext2_t_evt_pulse),
      .t_wake_o           (ext2_t_wake_o),
      .t_start_o          (ext2_t_start_o),
      .t_trap_o           (ext2_t_trap_o),
      .doorbell_pend_o    (ext2_doorbell_pend_o),
      .tx_fifo_full       (ext2_tx_fifo_full),
      .tx_fifo_push       (ext2_tx_fifo_push),
      .tx_fifo_wdata      (ext2_tx_fifo_wdata),
      .rx_fifo_empty      (ext2_rx_fifo_empty),
      .rx_fifo_rdata_flat (ext2_rx_fifo_rdata_flat),
      .rx_fifo_pop        (ext2_rx_fifo_pop),
      .sram_req           (ext2_sram_req),
      .sram_we            (ext2_sram_we),
      .sram_sel           (ext2_sram_sel),
      .sram_addr          (ext2_sram_addr),
      .sram_wdata         (ext2_sram_wdata),
      .sram_gnt           (ext2_sram_gnt),
      .sram_rdata         (ext2_sram_rdata),
      .dma_done_irq_o     (ext2_dma_done_irq_o),
      .csr_we             (ext_csr_we),
      .ca                 (ext_ca),
      .csr_wdata          (ext_csr_wdata),
      .csr_rdata          (ext2_rdata),
      .csr_hit            (ext2_hit)
  );

  // =========================================================================
  // Extension 3: TCAM-Triggered Autonomous Protocol Compliance Fuzzer
  // =========================================================================
  wire [15:0] ext3_rdata;
  wire        ext3_hit;

  ext3_tcam_auto_fuzzer u_ext3 (
      .clk           (clk),
      .rst           (rst),
      .tcam_hit_vec  (ext3_tcam_hit_vec),
      .clc_fire_vec  (ext3_clc_fire_vec),
      .uio_obs       (uio_in_filt),
      .fe_uio_out    (v02_uio_out),
      .fe_uio_oe     (v02_uio_oe),
      .top_uio_out   (uio_out),
      .top_uio_oe    (uio_oe),
      .la_trig_o     (ext3_la_trig_o),
      .fuzz_active_o (ext3_fuzz_active_o),
      .csr_we        (ext_csr_we),
      .ca            (ext_ca),
      .csr_wdata     (ext_csr_wdata),
      .csr_rdata     (ext3_rdata),
      .csr_hit       (ext3_hit)
  );

  // =========================================================================
  // Extension 4: Zero-Cycle Bit-Reverser + 4B/5B Codec / LUT / PRBS Scrambler
  // =========================================================================
  wire [15:0] ext4_rdata;
  wire        ext4_hit;

  ext4_stream_codec_lut u_ext4 (
      .clk           (clk),
      .rst           (rst),
      .fast_sel      (ext4_fast_sel),
      .fast_op       (ext4_fast_op),
      .fast_din      (ext4_fast_din),
      .fast_dout     (ext4_fast_dout),
      .bt_scram_en   (ext4_bt_scram_en),
      .bt_scram_din  (ext4_bt_scram_din),
      .bt_scram_dout (ext4_bt_scram_dout),
      .csr_we        (ext_csr_we),
      .ca            (ext_ca),
      .csr_wdata     (ext_csr_wdata),
      .csr_rdata     (ext4_rdata),
      .csr_hit       (ext4_hit)
  );

  // Combined Extension CSR read mux
  assign ext_csr_hit   = ext1_hit | ext2_hit | ext3_hit | ext4_hit;
  assign ext_csr_rdata = ext1_hit ? ext1_rdata :
                         ext2_hit ? ext2_rdata :
                         ext3_hit ? ext3_rdata :
                         ext4_hit ? ext4_rdata : 16'd0;

endmodule
`default_nettype wire
