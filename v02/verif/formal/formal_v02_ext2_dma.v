/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 9: Ext 2 Thread Event Crossbar & Dual-Channel Burst DMA
 * Safety on BRAAVOS v0.2 (`ext2_thread_xbar_dma`).
 *
 * Pure black-box formal harness (zero hierarchical references):
 *   1. DMA SRAM Address Window Bounds & Exact Request/Transfer Conservation:
 *      - For any non-wrap CH0 burst with `dma_base + eff_len <= 512` (CH1 idle),
 *        every SRAM request address stays strictly in `[dma_base, dma_base + eff_len)`.
 *      - Total granted SRAM transfers never exceed `eff_len` (no counter underflow)
 *        and total completed FIFO pushes/pops never exceed issued transfers; upon
 *        `dma_done_irq_o`, issued == done == `eff_len` (zero drop / zero duplication).
 *   2. 1-Cycle Crossbar Event Delivery & Zero Spurious Firing:
 *      - Every routed `xbar_hit[j]` asserts its exact 1-cycle action pulse
 *        (`t_wake_o[j]`, `t_start_o[j]`, or `t_trap_o[j]`) on the very next cycle
 *        even under concurrent CSR W1C write to `CSR_EXT2_XBAR_STAT`.
 *      - When `xbar_route == 16'd0`, zero wake/start/trap pulses ever fire.
 */
`default_nettype none

module formal_v02_ext2_dma (
    input  wire        clk,
    input  wire        rst,

    input  wire [3:0]  t_evt_pulse,
    input  wire [3:0]  tx_fifo_full,
    input  wire [3:0]  rx_fifo_empty,
    input  wire [63:0] rx_fifo_rdata_flat,
    input  wire        sram_gnt,
    input  wire [15:0] sram_rdata,

    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,

    output wire [3:0]  t_wake_o,
    output wire [3:0]  t_start_o,
    output wire [3:0]  t_trap_o,
    output wire [3:0]  doorbell_pend_o,
    output wire [3:0]  tx_fifo_push,
    output wire [15:0] tx_fifo_wdata,
    output wire [3:0]  rx_fifo_pop,
    output wire        sram_req,
    output wire        sram_we,
    output wire        sram_sel,
    output wire [8:0]  sram_addr,
    output wire [15:0] sram_wdata,
    output wire        dma_done_irq_o,
    output wire [15:0] csr_rdata,
    output wire        csr_hit,

    output wire        prop_ch0_sram_window,
    output wire        prop_ch0_word_cons,
    output wire        prop_xbar_1cyc_action
);

`include "braavos_v02_defs.vh"

  ext2_thread_xbar_dma u_dut (
      .clk                (clk),
      .rst                (rst),
      .t_evt_pulse        (t_evt_pulse),
      .t_wake_o           (t_wake_o),
      .t_start_o          (t_start_o),
      .t_trap_o           (t_trap_o),
      .doorbell_pend_o    (doorbell_pend_o),
      .tx_fifo_full       (tx_fifo_full),
      .txf_cnt_i          (12'd0),
      .tx_fifo_push       (tx_fifo_push),
      .tx_fifo_wdata      (tx_fifo_wdata),
      .rx_fifo_empty      (rx_fifo_empty),
      .rx_fifo_rdata_flat (rx_fifo_rdata_flat),
      .rx_fifo_pop        (rx_fifo_pop),
      .rxf_flush_o        (),
      .txf_flush_o        (),
      .sram_req           (sram_req),
      .sram_we            (sram_we),
      .sram_sel           (sram_sel),
      .sram_addr          (sram_addr),
      .sram_wdata         (sram_wdata),
      .sram_gnt           (sram_gnt),
      .sram4_gnt          (sram_gnt),
      .sram_rdata         (sram_rdata),
      .dma_done_irq_o     (dma_done_irq_o),
      .pair_mode_i        (1'b0),
      .dma_cfg_err_o      (),
      .csr_we             (csr_we),
      .ca                 (ca),
      .csr_wdata          (csr_wdata),
      .csr_rdata          (csr_rdata),
      .csr_hit            (csr_hit)
  );

  // -------------------------------------------------------------------------
  // Black-box Crossbar shadow model (matches CSR writes)
  // -------------------------------------------------------------------------
  reg [15:0] route_m;
  reg [7:0]  action_m;
  reg        prev_not_rst;
  reg [15:0] prev_route;
  reg [3:0]  prev_hit;
  reg [7:0]  prev_act;

  wire [3:0] sw_evt_m = (csr_we && (ca == CSR_EXT2_XBAR_CTRL)) ? csr_wdata[3:0] : 4'd0;
  wire [3:0] eff_evt_m = t_evt_pulse | sw_evt_m;

  reg [3:0] hit_m;
  integer   ji;
  always @* begin
    hit_m  = 4'd0;
    for (ji = 0; ji < 4; ji = ji + 1) begin
      if (|(eff_evt_m & route_m[ji*4 +: 4]))
        hit_m[ji] = 1'b1;
    end
  end

  // -------------------------------------------------------------------------
  // Black-box CH0 window & lossless word-conservation tracker (while CH1 idle)
  // -------------------------------------------------------------------------
  reg [8:0]  ch0_base_cfg;
  reg [9:0]  ch0_len_cfg;
  reg        ch1_ever_started;

  reg        win_tracked;
  reg        win_fresh;
  reg [8:0]  win_base;
  reg [9:0]  win_len;
  reg        win_dir;
  reg [9:0]  win_issued;
  reg [9:0]  win_done;

  wire [9:0]  ch0_eff_len = (ch0_len_cfg == 10'd0) ? 10'd512 : ch0_len_cfg;
  wire [10:0] ch0_end_c   = {2'b00, ch0_base_cfg} + {1'b0, ch0_eff_len};

  wire ch0_ctrl_we = csr_we && (ca == CSR_EXT2_DMA_CTRL);
  wire ch1_ctrl_we = csr_we && (ca == CSR_EXT2_DMA1_CTRL);
  wire ch1_may_run = ch1_ctrl_we && (csr_wdata[0] || (csr_wdata[10] && csr_wdata[11]));
  wire win_done_pulse = win_tracked && !win_fresh && dma_done_irq_o;

  always @(posedge clk) begin
    if (rst) begin
      route_m          <= 16'd0;
      action_m         <= 8'd0;
      prev_not_rst     <= 1'b0;
      prev_route       <= 16'd0;
      prev_hit         <= 4'd0;
      prev_act         <= 8'd0;

      ch0_base_cfg     <= 9'd0;
      ch0_len_cfg      <= 10'd64;
      ch1_ever_started <= 1'b0;

      win_tracked      <= 1'b0;
      win_fresh        <= 1'b0;
      win_base         <= 9'd0;
      win_len          <= 10'd0;
      win_dir          <= 1'b0;
      win_issued       <= 10'd0;
      win_done         <= 10'd0;
    end else begin
      prev_not_rst <= 1'b1;
      prev_route   <= route_m;
      prev_hit     <= hit_m;
      prev_act     <= action_m;
      win_fresh    <= 1'b0;

      if (csr_we && (ca == CSR_EXT2_XBAR_ROUTE)) route_m  <= csr_wdata;
      if (csr_we && (ca == CSR_EXT2_XBAR_CTRL))  action_m <= csr_wdata[11:4];

      if (csr_we && (ca == CSR_EXT2_DMA_BASE))   ch0_base_cfg <= csr_wdata[8:0];
      if (csr_we && (ca == CSR_EXT2_DMA_LEN))    ch0_len_cfg  <= csr_wdata[9:0];
      if (ch1_may_run)                           ch1_ever_started <= 1'b1;

      if (win_tracked && !win_done_pulse) begin
        if (sram_req && sram_gnt)
          win_issued <= win_issued + 10'd1;
        if (!win_dir ? (|tx_fifo_push) : (|rx_fifo_pop))
          win_done   <= win_done + 10'd1;
      end

      if (ch1_may_run) begin
        win_tracked <= 1'b0;
      end else if (ch0_ctrl_we) begin
        if (csr_wdata[0] && !csr_wdata[1] && !csr_wdata[7] &&
            !csr_wdata[10] && !csr_wdata[11] &&
            !ch1_ever_started && !csr_wdata[6] && (ch0_end_c <= 11'd512)) begin
          win_tracked <= 1'b1;
          win_fresh   <= 1'b1;
          win_base    <= ch0_base_cfg;
          win_len     <= ch0_eff_len;
          win_dir     <= csr_wdata[2];
          win_issued  <= 10'd0;
          win_done    <= 10'd0;
        end else begin
          win_tracked <= 1'b0;
        end
      end else if (win_done_pulse) begin
        win_tracked <= 1'b0;
      end
    end
  end

  wire [10:0] addr_ext = {2'b00, sram_addr};
  wire [10:0] base_ext = {2'b00, win_base};
  wire [10:0] end_ext  = {2'b00, win_base} + {1'b0, win_len};

  // 1. Every SRAM request in a tracked non-wrap burst stays strictly inside [base, base + len)
  assign prop_ch0_sram_window =
      !(win_tracked && !win_done_pulse && !ch1_ever_started && sram_req) ||
      ((addr_ext >= base_ext) && (addr_ext < end_ext));

  // 2. Exact request & word conservation (no underflow, no fabrication, lossless completion)
  assign prop_ch0_word_cons =
      (!win_tracked || ((win_issued <= win_len) && (win_done <= win_issued))) &&
      (!win_done_pulse || ((win_issued == win_len) && (win_done == win_len)));

  // 3. 1-cycle crossbar action pulse delivery & zero spurious firing when route==0
  reg xbar_ok;
  integer j;
  always @* begin
    xbar_ok = 1'b1;
    if (prev_not_rst) begin
      if (prev_route == 16'd0) begin
        if ((t_wake_o != 4'd0) || (t_start_o != 4'd0) || (t_trap_o != 4'd0))
          xbar_ok = 1'b0;
      end
      for (j = 0; j < 4; j = j + 1) begin
        if (prev_hit[j]) begin
          case (prev_act[j*2 +: 2])
            EXT2_ACT_WAKE:     if (!t_wake_o[j])  xbar_ok = 1'b0;
            EXT2_ACT_START:    if (!t_start_o[j]) xbar_ok = 1'b0;
            EXT2_ACT_TRAP:     if (!t_trap_o[j])  xbar_ok = 1'b0;
            EXT2_ACT_WAKE_DMA: if (!t_wake_o[j])  xbar_ok = 1'b0;
          endcase
        end
      end
    end
  end

  assign prop_xbar_1cyc_action = xbar_ok;

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    if (f_past_valid) begin
      assert (prop_ch0_sram_window);
      assert (prop_ch0_word_cons);
      assert (prop_xbar_1cyc_action);
    end
  end
`endif

endmodule
