/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Extension 2 — 1-Cycle Thread-to-Thread Event/Doorbell Crossbar
 *                           + Autonomous FIFO <-> SRAM Burst DMA Engine
 *
 * Features:
 *   Part A — Direct 4x4 1-Cycle Hardware Event/Doorbell Crossbar:
 *     - Thread i asserts t_evt_pulse[i] -> triggers any subset of target threads j
 *       in exactly 1 clock cycle (16.7 ns @ 60 MHz) with zero Byte-Engine latency!
 *     - Per-destination 2-bit action mode:
 *         2'd0: Wake / Doorbell pulse (t_wake_o[j])
 *         2'd1: Direct Thread Start   (t_start_o[j])
 *         2'd2: Direct Thread Trap    (t_trap_o[j])
 *         2'd3: Wake + Autonomous DMA Kick
 *     - Sticky doorbell pending flags + 2-bit last-sender ID per target thread.
 *
 *   Part B — Autonomous Single-Channel Burst DMA (up to 512 words, 1 word/cycle):
 *     - Streams 1..512 16-bit words between any thread's TX/RX FIFO (tid 0..3)
 *       and SRAM #3 (Byte-Engine) or SRAM #4 (LA) without CPU polling.
 *     - DIR=0 (SRAM -> TX FIFO): Pipelined 1-word skid buffer handles 1-cycle
 *       synchronous IHP SRAM read latency + arbitrary TX FIFO full / bus backpressure
 *       at 1.00 word/cycle steady-state peak throughput!
 *     - DIR=1 (RX FIFO -> SRAM): Zero-bubble 1.00 word/cycle streaming write with
 *       RX FIFO empty / bus backpressure handling.
 *     - Supports linear or 512-word ring-wrap addressing and hardware crossbar kick.
 *
 * CSR Map (9-bit offset from 0x8000, range 0x120..0x127):
 *   0x120 : EXT2_XBAR_ROUTE   [15:0]  4x4 matrix: bits [4*j +: 4] = source mask for thread j
 *   0x121 : EXT2_XBAR_CTRL    [11:4]  per-dest 2b action mode; [3:0] SW doorbell pulse (W1P)
 *   0x122 : EXT2_XBAR_STAT    [11:4]  last-sender ID (2b x 4); [3:0] sticky pending (W1C)
 *   0x123 : EXT2_DMA_CTRL     [0] start (W1P), [1] abort/clr (W1P), [2] dir (0=S->TX,1=RX->S),
 *                             [4:3] tid, [5] sram_sel (0=#3,1=#4), [6] wrap, [7] xbar_trig_en
 *   0x124 : EXT2_DMA_BASE     [8:0]   9-bit starting SRAM address (0..511)
 *   0x125 : EXT2_DMA_LEN      [9:0]   burst length in 16-bit words (1..512; 0 treated as 512)
 *   0x126 : EXT2_DMA_STAT     [15] busy, [14] done, [13] armed_xbar, [9:0] words_done
 *   0x127 : EXT2_DMA_CUR_ADDR [8:0]   current SRAM address pointer
 */
`default_nettype none

module ext2_thread_xbar_dma (
    input  wire        clk,
    input  wire        rst,

    // -------------------------------------------------------------------------
    // Part A: 4x4 Thread-to-Thread Event/Doorbell Crossbar
    // -------------------------------------------------------------------------
    input  wire [3:0]  t_evt_pulse,     // 1-cycle event/doorbell pulse from Thread 0..3
    output reg  [3:0]  t_wake_o,        // 1-cycle registered wakeup pulse to Thread 0..3
    output reg  [3:0]  t_start_o,       // 1-cycle registered hardware start pulse to Thread 0..3
    output reg  [3:0]  t_trap_o,        // 1-cycle registered hardware trap pulse to Thread 0..3
    output wire [3:0]  doorbell_pend_o, // Sticky pending doorbell flags

    // -------------------------------------------------------------------------
    // Part B: Autonomous Burst DMA <-> Thread TX/RX FIFOs
    // -------------------------------------------------------------------------
    // Selected thread TX FIFO push interface (1-hot push + shared 16-bit data)
    input  wire [3:0]  tx_fifo_full,
    output reg  [3:0]  tx_fifo_push,
    output reg  [15:0] tx_fifo_wdata,

    // Selected thread RX FIFO pop interface (4 x 16-bit flattened peek + 1-hot pop)
    input  wire [3:0]  rx_fifo_empty,
    input  wire [63:0] rx_fifo_rdata_flat,
    output reg  [3:0]  rx_fifo_pop,

    // -------------------------------------------------------------------------
    // Part B: Autonomous Burst DMA <-> SRAM #3 / #4 Port (1-cycle read latency)
    // -------------------------------------------------------------------------
    output reg         sram_req,
    output reg         sram_we,
    output reg         sram_sel,        // 0 = SRAM #3 (BE), 1 = SRAM #4 (LA)
    output reg  [8:0]  sram_addr,
    output reg  [15:0] sram_wdata,
    input  wire        sram_gnt,        // High when DMA wins arbitration this cycle
    input  wire [15:0] sram_rdata,      // Valid 1 cycle after granted read (sram_req & ~sram_we & sram_gnt)

    // DMA completion interrupt pulse
    output reg         dma_done_irq_o,

    // Shared 16-bit CSR bus (9-bit offset from 0x8000)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit
);

  localparam [8:0] CSR_EXT2_XBAR_ROUTE   = 9'h120;
  localparam [8:0] CSR_EXT2_XBAR_CTRL    = 9'h121;
  localparam [8:0] CSR_EXT2_XBAR_STAT    = 9'h122;
  localparam [8:0] CSR_EXT2_DMA_CTRL     = 9'h123;
  localparam [8:0] CSR_EXT2_DMA_BASE     = 9'h124;
  localparam [8:0] CSR_EXT2_DMA_LEN      = 9'h125;
  localparam [8:0] CSR_EXT2_DMA_STAT     = 9'h126;
  localparam [8:0] CSR_EXT2_DMA_CUR_ADDR = 9'h127;

  localparam [1:0] ACT_WAKE      = 2'd0;
  localparam [1:0] ACT_START     = 2'd1;
  localparam [1:0] ACT_TRAP      = 2'd2;
  localparam [1:0] ACT_WAKE_DMA  = 2'd3;

  // =========================================================================
  // Part A: 4x4 Event/Doorbell Crossbar State & Combinational Routing
  // =========================================================================
  reg [15:0] xbar_route;       // bits [4*j +: 4] = source mask for destination j
  reg [7:0]  xbar_action;      // bits [2*j +: 2] = action for destination j
  reg [3:0]  doorbell_pend;
  reg [7:0]  doorbell_src;     // bits [2*j +: 2] = last source thread ID for dest j

  assign doorbell_pend_o = doorbell_pend;

  wire [3:0] sw_evt_pulse = (csr_we && (ca == CSR_EXT2_XBAR_CTRL)) ? csr_wdata[3:0] : 4'd0;
  wire [3:0] eff_evt      = t_evt_pulse | sw_evt_pulse;

  reg [3:0]  xbar_hit;
  reg [7:0]  xbar_hit_src;
  reg        xbar_dma_kick_c;
  integer    j;
  reg [3:0]  masked_src;

  always @* begin
    xbar_hit        = 4'd0;
    xbar_hit_src    = 8'd0;
    xbar_dma_kick_c = 1'b0;
    for (j = 0; j < 4; j = j + 1) begin
      masked_src = eff_evt & xbar_route[j*4 +: 4];
      if (|masked_src) begin
        xbar_hit[j] = 1'b1;
        // Lowest-index priority encoder for sender ID
        if      (masked_src[0]) xbar_hit_src[j*2 +: 2] = 2'd0;
        else if (masked_src[1]) xbar_hit_src[j*2 +: 2] = 2'd1;
        else if (masked_src[2]) xbar_hit_src[j*2 +: 2] = 2'd2;
        else                    xbar_hit_src[j*2 +: 2] = 2'd3;

        if (xbar_action[j*2 +: 2] == ACT_WAKE_DMA)
          xbar_dma_kick_c = 1'b1;
      end
    end
  end

  // =========================================================================
  // Part B: Autonomous Burst DMA State & Zero-Bubble Pipelined Datapath
  // =========================================================================
  reg        dma_dir;          // 0 = SRAM -> TX FIFO, 1 = RX FIFO -> SRAM
  reg [1:0]  dma_tid;
  reg        dma_sram_sel;
  reg        dma_wrap;
  reg        dma_xbar_trig_en;
  reg [8:0]  dma_base;
  reg [9:0]  dma_len;          // 1..512 (0 encoded as 512)

  reg        dma_busy;
  reg        dma_done;
  reg        dma_armed_xbar;
  reg [8:0]  dma_cur_addr;
  reg [9:0]  dma_issue_rem;    // Words remaining to issue (SRAM reads in DIR=0, writes in DIR=1)
  reg [9:0]  dma_words_done;   // Words committed to destination

  // 1-word pipeline/skid buffer for SRAM -> TX FIFO (DIR=0)
  reg        rd_in_flight;     // A granted SRAM read from cycle T-1 returns valid sram_rdata now
  reg        skid_valid;       // Holds 1 returning word if TX FIFO was full
  reg [15:0] skid_data;

  // Mux selected thread's FIFO status & RX data
  wire sel_tx_full  = tx_fifo_full[dma_tid];
  wire sel_rx_empty = rx_fifo_empty[dma_tid];
  reg [15:0] sel_rx_data;
  always @* begin
    case (dma_tid)
      2'd0: sel_rx_data = rx_fifo_rdata_flat[15:0];
      2'd1: sel_rx_data = rx_fifo_rdata_flat[31:16];
      2'd2: sel_rx_data = rx_fifo_rdata_flat[47:32];
      2'd3: sel_rx_data = rx_fifo_rdata_flat[63:48];
    endcase
  end

  // Combinational DMA outputs for current cycle
  reg        can_push_tx;
  reg        do_push_tx;
  reg        push_from_skid;
  reg        capture_to_skid;
  reg        can_issue_rd;
  reg        do_issue_rd;
  reg        do_rx_to_sram;

  always @* begin
    tx_fifo_push    = 4'd0;
    tx_fifo_wdata   = 16'd0;
    rx_fifo_pop     = 4'd0;
    sram_req        = 1'b0;
    sram_we         = 1'b0;
    sram_sel        = dma_sram_sel;
    sram_addr       = dma_cur_addr;
    sram_wdata      = sel_rx_data;

    can_push_tx     = 1'b0;
    do_push_tx      = 1'b0;
    push_from_skid  = 1'b0;
    capture_to_skid = 1'b0;
    can_issue_rd    = 1'b0;
    do_issue_rd     = 1'b0;
    do_rx_to_sram   = 1'b0;

    if (dma_busy) begin
      if (!dma_dir) begin
        // -------------------------------------------------------------------
        // DIR = 0 : SRAM -> TX FIFO (1-cycle SRAM read latency + 1-word skid)
        // -------------------------------------------------------------------
        can_push_tx = !sel_tx_full;
        if (skid_valid) begin
          if (can_push_tx) begin
            do_push_tx             = 1'b1;
            push_from_skid         = 1'b1;
            tx_fifo_push[dma_tid]  = 1'b1;
            tx_fifo_wdata          = skid_data;
          end
          // If an in-flight read returns while skid is occupied, it must be captured
          // (invariant guarantees this only happens when skid is being drained!)
          if (rd_in_flight) begin
            capture_to_skid = 1'b1;
          end
        end else if (rd_in_flight) begin
          if (can_push_tx) begin
            do_push_tx             = 1'b1;
            tx_fifo_push[dma_tid]  = 1'b1;
            tx_fifo_wdata          = sram_rdata;
          end else begin
            capture_to_skid        = 1'b1;
          end
        end

        // Safe to issue next SRAM read iff skid buffer will be FREE on the next cycle
        // (so even if TX FIFO goes full next cycle, the returning word lands in skid!)
        can_issue_rd = (dma_issue_rem != 10'd0) &&
                       (!skid_valid) &&
                       (!(rd_in_flight && !can_push_tx));
        if (can_issue_rd) begin
          sram_req  = 1'b1;
          sram_we   = 1'b0;
          sram_addr = dma_cur_addr;
          if (sram_gnt)
            do_issue_rd = 1'b1;
        end
      end else begin
        // -------------------------------------------------------------------
        // DIR = 1 : RX FIFO -> SRAM (zero-bubble 1 word/cycle streaming write)
        // -------------------------------------------------------------------
        if ((dma_issue_rem != 10'd0) && !sel_rx_empty) begin
          sram_req   = 1'b1;
          sram_we    = 1'b1;
          sram_addr  = dma_cur_addr;
          sram_wdata = sel_rx_data;
          if (sram_gnt) begin
            do_rx_to_sram        = 1'b1;
            rx_fifo_pop[dma_tid] = 1'b1;
          end
        end
      end
    end
  end

  // =========================================================================
  // CSR Read Mux
  // =========================================================================
  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;
    case (ca)
      CSR_EXT2_XBAR_ROUTE: begin
        csr_hit   = 1'b1;
        csr_rdata = xbar_route;
      end
      CSR_EXT2_XBAR_CTRL: begin
        csr_hit   = 1'b1;
        csr_rdata = {4'd0, xbar_action, 4'd0};
      end
      CSR_EXT2_XBAR_STAT: begin
        csr_hit   = 1'b1;
        csr_rdata = {4'd0, doorbell_src, doorbell_pend};
      end
      CSR_EXT2_DMA_CTRL: begin
        csr_hit   = 1'b1;
        csr_rdata = {8'd0, dma_xbar_trig_en, dma_wrap, dma_sram_sel, dma_tid, dma_dir, 1'b0, dma_busy};
      end
      CSR_EXT2_DMA_BASE: begin
        csr_hit   = 1'b1;
        csr_rdata = {7'd0, dma_base};
      end
      CSR_EXT2_DMA_LEN: begin
        csr_hit   = 1'b1;
        csr_rdata = {6'd0, dma_len};
      end
      CSR_EXT2_DMA_STAT: begin
        csr_hit   = 1'b1;
        csr_rdata = {dma_busy, dma_done, dma_armed_xbar, 3'd0, dma_words_done};
      end
      CSR_EXT2_DMA_CUR_ADDR: begin
        csr_hit   = 1'b1;
        csr_rdata = {7'd0, dma_cur_addr};
      end
      default: ;
    endcase
  end

  // =========================================================================
  // Sequential Logic (1-Cycle Crossbar Outputs + DMA FSM + CSR Writes)
  // =========================================================================
  wire [9:0] eff_len = (dma_len == 10'd0) ? 10'd512 : dma_len;
  wire       csr_dma_start = csr_we && (ca == CSR_EXT2_DMA_CTRL) && csr_wdata[0];
  wire       csr_dma_abort = csr_we && (ca == CSR_EXT2_DMA_CTRL) && csr_wdata[1];

  reg        next_skid_valid;
  reg        next_rd_in_flight;
  reg [9:0]  next_issue_rem;

  always @(posedge clk) begin
    if (rst) begin
      xbar_route       <= 16'd0;
      xbar_action      <= 8'd0;
      doorbell_pend    <= 4'd0;
      doorbell_src     <= 8'd0;
      t_wake_o         <= 4'd0;
      t_start_o        <= 4'd0;
      t_trap_o         <= 4'd0;

      dma_dir          <= 1'b0;
      dma_tid          <= 2'd0;
      dma_sram_sel     <= 1'b0;
      dma_wrap         <= 1'b0;
      dma_xbar_trig_en <= 1'b0;
      dma_base         <= 9'd0;
      dma_len          <= 10'd64;

      dma_busy         <= 1'b0;
      dma_done         <= 1'b0;
      dma_armed_xbar   <= 1'b0;
      dma_cur_addr     <= 9'd0;
      dma_issue_rem    <= 10'd0;
      dma_words_done   <= 10'd0;
      rd_in_flight     <= 1'b0;
      skid_valid       <= 1'b0;
      skid_data        <= 16'd0;
      dma_done_irq_o   <= 1'b0;
    end else begin
      // ---------------------------------------------------------------------
      // 1. 1-Cycle Registered Crossbar Outputs
      // ---------------------------------------------------------------------
      t_wake_o       <= 4'd0;
      t_start_o      <= 4'd0;
      t_trap_o       <= 4'd0;
      dma_done_irq_o <= 1'b0;

      for (j = 0; j < 4; j = j + 1) begin
        if (xbar_hit[j]) begin
          doorbell_pend[j]        <= 1'b1;
          doorbell_src[j*2 +: 2]  <= xbar_hit_src[j*2 +: 2];
          case (xbar_action[j*2 +: 2])
            ACT_WAKE:     t_wake_o[j]  <= 1'b1;
            ACT_START:    t_start_o[j] <= 1'b1;
            ACT_TRAP:     t_trap_o[j]  <= 1'b1;
            ACT_WAKE_DMA: t_wake_o[j]  <= 1'b1;
          endcase
        end
      end

      // ---------------------------------------------------------------------
      // 2. Autonomous Burst DMA Engine Step
      // ---------------------------------------------------------------------
      if (dma_busy) begin
        if (!dma_dir) begin
          // DIR = 0 : SRAM -> TX FIFO
          next_rd_in_flight = do_issue_rd;
          next_issue_rem    = do_issue_rd ? (dma_issue_rem - 10'd1) : dma_issue_rem;

          if (capture_to_skid) begin
            next_skid_valid = 1'b1;
            skid_data       <= sram_rdata;
          end else if (push_from_skid) begin
            next_skid_valid = 1'b0;
          end else begin
            next_skid_valid = skid_valid;
          end

          rd_in_flight  <= next_rd_in_flight;
          skid_valid    <= next_skid_valid;
          dma_issue_rem <= next_issue_rem;

          if (do_issue_rd) begin
            dma_cur_addr <= dma_wrap ? (dma_cur_addr + 9'd1)
                                     : ((dma_cur_addr == 9'h1FF) ? 9'h1FF : (dma_cur_addr + 9'd1));
          end
          if (do_push_tx) begin
            dma_words_done <= dma_words_done + 10'd1;
          end

          // Complete once all reads issued, no read in flight, and skid drained
          if ((next_issue_rem == 10'd0) && !next_rd_in_flight && !next_skid_valid) begin
            dma_busy       <= 1'b0;
            dma_done       <= 1'b1;
            dma_done_irq_o <= 1'b1;
          end
        end else begin
          // DIR = 1 : RX FIFO -> SRAM
          if (do_rx_to_sram) begin
            dma_cur_addr   <= dma_wrap ? (dma_cur_addr + 9'd1)
                                       : ((dma_cur_addr == 9'h1FF) ? 9'h1FF : (dma_cur_addr + 9'd1));
            dma_words_done <= dma_words_done + 10'd1;
            if (dma_issue_rem == 10'd1) begin
              dma_issue_rem  <= 10'd0;
              dma_busy       <= 1'b0;
              dma_done       <= 1'b1;
              dma_done_irq_o <= 1'b1;
            end else begin
              dma_issue_rem  <= dma_issue_rem - 10'd1;
            end
          end
        end
      end else if (dma_armed_xbar && xbar_dma_kick_c) begin
        // Hardware crossbar-triggered autonomous DMA launch
        dma_armed_xbar <= 1'b0;
        dma_busy       <= 1'b1;
        dma_done       <= 1'b0;
        dma_cur_addr   <= dma_base;
        dma_issue_rem  <= eff_len;
        dma_words_done <= 10'd0;
        rd_in_flight   <= 1'b0;
        skid_valid     <= 1'b0;
      end

      // ---------------------------------------------------------------------
      // 3. CSR Writes
      // ---------------------------------------------------------------------
      if (csr_we) begin
        case (ca)
          CSR_EXT2_XBAR_ROUTE: xbar_route  <= csr_wdata;
          CSR_EXT2_XBAR_CTRL:  xbar_action <= csr_wdata[11:4];
          CSR_EXT2_XBAR_STAT:  doorbell_pend <= doorbell_pend & ~csr_wdata[3:0];
          CSR_EXT2_DMA_BASE:   dma_base    <= csr_wdata[8:0];
          CSR_EXT2_DMA_LEN:    dma_len     <= csr_wdata[9:0];
          CSR_EXT2_DMA_CTRL: begin
            dma_dir          <= csr_wdata[2];
            dma_tid          <= csr_wdata[4:3];
            dma_sram_sel     <= csr_wdata[5];
            dma_wrap         <= csr_wdata[6];
            dma_xbar_trig_en <= csr_wdata[7];
            if (csr_dma_abort) begin
              dma_busy       <= 1'b0;
              dma_done       <= 1'b0;
              dma_armed_xbar <= 1'b0;
              rd_in_flight   <= 1'b0;
              skid_valid     <= 1'b0;
            end else if (csr_dma_start) begin
              if (csr_wdata[7]) begin
                // Arm for crossbar doorbell kick
                dma_armed_xbar <= 1'b1;
                dma_done       <= 1'b0;
              end else begin
                // Immediate burst start
                dma_busy       <= 1'b1;
                dma_done       <= 1'b0;
                dma_armed_xbar <= 1'b0;
                dma_cur_addr   <= dma_base;
                dma_issue_rem  <= eff_len;
                dma_words_done <= 10'd0;
                rd_in_flight   <= 1'b0;
                skid_valid     <= 1'b0;
              end
            end
          end
          default: ;
        endcase
      end
    end
  end

endmodule
`default_nettype wire
