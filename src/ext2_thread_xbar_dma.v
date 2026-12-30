/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Extension 2 — 1-Cycle Thread-to-Thread Event/Doorbell Crossbar
 *                           + Dual-Channel Autonomous FIFO <-> SRAM Burst DMA
 *
 * Architecture:
 *   Part A — Direct 4x4 1-Cycle Hardware Event/Doorbell Crossbar:
 *     - Thread i asserts t_evt_pulse[i] -> triggers any subset of target threads j
 *       in 1 clock cycle (16.7 ns at 60 MHz) without Byte-Engine polling.
 *     - Per-destination 2-bit action mode:
 *         2'd0: Wake / Doorbell pulse (t_wake_o[j])
 *         2'd1: Direct Thread Start   (t_start_o[j])
 *         2'd2: Direct Thread Trap    (t_trap_o[j])
 *         2'd3: Wake + Autonomous DMA Kick
 *
 *   Part B — Dual-Channel Autonomous Burst DMA (CH0 @ 0x123..0x127, CH1 @ 0x128..0x12C):
 *     - Two independent burst DMA channels stream 1..512 16-bit words simultaneously
 *       between any thread's TX/RX FIFO (tid 0..3) and SRAM #3 (BE) or SRAM #4 (LA),
 *       enabling autonomous full-duplex SRAM -> TX FIFO -> wire -> RX FIFO -> SRAM
 *       transfers without Byte-Engine or Host polling.
 *     - Round-robin arbitration between CH0 and CH1 on the shared SRAM port;
 *       1-word skid buffer per channel absorbs 1-cycle SRAM read latency and
 *       arbitrary FIFO/bus backpressure losslessly.
 */
`default_nettype none

module ext2_dma_ch (
    input  wire        clk,
    input  wire        rst,

    input  wire        xbar_dma_kick_i,

    input  wire [3:0]  tx_fifo_full,
    input  wire [11:0] txf_cnt_i,
    input  wire        tx_gnt,
    output reg  [3:0]  tx_fifo_push,
    output reg  [15:0] tx_fifo_wdata,

    input  wire [3:0]  rx_fifo_empty,
    input  wire [63:0] rx_fifo_rdata_flat,
    output reg  [3:0]  rx_fifo_pop,

    output reg         sram_req,
    output reg         sram_we,
    output reg         sram_sel,
    output reg  [8:0]  sram_addr,
    output reg  [15:0] sram_wdata,
    input  wire        sram_gnt,
    input  wire [15:0] sram_rdata,

    output reg         dma_done_irq_o,
    output wire        tx_want_o,
    output reg  [3:0]  rxf_flush_o,
    output reg  [3:0]  txf_flush_o,

    input  wire        pair_mode_i,
    input  wire        peer_active_i,
    input  wire        peer_dir_i,
    input  wire [1:0]  peer_tid_i,
    output wire        ch_active_o,
    output wire        ch_dir_o,
    output wire [1:0]  ch_tid_o,
    output reg         dma_cfg_err_o,

    input  wire        reg_we,
    input  wire [2:0]  reg_off,       // 0=CTRL, 1=BASE, 2=LEN, 3=STAT, 4=CUR_ADDR
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata
);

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
  reg        addr_sat;
  reg [9:0]  dma_issue_rem;
  reg [9:0]  dma_words_done;

  // Transactional HOLD / KEEP / UNDO checkpoint registers (100% single-edge FF)
  // CTRL[8]=TXN_HOLD (snapshot), CTRL[9]=TXN_KEEP (commit), CTRL[10]=TXN_UNDO (1-cycle rollback)
  reg        txn_held;
  reg        txn_undone;
  reg [8:0]  txn_chk_addr;
  reg [9:0]  txn_chk_rem;
  reg [9:0]  txn_chk_wdone;

  reg        rd_in_flight;
  reg        skid_valid;
  reg [15:0] skid_data;

  wire sel_tx_full  = tx_fifo_full[dma_tid];
  wire sel_rx_empty = rx_fifo_empty[dma_tid];
  // Strictly independent of tx_gnt and sram_gnt (zero combinational loop)
  assign tx_want_o = dma_busy && !dma_dir && (skid_valid || rd_in_flight) && !sel_tx_full;
  reg [15:0] sel_rx_data;
  always @* begin
    case (dma_tid)
      2'd0: sel_rx_data = rx_fifo_rdata_flat[15:0];
      2'd1: sel_rx_data = rx_fifo_rdata_flat[31:16];
      2'd2: sel_rx_data = rx_fifo_rdata_flat[47:32];
      2'd3: sel_rx_data = rx_fifo_rdata_flat[63:48];
    endcase
  end

  reg        can_push_tx;
  reg        do_push_tx;
  reg        push_from_skid;
  reg        capture_to_skid;
  reg        can_issue_rd;
  reg        can_issue_wr;

  // Request & TX-push logic (strictly independent of sram_gnt)
  always @* begin
    tx_fifo_push    = 4'd0;
    tx_fifo_wdata   = 16'd0;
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
    can_issue_wr    = 1'b0;

    if (dma_busy) begin
      if (!dma_dir) begin
        can_push_tx = !sel_tx_full && tx_gnt;
        if (skid_valid) begin
          if (can_push_tx) begin
            do_push_tx            = 1'b1;
            push_from_skid        = 1'b1;
            tx_fifo_push[dma_tid] = 1'b1;
            tx_fifo_wdata         = skid_data;
          end
          if (rd_in_flight) begin
            capture_to_skid = 1'b1;
          end
        end else if (rd_in_flight) begin
          if (can_push_tx) begin
            do_push_tx            = 1'b1;
            tx_fifo_push[dma_tid] = 1'b1;
            tx_fifo_wdata         = sram_rdata;
          end else begin
            capture_to_skid       = 1'b1;
          end
        end

        can_issue_rd = (dma_issue_rem != 10'd0) &&
                       (!skid_valid) &&
                       (!(rd_in_flight && !can_push_tx));
        if (can_issue_rd) begin
          sram_req  = 1'b1;
          sram_we   = 1'b0;
          sram_addr = dma_cur_addr;
        end
      end else begin
        if ((dma_issue_rem != 10'd0) && !sel_rx_empty) begin
          can_issue_wr = 1'b1;
          sram_req     = 1'b1;
          sram_we      = 1'b1;
          sram_addr    = dma_cur_addr;
          sram_wdata   = sel_rx_data;
        end
      end
    end
  end

  // Grant-dependent handshake signals
  wire do_issue_rd   = can_issue_rd & sram_gnt;
  wire do_rx_to_sram = can_issue_wr & sram_gnt;
  always @* begin
    rx_fifo_pop = 4'd0;
    if (do_rx_to_sram)
      rx_fifo_pop[dma_tid] = 1'b1;
  end

  always @* begin
    case (reg_off)
      3'd0: csr_rdata = {5'd0, txn_undone, 1'b0, txn_held, dma_xbar_trig_en, dma_wrap, dma_sram_sel, dma_tid, dma_dir, 1'b0, dma_busy};
      3'd1: csr_rdata = {7'd0, dma_base};
      3'd2: csr_rdata = {6'd0, dma_len};
      3'd3: csr_rdata = {dma_busy, dma_done, dma_armed_xbar, txn_held, txn_undone, 1'b0, dma_words_done};
      3'd4: csr_rdata = {7'd0, dma_cur_addr};
      default: csr_rdata = 16'd0;
    endcase
  end

  reg [2:0] sel_txf_cnt;
  always @* begin
    case (dma_tid)
      2'd0: sel_txf_cnt = txf_cnt_i[2:0];
      2'd1: sel_txf_cnt = txf_cnt_i[5:3];
      2'd2: sel_txf_cnt = txf_cnt_i[8:6];
      2'd3: sel_txf_cnt = txf_cnt_i[11:9];
    endcase
  end

  assign ch_active_o = dma_busy || dma_armed_xbar;
  assign ch_dir_o    = dma_dir;
  assign ch_tid_o    = dma_tid;

  wire       csr_dma_start     = reg_we && (reg_off == 3'd0) && csr_wdata[0];
  wire       csr_dma_abort     = reg_we && (reg_off == 3'd0) && csr_wdata[1];
  wire       csr_txn_hold      = reg_we && (reg_off == 3'd0) && csr_wdata[8];
  wire       csr_txn_keep      = reg_we && (reg_off == 3'd0) && csr_wdata[9];
  wire       csr_txn_undo      = reg_we && (reg_off == 3'd0) && csr_wdata[10];
  wire       csr_txn_resume    = reg_we && (reg_off == 3'd0) && csr_wdata[11];
  wire       csr_keep_cfg      = !csr_dma_abort && (
                                   (!csr_dma_start && (csr_txn_hold || csr_txn_keep || csr_txn_undo || csr_txn_resume)) ||
                                   csr_txn_resume || csr_txn_undo
                                 );
  wire       do_txn_undo       = csr_txn_undo && !csr_dma_abort && txn_held;
  wire       is_resume_start   = csr_txn_resume || csr_txn_undo;
  wire       fresh_start       = csr_dma_start && !csr_dma_abort && !is_resume_start;
  wire       req_dir           = csr_keep_cfg ? dma_dir : csr_wdata[2];
  wire [1:0] req_tid           = csr_keep_cfg ? dma_tid : csr_wdata[4:3];
  wire       eff_wrap          = (reg_we && (reg_off == 3'd0) && !csr_keep_cfg) ? csr_wdata[6] : dma_wrap;
  wire [9:0] raw_eff_len       = (dma_len == 10'd0) ? 10'd512 : dma_len;
  wire [9:0] max_nowrap_len    = 10'd512 - {1'b0, dma_base};
  wire       nowrap_ovf        = !eff_wrap && (raw_eff_len > max_nowrap_len);
  wire [9:0] eff_len           = nowrap_ovf ? max_nowrap_len : raw_eff_len;
  wire       pair_rx_conflict  = pair_mode_i && req_dir && !req_tid[1];
  wire       peer_conflict     = peer_active_i && (req_dir == peer_dir_i) && (req_tid == peer_tid_i);
  wire       start_reject      = fresh_start && (pair_rx_conflict || peer_conflict);
  wire       kick_reject       = (pair_mode_i && dma_dir && !dma_tid[1]) ||
                                 (peer_active_i && (dma_dir == peer_dir_i) && (dma_tid == peer_tid_i));
  wire       ignore_act_resume = csr_dma_start && is_resume_start && dma_busy && !do_txn_undo;
  wire [8:0] start_addr_mux    = do_txn_undo     ? txn_chk_addr   :
                                 is_resume_start ? dma_cur_addr   : dma_base;
  wire [9:0] start_rem_mux     = do_txn_undo     ? txn_chk_rem    :
                                 is_resume_start ? dma_issue_rem  : eff_len;
  wire [9:0] start_wdone_mux   = do_txn_undo     ? txn_chk_wdone  :
                                 is_resume_start ? dma_words_done : 10'd0;

  // TX-direction TXN_HOLD accounts for words already queued in TX FIFO (eff_tx_q <= words_done)
  // plus any in-flight SRAM read / skid word so TXN_UNDO never loses pre-HOLD words.
  wire [2:0] hold_eff_tx_q     = (!dma_dir) ?
                                 (({7'd0, sel_txf_cnt} > dma_words_done) ? dma_words_done[2:0] : sel_txf_cnt) :
                                 3'd0;
  wire [1:0] hold_tx_pipe      = (!dma_dir && dma_busy) ?
                                 ({1'b0, rd_in_flight} + {1'b0, skid_valid}) :
                                 2'd0;
  wire [3:0] hold_tx_rewind    = {1'b0, hold_eff_tx_q} + {2'b00, hold_tx_pipe};
  wire [9:0] hold_chk_rem      = dma_issue_rem + {6'd0, hold_tx_rewind};
  wire [9:0] hold_chk_wdone    = dma_words_done - {7'd0, hold_eff_tx_q};
  wire [9:0] unsat_addr        = addr_sat ? 10'd512 : {1'b0, dma_cur_addr};
  wire [9:0] hold_nowrap_sub   = (unsat_addr >= {6'd0, hold_tx_rewind})
                                 ? (unsat_addr - {6'd0, hold_tx_rewind}) : 10'd0;
  wire [8:0] hold_chk_addr     = dma_wrap ? (dma_cur_addr - {5'd0, hold_tx_rewind})
                                          : (hold_nowrap_sub[9] ? 9'h1FF : hold_nowrap_sub[8:0]);
  wire       use_hold_rewind   = is_resume_start && !do_txn_undo;
  wire [8:0] start_chk_addr    = use_hold_rewind ? hold_chk_addr  : start_addr_mux;
  wire [9:0] start_chk_rem     = use_hold_rewind ? hold_chk_rem   : start_rem_mux;
  wire [9:0] start_chk_wdone   = use_hold_rewind ? hold_chk_wdone : start_wdone_mux;

  wire       next_rd_in_flight = do_issue_rd;
  wire [9:0] next_issue_rem    = do_issue_rd ? (dma_issue_rem - 10'd1) : dma_issue_rem;
  wire       next_skid_valid   = capture_to_skid ? 1'b1 :
                                 push_from_skid  ? 1'b0 : skid_valid;

  // 1-cycle synchronous FIFO flush pulse targeting configured dma_tid on TXN_UNDO
  always @* begin
    rxf_flush_o = 4'd0;
    txf_flush_o = 4'd0;
    if (do_txn_undo) begin
      if (dma_dir)
        rxf_flush_o[dma_tid] = 1'b1;
      else
        txf_flush_o[dma_tid] = 1'b1;
    end
  end

  always @(posedge clk) begin
    if (rst) begin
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
      addr_sat         <= 1'b0;
      dma_issue_rem    <= 10'd0;
      dma_words_done   <= 10'd0;
      txn_held         <= 1'b0;
      txn_undone       <= 1'b0;
      txn_chk_addr     <= 9'd0;
      txn_chk_rem      <= 10'd0;
      txn_chk_wdone    <= 10'd0;
      rd_in_flight     <= 1'b0;
      skid_valid       <= 1'b0;
      skid_data        <= 16'd0;
      dma_done_irq_o   <= 1'b0;
      dma_cfg_err_o    <= 1'b0;
    end else begin
      dma_done_irq_o <= 1'b0;
      dma_cfg_err_o  <= 1'b0;

      if (dma_busy) begin
        if (!dma_dir) begin
          if (capture_to_skid)
            skid_data <= sram_rdata;

          rd_in_flight  <= next_rd_in_flight;
          skid_valid    <= next_skid_valid;
          dma_issue_rem <= next_issue_rem;

          if (do_issue_rd) begin
            if (!dma_wrap && (dma_cur_addr == 9'h1FF)) begin
              dma_cur_addr <= 9'h1FF;
              addr_sat     <= 1'b1;
            end else begin
              dma_cur_addr <= dma_cur_addr + 9'd1;
            end
          end
          if (do_push_tx) begin
            dma_words_done <= dma_words_done + 10'd1;
          end

          if ((next_issue_rem == 10'd0) && !next_rd_in_flight && !next_skid_valid) begin
            dma_busy       <= 1'b0;
            dma_done       <= 1'b1;
            dma_done_irq_o <= 1'b1;
          end
        end else begin
          if (do_rx_to_sram) begin
            if (!dma_wrap && (dma_cur_addr == 9'h1FF)) begin
              dma_cur_addr <= 9'h1FF;
              addr_sat     <= 1'b1;
            end else begin
              dma_cur_addr <= dma_cur_addr + 9'd1;
            end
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
      end else if (dma_armed_xbar && xbar_dma_kick_i) begin
        dma_armed_xbar <= 1'b0;
        if (kick_reject) begin
          dma_busy       <= 1'b0;
          dma_done       <= 1'b0;
          dma_done_irq_o <= 1'b0;
          dma_cfg_err_o  <= 1'b1;
        end else begin
          dma_busy       <= 1'b1;
          dma_done       <= 1'b0;
          dma_cur_addr   <= dma_base;
          addr_sat       <= 1'b0;
          dma_issue_rem  <= eff_len;
          dma_words_done <= 10'd0;
          rd_in_flight   <= 1'b0;
          skid_valid     <= 1'b0;
          if (nowrap_ovf)
            dma_cfg_err_o <= 1'b1;
        end
      end

      if (reg_we) begin
        case (reg_off)
          3'd1: dma_base <= csr_wdata[8:0];
          3'd2: dma_len  <= csr_wdata[9:0];
          3'd0: begin
            if (!csr_keep_cfg && !start_reject) begin
              dma_dir          <= csr_wdata[2];
              dma_tid          <= csr_wdata[4:3];
              dma_sram_sel     <= csr_wdata[5];
              dma_wrap         <= csr_wdata[6];
              dma_xbar_trig_en <= csr_wdata[7];
            end
            if (csr_dma_abort) begin
              dma_busy       <= 1'b0;
              dma_done       <= 1'b0;
              dma_done_irq_o <= 1'b0;
              dma_armed_xbar <= 1'b0;
              addr_sat       <= 1'b0;
              rd_in_flight   <= 1'b0;
              skid_valid     <= 1'b0;
            end else if (start_reject) begin
              dma_busy       <= 1'b0;
              dma_done       <= 1'b0;
              dma_done_irq_o <= 1'b0;
              dma_armed_xbar <= 1'b0;
              rd_in_flight   <= 1'b0;
              skid_valid     <= 1'b0;
              dma_cfg_err_o  <= 1'b1;
            end else if (csr_dma_start) begin
              if (!ignore_act_resume) begin
                dma_done_irq_o <= 1'b0;
                if (csr_txn_hold) begin
                  txn_held      <= 1'b1;
                  txn_undone    <= do_txn_undo;
                  txn_chk_addr  <= start_chk_addr;
                  txn_chk_rem   <= start_chk_rem;
                  txn_chk_wdone <= start_chk_wdone;
                end else if (do_txn_undo) begin
                  txn_held   <= 1'b0;
                  txn_undone <= 1'b1;
                end else if (is_resume_start) begin
                  txn_undone <= 1'b0;
                end
                if (csr_wdata[7] && !is_resume_start) begin
                  dma_armed_xbar <= 1'b1;
                  dma_done       <= 1'b0;
                end else begin
                  dma_busy       <= (start_rem_mux != 10'd0);
                  dma_done       <= (start_rem_mux == 10'd0);
                  dma_done_irq_o <= (start_rem_mux == 10'd0);
                  dma_armed_xbar <= 1'b0;
                  dma_cur_addr   <= start_addr_mux;
                  if (!is_resume_start || do_txn_undo)
                    addr_sat     <= 1'b0;
                  dma_issue_rem  <= start_rem_mux;
                  dma_words_done <= start_wdone_mux;
                  rd_in_flight   <= 1'b0;
                  skid_valid     <= 1'b0;
                  if (fresh_start && nowrap_ovf)
                    dma_cfg_err_o <= 1'b1;
                end
              end else if (csr_txn_hold) begin
                // Active-channel resume ignored, but honor orthogonal TXN_HOLD snapshot cleanly
                txn_held      <= 1'b1;
                txn_undone    <= 1'b0;
                txn_chk_addr  <= hold_chk_addr;
                txn_chk_rem   <= hold_chk_rem;
                txn_chk_wdone <= hold_chk_wdone;
              end
            end else if (csr_txn_undo) begin
              // 1-cycle atomic rollback to saved checkpoint (+ immediate resume if TXN_RESUME=1)
              if (txn_held) begin
                dma_cur_addr   <= txn_chk_addr;
                addr_sat       <= 1'b0;
                dma_issue_rem  <= txn_chk_rem;
                dma_words_done <= txn_chk_wdone;
                dma_busy       <= csr_txn_resume && (txn_chk_rem != 10'd0);
                dma_done       <= csr_txn_resume && (txn_chk_rem == 10'd0);
                dma_done_irq_o <= csr_txn_resume && (txn_chk_rem == 10'd0);
                dma_armed_xbar <= 1'b0;
                rd_in_flight   <= 1'b0;
                skid_valid     <= 1'b0;
                txn_held       <= csr_txn_hold;
                txn_undone     <= 1'b1;
              end
            end else if (csr_txn_keep) begin
              // 1-cycle commit: release checkpoint, keep updated cur_addr / words_done
              txn_held   <= 1'b0;
              txn_undone <= 1'b0;
            end else if (csr_txn_hold) begin
              // 1-cycle standalone snapshot of current streaming pointers (rewinding TX FIFO/pipe on dir==0)
              txn_held      <= 1'b1;
              txn_undone    <= 1'b0;
              txn_chk_addr  <= hold_chk_addr;
              txn_chk_rem   <= hold_chk_rem;
              txn_chk_wdone <= hold_chk_wdone;
            end
          end
          default: ;
        endcase
      end
    end
  end

  wire _unused_dma_ch = &{csr_wdata[15:12], 1'b0};

endmodule


module ext2_thread_xbar_dma (
    input  wire        clk,
    input  wire        rst,

    // Part A: 4x4 Thread-to-Thread Event/Doorbell Crossbar
    input  wire [3:0]  t_evt_pulse,
    output reg  [3:0]  t_wake_o,
    output reg  [3:0]  t_start_o,
    output reg  [3:0]  t_trap_o,
    output wire [3:0]  doorbell_pend_o,

    // Part B: Autonomous Dual-Channel Burst DMA <-> Thread TX/RX FIFOs
    input  wire [3:0]  tx_fifo_full,
    input  wire [11:0] txf_cnt_i,
    output wire [3:0]  tx_fifo_push,
    output wire [15:0] tx_fifo_wdata,

    input  wire [3:0]  rx_fifo_empty,
    input  wire [63:0] rx_fifo_rdata_flat,
    output wire [3:0]  rx_fifo_pop,
    output wire [3:0]  rxf_flush_o,
    output wire [3:0]  txf_flush_o,

    // Part B: Autonomous Dual-Channel Burst DMA <-> SRAM #3 / #4 Port (1-cycle read latency)
    output wire        sram_req,
    output wire        sram_we,
    output wire        sram_sel,        // 0 = SRAM #3 (BE), 1 = SRAM #4 (LA)
    output wire [8:0]  sram_addr,
    output wire [15:0] sram_wdata,
    input  wire        sram_gnt,        // SRAM #3 (BE) bank grant (FF-driven)
    input  wire        sram4_gnt,       // SRAM #4 (LA) bank grant (FF-driven)
    input  wire [15:0] sram_rdata,

    output wire        dma_done_irq_o,
    input  wire        pair_mode_i,
    output wire [1:0]  dma_cfg_err_o,

    // Shared 16-bit CSR bus (9-bit offset from 0x8000, range 0x120..0x12C)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit
);

`define V02_DEFS_SCOPED
`define V02_DEFS_EXT2
`include "braavos_v02_defs.vh"
`undef V02_DEFS_EXT2
`undef V02_DEFS_SCOPED

  // =========================================================================
  // Part A: 4x4 Event/Doorbell Crossbar State & Combinational Routing
  // =========================================================================
  reg [15:0] xbar_route;
  reg [7:0]  xbar_action;
  reg [3:0]  doorbell_pend;
  reg [7:0]  doorbell_src;

  assign doorbell_pend_o = doorbell_pend;

  wire [3:0] sw_evt_pulse = (csr_we && (ca == CSR_EXT2_XBAR_CTRL)) ? csr_wdata[3:0] : 4'd0;
  wire [3:0] eff_evt      = t_evt_pulse | sw_evt_pulse;

  reg [3:0]  xbar_hit;
  reg [7:0]  xbar_hit_src;
  reg        xbar_dma_kick_c;
  integer    j_comb;
  reg [3:0]  masked_src;

  always @* begin
    xbar_hit        = 4'd0;
    xbar_hit_src    = 8'd0;
    xbar_dma_kick_c = 1'b0;
    for (j_comb = 0; j_comb < 4; j_comb = j_comb + 1) begin
      masked_src = eff_evt & xbar_route[j_comb*4 +: 4];
      if (|masked_src) begin
        xbar_hit[j_comb] = 1'b1;
        if      (masked_src[0]) xbar_hit_src[j_comb*2 +: 2] = 2'd0;
        else if (masked_src[1]) xbar_hit_src[j_comb*2 +: 2] = 2'd1;
        else if (masked_src[2]) xbar_hit_src[j_comb*2 +: 2] = 2'd2;
        else                    xbar_hit_src[j_comb*2 +: 2] = 2'd3;

        if (xbar_action[j_comb*2 +: 2] == EXT2_ACT_WAKE_DMA)
          xbar_dma_kick_c = 1'b1;
      end
    end
  end

  // =========================================================================
  // Part B: Dual-Channel Autonomous Burst DMA (CH0 + CH1) with RR Arbitration
  // =========================================================================
  wire [3:0]  ch0_tx_push, ch1_tx_push;
  wire [15:0] ch0_tx_wdata, ch1_tx_wdata;
  wire [3:0]  ch0_rx_pop, ch1_rx_pop;
  wire [3:0]  ch0_rxf_flush, ch1_rxf_flush;
  wire [3:0]  ch0_txf_flush, ch1_txf_flush;
  wire        ch0_sram_req, ch0_sram_we, ch0_sram_sel;
  wire [8:0]  ch0_sram_addr;
  wire [15:0] ch0_sram_wdata;
  wire        ch1_sram_req, ch1_sram_we, ch1_sram_sel;
  wire [8:0]  ch1_sram_addr;
  wire [15:0] ch1_sram_wdata;
  wire        ch0_done_irq, ch1_done_irq;
  wire        ch0_tx_want, ch1_tx_want;
  wire        ch0_active, ch1_active;
  wire        ch0_dir, ch1_dir;
  wire [1:0]  ch0_tid, ch1_tid;
  wire        ch0_cfg_err, ch1_cfg_err;
  wire [15:0] ch0_rdata, ch1_rdata;

  reg rr_prio;
  reg tx_rr_last;   // 0 => CH0 next priority on TX push tie; 1 => CH1 next priority

  // Bank-ready eligibility: a channel blocked on one busy SRAM bank never stalls
  // a ready peer channel targeting the other idle SRAM bank (TX+BANK+TURN).
  wire ch0_bank_gnt = ch0_sram_sel ? sram4_gnt : sram_gnt;
  wire ch1_bank_gnt = ch1_sram_sel ? sram4_gnt : sram_gnt;
  wire ch0_elig     = ch0_sram_req && ch0_bank_gnt;
  wire ch1_elig     = ch1_sram_req && ch1_bank_gnt;

  wire grant_ch1 = ch1_elig && (!ch0_elig || rr_prio);
  wire grant_ch0 = ch0_elig && !grant_ch1;

  assign sram_req   = ch0_elig | ch1_elig;
  assign sram_we    = grant_ch1 ? ch1_sram_we    : ch0_sram_we;
  assign sram_sel   = grant_ch1 ? ch1_sram_sel   : ch0_sram_sel;
  assign sram_addr  = grant_ch1 ? ch1_sram_addr  : ch0_sram_addr;
  assign sram_wdata = grant_ch1 ? ch1_sram_wdata : ch0_sram_wdata;

  // Fair round-robin arbitration on the shared 16-bit tx_fifo_wdata bus (FINDING-1 fix)
  wire tx_grant_ch1 = ch1_tx_want && (!ch0_tx_want || tx_rr_last);
  wire tx_grant_ch0 = ch0_tx_want && !tx_grant_ch1;

  assign tx_fifo_push   = ch0_tx_push | ch1_tx_push;
  assign tx_fifo_wdata  = (|ch0_tx_push) ? ch0_tx_wdata : ch1_tx_wdata;
  assign rx_fifo_pop    = ch0_rx_pop | ch1_rx_pop;
  assign rxf_flush_o    = ch0_rxf_flush | ch1_rxf_flush;
  assign txf_flush_o    = ch0_txf_flush | ch1_txf_flush;
  assign dma_done_irq_o = ch0_done_irq | ch1_done_irq;
  assign dma_cfg_err_o  = {ch1_cfg_err, ch0_cfg_err};

  wire ch0_sel = (ca >= CSR_EXT2_DMA_CTRL)  && (ca <= CSR_EXT2_DMA_CUR_ADDR);
  wire ch1_sel = (ca >= CSR_EXT2_DMA1_CTRL) && (ca <= CSR_EXT2_DMA1_CUR_ADDR);
  wire [2:0] ch0_off = ch0_sel ? (ca[2:0] - CSR_EXT2_DMA_CTRL[2:0]) : 3'd0;
  wire [2:0] ch1_off = ch1_sel ? (ca[2:0] - CSR_EXT2_DMA1_CTRL[2:0]) : 3'd0;

  ext2_dma_ch u_dma0 (
      .clk                (clk),
      .rst                (rst),
      .xbar_dma_kick_i    (xbar_dma_kick_c),
      .tx_fifo_full       (tx_fifo_full),
      .txf_cnt_i          (txf_cnt_i),
      .tx_gnt             (tx_grant_ch0),
      .tx_fifo_push       (ch0_tx_push),
      .tx_fifo_wdata      (ch0_tx_wdata),
      .rx_fifo_empty      (rx_fifo_empty),
      .rx_fifo_rdata_flat (rx_fifo_rdata_flat),
      .rx_fifo_pop        (ch0_rx_pop),
      .sram_req           (ch0_sram_req),
      .sram_we            (ch0_sram_we),
      .sram_sel           (ch0_sram_sel),
      .sram_addr          (ch0_sram_addr),
      .sram_wdata         (ch0_sram_wdata),
      .sram_gnt           (grant_ch0),
      .sram_rdata         (sram_rdata),
      .dma_done_irq_o     (ch0_done_irq),
      .tx_want_o          (ch0_tx_want),
      .rxf_flush_o        (ch0_rxf_flush),
      .txf_flush_o        (ch0_txf_flush),
      .pair_mode_i        (pair_mode_i),
      .peer_active_i      (ch1_active),
      .peer_dir_i         (ch1_dir),
      .peer_tid_i         (ch1_tid),
      .ch_active_o        (ch0_active),
      .ch_dir_o           (ch0_dir),
      .ch_tid_o           (ch0_tid),
      .dma_cfg_err_o      (ch0_cfg_err),
      .reg_we             (csr_we & ch0_sel),
      .reg_off            (ch0_off),
      .csr_wdata          (csr_wdata),
      .csr_rdata          (ch0_rdata)
  );

  ext2_dma_ch u_dma1 (
      .clk                (clk),
      .rst                (rst),
      .xbar_dma_kick_i    (xbar_dma_kick_c),
      .tx_fifo_full       (tx_fifo_full),
      .txf_cnt_i          (txf_cnt_i),
      .tx_gnt             (tx_grant_ch1),
      .tx_fifo_push       (ch1_tx_push),
      .tx_fifo_wdata      (ch1_tx_wdata),
      .rx_fifo_empty      (rx_fifo_empty),
      .rx_fifo_rdata_flat (rx_fifo_rdata_flat),
      .rx_fifo_pop        (ch1_rx_pop),
      .sram_req           (ch1_sram_req),
      .sram_we            (ch1_sram_we),
      .sram_sel           (ch1_sram_sel),
      .sram_addr          (ch1_sram_addr),
      .sram_wdata         (ch1_sram_wdata),
      .sram_gnt           (grant_ch1),
      .sram_rdata         (sram_rdata),
      .dma_done_irq_o     (ch1_done_irq),
      .tx_want_o          (ch1_tx_want),
      .rxf_flush_o        (ch1_rxf_flush),
      .txf_flush_o        (ch1_txf_flush),
      .pair_mode_i        (pair_mode_i),
      .peer_active_i      (ch0_active),
      .peer_dir_i         (ch0_dir),
      .peer_tid_i         (ch0_tid),
      .ch_active_o        (ch1_active),
      .ch_dir_o           (ch1_dir),
      .ch_tid_o           (ch1_tid),
      .dma_cfg_err_o      (ch1_cfg_err),
      .reg_we             (csr_we & ch1_sel),
      .reg_off            (ch1_off),
      .csr_wdata          (csr_wdata),
      .csr_rdata          (ch1_rdata)
  );

  // CSR Read Mux
  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;
    if (ca == CSR_EXT2_XBAR_ROUTE) begin
      csr_hit   = 1'b1;
      csr_rdata = xbar_route;
    end else if (ca == CSR_EXT2_XBAR_CTRL) begin
      csr_hit   = 1'b1;
      csr_rdata = {4'd0, xbar_action, 4'd0};
    end else if (ca == CSR_EXT2_XBAR_STAT) begin
      csr_hit   = 1'b1;
      csr_rdata = {4'd0, doorbell_src, doorbell_pend};
    end else if (ch0_sel) begin
      csr_hit   = 1'b1;
      csr_rdata = ch0_rdata;
    end else if (ch1_sel) begin
      csr_hit   = 1'b1;
      csr_rdata = ch1_rdata;
    end
  end

  integer j_seq;

  always @(posedge clk) begin
    if (rst) begin
      xbar_route    <= 16'd0;
      xbar_action   <= 8'd0;
      doorbell_pend <= 4'd0;
      doorbell_src  <= 8'd0;
      t_wake_o      <= 4'd0;
      t_start_o     <= 4'd0;
      t_trap_o      <= 4'd0;
      rr_prio       <= 1'b0;
      tx_rr_last    <= 1'b0;
    end else begin
      t_wake_o  <= 4'd0;
      t_start_o <= 4'd0;
      t_trap_o  <= 4'd0;

      if (ch0_elig && ch1_elig)
        rr_prio <= ~rr_prio;
      else if (ch1_elig && ch0_sram_req && !ch0_elig)
        rr_prio <= 1'b0;   // Preserve next turn for blocked CH0
      else if (ch0_elig && ch1_sram_req && !ch1_elig)
        rr_prio <= 1'b1;   // Preserve next turn for blocked CH1

      if (ch0_tx_want && ch1_tx_want)
        tx_rr_last <= ~tx_rr_last;
      else if (tx_grant_ch0)
        tx_rr_last <= 1'b1;
      else if (tx_grant_ch1)
        tx_rr_last <= 1'b0;

      for (j_seq = 0; j_seq < 4; j_seq = j_seq + 1) begin
        if (xbar_hit[j_seq]) begin
          doorbell_pend[j_seq]       <= 1'b1;
          doorbell_src[j_seq*2 +: 2] <= xbar_hit_src[j_seq*2 +: 2];
          case (xbar_action[j_seq*2 +: 2])
            EXT2_ACT_WAKE:     t_wake_o[j_seq]  <= 1'b1;
            EXT2_ACT_START:    t_start_o[j_seq] <= 1'b1;
            EXT2_ACT_TRAP:     t_trap_o[j_seq]  <= 1'b1;
            EXT2_ACT_WAKE_DMA: t_wake_o[j_seq]  <= 1'b1;
          endcase
        end
      end

      if (csr_we) begin
        case (ca)
          CSR_EXT2_XBAR_ROUTE: xbar_route    <= csr_wdata;
          CSR_EXT2_XBAR_CTRL:  xbar_action   <= csr_wdata[11:4];
          CSR_EXT2_XBAR_STAT:  doorbell_pend <= (doorbell_pend & ~csr_wdata[3:0]) | xbar_hit;
          default: ;
        endcase
      end
    end
  end

  wire _unused_ext2 = &{CSR_EXT2_DMA_BASE, CSR_EXT2_DMA_LEN, CSR_EXT2_DMA_STAT,
                        CSR_EXT2_DMA1_BASE, CSR_EXT2_DMA1_LEN, CSR_EXT2_DMA1_STAT, 1'b0};

endmodule
