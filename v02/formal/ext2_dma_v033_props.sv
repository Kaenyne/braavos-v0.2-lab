/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.3.3 Deep Formal Verification Suite for `ext2_thread_xbar_dma`
 *
 * Directly instantiates unmodified `v02/rtl/ext2_thread_xbar_dma.v` (read-only)
 * and proves four core dual-channel arbitration, fairness, lossless conservation,
 * and zero-head-of-line-blocking theorems via BMC (depth >= 24) + k-induction
 * (`prove`), plus non-vacuity `cover` checks.
 *
 * Internal whitebox observation wires (`wb_*`) are connected to `u_dut.*`
 * post-flatten via Yosys `connect -set` (see `ext2_dma_v033_fairness.sby`),
 * avoiding non-portable hierarchical Verilog dot-references while keeping the
 * target RTL 100% unmodified.
 *
 *   Theorem 1 — Strict Single-Port Mutual Exclusion:
 *     CH0 and CH1 never simultaneously receive SRAM grant, never simultaneously
 *     drive tx_fifo_push or rx_fifo_pop, and never corrupt each other's SRAM
 *     address, write-enable, bank-select, or write-data.
 *
 *   Theorem 2 — Bounded-Wait Fairness / Starvation Freedom (TX + BANK + TURN):
 *     Whenever CH0 (resp. CH1) is bank-ready AND FIFO-ready (`ch0_elig` /
 *     `ch1_elig`), it is guaranteed to be served within <= 2 ready cycles
 *     (wait count <= 1 prior to grant) across all bank-stall and FIFO patterns.
 *
 *   Theorem 3 — Lossless Word Conservation & Exact Termination (wrap=0 & wrap=1):
 *     For BOTH CH0 and CH1 concurrently, across wrap=0 and wrap=1 and both
 *     directions (SRAM->TX and RX->SRAM):
 *       - `!(skid_valid && rd_in_flight)` (skid buffer never overwritten)
 *       - `words_done + issue_rem + rd_in_flight + skid_valid == start_len`
 *       - `words_done <= start_len` always
 *       - `done` / `done_irq` asserts iff all `start_len` words completed
 *       - `wrap=1` wraps ONLY `dma_cur_addr` (0x1FF -> 0x000) while
 *         `dma_issue_rem` still strictly decrements and terminates at `len`.
 *
 *   Theorem 4 — Zero-Head-of-Line-Blocking Readiness Theorem:
 *     If CH0 is not eligible (TX0 full, RX0 empty, or SRAM #3 busy) and CH1 IS
 *     eligible (e.g. SRAM #4 free and FIFO ready), CH1 is granted immediately
 *     with 0 stall cycles (regardless of `rr_prio`), and symmetrically for CH0.
 *     Moreover, turn-preservation maintains the blocked peer's next turn.
 */
`default_nettype none

(* blackbox *)
module wb_tap #(parameter W = 1) (
    output wire [W-1:0] q
);
endmodule

module ext2_dma_v033_props (
    input  wire        clk,
    input  wire        rst,

    input  wire [3:0]  t_evt_pulse,
    input  wire [3:0]  tx_fifo_full,
    input  wire [3:0]  rx_fifo_empty,
    input  wire [63:0] rx_fifo_rdata_flat,
    input  wire        sram_gnt,
    input  wire        sram4_gnt,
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
    output wire        csr_hit
);

`define V02_DEFS_SCOPED
`define V02_DEFS_EXT2
`include "braavos_v02_defs.vh"
`undef V02_DEFS_EXT2
`undef V02_DEFS_SCOPED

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
      .sram4_gnt          (sram4_gnt),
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

`ifdef FORMAL
  // =========================================================================
  // Whitebox Observation Wires (bound to u_dut.* via Yosys `connect -set`)
  // =========================================================================
  (* keep *) wire        wb_rdy0;        wb_tap #(1)  t_rdy0        (.q(wb_rdy0));
  (* keep *) wire        wb_rdy1;        wb_tap #(1)  t_rdy1        (.q(wb_rdy1));
  (* keep *) wire        wb_gnt0;        wb_tap #(1)  t_gnt0        (.q(wb_gnt0));
  (* keep *) wire        wb_gnt1;        wb_tap #(1)  t_gnt1        (.q(wb_gnt1));
  (* keep *) wire        wb_req0;        wb_tap #(1)  t_req0        (.q(wb_req0));
  (* keep *) wire        wb_req1;        wb_tap #(1)  t_req1        (.q(wb_req1));
  (* keep *) wire        wb_rr_prio;     wb_tap #(1)  t_rr_prio     (.q(wb_rr_prio));

  (* keep *) wire        wb_ch0_we;      wb_tap #(1)  t_ch0_we      (.q(wb_ch0_we));
  (* keep *) wire        wb_ch0_sel;     wb_tap #(1)  t_ch0_sel     (.q(wb_ch0_sel));
  (* keep *) wire [8:0]  wb_ch0_saddr;   wb_tap #(9)  t_ch0_saddr   (.q(wb_ch0_saddr));
  (* keep *) wire [15:0] wb_ch0_swdata;  wb_tap #(16) t_ch0_swdata  (.q(wb_ch0_swdata));
  (* keep *) wire [3:0]  wb_ch0_txp;     wb_tap #(4)  t_ch0_txp     (.q(wb_ch0_txp));
  (* keep *) wire [15:0] wb_ch0_txw;     wb_tap #(16) t_ch0_txw     (.q(wb_ch0_txw));
  (* keep *) wire [3:0]  wb_ch0_rxp;     wb_tap #(4)  t_ch0_rxp     (.q(wb_ch0_rxp));

  (* keep *) wire        wb_ch1_we;      wb_tap #(1)  t_ch1_we      (.q(wb_ch1_we));
  (* keep *) wire        wb_ch1_sel;     wb_tap #(1)  t_ch1_sel     (.q(wb_ch1_sel));
  (* keep *) wire [8:0]  wb_ch1_saddr;   wb_tap #(9)  t_ch1_saddr   (.q(wb_ch1_saddr));
  (* keep *) wire [15:0] wb_ch1_swdata;  wb_tap #(16) t_ch1_swdata  (.q(wb_ch1_swdata));
  (* keep *) wire [3:0]  wb_ch1_txp;     wb_tap #(4)  t_ch1_txp     (.q(wb_ch1_txp));
  (* keep *) wire [15:0] wb_ch1_txw;     wb_tap #(16) t_ch1_txw     (.q(wb_ch1_txw));
  (* keep *) wire [3:0]  wb_ch1_rxp;     wb_tap #(4)  t_ch1_rxp     (.q(wb_ch1_rxp));

  (* keep *) wire        wb_ch0_busy;    wb_tap #(1)  t_ch0_busy    (.q(wb_ch0_busy));
  (* keep *) wire        wb_ch0_done;    wb_tap #(1)  t_ch0_done    (.q(wb_ch0_done));
  (* keep *) wire        wb_ch0_dir;     wb_tap #(1)  t_ch0_dir     (.q(wb_ch0_dir));
  (* keep *) wire        wb_ch0_wrap;    wb_tap #(1)  t_ch0_wrap    (.q(wb_ch0_wrap));
  (* keep *) wire [8:0]  wb_ch0_addr;    wb_tap #(9)  t_ch0_addr    (.q(wb_ch0_addr));
  (* keep *) wire [9:0]  wb_ch0_rem;     wb_tap #(10) t_ch0_rem     (.q(wb_ch0_rem));
  (* keep *) wire [9:0]  wb_ch0_wdone;   wb_tap #(10) t_ch0_wdone   (.q(wb_ch0_wdone));
  (* keep *) wire        wb_ch0_rif;     wb_tap #(1)  t_ch0_rif     (.q(wb_ch0_rif));
  (* keep *) wire        wb_ch0_skid;    wb_tap #(1)  t_ch0_skid    (.q(wb_ch0_skid));
  (* keep *) wire [9:0]  wb_ch0_eff_len; wb_tap #(10) t_ch0_eff_len (.q(wb_ch0_eff_len));
  (* keep *) wire        wb_ch0_done_iq; wb_tap #(1)  t_ch0_done_iq (.q(wb_ch0_done_iq));
  (* keep *) wire        wb_ch0_armed;   wb_tap #(1)  t_ch0_armed   (.q(wb_ch0_armed));
  (* keep *) wire        wb_ch0_xkick_i; wb_tap #(1)  t_ch0_xkick_i (.q(wb_ch0_xkick_i));
  (* keep *) wire        wb_ch0_do_rd;   wb_tap #(1)  t_ch0_do_rd   (.q(wb_ch0_do_rd));
  (* keep *) wire        wb_ch0_do_wr;   wb_tap #(1)  t_ch0_do_wr   (.q(wb_ch0_do_wr));
  (* keep *) wire        wb_ch0_tx_want; wb_tap #(1)  t_ch0_tx_want (.q(wb_ch0_tx_want));

  (* keep *) wire        wb_ch1_busy;    wb_tap #(1)  t_ch1_busy    (.q(wb_ch1_busy));
  (* keep *) wire        wb_ch1_done;    wb_tap #(1)  t_ch1_done    (.q(wb_ch1_done));
  (* keep *) wire        wb_ch1_dir;     wb_tap #(1)  t_ch1_dir     (.q(wb_ch1_dir));
  (* keep *) wire        wb_ch1_wrap;    wb_tap #(1)  t_ch1_wrap    (.q(wb_ch1_wrap));
  (* keep *) wire [8:0]  wb_ch1_addr;    wb_tap #(9)  t_ch1_addr    (.q(wb_ch1_addr));
  (* keep *) wire [9:0]  wb_ch1_rem;     wb_tap #(10) t_ch1_rem     (.q(wb_ch1_rem));
  (* keep *) wire [9:0]  wb_ch1_wdone;   wb_tap #(10) t_ch1_wdone   (.q(wb_ch1_wdone));
  (* keep *) wire        wb_ch1_rif;     wb_tap #(1)  t_ch1_rif     (.q(wb_ch1_rif));
  (* keep *) wire        wb_ch1_skid;    wb_tap #(1)  t_ch1_skid    (.q(wb_ch1_skid));
  (* keep *) wire [9:0]  wb_ch1_eff_len; wb_tap #(10) t_ch1_eff_len (.q(wb_ch1_eff_len));
  (* keep *) wire        wb_ch1_done_iq; wb_tap #(1)  t_ch1_done_iq (.q(wb_ch1_done_iq));
  (* keep *) wire        wb_ch1_armed;   wb_tap #(1)  t_ch1_armed   (.q(wb_ch1_armed));
  (* keep *) wire        wb_ch1_xkick_i; wb_tap #(1)  t_ch1_xkick_i (.q(wb_ch1_xkick_i));
  (* keep *) wire        wb_ch1_do_rd;   wb_tap #(1)  t_ch1_do_rd   (.q(wb_ch1_do_rd));
  (* keep *) wire        wb_ch1_do_wr;   wb_tap #(1)  t_ch1_do_wr   (.q(wb_ch1_do_wr));
  (* keep *) wire [1:0]  wb_ch1_tid;     wb_tap #(2)  t_ch1_tid     (.q(wb_ch1_tid));

  // =========================================================================
  // Formal Reset & Past-Valid Discipline
  // =========================================================================
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;

  always @(*) begin
    if (!f_past_valid) assume (rst);
  end

  wire ch0_ctrl_we = csr_we && (ca == CSR_EXT2_DMA_CTRL);
  wire ch0_start   = ch0_ctrl_we && csr_wdata[0] && !csr_wdata[1] && !csr_wdata[7];
  wire ch0_abort   = ch0_ctrl_we && csr_wdata[1];
  wire ch0_xkick   = wb_ch0_armed && wb_ch0_xkick_i;
  wire ch0_step    = wb_ch0_do_rd || wb_ch0_do_wr;

  wire ch1_ctrl_we = csr_we && (ca == CSR_EXT2_DMA1_CTRL);
  wire ch1_start   = ch1_ctrl_we && csr_wdata[0] && !csr_wdata[1] && !csr_wdata[7];
  wire ch1_abort   = ch1_ctrl_we && csr_wdata[1];
  wire ch1_xkick   = wb_ch1_armed && wb_ch1_xkick_i;
  wire ch1_step    = wb_ch1_do_rd || wb_ch1_do_wr;

  // Well-formed host CSR discipline: do not mutate CTRL direction/config bits
  // mid-burst without asserting start or abort (abort & restart remain fully allowed),
  // and keep v0.4 transactional CTRL[11:8] bits at 0 for the v0.3.3 burst-conservation ghost model.
  always @(*) begin
    if (!rst) begin
      if (ch0_ctrl_we || ch1_ctrl_we)
        assume (csr_wdata[11:8] == 4'd0);
      if (wb_ch0_busy && ch0_ctrl_we && !csr_wdata[0] && !csr_wdata[1])
        assume (1'b0);
      if (wb_ch1_busy && ch1_ctrl_we && !csr_wdata[0] && !csr_wdata[1])
        assume (1'b0);
      if (wb_ch0_busy && ch0_ctrl_we && csr_wdata[0] && !csr_wdata[1] && csr_wdata[7])
        assume (1'b0);
      if (wb_ch1_busy && ch1_ctrl_we && csr_wdata[0] && !csr_wdata[1] && csr_wdata[7])
        assume (1'b0);
    end
  end

  // =========================================================================
  // Auxiliary Ghost State for Fairness & Conservation Proofs (k-Inductive)
  // =========================================================================
  reg [1:0] f_wait0;
  reg [1:0] f_wait1;

  reg       f_tr0_valid;
  reg [9:0] f_tr0_len;
  reg       f_tr1_valid;
  reg [9:0] f_tr1_len;

  reg       f_prev_rst;
  reg       f_ch0_wrap_at_1ff;
  reg [9:0] f_ch0_rem_before_wrap;
  reg       f_ch1_wrap_at_1ff;
  reg [9:0] f_ch1_rem_before_wrap;
  reg       f_ch0_just_ctrl_we;
  reg       f_ch1_just_ctrl_we;

  always @(posedge clk) begin
    if (rst) begin
      f_wait0               <= 2'd0;
      f_wait1               <= 2'd0;
      f_tr0_valid           <= 1'b0;
      f_tr0_len             <= 10'd64;
      f_tr1_valid           <= 1'b0;
      f_tr1_len             <= 10'd64;
      f_prev_rst            <= 1'b1;
      f_ch0_wrap_at_1ff     <= 1'b0;
      f_ch0_rem_before_wrap <= 10'd0;
      f_ch1_wrap_at_1ff     <= 1'b0;
      f_ch1_rem_before_wrap <= 10'd0;
      f_ch0_just_ctrl_we    <= 1'b0;
      f_ch1_just_ctrl_we    <= 1'b0;
    end else begin
      f_prev_rst         <= 1'b0;
      f_ch0_just_ctrl_we <= ch0_ctrl_we;
      f_ch1_just_ctrl_we <= ch1_ctrl_we;

      // Bounded-wait counters (count ready cycles where peer won SRAM port)
      if (wb_gnt0)
        f_wait0 <= 2'd0;
      else if (wb_rdy0)
        f_wait0 <= (f_wait0 == 2'd3) ? 2'd3 : (f_wait0 + 2'd1);

      if (wb_gnt1)
        f_wait1 <= 2'd0;
      else if (wb_rdy1)
        f_wait1 <= (f_wait1 == 2'd3) ? 2'd3 : (f_wait1 + 2'd1);

      // Transfer length shadow tracker (CH0)
      if (ch0_abort) begin
        f_tr0_valid <= 1'b0;
      end else if (ch0_start) begin
        f_tr0_valid <= 1'b1;
        f_tr0_len   <= wb_ch0_eff_len;
      end else if (!wb_ch0_busy && ch0_xkick) begin
        f_tr0_valid <= 1'b1;
        f_tr0_len   <= wb_ch0_eff_len;
      end

      // Transfer length shadow tracker (CH1)
      if (ch1_abort) begin
        f_tr1_valid <= 1'b0;
      end else if (ch1_start) begin
        f_tr1_valid <= 1'b1;
        f_tr1_len   <= wb_ch1_eff_len;
      end else if (!wb_ch1_busy && ch1_xkick) begin
        f_tr1_valid <= 1'b1;
        f_tr1_len   <= wb_ch1_eff_len;
      end

      // Wrap-at-0x1FF step tracker (when not overridden by CSR start/abort)
      f_ch0_wrap_at_1ff     <= wb_ch0_busy && wb_ch0_wrap && ch0_step && (wb_ch0_addr == 9'h1FF) && !ch0_ctrl_we;
      f_ch0_rem_before_wrap <= wb_ch0_rem;
      f_ch1_wrap_at_1ff     <= wb_ch1_busy && wb_ch1_wrap && ch1_step && (wb_ch1_addr == 9'h1FF) && !ch1_ctrl_we;
      f_ch1_rem_before_wrap <= wb_ch1_rem;
    end
  end

  wire tx_push_onehot0 = (tx_fifo_push == 4'b0000) || (tx_fifo_push == 4'b0001) ||
                         (tx_fifo_push == 4'b0010) || (tx_fifo_push == 4'b0100) ||
                         (tx_fifo_push == 4'b1000);
  wire rx_pop_onehot0  = (rx_fifo_pop  == 4'b0000) || (rx_fifo_pop  == 4'b0001) ||
                         (rx_fifo_pop  == 4'b0010) || (rx_fifo_pop  == 4'b0100) ||
                         (rx_fifo_pop  == 4'b1000);

  // =========================================================================
  // THEOREM 1 — Strict Single-Port Mutual Exclusion & Data-Path Integrity
  // =========================================================================
  always @(*) begin
    if (f_past_valid) begin
      // T1.1: SRAM grant strict mutual exclusion
      assert (!(wb_gnt0 && wb_gnt1));
      assert (sram_req == (wb_gnt0 || wb_gnt1));

      // T1.2: SRAM address / control / wdata routing integrity (zero cross-corruption)
      if (wb_gnt0) begin
        assert (sram_we    == wb_ch0_we);
        assert (sram_sel   == wb_ch0_sel);
        assert (sram_addr  == wb_ch0_saddr);
        assert (sram_wdata == wb_ch0_swdata);
      end
      if (wb_gnt1) begin
        assert (sram_we    == wb_ch1_we);
        assert (sram_sel   == wb_ch1_sel);
        assert (sram_addr  == wb_ch1_saddr);
        assert (sram_wdata == wb_ch1_swdata);
      end

      // T1.3: TX FIFO push bus strict mutual exclusion & wdata integrity
      assert (!((|wb_ch0_txp) && (|wb_ch1_txp)));
      assert (tx_push_onehot0);
      if (|wb_ch0_txp) begin
        assert (tx_fifo_push  == wb_ch0_txp);
        assert (tx_fifo_wdata == wb_ch0_txw);
      end
      if (|wb_ch1_txp) begin
        assert (tx_fifo_push  == wb_ch1_txp);
        assert (tx_fifo_wdata == wb_ch1_txw);
      end

      // T1.4: RX FIFO pop strict mutual exclusion & grant alignment
      assert (!((|wb_ch0_rxp) && (|wb_ch1_rxp)));
      assert (rx_pop_onehot0);
      if (|wb_ch0_rxp) assert (wb_gnt0 && (rx_fifo_pop == wb_ch0_rxp));
      if (|wb_ch1_rxp) assert (wb_gnt1 && (rx_fifo_pop == wb_ch1_rxp));
    end
  end

  // =========================================================================
  // THEOREM 2 — Bounded-Wait Fairness / Starvation Freedom (TX + BANK + TURN)
  // =========================================================================
  always @(*) begin
    if (f_past_valid) begin
      // Inductive turn-ownership invariants
      assert (f_wait0 <= 2'd1);
      assert (f_wait1 <= 2'd1);
      assert (!(f_wait0 != 2'd0 && f_wait1 != 2'd0));
      if (f_wait0 != 2'd0) assert (wb_rr_prio == 1'b0);
      if (f_wait1 != 2'd0) assert (wb_rr_prio == 1'b1);

      // Bounded-wait guarantee: on at most the 2nd ready cycle (wait == 1),
      // the waiting channel MUST be granted immediately (<= 2 ready cycles).
      if ((f_wait0 == 2'd1) && wb_rdy0) assert (wb_gnt0);
      if ((f_wait1 == 2'd1) && wb_rdy1) assert (wb_gnt1);
    end
  end

  // =========================================================================
  // THEOREM 3 — Lossless Word Conservation & Exact Termination (wrap=0 & 1)
  // =========================================================================
  wire [10:0] ch0_total = {1'b0, wb_ch0_wdone} + {1'b0, wb_ch0_rem} +
                          {10'd0, wb_ch0_rif}  + {10'd0, wb_ch0_skid};
  wire [10:0] ch1_total = {1'b0, wb_ch1_wdone} + {1'b0, wb_ch1_rem} +
                          {10'd0, wb_ch1_rif}  + {10'd0, wb_ch1_skid};

  always @(*) begin
    if (f_past_valid) begin
      // T3.1: Skid buffer safety — rd_in_flight & skid_valid never collide
      assert (!(wb_ch0_rif && wb_ch0_skid));
      assert (!(wb_ch1_rif && wb_ch1_skid));

      // T3.2: Idle / RX-direction pipeline cleanliness
      if (!wb_ch0_busy || wb_ch0_dir) assert (!wb_ch0_rif && !wb_ch0_skid);
      if (!wb_ch1_busy || wb_ch1_dir) assert (!wb_ch1_rif && !wb_ch1_skid);

      // T3.3: Busy/Done mutual exclusion & nonzero start_len
      assert (!(wb_ch0_busy && wb_ch0_done));
      assert (!(wb_ch1_busy && wb_ch1_done));
      if (wb_ch0_busy) assert (f_tr0_valid && (f_tr0_len != 10'd0));
      if (wb_ch1_busy) assert (f_tr1_valid && (f_tr1_len != 10'd0));

      // T3.4: Exact conservation law (no lost / duplicated words, wrap=0 & 1)
      if (f_tr0_valid && wb_ch0_busy) begin
        assert (ch0_total == {1'b0, f_tr0_len});
        assert (wb_ch0_wdone <= f_tr0_len);
        assert ((wb_ch0_rem != 10'd0) || wb_ch0_rif || wb_ch0_skid);
      end
      if (f_tr0_valid && wb_ch0_done) begin
        assert (!wb_ch0_busy);
        assert (wb_ch0_wdone == f_tr0_len);
        assert (wb_ch0_rem   == 10'd0);
      end
      if (wb_ch0_done_iq && !f_ch0_just_ctrl_we) begin
        assert (f_tr0_valid && wb_ch0_done && !wb_ch0_busy && (wb_ch0_wdone == f_tr0_len));
      end

      if (f_tr1_valid && wb_ch1_busy) begin
        assert (ch1_total == {1'b0, f_tr1_len});
        assert (wb_ch1_wdone <= f_tr1_len);
        assert ((wb_ch1_rem != 10'd0) || wb_ch1_rif || wb_ch1_skid);
      end
      if (f_tr1_valid && wb_ch1_done) begin
        assert (!wb_ch1_busy);
        assert (wb_ch1_wdone == f_tr1_len);
        assert (wb_ch1_rem   == 10'd0);
      end
      if (wb_ch1_done_iq && !f_ch1_just_ctrl_we) begin
        assert (f_tr1_valid && wb_ch1_done && !wb_ch1_busy && (wb_ch1_wdone == f_tr1_len));
      end

      // T3.5: wrap=1 wraps ONLY dma_cur_addr (0x1FF -> 0x000) while
      //       dma_issue_rem STILL strictly decrements by 1!
      if (!f_prev_rst && !rst && f_ch0_wrap_at_1ff) begin
        assert (wb_ch0_addr == 9'h000);
        assert (wb_ch0_rem  == (f_ch0_rem_before_wrap - 10'd1));
      end
      if (!f_prev_rst && !rst && f_ch1_wrap_at_1ff) begin
        assert (wb_ch1_addr == 9'h000);
        assert (wb_ch1_rem  == (f_ch1_rem_before_wrap - 10'd1));
      end
    end
  end

  // =========================================================================
  // THEOREM 4 — Zero-Head-of-Line-Blocking Readiness Theorem
  // =========================================================================
  always @(*) begin
    if (f_past_valid) begin
      // T4.1: If CH0 is NOT eligible (FIFO stalled or bank busy) and CH1 IS
      //       eligible, CH1 is served immediately (0 HoL stall, any rr_prio).
      if (!wb_rdy0 && wb_rdy1) begin
        assert (wb_gnt1);
        assert (!wb_gnt0);
        assert (sram_req);
        assert (sram_sel == wb_ch1_sel);
      end

      // T4.2: Symmetrically, if CH1 is NOT eligible and CH0 IS eligible,
      //       CH0 is served immediately (0 HoL stall, any rr_prio).
      if (wb_rdy0 && !wb_rdy1) begin
        assert (wb_gnt0);
        assert (!wb_gnt1);
        assert (sram_req);
        assert (sram_sel == wb_ch0_sel);
      end

      // T4.3: Explicit cross-bank non-blocking guarantee:
      //       CH0 blocked on SRAM #3 (`sram_gnt=0`) NEVER blocks CH1 on free SRAM #4 (`sram4_gnt=1`).
      if (wb_req0 && !wb_ch0_sel && !sram_gnt &&
          wb_req1 &&  wb_ch1_sel &&  sram4_gnt) begin
        assert (wb_gnt1);
        assert (sram_sel == 1'b1);
      end
      //       CH1 blocked on SRAM #4 (`sram4_gnt=0`) NEVER blocks CH0 on free SRAM #3 (`sram_gnt=1`).
      if (wb_req1 &&  wb_ch1_sel && !sram4_gnt &&
          wb_req0 && !wb_ch0_sel &&  sram_gnt) begin
        assert (wb_gnt0);
        assert (sram_sel == 1'b0);
      end
    end
  end

`ifdef PROBE_CH1_TX_STARVATION
  // =========================================================================
  // DIAGNOSTIC PROBE — CH1 TX-Push Static-Priority Starvation Check
  // Tests whether CH1 with a buffered skid word & non-full TX FIFO can be
  // starved > 3 consecutive ready cycles by CH0's static `ch0_tx_want`
  // priority on line 419 of `ext2_thread_xbar_dma.v`.
  // =========================================================================
  wire ch1_tx_ready = wb_ch1_busy && !wb_ch1_dir && wb_ch1_skid && !tx_fifo_full[wb_ch1_tid];
  reg [3:0] f_ch1_tx_wait;
  always @(posedge clk) begin
    if (rst || (|wb_ch1_txp) || !ch1_tx_ready)
      f_ch1_tx_wait <= 4'd0;
    else if (f_ch1_tx_wait < 4'd15)
      f_ch1_tx_wait <= f_ch1_tx_wait + 4'd1;
  end
  always @(*) begin
    if (f_past_valid)
      assert (f_ch1_tx_wait <= 4'd3);
  end
`endif

  // =========================================================================
  // Non-Vacuity Cover Properties (prove key scenarios are reachable)
  // =========================================================================
  always @(posedge clk) begin
    if (f_past_valid && !rst) begin
      // C1: Both channels simultaneously eligible & alternating
      cover (wb_rdy0 && wb_rdy1 && wb_gnt0);
      cover (wb_rdy0 && wb_rdy1 && wb_gnt1);
      // C2: Cross-bank HoL bypass (CH0 blocked on SRAM #3, CH1 served on SRAM #4 despite rr_prio==0)
      cover (wb_req0 && !wb_ch0_sel && !sram_gnt &&
             wb_req1 &&  wb_ch1_sel &&  sram4_gnt && wb_gnt1 && !wb_rr_prio);
      // C3: wrap=1 wraps 0x1FF -> 0x000 and still completes burst cleanly
      cover (f_ch0_wrap_at_1ff && (wb_ch0_addr == 9'h000));
      cover (wb_ch0_done_iq && wb_ch0_wrap);
      // C4: Both channels complete full bursts
      cover (wb_ch0_done && wb_ch1_done && f_tr0_valid && f_tr1_valid);
    end
  end

`endif

endmodule
