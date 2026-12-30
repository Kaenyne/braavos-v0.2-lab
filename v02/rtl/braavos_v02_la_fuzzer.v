/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Hybrid — 60 MHz RLE Logic Analyzer & Deterministic Glitch Fuzzer
 *
 * Features:
 *   - Dedicated 512 x 16 IHP SRAM macro (#4: RM_IHPSG13_1P_512x16_c2_bm_bist)
 *   - Lossless 60 MHz RLE capture in two selectable modes:
 *       * 8-ch / 8-bit RLE: {run_len_m1[7:0],  sample[7:0]} (1..256 clks/word)
 *       * 4-ch / 12-bit RLE: {run_len_m1[11:0], sample[3:0]} (1..4096 clks/word)
 *   - Immediate, pin-pattern, or Pin-CLC/TCAM hardware trigger
 *   - Exact 24-bit captured cycle counter for 100% bit-exact verification
 *   - Deterministic Glitch Fuzzer: injects exact 1..255 cycle faults
 *     (FORCE_0, FORCE_1, INVERT, FORCE_Z) on any uio[7:0] pin on exact
 *     countdown, LA-trigger-relative offset, or 24-bit hardware timer match!
 */
`default_nettype none

module braavos_v02_la_fuzzer (
    input  wire        clk,
    input  wire        rst,

    // Live 60 MHz signals to observe & timestamp
    input  wire [7:0]  uio_obs,
    input  wire [5:0]  uo_obs,
    input  wire        clc_tcam_event,
    input  wire [23:0] timer_i,

    // Pin outputs from Pin Front-End -> final top-level pins (with Glitch Fuzzer layer)
    input  wire [7:0]  fe_uio_out,
    input  wire [7:0]  fe_uio_oe,
    output wire [7:0]  top_uio_out,
    output wire [7:0]  top_uio_oe,

    // CSR bus (9-bit offset from 0x8000, handles 0x100..0x10F)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit,

    // Host SRAM #4 R/W port (0x6000..0x61FF, registered 1 cycle upstream)
    input  wire        host_la_en,
    input  wire        host_la_we,
    input  wire [8:0]  host_la_addr,
    input  wire [15:0] host_la_din,
    output wire [15:0] la_sram_dout,

    // Ext 2 Autonomous DMA SRAM #4 port (1-cycle synchronous read latency)
    input  wire        dma_la_en,
    input  wire        dma_la_we,
    input  wire [8:0]  dma_la_addr,
    input  wire [15:0] dma_la_din,
    output wire        dma_la_gnt
);

`define V02_DEFS_SCOPED
`define V02_DEFS_LA
`include "braavos_v02_defs.vh"
`undef V02_DEFS_LA
`undef V02_DEFS_SCOPED

  // =========================================================================
  // Logic Analyzer Configuration & State
  // =========================================================================
  reg        la_mode_4ch;
  reg        la_trig_en;
  reg        la_trig_clc;
  reg        la_src_uo;
  reg        la_wrap;
  reg [7:0]  la_trig_val;
  reg [7:0]  la_trig_mask;

  reg        la_armed;
  reg        la_running;
  reg        la_full;
  reg        la_done;
  reg        la_wrapped;
  reg [9:0]  la_wptr;         // 0..512 words written (0..511 in wrap mode)
  reg [23:0] la_total_cyc;

  reg        has_cur;
  reg [7:0]  cur_samp;
  reg [11:0] cur_cnt;

  // Registered SRAM #4 write port from LA
  reg        la_wr_en;
  reg [8:0]  la_wr_addr;
  reg [15:0] la_wr_din;

  // Select 8-bit sample source
  wire [7:0] raw_samp = la_src_uo ? {uo_obs[3:0], uio_obs[3:0]} : uio_obs;
  wire [7:0] s_now    = la_mode_4ch ? {4'd0, raw_samp[3:0]} : raw_samp;
  wire [11:0] max_cnt = la_mode_4ch ? 12'hFFF : 12'h0FF;

  wire [15:0] cur_rle_word = la_mode_4ch ? {cur_cnt[11:0], cur_samp[3:0]}
                                         : {cur_cnt[7:0],  cur_samp[7:0]};

  // Trigger evaluation
  wire pat_match  = ((raw_samp ^ la_trig_val) & la_trig_mask) == 8'd0;
  wire trig_fire  = la_armed && (
                        !la_trig_en ||
                        (la_trig_clc ? clc_tcam_event : pat_match)
                    );

  // =========================================================================
  // Dedicated 512 x 16 IHP SRAM Macro (#4) — Priority: LA > Host/BE > DMA
  // =========================================================================
  assign dma_la_gnt = ~(la_wr_en | host_la_en);

  wire        sram_men  = la_wr_en | host_la_en | dma_la_en;
  wire        sram_wen  = la_wr_en ? 1'b1 : (host_la_en ? host_la_we : dma_la_we);
  wire [8:0]  sram_addr = la_wr_en ? la_wr_addr : (host_la_en ? host_la_addr : dma_la_addr);
  wire [15:0] sram_din  = la_wr_en ? la_wr_din  : (host_la_en ? host_la_din  : dma_la_din);

  RM_IHPSG13_1P_512x16_c2_bm_bist u_la_sram (
      .A_CLK      (clk),
      .A_MEN      (sram_men),
      .A_WEN      (sram_wen),
      .A_REN      (~sram_wen),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (la_sram_dout),
      .A_BM       (16'hFFFF),
      .A_BIST_CLK (1'b0), .A_BIST_EN (1'b0), .A_BIST_MEN(1'b0),
      .A_BIST_WEN (1'b0), .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (16'd0),.A_BIST_BM (16'd0)
  );

  // =========================================================================
  // Deterministic Glitch Fuzzer
  // =========================================================================
  reg        fuzz_use_tmr;
  reg        fuzz_from_la;
  reg [2:0]  fuzz_pin;
  reg [1:0]  fuzz_op;
  reg [7:0]  fuzz_width;
  reg [23:0] fuzz_dly;

  reg        fuzz_armed;
  reg        fuzz_counting;
  reg        fuzz_active;
  reg        fuzz_fired;
  reg [23:0] fuzz_cnt;
  reg [7:0]  fuzz_rem;

  // Apply Glitch Fuzzer override layer on top of Pin Front-End outputs
  reg [7:0]  out_mux, oe_mux;
  always @* begin
    out_mux = fe_uio_out;
    oe_mux  = fe_uio_oe;
    if (fuzz_active) begin
      case (fuzz_op)
        FUZZ_FORCE_0: begin out_mux[fuzz_pin] = 1'b0;                oe_mux[fuzz_pin] = 1'b1; end
        FUZZ_FORCE_1: begin out_mux[fuzz_pin] = 1'b1;                oe_mux[fuzz_pin] = 1'b1; end
        FUZZ_INVERT:  begin out_mux[fuzz_pin] = ~fe_uio_out[fuzz_pin]; oe_mux[fuzz_pin] = 1'b1; end
        FUZZ_FORCE_Z: begin                                          oe_mux[fuzz_pin] = 1'b0; end
      endcase
    end
  end

  assign top_uio_out = out_mux;
  assign top_uio_oe  = oe_mux;

  // =========================================================================
  // CSR Read Mux
  // =========================================================================
  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;
    case (ca)
      CSR_LA_CTRL: begin
        csr_hit   = 1'b1;
        csr_rdata = {9'd0, la_wrap, la_src_uo, la_trig_clc, la_trig_en, la_mode_4ch, 2'd0};
      end
      CSR_LA_STAT: begin
        csr_hit   = 1'b1;
        csr_rdata = {la_wrapped, 1'b0, la_done, la_full, la_running, la_armed, la_wptr};
      end
      CSR_LA_TRIG: begin
        csr_hit   = 1'b1;
        csr_rdata = {la_trig_mask, la_trig_val};
      end
      CSR_LA_CYC_LO: begin
        csr_hit   = 1'b1;
        csr_rdata = la_total_cyc[15:0];
      end
      CSR_LA_CYC_HI: begin
        csr_hit   = 1'b1;
        csr_rdata = {8'd0, la_total_cyc[23:16]};
      end
      CSR_FUZZ_CTRL: begin
        csr_hit   = 1'b1;
        csr_rdata = {fuzz_width, fuzz_op, fuzz_pin, fuzz_from_la, fuzz_use_tmr, fuzz_armed};
      end
      CSR_FUZZ_DLY_LO: begin
        csr_hit   = 1'b1;
        csr_rdata = fuzz_dly[15:0];
      end
      CSR_FUZZ_DLY_HI: begin
        csr_hit   = 1'b1;
        csr_rdata = {5'd0, fuzz_fired, fuzz_active, fuzz_armed, fuzz_dly[23:16]};
      end
      default: ;
    endcase
  end

  // =========================================================================
  // Sequential Logic (60 MHz RLE Engine + Glitch Fuzzer + CSR Writes)
  // =========================================================================
  wire stop_cmd = csr_we && (ca == CSR_LA_CTRL) && csr_wdata[1];
  wire arm_cmd  = csr_we && (ca == CSR_LA_CTRL) && csr_wdata[0];

  always @(posedge clk) begin
    if (rst) begin
      la_mode_4ch  <= 1'b0; la_trig_en <= 1'b0; la_trig_clc <= 1'b0;
      la_src_uo    <= 1'b0; la_wrap    <= 1'b0;
      la_trig_val  <= 8'd0; la_trig_mask <= 8'd0;
      la_armed     <= 1'b0; la_running <= 1'b0; la_full <= 1'b0; la_done <= 1'b0; la_wrapped <= 1'b0;
      la_wptr      <= 10'd0;
      la_total_cyc <= 24'd0;
      has_cur      <= 1'b0;
      cur_samp     <= 8'd0;
      cur_cnt      <= 12'd0;
      la_wr_en     <= 1'b0; la_wr_addr <= 9'd0; la_wr_din <= 16'd0;

      fuzz_use_tmr  <= 1'b0; fuzz_from_la <= 1'b0;
      fuzz_pin      <= 3'd0; fuzz_op      <= 2'd0; fuzz_width <= 8'd1;
      fuzz_dly      <= 24'd0;
      fuzz_armed    <= 1'b0; fuzz_counting <= 1'b0;
      fuzz_active   <= 1'b0; fuzz_fired    <= 1'b0;
      fuzz_cnt      <= 24'd0; fuzz_rem     <= 8'd0;
    end else begin
      la_wr_en <= 1'b0;

      // ---------------------------------------------------------------------
      // RLE Logic Analyzer Capture Engine
      // ---------------------------------------------------------------------
      if (stop_cmd) begin
        // Flush open RLE run if running
        if (la_running && has_cur && (!la_full || la_wrap)) begin
          la_wr_en   <= 1'b1;
          la_wr_addr <= la_wptr[8:0];
          la_wr_din  <= cur_rle_word;
          if (la_wrap) begin
            la_wptr <= {1'b0, la_wptr[8:0] + 9'd1};
            if (la_wptr[8:0] == 9'd511)
              la_wrapped <= 1'b1;
          end else if (la_wptr < 10'd512) begin
            la_wptr <= la_wptr + 10'd1;
            if (la_wptr == 10'd511)
              la_full <= 1'b1;
          end
        end
        la_armed   <= 1'b0;
        la_running <= 1'b0;
        has_cur    <= 1'b0;
        la_done    <= 1'b1;
      end else if (arm_cmd) begin
        la_mode_4ch  <= csr_wdata[2];
        la_trig_en   <= csr_wdata[3];
        la_trig_clc  <= csr_wdata[4];
        la_src_uo    <= csr_wdata[5];
        la_wrap      <= csr_wdata[6];
        la_armed     <= 1'b1;
        la_running   <= 1'b0;
        la_full      <= 1'b0;
        la_done      <= 1'b0;
        la_wrapped   <= 1'b0;
        la_wptr      <= 10'd0;
        la_total_cyc <= 24'd0;
        has_cur      <= 1'b0;
        cur_cnt      <= 12'd0;
      end else begin
        if (trig_fire) begin
          la_armed     <= 1'b0;
          la_running   <= 1'b1;
          // Capture the triggering cycle as cycle 0!
          has_cur      <= 1'b1;
          cur_samp     <= s_now;
          cur_cnt      <= 12'd0;
          la_total_cyc <= 24'd1;
        end else if (la_running) begin
          la_total_cyc <= la_total_cyc + 24'd1;
          if (!has_cur) begin
            has_cur  <= 1'b1;
            cur_samp <= s_now;
            cur_cnt  <= 12'd0;
          end else if ((s_now == cur_samp) && (cur_cnt != max_cnt)) begin
            cur_cnt  <= cur_cnt + 12'd1;
          end else begin
            // Emit completed run to SRAM #4
            la_wr_en   <= 1'b1;
            la_wr_addr <= la_wptr[8:0];
            la_wr_din  <= cur_rle_word;
            if (la_wptr == 10'd511 && !la_wrap) begin
              la_wptr    <= 10'd512;
              la_full    <= 1'b1;
              la_done    <= 1'b1;
              la_running <= 1'b0;
              has_cur    <= 1'b0;
              // Note: the new sample s_now starts no new run because SRAM is full,
              // so keep total_cyc exact to emitted words!
              la_total_cyc <= la_total_cyc;
            end else begin
              la_wptr  <= la_wrap ? {1'b0, la_wptr[8:0] + 9'd1} : (la_wptr + 10'd1);
              if (la_wrap && (la_wptr[8:0] == 9'd511))
                la_wrapped <= 1'b1;
              cur_samp <= s_now;
              cur_cnt  <= 12'd0;
            end
          end
        end
      end

      // ---------------------------------------------------------------------
      // Deterministic Glitch Fuzzer State Machine
      // ---------------------------------------------------------------------
      if (fuzz_active) begin
        if (fuzz_rem == 8'd0)
          fuzz_active <= 1'b0;
        else
          fuzz_rem <= fuzz_rem - 8'd1;
      end else if (fuzz_armed) begin
        if (fuzz_use_tmr) begin
          if (timer_i == fuzz_dly) begin
            fuzz_active <= 1'b1;
            fuzz_rem    <= (fuzz_width == 8'd0) ? 8'd0 : (fuzz_width - 8'd1);
            fuzz_armed  <= 1'b0;
            fuzz_fired  <= 1'b1;
          end
        end else begin
          if (!fuzz_counting) begin
            if (!fuzz_from_la || trig_fire) begin
              if (fuzz_dly == 24'd0) begin
                fuzz_active <= 1'b1;
                fuzz_rem    <= (fuzz_width == 8'd0) ? 8'd0 : (fuzz_width - 8'd1);
                fuzz_armed  <= 1'b0;
                fuzz_fired  <= 1'b1;
              end else begin
                fuzz_counting <= 1'b1;
                fuzz_cnt      <= fuzz_dly - 24'd1;
              end
            end
          end else begin
            if (fuzz_cnt == 24'd0) begin
              fuzz_active   <= 1'b1;
              fuzz_rem      <= (fuzz_width == 8'd0) ? 8'd0 : (fuzz_width - 8'd1);
              fuzz_armed    <= 1'b0;
              fuzz_counting <= 1'b0;
              fuzz_fired    <= 1'b1;
            end else begin
              fuzz_cnt <= fuzz_cnt - 24'd1;
            end
          end
        end
      end

      // ---------------------------------------------------------------------
      // Other CSR Writes
      // ---------------------------------------------------------------------
      if (csr_we) begin
        case (ca)
          CSR_LA_CTRL: begin
            if (!csr_wdata[0] && !csr_wdata[1]) begin
              la_mode_4ch <= csr_wdata[2];
              la_trig_en  <= csr_wdata[3];
              la_trig_clc <= csr_wdata[4];
              la_src_uo   <= csr_wdata[5];
              la_wrap     <= csr_wdata[6];
            end
          end
          CSR_LA_TRIG: begin
            la_trig_val  <= csr_wdata[7:0];
            la_trig_mask <= csr_wdata[15:8];
          end
          CSR_FUZZ_CTRL: begin
            fuzz_use_tmr  <= csr_wdata[1];
            fuzz_from_la  <= csr_wdata[2];
            fuzz_pin      <= csr_wdata[5:3];
            fuzz_op       <= csr_wdata[7:6];
            fuzz_width    <= csr_wdata[15:8];
            fuzz_armed    <= csr_wdata[0];
            fuzz_counting <= 1'b0;
            fuzz_active   <= 1'b0;
            if (csr_wdata[0]) fuzz_fired <= 1'b0;
          end
          CSR_FUZZ_DLY_LO: fuzz_dly[15:0]  <= csr_wdata;
          CSR_FUZZ_DLY_HI: fuzz_dly[23:16] <= csr_wdata[7:0];
          default: ;
        endcase
      end
    end
  end

  wire _unused_la = &{uo_obs[5:4], 1'b0};

endmodule
