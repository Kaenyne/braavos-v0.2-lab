`default_nettype none
`timescale 1ns / 1ps

/*
 * Universal Command-Driven Full-Chip Hostile Stress Testbench
 * Targets tt_um_lucasew0_braavos_v02 (v0.4-exp) + behavioral IHP SRAM macros.
 *
 * Continuous every-cycle hardware monitors (after reset):
 *   - X/Z leak detector on uo_out, uio_out, uio_oe
 *   - Open-drain safety invariant !(uio_oe[k] & uio_out[k]) on configured od_mask pins
 *   - Exact cycle-by-cycle IRQ pulse counters (ch0_done_irq, ch1_done_irq, dma_done_irq,
 *     t_irq[3:0] rises, host_irq rises, clc_fire[3:0], tcam_hit_pulse[5:0], be_halted)
 *   - Exact same-cycle C12 W1C collision detectors
 *   - Exact TX FIFO pop & RX FIFO push word capture for all 4 threads
 *   - 2 independent fractional-rate NRZ/Manchester pin streamers + 4 scheduled pin pulse injectors
 */
module tb_hostile_wholechip;

  localparam integer SCK  = 7;
  localparam integer CSN  = 6;
  localparam integer MOSI = 5;
  localparam integer MISO = 7;

  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;

  // External pin model: static + streamers + pulse injectors + optional loopback
  reg  [7:0] static_ext_oe;
  reg  [7:0] static_ext_val;
  reg  [7:0] static_ext_low;

  reg  [7:0] loop_en;
  reg  [2:0] loop_src [0:7];

  // 2 autonomous bit streamers (NRZ or IEEE 802.3 Manchester, fractional period_x16)
  reg        st_active [0:1];
  reg  [2:0] st_pin    [0:1];
  reg        st_manch  [0:1];
  reg        st_idle   [0:1];
  reg [15:0] st_per16  [0:1]; // clks per full bit * 16 (or per half-bit * 16 in Manchester)
  reg [15:0] st_acc    [0:1];
  reg [15:0] st_nbits  [0:1];
  reg [15:0] st_bidx   [0:1];
  reg        st_half   [0:1]; // 0 = first half, 1 = second half (Manchester)
  reg [15:0] st_delay  [0:1];
  reg        st_bits0  [0:1023];
  reg        st_bits1  [0:1023];
  reg  [7:0] st_oe;
  reg  [7:0] st_val;

  // 4 autonomous scheduled pulse injectors
  reg        pl_active [0:3];
  reg  [2:0] pl_pin    [0:3];
  reg        pl_val    [0:3];
  reg [31:0] pl_start  [0:3];
  reg [15:0] pl_width  [0:3];
  reg [15:0] pl_period [0:3];
  reg [15:0] pl_rem    [0:3];
  reg [15:0] pl_cnt    [0:3];
  reg        pl_in_p   [0:3];
  reg  [7:0] pl_oe;
  reg  [7:0] pl_val_vec;

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  wire [7:0] eff_ext_oe  = static_ext_oe | st_oe | pl_oe;
  wire [7:0] eff_ext_val = (pl_oe & pl_val_vec) |
                           (~pl_oe & st_oe & st_val) |
                           (~pl_oe & ~st_oe & static_ext_val);
  wire [7:0] chip_drv    = (uio_oe & uio_out) | ~uio_oe;
  wire [7:0] ext_drv     = (eff_ext_oe & eff_ext_val) | (~eff_ext_oe & ~static_ext_low);

  reg  [7:0] uio_in_r;
  integer lp_i;
  always @* begin
    for (lp_i = 0; lp_i < 8; lp_i = lp_i + 1) begin
      if (loop_en[lp_i])
        uio_in_r[lp_i] = chip_drv[loop_src[lp_i]];
      else
        uio_in_r[lp_i] = chip_drv[lp_i] & ext_drv[lp_i];
    end
  end
  wire [7:0] uio_in = uio_in_r;

  tt_um_lucasew0_braavos_v02 dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  initial clk = 1'b0;
  always #8 clk = ~clk;

  // =========================================================================
  // Continuous Hardware Monitors
  // =========================================================================
  reg [63:0] total_cyc;
  reg [63:0] phase_cyc;
  reg        mon_armed;
  reg  [7:0] od_mask;
  reg [31:0] xz_violations;
  reg [31:0] od_violations;

  reg [31:0] ch0_irq_cnt;
  reg [31:0] ch1_irq_cnt;
  reg [31:0] dma_irq_cnt;
  reg [31:0] be_halt_cnt;
  reg [31:0] t_irq_rise_cnt [0:3];
  reg [31:0] host_irq_rise_cnt;
  reg [31:0] clc_fire_cnt [0:3];
  reg [31:0] tcam_hit_cnt;
  reg  [3:0] prev_t_irq;
  reg        prev_host_irq;

  // Exact same-cycle C12 collision counters
  reg [31:0] col_tirq_cnt;
  reg [31:0] col_ttrap_cnt;
  reg [31:0] col_hirq_cnt;
  reg [31:0] col_clc_cnt;
  reg [31:0] col_xbar_cnt;
  reg [31:0] col_tcam_cnt;
  reg [31:0] col_dma_dual_cnt;
  reg [31:0] col_be_dma_sram3_cnt;
  reg [31:0] col_host_be_cnt;

  // Per-thread TX pop & RX push word capture
  reg  [3:0] mon_tx_mask;
  reg  [3:0] mon_rx_mask;
  reg [15:0] tx_log0 [0:255]; reg [15:0] tx_cnt0;
  reg [15:0] tx_log1 [0:255]; reg [15:0] tx_cnt1;
  reg [15:0] tx_log2 [0:255]; reg [15:0] tx_cnt2;
  reg [15:0] tx_log3 [0:255]; reg [15:0] tx_cnt3;
  reg [15:0] rx_log0 [0:255]; reg [15:0] rx_cnt0;
  reg [15:0] rx_log1 [0:255]; reg [15:0] rx_cnt1;
  reg [15:0] rx_log2 [0:255]; reg [15:0] rx_cnt2;
  reg [15:0] rx_log3 [0:255]; reg [15:0] rx_cnt3;

  // Wire waveform transition counter for sanity
  reg [31:0] uio_toggles [0:7];
  reg  [7:0] prev_uio_in;

  wire w_ch0_irq  = dut.u_ext2.ch0_done_irq;
  wire w_ch1_irq  = dut.u_ext2.ch1_done_irq;
  wire w_dma_irq  = dut.dma_done_irq;
  wire w_be_halt  = dut.be_halted;
  wire [3:0] w_t_irq = dut.t_irq;
  wire w_host_irq = dut.host_irq;
  wire [3:0] w_clc_fire = dut.clc_fire;
  wire [5:0] w_tcam_hit = dut.tcam_hit_pulse;

  integer mi;
  always @(posedge clk) begin
    total_cyc <= total_cyc + 64'd1;
    phase_cyc <= phase_cyc + 64'd1;

    if (mon_armed && !dut.rst) begin
      // 1. X/Z leak check on ALL external outputs
      if ((^uo_out === 1'bx) || (^uio_out === 1'bx) || (^uio_oe === 1'bx)) begin
        xz_violations <= xz_violations + 32'd1;
        if (xz_violations < 32'd10)
          $display("XZ_VIOLATION cyc=%0d uo=%b uio_out=%b uio_oe=%b", total_cyc, uo_out, uio_out, uio_oe);
      end

      // 2. Open-drain safety check: !(uio_oe[k] & uio_out[k]) for od_mask[k]==1
      if (((uio_oe & uio_out) & od_mask) != 8'd0) begin
        od_violations <= od_violations + 32'd1;
        if (od_violations < 32'd10)
          $display("OD_VIOLATION cyc=%0d mask=%02h uio_oe=%02h uio_out=%02h", total_cyc, od_mask, uio_oe, uio_out);
      end

      // 3. IRQ & Event counters
      if (w_ch0_irq) ch0_irq_cnt <= ch0_irq_cnt + 32'd1;
      if (w_ch1_irq) ch1_irq_cnt <= ch1_irq_cnt + 32'd1;
      if (w_dma_irq) dma_irq_cnt <= dma_irq_cnt + 32'd1;
      if (w_be_halt) be_halt_cnt <= be_halt_cnt + 32'd1;
      if (w_ch0_irq && w_ch1_irq) col_dma_dual_cnt <= col_dma_dual_cnt + 32'd1;

      for (mi = 0; mi < 4; mi = mi + 1) begin
        if (w_t_irq[mi] && !prev_t_irq[mi]) t_irq_rise_cnt[mi] <= t_irq_rise_cnt[mi] + 32'd1;
        if (w_clc_fire[mi]) clc_fire_cnt[mi] <= clc_fire_cnt[mi] + 32'd1;
      end
      if (w_host_irq && !prev_host_irq) host_irq_rise_cnt <= host_irq_rise_cnt + 32'd1;
      if (|w_tcam_hit) tcam_hit_cnt <= tcam_hit_cnt + 32'd1;

      prev_t_irq    <= w_t_irq;
      prev_host_irq <= w_host_irq;

      // 4. Exact same-cycle collision detectors
      if (dut.csr_we && dut.tcsr_sel && (dut.ca[4:0] == 5'h00) && dut.b_wdata[6] &&
          dut.u_core.ex_set_irq && (dut.u_core.ex_tid == dut.ca[6:5]))
        col_tirq_cnt <= col_tirq_cnt + 32'd1;

      if (dut.csr_we && dut.tcsr_sel && (dut.ca[4:0] == 5'h00) && dut.b_wdata[7] &&
          dut.u_core.trap_req[dut.ca[6:5]])
        col_ttrap_cnt <= col_ttrap_cnt + 32'd1;

      if (dut.csr_we && (dut.ca == 9'h0B2) && !dut.b_wdata[0] && dut.core_host_irq_pulse)
        col_hirq_cnt <= col_hirq_cnt + 32'd1;

      if (dut.csr_we && (dut.ca == 9'h0CF) && (|(dut.b_wdata[7:4])) && (|dut.u_pin_fe.clc_fire_now))
        col_clc_cnt <= col_clc_cnt + 32'd1;

      if (dut.csr_we && (dut.ca == 9'h122) && (|(dut.b_wdata[3:0])) && (|dut.u_ext2.xbar_hit))
        col_xbar_cnt <= col_xbar_cnt + 32'd1;

      if (dut.csr_we && (dut.ca == 9'h0E8) && dut.b_wdata[5] && dut.u_pin_fe.tcam_win)
        col_tcam_cnt <= col_tcam_cnt + 32'd1;

      if (dut.be_sram_men && ((dut.u_ext2.ch0_sram_req && !dut.u_ext2.ch0_sram_sel) ||
                              (dut.u_ext2.ch1_sram_req && !dut.u_ext2.ch1_sram_sel)))
        col_be_dma_sram3_cnt <= col_be_dma_sram3_cnt + 32'd1;

      if (dut.h_req && dut.be_req)
        col_host_be_cnt <= col_host_be_cnt + 32'd1;

      // 5. TX FIFO pop & RX FIFO push capture
      if (mon_tx_mask[0] && dut.u_core.txf_pop[0] && !dut.u_core.txf_empty[0] && tx_cnt0 < 16'd256) begin
        tx_log0[tx_cnt0] <= dut.u_core.g_fifo[0].u_txf.rdata;
        tx_cnt0 <= tx_cnt0 + 16'd1;
      end
      if (mon_tx_mask[1] && dut.u_core.txf_pop[1] && !dut.u_core.txf_empty[1] && tx_cnt1 < 16'd256) begin
        tx_log1[tx_cnt1] <= dut.u_core.g_fifo[1].u_txf.rdata;
        tx_cnt1 <= tx_cnt1 + 16'd1;
      end
      if (mon_tx_mask[2] && dut.u_core.txf_pop[2] && !dut.u_core.txf_empty[2] && tx_cnt2 < 16'd256) begin
        tx_log2[tx_cnt2] <= dut.u_core.g_fifo[2].u_txf.rdata;
        tx_cnt2 <= tx_cnt2 + 16'd1;
      end
      if (mon_tx_mask[3] && dut.u_core.txf_pop[3] && !dut.u_core.txf_empty[3] && tx_cnt3 < 16'd256) begin
        tx_log3[tx_cnt3] <= dut.u_core.g_fifo[3].u_txf.rdata;
        tx_cnt3 <= tx_cnt3 + 16'd1;
      end

      if (mon_rx_mask[0] && dut.u_core.rxf_push[0] && rx_cnt0 < 16'd256) begin
        rx_log0[rx_cnt0] <= dut.u_core.rxf_wdata;
        rx_cnt0 <= rx_cnt0 + 16'd1;
      end
      if (mon_rx_mask[1] && dut.u_core.rxf_push[1] && rx_cnt1 < 16'd256) begin
        rx_log1[rx_cnt1] <= dut.u_core.rxf_wdata;
        rx_cnt1 <= rx_cnt1 + 16'd1;
      end
      if (mon_rx_mask[2] && dut.u_core.rxf_push[2] && rx_cnt2 < 16'd256) begin
        rx_log2[rx_cnt2] <= dut.u_core.rxf_wdata;
        rx_cnt2 <= rx_cnt2 + 16'd1;
      end
      if (mon_rx_mask[3] && dut.u_core.rxf_push[3] && rx_cnt3 < 16'd256) begin
        rx_log3[rx_cnt3] <= dut.u_core.rxf_wdata;
        rx_cnt3 <= rx_cnt3 + 16'd1;
      end

      for (mi = 0; mi < 8; mi = mi + 1) begin
        if (uio_in[mi] !== prev_uio_in[mi]) uio_toggles[mi] <= uio_toggles[mi] + 32'd1;
      end
      prev_uio_in <= uio_in;
    end else begin
      prev_t_irq    <= 4'd0;
      prev_host_irq <= 1'b0;
      prev_uio_in   <= uio_in;
    end
  end

  // =========================================================================
  // Autonomous Parallel Bit Streamers (2 channels) & Pulse Injectors (4 channels)
  // =========================================================================
  integer si, pi;
  reg cur_bit_s;
  reg out_lvl_s;
  always @(posedge clk) begin
    st_oe  <= 8'd0;
    st_val <= 8'd0;
    for (si = 0; si < 2; si = si + 1) begin
      if (st_active[si]) begin
        st_oe[st_pin[si]] <= 1'b1;
        if (st_delay[si] != 16'd0) begin
          st_delay[si]       <= st_delay[si] - 16'd1;
          st_val[st_pin[si]] <= st_idle[si];
        end else if (st_bidx[si] < st_nbits[si]) begin
          cur_bit_s = (si == 0) ? st_bits0[st_bidx[si]] : st_bits1[st_bidx[si]];
          if (st_manch[si]) begin
            // IEEE 802.3 Manchester: bit 0 = 1->0 (first half 1, second half 0); bit 1 = 0->1 (first half 0, second half 1)
            out_lvl_s = st_half[si] ? cur_bit_s : ~cur_bit_s;
          end else begin
            out_lvl_s = cur_bit_s;
          end
          st_val[st_pin[si]] <= out_lvl_s;
          if (st_acc[si] + 16'd16 >= st_per16[si]) begin
            st_acc[si] <= st_acc[si] + 16'd16 - st_per16[si];
            if (st_manch[si]) begin
              if (!st_half[si]) begin
                st_half[si] <= 1'b1;
              end else begin
                st_half[si] <= 1'b0;
                st_bidx[si] <= st_bidx[si] + 16'd1;
              end
            end else begin
              st_bidx[si] <= st_bidx[si] + 16'd1;
            end
          end else begin
            st_acc[si] <= st_acc[si] + 16'd16;
          end
        end else begin
          st_val[st_pin[si]] <= st_idle[si];
          st_active[si]      <= 1'b0;
        end
      end
    end

    pl_oe      <= 8'd0;
    pl_val_vec <= 8'd0;
    for (pi = 0; pi < 4; pi = pi + 1) begin
      if (pl_active[pi]) begin
        if (pl_start[pi] != 32'd0) begin
          pl_start[pi] <= pl_start[pi] - 32'd1;
        end else if (pl_rem[pi] != 16'd0) begin
          if (pl_in_p[pi]) begin
            pl_oe[pl_pin[pi]]      <= 1'b1;
            pl_val_vec[pl_pin[pi]] <= pl_val[pi];
            if (pl_cnt[pi] <= 16'd1) begin
              pl_in_p[pi] <= 1'b0;
              pl_rem[pi]  <= pl_rem[pi] - 16'd1;
              if (pl_period[pi] > pl_width[pi])
                pl_cnt[pi] <= pl_period[pi] - pl_width[pi];
              else
                pl_cnt[pi] <= 16'd1;
            end else begin
              pl_cnt[pi] <= pl_cnt[pi] - 16'd1;
            end
          end else begin
            if (pl_cnt[pi] <= 16'd1) begin
              pl_in_p[pi] <= 1'b1;
              pl_cnt[pi]  <= pl_width[pi];
            end else begin
              pl_cnt[pi] <= pl_cnt[pi] - 16'd1;
            end
          end
        end else begin
          pl_active[pi] <= 1'b0;
        end
      end
    end
  end

  // =========================================================================
  // Host SPI Tasks (real bit-banged mode 0 through ui_in[7:5] and uo_out[7])
  // =========================================================================
  integer spi_wr_half;
  integer spi_rd_half;

  task automatic step_clks(input integer n);
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) @(posedge clk);
    end
  endtask

  task automatic spi_byte(input [7:0] tx_b, input integer half, output [7:0] rx_b);
    integer bi;
    reg [7:0] rx;
    begin
      rx = 8'd0;
      for (bi = 7; bi >= 0; bi = bi - 1) begin
        ui_in[MOSI] <= tx_b[bi];
        step_clks(half);
        rx = {rx[6:0], uo_out[MISO]};
        ui_in[SCK] <= 1'b1;
        step_clks(half);
        ui_in[SCK] <= 1'b0;
      end
      rx_b = rx;
    end
  endtask

  task automatic spi_write_one(input [15:0] addr, input [15:0] val);
    reg [7:0] dummy;
    begin
      ui_in[CSN] <= 1'b0;
      step_clks(spi_wr_half);
      spi_byte(8'h02, spi_wr_half, dummy);
      spi_byte(addr[15:8], spi_wr_half, dummy);
      spi_byte(addr[7:0], spi_wr_half, dummy);
      spi_byte(val[15:8], spi_wr_half, dummy);
      spi_byte(val[7:0], spi_wr_half, dummy);
      step_clks(spi_wr_half);
      ui_in[CSN] <= 1'b1;
      step_clks(spi_wr_half);
    end
  endtask

  task automatic spi_write_abort(input [15:0] addr, input [15:0] val, input integer nbits);
    reg [39:0] frame;
    integer bi;
    begin
      frame = {8'h02, addr, val};
      ui_in[CSN] <= 1'b0;
      step_clks(spi_wr_half);
      for (bi = 39; bi >= 40 - nbits && bi >= 0; bi = bi - 1) begin
        ui_in[MOSI] <= frame[bi];
        step_clks(spi_wr_half);
        ui_in[SCK] <= 1'b1;
        step_clks(spi_wr_half);
        ui_in[SCK] <= 1'b0;
      end
      ui_in[CSN] <= 1'b1;
      step_clks(spi_wr_half * 2);
    end
  endtask

  task automatic spi_read_one(input [15:0] addr, output [15:0] val);
    reg [7:0] dummy, hi_b, lo_b;
    begin
      ui_in[CSN] <= 1'b0;
      step_clks(spi_rd_half);
      spi_byte(8'h03, spi_rd_half, dummy);
      spi_byte(addr[15:8], spi_rd_half, dummy);
      spi_byte(addr[7:0], spi_rd_half, dummy);
      spi_byte(8'h00, spi_rd_half, dummy);
      spi_byte(8'h00, spi_rd_half, hi_b);
      spi_byte(8'h00, spi_rd_half, lo_b);
      step_clks(spi_rd_half);
      ui_in[CSN] <= 1'b1;
      step_clks(spi_rd_half);
      val = {hi_b, lo_b};
    end
  endtask

  // =========================================================================
  // Command File Interpreter
  // =========================================================================
  integer fd, rc, op;
  reg [1023:0] cmd_path;
  integer a0, a1, a2, a3, a4, a5, a6, a7, a8;
  reg [31:0] h0, h1, h2, h3;
  reg [15:0] rval;
  reg [7:0]  dum_b, hi_r, lo_r;
  integer ki, waited, done_f;
  reg        cond_ok;

  task automatic clear_stats;
    integer ci;
    begin
      phase_cyc         = 64'd0;
      ch0_irq_cnt       = 32'd0;
      ch1_irq_cnt       = 32'd0;
      dma_irq_cnt       = 32'd0;
      be_halt_cnt       = 32'd0;
      host_irq_rise_cnt = 32'd0;
      tcam_hit_cnt      = 32'd0;
      col_tirq_cnt      = 32'd0;
      col_ttrap_cnt     = 32'd0;
      col_hirq_cnt      = 32'd0;
      col_clc_cnt       = 32'd0;
      col_xbar_cnt      = 32'd0;
      col_tcam_cnt      = 32'd0;
      col_dma_dual_cnt  = 32'd0;
      col_be_dma_sram3_cnt = 32'd0;
      col_host_be_cnt   = 32'd0;
      tx_cnt0 = 16'd0; tx_cnt1 = 16'd0; tx_cnt2 = 16'd0; tx_cnt3 = 16'd0;
      rx_cnt0 = 16'd0; rx_cnt1 = 16'd0; rx_cnt2 = 16'd0; rx_cnt3 = 16'd0;
      for (ci = 0; ci < 4; ci = ci + 1) begin
        t_irq_rise_cnt[ci] = 32'd0;
        clc_fire_cnt[ci]   = 32'd0;
      end
      for (ci = 0; ci < 8; ci = ci + 1) uio_toggles[ci] = 32'd0;
    end
  endtask

  initial begin
    ena            = 1'b1;
    rst_n          = 1'b0;
    ui_in          = 8'h40; // CSN=1
    static_ext_oe  = 8'd0;
    static_ext_val = 8'd0;
    static_ext_low = 8'd0;
    loop_en        = 8'd0;
    for (ki = 0; ki < 8; ki = ki + 1) loop_src[ki] = ki[2:0];
    st_active[0] = 1'b0; st_active[1] = 1'b0;
    st_oe = 8'd0; st_val = 8'd0;
    for (ki = 0; ki < 4; ki = ki + 1) pl_active[ki] = 1'b0;
    pl_oe = 8'd0; pl_val_vec = 8'd0;

    spi_wr_half    = 2;
    spi_rd_half    = 4;
    total_cyc      = 64'd0;
    phase_cyc      = 64'd0;
    mon_armed      = 1'b0;
    od_mask        = 8'd0;
    xz_violations  = 32'd0;
    od_violations  = 32'd0;
    mon_tx_mask    = 4'd0;
    mon_rx_mask    = 4'd0;
    clear_stats();

    // Power-up SRAM initialization (time 0 ONLY; retained across rst_n like physical silicon)
    for (ki = 0; ki < 512; ki = ki + 1) begin
      dut.u_be_sram.i_SRAM_1P_behavioral_bm_bist.memory[ki]               = 16'hA500 ^ ki[15:0];
      dut.u_core.u_code_sram_lo.i_SRAM_1P_behavioral_bm_bist.memory[ki]   = 16'h0000;
      dut.u_core.u_code_sram_hi.i_SRAM_1P_behavioral_bm_bist.memory[ki]   = 16'h0000;
      dut.u_la_fuzz.u_la_sram.i_SRAM_1P_behavioral_bm_bist.memory[ki]     = 16'h5A00 ^ ki[15:0];
    end

    if (!$value$plusargs("CMD=%s", cmd_path)) begin
      $display("ERROR: missing +CMD=<path>");
      $finish;
    end
    fd = $fopen(cmd_path, "r");
    if (fd == 0) begin
      $display("ERROR: cannot open %s", cmd_path);
      $finish;
    end

    done_f = 0;
    while (!done_f && !$feof(fd)) begin
      rc = $fscanf(fd, "%d", op);
      if (rc != 1) begin
        done_f = 1;
      end else begin
        case (op)
          0: begin // RESET low_clks post_clks
            rc = $fscanf(fd, "%d %d", a0, a1);
            mon_armed = 1'b0;
            rst_n     <= 1'b0;
            ui_in     <= 8'h40;
            step_clks(a0);
            rst_n     <= 1'b1;
            step_clks(a1);
            mon_armed = 1'b1;
          end

          1: begin // SPI_HALF wr_half rd_half
            rc = $fscanf(fd, "%d %d", a0, a1);
            spi_wr_half = a0;
            spi_rd_half = a1;
          end

          2: begin // SPI_WR addr_hex val_hex
            rc = $fscanf(fd, "%h %h", h0, h1);
            spi_write_one(h0[15:0], h1[15:0]);
          end

          3: begin // SPI_WRB addr_hex count w0 w1 ...
            rc = $fscanf(fd, "%h %d", h0, a0);
            ui_in[CSN] <= 1'b0;
            step_clks(spi_wr_half);
            spi_byte(8'h02, spi_wr_half, dum_b);
            spi_byte(h0[15:8], spi_wr_half, dum_b);
            spi_byte(h0[7:0], spi_wr_half, dum_b);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              rc = $fscanf(fd, "%h", h1);
              spi_byte(h1[15:8], spi_wr_half, dum_b);
              spi_byte(h1[7:0], spi_wr_half, dum_b);
            end
            step_clks(spi_wr_half);
            ui_in[CSN] <= 1'b1;
            step_clks(spi_wr_half);
          end

          4: begin // SPI_RD addr_hex tag
            rc = $fscanf(fd, "%h %d", h0, a0);
            spi_read_one(h0[15:0], rval);
            $display("RD %0d %04h %04h", a0, h0[15:0], rval);
          end

          5: begin // SPI_RDB addr_hex count tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            ui_in[CSN] <= 1'b0;
            step_clks(spi_rd_half);
            spi_byte(8'h03, spi_rd_half, dum_b);
            spi_byte(h0[15:8], spi_rd_half, dum_b);
            spi_byte(h0[7:0], spi_rd_half, dum_b);
            spi_byte(8'h00, spi_rd_half, dum_b);
            $write("RDB %0d %04h %0d", a1, h0[15:0], a0);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              spi_byte(8'h00, spi_rd_half, hi_r);
              spi_byte(8'h00, spi_rd_half, lo_r);
              $write(" %04h", {hi_r, lo_r});
            end
            $write("\n");
            step_clks(spi_rd_half);
            ui_in[CSN] <= 1'b1;
            step_clks(spi_rd_half);
          end

          6: begin // WAIT cycles
            rc = $fscanf(fd, "%d", a0);
            step_clks(a0);
          end

          7: begin // SET_EXT oe_hex val_hex low_hex
            rc = $fscanf(fd, "%h %h %h", h0, h1, h2);
            static_ext_oe  <= h0[7:0];
            static_ext_val <= h1[7:0];
            static_ext_low <= h2[7:0];
          end

          8: begin // SET_LOOPBACK en_mask_hex s0 s1 s2 s3 s4 s5 s6 s7
            rc = $fscanf(fd, "%h %d %d %d %d %d %d %d %d", h0, a0, a1, a2, a3, a4, a5, a6, a7);
            loop_en     <= h0[7:0];
            loop_src[0] <= a0[2:0]; loop_src[1] <= a1[2:0];
            loop_src[2] <= a2[2:0]; loop_src[3] <= a3[2:0];
            loop_src[4] <= a4[2:0]; loop_src[5] <= a5[2:0];
            loop_src[6] <= a6[2:0]; loop_src[7] <= a7[2:0];
          end

          9: begin // SET_OD_MASK mask_hex
            rc = $fscanf(fd, "%h", h0);
            od_mask <= h0[7:0];
          end

          10: begin // CLR_STATS
            clear_stats();
          end

          11: begin // DUMP_STATS tag
            rc = $fscanf(fd, "%d", a0);
            $display("STATS %0d cyc=%0d pcyc=%0d xz=%0d od=%0d ch0_irq=%0d ch1_irq=%0d dma_irq=%0d be_halt=%0d tirq=%0d,%0d,%0d,%0d hirq=%0d clcf=%0d,%0d,%0d,%0d tcam=%0d col=%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
              a0, total_cyc, phase_cyc, xz_violations, od_violations,
              ch0_irq_cnt, ch1_irq_cnt, dma_irq_cnt, be_halt_cnt,
              t_irq_rise_cnt[0], t_irq_rise_cnt[1], t_irq_rise_cnt[2], t_irq_rise_cnt[3],
              host_irq_rise_cnt,
              clc_fire_cnt[0], clc_fire_cnt[1], clc_fire_cnt[2], clc_fire_cnt[3],
              tcam_hit_cnt,
              col_tirq_cnt, col_ttrap_cnt, col_hirq_cnt, col_clc_cnt, col_xbar_cnt, col_tcam_cnt,
              col_dma_dual_cnt, col_be_dma_sram3_cnt, col_host_be_cnt);
            $display("DMA_INT %0d ch0=%0d,%0d,%03h,%0d,%0d,%0d,%0d,%0d,%0d ch1=%0d,%0d,%03h,%0d,%0d,%0d,%0d,%0d,%0d txf=%0d,%0d,%0d,%0d rxf=%0d,%0d,%0d,%0d be=%0d,%03h,%0d",
              a0,
              dut.u_ext2.u_dma0.dma_busy, dut.u_ext2.u_dma0.dma_done, dut.u_ext2.u_dma0.dma_cur_addr,
              dut.u_ext2.u_dma0.dma_issue_rem, dut.u_ext2.u_dma0.dma_words_done,
              dut.u_ext2.u_dma0.txn_held, dut.u_ext2.u_dma0.txn_undone,
              dut.u_ext2.u_dma0.rd_in_flight, dut.u_ext2.u_dma0.skid_valid,
              dut.u_ext2.u_dma1.dma_busy, dut.u_ext2.u_dma1.dma_done, dut.u_ext2.u_dma1.dma_cur_addr,
              dut.u_ext2.u_dma1.dma_issue_rem, dut.u_ext2.u_dma1.dma_words_done,
              dut.u_ext2.u_dma1.txn_held, dut.u_ext2.u_dma1.txn_undone,
              dut.u_ext2.u_dma1.rd_in_flight, dut.u_ext2.u_dma1.skid_valid,
              dut.u_core.g_fifo[0].u_txf.cnt, dut.u_core.g_fifo[1].u_txf.cnt,
              dut.u_core.g_fifo[2].u_txf.cnt, dut.u_core.g_fifo[3].u_txf.cnt,
              dut.u_core.g_fifo[0].u_rxf.cnt, dut.u_core.g_fifo[1].u_rxf.cnt,
              dut.u_core.g_fifo[2].u_rxf.cnt, dut.u_core.g_fifo[3].u_rxf.cnt,
              dut.be_run, dut.be_pc, dut.u_be.pf_in_flight);
            $display("TOGGLES %0d %0d %0d %0d %0d %0d %0d %0d %0d",
              a0, uio_toggles[0], uio_toggles[1], uio_toggles[2], uio_toggles[3],
              uio_toggles[4], uio_toggles[5], uio_toggles[6], uio_toggles[7]);
            if (mon_tx_mask[0]) begin
              $write("TXLOG %0d 0 %0d", a0, tx_cnt0);
              for (ki = 0; ki < tx_cnt0; ki = ki + 1) $write(" %04h", tx_log0[ki]);
              $write("\n");
            end
            if (mon_tx_mask[1]) begin
              $write("TXLOG %0d 1 %0d", a0, tx_cnt1);
              for (ki = 0; ki < tx_cnt1; ki = ki + 1) $write(" %04h", tx_log1[ki]);
              $write("\n");
            end
            if (mon_tx_mask[2]) begin
              $write("TXLOG %0d 2 %0d", a0, tx_cnt2);
              for (ki = 0; ki < tx_cnt2; ki = ki + 1) $write(" %04h", tx_log2[ki]);
              $write("\n");
            end
            if (mon_tx_mask[3]) begin
              $write("TXLOG %0d 3 %0d", a0, tx_cnt3);
              for (ki = 0; ki < tx_cnt3; ki = ki + 1) $write(" %04h", tx_log3[ki]);
              $write("\n");
            end
            if (mon_rx_mask[0]) begin
              $write("RXLOG %0d 0 %0d", a0, rx_cnt0);
              for (ki = 0; ki < rx_cnt0; ki = ki + 1) $write(" %04h", rx_log0[ki]);
              $write("\n");
            end
            if (mon_rx_mask[1]) begin
              $write("RXLOG %0d 1 %0d", a0, rx_cnt1);
              for (ki = 0; ki < rx_cnt1; ki = ki + 1) $write(" %04h", rx_log1[ki]);
              $write("\n");
            end
            if (mon_rx_mask[2]) begin
              $write("RXLOG %0d 2 %0d", a0, rx_cnt2);
              for (ki = 0; ki < rx_cnt2; ki = ki + 1) $write(" %04h", rx_log2[ki]);
              $write("\n");
            end
            if (mon_rx_mask[3]) begin
              $write("RXLOG %0d 3 %0d", a0, rx_cnt3);
              for (ki = 0; ki < rx_cnt3; ki = ki + 1) $write(" %04h", rx_log3[ki]);
              $write("\n");
            end
          end

          12: begin // SET_MON tx_mask_hex rx_mask_hex
            rc = $fscanf(fd, "%h %h", h0, h1);
            mon_tx_mask <= h0[3:0];
            mon_rx_mask <= h1[3:0];
          end

          13: begin // ARM_STREAM sid pin manch idle per16 nbits delay b0 b1 ...
            rc = $fscanf(fd, "%d %d %d %d %d %d %d", a0, a1, a2, a3, a4, a5, a6);
            st_pin[a0]    = a1[2:0];
            st_manch[a0]  = a2[0];
            st_idle[a0]   = a3[0];
            st_per16[a0]  = a4[15:0];
            st_nbits[a0]  = a5[15:0];
            st_delay[a0]  = a6[15:0];
            st_acc[a0]    = 16'd0;
            st_bidx[a0]   = 16'd0;
            st_half[a0]   = 1'b0;
            for (ki = 0; ki < a5; ki = ki + 1) begin
              rc = $fscanf(fd, "%d", a7);
              if (a0 == 0) st_bits0[ki] = a7[0];
              else         st_bits1[ki] = a7[0];
            end
            st_active[a0] = 1'b1;
          end

          14: begin // ARM_PULSE pid pin start_off width val period count
            rc = $fscanf(fd, "%d %d %d %d %d %d %d", a0, a1, a2, a3, a4, a5, a6);
            pl_pin[a0]    = a1[2:0];
            pl_start[a0]  = a2;
            pl_width[a0]  = a3[15:0];
            pl_val[a0]    = a4[0];
            pl_period[a0] = a5[15:0];
            pl_rem[a0]    = a6[15:0];
            pl_cnt[a0]    = a3[15:0];
            pl_in_p[a0]   = 1'b1;
            pl_active[a0] = 1'b1;
          end

          15: begin // WAIT_UNTIL mask_hex max_clks tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            waited = 0;
            cond_ok = 1'b0;
            while (!cond_ok && waited < a0) begin
              @(posedge clk);
              waited = waited + 1;
              cond_ok = 1'b1;
              if (h0[0] && !(dut.u_ext2.u_dma0.dma_done && !dut.u_ext2.u_dma0.dma_busy)) cond_ok = 1'b0;
              if (h0[1] && !(dut.u_ext2.u_dma1.dma_done && !dut.u_ext2.u_dma1.dma_busy)) cond_ok = 1'b0;
              if (h0[2] && dut.be_run) cond_ok = 1'b0;
              if (h0[3] && (dut.t_running != 4'b0000)) cond_ok = 1'b0;
              if (h0[4] && dut.t_running[0]) cond_ok = 1'b0;
              if (h0[5] && dut.t_running[1]) cond_ok = 1'b0;
              if (h0[6] && dut.t_running[2]) cond_ok = 1'b0;
              if (h0[7] && dut.t_running[3]) cond_ok = 1'b0;
              if (h0[8] && !dut.u_ext2.u_dma0.dma_busy) cond_ok = 1'b0;
              if (h0[9] && !dut.u_ext2.u_dma1.dma_busy) cond_ok = 1'b0;
              if (h0[10] && !dut.u_ext2.u_dma0.skid_valid) cond_ok = 1'b0;
              if (h0[11] && !dut.u_ext2.u_dma1.skid_valid) cond_ok = 1'b0;
            end
            $display("WAIT_RES %0d %0d %0d", a1, waited, cond_ok ? 0 : 1);
          end

          16: begin // DUMP_SRAM3 start_hex len tag
            rc = $fscanf(fd, "%h %d %d", h0, a0, a1);
            $write("SRAM3 %0d %03h %0d", a1, h0[8:0], a0);
            for (ki = 0; ki < a0; ki = ki + 1) begin
              $write(" %04h", dut.u_be_sram.i_SRAM_1P_behavioral_bm_bist.memory[(h0[8:0] + ki) & 9'h1FF]);
            end
            $write("\n");
          end

          19: begin // STOP_STREAMS
            st_active[0] = 1'b0; st_active[1] = 1'b0;
            for (ki = 0; ki < 4; ki = ki + 1) pl_active[ki] = 1'b0;
            st_oe <= 8'd0; pl_oe <= 8'd0;
          end

          20: begin // SPI_WR_ABORT addr_hex val_hex nbits
            rc = $fscanf(fd, "%h %h %d", h0, h1, a0);
            spi_write_abort(h0[15:0], h1[15:0], a0);
          end

          21: begin // END
            done_f = 1;
          end

          default: begin
            $display("ERROR: unknown op %0d", op);
            done_f = 1;
          end
        endcase
      end
    end

    $fclose(fd);
    $display("FINAL_SUMMARY total_cyc=%0d xz=%0d od=%0d", total_cyc, xz_violations, od_violations);
    $finish;
  end

endmodule
