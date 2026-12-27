/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 — 2x 60 MHz Continuous Fractional Phase-Nudge Hardware DPLL
 *
 * Architecture per channel (2 independent units: DPLL0 @ 0x140, DPLL1 @ 0x148):
 *   - 16-bit unsigned fractional phase accumulator (`phase[15:0]`) incremented
 *     by `eff_step = cfg_step + freq_trim` each 60 MHz clock cycle.
 *   - Early/Late proportional phase detector on incoming signal edges inside
 *     the lock window around phase 0x0000:
 *       * NRZ / NRZI mode (manchester=0):
 *           Ideal edge phase   = 0x0000 (bit boundary).
 *           Ideal sample phase = 0x8000 (bit center, crossing 0->1 of phase[15]).
 *       * Manchester mode (manchester=1, e.g. IEEE 802.3 10BASE-T):
 *           Ideal mid-bit edge phase = 0x0000; lock window fixed at +/-0x4000
 *           (phase[15] == phase[14]) so optional bit-boundary transitions near
 *           0x8000 are ignored and cannot corrupt mid-bit lock.
 *           Ideal sample phase = 0x4000 (center of second half-bit, crossing
 *           phase[15:14] from 2'b00 to 2'b01).
 *   - Bounded proportional phase nudge (`err >>> (kp_shift + 1)`) plus optional
 *     10-bit signed saturating integral frequency trim (`freq_trim` in [-512,+511])
 *     to track continuous frequency offset without tick starvation or bit slips.
 *   - 4-entry recovered bit queue with registered `last_bit` and differential
 *     carrier/SE0 EOF detector for zero-loss handoff to barrel threads.
 */
`default_nettype none

module braavos_v02_dpll_ch (
    input  wire        clk,
    input  wire        rst,

    input  wire [12:0] pin_bus,

    output wire        dpll_avail_o,
    output wire        dpll_bit_o,
    output wire        dpll_last_bit_o,
    output wire        dpll_eof_o,
    output wire        dpll_locked_o,
    input  wire        dpll_pop_i,

    input  wire        reg_we,
    input  wire [2:0]  reg_off,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata
);

`define V02_DEFS_SCOPED
`define V02_DEFS_DPLL_CH
`include "braavos_v02_defs.vh"
`undef V02_DEFS_DPLL_CH
`undef V02_DEFS_SCOPED

  // Configuration registers
  reg        cfg_en;
  reg        cfg_manchester;
  reg        cfg_diff_en;
  reg [1:0]  cfg_start_mode;
  reg [1:0]  cfg_kp_shift;
  reg        cfg_ki_en;
  reg [1:0]  cfg_ki_shift;
  reg        cfg_inv_in;
  reg [15:0] cfg_step;
  reg [3:0]  cfg_pin_p;
  reg [3:0]  cfg_pin_n;
  reg [3:0]  cfg_eof_thresh;
  reg [1:0]  cfg_win_cfg;

  // Runtime phase & tracking state
  reg [15:0] phase;
  reg [9:0]  freq_trim;       // signed 10-bit [-512, +511]
  reg [15:0] eff_step_r;      // pre-registered cfg_step + freq_trim (off phase_next critical path)
  reg        active;
  reg        eof_flag;
  reg        ovf_flag;
  reg        prev_sig;
  reg        prev_diff_act;
  reg [3:0]  eof_cnt;
  reg [2:0]  lock_cnt;
  reg [7:0]  edge_cnt;
  reg [7:0]  early_cnt;
  reg [7:0]  late_cnt;

  // 4-bit recovered sample queue + registered last popped bit
  reg [3:0]  q_mem;
  reg [1:0]  q_rp;
  reg [1:0]  q_wp;
  reg [2:0]  q_cnt;
  reg        last_bit;

  // Input pin selection (clamped to valid 0..12 range)
  wire       raw_p    = (cfg_pin_p < 4'd13) ? pin_bus[cfg_pin_p] : 1'b0;
  wire       raw_n    = (cfg_pin_n < 4'd13) ? pin_bus[cfg_pin_n] : 1'b0;
  wire       sig_now  = raw_p ^ cfg_inv_in;
  wire       diff_act = cfg_diff_en ? (raw_p != raw_n) : 1'b1;

  wire       edge_any  = (sig_now != prev_sig);
  wire       edge_fall = prev_sig & ~sig_now;
  wire       diff_rise = diff_act & ~prev_diff_act;

  // Signed 10-bit integral frequency trim sign extension
  wire [15:0] trim_sext = {{6{freq_trim[9]}}, freq_trim};

  // Lock window around ideal transition phase 0x0000
  wire in_win_4000 = (phase[15] == phase[14]);
  wire in_win_6000 = (phase[15:13] <= 3'd2) || (phase[15:13] >= 3'd5);
  wire in_win_3000 = (phase[15:12] <= 4'h2) || (phase[15:12] >= 4'hD);
  wire in_win_2000 = (phase[15:13] == 3'b000) || (phase[15:13] == 3'b111);

  reg err_in_win;
  always @* begin
    if (cfg_manchester) begin
      case (cfg_win_cfg)
        2'd2:    err_in_win = in_win_3000;
        2'd3:    err_in_win = in_win_2000;
        default: err_in_win = in_win_4000;
      endcase
    end else begin
      case (cfg_win_cfg)
        2'd0: err_in_win = in_win_4000;
        2'd1: err_in_win = in_win_6000;
        2'd2: err_in_win = in_win_3000;
        2'd3: err_in_win = in_win_2000;
      endcase
    end
  end

  // Bounded proportional phase nudge: signed phase >>> (kp_shift + 1)
  wire [15:0] err_s1 = {{1{phase[15]}}, phase[15:1]};
  wire [15:0] err_s2 = {{2{phase[15]}}, phase[15:2]};
  wire [15:0] err_s3 = {{3{phase[15]}}, phase[15:3]};
  wire [15:0] err_s4 = {{4{phase[15]}}, phase[15:4]};

  reg [15:0] prop_nudge;
  always @* begin
    case (cfg_kp_shift)
      2'd0: prop_nudge = err_s1;
      2'd1: prop_nudge = err_s2;
      2'd2: prop_nudge = err_s3;
      2'd3: prop_nudge = err_s4;
    endcase
  end

  wire        do_nudge    = active && diff_act && edge_any && err_in_win;
  wire [15:0] nudge_step  = eff_step_r - prop_nudge;
  wire [15:0] phase_delta = do_nudge ? nudge_step : eff_step_r;
  wire [15:0] phase_next  = phase + phase_delta;

  // Integral frequency trim update (signed 10-bit saturating [-512, +511])
  wire [9:0]  ki_mag       = (cfg_ki_shift == 2'd0) ? 10'd1 :
                             (cfg_ki_shift == 2'd1) ? 10'd2 :
                             (cfg_ki_shift == 2'd2) ? 10'd4 : 10'd8;
  wire        err_is_late  = phase[15];
  wire        err_is_early = (~phase[15]) && (phase != 16'd0);
  wire [10:0] trim_ext     = {freq_trim[9], freq_trim};
  wire [10:0] ki_ext       = {1'b0, ki_mag};
  wire [10:0] trim_inc     = trim_ext + ki_ext;
  wire [10:0] trim_dec     = trim_ext - ki_ext;
  wire [9:0]  trim_inc_sat = (trim_inc[10:9] == 2'b01) ? 10'h1FF : trim_inc[9:0];
  wire [9:0]  trim_dec_sat = (trim_dec[10:9] == 2'b10) ? 10'h200 : trim_dec[9:0];

  // Bit-center sample strobe:
  //   NRZ:        crossing 0x8000 (MSB 0 -> 1), valid for all step <= 32768 (30 Mbps)
  //   Manchester: crossing 0x4000 (90-deg rotated MSB (p+0x4000)[15] = p[15]^p[14] 0 -> 1),
  //               identical to 2'b00->2'b01 for step <= 16384 and valid up to step <= 32768 (30 Mbps)
  wire samp_cross = cfg_manchester
                    ? ((!(phase[15] ^ phase[14])) && (phase_next[15] ^ phase_next[14]))
                    : ((phase[15]    == 1'b0)     && (phase_next[15]    == 1'b1));
  wire do_sample  = active && diff_act && samp_cross;

  // Start / arm trigger evaluation
  reg start_fire;
  always @* begin
    start_fire = 1'b0;
    if (cfg_en && !active) begin
      case (cfg_start_mode)
        DPLL_START_FREE:    start_fire = (!eof_flag) && diff_act;
        DPLL_START_ANY:     start_fire = edge_any && diff_act;
        DPLL_START_FALL:    start_fire = edge_fall && diff_act;
        DPLL_START_CARRIER: start_fire = diff_rise;
      endcase
    end
  end

  wire [3:0] eff_eof_thresh = (cfg_eof_thresh == 4'd0) ? 4'd1 : cfg_eof_thresh;

  // 4-bit sample queue control
  wire q_avail  = (q_cnt != 3'd0);
  wire q_full   = (q_cnt == 3'd4);
  wire q_head   = q_mem[q_rp];
  wire do_pop   = dpll_pop_i && q_avail;
  wire do_push  = do_sample && (!q_full || do_pop);
  wire push_ovf = do_sample && q_full && !do_pop;

  assign dpll_avail_o    = q_avail;
  assign dpll_bit_o      = q_head;
  assign dpll_last_bit_o = last_bit;
  assign dpll_eof_o      = eof_flag;
  assign dpll_locked_o   = (lock_cnt >= 3'd4);

  // CSR readback
  always @* begin
    case (reg_off)
      3'd0: csr_rdata = {5'd0, cfg_inv_in, cfg_ki_shift, cfg_ki_en,
                         cfg_kp_shift, cfg_start_mode, cfg_diff_en, cfg_manchester, cfg_en};
      3'd1: csr_rdata = cfg_step;
      3'd2: csr_rdata = {2'd0, cfg_win_cfg, cfg_eof_thresh, cfg_pin_n, cfg_pin_p};
      3'd3: csr_rdata = phase;
      3'd4: csr_rdata = {edge_cnt, last_bit, q_cnt, ovf_flag, eof_flag, dpll_locked_o, active};
      3'd5: csr_rdata = trim_sext;
      3'd6: csr_rdata = {late_cnt, early_cnt};
      default: csr_rdata = 16'd0;
    endcase
  end

  wire csr_ctrl_wr  = reg_we && (reg_off == 3'd0);
  wire csr_phase_wr = reg_we && (reg_off == 3'd3);

  always @(posedge clk) begin
    if (rst) begin
      cfg_en         <= 1'b0;
      cfg_manchester <= 1'b0;
      cfg_diff_en    <= 1'b0;
      cfg_start_mode <= DPLL_START_FREE;
      cfg_kp_shift   <= 2'd0;
      cfg_ki_en      <= 1'b0;
      cfg_ki_shift   <= 2'd0;
      cfg_inv_in     <= 1'b0;
      cfg_step       <= 16'd0;
      cfg_pin_p      <= 4'd0;
      cfg_pin_n      <= 4'd1;
      cfg_eof_thresh <= 4'd4;
      cfg_win_cfg    <= 2'd0;

      phase          <= 16'd0;
      freq_trim      <= 10'd0;
      eff_step_r     <= 16'd0;
      active         <= 1'b0;
      eof_flag       <= 1'b0;
      ovf_flag       <= 1'b0;
      prev_sig       <= 1'b0;
      prev_diff_act  <= 1'b0;
      eof_cnt        <= 4'd0;
      lock_cnt       <= 3'd0;
      edge_cnt       <= 8'd0;
      early_cnt      <= 8'd0;
      late_cnt       <= 8'd0;

      q_mem          <= 4'd0;
      q_rp           <= 2'd0;
      q_wp           <= 2'd0;
      q_cnt          <= 3'd0;
      last_bit       <= 1'b0;
    end else begin
      prev_sig      <= sig_now;
      prev_diff_act <= diff_act;
      eff_step_r    <= cfg_step + trim_sext;

      // 1. Sample queue updates
      if (do_push) begin
        q_mem[q_wp] <= sig_now;
        q_wp        <= q_wp + 2'd1;
      end
      if (do_pop) begin
        last_bit <= q_head;
        q_rp     <= q_rp + 2'd1;
      end
      if (do_push && !do_pop)
        q_cnt <= q_cnt + 3'd1;
      else if (!do_push && do_pop)
        q_cnt <= q_cnt - 3'd1;
      if (push_ovf)
        ovf_flag <= 1'b1;

      // 2. DPLL tracking FSM
      if (cfg_en) begin
        if (active) begin
          if (cfg_diff_en && !diff_act) begin
            if ((eof_cnt + 4'd1) >= eff_eof_thresh) begin
              eof_flag <= 1'b1;
              active   <= 1'b0;
              eof_cnt  <= 4'd0;
            end else begin
              eof_cnt  <= eof_cnt + 4'd1;
            end
          end else begin
            eof_cnt <= 4'd0;
            phase   <= phase_next;
            if (do_nudge) begin
              edge_cnt <= edge_cnt + 8'd1;
              if (lock_cnt < 3'd4)
                lock_cnt <= lock_cnt + 3'd1;
              if (err_is_early) begin
                early_cnt <= early_cnt + 8'd1;
                if (cfg_ki_en)
                  freq_trim <= trim_dec_sat;
              end else if (err_is_late) begin
                late_cnt <= late_cnt + 8'd1;
                if (cfg_ki_en)
                  freq_trim <= trim_inc_sat;
              end
            end
          end
        end else if (start_fire) begin
          active     <= 1'b1;
          eof_flag   <= 1'b0;
          eof_cnt    <= 4'd0;
          freq_trim  <= 10'd0;
          eff_step_r <= cfg_step;
          lock_cnt   <= 3'd0;
          if (cfg_start_mode != DPLL_START_FREE) begin
            phase <= cfg_manchester ? (16'h8000 + cfg_step) : cfg_step;
          end
        end
      end

      // 3. CSR writes (take priority over runtime updates)
      if (reg_we) begin
        case (reg_off)
          3'd0: begin
            cfg_en         <= csr_wdata[0];
            cfg_manchester <= csr_wdata[1];
            cfg_diff_en    <= csr_wdata[2];
            cfg_start_mode <= csr_wdata[4:3];
            cfg_kp_shift   <= csr_wdata[6:5];
            cfg_ki_en      <= csr_wdata[7];
            cfg_ki_shift   <= csr_wdata[9:8];
            cfg_inv_in     <= csr_wdata[10];
            if (!csr_wdata[0] || csr_wdata[11]) begin
              active     <= 1'b0;
              eof_flag   <= 1'b0;
              ovf_flag   <= 1'b0;
              eof_cnt    <= 4'd0;
              lock_cnt   <= 3'd0;
              edge_cnt   <= 8'd0;
              early_cnt  <= 8'd0;
              late_cnt   <= 8'd0;
              freq_trim  <= 10'd0;
              eff_step_r <= cfg_step;
              q_rp       <= 2'd0;
              q_wp       <= 2'd0;
              q_cnt      <= 3'd0;
            end
          end
          3'd1: begin
            cfg_step   <= csr_wdata;
            eff_step_r <= csr_wdata;
          end
          3'd2: begin
            cfg_pin_p      <= csr_wdata[3:0];
            cfg_pin_n      <= csr_wdata[7:4];
            cfg_eof_thresh <= csr_wdata[11:8];
            cfg_win_cfg    <= csr_wdata[13:12];
          end
          3'd3: phase <= csr_wdata;
          default: ;
        endcase
      end
    end
  end

  wire _unused_dpll_ch = &{csr_ctrl_wr, csr_phase_wr, csr_wdata[15:12], 1'b0};

endmodule


module braavos_v02_dpll (
    input  wire        clk,
    input  wire        rst,

    // Filtered 60 MHz protocol input pins: {ui_filt[4:0], uio_filt[7:0]}
    input  wire [12:0] pin_bus,

    // Recovered bit queue & status interface to Barrel Core and Pin Front-End
    output wire [1:0]  dpll_avail_o,
    output wire [1:0]  dpll_bit_o,
    output wire [1:0]  dpll_last_bit_o,
    output wire [1:0]  dpll_eof_o,
    output wire [1:0]  dpll_locked_o,
    input  wire [1:0]  dpll_pop_i,

    // Shared 16-bit CSR bus (9-bit offset from 0x8000, range 0x140..0x14F)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output wire [15:0] csr_rdata,
    output wire        csr_hit
);

`define V02_DEFS_SCOPED
`define V02_DEFS_DPLL
`include "braavos_v02_defs.vh"
`undef V02_DEFS_DPLL
`undef V02_DEFS_SCOPED

  wire        in_range = (ca[8:4] == CSR_DPLL_BASE[8:4]); // 0x140..0x14F
  wire        sel_u1   = ca[3];
  wire [2:0]  reg_off  = ca[2:0];

  wire [15:0] ch0_rdata, ch1_rdata;

  braavos_v02_dpll_ch u_dpll0 (
      .clk             (clk),
      .rst             (rst),
      .pin_bus         (pin_bus),
      .dpll_avail_o    (dpll_avail_o[0]),
      .dpll_bit_o      (dpll_bit_o[0]),
      .dpll_last_bit_o (dpll_last_bit_o[0]),
      .dpll_eof_o      (dpll_eof_o[0]),
      .dpll_locked_o   (dpll_locked_o[0]),
      .dpll_pop_i      (dpll_pop_i[0]),
      .reg_we          (csr_we & in_range & ~sel_u1),
      .reg_off         (reg_off),
      .csr_wdata       (csr_wdata),
      .csr_rdata       (ch0_rdata)
  );

  braavos_v02_dpll_ch u_dpll1 (
      .clk             (clk),
      .rst             (rst),
      .pin_bus         (pin_bus),
      .dpll_avail_o    (dpll_avail_o[1]),
      .dpll_bit_o      (dpll_bit_o[1]),
      .dpll_last_bit_o (dpll_last_bit_o[1]),
      .dpll_eof_o      (dpll_eof_o[1]),
      .dpll_locked_o   (dpll_locked_o[1]),
      .dpll_pop_i      (dpll_pop_i[1]),
      .reg_we          (csr_we & in_range & sel_u1),
      .reg_off         (reg_off),
      .csr_wdata       (csr_wdata),
      .csr_rdata       (ch1_rdata)
  );

  assign csr_hit   = in_range;
  assign csr_rdata = in_range ? (sel_u1 ? ch1_rdata : ch0_rdata) : 16'd0;

  wire _unused_dpll_top = &{CSR_DPLL_BASE[3:0], 1'b0};

endmodule
