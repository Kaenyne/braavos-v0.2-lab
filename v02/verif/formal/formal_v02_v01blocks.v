/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Packs 12-14: Inherited BRAAVOS v0.1 Blocks in v0.3
 *   - Pack 12 (`formal_v02_fifo_safety`):        src/braavos_fifo.v
 *   - Pack 13 (`formal_v02_byte_engine_safety`): src/braavos_byte_engine.v
 *   - Pack 14 (`formal_v02_crc_safety`,
 *              `formal_v02_crc_byte_feed`):      src/braavos_crc.v
 *
 * Designed for Yosys MiniSAT (`sat -verify`) and `read_verilog -formal`.
 */
`default_nettype none

// ============================================================================
// Pack 12: braavos_fifo — 4x16 Synchronous FWFT FIFO Formal Safety Harness
// ============================================================================
module formal_v02_fifo_safety (
    input  wire        clk,
    input  wire        rst,
    input  wire        push,
    input  wire [15:0] wdata,
    input  wire        pop,

    output wire [15:0] rdata,
    output wire        empty,
    output wire        full,
    output wire [2:0]  level,

    // Inductive hypothesis helper wire for unbounded 1-step proofs
    output wire        assum_level_le4,

    // Unbounded & inductive properties
    output wire        prop_level_le4,
    output wire        prop_flags_exact,
    output wire        prop_rst_clean,
    output wire        prop_no_overflow,
    output wire        prop_no_underflow,
    output wire        prop_simul_mid_inv,
    output wire        prop_simul_full_dec,
    output wire        prop_simul_empty_inc,

    // BMC shadow shift-queue data-integrity / strict FIFO ordering properties
    output wire        prop_ref_cnt_eq,
    output wire        prop_ref_flags_eq,
    output wire        prop_ref_data_eq
);

  braavos_fifo u_fifo (
      .clk     (clk),
      .rst     (rst),
      .flush_i (1'b0),
      .push    (push),
      .wdata   (wdata),
      .pop     (pop),
      .rdata   (rdata),
      .empty   (empty),
      .full    (full),
      .level   (level)
  );

  assign assum_level_le4 = (level <= 3'd4);

  reg        prev_rst;
  reg        prev_push;
  reg        prev_pop;
  reg        prev_empty;
  reg        prev_full;
  reg [2:0]  prev_level;

  // Independent formal reference shadow shift-queue (pure behavioral spec)
  reg [15:0] ref_q0, ref_q1, ref_q2, ref_q3;
  reg [2:0]  ref_cnt;

  wire ref_push = push && (ref_cnt != 3'd4);
  wire ref_pop  = pop  && (ref_cnt != 3'd0);

  always @(posedge clk) begin
    prev_rst   <= rst;
    prev_push  <= push;
    prev_pop   <= pop;
    prev_empty <= empty;
    prev_full  <= full;
    prev_level <= level;

    if (rst) begin
      ref_cnt <= 3'd0;
      ref_q0  <= 16'd0;
      ref_q1  <= 16'd0;
      ref_q2  <= 16'd0;
      ref_q3  <= 16'd0;
    end else begin
      case ({ref_push, ref_pop})
        2'b10: begin
          case (ref_cnt)
            3'd0: ref_q0 <= wdata;
            3'd1: ref_q1 <= wdata;
            3'd2: ref_q2 <= wdata;
            default: ref_q3 <= wdata;
          endcase
          ref_cnt <= ref_cnt + 3'd1;
        end
        2'b01: begin
          ref_q0  <= ref_q1;
          ref_q1  <= ref_q2;
          ref_q2  <= ref_q3;
          ref_cnt <= ref_cnt - 3'd1;
        end
        2'b11: begin
          // Simultaneous push + pop when 0 < ref_cnt < 4:
          // element 0 is popped, remaining shift down, wdata lands at ref_cnt-1
          case (ref_cnt)
            3'd1: begin
              ref_q0 <= wdata;
            end
            3'd2: begin
              ref_q0 <= ref_q1;
              ref_q1 <= wdata;
            end
            default: begin // ref_cnt == 3
              ref_q0 <= ref_q1;
              ref_q1 <= ref_q2;
              ref_q2 <= wdata;
            end
          endcase
        end
        default: ;
      endcase
    end
  end

  assign prop_level_le4       = (level <= 3'd4);
  assign prop_flags_exact     = (empty == (level == 3'd0)) && (full == (level == 3'd4));
  assign prop_rst_clean       = !prev_rst || ((level == 3'd0) && empty && !full);
  assign prop_no_overflow     = prev_rst || !(prev_full && !prev_pop) || (level == 3'd4);
  assign prop_no_underflow    = prev_rst || !(prev_empty && !prev_push) || (level == 3'd0);
  assign prop_simul_mid_inv   = prev_rst || !(!prev_empty && !prev_full && prev_push && prev_pop) || (level == prev_level);
  assign prop_simul_full_dec  = prev_rst || !(prev_full && prev_push && prev_pop) || (level == 3'd3);
  assign prop_simul_empty_inc = prev_rst || !(prev_empty && prev_push && prev_pop) || (level == 3'd1);

  assign prop_ref_cnt_eq      = (level == ref_cnt);
  assign prop_ref_flags_eq    = (empty == (ref_cnt == 3'd0)) && (full == (ref_cnt == 3'd4));
  assign prop_ref_data_eq     = empty || (rdata == ref_q0);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    if (f_past_valid) begin
      assert (prop_level_le4);
      assert (prop_flags_exact);
      assert (prop_rst_clean);
      assert (prop_no_overflow);
      assert (prop_no_underflow);
      assert (prop_simul_mid_inv);
      assert (prop_simul_full_dec);
      assert (prop_simul_empty_inc);
      assert (prop_ref_cnt_eq);
      assert (prop_ref_flags_eq);
      assert (prop_ref_data_eq);
    end
  end
`endif

endmodule


// ============================================================================
// Pack 13: braavos_byte_engine — 16-bit Load/Store Engine Formal Safety Harness
// ============================================================================
module formal_v02_byte_engine_safety (
    input  wire        clk,
    input  wire        rst,
    input  wire        run,
    input  wire        bus_gnt,
    input  wire        bus_rvalid,
    input  wire [15:0] bus_rdata,
    input  wire [7:0]  events,
    input  wire        dma_busy_i,

    // Symbolic snapshot helper ports for unbounded 1-step proofs (constrained via sat -set-at 1)
    input  wire [15:0] sym_r1,
    input  wire [15:0] sym_r2,
    input  wire [15:0] sym_r3,
    input  wire [15:0] sym_r4,
    input  wire [15:0] sym_r5,
    input  wire [15:0] sym_r6,
    input  wire [15:0] sym_r7,
    input  wire [15:0] sym_vs,
    input  wire [15:0] sym_vd,
    input  wire [15:0] sym_s6,
    input  wire [7:0]  sym_i8,

    output wire        bus_req,
    output wire        bus_we,
    output wire [15:0] bus_addr,
    output wire [15:0] bus_wdata,
    output wire        halted,
    output wire [8:0]  pc_o,

    // Captured step-1 reference values for unbounded 1-step checks
    output reg  [15:0] snap_r1,
    output reg  [15:0] snap_r2,
    output reg  [15:0] snap_r3,
    output reg  [15:0] snap_r4,
    output reg  [15:0] snap_r5,
    output reg  [15:0] snap_r6,
    output reg  [15:0] snap_r7,
    output reg  [15:0] snap_ldst_addr,
    output reg  [15:0] snap_csr_addr,
    output reg  [15:0] snap_vd,
    output reg  [15:0] snap_fetch_addr,
    output reg  [8:0]  prev_pc,

    // BMC + unbounded properties
    output wire        prop_rst_clean,
    output wire        prop_halted_1cyc,
    output wire        prop_no_req_while_halted,
    output wire        prop_gnt_drops_req,
    output wire        prop_no_bus_and_halted,
    output wire        prop_csr_window_addr
);

  braavos_byte_engine u_be (
      .clk        (clk),
      .rst        (rst),
      .run        (run),
      .bus_req    (bus_req),
      .bus_we     (bus_we),
      .bus_addr   (bus_addr),
      .bus_wdata  (bus_wdata),
      .bus_gnt    (bus_gnt),
      .bus_rvalid (bus_rvalid),
      .bus_rdata  (bus_rdata),
      .events     (events),
      .dma_busy_i (dma_busy_i),
      .halted     (halted),
      .pc_o       (pc_o)
  );

  reg        prev_rst;
  reg        prev_halted;
  reg        prev_bus_req;
  reg        prev_bus_gnt;
  reg        shadow_hlt;
  reg [8:0]  shadow_hlt_pc;

  always @(posedge clk) begin
    prev_rst        <= rst;
    prev_halted     <= halted;
    prev_bus_req    <= bus_req;
    prev_bus_gnt    <= bus_gnt;
    prev_pc         <= pc_o;

    snap_r1         <= sym_r1;
    snap_r2         <= sym_r2;
    snap_r3         <= sym_r3;
    snap_r4         <= sym_r4;
    snap_r5         <= sym_r5;
    snap_r6         <= sym_r6;
    snap_r7         <= sym_r7;
    snap_ldst_addr  <= sym_vs + sym_s6;
    snap_csr_addr   <= {8'h80, sym_i8};
    snap_vd         <= sym_vd;
    snap_fetch_addr <= {7'd0, pc_o};

    if (rst) begin
      shadow_hlt    <= 1'b0;
      shadow_hlt_pc <= 9'd0;
    end else if (halted) begin
      // On the cycle `halted` pulses, DUT is already in S_FETCH with hlt=1.
      // If `run` stays 1 at this edge, hlt remains 1 into the next cycle;
      // if `run` is 0 at this edge, DUT clears hlt <= 0.
      shadow_hlt    <= run;
      shadow_hlt_pc <= pc_o;
    end else if (!run) begin
      shadow_hlt    <= 1'b0;
    end
  end

  assign prop_rst_clean =
      !prev_rst || (
          (pc_o == 9'd0) && !bus_req && !bus_we &&
          (bus_addr == 16'd0) && (bus_wdata == 16'd0) && !halted
      );

  // `halted` is strictly a 1-cycle pulse (never asserted on two consecutive cycles)
  assign prop_halted_1cyc = !(prev_halted && halted);

  // While halted (both on the pulse cycle and while sticky-halted with run=1),
  // zero bus requests are emitted and PC stays frozen.
  assign prop_no_req_while_halted =
      (!halted || !bus_req) &&
      (!shadow_hlt || (!bus_req && (pc_o == shadow_hlt_pc)));

  // Handshake safety: granted bus_req ALWAYS deasserts on the following cycle
  assign prop_gnt_drops_req = prev_rst || !(prev_bus_req && prev_bus_gnt) || !bus_req;

  // Never simultaneously assert bus_req and halted
  assign prop_no_bus_and_halted = !(bus_req && halted);

  // CSR window predicate helper (16'h8000..16'h80FF)
  assign prop_csr_window_addr = (bus_addr >= 16'h8000) && (bus_addr <= 16'h80FF);

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    if (f_past_valid) begin
      assert (prop_rst_clean);
      assert (prop_halted_1cyc);
      assert (prop_no_req_while_halted);
      assert (prop_gnt_drops_req);
      assert (prop_no_bus_and_halted);
    end
  end
`endif

endmodule


// ============================================================================
// Pack 14a: braavos_crc — Independent Reference Equivalence & Unbounded Safety
// ============================================================================
module formal_v02_crc_safety (
    input  wire        clk,
    input  wire        rst,
    input  wire        csr_we,
    input  wire [2:0]  csr_addr,
    input  wire [15:0] csr_wdata,
    input  wire [3:0]  tx_v,
    input  wire [3:0]  tx_bit,
    input  wire [3:0]  rx_v,
    input  wire [3:0]  rx_bit,
    input  wire [3:0]  init_tx,
    input  wire [3:0]  init_rx,

    output wire [15:0] csr_rdata,

    output wire        prop_csr_rdata_eq,
    output wire        prop_feed_cnt_le8,
    output wire        prop_mask_zero_upper,
    output wire        prop_rst_clean,
    output wire        prop_dut_val_masked
);

  braavos_crc u_crc (
      .clk       (clk),
      .rst       (rst),
      .csr_we    (csr_we),
      .csr_addr  (csr_addr),
      .csr_wdata (csr_wdata),
      .csr_rdata (csr_rdata),
      .tx_v      (tx_v),
      .tx_bit    (tx_bit),
      .rx_v      (rx_v),
      .rx_bit    (rx_bit),
      .init_tx   (init_tx),
      .init_rx   (init_rx)
  );

  // Independent golden behavioral reference model
  reg [10:0] ref_cfg;
  reg [31:0] ref_poly;
  reg [31:0] ref_init;
  reg [31:0] ref_crc;
  reg [7:0]  ref_feed_sr;
  reg [3:0]  ref_feed_cnt;
  reg        ref_tap_v;
  reg        ref_tap_bit;
  reg        ref_tap_ini;
  reg        prev_rst;
  reg        last_crc_was_step_or_init;

  wire [4:0] ref_wm1     = ref_cfg[4:0];
  wire       ref_reflect = ref_cfg[5];
  wire       ref_tap_en  = ref_cfg[6];
  wire [1:0] ref_eng     = ref_cfg[8:7];
  wire       ref_dir_rx  = ref_cfg[9];
  wire       ref_lsb     = ref_cfg[10];

  // Independent width mask via right-shift of all-ones
  wire [31:0] ref_mask = 32'hFFFF_FFFF >> (5'd31 - ref_wm1);

  wire ref_feed_bit = ref_lsb ? ref_feed_sr[0] : ref_feed_sr[7];
  wire ref_feed_go  = (ref_feed_cnt != 4'd0) && !ref_tap_v;
  wire ref_bit_in   = ref_tap_v ? ref_tap_bit : ref_feed_bit;

  // Independent combinational CRC step (explicit normal & reflected equations)
  wire        ref_fb_refl = ref_crc[0] ^ ref_bit_in;
  wire [31:0] ref_next_refl = ({1'b0, ref_crc[31:1]} ^ (ref_fb_refl ? ref_poly : 32'd0)) & ref_mask;
  wire        ref_fb_norm = ((ref_crc >> ref_wm1) & 32'd1) ^ ref_bit_in;
  wire [31:0] ref_next_norm = ({ref_crc[30:0], 1'b0} ^ (ref_fb_norm ? ref_poly : 32'd0)) & ref_mask;
  wire [31:0] ref_crc_next  = ref_reflect ? ref_next_refl : ref_next_norm;

  always @(posedge clk) begin
    prev_rst <= rst;
    if (rst) begin
      ref_cfg      <= 11'd0;
      ref_poly     <= 32'd0;
      ref_init     <= 32'd0;
      ref_crc      <= 32'd0;
      ref_feed_sr  <= 8'd0;
      ref_feed_cnt <= 4'd0;
      ref_tap_v    <= 1'b0;
      ref_tap_bit  <= 1'b0;
      ref_tap_ini  <= 1'b0;
      last_crc_was_step_or_init <= 1'b1;
    end else begin
      ref_tap_v   <= ref_tap_en && (ref_dir_rx ? rx_v[ref_eng]    : tx_v[ref_eng]);
      ref_tap_bit <=                ref_dir_rx ? rx_bit[ref_eng]  : tx_bit[ref_eng];
      ref_tap_ini <= ref_tap_en && (ref_dir_rx ? init_rx[ref_eng] : init_tx[ref_eng]);

      if (ref_tap_ini) begin
        ref_crc <= ref_init & ref_mask;
        last_crc_was_step_or_init <= 1'b1;
      end else if (ref_tap_v || ref_feed_go) begin
        ref_crc <= ref_crc_next;
        last_crc_was_step_or_init <= 1'b1;
      end

      if (ref_feed_go) begin
        ref_feed_cnt <= ref_feed_cnt - 4'd1;
        ref_feed_sr  <= ref_lsb ? {1'b0, ref_feed_sr[7:1]} : {ref_feed_sr[6:0], 1'b0};
      end

      if (csr_we) begin
        case (csr_addr)
          3'd0: begin
            ref_cfg <= csr_wdata[10:0];
            // Width change can make previously valid bits fall outside new mask
            last_crc_was_step_or_init <= 1'b0;
          end
          3'd1: ref_poly[15:0]  <= csr_wdata;
          3'd2: ref_poly[31:16] <= csr_wdata;
          3'd3: ref_init[15:0]  <= csr_wdata;
          3'd4: ref_init[31:16] <= csr_wdata;
          3'd5: begin
            ref_crc[15:0] <= csr_wdata;
            last_crc_was_step_or_init <= 1'b0;
          end
          3'd6: begin
            ref_crc[31:16] <= csr_wdata;
            last_crc_was_step_or_init <= 1'b0;
          end
          default: begin
            ref_feed_sr  <= csr_wdata[7:0];
            ref_feed_cnt <= 4'd8;
          end
        endcase
      end
    end
  end

  reg [15:0] ref_csr_rdata;
  always @* begin
    case (csr_addr)
      3'd0: ref_csr_rdata = {(ref_feed_cnt != 4'd0), 4'd0, ref_cfg};
      3'd1: ref_csr_rdata = ref_poly[15:0];
      3'd2: ref_csr_rdata = ref_poly[31:16];
      3'd3: ref_csr_rdata = ref_init[15:0];
      3'd4: ref_csr_rdata = ref_init[31:16];
      3'd5: ref_csr_rdata = ref_crc[15:0];
      3'd6: ref_csr_rdata = ref_crc[31:16];
      default: ref_csr_rdata = 16'd0;
    endcase
  end

  assign prop_csr_rdata_eq    = (csr_rdata == ref_csr_rdata);
  assign prop_feed_cnt_le8    = (ref_feed_cnt <= 4'd8);
  assign prop_mask_zero_upper = !last_crc_was_step_or_init || ((ref_crc & ~ref_mask) == 32'd0);
  assign prop_rst_clean       = !prev_rst || (csr_rdata == 16'd0);
  assign prop_dut_val_masked  =
      ((csr_addr != 3'd5) || ((csr_rdata & ~ref_mask[15:0]) == 16'd0)) &&
      ((csr_addr != 3'd6) || ((csr_rdata & ~ref_mask[31:16]) == 16'd0));

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    if (f_past_valid) begin
      assert (prop_csr_rdata_eq);
      assert (prop_feed_cnt_le8);
      assert (prop_mask_zero_upper);
      assert (prop_rst_clean);
    end
  end
`endif

endmodule


// ============================================================================
// Pack 14b: braavos_crc — 8-Step Unrolled Byte-Feed Combinational Equivalence
// ============================================================================
module formal_v02_crc_byte_feed (
    input  wire        clk,
    input  wire        rst,

    // Arbitrary symbolic CRC parameters (latched on cycle 1)
    input  wire [4:0]  sym_wm1,
    input  wire        sym_reflect,
    input  wire        sym_lsb_first,
    input  wire [31:0] sym_poly,
    input  wire [31:0] sym_seed,
    input  wire [7:0]  sym_byte,
    input  wire [2:0]  obs_addr,

    output wire [15:0] csr_rdata,
    output wire        prop_byte_feed_exact
);

  reg [4:0]  p_wm1;
  reg        p_reflect;
  reg        p_lsb;
  reg [31:0] p_poly;
  reg [31:0] p_seed;
  reg [7:0]  p_byte;
  reg [4:0]  cyc;

  always @(posedge clk) begin
    if (rst) begin
      p_wm1     <= sym_wm1;
      p_reflect <= sym_reflect;
      p_lsb     <= sym_lsb_first;
      p_poly    <= sym_poly;
      p_seed    <= sym_seed;
      p_byte    <= sym_byte;
      cyc       <= 5'd0;
    end else if (cyc < 5'd20) begin
      cyc <= cyc + 5'd1;
    end
  end

  // Drive CSR programming sequence (cycles 0..5), then let 8-cycle byte feed run (cycles 6..13)
  reg        csr_we;
  reg [2:0]  csr_addr;
  reg [15:0] csr_wdata;
  always @* begin
    csr_we    = 1'b0;
    csr_addr  = obs_addr;
    csr_wdata = 16'd0;
    case (cyc)
      5'd0: begin csr_we = 1'b1; csr_addr = 3'd0; csr_wdata = {5'd0, p_lsb, 3'd0, 1'b0, p_reflect, p_wm1}; end
      5'd1: begin csr_we = 1'b1; csr_addr = 3'd1; csr_wdata = p_poly[15:0]; end
      5'd2: begin csr_we = 1'b1; csr_addr = 3'd2; csr_wdata = p_poly[31:16]; end
      5'd3: begin csr_we = 1'b1; csr_addr = 3'd5; csr_wdata = p_seed[15:0]; end
      5'd4: begin csr_we = 1'b1; csr_addr = 3'd6; csr_wdata = p_seed[31:16]; end
      5'd5: begin csr_we = 1'b1; csr_addr = 3'd7; csr_wdata = {8'd0, p_byte}; end
      default: ;
    endcase
  end

  braavos_crc u_crc (
      .clk       (clk),
      .rst       (rst),
      .csr_we    (csr_we),
      .csr_addr  (csr_addr),
      .csr_wdata (csr_wdata),
      .csr_rdata (csr_rdata),
      .tx_v      (4'd0),
      .tx_bit    (4'd0),
      .rx_v      (4'd0),
      .rx_bit    (4'd0),
      .init_tx   (4'd0),
      .init_rx   (4'd0)
  );

  // Pure 8-step unrolled combinational reference CRC-byte calculation
  function [31:0] ref_crc_step;
    input [31:0] c;
    input [31:0] pol;
    input [31:0] msk;
    input [4:0]  wm1;
    input        refl;
    input        b;
    reg          fb;
    begin
      if (refl) begin
        fb = c[0] ^ b;
        ref_crc_step = ({1'b0, c[31:1]} ^ (fb ? pol : 32'd0)) & msk;
      end else begin
        fb = c[wm1] ^ b;
        ref_crc_step = ({c[30:0], 1'b0} ^ (fb ? pol : 32'd0)) & msk;
      end
    end
  endfunction

  wire [31:0] ref_mask = 32'hFFFF_FFFF >> (5'd31 - p_wm1);
  wire [31:0] s1 = ref_crc_step(p_seed, p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[0] : p_byte[7]);
  wire [31:0] s2 = ref_crc_step(s1,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[1] : p_byte[6]);
  wire [31:0] s3 = ref_crc_step(s2,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[2] : p_byte[5]);
  wire [31:0] s4 = ref_crc_step(s3,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[3] : p_byte[4]);
  wire [31:0] s5 = ref_crc_step(s4,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[4] : p_byte[3]);
  wire [31:0] s6 = ref_crc_step(s5,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[5] : p_byte[2]);
  wire [31:0] s7 = ref_crc_step(s6,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[6] : p_byte[1]);
  wire [31:0] s8 = ref_crc_step(s7,     p_poly, ref_mask, p_wm1, p_reflect, p_lsb ? p_byte[7] : p_byte[0]);

  // At cyc == 14 (6 setup clocks + 8 shift clocks), busy MUST be 0 and VALUE MUST equal s8!
  wire check_now = !rst && (cyc == 5'd14);
  wire busy_ok   = (obs_addr != 3'd0) || (csr_rdata[15] == 1'b0);
  wire lo_ok     = (obs_addr != 3'd5) || (csr_rdata == s8[15:0]);
  wire hi_ok     = (obs_addr != 3'd6) || (csr_rdata == s8[31:16]);

  // Also during cyc == 6..13 (all 8 feed clocks), busy MUST be 1 when reading CFG
  wire busy_during_ok = (cyc < 5'd6) || (cyc > 5'd13) || (obs_addr != 3'd0) || (csr_rdata[15] == 1'b1);

  assign prop_byte_feed_exact = (!check_now || (busy_ok && lo_ok && hi_ok)) && busy_during_ok;

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    if (f_past_valid) begin
      assert (prop_byte_feed_exact);
    end
  end
`endif

endmodule
