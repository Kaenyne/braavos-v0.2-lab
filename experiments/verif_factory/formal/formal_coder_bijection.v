/*
 * SPDX-License-Identifier: Apache-2.0
 * Formal Property Pack 3: TX->RX Line-Coder Bijection & Differential Safety Harness.
 *
 * Exposes three formal verification properties for BRAAVOS bit-engine line coding:
 *   1. `prop_diff_man_complementary`: When `cfg_ss[2]=1` (differential pair) and
 *      `tx_code=CODE_MAN` (Manchester), `lane_out[1] == ~lane_out[0]` on EVERY
 *      active half-bit (both Phase 0 and Phase 1).
 *      - v0.1 EXPECTED: FAILS (SAT counterexample on Phase 0 of repeated bits,
 *        exposing braavos_bit_engine.v:355-366 bug!)
 *      - v0.2 REQUIREMENT: MUST PROVE (UNSAT).
 *   2. `prop_stuff_uniform_bit_width`: In a 2-tick bit loop (`OUT l0 tsr` + `JMP x--`),
 *      with 5-bit stuffing enabled (`tx_stuff=1, stuff_n=5`), the TX engine must NEVER
 *      emit a 1-tick half-width wire pulse (i.e. whenever `OUT` updates the wire, the
 *      wire holds steady during the subsequent `JMP` tick).
 *      - v0.1 EXPECTED: FAILS (SAT counterexample immediately after 5 identical bits,
 *        where `is_stuff=1` holds `pc_n=pc` and skips `JMP` -> 1-tick half-width pulse!)
 *      - v0.2 REQUIREMENT: MUST PROVE (UNSAT).
 *   3. `prop_nrzi_1tick_bijection`: In a tight 1-tick `.wrap` TX->RX loopback with
 *      NRZI (`tx_code=CODE_NRZI, rx_code=CODE_NRZI, stuff=0`), every transmitted bit
 *      is recovered identically by the RX engine (`rx_word == tx_word`, `rx_err == 0`).
 *      - v0.1 EXPECTED: PROVES (UNSAT) — exact bijection holds when stuffing is off.
 *      - v0.2 REQUIREMENT: MUST PROVE (UNSAT).
 */
`default_nettype none

module formal_coder_bijection (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] sym_tx_byte,
    output wire       prop_diff_man_complementary,
    output wire       prop_stuff_uniform_bit_width,
    output wire       prop_nrzi_1tick_bijection
);
  // ==================================================================
  // Sub-harness A: Differential Manchester TX (cfg_ss[2]=1, CODE_MAN)
  // Program: pc=0: `out l0 tsr` (.wrap at 0, div=1, autopull=1, 8-bit)
  // ==================================================================
  localparam [15:0] INS_OUT_L0_TSR = 16'h4000; // OP_OUT=2, ss=0, dly=0, l0, sub=0(tsr)
  localparam [15:0] INS_JMP_X_0    = 16'h0100; // OP_JMP=0, inv=0, cond=1(x--), target=0
  localparam [15:0] INS_IN_L0_DEC  = 16'h6020; // OP_IN=3, ss=0, dly=0, l0, dec=1

  reg [4:0] step_cnt;
  reg [7:0] latched_byte;
  always @(posedge clk) begin
    if (rst) begin
      step_cnt     <= 5'd0;
      latched_byte <= sym_tx_byte;
    end else if (step_cnt != 5'd31) begin
      step_cnt <= step_cnt + 5'd1;
    end
  end

  // --- Sub-harness A: Differential Manchester ---
  reg        a_we;
  reg [4:0]  a_addr;
  reg [15:0] a_wdata;
  reg        a_start;
  wire [3:0] a_out, a_oe;
  wire [5:0] a_pc;
  wire       a_run;
  wire [15:0] a_rdata;
  wire [19:0] a_insel;
  wire        a_tcv, a_tcb, a_rcv, a_rcb, a_cit, a_cir, a_irq, a_rxa, a_txs;

  always @* begin
    a_we = 1'b0; a_addr = 5'd0; a_wdata = 16'd0; a_start = 1'b0;
    case (step_cnt)
      5'd0: begin a_we = 1'b1; a_addr = 5'd2;  a_wdata = 16'h0000; end // wrap 0..0
      5'd1: begin a_we = 1'b1; a_addr = 5'd5;  a_wdata = 16'h0508; end // tx=8, lsb=1, autopull=1
      5'd2: begin a_we = 1'b1; a_addr = 5'd6;  a_wdata = 16'h0002; end // tx_code=CODE_MAN
      5'd3: begin a_we = 1'b1; a_addr = 5'd7;  a_wdata = 16'h0088; end // l0,l1 oe=1
      5'd4: begin a_we = 1'b1; a_addr = 5'd10; a_wdata = 16'h0004; end // cfg_ss[2]=1 (diff pair)
      5'd5: begin a_we = 1'b1; a_addr = 5'd12; a_wdata = {8'd0, latched_byte}; end // TX FIFO
      5'd6: begin a_start = 1'b1; end
      default: ;
    endcase
  end

  braavos_bit_engine u_man_tx (
      .clk(clk), .rst(rst),
      .csr_we(a_we), .csr_re(1'b0), .csr_addr(a_addr), .csr_wdata(a_wdata), .csr_rdata(a_rdata),
      .g_start(a_start), .g_stop(1'b0),
      .pc_o(a_pc), .running(a_run), .instr(INS_OUT_L0_TSR),
      .lane_in(4'd0), .lane_out(a_out), .lane_oe(a_oe), .lane_in_sel(a_insel),
      .tx_crc_v(a_tcv), .tx_crc_bit(a_tcb), .rx_crc_v(a_rcv), .rx_crc_bit(a_rcb),
      .crc_init_tx(a_cit), .crc_init_rx(a_cir),
      .irq(a_irq), .rx_avail(a_rxa), .tx_space(a_txs)
  );

  // Active after first OUT has updated lanes (step_cnt >= 8 through 22)
  wire a_active = (step_cnt >= 5'd8) && (step_cnt <= 5'd22);
  assign prop_diff_man_complementary = !a_active || (a_out[0] != a_out[1]);

  // ==================================================================
  // Sub-harness B: 2-Tick CAN 5-Bit Stuffing Loop (`OUT` + `JMP x--`)
  // Program:
  //   pc=0: ld x 7         (16'hA007)
  //   pc=1: out l0 tsr     (16'h4000)
  //   pc=2: jmp x-- 1      (16'h0101)
  // ==================================================================
  reg        b_we, b_start;
  reg [4:0]  b_addr;
  reg [15:0] b_wdata;
  wire [3:0] b_out, b_oe;
  wire [5:0] b_pc;
  wire       b_run;
  wire [15:0] b_rdata;
  wire [19:0] b_insel;
  wire        b_tcv, b_tcb, b_rcv, b_rcb, b_cit, b_cir, b_irq, b_rxa, b_txs;
  wire [15:0] b_instr = (b_pc == 6'd0) ? 16'hA007 :
                        (b_pc == 6'd1) ? INS_OUT_L0_TSR :
                        (b_pc == 6'd2) ? 16'h0101 : 16'hC070;

  always @* begin
    b_we = 1'b0; b_addr = 5'd0; b_wdata = 16'd0; b_start = 1'b0;
    case (step_cnt)
      5'd0: begin b_we = 1'b1; b_addr = 5'd2;  b_wdata = 16'h0003; end
      5'd1: begin b_we = 1'b1; b_addr = 5'd5;  b_wdata = 16'h0508; end // tx=8, lsb=1, autopull=1
      // tx_stuff=1 (bit 8), stuff_n=5 => cfg_code[6:4]=4 => 0x0140
      5'd2: begin b_we = 1'b1; b_addr = 5'd6;  b_wdata = 16'h0140; end
      5'd3: begin b_we = 1'b1; b_addr = 5'd7;  b_wdata = 16'h0008; end // l0 oe=1
      5'd4: begin b_we = 1'b1; b_addr = 5'd12; b_wdata = {8'd0, latched_byte}; end
      5'd5: begin b_start = 1'b1; end
      default: ;
    endcase
  end

  braavos_bit_engine u_stuff_tx (
      .clk(clk), .rst(rst),
      .csr_we(b_we), .csr_re(1'b0), .csr_addr(b_addr), .csr_wdata(b_wdata), .csr_rdata(b_rdata),
      .g_start(b_start), .g_stop(1'b0),
      .pc_o(b_pc), .running(b_run), .instr(b_instr),
      .lane_in(4'd0), .lane_out(b_out), .lane_oe(b_oe), .lane_in_sel(b_insel),
      .tx_crc_v(b_tcv), .tx_crc_bit(b_tcb), .rx_crc_v(b_rcv), .rx_crc_bit(b_rcb),
      .crc_init_tx(b_cit), .crc_init_rx(b_cir),
      .irq(b_irq), .rx_avail(b_rxa), .tx_space(b_txs)
  );

  // Track consecutive cycles at b_pc==1 (OUT replaying without executing JMP -> 1-tick half-width stuff bit!)
  reg prev_b_at_out;
  always @(posedge clk) begin
    if (rst) prev_b_at_out <= 1'b0;
    else     prev_b_at_out <= b_run && (b_pc == 6'd1);
  end
  // In a 2-tick (OUT + JMP) loop, every emitted wire bit (normal OR stuffed) MUST take 2 ticks.
  // If b_pc stays at 1 on two consecutive cycles while TX has data, the emitted stuff bit is only 1 tick wide!
  wire b_has_data = (step_cnt >= 5'd7) && (step_cnt <= 5'd23);
  assign prop_stuff_uniform_bit_width = !(b_has_data && prev_b_at_out && (b_pc == 6'd1));

  // ==================================================================
  // Sub-harness C: Tight 1-Tick NRZI TX -> RX Loopback Bijection (no stuff)
  // TX runs pc=0: `out l0 tsr` (NRZI, 8-bit LSB-first, autopull)
  // RX runs pc=0: `in l0 dec`  (NRZI, 8-bit LSB-first, autopush), started 1 cycle after TX
  // ==================================================================
  reg        ct_we, ct_start, cr_we, cr_start;
  reg [4:0]  ct_addr, cr_addr;
  reg [15:0] ct_wdata, cr_wdata;
  wire [3:0] ct_out, ct_oe, cr_out, cr_oe;
  wire [5:0] ct_pc, cr_pc;
  wire       ct_run, cr_run;
  wire [15:0] ct_rdata, cr_rdata;
  wire [19:0] ct_insel, cr_insel;
  wire        ct_tcv, ct_tcb, ct_rcv, ct_rcb, ct_cit, ct_cir, ct_irq, ct_rxa, ct_txs;
  wire        cr_tcv, cr_tcb, cr_rcv, cr_rcb, cr_cit, cr_cir, cr_irq, cr_rxa, cr_txs;

  always @* begin
    ct_we = 1'b0; ct_addr = 5'd0; ct_wdata = 16'd0; ct_start = 1'b0;
    cr_we = 1'b0; cr_addr = 5'd13; cr_wdata = 16'd0; cr_start = 1'b0;
    case (step_cnt)
      5'd0: begin
        ct_we = 1'b1; ct_addr = 5'd2; ct_wdata = 16'h0000;
        cr_we = 1'b1; cr_addr = 5'd2; cr_wdata = 16'h0000;
      end
      5'd1: begin
        ct_we = 1'b1; ct_addr = 5'd5; ct_wdata = 16'h0508; // tx=8, lsb=1, autopull=1
        cr_we = 1'b1; cr_addr = 5'd5; cr_wdata = 16'h0A80; // rx=8, lsb=1, autopush=1
      end
      5'd2: begin
        ct_we = 1'b1; ct_addr = 5'd6; ct_wdata = 16'h0001; // tx_code=NRZI
        cr_we = 1'b1; cr_addr = 5'd6; cr_wdata = 16'h0004; // rx_code=NRZI
      end
      5'd3: begin
        ct_we = 1'b1; ct_addr = 5'd7; ct_wdata = 16'h0008; // l0 oe=1
      end
      5'd4: begin
        ct_we = 1'b1; ct_addr = 5'd12; ct_wdata = {8'd0, latched_byte};
      end
      5'd5: begin
        ct_start = 1'b1; // TX emits bit 0 on cycle 6 (lane_out updates at posedge 6)
      end
      5'd6: begin
        cr_start = 1'b1; // RX samples bit 0 on cycle 7, ..., bit 7 on cycle 14 -> rxf ready cycle 15
      end
      default: ;
    endcase
  end

  braavos_bit_engine u_nrzi_tx (
      .clk(clk), .rst(rst),
      .csr_we(ct_we), .csr_re(1'b0), .csr_addr(ct_addr), .csr_wdata(ct_wdata), .csr_rdata(ct_rdata),
      .g_start(ct_start), .g_stop(1'b0),
      .pc_o(ct_pc), .running(ct_run), .instr(INS_OUT_L0_TSR),
      .lane_in(4'd0), .lane_out(ct_out), .lane_oe(ct_oe), .lane_in_sel(ct_insel),
      .tx_crc_v(ct_tcv), .tx_crc_bit(ct_tcb), .rx_crc_v(ct_rcv), .rx_crc_bit(ct_rcb),
      .crc_init_tx(ct_cit), .crc_init_rx(ct_cir),
      .irq(ct_irq), .rx_avail(ct_rxa), .tx_space(ct_txs)
  );

  braavos_bit_engine u_nrzi_rx (
      .clk(clk), .rst(rst),
      .csr_we(cr_we), .csr_re(1'b0), .csr_addr(cr_addr), .csr_wdata(cr_wdata), .csr_rdata(cr_rdata),
      .g_start(cr_start), .g_stop(1'b0),
      .pc_o(cr_pc), .running(cr_run), .instr(INS_IN_L0_DEC),
      .lane_in({3'd0, ct_out[0]}), .lane_out(cr_out), .lane_oe(cr_oe), .lane_in_sel(cr_insel),
      .tx_crc_v(cr_tcv), .tx_crc_bit(cr_tcb), .rx_crc_v(cr_rcv), .rx_crc_bit(cr_rcb),
      .crc_init_tx(cr_cit), .crc_init_rx(cr_cir),
      .irq(cr_irq), .rx_avail(cr_rxa), .tx_space(cr_txs)
  );

  // At step_cnt == 15, RX FIFO (public CSR 13 = cr_rdata) must equal the symbolic byte transmitted!
  wire nrzi_check_now = (step_cnt == 5'd15);
  assign prop_nrzi_1tick_bijection = !nrzi_check_now || (cr_rxa && (cr_rdata[7:0] == latched_byte));

`ifdef FORMAL
  always @(posedge clk) begin
    if (!rst) begin
      // Always true in v0.1 & v0.2:
      assert(prop_nrzi_1tick_bijection);
      // Fails in v0.1 (known bugs), must prove in v0.2:
`ifdef CHECK_V02_REQUIREMENTS
      assert(prop_diff_man_complementary);
      assert(prop_stuff_uniform_bit_width);
`endif
    end
  end
`endif
endmodule
