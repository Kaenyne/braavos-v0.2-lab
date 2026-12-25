/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Extension 4 — Zero-Cycle Hardware Bit-Reverser + Programmable
 *                           4B/5B & 5B/4B Stream Codec / Scrambler Unit
 *
 * Resource-shared single combinational datapath directly accessible by BOTH:
 *   - Bit-Threads (fast_sel=1: zero-cycle fast_op/fast_din -> fast_dout + 1b/clk PRBS stream)
 *   - Byte-Engine (fast_sel=0: zero-cycle CSR readback on csr_din_reg + 8b/clk PRBS step)
 *
 * Capabilities:
 *   1. Zero-Cycle Bit/Nibble Reorder:
 *        - 16-bit full bit-reverse, dual 8-bit bit-reverse, nibble-swap, byte-swap
 *   2. Zero-Cycle IEEE 802.3 / 100BASE-TX / FDDI / USB-PD 4B/5B <-> 5B/4B Codec:
 *        - Encodes 2 nibbles -> 10 bits (or 1-2 special K-symbols: J,K,T,R,I,H,Q,S)
 *        - Decodes 10 bits -> 2 nibbles + per-symbol {err, is_k} flags
 *   3. Zero-Cycle Programmable 16 x 6-bit Symbol-Mapping LUT (Encode + Reverse Decode):
 *        - Dual-nibble forward lookup: {lut[din[7:4]], lut[din[3:0]]} (12-bit result)
 *        - 6-bit reverse content-addressable lookup: {hit, idx[3:0]}
 *   4. Dual-Mode 7-bit / 15-bit PRBS Scrambler / Descrambler:
 *        - PRBS-7  (x^7  + x^6  + 1) and PRBS-15 (x^15 + x^14 + 1)
 *        - Both additive (synchronous) and self-synchronizing scrambler/descrambler
 *        - 1-bit/cycle Bit-Thread stream port + 8-bit/cycle Byte-Engine parallel step
 *
 * CSR Map (9-bit offset from 0x8000, range 0x140..0x14C):
 *   0x140 : EXT4_CODEC_DIN    [15:0] operand register (for Byte-Engine CSR access)
 *   0x141 : EXT4_CODEC_REV16  [15:0] (RO) 16-bit bit-reversed operand
 *   0x142 : EXT4_CODEC_REV8   [15:0] (RO) dual 8-bit bit-reversed operand
 *   0x143 : EXT4_CODEC_NSWAP  [15:0] (RO) per-byte nibble-swapped operand
 *   0x144 : EXT4_CODEC_ENC5B  [9:0]  (RO) 4B/5B encoded symbol(s) (din[8]=K, din[9]=dual-K)
 *   0x145 : EXT4_CODEC_DEC5B  [15:0] (RO) {err_hi, k_hi, err_lo, k_lo, 4'd0, nib_hi, nib_lo}
 *   0x146 : EXT4_CODEC_LUT_E  [11:0] (RO) dual 16x6 LUT encode {lut[din[7:4]], lut[din[3:0]]}
 *   0x147 : EXT4_CODEC_LUT_D  [4:0]  (RO) reverse 6-bit LUT decode {hit, idx[3:0]} of din[5:0]
 *   0x148 : EXT4_LUT_WR       [9:6] idx, [5:0] 6-bit value (write programs lut[idx])
 *   0x149 : EXT4_SCRAM_CTRL   [0] prbs15, [1] self_sync, [2] descram, [3] load_seed (W1P)
 *   0x14A : EXT4_SCRAM_SEED   [14:0] LFSR seed (reset 15'h7FFF; [15]=load immediately)
 *   0x14B : EXT4_SCRAM_DATA   (W) [7:0] parallel 8-bit step; (R) {lfsr[7:0], scram_out[7:0]}
 *   0x14C : EXT4_SCRAM_STATE  [14:0] (RO) current LFSR state
 */
`default_nettype none

module ext4_stream_codec_lut (
    input  wire        clk,
    input  wire        rst,

    // -------------------------------------------------------------------------
    // Direct Zero-Cycle Bit-Thread / Fast Datapath Port (time-shared codec core)
    // -------------------------------------------------------------------------
    input  wire        fast_sel,      // 1 = select fast_din for Bit-Thread; 0 = csr_din_reg
    input  wire [2:0]  fast_op,       // 0=REV16,1=REV8,2=NSWAP,3=ENC5B,4=DEC5B,5=LUT_E,6=LUT_D,7=BSWAP
    input  wire [15:0] fast_din,
    output reg  [15:0] fast_dout,

    // Direct 1-bit/cycle Bit-Thread PRBS Stream Scrambler/Descrambler Port
    input  wire        bt_scram_en,   // Assert 1 cycle to advance LFSR by 1 bit
    input  wire        bt_scram_din,  // Input bit from Bit-Thread TX or RX
    output wire        bt_scram_dout, // Zero-cycle scrambled/descrambled output bit

    // Shared 16-bit CSR bus (9-bit offset from 0x8000)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit
);

  localparam [8:0] CSR_EXT4_CODEC_DIN   = 9'h140;
  localparam [8:0] CSR_EXT4_CODEC_REV16 = 9'h141;
  localparam [8:0] CSR_EXT4_CODEC_REV8  = 9'h142;
  localparam [8:0] CSR_EXT4_CODEC_NSWAP = 9'h143;
  localparam [8:0] CSR_EXT4_CODEC_ENC5B = 9'h144;
  localparam [8:0] CSR_EXT4_CODEC_DEC5B = 9'h145;
  localparam [8:0] CSR_EXT4_CODEC_LUT_E = 9'h146;
  localparam [8:0] CSR_EXT4_CODEC_LUT_D = 9'h147;
  localparam [8:0] CSR_EXT4_LUT_WR      = 9'h148;
  localparam [8:0] CSR_EXT4_SCRAM_CTRL  = 9'h149;
  localparam [8:0] CSR_EXT4_SCRAM_SEED  = 9'h14A;
  localparam [8:0] CSR_EXT4_SCRAM_DATA  = 9'h14B;
  localparam [8:0] CSR_EXT4_SCRAM_STATE = 9'h14C;

  // =========================================================================
  // Pure Combinational Helper Functions (4B/5B & 5B/4B IEEE 802.3 / FDDI)
  // =========================================================================
  function [4:0] enc_4b5b_data;
    input [3:0] nib;
    begin
      case (nib)
        4'h0: enc_4b5b_data = 5'b11110;
        4'h1: enc_4b5b_data = 5'b01001;
        4'h2: enc_4b5b_data = 5'b10100;
        4'h3: enc_4b5b_data = 5'b10101;
        4'h4: enc_4b5b_data = 5'b01010;
        4'h5: enc_4b5b_data = 5'b01011;
        4'h6: enc_4b5b_data = 5'b01110;
        4'h7: enc_4b5b_data = 5'b01111;
        4'h8: enc_4b5b_data = 5'b10010;
        4'h9: enc_4b5b_data = 5'b10011;
        4'hA: enc_4b5b_data = 5'b10110;
        4'hB: enc_4b5b_data = 5'b10111;
        4'hC: enc_4b5b_data = 5'b11010;
        4'hD: enc_4b5b_data = 5'b11011;
        4'hE: enc_4b5b_data = 5'b11100;
        4'hF: enc_4b5b_data = 5'b11101;
      endcase
    end
  endfunction

  // Special K-symbols: 0=J, 1=K, 2=T, 3=R, 4=I, 5=H, 6=Q, 7=S
  function [4:0] enc_4b5b_ksym;
    input [2:0] kcode;
    begin
      case (kcode)
        3'd0: enc_4b5b_ksym = 5'b11000; // J (SSD1)
        3'd1: enc_4b5b_ksym = 5'b10001; // K (SSD2)
        3'd2: enc_4b5b_ksym = 5'b01101; // T (ESD1)
        3'd3: enc_4b5b_ksym = 5'b00111; // R (ESD2 / Reset)
        3'd4: enc_4b5b_ksym = 5'b11111; // I (Idle)
        3'd5: enc_4b5b_ksym = 5'b00100; // H (Halt / Error)
        3'd6: enc_4b5b_ksym = 5'b00000; // Q (Quiet)
        3'd7: enc_4b5b_ksym = 5'b11001; // S (Set)
      endcase
    end
  endfunction

  // Returns {err, is_k, val[3:0]} (6 bits)
  function [5:0] dec_5b4b_sym;
    input [4:0] sym;
    begin
      case (sym)
        5'b11110: dec_5b4b_sym = {1'b0, 1'b0, 4'h0};
        5'b01001: dec_5b4b_sym = {1'b0, 1'b0, 4'h1};
        5'b10100: dec_5b4b_sym = {1'b0, 1'b0, 4'h2};
        5'b10101: dec_5b4b_sym = {1'b0, 1'b0, 4'h3};
        5'b01010: dec_5b4b_sym = {1'b0, 1'b0, 4'h4};
        5'b01011: dec_5b4b_sym = {1'b0, 1'b0, 4'h5};
        5'b01110: dec_5b4b_sym = {1'b0, 1'b0, 4'h6};
        5'b01111: dec_5b4b_sym = {1'b0, 1'b0, 4'h7};
        5'b10010: dec_5b4b_sym = {1'b0, 1'b0, 4'h8};
        5'b10011: dec_5b4b_sym = {1'b0, 1'b0, 4'h9};
        5'b10110: dec_5b4b_sym = {1'b0, 1'b0, 4'hA};
        5'b10111: dec_5b4b_sym = {1'b0, 1'b0, 4'hB};
        5'b11010: dec_5b4b_sym = {1'b0, 1'b0, 4'hC};
        5'b11011: dec_5b4b_sym = {1'b0, 1'b0, 4'hD};
        5'b11100: dec_5b4b_sym = {1'b0, 1'b0, 4'hE};
        5'b11101: dec_5b4b_sym = {1'b0, 1'b0, 4'hF};
        // Special K-symbols
        5'b11000: dec_5b4b_sym = {1'b0, 1'b1, 4'h0}; // J
        5'b10001: dec_5b4b_sym = {1'b0, 1'b1, 4'h1}; // K
        5'b01101: dec_5b4b_sym = {1'b0, 1'b1, 4'h2}; // T
        5'b00111: dec_5b4b_sym = {1'b0, 1'b1, 4'h3}; // R
        5'b11111: dec_5b4b_sym = {1'b0, 1'b1, 4'h4}; // I
        5'b00100: dec_5b4b_sym = {1'b0, 1'b1, 4'h5}; // H
        5'b00000: dec_5b4b_sym = {1'b0, 1'b1, 4'h6}; // Q
        5'b11001: dec_5b4b_sym = {1'b0, 1'b1, 4'h7}; // S
        default:  dec_5b4b_sym = {1'b1, 1'b0, 4'h0}; // Invalid 5B symbol
      endcase
    end
  endfunction

  function [15:0] rev16_fn;
    input [15:0] x;
    integer b;
    begin
      for (b = 0; b < 16; b = b + 1)
        rev16_fn[b] = x[15 - b];
    end
  endfunction

  function [15:0] rev8_dual_fn;
    input [15:0] x;
    integer b;
    begin
      for (b = 0; b < 8; b = b + 1) begin
        rev8_dual_fn[b]     = x[7 - b];
        rev8_dual_fn[8 + b] = x[15 - b];
      end
    end
  endfunction

  // =========================================================================
  // Programmable 16 x 6-bit Symbol-Mapping LUT & CSR Operand Register
  // =========================================================================
  reg [15:0] csr_din_reg;
  reg [5:0]  sym_lut [0:15];
  reg [9:0]  lut_wr_last;

  // =========================================================================
  // Single Shared Zero-Cycle Codec Core (shared by Bit-Threads & Byte-Engine)
  // =========================================================================
  wire [15:0] op_din   = fast_sel ? fast_din : csr_din_reg;

  wire [15:0] op_rev16 = rev16_fn(op_din);
  wire [15:0] op_rev8  = rev8_dual_fn(op_din);
  wire [15:0] op_nswap = {op_din[11:8], op_din[15:12], op_din[3:0], op_din[7:4]};
  wire [15:0] op_bswap = {op_din[7:0], op_din[15:8]};

  wire [4:0]  op_enc_lo = op_din[8] ? enc_4b5b_ksym(op_din[2:0])
                                    : enc_4b5b_data(op_din[3:0]);
  wire [4:0]  op_enc_hi = op_din[8] ? (op_din[9] ? enc_4b5b_ksym(op_din[6:4]) : 5'd0)
                                    : enc_4b5b_data(op_din[7:4]);
  wire [15:0] op_enc5b  = {6'd0, op_enc_hi, op_enc_lo};

  wire [5:0]  op_dec_lo = dec_5b4b_sym(op_din[4:0]);
  wire [5:0]  op_dec_hi = dec_5b4b_sym(op_din[9:5]);
  wire [15:0] op_dec5b  = {op_dec_hi[5], op_dec_hi[4], op_dec_lo[5], op_dec_lo[4],
                           4'd0, op_dec_hi[3:0], op_dec_lo[3:0]};

  wire [15:0] op_lut_e  = {4'd0, sym_lut[op_din[7:4]], sym_lut[op_din[3:0]]};

  wire [15:0] sym_lut_match;
  genvar gl;
  generate
    for (gl = 0; gl < 16; gl = gl + 1) begin : g_sym_lut_match
      assign sym_lut_match[gl] = (sym_lut[gl] == op_din[5:0]);
    end
  endgenerate

  reg         op_lut_d_hit;
  reg [3:0]   op_lut_d_idx;
  integer     li;
  always @* begin
    op_lut_d_hit = 1'b0;
    op_lut_d_idx = 4'd0;
    for (li = 15; li >= 0; li = li - 1) begin
      if (sym_lut_match[li]) begin
        op_lut_d_hit = 1'b1;
        op_lut_d_idx = li[3:0];
      end
    end
  end
  wire [15:0] op_lut_d = {11'd0, op_lut_d_hit, op_lut_d_idx};

  // Direct zero-cycle Bit-Thread fast_dout mux
  always @* begin
    case (fast_op)
      3'd0: fast_dout = op_rev16;
      3'd1: fast_dout = op_rev8;
      3'd2: fast_dout = op_nswap;
      3'd3: fast_dout = op_enc5b;
      3'd4: fast_dout = op_dec5b;
      3'd5: fast_dout = op_lut_e;
      3'd6: fast_dout = op_lut_d;
      3'd7: fast_dout = op_bswap;
    endcase
  end

  // =========================================================================
  // PRBS-7 / PRBS-15 Scrambler & Descrambler (1-bit stream + 8-bit parallel)
  //   PRBS-7 : x^7  + x^6  + 1  (taps lfsr[6] ^ lfsr[5])
  //   PRBS-15: x^15 + x^14 + 1  (taps lfsr[14] ^ lfsr[13])
  // =========================================================================
  reg        scram_prbs15;
  reg        scram_self_sync;
  reg        scram_descram;
  reg [14:0] scram_seed;
  reg [14:0] lfsr;
  reg [7:0]  scram_byte_out;

  // 1-bit combinational step for Bit-Thread port
  wire bt_prbs_bit = scram_prbs15 ? (lfsr[14] ^ lfsr[13]) : (lfsr[6] ^ lfsr[5]);
  assign bt_scram_dout = bt_scram_din ^ bt_prbs_bit;
  wire bt_fb_bit   = scram_self_sync ? (scram_descram ? bt_scram_din : bt_scram_dout)
                                     : bt_prbs_bit;
  wire [14:0] lfsr_next_1b = {lfsr[13:0], bt_fb_bit};

  // 8-bit unrolled combinational step for Byte-Engine CSR_EXT4_SCRAM_DATA write (MSB-first)
  reg [14:0] lfsr_step8;
  reg [7:0]  byte_step8;
  integer    sb;
  reg        s_prbs, s_in, s_out, s_fb;

  always @* begin
    lfsr_step8 = lfsr;
    byte_step8 = 8'd0;
    for (sb = 7; sb >= 0; sb = sb - 1) begin
      s_in           = csr_wdata[sb];
      s_prbs         = scram_prbs15 ? (lfsr_step8[14] ^ lfsr_step8[13])
                                    : (lfsr_step8[6]  ^ lfsr_step8[5]);
      s_out          = s_in ^ s_prbs;
      s_fb           = scram_self_sync ? (scram_descram ? s_in : s_out) : s_prbs;
      byte_step8[sb] = s_out;
      lfsr_step8     = {lfsr_step8[13:0], s_fb};
    end
  end

  // =========================================================================
  // CSR Read Mux
  // =========================================================================
  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;
    case (ca)
      CSR_EXT4_CODEC_DIN:   begin csr_hit = 1'b1; csr_rdata = csr_din_reg; end
      CSR_EXT4_CODEC_REV16: begin csr_hit = 1'b1; csr_rdata = op_rev16; end
      CSR_EXT4_CODEC_REV8:  begin csr_hit = 1'b1; csr_rdata = op_rev8; end
      CSR_EXT4_CODEC_NSWAP: begin csr_hit = 1'b1; csr_rdata = op_nswap; end
      CSR_EXT4_CODEC_ENC5B: begin csr_hit = 1'b1; csr_rdata = op_enc5b; end
      CSR_EXT4_CODEC_DEC5B: begin csr_hit = 1'b1; csr_rdata = op_dec5b; end
      CSR_EXT4_CODEC_LUT_E: begin csr_hit = 1'b1; csr_rdata = op_lut_e; end
      CSR_EXT4_CODEC_LUT_D: begin csr_hit = 1'b1; csr_rdata = op_lut_d; end
      CSR_EXT4_LUT_WR:      begin csr_hit = 1'b1; csr_rdata = {6'd0, lut_wr_last}; end
      CSR_EXT4_SCRAM_CTRL:  begin csr_hit = 1'b1; csr_rdata = {13'd0, scram_descram, scram_self_sync, scram_prbs15}; end
      CSR_EXT4_SCRAM_SEED:  begin csr_hit = 1'b1; csr_rdata = {1'b0, scram_seed}; end
      CSR_EXT4_SCRAM_DATA:  begin csr_hit = 1'b1; csr_rdata = {lfsr[7:0], scram_byte_out}; end
      CSR_EXT4_SCRAM_STATE: begin csr_hit = 1'b1; csr_rdata = {1'b0, lfsr}; end
      default: ;
    endcase
  end

  // =========================================================================
  // Sequential Registers (LUT, Scrambler LFSR, CSR Writes)
  // =========================================================================
  integer idx;
  always @(posedge clk) begin
    if (rst) begin
      csr_din_reg     <= 16'd0;
      lut_wr_last     <= 10'd0;
      scram_prbs15    <= 1'b0;
      scram_self_sync <= 1'b0;
      scram_descram   <= 1'b0;
      scram_seed      <= 15'h7FFF;
      lfsr            <= 15'h7FFF;
      scram_byte_out  <= 8'd0;
      for (idx = 0; idx < 16; idx = idx + 1) begin
        sym_lut[idx] <= {2'b00, idx[3:0]};
      end
    end else begin
      if (bt_scram_en) begin
        lfsr <= lfsr_next_1b;
      end

      if (csr_we) begin
        case (ca)
          CSR_EXT4_CODEC_DIN: csr_din_reg <= csr_wdata;
          CSR_EXT4_LUT_WR: begin
            sym_lut[csr_wdata[9:6]] <= csr_wdata[5:0];
            lut_wr_last             <= csr_wdata[9:0];
          end
          CSR_EXT4_SCRAM_CTRL: begin
            scram_prbs15    <= csr_wdata[0];
            scram_self_sync <= csr_wdata[1];
            scram_descram   <= csr_wdata[2];
            if (csr_wdata[3])
              lfsr <= (scram_seed == 15'd0) ? 15'h7FFF : scram_seed;
          end
          CSR_EXT4_SCRAM_SEED: begin
            scram_seed <= (csr_wdata[14:0] == 15'd0) ? 15'h7FFF : csr_wdata[14:0];
            if (csr_wdata[15])
              lfsr <= (csr_wdata[14:0] == 15'd0) ? 15'h7FFF : csr_wdata[14:0];
          end
          CSR_EXT4_SCRAM_DATA: begin
            lfsr           <= lfsr_step8;
            scram_byte_out <= byte_step8;
          end
          default: ;
        endcase
      end
    end
  end

endmodule
`default_nettype wire
