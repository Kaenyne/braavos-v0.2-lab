/*
 * SPDX-License-Identifier: Apache-2.0
 * BRAAVOS byte-engine: 16-bit load/store machine, 8 registers (r0 = 0), flags Z C N.
 * Code and data share the SRAM (bus addresses 0x0000-0x01FF); IN/OUT reach the CSR
 * bus (0x8000 | port). Multi-cycle: fetch, then execute, then an optional bus access.
 * See docs/architecture.md section 6 for the ISA.
 */
`default_nettype none

module braavos_byte_engine (
    input  wire        clk,
    input  wire        rst,
    input  wire        run,

    output reg         bus_req,
    output reg         bus_we,
    output reg  [15:0] bus_addr,
    output reg  [15:0] bus_wdata,
    input  wire        bus_gnt,
    input  wire        bus_rvalid,
    input  wire [15:0] bus_rdata,

    input  wire [7:0]  events,
    input  wire        dma_busy_i,  // Suppress speculative fetch-ahead while DMA uses SRAM #3
    output reg         halted,      // one-cycle pulse when HALT executes
    output wire [8:0]  pc_o
);
  localparam S_FETCH = 3'd0, S_FWAIT = 3'd1, S_EXEC = 3'd2, S_MEM = 3'd3, S_MWAIT = 3'd4, S_WAITEV = 3'd5;

  reg [2:0]  state;
  reg [8:0]  pc;
  reg [15:0] ir;
  reg [15:0] r [1:7];
  reg        fz, fc, fn;
  reg [2:0]  ld_rd;
  reg        hlt;           // set by HALT, cleared once run drops
  reg        pf_in_flight;  // 1 when pc+1 fetch-ahead entered the 2-cycle bus pipeline

  assign pc_o = pc;

  wire [3:0] op  = ir[15:12];
  wire [2:0] rd  = ir[11:9];
  wire [2:0] rs  = ir[8:6];
  wire [7:0] i8  = ir[7:0];
  wire [15:0] s6 = {{10{ir[5]}}, ir[5:0]};

  wire [15:0] vd = (rd == 3'd0) ? 16'd0 : r[rd];
  wire [15:0] vs = (rs == 3'd0) ? 16'd0 : r[rs];

  // ALU
  reg  [16:0] alu;
  reg         wr_en, set_flags, set_c;
  reg  [15:0] wr_val;
  always @* begin
    alu = 17'd0; wr_en = 1'b0; wr_val = 16'd0; set_flags = 1'b0; set_c = 1'b0;
    case (op)
      4'd0: begin
        set_flags = 1'b1; wr_en = 1'b1;
        case (ir[2:0])
          3'd0: begin alu = {1'b0, vd} + {1'b0, vs}; set_c = 1'b1; end
          3'd1: begin alu = {1'b0, vd} - {1'b0, vs}; set_c = 1'b1; end
          3'd2: alu = {1'b0, vd & vs};
          3'd3: alu = {1'b0, vd | vs};
          3'd4: alu = {1'b0, vd ^ vs};
          3'd5: alu = {1'b0, vd << vs[3:0]};
          3'd6: alu = {1'b0, vd >> vs[3:0]};
          default: alu = {1'b0, vs};
        endcase
        wr_val = alu[15:0];
      end
      4'd1:  begin alu = {1'b0, vs} + {1'b0, s6}; wr_en = 1'b1; wr_val = alu[15:0]; set_flags = 1'b1; set_c = 1'b1; end
      4'd2:  begin wr_en = 1'b1; wr_val = {8'd0, i8}; end
      4'd3:  begin wr_en = 1'b1; wr_val = {i8, vd[7:0]}; end
      4'd9:  begin wr_en = 1'b1; wr_val = {7'd0, pc}; end                        // JAL link (pc already +1)
      4'd12: begin alu = {1'b0, vd} - {9'd0, i8}; set_flags = 1'b1; set_c = 1'b1; end
      4'd13: begin alu = {1'b0, vd & {8'd0, i8}}; wr_en = 1'b1; wr_val = alu[15:0]; set_flags = 1'b1; end
      4'd14: begin
        alu = ir[4] ? {1'b0, vd >> ir[3:0]} : {1'b0, vd << ir[3:0]};
        wr_en = 1'b1; wr_val = alu[15:0]; set_flags = 1'b1;
      end
      default: ;
    endcase
  end

  reg br_taken;
  always @* begin
    case (ir[11:8])
      4'd0: br_taken = 1'b1;
      4'd1: br_taken = fz;
      4'd2: br_taken = ~fz;
      4'd3: br_taken = fc;
      4'd4: br_taken = ~fc;
      4'd5: br_taken = fn;
      4'd6: br_taken = ~fn;
      default: br_taken = 1'b0;
    endcase
  end

  wire [8:0] pc_plus1     = pc + 9'd1;
  wire [8:0] br_target_pc = pc + {i8[7], i8};

  integer i;
  always @(posedge clk) begin
    if (rst) begin
      state <= S_FETCH; pc <= 9'd0; ir <= 16'd0;
      fz <= 1'b0; fc <= 1'b0; fn <= 1'b0; ld_rd <= 3'd0;
      bus_req <= 1'b0; bus_we <= 1'b0; bus_addr <= 16'd0; bus_wdata <= 16'd0;
      halted <= 1'b0; hlt <= 1'b0; pf_in_flight <= 1'b0;
      for (i = 1; i < 8; i = i + 1) r[i] <= 16'd0;
    end else begin
      halted <= 1'b0;
      if (!run) hlt <= 1'b0;
      case (state)
        S_FETCH: begin
          pf_in_flight <= 1'b0;
          if (bus_req && bus_gnt) begin
            bus_req <= 1'b0;
            state   <= S_FWAIT;
          end else if (run && !hlt) begin
            bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc};
          end else begin
            bus_req <= 1'b0;
          end
        end
        S_FWAIT: begin
          if (bus_rvalid) begin
            ir           <= bus_rdata;
            pc           <= pc_plus1;
            bus_req      <= 1'b0;
            pf_in_flight <= bus_req && bus_gnt;
            state        <= S_EXEC;
          end else if (bus_req && bus_gnt) begin
            bus_req      <= 1'b0;
            pf_in_flight <= 1'b1;
          end else if (!bus_req && !pf_in_flight && run && !hlt && !dma_busy_i) begin
            // Overlap fetch-ahead of pc+1 with 2-cycle SRAM read latency of pc
            bus_req  <= 1'b1;
            bus_we   <= 1'b0;
            bus_addr <= {7'd0, pc_plus1};
          end else if (!run || hlt) begin
            bus_req  <= 1'b0;
          end
        end
        S_EXEC: begin
          pf_in_flight <= 1'b0;
          if (wr_en && rd != 3'd0 && op != 4'd9) r[rd] <= wr_val;
          if (set_flags) begin
            fz <= (alu[15:0] == 16'd0);
            fn <= alu[15];
            if (set_c) fc <= alu[16];
          end
          case (op)
            4'd4: begin bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= vs + s6; ld_rd <= rd; state <= S_MEM; end
            4'd5: begin bus_req <= 1'b1; bus_we <= 1'b1; bus_addr <= vs + s6; bus_wdata <= vd; state <= S_MEM; end
            4'd6: begin bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {8'h80, i8}; ld_rd <= rd; state <= S_MEM; end
            4'd7: begin bus_req <= 1'b1; bus_we <= 1'b1; bus_addr <= {8'h80, i8}; bus_wdata <= vd; state <= S_MEM; end
            4'd8: begin
              if (br_taken) begin
                pc <= br_target_pc;
                if (run && !hlt && !dma_busy_i) begin
                  bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, br_target_pc};
                end
                state <= S_FETCH;
              end else if (run && !hlt) begin
                if (pf_in_flight) begin
                  if (!dma_busy_i) begin
                    bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc_plus1};
                  end
                  state <= S_FWAIT;
                end else begin
                  if (!dma_busy_i) begin
                    bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc};
                  end
                  state <= S_FETCH;
                end
              end else begin
                state <= S_FETCH;
              end
            end
            4'd9: begin
              if (rd != 3'd0) r[rd] <= {7'd0, pc};
              pc <= ir[8:0];
              if (run && !hlt && !dma_busy_i) begin
                bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, ir[8:0]};
              end
              state <= S_FETCH;
            end
            4'd10: begin
              pc <= vs[8:0];
              if (run && !hlt && !dma_busy_i) begin
                bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, vs[8:0]};
              end
              state <= S_FETCH;
            end
            4'd11: state <= S_WAITEV;
            4'd15: begin
              if (ir[0]) begin
                halted <= 1'b1; hlt <= 1'b1;
                state  <= S_FETCH;
              end else if (run && !hlt) begin
                if (pf_in_flight) begin
                  if (!dma_busy_i) begin
                    bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc_plus1};
                  end
                  state <= S_FWAIT;
                end else begin
                  if (!dma_busy_i) begin
                    bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc};
                  end
                  state <= S_FETCH;
                end
              end else begin
                state <= S_FETCH;
              end
            end
            default: begin
              if (run && !hlt) begin
                if (pf_in_flight) begin
                  if (!dma_busy_i) begin
                    bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc_plus1};
                  end
                  state <= S_FWAIT;
                end else begin
                  if (!dma_busy_i) begin
                    bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc};
                  end
                  state <= S_FETCH;
                end
              end else begin
                state <= S_FETCH;
              end
            end
          endcase
        end
        S_MEM: begin
          if (bus_gnt) begin
            bus_req <= 1'b0;
            state   <= bus_we ? S_FETCH : S_MWAIT;
          end
        end
        S_MWAIT: begin
          if (bus_rvalid) begin
            if (ld_rd != 3'd0) r[ld_rd] <= bus_rdata;
            fz <= (bus_rdata == 16'd0);
            fn <= bus_rdata[15];
            if (run && !hlt && !dma_busy_i) begin
              bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc};
            end
            state <= S_FETCH;
          end
        end
        default: begin // S_WAITEV
          if ((events & i8) != 8'd0) begin
            if (run && !hlt && !dma_busy_i) begin
              bus_req <= 1'b1; bus_we <= 1'b0; bus_addr <= {7'd0, pc};
            end
            state <= S_FETCH;
          end
        end
      endcase
    end
  end
endmodule
