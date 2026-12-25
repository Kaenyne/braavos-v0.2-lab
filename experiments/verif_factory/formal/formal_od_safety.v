/*
 * SPDX-License-Identifier: Apache-2.0
 * Formal Property Pack 1: Open-Drain Electrical Safety for braavos_bit_engine.
 *
 * Black-box architecture-independent harness (works on v0.1 & drops onto v0.2):
 * tracks `cfg_lane` writes on CSR offset 7 (the engine's lane config register)
 * and proves that for every lane i in 0..3, whenever open-drain mode is enabled
 * (`cfg_lane[4*i + 0] == 1`), the engine NEVER actively drives the pad HIGH:
 *     assert(!(lane_oe[i] & lane_out[i]))
 * across ALL reachable states, instruction streams, and CSR sequences.
 */
`default_nettype none

module formal_od_safety (
    input  wire        clk,
    input  wire        rst,
    input  wire        csr_we,
    input  wire        csr_re,
    input  wire [4:0]  csr_addr,
    input  wire [15:0] csr_wdata,
    input  wire        g_start,
    input  wire        g_stop,
    input  wire [15:0] instr,
    input  wire [3:0]  lane_in,
    output wire        prop_od_no_drive_high
);
  wire [15:0] csr_rdata;
  wire [5:0]  pc_o;
  wire        running;
  wire [3:0]  lane_out;
  wire [3:0]  lane_oe;
  wire [19:0] lane_in_sel;
  wire        tx_crc_v, tx_crc_bit, rx_crc_v, rx_crc_bit, crc_init_tx, crc_init_rx;
  wire        irq, rx_avail, tx_space;

  braavos_bit_engine dut (
      .clk(clk), .rst(rst),
      .csr_we(csr_we), .csr_re(csr_re), .csr_addr(csr_addr),
      .csr_wdata(csr_wdata), .csr_rdata(csr_rdata),
      .g_start(g_start), .g_stop(g_stop),
      .pc_o(pc_o), .running(running), .instr(instr),
      .lane_in(lane_in), .lane_out(lane_out), .lane_oe(lane_oe),
      .lane_in_sel(lane_in_sel),
      .tx_crc_v(tx_crc_v), .tx_crc_bit(tx_crc_bit),
      .rx_crc_v(rx_crc_v), .rx_crc_bit(rx_crc_bit),
      .crc_init_tx(crc_init_tx), .crc_init_rx(crc_init_rx),
      .irq(irq), .rx_avail(rx_avail), .tx_space(tx_space)
  );

  // Black-box shadow of CSR offset 7 (E_LANECFG) open-drain bits [0,4,8,12]
  reg       seen_rst;
  reg [3:0] shadow_od;
  always @(posedge clk) begin
    if (rst) begin
      seen_rst  <= 1'b1;
      shadow_od <= 4'b0000;
    end else if (csr_we && csr_addr == 5'd7) begin
      shadow_od <= {csr_wdata[12], csr_wdata[8], csr_wdata[4], csr_wdata[0]};
    end
  end

  // Electrical safety: whenever open-drain is enabled on lane i, NEVER drive HIGH (oe & out == 0)
  wire [3:0] lane_safe = ~shadow_od | ~(lane_oe & lane_out);
  assign prop_od_no_drive_high = !seen_rst || (&lane_safe);

`ifdef FORMAL
  initial begin
    seen_rst  = 1'b0;
    shadow_od = 4'b0000;
  end

  always @(posedge clk) begin
    if (seen_rst) begin
      assert(prop_od_no_drive_high);
      // Cover: confirm both pull-low and hi-Z release states are reachable under OD
      cover(shadow_od[0] && lane_oe[0] && !lane_out[0]);
      cover(shadow_od[0] && !lane_oe[0]);
    end
  end
`endif
endmodule
