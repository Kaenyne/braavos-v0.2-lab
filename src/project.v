/*
 * Copyright (c) 2026 BRAAVOS team
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS: dual-plane reprogrammable protocol emulator.
 * Top level: host SPI port, CSR bus, bit-program bank, 4 bit-engines, CRC units,
 * mailbox, pin crossbar, byte-engine and its SRAM. See docs/architecture.md.
 */
`default_nettype none

module tt_um_lucasew0_braavos (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
  localparam [15:0] CHIP_ID = 16'hC401;   // BRAAVOS, architecture revision 1

  // ------------------------------------------------------------------
  // Reset and input synchronisers
  // ------------------------------------------------------------------
  reg rst_a, rst;
  always @(posedge clk) begin
    rst_a <= ~rst_n;
    rst   <= rst_a;
  end

  reg [7:0] ui_s1, ui_s2, uio_s1, uio_s2;
  always @(posedge clk) begin
    ui_s1  <= ui_in;  ui_s2  <= ui_s1;
    uio_s1 <= uio_in; uio_s2 <= uio_s1;
  end

  // ------------------------------------------------------------------
  // Host port
  // ------------------------------------------------------------------
  wire        h_req, h_we, h_spec;
  wire [15:0] h_addr, h_wdata;
  wire        h_miso;
  wire        bus_rvalid;
  wire [15:0] bus_rdata;
  reg         rd_by_be2;      // the read returning now was issued by the byte-engine

  braavos_host_spi u_host (
      .clk(clk), .rst(rst),
      .sck(ui_s2[7]), .csn(ui_s2[6]), .mosi(ui_s2[5]), .miso(h_miso),
      .bus_req(h_req), .bus_we(h_we), .bus_addr(h_addr), .bus_wdata(h_wdata), .bus_spec(h_spec),
      .bus_rvalid(bus_rvalid & ~rd_by_be2), .bus_rdata(bus_rdata)
  );

  // ------------------------------------------------------------------
  // Byte-engine
  // ------------------------------------------------------------------
  wire        be_req, be_we;
  wire [15:0] be_addr, be_wdata;
  wire        be_gnt = be_req & ~h_req;           // host wins
  wire [7:0]  be_events;
  reg         be_run, be_rst_req;
  wire        be_halted;
  wire [8:0]  be_pc;

  braavos_byte_engine u_be (
      .clk(clk), .rst(rst | be_rst_req), .run(be_run),
      .bus_req(be_req), .bus_we(be_we), .bus_addr(be_addr), .bus_wdata(be_wdata),
      .bus_gnt(be_gnt), .bus_rvalid(bus_rvalid & rd_by_be2), .bus_rdata(bus_rdata),
      .events(be_events), .dma_busy_i(1'b0), .halted(be_halted), .pc_o(be_pc)
  );

  // ------------------------------------------------------------------
  // Shared bus (one access per cycle, fixed 2-cycle read latency)
  // ------------------------------------------------------------------
  wire        b_req   = h_req | be_gnt;
  wire        b_we    = h_req ? h_we    : be_we;
  wire [15:0] b_addr  = h_req ? h_addr  : be_addr;
  wire [15:0] b_wdata = h_req ? h_wdata : be_wdata;
  wire        b_by_be = ~h_req;

  wire sel_sram = (b_addr[15:14] == 2'b00);
  wire sel_bank = (b_addr[15:14] == 2'b01);
  wire sel_csr  = (b_addr[15:14] == 2'b10);

  wire       csr_we = b_req & b_we  & sel_csr;
  wire       csr_re = b_req & ~b_we & sel_csr & ~(h_req & h_spec);   // side-effecting reads
  wire [7:0] ca     = b_addr[7:0];
  wire [3:0] pidx   = ca[3:0] - 4'd2;    // output pin select, CSR 0x82 + pin

  // ------------------------------------------------------------------
  // SRAM (inputs registered, as the macro requires)
  // ------------------------------------------------------------------
  reg         sram_men, sram_wen;
  reg  [8:0]  sram_addr;
  reg  [15:0] sram_din;
  wire [15:0] sram_dout;

  always @(posedge clk) begin
    if (rst) begin
      sram_men <= 1'b0; sram_wen <= 1'b0; sram_addr <= 9'd0; sram_din <= 16'd0;
    end else begin
      sram_men  <= b_req & sel_sram;
      sram_wen  <= b_req & sel_sram & b_we;
      sram_addr <= b_addr[8:0];
      sram_din  <= b_wdata;
    end
  end

  RM_IHPSG13_1P_512x16_c2_bm_bist sram (
      .A_CLK      (clk),
      .A_MEN      (sram_men),
      .A_WEN      (sram_wen),
      .A_REN      (~sram_wen),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout),
      .A_BM       (16'hFFFF),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // ------------------------------------------------------------------
  // Bit-program stores: 32 x 16 per engine. The host reads a store back through the engine's
  // fetch port, so only while that engine is halted. The read address is registered, which keeps
  // the shared bus off the fetch and execute path; the data joins the read pipeline in its second stage.
  // ------------------------------------------------------------------
  wire [3:0]  e_running;
  wire [5:0]  e_pc    [0:3];
  wire [15:0] e_instr [0:3];
  reg  [6:0]  bank_raddr;
  reg         rd_bank1;
  always @(posedge clk) begin
    bank_raddr <= b_addr[6:0];
    rd_bank1   <= sel_bank;
  end
  genvar gs;
  generate
    for (gs = 0; gs < 4; gs = gs + 1) begin : g_store
      braavos_store u_store (
          .clk(clk), .we(b_req & b_we & sel_bank & (b_addr[13:7] == 7'd0) & (b_addr[6:5] == gs)),
          .waddr(b_addr[4:0]), .wdata(b_wdata),
          .raddr(e_running[gs] ? e_pc[gs][4:0] : bank_raddr[4:0]), .rdata(e_instr[gs])
      );
    end
  endgenerate

  // ------------------------------------------------------------------
  // Bit-engines
  // ------------------------------------------------------------------
  wire [15:0] e_rdata [0:3];
  wire [3:0]  e_out   [0:3];
  wire [3:0]  e_oe    [0:3];
  wire [19:0] e_isel  [0:3];
  wire [3:0]  e_lin   [0:3];
  wire [3:0]  tx_v, tx_b, rx_v, rx_b, ini_tx, ini_rx, e_irq, e_rxa, e_txs;
  reg  [3:0]  g_start, g_stop;

  // Input sources for the lane crossbar
  wire [5:0]  uo_proto;
  wire [31:0] src_vec = {11'd0, ui_s2[4:0], 2'd0, uo_proto, uio_s2};

  genvar ge;
  generate
    for (ge = 0; ge < 4; ge = ge + 1) begin : g_eng
      assign e_lin[ge] = { src_vec[e_isel[ge][19:15]], src_vec[e_isel[ge][14:10]],
                           src_vec[e_isel[ge][9:5]],   src_vec[e_isel[ge][4:0]] };
      braavos_bit_engine u_eng (
          .clk(clk), .rst(rst),
          .csr_we(csr_we & ~ca[7] & (ca[6:5] == ge)),
          .csr_re(csr_re & ~ca[7] & (ca[6:5] == ge)),
          .csr_addr(ca[4:0]), .csr_wdata(b_wdata), .csr_rdata(e_rdata[ge]),
          .g_start(g_start[ge]), .g_stop(g_stop[ge]),
          .pc_o(e_pc[ge]), .running(e_running[ge]), .instr(e_instr[ge]),
          .lane_in(e_lin[ge]), .lane_out(e_out[ge]), .lane_oe(e_oe[ge]), .lane_in_sel(e_isel[ge]),
          .tx_crc_v(tx_v[ge]), .tx_crc_bit(tx_b[ge]), .rx_crc_v(rx_v[ge]), .rx_crc_bit(rx_b[ge]),
          .crc_init_tx(ini_tx[ge]), .crc_init_rx(ini_rx[ge]),
          .irq(e_irq[ge]), .rx_avail(e_rxa[ge]), .tx_space(e_txs[ge])
      );
    end
  endgenerate

  // ------------------------------------------------------------------
  // Pin crossbar: 14 output pins (uio[7:0], uo[5:0]) pick an engine lane
  // ------------------------------------------------------------------
  reg  [4:0]  pinsel [0:13];
  wire [13:0] p_out, p_oe;
  genvar gp;
  generate
    for (gp = 0; gp < 14; gp = gp + 1) begin : g_pin
      wire [1:0] pe = pinsel[gp][3:2];
      wire [1:0] pl = pinsel[gp][1:0];
      wire       en = pinsel[gp][4];
      assign p_out[gp] = en & e_out[pe][pl];
      assign p_oe[gp]  = en & e_oe[pe][pl];
    end
  endgenerate

  assign uio_out  = p_out[7:0];
  assign uio_oe   = p_oe[7:0];
  // Output-only pins: a released (oe = 0) lane idles high, like a pulled-up wire
  assign uo_proto = (p_out[13:8] & p_oe[13:8]) | (~p_oe[13:8] & {pinsel[13][4], pinsel[12][4],
                     pinsel[11][4], pinsel[10][4], pinsel[9][4], pinsel[8][4]});

  // ------------------------------------------------------------------
  // CRC units
  // ------------------------------------------------------------------
  wire [15:0] crc0_rdata, crc1_rdata;
  braavos_crc u_crc0 (.clk(clk), .rst(rst), .csr_we(csr_we & (ca[7:3] == 5'b10010)),
                      .csr_addr(ca[2:0]), .csr_wdata(b_wdata), .csr_rdata(crc0_rdata),
                      .tx_v(tx_v), .tx_bit(tx_b), .rx_v(rx_v), .rx_bit(rx_b),
                      .init_tx(ini_tx), .init_rx(ini_rx));
  braavos_crc u_crc1 (.clk(clk), .rst(rst), .csr_we(csr_we & (ca[7:3] == 5'b10100)),
                      .csr_addr(ca[2:0]), .csr_wdata(b_wdata), .csr_rdata(crc1_rdata),
                      .tx_v(tx_v), .tx_bit(tx_b), .rx_v(rx_v), .rx_bit(rx_b),
                      .init_tx(ini_tx), .init_rx(ini_rx));

  // ------------------------------------------------------------------
  // Mailbox: host <-> byte-engine
  // ------------------------------------------------------------------
  wire        mb_acc  = (ca == 8'hB0);
  wire        h2b_push = csr_we & mb_acc & ~b_by_be;
  wire        h2b_pop  = csr_re & mb_acc &  b_by_be;
  wire        b2h_push = csr_we & mb_acc &  b_by_be;
  wire        b2h_pop  = csr_re & mb_acc & ~b_by_be;
  wire [15:0] h2b_head, b2h_head;
  wire        h2b_empty, h2b_full, b2h_empty, b2h_full;
  wire [2:0]  h2b_lvl, b2h_lvl;
  braavos_fifo u_h2b (.clk(clk), .rst(rst), .flush_i(1'b0), .push(h2b_push), .wdata(b_wdata), .pop(h2b_pop),
                      .rdata(h2b_head), .empty(h2b_empty), .full(h2b_full), .level(h2b_lvl));
  braavos_fifo u_b2h (.clk(clk), .rst(rst), .flush_i(1'b0), .push(b2h_push), .wdata(b_wdata), .pop(b2h_pop),
                      .rdata(b2h_head), .empty(b2h_empty), .full(b2h_full), .level(b2h_lvl));
  reg host_irq;

  // ------------------------------------------------------------------
  // Global CSRs
  // ------------------------------------------------------------------
  reg [15:0] timer;
  integer    pi;
  always @(posedge clk) begin
    g_start <= 4'd0;
    g_stop  <= 4'd0;
    be_rst_req <= 1'b0;
    if (rst) begin
      for (pi = 0; pi < 14; pi = pi + 1) pinsel[pi] <= 5'd0;
      be_run   <= 1'b0;
      host_irq <= 1'b0;
      timer    <= 16'd0;
    end else begin
      timer <= timer + 16'd1;
      if (be_halted) be_run <= 1'b0;
      if (csr_we) begin
        if (ca == 8'h80) begin
          g_start    <= b_wdata[3:0];
          g_stop     <= b_wdata[7:4];
          if (b_wdata[8])  be_run <= 1'b1;
          if (b_wdata[9])  be_run <= 1'b0;
          be_rst_req <= b_wdata[10];
        end
        if (ca >= 8'h82 && ca <= 8'h8F) pinsel[pidx] <= b_wdata[4:0];
        if (ca == 8'hB2) host_irq <= b_wdata[0];
        if (ca == 8'hB8) timer <= b_wdata;
      end
    end
  end

  wire [3:0] eng_run = e_running;

  reg [15:0] csr_rd;
  always @* begin
    csr_rd = 16'd0;
    if (!ca[7]) csr_rd = e_rdata[ca[6:5]];
    else if (ca == 8'h80) csr_rd = {7'd0, be_run, 4'd0, eng_run};
    else if (ca == 8'h81) csr_rd = CHIP_ID;
    else if (ca >= 8'h82 && ca <= 8'h8F) csr_rd = {11'd0, pinsel[pidx]};
    else if (ca[7:3] == 5'b10010) csr_rd = crc0_rdata;
    else if (ca[7:3] == 5'b10100) csr_rd = crc1_rdata;
    else if (ca == 8'hB0) csr_rd = b_by_be ? h2b_head : b2h_head;
    else if (ca == 8'hB1) csr_rd = {8'd0, ~b2h_empty, ~h2b_empty, b2h_lvl, h2b_lvl};
    else if (ca == 8'hB2) csr_rd = {15'd0, host_irq};
    else if (ca == 8'hB3) csr_rd = {6'd0, be_run, be_pc};
    else if (ca == 8'hB8) csr_rd = timer;
  end

  // Read pipeline: data returns two cycles after the request
  reg        rd1, rd2, rd_sram1, rd_sram2, rd_by_be1;
  reg [15:0] rd_q1, rd_q2;
  always @(posedge clk) begin
    if (rst) begin
      rd1 <= 1'b0; rd2 <= 1'b0; rd_sram1 <= 1'b0; rd_sram2 <= 1'b0;
      rd_by_be1 <= 1'b0; rd_by_be2 <= 1'b0; rd_q1 <= 16'd0; rd_q2 <= 16'd0;
    end else begin
      rd1 <= b_req & ~b_we; rd2 <= rd1;
      rd_sram1 <= sel_sram; rd_sram2 <= rd_sram1;
      rd_by_be1 <= b_by_be; rd_by_be2 <= rd_by_be1;
      rd_q1 <= csr_rd;
      rd_q2 <= rd_bank1 ? e_instr[bank_raddr[6:5]] : rd_q1;
    end
  end
  assign bus_rvalid = rd2;
  assign bus_rdata  = rd_sram2 ? sram_dout : rd_q2;

  // ------------------------------------------------------------------
  // Byte-engine events: [3:0] RX data available per engine, [4] any TX space,
  // [5] mailbox from host, [6] any bit-engine IRQ, [7] timer wrap
  // ------------------------------------------------------------------
  assign be_events = {timer == 16'hFFFF, |e_irq, ~h2b_empty, |e_txs, e_rxa};

  // ------------------------------------------------------------------
  // Outputs
  // ------------------------------------------------------------------
  assign uo_out = {h_miso, host_irq, uo_proto};

  wire _unused = &{ena, ui_s2[4:0], h2b_full, b2h_full, 1'b0};

endmodule
