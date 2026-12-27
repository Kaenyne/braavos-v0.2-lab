`default_nettype none
`timescale 1ns / 1ps

/*
 * Third-Party Open-Source Verilog IP Interoperability Testbench for BRAAVOS
 * (tt_um_lucasew0_braavos_v02).
 *
 * Directly wires BRAAVOS's real digital pins (uio[7:0]) to unmodified
 * third-party MIT-licensed open-source Verilog protocol IP cores:
 *   1. Alex Forencich verilog-uart     (uart.v / uart_tx.v / uart_rx.v)
 *   2. Alex Forencich verilog-i2c      (i2c_slave.v + i2c_master.v)
 *   3. Russell Merrick nandland/spi-master (SPI_Master_With_Single_CS.v, Modes 0..3)
 *   4. Alex Forencich verilog-ethernet (axis_gmii_rx.v + lfsr.v)
 *
 * Interop wiring modes (selected by `interop_mode`):
 *   3'd0 (MODE_IDLE)       : Pull-up idle on all uio pins
 *   3'd1 (MODE_UART)       : uio[0]=BRAAVOS TX -> Forencich uart.rxd,
 *                            uio[1]=BRAAVOS RX <- Forencich uart.txd
 *   3'd2 (MODE_I2C)        : True wired-AND open-drain pull-up bus on uio[0]=SDA,
 *                            uio[1]=SCL shared by BRAAVOS, Forencich i2c_slave,
 *                            and Forencich i2c_master (with hardware !(oe & out) check)
 *   3'd3 (MODE_SPI)        : uio[0]=MISO <- BRAAVOS, uio[1]=MOSI, uio[2]=SCLK,
 *                            uio[3]=CS_N <- Nandland SPI_Master_With_Single_CS (Modes 0..3)
 *   3'd4 (MODE_ETH)        : uio[0]=TD+, uio[1]=TD- (10BASE-T diff-Manchester) ->
 *                            10BASE-T PHY deserializer -> Forencich axis_gmii_rx + lfsr
 *   3'd5 (MODE_CONCURRENT) : Simultaneous 3-core interop on uio[7:0]:
 *                            uio[1:0]=UART, uio[3:2]=I2C (OD), uio[7:4]=SPI (Mode 0)
 */
module tb_v02_interop ();

`ifdef DUMP_FST
  initial begin
    $dumpfile("tb_v02_interop.fst");
    $dumpvars(0, tb_v02_interop);
    #1;
  end
`endif

  localparam [2:0] MODE_IDLE       = 3'd0;
  localparam [2:0] MODE_UART       = 3'd1;
  localparam [2:0] MODE_I2C        = 3'd2;
  localparam [2:0] MODE_SPI        = 3'd3;
  localparam [2:0] MODE_ETH        = 3'd4;
  localparam [2:0] MODE_CONCURRENT = 3'd5;

  // =========================================================================
  // Clock, Reset, Host SPI, and Mode Control
  // =========================================================================
  reg        clk;
  reg        rst_n;
  reg        ena;
  reg  [7:0] ui_in;
  reg  [2:0] interop_mode;
  reg        ip_rst;

  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // Chip pad output with external pull-up when Hi-Z
  wire [7:0] chip_drv = (uio_oe & uio_out) | ~uio_oe;

  // =========================================================================
  // 1. Forencich verilog-uart (MIT)
  // =========================================================================
  reg  [7:0]  uart_s_axis_tdata;
  reg         uart_s_axis_tvalid;
  wire        uart_s_axis_tready;
  wire [7:0]  uart_m_axis_tdata;
  wire        uart_m_axis_tvalid;
  reg         uart_m_axis_tready;
  wire        uart_txd;
  wire        uart_tx_busy;
  wire        uart_rx_busy;
  wire        uart_rx_overrun_error;
  wire        uart_rx_frame_error;
  reg  [15:0] uart_prescale;

  wire uart_rxd_in = ((interop_mode == MODE_UART) || (interop_mode == MODE_CONCURRENT))
                     ? chip_drv[0] : 1'b1;

  uart #(
      .DATA_WIDTH(8)
  ) u_forencich_uart (
      .clk             (clk),
      .rst             (ip_rst),
      .s_axis_tdata    (uart_s_axis_tdata),
      .s_axis_tvalid   (uart_s_axis_tvalid),
      .s_axis_tready   (uart_s_axis_tready),
      .m_axis_tdata    (uart_m_axis_tdata),
      .m_axis_tvalid   (uart_m_axis_tvalid),
      .m_axis_tready   (uart_m_axis_tready),
      .rxd             (uart_rxd_in),
      .txd             (uart_txd),
      .tx_busy         (uart_tx_busy),
      .rx_busy         (uart_rx_busy),
      .rx_overrun_error(uart_rx_overrun_error),
      .rx_frame_error  (uart_rx_frame_error),
      .prescale        (uart_prescale)
  );

  // =========================================================================
  // 2. Forencich verilog-i2c: i2c_slave + i2c_master on True Open-Drain Bus
  // =========================================================================
  reg         i2c_slave_bus_en;
  reg         i2c_master_bus_en;
  reg         i2c_ext_sda_low;
  reg         i2c_ext_scl_low;

  // i2c_slave AXI-Stream + config
  reg         i2cs_release_bus;
  reg  [7:0]  i2cs_s_axis_tdata;
  reg         i2cs_s_axis_tvalid;
  wire        i2cs_s_axis_tready;
  reg         i2cs_s_axis_tlast;
  wire [7:0]  i2cs_m_axis_tdata;
  wire        i2cs_m_axis_tvalid;
  reg         i2cs_m_axis_tready;
  wire        i2cs_m_axis_tlast;
  wire        i2cs_scl_o, i2cs_scl_t, i2cs_sda_o, i2cs_sda_t;
  wire        i2cs_busy, i2cs_bus_addressed, i2cs_bus_active;
  wire [6:0]  i2cs_bus_address;
  reg         i2cs_enable;
  reg  [6:0]  i2cs_device_address;
  reg  [6:0]  i2cs_device_address_mask;

  // i2c_master AXI-Stream + cmd + config
  reg  [6:0]  i2cm_cmd_address;
  reg         i2cm_cmd_start;
  reg         i2cm_cmd_read;
  reg         i2cm_cmd_write;
  reg         i2cm_cmd_write_multiple;
  reg         i2cm_cmd_stop;
  reg         i2cm_cmd_valid;
  wire        i2cm_cmd_ready;
  reg  [7:0]  i2cm_s_axis_tdata;
  reg         i2cm_s_axis_tvalid;
  wire        i2cm_s_axis_tready;
  reg         i2cm_s_axis_tlast;
  wire [7:0]  i2cm_m_axis_tdata;
  wire        i2cm_m_axis_tvalid;
  reg         i2cm_m_axis_tready;
  wire        i2cm_m_axis_tlast;
  wire        i2cm_scl_o, i2cm_scl_t, i2cm_sda_o, i2cm_sda_t;
  wire        i2cm_busy, i2cm_bus_control, i2cm_bus_active, i2cm_missed_ack;
  reg  [15:0] i2cm_prescale;
  reg         i2cm_stop_on_idle;

  // Select which BRAAVOS uio pins carry SDA/SCL (uio[1:0] in MODE_I2C, uio[3:2] in MODE_CONCURRENT)
  wire i2c_use_hi   = (interop_mode == MODE_CONCURRENT);
  wire brv_sda_oe   = i2c_use_hi ? uio_oe[2]  : uio_oe[0];
  wire brv_sda_out  = i2c_use_hi ? uio_out[2] : uio_out[0];
  wire brv_scl_oe   = i2c_use_hi ? uio_oe[3]  : uio_oe[1];
  wire brv_scl_out  = i2c_use_hi ? uio_out[3] : uio_out[1];

  wire brv_sda_low  = brv_sda_oe & ~brv_sda_out;
  wire brv_scl_low  = brv_scl_oe & ~brv_scl_out;

  wire i2c_active_mode = (interop_mode == MODE_I2C) || (interop_mode == MODE_CONCURRENT);
  wire i2c_bus_sda = i2c_active_mode
      ? ((~brv_sda_low) &
         (i2c_slave_bus_en  ? i2cs_sda_o : 1'b1) &
         (i2c_master_bus_en ? i2cm_sda_o : 1'b1) &
         (~i2c_ext_sda_low))
      : 1'b1;
  wire i2c_bus_scl = i2c_active_mode
      ? ((~brv_scl_low) &
         (i2c_slave_bus_en  ? i2cs_scl_o : 1'b1) &
         (i2c_master_bus_en ? i2cm_scl_o : 1'b1) &
         (~i2c_ext_scl_low))
      : 1'b1;

  i2c_slave #(
      .FILTER_LEN(4)
  ) u_forencich_i2c_slave (
      .clk                (clk),
      .rst                (ip_rst),
      .release_bus        (i2cs_release_bus),
      .s_axis_data_tdata  (i2cs_s_axis_tdata),
      .s_axis_data_tvalid (i2cs_s_axis_tvalid),
      .s_axis_data_tready (i2cs_s_axis_tready),
      .s_axis_data_tlast  (i2cs_s_axis_tlast),
      .m_axis_data_tdata  (i2cs_m_axis_tdata),
      .m_axis_data_tvalid (i2cs_m_axis_tvalid),
      .m_axis_data_tready (i2cs_m_axis_tready),
      .m_axis_data_tlast  (i2cs_m_axis_tlast),
      .scl_i              (i2c_bus_scl),
      .scl_o              (i2cs_scl_o),
      .scl_t              (i2cs_scl_t),
      .sda_i              (i2c_bus_sda),
      .sda_o              (i2cs_sda_o),
      .sda_t              (i2cs_sda_t),
      .busy               (i2cs_busy),
      .bus_address        (i2cs_bus_address),
      .bus_addressed      (i2cs_bus_addressed),
      .bus_active         (i2cs_bus_active),
      .enable             (i2cs_enable),
      .device_address     (i2cs_device_address),
      .device_address_mask(i2cs_device_address_mask)
  );

  i2c_master u_forencich_i2c_master (
      .clk                      (clk),
      .rst                      (ip_rst),
      .s_axis_cmd_address       (i2cm_cmd_address),
      .s_axis_cmd_start         (i2cm_cmd_start),
      .s_axis_cmd_read          (i2cm_cmd_read),
      .s_axis_cmd_write         (i2cm_cmd_write),
      .s_axis_cmd_write_multiple(i2cm_cmd_write_multiple),
      .s_axis_cmd_stop          (i2cm_cmd_stop),
      .s_axis_cmd_valid         (i2cm_cmd_valid),
      .s_axis_cmd_ready         (i2cm_cmd_ready),
      .s_axis_data_tdata        (i2cm_s_axis_tdata),
      .s_axis_data_tvalid       (i2cm_s_axis_tvalid),
      .s_axis_data_tready       (i2cm_s_axis_tready),
      .s_axis_data_tlast        (i2cm_s_axis_tlast),
      .m_axis_data_tdata        (i2cm_m_axis_tdata),
      .m_axis_data_tvalid       (i2cm_m_axis_tvalid),
      .m_axis_data_tready       (i2cm_m_axis_tready),
      .m_axis_data_tlast        (i2cm_m_axis_tlast),
      .scl_i                    (i2c_bus_scl),
      .scl_o                    (i2cm_scl_o),
      .scl_t                    (i2cm_scl_t),
      .sda_i                    (i2c_bus_sda),
      .sda_o                    (i2cm_sda_o),
      .sda_t                    (i2cm_sda_t),
      .busy                     (i2cm_busy),
      .bus_control              (i2cm_bus_control),
      .bus_active               (i2cm_bus_active),
      .missed_ack               (i2cm_missed_ack),
      .prescale                 (i2cm_prescale),
      .stop_on_idle             (i2cm_stop_on_idle)
  );

  // =========================================================================
  // 3. Nandland spi-master (MIT): 4 instances covering SPI Modes 0, 1, 2, 3
  // =========================================================================
  localparam integer SPI_CLKS_PER_HALF_BIT = 20;
  localparam integer SPI_MAX_BYTES_PER_CS  = 8;
  localparam integer SPI_CS_INACTIVE_CLKS  = 16;

  reg  [1:0] spi_mode_sel;
  reg  [3:0] spi_tx_count;
  reg  [7:0] spi_tx_byte;
  reg        spi_tx_dv;

  wire [3:0] spi_tx_ready_v;
  wire [3:0] spi_rx_dv_v;
  wire [7:0] spi_rx_byte_v [0:3];
  wire [3:0] spi_rx_count_v [0:3];
  wire [3:0] spi_clk_v;
  wire [3:0] spi_mosi_v;
  wire [3:0] spi_cs_n_v;

  wire spi_miso_in = (interop_mode == MODE_CONCURRENT) ? chip_drv[4]
                   : (interop_mode == MODE_SPI)        ? chip_drv[0]
                   : 1'b1;

  genvar sm;
  generate
    for (sm = 0; sm < 4; sm = sm + 1) begin : g_nandland_spi
      SPI_Master_With_Single_CS #(
          .SPI_MODE         (sm),
          .CLKS_PER_HALF_BIT(SPI_CLKS_PER_HALF_BIT),
          .MAX_BYTES_PER_CS (SPI_MAX_BYTES_PER_CS),
          .CS_INACTIVE_CLKS (SPI_CS_INACTIVE_CLKS)
      ) u_spi_master (
          .i_Rst_L    (~ip_rst),
          .i_Clk      (clk),
          .i_TX_Count (spi_tx_count),
          .i_TX_Byte  (spi_tx_byte),
          .i_TX_DV    (spi_tx_dv && (spi_mode_sel == sm[1:0])),
          .o_TX_Ready (spi_tx_ready_v[sm]),
          .o_RX_Count (spi_rx_count_v[sm]),
          .o_RX_DV    (spi_rx_dv_v[sm]),
          .o_RX_Byte  (spi_rx_byte_v[sm]),
          .o_SPI_Clk  (spi_clk_v[sm]),
          .i_SPI_MISO (spi_miso_in),
          .o_SPI_MOSI (spi_mosi_v[sm]),
          .o_SPI_CS_n (spi_cs_n_v[sm])
      );
    end
  endgenerate

  wire       spi_tx_ready = spi_tx_ready_v[spi_mode_sel];
  wire       spi_rx_dv    = spi_rx_dv_v[spi_mode_sel];
  wire [7:0] spi_rx_byte  = spi_rx_byte_v[spi_mode_sel];
  wire [3:0] spi_rx_count = spi_rx_count_v[spi_mode_sel];
  wire       spi_sclk     = spi_clk_v[spi_mode_sel];
  wire       spi_mosi     = spi_mosi_v[spi_mode_sel];
  wire       spi_cs_n     = spi_cs_n_v[spi_mode_sel];

  // =========================================================================
  // 4. Forencich verilog-ethernet (MIT): axis_gmii_rx + lfsr (IEEE 802.3 CRC-32)
  //    Fed by a 10BASE-T differential-Manchester PHY deserializer watching uio[1:0]
  // =========================================================================
  reg         eth_corrupt_en;
  reg  [10:0] eth_corrupt_bit_idx;
  reg         eth_in_pkt;
  reg  [2:0]  eth_cyc_in_bit;
  reg  [2:0]  eth_bit_in_byte;
  reg  [10:0] eth_total_bit_idx;
  reg  [7:0]  eth_shift_reg;
  reg  [7:0]  eth_gmii_rxd;
  reg         eth_gmii_rx_dv;
  reg         eth_gmii_clk_en;
  reg  [15:0] eth_diff_viol_cnt;

  wire eth_tdp     = uio_oe[0] & uio_out[0];
  wire eth_tdn     = uio_oe[1] & uio_out[1];
  wire eth_carrier = (interop_mode == MODE_ETH) && (eth_tdp ^ eth_tdn);
  wire eth_any_oe  = (interop_mode == MODE_ETH) && (uio_oe[0] | uio_oe[1]);
  wire eth_diff_bad = eth_any_oe && ((uio_oe[0] != uio_oe[1]) || (uio_out[0] == uio_out[1]));

  wire [7:0] eth_m_axis_tdata;
  wire       eth_m_axis_tvalid;
  wire       eth_m_axis_tlast;
  wire       eth_m_axis_tuser;
  wire       eth_start_packet;
  wire       eth_error_bad_frame;
  wire       eth_error_bad_fcs;

  always @(posedge clk) begin
    if (ip_rst || (interop_mode != MODE_ETH)) begin
      eth_in_pkt        <= 1'b0;
      eth_cyc_in_bit    <= 3'd0;
      eth_bit_in_byte   <= 3'd0;
      eth_total_bit_idx <= 11'd0;
      eth_shift_reg     <= 8'h00;
      eth_gmii_rxd      <= 8'h00;
      eth_gmii_rx_dv    <= 1'b0;
      eth_gmii_clk_en   <= 1'b0;
      eth_diff_viol_cnt <= 16'd0;
    end else begin
      eth_gmii_clk_en <= 1'b0;

      if (eth_diff_bad) begin
        eth_diff_viol_cnt <= eth_diff_viol_cnt + 16'd1;
      end

      if (!eth_in_pkt) begin
        if (eth_carrier) begin
          eth_in_pkt        <= 1'b1;
          eth_cyc_in_bit    <= 3'd1;
          eth_bit_in_byte   <= 3'd0;
          eth_total_bit_idx <= 11'd0;
        end
      end else begin
        if (!eth_carrier) begin
          // Carrier deasserted (EOF): present gmii_rx_dv=0 to axis_gmii_rx to finalize FCS
          eth_in_pkt      <= 1'b0;
          eth_gmii_rxd    <= 8'h00;
          eth_gmii_rx_dv  <= 1'b0;
          eth_gmii_clk_en <= 1'b1;
        end else begin
          if (eth_cyc_in_bit == 3'd4) begin
            // Center of 2nd half-bit of Manchester symbol: eth_tdp == bit value
            // Optional 1-bit wire fault injection before GMII deserialization
            eth_total_bit_idx <= eth_total_bit_idx + 11'd1;
            if (eth_bit_in_byte == 3'd7) begin
              eth_bit_in_byte <= 3'd0;
              eth_shift_reg   <= {eth_tdp ^ (eth_corrupt_en && (eth_total_bit_idx == eth_corrupt_bit_idx)),
                                  eth_shift_reg[7:1]};
              eth_gmii_rxd    <= {eth_tdp ^ (eth_corrupt_en && (eth_total_bit_idx == eth_corrupt_bit_idx)),
                                  eth_shift_reg[7:1]};
              eth_gmii_rx_dv  <= 1'b1;
              eth_gmii_clk_en <= 1'b1;
            end else begin
              eth_bit_in_byte <= eth_bit_in_byte + 3'd1;
              eth_shift_reg   <= {eth_tdp ^ (eth_corrupt_en && (eth_total_bit_idx == eth_corrupt_bit_idx)),
                                  eth_shift_reg[7:1]};
            end
          end

          if (eth_cyc_in_bit == 3'd5) begin
            eth_cyc_in_bit <= 3'd0;
          end else begin
            eth_cyc_in_bit <= eth_cyc_in_bit + 3'd1;
          end
        end
      end
    end
  end

  axis_gmii_rx #(
      .DATA_WIDTH   (8),
      .PTP_TS_ENABLE(0)
  ) u_forencich_eth_rx (
      .clk            (clk),
      .rst            (ip_rst),
      .gmii_rxd       (eth_gmii_rxd),
      .gmii_rx_dv     (eth_gmii_rx_dv),
      .gmii_rx_er     (1'b0),
      .m_axis_tdata   (eth_m_axis_tdata),
      .m_axis_tvalid  (eth_m_axis_tvalid),
      .m_axis_tlast   (eth_m_axis_tlast),
      .m_axis_tuser   (eth_m_axis_tuser),
      .ptp_ts         (96'd0),
      .clk_enable     (eth_gmii_clk_en),
      .mii_select     (1'b0),
      .cfg_rx_enable  (1'b1),
      .start_packet   (eth_start_packet),
      .error_bad_frame(eth_error_bad_frame),
      .error_bad_fcs  (eth_error_bad_fcs)
  );

  // =========================================================================
  // Pin Mux: Wire Third-Party IP Cores Directly to BRAAVOS uio_in[7:0]
  // =========================================================================
  reg [7:0] uio_in_mux;
  reg [7:0] ext_pushpull_oe;

  always @* begin
    uio_in_mux      = chip_drv;
    ext_pushpull_oe = 8'h00;

    case (interop_mode)
      MODE_IDLE: begin
        uio_in_mux      = chip_drv;
        ext_pushpull_oe = 8'h00;
      end
      MODE_UART: begin
        // uio[0] = BRAAVOS TX -> Forencich uart.rxd
        // uio[1] = BRAAVOS RX <- Forencich uart.txd
        uio_in_mux      = {chip_drv[7:2], uart_txd, chip_drv[0]};
        ext_pushpull_oe = 8'b0000_0010;
      end
      MODE_I2C: begin
        // uio[0] = SDA (open-drain), uio[1] = SCL (open-drain)
        // uio[7:2] = chip_drv[7:2] (preserves uio[2] arm_pin observation for TCAM)
        uio_in_mux      = {chip_drv[7:2], i2c_bus_scl, i2c_bus_sda};
        ext_pushpull_oe = 8'h00;
      end
      MODE_SPI: begin
        // uio[0] = MISO (BRAAVOS -> Nandland SPI_Master)
        // uio[1] = MOSI (Nandland SPI_Master -> BRAAVOS)
        // uio[2] = SCLK (Nandland SPI_Master -> BRAAVOS)
        // uio[3] = CS_N (Nandland SPI_Master -> BRAAVOS)
        uio_in_mux      = {chip_drv[7:4], spi_cs_n, spi_sclk, spi_mosi, chip_drv[0]};
        ext_pushpull_oe = 8'b0000_1110;
      end
      MODE_ETH: begin
        // uio[1:0] = 10BASE-T TX diff-Manchester driven by BRAAVOS
        uio_in_mux      = chip_drv;
        ext_pushpull_oe = 8'h00;
      end
      MODE_CONCURRENT: begin
        // uio[0] = UART TX (BRAAVOS -> Forencich uart)
        // uio[1] = UART RX (Forencich uart -> BRAAVOS)
        // uio[2] = I2C SDA (open-drain BRAAVOS <-> Forencich i2c_slave)
        // uio[3] = I2C SCL (open-drain BRAAVOS <-> Forencich i2c_slave)
        // uio[4] = SPI MISO (BRAAVOS -> Nandland SPI_Master)
        // uio[5] = SPI MOSI (Nandland SPI_Master -> BRAAVOS)
        // uio[6] = SPI SCLK (Nandland SPI_Master -> BRAAVOS)
        // uio[7] = SPI CS_N (Nandland SPI_Master -> BRAAVOS)
        uio_in_mux      = {spi_cs_n, spi_sclk, spi_mosi, chip_drv[4],
                           i2c_bus_scl, i2c_bus_sda, uart_txd, chip_drv[0]};
        ext_pushpull_oe = 8'b1110_0010;
      end
      default: begin
        uio_in_mux      = chip_drv;
        ext_pushpull_oe = 8'h00;
      end
    endcase
  end

  assign uio_in = uio_in_mux;

  // =========================================================================
  // Cycle-Accurate Hardware Safety & Error Monitors (Zero Missed 1-Cycle Glitches)
  // =========================================================================
  wire [7:0] uio_contention = uio_oe & ext_pushpull_oe;
  wire       i2c_od_viol_now = i2c_active_mode &&
                               ((brv_sda_oe & brv_sda_out) | (brv_scl_oe & brv_scl_out));

  reg [31:0] i2c_od_viol_cnt;
  reg [31:0] bus_contention_cnt;
  reg [31:0] uart_frame_err_cnt;
  reg [31:0] uart_overrun_err_cnt;
  reg [31:0] i2cm_missed_ack_cnt;
  reg        eth_sticky_start_pkt;
  reg        eth_sticky_bad_frame;
  reg        eth_sticky_bad_fcs;
  reg [31:0] sim_cycle_cnt;

  always @(posedge clk) begin
    if (ip_rst) begin
      i2c_od_viol_cnt      <= 32'd0;
      bus_contention_cnt   <= 32'd0;
      uart_frame_err_cnt   <= 32'd0;
      uart_overrun_err_cnt <= 32'd0;
      i2cm_missed_ack_cnt  <= 32'd0;
      eth_sticky_start_pkt <= 1'b0;
      eth_sticky_bad_frame <= 1'b0;
      eth_sticky_bad_fcs   <= 1'b0;
      sim_cycle_cnt        <= 32'd0;
    end else begin
      sim_cycle_cnt <= sim_cycle_cnt + 32'd1;
      if (i2c_od_viol_now)      i2c_od_viol_cnt      <= i2c_od_viol_cnt + 32'd1;
      if (uio_contention != 0)  bus_contention_cnt   <= bus_contention_cnt + 32'd1;
      if (uart_rx_frame_error)  uart_frame_err_cnt   <= uart_frame_err_cnt + 32'd1;
      if (uart_rx_overrun_error) uart_overrun_err_cnt <= uart_overrun_err_cnt + 32'd1;
      if (i2cm_missed_ack)      i2cm_missed_ack_cnt  <= i2cm_missed_ack_cnt + 32'd1;
      if (eth_start_packet)     eth_sticky_start_pkt <= 1'b1;
      if (eth_error_bad_frame)  eth_sticky_bad_frame <= 1'b1;
      if (eth_error_bad_fcs)    eth_sticky_bad_fcs   <= 1'b1;
    end
  end

  // =========================================================================
  // BRAAVOS DUT Instance (tt_um_lucasew0_braavos_v02 — Unmodified RTL)
  // =========================================================================
`ifdef USE_POWER_PINS
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_lucasew0_braavos_v02 user_project (
`ifdef USE_POWER_PINS
      .VPWR   (VPWR),
      .VGND   (VGND),
`endif
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
