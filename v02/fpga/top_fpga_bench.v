/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2/v0.4 FPGA Physical-Peer Bench Wrapper (`top_fpga_bench`)
 *
 * Wraps unmodified `tt_um_lucasew0_braavos_v02` for benchtop FPGA bring-up
 * with an external RP2350 / STM32 host + physical protocol peers on Pmods:
 *   - Clean 60.000 MHz system clock input (`clk_60m`) + PLL lock gate (`pll_locked`)
 *   - Synchronized, debounced, pulse-stretched `rst_n` (>= RST_HOLD_CYCLES clks,
 *     default 16 clks; strictly exceeds the >= 2-cycle synchronous reset minimum
 *     and >= 10-cycle recommendation in `docs/PHYSICAL_TIMING_AND_PMODS.md`)
 *   - True tristate `inout [7:0] pmod_uio` pads (`oe ? out : 1'bz`) suitable for
 *     both push-pull protocols (SPI/UART/SWD/CAN/USB/10BASE-T) and open-drain
 *     buses (I2C/1-Wire/PS/2) when paired with external pull-up resistors
 *     (4.7 kOhm for 100 kHz I2C / 1-Wire; 2.2 kOhm for 400 kHz+ I2C)
 *   - Dedicated RP2350 Host SPI pins (`host_sck`/`host_cs_n`/`host_mosi` ->
 *     `ui_in[7:5]`, `host_miso` <- `uo_out[7]`) + `host_irq` <- `uo_out[6]`
 *   - Passive Logic-Analyzer tap header (`la_tap_uio[7:0]`, `la_tap_ctrl[3:0]`)
 *   - Synthesizable on-board LED status heartbeat (`led_status[3:0]`):
 *       * led_status[0]: 60 MHz clock heartbeat (~0.9 Hz @ HEARTBEAT_BIT=25)
 *       * led_status[1]: Byte-Engine run indicator (passive Host-SPI G_CTRL
 *                        [8]/[9] snooped latch; cleared on reset)
 *       * led_status[2]: Live `host_irq` (`uo_out[6]`)
 *       * led_status[3]: Synchronized out-of-reset indicator (`dut_rst_n`)
 *
 * ENVIRONMENT LABEL: FPGA_BENCH (distinct from ROUTED_ASIC_SDF and MEASURED_SILICON).
 */
`default_nettype none

module top_fpga_bench #(
    // Minimum synchronous low reset pulse width in clk_60m cycles.
    // Must be >= 2 (recommended >= 10; set e.g. 60000 for 1 ms mechanical button debounce).
    parameter integer RST_HOLD_CYCLES = 16,
    parameter integer RST_CNT_W       = 16,
    // Heartbeat LED divider bit (25 => ~0.89 Hz blink at 60 MHz).
    parameter integer HEARTBEAT_BIT   = 25
) (
    // 60.000 MHz clock (<= +/-50 ppm crystal recommended for 10BASE-T TX) & reset
    input  wire       clk_60m,
    input  wire       ext_rst_n,
    input  wire       pll_locked,

    // Dedicated RP2350 / STM32 Host SPI Port (Mode 0, 4-6 MHz recommended, <= 7.5 MHz)
    input  wire       host_sck,     // -> ui_in[7]
    input  wire       host_cs_n,    // -> ui_in[6]
    input  wire       host_mosi,    // -> ui_in[5]
    output wire       host_miso,    // <- uo_out[7]
    output wire       host_irq,     // <- uo_out[6]

    // Protocol Pmod Pins
    // NOTE: Attach external pull-ups (2.2k-4.7k to 3.3V) on pmod_uio[1:0] for I2C/1-Wire.
    input  wire [4:0] pmod_ui,      // -> ui_in[4:0]  (P16..P20)
    output wire [5:0] pmod_uo,      // <- uo_out[5:0] (P8..P13)
    inout  wire [7:0] pmod_uio,     // <-> uio[7:0]   (P0..P7, true tristate)

    // Logic-Analyzer Tap Header (Saleae / DSLogic / sigrok probe header)
    output wire [7:0] la_tap_uio,   // Observed pmod_uio[7:0] bus state
    output wire [3:0] la_tap_ctrl,  // {host_irq, host_cs_n, host_sck, dut_rst_n}

    // On-Board Status LEDs: {rst_n_ok, host_irq, be_run_shadow, clk_heartbeat}
    output wire [3:0] led_status
);

  // =========================================================================
  // 1. Synchronized & Debounced Reset Stretcher (>= RST_HOLD_CYCLES clks)
  // =========================================================================
  wire rst_raw_ok = ext_rst_n & pll_locked;

  reg [1:0] rst_sync_ff = 2'b00;
  always @(posedge clk_60m) begin
    rst_sync_ff <= {rst_sync_ff[0], rst_raw_ok};
  end
  wire rst_clean_n = rst_sync_ff[1];

  localparam [RST_CNT_W-1:0] RST_HOLD_LIM = RST_HOLD_CYCLES[RST_CNT_W-1:0];

  reg [RST_CNT_W-1:0] rst_cnt   = {RST_CNT_W{1'b0}};
  reg                 dut_rst_n = 1'b0;

  always @(posedge clk_60m) begin
    if (!rst_clean_n) begin
      rst_cnt   <= {RST_CNT_W{1'b0}};
      dut_rst_n <= 1'b0;
    end else if (rst_cnt < RST_HOLD_LIM) begin
      rst_cnt   <= rst_cnt + {{(RST_CNT_W-1){1'b0}}, 1'b1};
      dut_rst_n <= 1'b0;
    end else begin
      dut_rst_n <= 1'b1;
    end
  end

  // =========================================================================
  // 2. Tiny Tapeout Pin Mapping & True Tristate Pmod I/O Buffers
  // =========================================================================
  wire [7:0] ui_in  = {host_sck, host_cs_n, host_mosi, pmod_ui};
  wire [7:0] uo_out;
  wire [7:0] uio_in;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  genvar gi;
  generate
    for (gi = 0; gi < 8; gi = gi + 1) begin : gen_pmod_uio_tristate
      assign pmod_uio[gi] = uio_oe[gi] ? uio_out[gi] : 1'bz;
      assign uio_in[gi]   = pmod_uio[gi];
    end
  endgenerate

  assign host_miso = uo_out[7];
  assign host_irq  = uo_out[6];
  assign pmod_uo   = uo_out[5:0];

  // =========================================================================
  // 3. Unmodified BRAAVOS Top-Level DUT (`tt_um_lucasew0_braavos_v02`)
  // =========================================================================
  tt_um_lucasew0_braavos_v02 u_braavos (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (1'b1),
      .clk    (clk_60m),
      .rst_n  (dut_rst_n)
  );

  // =========================================================================
  // 4. Passive Host-SPI G_CTRL Snooper (Synthesizable `be_run` Status LED)
  //    Tracks Host SPI writes to CSR_G_CTRL (0x8080): bit 8 = start BE,
  //    bit 9 = stop BE. Avoids cross-hierarchy references so Yosys/Vivado
  //    synthesize cleanly with zero DUT RTL modifications.
  // =========================================================================
  reg [1:0] snoop_sck_s  = 2'b00;
  reg [1:0] snoop_csn_s  = 2'b11;
  reg [1:0] snoop_mosi_s = 2'b00;
  reg       snoop_sck_d  = 1'b0;

  reg [2:0]  snoop_bit_cnt = 3'd0;
  reg [7:0]  snoop_sr      = 8'd0;
  reg [7:0]  snoop_cmd     = 8'd0;
  reg [1:0]  snoop_hi      = 2'd0;
  reg [3:0]  snoop_bidx    = 4'd0;
  reg [15:0] snoop_addr    = 16'd0;
  reg        be_run_shadow = 1'b0;

  wire snoop_sck_rise = snoop_sck_s[1] & ~snoop_sck_d;
  wire [7:0] snoop_byte = {snoop_sr[6:0], snoop_mosi_s[1]};

  always @(posedge clk_60m) begin
    snoop_sck_s  <= {snoop_sck_s[0],  host_sck};
    snoop_csn_s  <= {snoop_csn_s[0],  host_cs_n};
    snoop_mosi_s <= {snoop_mosi_s[0], host_mosi};

    if (!dut_rst_n) begin
      snoop_sck_d   <= 1'b0;
      snoop_bit_cnt <= 3'd0;
      snoop_sr      <= 8'd0;
      snoop_cmd     <= 8'd0;
      snoop_hi      <= 2'd0;
      snoop_bidx    <= 4'd0;
      snoop_addr    <= 16'd0;
      be_run_shadow <= 1'b0;
    end else begin
      snoop_sck_d <= snoop_sck_s[1];
      if (snoop_csn_s[1]) begin
        snoop_bit_cnt <= 3'd0;
        snoop_bidx    <= 4'd0;
      end else if (snoop_sck_rise) begin
        snoop_sr      <= snoop_byte;
        snoop_bit_cnt <= snoop_bit_cnt + 3'd1;
        if (snoop_bit_cnt == 3'd7) begin
          snoop_bidx <= (snoop_bidx == 4'd15) ? 4'd14 : (snoop_bidx + 4'd1);
          case (snoop_bidx)
            4'd0: snoop_cmd         <= snoop_byte;
            4'd1: snoop_addr[15:8]  <= snoop_byte;
            4'd2: snoop_addr[7:0]   <= snoop_byte;
            default: begin
              if (snoop_cmd == 8'h02) begin
                if (snoop_bidx[0]) begin
                  snoop_hi <= snoop_byte[1:0];
                end else begin
                  if (snoop_addr == 16'h8080) begin
                    if (snoop_hi[0]) be_run_shadow <= 1'b1;
                    if (snoop_hi[1]) be_run_shadow <= 1'b0;
                  end
                  snoop_addr <= snoop_addr + 16'd1;
                end
              end
            end
          endcase
        end
      end
    end
  end

  // =========================================================================
  // 5. Clock Heartbeat & Logic-Analyzer Tap Header
  // =========================================================================
  reg [HEARTBEAT_BIT:0] hb_cnt = {(HEARTBEAT_BIT+1){1'b0}};
  always @(posedge clk_60m) begin
    if (!dut_rst_n) begin
      hb_cnt <= {(HEARTBEAT_BIT+1){1'b0}};
    end else begin
      hb_cnt <= hb_cnt + {{HEARTBEAT_BIT{1'b0}}, 1'b1};
    end
  end

  assign la_tap_uio  = uio_in;
  assign la_tap_ctrl = {host_irq, host_cs_n, host_sck, dut_rst_n};
  assign led_status  = {dut_rst_n, host_irq, be_run_shadow, hb_cnt[HEARTBEAT_BIT]};

  wire _unused_fpga_top = &{1'b0, snoop_sr[7]};

endmodule

`default_nettype wire
