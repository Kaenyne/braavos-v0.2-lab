/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BRAAVOS v0.2 Extension 3 — TCAM-Triggered Autonomous Protocol Compliance & Security Fuzzer
 *
 * Upgrades v0.2's single-pin software-triggered Glitch Fuzzer into a fully autonomous
 * hardware-condition-triggered compliance & security fault injector:
 *   - Arms on ANY combination of the 6 Wildcard TCAM rules (tcam_hit_vec[5:0])
 *     and/or 4 Pin-CLC hardware triggers (clc_fire_vec[3:0]) via 10-bit trig_mask
 *     (supports OR match-any or AND match-all).
 *   - Waits exact programmable delay_cycles[15:0] (0..65535 cycles @ 60 MHz = 0..1.092 ms).
 *   - Optionally synchronizes CLK_STRETCH mode to SCL-low (stretch_sync) so clock
 *     stretching holds SCL low cleanly without ever glitching a HIGH clock phase.
 *   - Injects programmable 8-bit pin_mask[7:0] fault for exact width_cycles[7:0] (1..255):
 *       3'd0 (FMODE_BITFLIP)       : Bit-flip / invert live pin (fe_uio_out or uio_obs)
 *       3'd1 (FMODE_STUCK0)        : Stuck-0 / dominant pull-down (out=0, oe=1)
 *       3'd2 (FMODE_STUCK1)        : Stuck-1 / recessive force   (out=1, oe=1)
 *       3'd3 (FMODE_CLK_STRETCH)   : Open-drain clock stretch    (out=0, oe=1, then release)
 *       3'd4 (FMODE_PULSE_SHORTEN) : Early pulse truncation      (out=idle_pol, oe=1)
 *       3'd5 (FMODE_FORCE_Z)       : Tri-state disconnect        (oe=0)
 *   - Simultaneously fires la_trig_o into the 60 MHz RLE Logic Analyzer on trigger,
 *     fault start, or both to capture the victim device's exact reaction!
 *   - Supports single-shot or auto-rearm multi-shot campaigns with programmable holdoff.
 *
 * CSR Map (9-bit offset from 0x8000, range 0x130..0x136):
 *   0x130 : EXT3_AFUZZ_CTRL      [0] arm (W1P), [1] disarm/clr (W1P), [2] auto_rearm,
 *                                [3] idle_pol, [6:4] fault_mode, [8:7] la_trig_mode,
 *                                [9] sw_trig (W1P), [10] trig_all_mode, [11] stretch_sync
 *   0x131 : EXT3_AFUZZ_TRIG_MASK [5:0] TCAM rule mask, [9:6] Pin-CLC mask
 *   0x132 : EXT3_AFUZZ_PIN_MASK  [7:0] uio fault pin mask, [15:8] max_shots (0=unlimited if rearm)
 *   0x133 : EXT3_AFUZZ_DELAY     [15:0] delay cycles from trigger to fault injection
 *   0x134 : EXT3_AFUZZ_WIDTH     [7:0] fault duration (1..255), [15:8] rearm holdoff cycles
 *   0x135 : EXT3_AFUZZ_STAT      [15] armed, [14] counting, [13] active, [12] done,
 *                                [11] wait_sync, [7:0] shots_fired
 *   0x136 : EXT3_AFUZZ_TRIG_LOG  [9:0] latched trigger source vector from last firing
 */
`default_nettype none

module ext3_tcam_auto_fuzzer (
    input  wire        clk,
    input  wire        rst,

    // Hardware condition triggers from Pin Front-End
    input  wire [5:0]  tcam_hit_vec,    // 6 Wildcard TCAM rule hit strobes
    input  wire [3:0]  clc_fire_vec,    // 4 Pin-CLC fire strobes

    // Live synchronized pin observations (for external bus bit-flip & SCL-low sync)
    input  wire [7:0]  uio_obs,

    // Pin outputs from Pin Front-End -> final top-level pins (fault injection layer)
    input  wire [7:0]  fe_uio_out,
    input  wire [7:0]  fe_uio_oe,
    output reg  [7:0]  top_uio_out,
    output reg  [7:0]  top_uio_oe,

    // Simultaneous RLE Logic Analyzer trigger & fault-active marker
    output reg         la_trig_o,
    output wire        fuzz_active_o,

    // Shared 16-bit CSR bus (9-bit offset from 0x8000)
    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,
    output reg  [15:0] csr_rdata,
    output reg         csr_hit
);

  localparam [8:0] CSR_EXT3_CTRL      = 9'h130;
  localparam [8:0] CSR_EXT3_TRIG_MASK = 9'h131;
  localparam [8:0] CSR_EXT3_PIN_MASK  = 9'h132;
  localparam [8:0] CSR_EXT3_DELAY     = 9'h133;
  localparam [8:0] CSR_EXT3_WIDTH     = 9'h134;
  localparam [8:0] CSR_EXT3_STAT      = 9'h135;
  localparam [8:0] CSR_EXT3_TRIG_LOG  = 9'h136;

  // Fault injection modes
  localparam [2:0] FMODE_BITFLIP       = 3'd0;
  localparam [2:0] FMODE_STUCK0        = 3'd1;
  localparam [2:0] FMODE_STUCK1        = 3'd2;
  localparam [2:0] FMODE_CLK_STRETCH   = 3'd3;
  localparam [2:0] FMODE_PULSE_SHORTEN = 3'd4;
  localparam [2:0] FMODE_FORCE_Z       = 3'd5;

  // LA simultaneous trigger modes
  localparam [1:0] LATRIG_OFF          = 2'd0;
  localparam [1:0] LATRIG_ON_COND      = 2'd1;
  localparam [1:0] LATRIG_ON_FAULT     = 2'd2;
  localparam [1:0] LATRIG_BOTH         = 2'd3;

  // FSM States
  localparam [2:0] ST_IDLE      = 3'd0;
  localparam [2:0] ST_ARMED     = 3'd1;
  localparam [2:0] ST_DELAY     = 3'd2;
  localparam [2:0] ST_WAIT_SYNC = 3'd3;
  localparam [2:0] ST_ACTIVE    = 3'd4;
  localparam [2:0] ST_HOLDOFF   = 3'd5;

  // Configuration registers
  reg        cfg_auto_rearm;
  reg        cfg_idle_pol;
  reg [2:0]  cfg_fault_mode;
  reg [1:0]  cfg_la_trig_mode;
  reg        cfg_trig_all;
  reg        cfg_stretch_sync;
  reg [9:0]  cfg_trig_mask;
  reg [7:0]  cfg_pin_mask;
  reg [7:0]  cfg_max_shots;
  reg [15:0] cfg_delay;
  reg [7:0]  cfg_width;
  reg [7:0]  cfg_holdoff;

  // Runtime FSM state
  reg [2:0]  state;
  reg [15:0] dly_cnt;
  reg [7:0]  rem_cnt;
  reg [7:0]  shots_fired;
  reg        fuzz_done;
  reg [9:0]  last_trig_src;

  assign fuzz_active_o = (state == ST_ACTIVE);

  // Trigger evaluation
  wire [9:0] trig_vec    = {clc_fire_vec, tcam_hit_vec};
  wire [9:0] masked_trig = trig_vec & cfg_trig_mask;
  wire       hw_trig_hit = (cfg_trig_mask != 10'd0) &&
                           (cfg_trig_all ? (masked_trig == cfg_trig_mask)
                                         : (|masked_trig));
  wire       sw_trig_hit = csr_we && (ca == CSR_EXT3_CTRL) && csr_wdata[9];
  wire       cond_hit    = hw_trig_hit | sw_trig_hit;

  // For CLK_STRETCH with stretch_sync: wait until all masked pins are observed LOW
  wire       masked_pins_low = ((uio_obs & cfg_pin_mask) == 8'd0);
  wire [7:0] eff_width       = (cfg_width == 8'd0) ? 8'd1 : cfg_width;

  // =========================================================================
  // Combinational Fault Mask Injection Layer (zero-latency pass-through when idle)
  // =========================================================================
  integer k;
  always @* begin
    top_uio_out = fe_uio_out;
    top_uio_oe  = fe_uio_oe;
    if (state == ST_ACTIVE) begin
      for (k = 0; k < 8; k = k + 1) begin
        if (cfg_pin_mask[k]) begin
          case (cfg_fault_mode)
            FMODE_BITFLIP: begin
              top_uio_out[k] = fe_uio_oe[k] ? ~fe_uio_out[k] : ~uio_obs[k];
              top_uio_oe[k]  = 1'b1;
            end
            FMODE_STUCK0: begin
              top_uio_out[k] = 1'b0;
              top_uio_oe[k]  = 1'b1;
            end
            FMODE_STUCK1: begin
              top_uio_out[k] = 1'b1;
              top_uio_oe[k]  = 1'b1;
            end
            FMODE_CLK_STRETCH: begin
              top_uio_out[k] = 1'b0;
              top_uio_oe[k]  = 1'b1;
            end
            FMODE_PULSE_SHORTEN: begin
              top_uio_out[k] = cfg_idle_pol;
              top_uio_oe[k]  = 1'b1;
            end
            FMODE_FORCE_Z: begin
              top_uio_oe[k]  = 1'b0;
            end
            default: ;
          endcase
        end
      end
    end
  end

  // =========================================================================
  // CSR Read Mux
  // =========================================================================
  always @* begin
    csr_hit   = 1'b0;
    csr_rdata = 16'd0;
    case (ca)
      CSR_EXT3_CTRL: begin
        csr_hit   = 1'b1;
        csr_rdata = {4'd0, cfg_stretch_sync, cfg_trig_all, 1'b0,
                     cfg_la_trig_mode, cfg_fault_mode, cfg_idle_pol,
                     cfg_auto_rearm, 1'b0, (state != ST_IDLE)};
      end
      CSR_EXT3_TRIG_MASK: begin
        csr_hit   = 1'b1;
        csr_rdata = {6'd0, cfg_trig_mask};
      end
      CSR_EXT3_PIN_MASK: begin
        csr_hit   = 1'b1;
        csr_rdata = {cfg_max_shots, cfg_pin_mask};
      end
      CSR_EXT3_DELAY: begin
        csr_hit   = 1'b1;
        csr_rdata = cfg_delay;
      end
      CSR_EXT3_WIDTH: begin
        csr_hit   = 1'b1;
        csr_rdata = {cfg_holdoff, cfg_width};
      end
      CSR_EXT3_STAT: begin
        csr_hit   = 1'b1;
        csr_rdata = {(state == ST_ARMED),
                     (state == ST_DELAY),
                     (state == ST_ACTIVE),
                     fuzz_done,
                     (state == ST_WAIT_SYNC),
                     3'd0,
                     shots_fired};
      end
      CSR_EXT3_TRIG_LOG: begin
        csr_hit   = 1'b1;
        csr_rdata = {6'd0, last_trig_src};
      end
      default: ;
    endcase
  end

  // =========================================================================
  // Sequential Autonomous Fuzzer FSM & CSR Writes
  // =========================================================================
  wire csr_arm_cmd    = csr_we && (ca == CSR_EXT3_CTRL) && csr_wdata[0];
  wire csr_disarm_cmd = csr_we && (ca == CSR_EXT3_CTRL) && csr_wdata[1];
  wire need_sync      = (cfg_fault_mode == FMODE_CLK_STRETCH) && cfg_stretch_sync;
  wire [7:0] next_shots = (shots_fired == 8'hFF) ? 8'hFF : (shots_fired + 8'd1);
  wire can_rearm      = cfg_auto_rearm &&
                        ((cfg_max_shots == 8'd0) || (next_shots < cfg_max_shots));

  always @(posedge clk) begin
    if (rst) begin
      cfg_auto_rearm   <= 1'b0;
      cfg_idle_pol     <= 1'b0;
      cfg_fault_mode   <= FMODE_BITFLIP;
      cfg_la_trig_mode <= LATRIG_OFF;
      cfg_trig_all     <= 1'b0;
      cfg_stretch_sync <= 1'b0;
      cfg_trig_mask    <= 10'd0;
      cfg_pin_mask     <= 8'd0;
      cfg_max_shots    <= 8'd1;
      cfg_delay        <= 16'd0;
      cfg_width        <= 8'd1;
      cfg_holdoff      <= 8'd0;

      state            <= ST_IDLE;
      dly_cnt          <= 16'd0;
      rem_cnt          <= 8'd0;
      shots_fired      <= 8'd0;
      fuzz_done        <= 1'b0;
      last_trig_src    <= 10'd0;
      la_trig_o        <= 1'b0;
    end else begin
      la_trig_o <= 1'b0;

      // 1. FSM progression
      case (state)
        ST_IDLE: ;

        ST_ARMED: begin
          if (cond_hit) begin
            last_trig_src <= masked_trig;
            if ((cfg_la_trig_mode == LATRIG_ON_COND) || (cfg_la_trig_mode == LATRIG_BOTH))
              la_trig_o <= 1'b1;

            if (cfg_delay == 16'd0) begin
              if (need_sync && !masked_pins_low) begin
                state <= ST_WAIT_SYNC;
              end else begin
                state   <= ST_ACTIVE;
                rem_cnt <= eff_width;
                if ((cfg_la_trig_mode == LATRIG_ON_FAULT) || (cfg_la_trig_mode == LATRIG_BOTH))
                  la_trig_o <= 1'b1;
              end
            end else begin
              state   <= ST_DELAY;
              dly_cnt <= cfg_delay - 16'd1;
            end
          end
        end

        ST_DELAY: begin
          if (dly_cnt == 16'd0) begin
            if (need_sync && !masked_pins_low) begin
              state <= ST_WAIT_SYNC;
            end else begin
              state   <= ST_ACTIVE;
              rem_cnt <= eff_width;
              if ((cfg_la_trig_mode == LATRIG_ON_FAULT) || (cfg_la_trig_mode == LATRIG_BOTH))
                la_trig_o <= 1'b1;
            end
          end else begin
            dly_cnt <= dly_cnt - 16'd1;
          end
        end

        ST_WAIT_SYNC: begin
          if (masked_pins_low) begin
            state   <= ST_ACTIVE;
            rem_cnt <= eff_width;
            if ((cfg_la_trig_mode == LATRIG_ON_FAULT) || (cfg_la_trig_mode == LATRIG_BOTH))
              la_trig_o <= 1'b1;
          end
        end

        ST_ACTIVE: begin
          if (rem_cnt <= 8'd1) begin
            shots_fired <= next_shots;
            fuzz_done   <= 1'b1;
            if (can_rearm) begin
              if (cfg_holdoff != 8'd0) begin
                state   <= ST_HOLDOFF;
                rem_cnt <= cfg_holdoff;
              end else begin
                state <= ST_ARMED;
              end
            end else begin
              state <= ST_IDLE;
            end
          end else begin
            rem_cnt <= rem_cnt - 8'd1;
          end
        end

        ST_HOLDOFF: begin
          if (rem_cnt <= 8'd1)
            state <= ST_ARMED;
          else
            rem_cnt <= rem_cnt - 8'd1;
        end

        default: state <= ST_IDLE;
      endcase

      // 2. CSR writes
      if (csr_we) begin
        case (ca)
          CSR_EXT3_TRIG_MASK: cfg_trig_mask <= csr_wdata[9:0];
          CSR_EXT3_PIN_MASK: begin
            cfg_pin_mask  <= csr_wdata[7:0];
            cfg_max_shots <= csr_wdata[15:8];
          end
          CSR_EXT3_DELAY: cfg_delay <= csr_wdata;
          CSR_EXT3_WIDTH: begin
            cfg_width   <= csr_wdata[7:0];
            cfg_holdoff <= csr_wdata[15:8];
          end
          CSR_EXT3_CTRL: begin
            cfg_auto_rearm   <= csr_wdata[2];
            cfg_idle_pol     <= csr_wdata[3];
            cfg_fault_mode   <= csr_wdata[6:4];
            cfg_la_trig_mode <= csr_wdata[8:7];
            cfg_trig_all     <= csr_wdata[10];
            cfg_stretch_sync <= csr_wdata[11];
            if (csr_disarm_cmd) begin
              state       <= ST_IDLE;
              fuzz_done   <= 1'b0;
              shots_fired <= 8'd0;
            end else if (csr_arm_cmd) begin
              state       <= ST_ARMED;
              fuzz_done   <= 1'b0;
              shots_fired <= 8'd0;
            end
          end
          default: ;
        endcase
      end
    end
  end

endmodule
`default_nettype wire
