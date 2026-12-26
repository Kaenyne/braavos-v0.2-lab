/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal Property Pack 10: Ext 3 Autonomous TCAM/CLC Compliance Fuzzer Safety
 * on BRAAVOS v0.2 (`ext3_tcam_auto_fuzzer`).
 *
 * Pure black-box formal harness (zero hierarchical references):
 *   1. Open-Drain Electrical Safety Under Active Hardware Fault Injection:
 *      - Given OD-safe upstream pins `!(fe_uio_oe & fe_uio_out)`:
 *        * Every unmasked pin (`~cfg_pin_mask`) is passed through verbatim, so
 *          `!((top_uio_oe & top_uio_out) & ~cfg_pin_mask)` holds unconditionally.
 *        * In all OD-safe fault modes (`STUCK0`, `CLK_STRETCH`, `FORCE_Z`,
 *          `PULSE_SHORTEN` with `idle_pol=0`, and reserved modes 6..7),
 *          `!(top_uio_oe & top_uio_out)` holds across ALL 8 uio pins!
 *   2. Idle / Disarm Trigger Gating & Transparency:
 *      - Whenever `!fuzz_active_o`, `top_uio_out == fe_uio_out` and
 *        `top_uio_oe == fe_uio_oe`.
 *      - When disarmed (`ST_IDLE`, `obs_ctrl_busy == 0`) without an arm command,
 *        arbitrary TCAM/CLC triggers NEVER assert `fuzz_active_o` or `la_trig_o`.
 *      - `csr_disarm_cmd` immediately forces `fuzz_active_o == 0` and idle.
 *   3. SCL-Low `stretch_sync` Protection:
 *      - When `CLK_STRETCH` + `stretch_sync == 1`, `fuzz_active_o` NEVER rises
 *        while any masked pin in `uio_obs` is high.
 */
`default_nettype none

module formal_v02_ext3_safety (
    input  wire        clk,
    input  wire        rst,

    input  wire [5:0]  tcam_hit_vec,
    input  wire [3:0]  clc_fire_vec,
    input  wire [7:0]  uio_obs,
    input  wire [7:0]  fe_uio_out,
    input  wire [7:0]  fe_uio_oe,

    input  wire        csr_we,
    input  wire [8:0]  ca,
    input  wire [15:0] csr_wdata,

    output wire [7:0]  top_uio_out,
    output wire [7:0]  top_uio_oe,
    output wire        la_trig_o,
    output wire        fuzz_active_o,
    output wire [15:0] csr_rdata,
    output wire        csr_hit,

    output wire        prop_od_unmasked_safe,
    output wire        prop_od_safe_modes,
    output wire        prop_nonactive_transparent,
    output wire        prop_idle_stays_idle,
    output wire        prop_disarm_clean,
    output wire        prop_stretch_sync_safe
);

`include "braavos_v02_defs.vh"

  // Observe EXT3_CTRL (bit 0 = state != ST_IDLE) whenever not writing
  ext3_tcam_auto_fuzzer u_dut (
      .clk           (clk),
      .rst           (rst),
      .tcam_hit_vec  (tcam_hit_vec),
      .clc_fire_vec  (clc_fire_vec),
      .uio_obs       (uio_obs),
      .fe_uio_out    (fe_uio_out),
      .fe_uio_oe     (fe_uio_oe),
      .top_uio_out   (top_uio_out),
      .top_uio_oe    (top_uio_oe),
      .la_trig_o     (la_trig_o),
      .fuzz_active_o (fuzz_active_o),
      .csr_we        (csr_we),
      .ca            (csr_we ? ca : CSR_EXT3_CTRL),
      .csr_wdata     (csr_wdata),
      .csr_rdata     (csr_rdata),
      .csr_hit       (csr_hit)
  );

  // Black-box configuration shadow from CSR writes
  reg [2:0] cfg_fault_mode_m;
  reg       cfg_idle_pol_m;
  reg       cfg_stretch_sync_m;
  reg [7:0] cfg_pin_mask_m;
  reg       known_idle_m;

  wire csr_arm_cmd    = csr_we && (ca == CSR_EXT3_CTRL) && csr_wdata[0];
  wire csr_disarm_cmd = csr_we && (ca == CSR_EXT3_CTRL) && csr_wdata[1];
  wire need_sync_m    = (cfg_fault_mode_m == EXT3_FMODE_CLK_STRETCH) && cfg_stretch_sync_m;
  wire masked_low_m   = ((uio_obs & cfg_pin_mask_m) == 8'd0);

  reg prev_idle_no_arm;
  reg prev_disarm;
  reg prev_sync_block;

  always @(posedge clk) begin
    if (rst) begin
      cfg_fault_mode_m   <= EXT3_FMODE_BITFLIP;
      cfg_idle_pol_m     <= 1'b0;
      cfg_stretch_sync_m <= 1'b0;
      cfg_pin_mask_m     <= 8'd0;
      known_idle_m       <= 1'b1;
      prev_idle_no_arm   <= 1'b0;
      prev_disarm        <= 1'b0;
      prev_sync_block    <= 1'b0;
    end else begin
      prev_idle_no_arm <= known_idle_m && (!csr_arm_cmd || csr_disarm_cmd);
      prev_disarm      <= csr_disarm_cmd;
      prev_sync_block  <= !csr_disarm_cmd && !csr_arm_cmd && !fuzz_active_o &&
                          need_sync_m && !masked_low_m;

      if (csr_we) begin
        if (ca == CSR_EXT3_PIN_MASK)
          cfg_pin_mask_m <= csr_wdata[7:0];
        if (ca == CSR_EXT3_CTRL) begin
          cfg_idle_pol_m     <= csr_wdata[3];
          cfg_fault_mode_m   <= csr_wdata[6:4];
          cfg_stretch_sync_m <= csr_wdata[11];
          if (csr_disarm_cmd)
            known_idle_m <= 1'b1;
          else if (csr_arm_cmd)
            known_idle_m <= 1'b0;
        end
      end
    end
  end

  wire upstream_od_safe = ((fe_uio_oe & fe_uio_out) == 8'd0);
  wire mode_is_od_safe  = (cfg_fault_mode_m == EXT3_FMODE_STUCK0) ||
                          (cfg_fault_mode_m == EXT3_FMODE_CLK_STRETCH) ||
                          (cfg_fault_mode_m == EXT3_FMODE_FORCE_Z) ||
                          ((cfg_fault_mode_m == EXT3_FMODE_PULSE_SHORTEN) && !cfg_idle_pol_m) ||
                          (cfg_fault_mode_m == 3'd6) ||
                          (cfg_fault_mode_m == 3'd7);

  assign prop_od_unmasked_safe =
      !upstream_od_safe ||
      ((((top_uio_out ^ fe_uio_out) & ~cfg_pin_mask_m) == 8'd0) &&
       (((top_uio_oe  ^ fe_uio_oe)  & ~cfg_pin_mask_m) == 8'd0) &&
       (((top_uio_oe & top_uio_out) & ~cfg_pin_mask_m) == 8'd0));

  assign prop_od_safe_modes =
      !(upstream_od_safe && mode_is_od_safe) ||
      ((top_uio_oe & top_uio_out) == 8'd0);

  assign prop_nonactive_transparent =
      fuzz_active_o || ((top_uio_out == fe_uio_out) && (top_uio_oe == fe_uio_oe));

  assign prop_idle_stays_idle =
      !prev_idle_no_arm ||
      (!fuzz_active_o && !la_trig_o && (csr_we || !csr_rdata[0]));

  assign prop_disarm_clean =
      !prev_disarm || (!fuzz_active_o && (csr_we || !csr_rdata[0]));

  assign prop_stretch_sync_safe = !prev_sync_block || !fuzz_active_o;

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(*) begin
    if (!f_past_valid) assume (rst);
    assert (prop_od_unmasked_safe);
    assert (prop_od_safe_modes);
    assert (prop_nonactive_transparent);
    if (f_past_valid) begin
      assert (prop_idle_stays_idle);
      assert (prop_disarm_clean);
      assert (prop_stretch_sync_safe);
    end
  end
`endif

endmodule
