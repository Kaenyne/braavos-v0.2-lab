# BRAAVOS v0.4.1 — PnR-Only Surgical SRAM Input Slew Constraint
#
# 1. Sources LibreLane's official base.sdc verbatim (preserving CLOCK_PERIOD,
#    clock uncertainty/transition, ideal vs. propagated clock handling, IO delays,
#    pin loads, driving cells, derates, and global 0.75 ns max_transition / 10 fanout).
# 2. Tightens max_transition to 0.38 ns ONLY on the 4 IHP SRAM macro data/addr/ctrl
#    input pins (whose characterized .lib limit is 0.5952 ns slow / 0.476 ns typ).
#    This repairs weak SRAM input drivers (e.g., sg13cmos5l_mux2_1 on u_be_sram/A_DIN)
#    with ~20-40 local buffers instead of thousands of global stdcell buffers.
# 3. SIGNOFF_SDC_FILE remains unset so final post-PnR sign-off STA evaluates against
#    Tiny Tapeout's unmodified official constraints and macro .lib limits.

if {[info exists ::env(FALLBACK_SDC)] && [file exists $::env(FALLBACK_SDC)]} {
  source $::env(FALLBACK_SDC)
} else {
  create_clock -name clk -period 16.6670 [get_ports {clk}]
  set_clock_transition 0.1500 [get_clocks {clk}]
  set_clock_uncertainty 0.2500 [get_clocks {clk}]
  if {!([info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS))} {
    set_propagated_clock [get_clocks {clk}]
  }
  set_input_delay 3.3334 -clock [get_clocks {clk}] -add_delay [get_ports {ena rst_n ui_in[*] uio_in[*]}]
  set_output_delay 3.3334 -clock [get_clocks {clk}] -add_delay [get_ports {uo_out[*] uio_out[*] uio_oe[*]}]
  set_load -pin_load 0.0060 [get_ports {uo_out[*] uio_out[*] uio_oe[*]}]
  set_driving_cell -lib_cell sg13cmos5l_buf_4 -pin {X} -input_transition_rise 0.0000 -input_transition_fall 0.0000 [get_ports {clk ena rst_n ui_in[*] uio_in[*]}]
  set_timing_derate -early 0.9500
  set_timing_derate -late 1.0500
  set_max_transition 0.7500 [current_design]
  set_max_fanout 10.0000 [current_design]
}

set _sram_pin_count 0
foreach _sram {u_be_sram u_core.u_code_sram_lo u_core.u_code_sram_hi u_la_fuzz.u_la_sram} {
  foreach _pat {A_DIN* A_ADDR* A_MEN A_WEN A_REN A_BM*} {
    set _pins [get_pins -quiet "${_sram}/${_pat}"]
    if {[llength $_pins] > 0} {
      set_max_transition 0.3800 $_pins
      incr _sram_pin_count [llength $_pins]
    }
  }
}
puts "\[BRAAVOS PnR SDC\] Applied surgical 0.38 ns max_transition to ${_sram_pin_count} IHP SRAM input pins."
