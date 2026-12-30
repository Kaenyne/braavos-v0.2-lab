# BRAAVOS v0.4.1 — Post-Resizer SRAM Slew Buffer Legalization & Repair
#
# Identical to LibreLane's official `repair_design_postgrt.tcl`, with ONE
# upfront `dpl.tcl` legalization right after `read_current_odb` so the
# ~20-90 local `sg13cmos5l_buf_4` SRAM input buffers inserted by
# `odb_buffer_sram_inputs.py` are legalized onto adjacent stdcell rows
# before global routing and post-resizer slew/cap repair.
source $::env(SCRIPTS_DIR)/openroad/common/io.tcl
source $::env(SCRIPTS_DIR)/openroad/common/resizer.tcl

read_current_odb

# Legalize newly inserted SRAM input slew buffers BEFORE global routing
source $::env(SCRIPTS_DIR)/openroad/common/dpl.tcl

set_propagated_clock [all_clocks]

set_dont_touch_objects

# set rc values
source $::env(SCRIPTS_DIR)/openroad/common/set_rc.tcl

# (Re-)GRT and Estimate Parasitics
source $::env(SCRIPTS_DIR)/openroad/common/grt.tcl
estimate_parasitics -global_routing

# Repair Design (re-catches any slew/cap violations left by ResizerTimingPostGRT
# or on input nets feeding the newly inserted local SRAM buffers)
set arg_list [list]
lappend arg_list -verbose
lappend arg_list -max_wire_length $::env(GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH)
lappend arg_list -slew_margin $::env(GRT_DESIGN_REPAIR_MAX_SLEW_PCT)
lappend arg_list -cap_margin $::env(GRT_DESIGN_REPAIR_MAX_CAP_PCT)
if { $::env(GRT_DESIGN_REPAIR_MAX_UTILIZATION) > 0 } {
    lappend arg_list -max_utilization $::env(GRT_DESIGN_REPAIR_MAX_UTILIZATION)
}
log_cmd repair_design {*}$arg_list

# Re-DPL and GRT
source $::env(SCRIPTS_DIR)/openroad/common/dpl.tcl
unset_dont_touch_objects
if { $::env(GRT_DESIGN_REPAIR_RUN_GRT) } {
    source $::env(SCRIPTS_DIR)/openroad/common/grt.tcl
}

write_views
