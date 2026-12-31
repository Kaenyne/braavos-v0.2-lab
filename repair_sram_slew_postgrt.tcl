# BRAAVOS v0.4.1 — Surgical Post-Resizer SRAM Slew Buffer Legalization & GRT
#
# Legalizes the local sg13cmos5l_buf_4 SRAM input buffers inserted by
# odb_buffer_sram_inputs.py after ResizerTimingPostGRT and refreshes global
# routing WITHOUT re-running full-chip repair_design.
source $::env(SCRIPTS_DIR)/openroad/common/io.tcl

read_current_odb

# Legalize newly inserted local SRAM input buffers onto adjacent stdcell rows
source $::env(SCRIPTS_DIR)/openroad/common/dpl.tcl

set_propagated_clock [all_clocks]

# Refresh global routing guides for the newly split local SRAM input nets
source $::env(SCRIPTS_DIR)/openroad/common/grt.tcl

write_views
