# Builds the database that Project.IRDropReport checks (librelane_plugin_sram_pdn_v02.py).
# Supports newline-delimited CHECK_LEFS_LIST (whitespace-safe) with fallback to space-delimited CHECK_LEFS.
source $::env(_TCL_ENV_IN)
if { [info exists ::env(CHECK_LEFS_LIST)] && $::env(CHECK_LEFS_LIST) ne "" } {
    foreach lef [split $::env(CHECK_LEFS_LIST) "\n"] {
        set lef [string trim $lef]
        if { $lef ne "" } {
            read_lef $lef
        }
    }
} else {
    foreach lef $::env(CHECK_LEFS) {
        read_lef $lef
    }
}
read_def $::env(CHECK_DEF)
write_db $::env(CHECK_ODB)
