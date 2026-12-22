# Builds the database that Project.IRDropReport checks (librelane_plugin_sram_pdn.py).
source $::env(_TCL_ENV_IN)
foreach lef $::env(CHECK_LEFS) {
    read_lef $lef
}
read_def $::env(CHECK_DEF)
write_db $::env(CHECK_ODB)
