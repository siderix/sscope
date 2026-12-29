# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 sScope Contributors
# Create the standalone RFSoC 4x2 Vivado project and register constraints + adapters.

set script_dir [file dirname [file normalize [info script]]]
if {![info exists repo_root]} { set repo_root [file normalize "$script_dir/.."] }
if {![info exists build_dir]} { set build_dir [file normalize "$repo_root/build"] }

set project_name sscope_rfsoc4x2
set project_dir [file normalize "$build_dir/vivado_project/$project_name"]
if {[file exists $project_dir]} { file delete -force $project_dir }

if {[info exists ::env(VIVADO_BOARD_REPO)] && $::env(VIVADO_BOARD_REPO) ne ""} {
  set_param board.repoPaths [list [file normalize $::env(VIVADO_BOARD_REPO)]]
}

create_project $project_name $project_dir -part xczu48dr-ffvg1517-2-e -force
set_property BOARD_PART realdigital.org:rfsoc4x2:part0:1.0 [current_project]
set_property target_language Verilog [current_project]
set_property XPM_LIBRARIES {XPM_CDC XPM_FIFO XPM_MEMORY} [current_project]
set_property ip_repo_paths [list [file normalize "$build_dir/ip_repo"]] [current_project]
update_ip_catalog

foreach xdc_file [glob -nocomplain "$repo_root/constraints/*.xdc" "$repo_root/constraints/*.tcl"] {
  add_files -fileset constrs_1 -norecurse $xdc_file
}
set_property PROCESSING_ORDER LATE [get_files -quiet [file join $repo_root constraints sscope_cdc.xdc]]

set loose_rtl [glob -nocomplain "$repo_root/rtl/adapters/*.v" "$repo_root/rtl/adapters/*.sv"]
if {[llength $loose_rtl] != 0} {
  add_files -norecurse $loose_rtl
}
update_compile_order -fileset sources_1
