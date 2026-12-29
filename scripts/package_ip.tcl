# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 sScope Contributors
# Package the four Siderix-compiled sScope PL engines (`sscope_scope_pl`,
# `sscope_spec_pl`, `sscope_vna_pl`, `sscope_display_pl`) as local Vivado IP cores.

set script_dir [file dirname [file normalize [info script]]]
if {![info exists repo_root]} { set repo_root [file normalize "$script_dir/.."] }
if {![info exists build_dir]} { set build_dir [file normalize "$repo_root/build"] }

proc sscope_add_port_map {bus logical physical} {
  set map [ipx::add_port_map $logical $bus]
  set_property physical_name $physical $map
}

proc sscope_add_bus_parameter {bus name value} {
  set param [ipx::add_bus_parameter $name $bus]
  set_property value $value $param
}

proc sscope_add_axis {core name mode bytes has_tlast} {
  set axis_bus [ipx::add_bus_interface $name $core]
  set_property abstraction_type_vlnv xilinx.com:interface:axis_rtl:1.0 $axis_bus
  set_property bus_type_vlnv xilinx.com:interface:axis:1.0 $axis_bus
  set_property interface_mode $mode $axis_bus
  sscope_add_bus_parameter $axis_bus TDATA_NUM_BYTES $bytes
  sscope_add_port_map $axis_bus TDATA  ${name}_tdata
  sscope_add_port_map $axis_bus TVALID ${name}_tvalid
  sscope_add_port_map $axis_bus TREADY ${name}_tready
  if {$has_tlast} {
    sscope_add_port_map $axis_bus TLAST ${name}_tlast
  }
}

proc sscope_package_ip {repo_root build_dir ip_name assoc_busif axis_specs} {
  set ip_root [file normalize "$build_dir/ip_repo/$ip_name"]
  if {[file exists $ip_root]} { file delete -force $ip_root }
  set ip_proj [file normalize "$build_dir/ip_packager_project/$ip_name"]
  if {[file exists $ip_proj]} { file delete -force $ip_proj }

  create_project package_${ip_name} $ip_proj -part xczu48dr-ffvg1517-2-e -force
  set_property target_language Verilog [current_project]

  set ooc_xdc "$ip_proj/kernel_ooc.xdc"
  set fd [open $ooc_xdc w]
  puts $fd {create_clock -name clk -period 4.166666667 [get_ports clk]}
  close $fd
  add_files -fileset constrs_1 -norecurse $ooc_xdc
  set_property USED_IN {synthesis implementation out_of_context} [get_files $ooc_xdc]

  set kernel_rtl [file normalize "$repo_root/rtl/core/${ip_name}.v"]
  add_files -norecurse $kernel_rtl
  set_property file_type SystemVerilog [get_files $kernel_rtl]
  set_property top siderix_kernel [current_fileset]
  update_compile_order -fileset sources_1

  ipx::package_project -root_dir $ip_root -vendor siderix.org -library siderix -taxonomy /Siderix -import_files -force
  set core [ipx::current_core]
  set_property name $ip_name $core
  set_property version 1.0 $core
  set_property display_name "sScope $ip_name" $core

  set clk_bus [ipx::add_bus_interface clk $core]
  set_property abstraction_type_vlnv xilinx.com:signal:clock_rtl:1.0 $clk_bus
  set_property bus_type_vlnv xilinx.com:signal:clock:1.0 $clk_bus
  set_property interface_mode slave $clk_bus
  sscope_add_port_map $clk_bus CLK clk
  sscope_add_bus_parameter $clk_bus FREQ_HZ 240000000
  sscope_add_bus_parameter $clk_bus ASSOCIATED_BUSIF $assoc_busif
  sscope_add_bus_parameter $clk_bus ASSOCIATED_RESET rst_n

  set rst_bus [ipx::add_bus_interface rst_n $core]
  set_property abstraction_type_vlnv xilinx.com:signal:reset_rtl:1.0 $rst_bus
  set_property bus_type_vlnv xilinx.com:signal:reset:1.0 $rst_bus
  set_property interface_mode slave $rst_bus
  sscope_add_port_map $rst_bus RST rst_n
  sscope_add_bus_parameter $rst_bus POLARITY ACTIVE_LOW

  foreach spec $axis_specs {
    lassign $spec bus_name mode bytes has_tlast
    sscope_add_axis $core $bus_name $mode $bytes $has_tlast
  }

  ipx::update_checksums $core
  ipx::check_integrity $core
  ipx::save_core $core
  close_project
  puts "Packaged sScope IP: $ip_root/component.xml"
}

sscope_package_ip $repo_root $build_dir sscope_scope_pl {m_axis_out:s_axis_cfg:s_axis_adc} {
  {m_axis_out master  4 1}
  {s_axis_cfg slave   8 0}
  {s_axis_adc slave  32 0}
}

sscope_package_ip $repo_root $build_dir sscope_spec_pl {m_axis_out:s_axis_in} {
  {m_axis_out master  4 1}
  {s_axis_in  slave   8 0}
}

sscope_package_ip $repo_root $build_dir sscope_vna_pl {m_axis_dac:m_axis_iq:s_axis_cfg:s_axis_adc} {
  {m_axis_dac master  4 0}
  {m_axis_iq  master  4 1}
  {s_axis_cfg slave   8 0}
  {s_axis_adc slave   8 0}
}

sscope_package_ip $repo_root $build_dir sscope_display_pl {s_axis_cmd:s_s2mm_sts:m_s2mm_cmd:m_s2mm_data:m_axis_done} {
  {s_axis_cmd  slave   4 0}
  {s_s2mm_sts  slave   1 0}
  {m_s2mm_cmd  master 16 0}
  {m_s2mm_data master  8 1}
  {m_axis_done master  4 1}
}
