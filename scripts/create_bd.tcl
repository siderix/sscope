# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 sScope Contributors
# Compose and validate the standalone RFSoC 4x2 `sscope_soc` Block Design.

set script_dir [file dirname [file normalize [info script]]]
if {![info exists repo_root]} { set repo_root [file normalize "$script_dir/.."] }
if {![info exists build_dir]} { set build_dir [file normalize "$repo_root/build"] }
set design_name sscope_soc
proc siderix_bd_object {command name} {
  set objects [$command -quiet $name]
  if {[llength $objects] != 1} {error "expected one $command endpoint: $name"}
  return $objects
}
create_bd_design $design_name
current_bd_design $design_name
if {[package vcompare [version -short] {2022.1}] < 0} {
  error "board requires Vivado 2022.1 or newer; running [version -short]"
}
set required_ips [list {siderix.org:siderix:sscope_scope_pl:1.0} {siderix.org:siderix:sscope_spec_pl:1.0} {siderix.org:siderix:sscope_vna_pl:1.0} {siderix.org:siderix:sscope_display_pl:1.0} {xilinx.com:ip:axi_datamover:5.1} {xilinx.com:ip:axi_dma:7.1} {xilinx.com:ip:axi_gpio:2.0} {xilinx.com:ip:axis_data_fifo:2.0} {xilinx.com:ip:axis_subset_converter:1.1} {xilinx.com:ip:clk_wiz:6.0} {xilinx.com:ip:proc_sys_reset:5.0} {xilinx.com:ip:smartconnect:1.0} {xilinx.com:ip:usp_rf_data_converter:2.6} {xilinx.com:ip:util_ds_buf:2.2} {xilinx.com:ip:xlconstant:1.1} {xilinx.com:ip:xpm_cdc_gen:1.0} {xilinx.com:ip:zynq_ultra_ps_e:3.5}]
set missing_ips [list]
foreach ip_vlnv $required_ips {
  if {[get_ipdefs -all $ip_vlnv] eq ""} { lappend missing_ips $ip_vlnv }
}
if {[llength $missing_ips] != 0} { error "Missing IP definitions: $missing_ips" }
set adc0_clk [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 adc0_clk]
set_property -dict [list \
  CONFIG.FREQ_HZ {491520000} \
] $adc0_clk
set adc2_clk [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 adc2_clk]
set_property -dict [list \
  CONFIG.FREQ_HZ {491520000} \
] $adc2_clk
set dac0_clk [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 dac0_clk]
set_property -dict [list \
  CONFIG.FREQ_HZ {491520000} \
] $dac0_clk
set dac2_clk [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 dac2_clk]
set_property -dict [list \
  CONFIG.FREQ_HZ {491520000} \
] $dac2_clk
set radio_ref [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 radio_ref]
set_property -dict [list \
  CONFIG.FREQ_HZ {122880000} \
] $radio_ref
set radio_sysref [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 radio_sysref]
set_property -dict [list \
  CONFIG.FREQ_HZ {7680000} \
] $radio_sysref
set sysref_in [create_bd_intf_port -mode Slave -vlnv xilinx.com:display_usp_rf_data_converter:diff_pins_rtl:1.0 sysref_in]
set vin0_01 [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin0_01]
set vin0_23 [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin0_23]
set vin2_01 [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin2_01]
set vin2_23 [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin2_23]
set vout00 [create_bd_intf_port -mode Master -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vout00]
set vout20 [create_bd_intf_port -mode Master -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vout20]
set adc_front [create_bd_cell -type module -reference sscope_adc_front adc_front]
set adc_reset [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 adc_reset]
set control [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 control]
set ctrl_gpio [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 ctrl_gpio]
set dac_reset [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 dac_reset]
set dac_tx_gate [create_bd_cell -type module -reference sscope_dac_tx_gate dac_tx_gate]
set disp_cmd_conv [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_subset_converter:1.1 disp_cmd_conv]
set disp_data_conv [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_subset_converter:1.1 disp_data_conv]
set disp_data_fifo [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 disp_data_fifo]
set disp_datamover [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_datamover:5.1 disp_datamover]
set disp_dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 disp_dma]
set disp_hp2_sc [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 disp_hp2_sc]
set disp_sts_conv [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_subset_converter:1.1 disp_sts_conv]
set hp0_sc [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 hp0_sc]
set hp1_sc [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 hp1_sc]
set mts_bufg_clk [create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 mts_bufg_clk]
set mts_clk_wiz [create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz:6.0 mts_clk_wiz]
set mts_ibufds_clk [create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 mts_ibufds_clk]
set mts_ibufds_sysref [create_bd_cell -type ip -vlnv xilinx.com:ip:util_ds_buf:2.2 mts_ibufds_sysref]
set one [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 one]
set pl_clk_wiz [create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz:6.0 pl_clk_wiz]
set pl_reset [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 pl_reset]
set pl_router [create_bd_cell -type module -reference sscope_pl_router pl_router]
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:3.5 ps]
set ps_reset [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 ps_reset]
set raw_dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 raw_dma]
set rfdc [create_bd_cell -type ip -vlnv xilinx.com:ip:usp_rf_data_converter:2.6 rfdc]
set rx_fifo_a [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rx_fifo_a]
set rx_fifo_b [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rx_fifo_b]
set rx_fifo_c [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rx_fifo_c]
set rx_fifo_d [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 rx_fifo_d]
set scope_cfg0_gpio [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 scope_cfg0_gpio]
set scope_cfg1_gpio [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 scope_cfg1_gpio]
set scope_dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 scope_dma]
set spec_cfg0_gpio [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 spec_cfg0_gpio]
set spec_cfg1_gpio [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 spec_cfg1_gpio]
set spec_dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 spec_dma]
set sscope_display_pl [create_bd_cell -type ip -vlnv siderix.org:siderix:sscope_display_pl:1.0 sscope_display_pl]
set sscope_scope_pl [create_bd_cell -type ip -vlnv siderix.org:siderix:sscope_scope_pl:1.0 sscope_scope_pl]
set sscope_spec_pl [create_bd_cell -type ip -vlnv siderix.org:siderix:sscope_spec_pl:1.0 sscope_spec_pl]
set sscope_vna_pl [create_bd_cell -type ip -vlnv siderix.org:siderix:sscope_vna_pl:1.0 sscope_vna_pl]
set sync_cap_req [create_bd_cell -type ip -vlnv xilinx.com:ip:xpm_cdc_gen:1.0 sync_cap_req]
set sync_mts_locked [create_bd_cell -type ip -vlnv xilinx.com:ip:xpm_cdc_gen:1.0 sync_mts_locked]
set sync_sysref_adc [create_bd_cell -type ip -vlnv xilinx.com:ip:xpm_cdc_gen:1.0 sync_sysref_adc]
set sync_sysref_dac [create_bd_cell -type ip -vlnv xilinx.com:ip:xpm_cdc_gen:1.0 sync_sysref_dac]
set sync_tx_arm [create_bd_cell -type ip -vlnv xilinx.com:ip:xpm_cdc_gen:1.0 sync_tx_arm]
set sync_vna_rx_en [create_bd_cell -type ip -vlnv xilinx.com:ip:xpm_cdc_gen:1.0 sync_vna_rx_en]
set vna_dma [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 vna_dma]
set vna_rx_fifo [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 vna_rx_fifo]
set vna_tx_fifo [create_bd_cell -type ip -vlnv xilinx.com:ip:axis_data_fifo:2.0 vna_tx_fifo]
set zero [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 zero]
apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset 1} [get_bd_cells ps]
set_property -dict [list \
  CONFIG.BURST_BEATS {1368} \
] $adc_front
set_property -dict [list \
  CONFIG.NUM_CLKS {2} \
  CONFIG.NUM_MI {12} \
  CONFIG.NUM_SI {1} \
] $control
set_property -dict [list \
  CONFIG.M_HAS_TKEEP {0} \
  CONFIG.M_HAS_TLAST {0} \
  CONFIG.M_TDATA_NUM_BYTES {13} \
  CONFIG.S_HAS_TKEEP {0} \
  CONFIG.S_HAS_TLAST {0} \
  CONFIG.S_TDATA_NUM_BYTES {16} \
  CONFIG.TDATA_REMAP {tdata[103:0]} \
] $disp_cmd_conv
set_property -dict [list \
  CONFIG.M_HAS_TKEEP {1} \
  CONFIG.M_HAS_TLAST {1} \
  CONFIG.M_TDATA_NUM_BYTES {8} \
  CONFIG.S_HAS_TKEEP {0} \
  CONFIG.S_HAS_TLAST {1} \
  CONFIG.S_TDATA_NUM_BYTES {8} \
  CONFIG.TDATA_REMAP {tdata[63:0]} \
  CONFIG.TKEEP_REMAP {8'b11111111} \
  CONFIG.TLAST_REMAP {tlast[0]} \
] $disp_data_conv
set_property -dict [list \
  CONFIG.FIFO_DEPTH {512} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TKEEP {1} \
  CONFIG.HAS_TLAST {1} \
  CONFIG.IS_ACLK_ASYNC {0} \
  CONFIG.TDATA_NUM_BYTES {8} \
] $disp_data_fifo
set_property -dict [list \
  CONFIG.c_addr_width {64} \
  CONFIG.c_enable_mm2s {0} \
  CONFIG.c_enable_s2mm {1} \
  CONFIG.c_include_mm2s {Omit} \
  CONFIG.c_include_s2mm {Full} \
  CONFIG.c_include_s2mm_dre {false} \
  CONFIG.c_m_axi_s2mm_data_width {64} \
  CONFIG.c_s2mm_addr_pipe_depth {4} \
  CONFIG.c_s2mm_btt_used {23} \
  CONFIG.c_s2mm_burst_size {128} \
  CONFIG.c_s2mm_include_sf {false} \
  CONFIG.c_s2mm_support_indet_btt {false} \
  CONFIG.c_s_axis_s2mm_tdata_width {64} \
] $disp_datamover
set_property -dict [list \
  CONFIG.c_addr_width {64} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {32} \
  CONFIG.c_m_axi_s2mm_data_width {32} \
  CONFIG.c_m_axis_mm2s_tdata_width {32} \
  CONFIG.c_mm2s_burst_size {64} \
  CONFIG.c_s2mm_burst_size {16} \
  CONFIG.c_s_axis_s2mm_tdata_width {32} \
  CONFIG.c_sg_length_width {23} \
] $disp_dma
set_property -dict [list \
  CONFIG.NUM_CLKS {1} \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {3} \
] $disp_hp2_sc
set_property -dict [list \
  CONFIG.M_HAS_TKEEP {0} \
  CONFIG.M_HAS_TLAST {0} \
  CONFIG.M_TDATA_NUM_BYTES {1} \
  CONFIG.S_HAS_TKEEP {1} \
  CONFIG.S_HAS_TLAST {1} \
  CONFIG.S_TDATA_NUM_BYTES {1} \
  CONFIG.TDATA_REMAP {tdata[7:0]} \
] $disp_sts_conv
set_property -dict [list \
  CONFIG.C_ALL_INPUTS_2 {1} \
  CONFIG.C_ALL_OUTPUTS {1} \
  CONFIG.C_GPIO2_WIDTH {32} \
  CONFIG.C_GPIO_WIDTH {32} \
  CONFIG.C_IS_DUAL {1} \
] $ctrl_gpio
set_property -dict [list \
  CONFIG.NUM_CLKS {1} \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {4} \
] $hp0_sc
set_property -dict [list \
  CONFIG.NUM_CLKS {1} \
  CONFIG.NUM_MI {1} \
  CONFIG.NUM_SI {3} \
] $hp1_sc
set_property -dict [list \
  CONFIG.C_BUF_TYPE {BUFG} \
] $mts_bufg_clk
set_property -dict [list \
  CONFIG.AUTO_PRIMITIVE {MMCM} \
  CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {409.6} \
  CONFIG.CLKOUT1_USED {true} \
  CONFIG.CLKOUT2_REQUESTED_OUT_FREQ {307.2} \
  CONFIG.CLKOUT2_USED {true} \
  CONFIG.ENABLE_CLOCK_MONITOR {true} \
  CONFIG.INTERFACE_SELECTION {Enable_AXI} \
  CONFIG.NUM_OUT_CLKS {2} \
  CONFIG.PRIMITIVE {MMCM} \
  CONFIG.PRIM_IN_FREQ {122.88} \
  CONFIG.PRIM_SOURCE {No_buffer} \
  CONFIG.RESET_TYPE {ACTIVE_HIGH} \
  CONFIG.USE_LOCKED {true} \
  CONFIG.USE_PHASE_ALIGNMENT {false} \
  CONFIG.USE_RESET {true} \
] $mts_clk_wiz
set_property -dict [list \
  CONFIG.C_BUF_TYPE {IBUFDS} \
] $mts_ibufds_clk
set_property -dict [list \
  CONFIG.C_BUF_TYPE {IBUFDS} \
] $mts_ibufds_sysref
set_property -dict [list \
  CONFIG.CONST_VAL {1} \
] $one
set_property -dict [list \
  CONFIG.AUTO_PRIMITIVE {MMCM} \
  CONFIG.CLKOUT1_REQUESTED_OUT_FREQ {240.0} \
  CONFIG.CLKOUT1_USED {true} \
  CONFIG.NUM_OUT_CLKS {1} \
  CONFIG.PRIMITIVE {MMCM} \
  CONFIG.PRIM_SOURCE {No_buffer} \
  CONFIG.USE_LOCKED {true} \
  CONFIG.USE_RESET {false} \
] $pl_clk_wiz
set_property -dict [list \
  CONFIG.BURST_BEATS {1368} \
] $pl_router
set_property -dict [list \
  CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {100.000000} \
  CONFIG.PSU__FPGA_PL0_ENABLE {1} \
  CONFIG.PSU__PL_CLK0_BUF {TRUE} \
  CONFIG.PSU__SAXIGP2__DATA_WIDTH {64} \
  CONFIG.PSU__SAXIGP3__DATA_WIDTH {64} \
  CONFIG.PSU__SAXIGP4__DATA_WIDTH {64} \
  CONFIG.PSU__USE__IRQ0 {0} \
  CONFIG.PSU__USE__M_AXI_GP0 {1} \
  CONFIG.PSU__USE__M_AXI_GP1 {0} \
  CONFIG.PSU__USE__M_AXI_GP2 {0} \
  CONFIG.PSU__USE__S_AXI_GP0 {0} \
  CONFIG.PSU__USE__S_AXI_GP2 {1} \
  CONFIG.PSU__USE__S_AXI_GP3 {1} \
  CONFIG.PSU__USE__S_AXI_GP4 {1} \
] $ps
set_property -dict [list \
  CONFIG.c_addr_width {64} \
  CONFIG.c_include_mm2s {0} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_s2mm_data_width {64} \
  CONFIG.c_s2mm_burst_size {64} \
  CONFIG.c_s_axis_s2mm_tdata_width {64} \
  CONFIG.c_sg_length_width {23} \
] $raw_dma
set_property -dict [list \
  CONFIG.ADC0_Clock_Dist {0} \
  CONFIG.ADC0_Clock_Source {0} \
  CONFIG.ADC0_Enable {1} \
  CONFIG.ADC0_Multi_Tile_Sync {true} \
  CONFIG.ADC0_Outclk_Freq {307.200} \
  CONFIG.ADC0_PLL_Enable {true} \
  CONFIG.ADC0_Refclk_Freq {491.520} \
  CONFIG.ADC0_Sampling_Rate {4.91520} \
  CONFIG.ADC2_Clock_Dist {0} \
  CONFIG.ADC2_Clock_Source {2} \
  CONFIG.ADC2_Enable {1} \
  CONFIG.ADC2_Multi_Tile_Sync {true} \
  CONFIG.ADC2_Outclk_Freq {307.200} \
  CONFIG.ADC2_PLL_Enable {true} \
  CONFIG.ADC2_Refclk_Freq {491.520} \
  CONFIG.ADC2_Sampling_Rate {4.91520} \
  CONFIG.ADC_Data_Type00 {0} \
  CONFIG.ADC_Data_Type02 {0} \
  CONFIG.ADC_Data_Type20 {0} \
  CONFIG.ADC_Data_Type22 {0} \
  CONFIG.ADC_Data_Width00 {12} \
  CONFIG.ADC_Data_Width02 {12} \
  CONFIG.ADC_Data_Width20 {12} \
  CONFIG.ADC_Data_Width22 {12} \
  CONFIG.ADC_Decimation_Mode00 {1} \
  CONFIG.ADC_Decimation_Mode02 {1} \
  CONFIG.ADC_Decimation_Mode20 {1} \
  CONFIG.ADC_Decimation_Mode22 {1} \
  CONFIG.ADC_Mixer_Mode00 {2} \
  CONFIG.ADC_Mixer_Mode02 {2} \
  CONFIG.ADC_Mixer_Mode20 {2} \
  CONFIG.ADC_Mixer_Mode22 {2} \
  CONFIG.ADC_Mixer_Type00 {1} \
  CONFIG.ADC_Mixer_Type02 {1} \
  CONFIG.ADC_Mixer_Type20 {1} \
  CONFIG.ADC_Mixer_Type22 {1} \
  CONFIG.ADC_Slice00_Enable {true} \
  CONFIG.ADC_Slice02_Enable {true} \
  CONFIG.ADC_Slice20_Enable {true} \
  CONFIG.ADC_Slice22_Enable {true} \
  CONFIG.Axiclk_Freq {100.000} \
  CONFIG.DAC0_Clock_Dist {0} \
  CONFIG.DAC0_Clock_Source {4} \
  CONFIG.DAC0_Enable {1} \
  CONFIG.DAC0_Multi_Tile_Sync {true} \
  CONFIG.DAC0_Outclk_Freq {307.200} \
  CONFIG.DAC0_PLL_Enable {true} \
  CONFIG.DAC0_Refclk_Freq {491.520} \
  CONFIG.DAC0_Sampling_Rate {4.91520} \
  CONFIG.DAC0_VOP {30} \
  CONFIG.DAC2_Clock_Dist {0} \
  CONFIG.DAC2_Clock_Source {6} \
  CONFIG.DAC2_Enable {1} \
  CONFIG.DAC2_Multi_Tile_Sync {true} \
  CONFIG.DAC2_Outclk_Freq {307.200} \
  CONFIG.DAC2_PLL_Enable {true} \
  CONFIG.DAC2_Refclk_Freq {491.520} \
  CONFIG.DAC2_Sampling_Rate {4.91520} \
  CONFIG.DAC2_VOP {30} \
  CONFIG.DAC_Data_Type00 {0} \
  CONFIG.DAC_Data_Type20 {0} \
  CONFIG.DAC_Data_Width00 {16} \
  CONFIG.DAC_Data_Width20 {16} \
  CONFIG.DAC_Interpolation_Mode00 {1} \
  CONFIG.DAC_Interpolation_Mode20 {1} \
  CONFIG.DAC_Mixer_Mode00 {2} \
  CONFIG.DAC_Mixer_Mode20 {2} \
  CONFIG.DAC_Mixer_Type00 {1} \
  CONFIG.DAC_Mixer_Type20 {1} \
  CONFIG.DAC_Slice00_Enable {true} \
  CONFIG.DAC_Slice20_Enable {true} \
  CONFIG.DAC_VOP_Mode {1} \
] $rfdc
set_property -dict [list \
  CONFIG.FIFO_DEPTH {2048} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TLAST {0} \
  CONFIG.IS_ACLK_ASYNC {1} \
  CONFIG.TDATA_NUM_BYTES {24} \
] $rx_fifo_a
set_property -dict [list \
  CONFIG.FIFO_DEPTH {2048} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TLAST {0} \
  CONFIG.IS_ACLK_ASYNC {1} \
  CONFIG.TDATA_NUM_BYTES {24} \
] $rx_fifo_b
set_property -dict [list \
  CONFIG.FIFO_DEPTH {2048} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TLAST {0} \
  CONFIG.IS_ACLK_ASYNC {1} \
  CONFIG.TDATA_NUM_BYTES {24} \
] $rx_fifo_c
set_property -dict [list \
  CONFIG.FIFO_DEPTH {2048} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TLAST {0} \
  CONFIG.IS_ACLK_ASYNC {1} \
  CONFIG.TDATA_NUM_BYTES {24} \
] $rx_fifo_d
set_property -dict [list \
  CONFIG.C_ALL_OUTPUTS {1} \
  CONFIG.C_ALL_OUTPUTS_2 {1} \
  CONFIG.C_GPIO2_WIDTH {32} \
  CONFIG.C_GPIO_WIDTH {32} \
  CONFIG.C_IS_DUAL {1} \
] $scope_cfg0_gpio
set_property -dict [list \
  CONFIG.C_ALL_OUTPUTS {1} \
  CONFIG.C_ALL_OUTPUTS_2 {1} \
  CONFIG.C_GPIO2_WIDTH {32} \
  CONFIG.C_GPIO_WIDTH {32} \
  CONFIG.C_IS_DUAL {1} \
] $scope_cfg1_gpio
set_property -dict [list \
  CONFIG.c_addr_width {64} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axi_s2mm_data_width {32} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {64} \
  CONFIG.c_s2mm_burst_size {64} \
  CONFIG.c_s_axis_s2mm_tdata_width {32} \
  CONFIG.c_sg_length_width {23} \
] $scope_dma
set_property -dict [list \
  CONFIG.C_ALL_OUTPUTS {1} \
  CONFIG.C_ALL_OUTPUTS_2 {1} \
  CONFIG.C_GPIO2_WIDTH {32} \
  CONFIG.C_GPIO_WIDTH {32} \
  CONFIG.C_IS_DUAL {1} \
] $spec_cfg0_gpio
set_property -dict [list \
  CONFIG.C_ALL_OUTPUTS {1} \
  CONFIG.C_ALL_OUTPUTS_2 {1} \
  CONFIG.C_GPIO2_WIDTH {32} \
  CONFIG.C_GPIO_WIDTH {32} \
  CONFIG.C_IS_DUAL {1} \
] $spec_cfg1_gpio
set_property -dict [list \
  CONFIG.c_addr_width {64} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axi_s2mm_data_width {32} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {64} \
  CONFIG.c_s2mm_burst_size {64} \
  CONFIG.c_s_axis_s2mm_tdata_width {32} \
  CONFIG.c_sg_length_width {23} \
] $spec_dma
set_property -dict [list \
  CONFIG.CDC_TYPE {xpm_cdc_single} \
  CONFIG.DEST_SYNC_FF {2} \
  CONFIG.INIT_SYNC_FF {true} \
  CONFIG.SRC_INPUT_REG {true} \
  CONFIG.WIDTH {1} \
] $sync_cap_req
set_property -dict [list \
  CONFIG.CDC_TYPE {xpm_cdc_single} \
  CONFIG.DEST_SYNC_FF {2} \
  CONFIG.INIT_SYNC_FF {true} \
  CONFIG.SRC_INPUT_REG {false} \
  CONFIG.WIDTH {1} \
] $sync_mts_locked
set_property -dict [list \
  CONFIG.CDC_TYPE {xpm_cdc_single} \
  CONFIG.DEST_SYNC_FF {2} \
  CONFIG.INIT_SYNC_FF {true} \
  CONFIG.SRC_INPUT_REG {true} \
  CONFIG.WIDTH {1} \
] $sync_sysref_adc
set_property -dict [list \
  CONFIG.CDC_TYPE {xpm_cdc_single} \
  CONFIG.DEST_SYNC_FF {2} \
  CONFIG.INIT_SYNC_FF {true} \
  CONFIG.SRC_INPUT_REG {true} \
  CONFIG.WIDTH {1} \
] $sync_sysref_dac
set_property -dict [list \
  CONFIG.CDC_TYPE {xpm_cdc_single} \
  CONFIG.DEST_SYNC_FF {2} \
  CONFIG.INIT_SYNC_FF {true} \
  CONFIG.SRC_INPUT_REG {true} \
  CONFIG.WIDTH {1} \
] $sync_tx_arm
set_property -dict [list \
  CONFIG.CDC_TYPE {xpm_cdc_single} \
  CONFIG.DEST_SYNC_FF {2} \
  CONFIG.INIT_SYNC_FF {true} \
  CONFIG.SRC_INPUT_REG {true} \
  CONFIG.WIDTH {1} \
] $sync_vna_rx_en
set_property -dict [list \
  CONFIG.c_addr_width {64} \
  CONFIG.c_include_sg {0} \
  CONFIG.c_m_axi_mm2s_data_width {64} \
  CONFIG.c_m_axi_s2mm_data_width {32} \
  CONFIG.c_m_axis_mm2s_tdata_width {64} \
  CONFIG.c_mm2s_burst_size {64} \
  CONFIG.c_s2mm_burst_size {64} \
  CONFIG.c_s_axis_s2mm_tdata_width {32} \
  CONFIG.c_sg_length_width {23} \
] $vna_dma
set_property -dict [list \
  CONFIG.FIFO_DEPTH {512} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TLAST {0} \
  CONFIG.IS_ACLK_ASYNC {1} \
  CONFIG.TDATA_NUM_BYTES {8} \
] $vna_rx_fifo
set_property -dict [list \
  CONFIG.FIFO_DEPTH {512} \
  CONFIG.FIFO_MEMORY_TYPE {block} \
  CONFIG.HAS_TLAST {0} \
  CONFIG.IS_ACLK_ASYNC {1} \
  CONFIG.TDATA_NUM_BYTES {4} \
] $vna_tx_fifo
set_property -dict [list \
  CONFIG.CONST_VAL {0} \
] $zero
connect_bd_intf_net -intf_net ps_M_AXI_HPM0_FPD_to_control_S00_AXI [siderix_bd_object get_bd_intf_pins ps/M_AXI_HPM0_FPD] [siderix_bd_object get_bd_intf_pins control/S00_AXI]
connect_bd_intf_net -intf_net control_M00_AXI_to_rfdc_s_axi [siderix_bd_object get_bd_intf_pins control/M00_AXI] [siderix_bd_object get_bd_intf_pins rfdc/s_axi]
connect_bd_intf_net -intf_net control_M01_AXI_to_mts_clk_wiz_s_axi_lite [siderix_bd_object get_bd_intf_pins control/M01_AXI] [siderix_bd_object get_bd_intf_pins mts_clk_wiz/s_axi_lite]
connect_bd_intf_net -intf_net control_M02_AXI_to_ctrl_gpio_S_AXI [siderix_bd_object get_bd_intf_pins control/M02_AXI] [siderix_bd_object get_bd_intf_pins ctrl_gpio/S_AXI]
connect_bd_intf_net -intf_net control_M03_AXI_to_spec_cfg0_gpio_S_AXI [siderix_bd_object get_bd_intf_pins control/M03_AXI] [siderix_bd_object get_bd_intf_pins spec_cfg0_gpio/S_AXI]
connect_bd_intf_net -intf_net control_M04_AXI_to_spec_cfg1_gpio_S_AXI [siderix_bd_object get_bd_intf_pins control/M04_AXI] [siderix_bd_object get_bd_intf_pins spec_cfg1_gpio/S_AXI]
connect_bd_intf_net -intf_net control_M05_AXI_to_scope_cfg0_gpio_S_AXI [siderix_bd_object get_bd_intf_pins control/M05_AXI] [siderix_bd_object get_bd_intf_pins scope_cfg0_gpio/S_AXI]
connect_bd_intf_net -intf_net control_M06_AXI_to_scope_cfg1_gpio_S_AXI [siderix_bd_object get_bd_intf_pins control/M06_AXI] [siderix_bd_object get_bd_intf_pins scope_cfg1_gpio/S_AXI]
connect_bd_intf_net -intf_net control_M07_AXI_to_spec_dma_S_AXI_LITE [siderix_bd_object get_bd_intf_pins control/M07_AXI] [siderix_bd_object get_bd_intf_pins spec_dma/S_AXI_LITE]
connect_bd_intf_net -intf_net control_M08_AXI_to_scope_dma_S_AXI_LITE [siderix_bd_object get_bd_intf_pins control/M08_AXI] [siderix_bd_object get_bd_intf_pins scope_dma/S_AXI_LITE]
connect_bd_intf_net -intf_net control_M09_AXI_to_vna_dma_S_AXI_LITE [siderix_bd_object get_bd_intf_pins control/M09_AXI] [siderix_bd_object get_bd_intf_pins vna_dma/S_AXI_LITE]
connect_bd_intf_net -intf_net control_M10_AXI_to_raw_dma_S_AXI_LITE [siderix_bd_object get_bd_intf_pins control/M10_AXI] [siderix_bd_object get_bd_intf_pins raw_dma/S_AXI_LITE]
connect_bd_intf_net -intf_net control_M11_AXI_to_disp_dma_S_AXI_LITE [siderix_bd_object get_bd_intf_pins control/M11_AXI] [siderix_bd_object get_bd_intf_pins disp_dma/S_AXI_LITE]
connect_bd_intf_net -intf_net adc0_clk_to_rfdc_adc0_clk [siderix_bd_object get_bd_intf_ports adc0_clk] [siderix_bd_object get_bd_intf_pins rfdc/adc0_clk]
connect_bd_intf_net -intf_net adc2_clk_to_rfdc_adc2_clk [siderix_bd_object get_bd_intf_ports adc2_clk] [siderix_bd_object get_bd_intf_pins rfdc/adc2_clk]
connect_bd_intf_net -intf_net dac0_clk_to_rfdc_dac0_clk [siderix_bd_object get_bd_intf_ports dac0_clk] [siderix_bd_object get_bd_intf_pins rfdc/dac0_clk]
connect_bd_intf_net -intf_net dac2_clk_to_rfdc_dac2_clk [siderix_bd_object get_bd_intf_ports dac2_clk] [siderix_bd_object get_bd_intf_pins rfdc/dac2_clk]
connect_bd_intf_net -intf_net sysref_in_to_rfdc_sysref_in [siderix_bd_object get_bd_intf_ports sysref_in] [siderix_bd_object get_bd_intf_pins rfdc/sysref_in]
connect_bd_intf_net -intf_net vin2_23_to_rfdc_vin2_23 [siderix_bd_object get_bd_intf_ports vin2_23] [siderix_bd_object get_bd_intf_pins rfdc/vin2_23]
connect_bd_intf_net -intf_net vin2_01_to_rfdc_vin2_01 [siderix_bd_object get_bd_intf_ports vin2_01] [siderix_bd_object get_bd_intf_pins rfdc/vin2_01]
connect_bd_intf_net -intf_net vin0_23_to_rfdc_vin0_23 [siderix_bd_object get_bd_intf_ports vin0_23] [siderix_bd_object get_bd_intf_pins rfdc/vin0_23]
connect_bd_intf_net -intf_net vin0_01_to_rfdc_vin0_01 [siderix_bd_object get_bd_intf_ports vin0_01] [siderix_bd_object get_bd_intf_pins rfdc/vin0_01]
connect_bd_intf_net -intf_net vout20_to_rfdc_vout20 [siderix_bd_object get_bd_intf_ports vout20] [siderix_bd_object get_bd_intf_pins rfdc/vout20]
connect_bd_intf_net -intf_net vout00_to_rfdc_vout00 [siderix_bd_object get_bd_intf_ports vout00] [siderix_bd_object get_bd_intf_pins rfdc/vout00]
connect_bd_intf_net -intf_net radio_ref_to_mts_ibufds_clk_CLK_IN_D [siderix_bd_object get_bd_intf_ports radio_ref] [siderix_bd_object get_bd_intf_pins mts_ibufds_clk/CLK_IN_D]
connect_bd_intf_net -intf_net radio_sysref_to_mts_ibufds_sysref_CLK_IN_D [siderix_bd_object get_bd_intf_ports radio_sysref] [siderix_bd_object get_bd_intf_pins mts_ibufds_sysref/CLK_IN_D]
connect_bd_intf_net -intf_net rfdc_m22_axis_to_adc_front_s_adc_a [siderix_bd_object get_bd_intf_pins rfdc/m22_axis] [siderix_bd_object get_bd_intf_pins adc_front/s_adc_a]
connect_bd_intf_net -intf_net rfdc_m20_axis_to_adc_front_s_adc_b [siderix_bd_object get_bd_intf_pins rfdc/m20_axis] [siderix_bd_object get_bd_intf_pins adc_front/s_adc_b]
connect_bd_intf_net -intf_net rfdc_m02_axis_to_adc_front_s_adc_c [siderix_bd_object get_bd_intf_pins rfdc/m02_axis] [siderix_bd_object get_bd_intf_pins adc_front/s_adc_c]
connect_bd_intf_net -intf_net rfdc_m00_axis_to_adc_front_s_adc_d [siderix_bd_object get_bd_intf_pins rfdc/m00_axis] [siderix_bd_object get_bd_intf_pins adc_front/s_adc_d]
connect_bd_intf_net -intf_net adc_front_m_cap_a_to_rx_fifo_a_S_AXIS [siderix_bd_object get_bd_intf_pins adc_front/m_cap_a] [siderix_bd_object get_bd_intf_pins rx_fifo_a/S_AXIS]
connect_bd_intf_net -intf_net adc_front_m_cap_b_to_rx_fifo_b_S_AXIS [siderix_bd_object get_bd_intf_pins adc_front/m_cap_b] [siderix_bd_object get_bd_intf_pins rx_fifo_b/S_AXIS]
connect_bd_intf_net -intf_net adc_front_m_cap_c_to_rx_fifo_c_S_AXIS [siderix_bd_object get_bd_intf_pins adc_front/m_cap_c] [siderix_bd_object get_bd_intf_pins rx_fifo_c/S_AXIS]
connect_bd_intf_net -intf_net adc_front_m_cap_d_to_rx_fifo_d_S_AXIS [siderix_bd_object get_bd_intf_pins adc_front/m_cap_d] [siderix_bd_object get_bd_intf_pins rx_fifo_d/S_AXIS]
connect_bd_intf_net -intf_net adc_front_m_vna_rx_to_vna_rx_fifo_S_AXIS [siderix_bd_object get_bd_intf_pins adc_front/m_vna_rx] [siderix_bd_object get_bd_intf_pins vna_rx_fifo/S_AXIS]
connect_bd_intf_net -intf_net rx_fifo_a_M_AXIS_to_pl_router_s_rx_a [siderix_bd_object get_bd_intf_pins rx_fifo_a/M_AXIS] [siderix_bd_object get_bd_intf_pins pl_router/s_rx_a]
connect_bd_intf_net -intf_net rx_fifo_b_M_AXIS_to_pl_router_s_rx_b [siderix_bd_object get_bd_intf_pins rx_fifo_b/M_AXIS] [siderix_bd_object get_bd_intf_pins pl_router/s_rx_b]
connect_bd_intf_net -intf_net rx_fifo_c_M_AXIS_to_pl_router_s_rx_c [siderix_bd_object get_bd_intf_pins rx_fifo_c/M_AXIS] [siderix_bd_object get_bd_intf_pins pl_router/s_rx_c]
connect_bd_intf_net -intf_net rx_fifo_d_M_AXIS_to_pl_router_s_rx_d [siderix_bd_object get_bd_intf_pins rx_fifo_d/M_AXIS] [siderix_bd_object get_bd_intf_pins pl_router/s_rx_d]
connect_bd_intf_net -intf_net vna_rx_fifo_M_AXIS_to_pl_router_s_vna_rx [siderix_bd_object get_bd_intf_pins vna_rx_fifo/M_AXIS] [siderix_bd_object get_bd_intf_pins pl_router/s_vna_rx]
connect_bd_intf_net -intf_net spec_dma_M_AXIS_MM2S_to_pl_router_s_spec_dma [siderix_bd_object get_bd_intf_pins spec_dma/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins pl_router/s_spec_dma]
connect_bd_intf_net -intf_net scope_dma_M_AXIS_MM2S_to_pl_router_s_scope_dma [siderix_bd_object get_bd_intf_pins scope_dma/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins pl_router/s_scope_dma]
connect_bd_intf_net -intf_net vna_dma_M_AXIS_MM2S_to_pl_router_s_vna_dma [siderix_bd_object get_bd_intf_pins vna_dma/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins pl_router/s_vna_dma]
connect_bd_intf_net -intf_net pl_router_m_spec_in_to_sscope_spec_pl_s_axis_in [siderix_bd_object get_bd_intf_pins pl_router/m_spec_in] [siderix_bd_object get_bd_intf_pins sscope_spec_pl/s_axis_in]
connect_bd_intf_net -intf_net sscope_spec_pl_m_axis_out_to_spec_dma_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins sscope_spec_pl/m_axis_out] [siderix_bd_object get_bd_intf_pins spec_dma/S_AXIS_S2MM]
connect_bd_intf_net -intf_net pl_router_m_scope_cfg_to_sscope_scope_pl_s_axis_cfg [siderix_bd_object get_bd_intf_pins pl_router/m_scope_cfg] [siderix_bd_object get_bd_intf_pins sscope_scope_pl/s_axis_cfg]
connect_bd_intf_net -intf_net pl_router_m_scope_adc_to_sscope_scope_pl_s_axis_adc [siderix_bd_object get_bd_intf_pins pl_router/m_scope_adc] [siderix_bd_object get_bd_intf_pins sscope_scope_pl/s_axis_adc]
connect_bd_intf_net -intf_net sscope_scope_pl_m_axis_out_to_scope_dma_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins sscope_scope_pl/m_axis_out] [siderix_bd_object get_bd_intf_pins scope_dma/S_AXIS_S2MM]
connect_bd_intf_net -intf_net pl_router_m_vna_cfg_to_sscope_vna_pl_s_axis_cfg [siderix_bd_object get_bd_intf_pins pl_router/m_vna_cfg] [siderix_bd_object get_bd_intf_pins sscope_vna_pl/s_axis_cfg]
connect_bd_intf_net -intf_net pl_router_m_vna_adc_to_sscope_vna_pl_s_axis_adc [siderix_bd_object get_bd_intf_pins pl_router/m_vna_adc] [siderix_bd_object get_bd_intf_pins sscope_vna_pl/s_axis_adc]
connect_bd_intf_net -intf_net sscope_vna_pl_m_axis_iq_to_vna_dma_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins sscope_vna_pl/m_axis_iq] [siderix_bd_object get_bd_intf_pins vna_dma/S_AXIS_S2MM]
connect_bd_intf_net -intf_net pl_router_m_raw_s2mm_to_raw_dma_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins pl_router/m_raw_s2mm] [siderix_bd_object get_bd_intf_pins raw_dma/S_AXIS_S2MM]
connect_bd_intf_net -intf_net sscope_vna_pl_m_axis_dac_to_vna_tx_fifo_S_AXIS [siderix_bd_object get_bd_intf_pins sscope_vna_pl/m_axis_dac] [siderix_bd_object get_bd_intf_pins vna_tx_fifo/S_AXIS]
connect_bd_intf_net -intf_net vna_tx_fifo_M_AXIS_to_dac_tx_gate_s_vna_dac [siderix_bd_object get_bd_intf_pins vna_tx_fifo/M_AXIS] [siderix_bd_object get_bd_intf_pins dac_tx_gate/s_vna_dac]
connect_bd_intf_net -intf_net dac_tx_gate_m_dac_a_to_rfdc_s20_axis [siderix_bd_object get_bd_intf_pins dac_tx_gate/m_dac_a] [siderix_bd_object get_bd_intf_pins rfdc/s20_axis]
connect_bd_intf_net -intf_net dac_tx_gate_m_dac_b_to_rfdc_s00_axis [siderix_bd_object get_bd_intf_pins dac_tx_gate/m_dac_b] [siderix_bd_object get_bd_intf_pins rfdc/s00_axis]
connect_bd_intf_net -intf_net spec_dma_M_AXI_MM2S_to_hp0_sc_S00_AXI [siderix_bd_object get_bd_intf_pins spec_dma/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp0_sc/S00_AXI]
connect_bd_intf_net -intf_net spec_dma_M_AXI_S2MM_to_hp0_sc_S01_AXI [siderix_bd_object get_bd_intf_pins spec_dma/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins hp0_sc/S01_AXI]
connect_bd_intf_net -intf_net scope_dma_M_AXI_MM2S_to_hp0_sc_S02_AXI [siderix_bd_object get_bd_intf_pins scope_dma/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp0_sc/S02_AXI]
connect_bd_intf_net -intf_net scope_dma_M_AXI_S2MM_to_hp0_sc_S03_AXI [siderix_bd_object get_bd_intf_pins scope_dma/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins hp0_sc/S03_AXI]
connect_bd_intf_net -intf_net hp0_sc_M00_AXI_to_ps_S_AXI_HP0_FPD [siderix_bd_object get_bd_intf_pins hp0_sc/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP0_FPD]
connect_bd_intf_net -intf_net vna_dma_M_AXI_MM2S_to_hp1_sc_S00_AXI [siderix_bd_object get_bd_intf_pins vna_dma/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins hp1_sc/S00_AXI]
connect_bd_intf_net -intf_net vna_dma_M_AXI_S2MM_to_hp1_sc_S01_AXI [siderix_bd_object get_bd_intf_pins vna_dma/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins hp1_sc/S01_AXI]
connect_bd_intf_net -intf_net raw_dma_M_AXI_S2MM_to_hp1_sc_S02_AXI [siderix_bd_object get_bd_intf_pins raw_dma/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins hp1_sc/S02_AXI]
connect_bd_intf_net -intf_net hp1_sc_M00_AXI_to_ps_S_AXI_HP1_FPD [siderix_bd_object get_bd_intf_pins hp1_sc/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP1_FPD]
connect_bd_intf_net -intf_net disp_dma_M_AXIS_MM2S_to_sscope_display_pl_s_axis_cmd [siderix_bd_object get_bd_intf_pins disp_dma/M_AXIS_MM2S] [siderix_bd_object get_bd_intf_pins sscope_display_pl/s_axis_cmd]
connect_bd_intf_net -intf_net sscope_display_pl_m_axis_done_to_disp_dma_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins sscope_display_pl/m_axis_done] [siderix_bd_object get_bd_intf_pins disp_dma/S_AXIS_S2MM]
connect_bd_intf_net -intf_net sscope_display_pl_m_s2mm_cmd_to_disp_cmd_conv_S_AXIS [siderix_bd_object get_bd_intf_pins sscope_display_pl/m_s2mm_cmd] [siderix_bd_object get_bd_intf_pins disp_cmd_conv/S_AXIS]
connect_bd_intf_net -intf_net disp_cmd_conv_M_AXIS_to_disp_datamover_S_AXIS_S2MM_CMD [siderix_bd_object get_bd_intf_pins disp_cmd_conv/M_AXIS] [siderix_bd_object get_bd_intf_pins disp_datamover/S_AXIS_S2MM_CMD]
connect_bd_intf_net -intf_net sscope_display_pl_m_s2mm_data_to_disp_data_conv_S_AXIS [siderix_bd_object get_bd_intf_pins sscope_display_pl/m_s2mm_data] [siderix_bd_object get_bd_intf_pins disp_data_conv/S_AXIS]
connect_bd_intf_net -intf_net disp_data_conv_M_AXIS_to_disp_data_fifo_S_AXIS [siderix_bd_object get_bd_intf_pins disp_data_conv/M_AXIS] [siderix_bd_object get_bd_intf_pins disp_data_fifo/S_AXIS]
connect_bd_intf_net -intf_net disp_data_fifo_M_AXIS_to_disp_datamover_S_AXIS_S2MM [siderix_bd_object get_bd_intf_pins disp_data_fifo/M_AXIS] [siderix_bd_object get_bd_intf_pins disp_datamover/S_AXIS_S2MM]
connect_bd_intf_net -intf_net disp_datamover_M_AXIS_S2MM_STS_to_disp_sts_conv_S_AXIS [siderix_bd_object get_bd_intf_pins disp_datamover/M_AXIS_S2MM_STS] [siderix_bd_object get_bd_intf_pins disp_sts_conv/S_AXIS]
connect_bd_intf_net -intf_net disp_sts_conv_M_AXIS_to_sscope_display_pl_s_s2mm_sts [siderix_bd_object get_bd_intf_pins disp_sts_conv/M_AXIS] [siderix_bd_object get_bd_intf_pins sscope_display_pl/s_s2mm_sts]
connect_bd_intf_net -intf_net disp_datamover_M_AXI_S2MM_to_disp_hp2_sc_S00_AXI [siderix_bd_object get_bd_intf_pins disp_datamover/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins disp_hp2_sc/S00_AXI]
connect_bd_intf_net -intf_net disp_dma_M_AXI_MM2S_to_disp_hp2_sc_S01_AXI [siderix_bd_object get_bd_intf_pins disp_dma/M_AXI_MM2S] [siderix_bd_object get_bd_intf_pins disp_hp2_sc/S01_AXI]
connect_bd_intf_net -intf_net disp_dma_M_AXI_S2MM_to_disp_hp2_sc_S02_AXI [siderix_bd_object get_bd_intf_pins disp_dma/M_AXI_S2MM] [siderix_bd_object get_bd_intf_pins disp_hp2_sc/S02_AXI]
connect_bd_intf_net -intf_net disp_hp2_sc_M00_AXI_to_ps_S_AXI_HP2_FPD [siderix_bd_object get_bd_intf_pins disp_hp2_sc/M00_AXI] [siderix_bd_object get_bd_intf_pins ps/S_AXI_HP2_FPD]
connect_bd_net -net mts_ibuf_clk [siderix_bd_object get_bd_pins mts_ibufds_clk/IBUF_OUT] [siderix_bd_object get_bd_pins mts_bufg_clk/BUFG_I]
connect_bd_net -net mts_ref_bufg [siderix_bd_object get_bd_pins mts_bufg_clk/BUFG_O] [siderix_bd_object get_bd_pins mts_clk_wiz/clk_in1] [siderix_bd_object get_bd_pins sync_sysref_adc/src_clk] [siderix_bd_object get_bd_pins sync_sysref_dac/src_clk] [siderix_bd_object get_bd_pins sync_mts_locked/src_clk]
connect_bd_net -net mts_sysref_raw [siderix_bd_object get_bd_pins mts_ibufds_sysref/IBUF_OUT] [siderix_bd_object get_bd_pins sync_sysref_adc/src_in] [siderix_bd_object get_bd_pins sync_sysref_dac/src_in]
connect_bd_net -net ps_clk_100m [siderix_bd_object get_bd_pins ps/pl_clk0] [siderix_bd_object get_bd_pins ps/maxihpm0_fpd_aclk] [siderix_bd_object get_bd_pins ps_reset/slowest_sync_clk] [siderix_bd_object get_bd_pins control/aclk] [siderix_bd_object get_bd_pins rfdc/s_axi_aclk] [siderix_bd_object get_bd_pins mts_clk_wiz/s_axi_aclk] [siderix_bd_object get_bd_pins mts_clk_wiz/ref_clk] [siderix_bd_object get_bd_pins pl_clk_wiz/clk_in1]
connect_bd_net -net clk_adc_409m6 [siderix_bd_object get_bd_pins mts_clk_wiz/clk_out1] [siderix_bd_object get_bd_pins adc_reset/slowest_sync_clk] [siderix_bd_object get_bd_pins rfdc/m0_axis_aclk] [siderix_bd_object get_bd_pins rfdc/m2_axis_aclk] [siderix_bd_object get_bd_pins sync_sysref_adc/dest_clk] [siderix_bd_object get_bd_pins sync_cap_req/dest_clk] [siderix_bd_object get_bd_pins sync_vna_rx_en/dest_clk] [siderix_bd_object get_bd_pins adc_front/clk] [siderix_bd_object get_bd_pins rx_fifo_a/s_axis_aclk] [siderix_bd_object get_bd_pins rx_fifo_b/s_axis_aclk] [siderix_bd_object get_bd_pins rx_fifo_c/s_axis_aclk] [siderix_bd_object get_bd_pins rx_fifo_d/s_axis_aclk] [siderix_bd_object get_bd_pins vna_rx_fifo/s_axis_aclk]
connect_bd_net -net clk_dac_307m2 [siderix_bd_object get_bd_pins mts_clk_wiz/clk_out2] [siderix_bd_object get_bd_pins dac_reset/slowest_sync_clk] [siderix_bd_object get_bd_pins rfdc/s0_axis_aclk] [siderix_bd_object get_bd_pins rfdc/s2_axis_aclk] [siderix_bd_object get_bd_pins sync_sysref_dac/dest_clk] [siderix_bd_object get_bd_pins sync_tx_arm/dest_clk] [siderix_bd_object get_bd_pins dac_tx_gate/clk] [siderix_bd_object get_bd_pins vna_tx_fifo/m_axis_aclk]
connect_bd_net -net clk_pl_240m [siderix_bd_object get_bd_pins pl_clk_wiz/clk_out1] [siderix_bd_object get_bd_pins pl_reset/slowest_sync_clk] [siderix_bd_object get_bd_pins control/aclk1] [siderix_bd_object get_bd_pins hp0_sc/aclk] [siderix_bd_object get_bd_pins hp1_sc/aclk] [siderix_bd_object get_bd_pins disp_hp2_sc/aclk] [siderix_bd_object get_bd_pins ps/saxihp0_fpd_aclk] [siderix_bd_object get_bd_pins ps/saxihp1_fpd_aclk] [siderix_bd_object get_bd_pins ps/saxihp2_fpd_aclk] [siderix_bd_object get_bd_pins sync_cap_req/src_clk] [siderix_bd_object get_bd_pins sync_vna_rx_en/src_clk] [siderix_bd_object get_bd_pins sync_tx_arm/src_clk] [siderix_bd_object get_bd_pins sync_mts_locked/dest_clk] [siderix_bd_object get_bd_pins pl_router/clk] [siderix_bd_object get_bd_pins sscope_spec_pl/clk] [siderix_bd_object get_bd_pins sscope_scope_pl/clk] [siderix_bd_object get_bd_pins sscope_vna_pl/clk] [siderix_bd_object get_bd_pins sscope_display_pl/clk] [siderix_bd_object get_bd_pins disp_cmd_conv/aclk] [siderix_bd_object get_bd_pins disp_data_conv/aclk] [siderix_bd_object get_bd_pins disp_data_fifo/s_axis_aclk] [siderix_bd_object get_bd_pins disp_sts_conv/aclk] [siderix_bd_object get_bd_pins disp_datamover/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins disp_datamover/m_axis_s2mm_cmdsts_awclk] [siderix_bd_object get_bd_pins disp_dma/s_axi_lite_aclk] [siderix_bd_object get_bd_pins disp_dma/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins disp_dma/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins rx_fifo_a/m_axis_aclk] [siderix_bd_object get_bd_pins rx_fifo_b/m_axis_aclk] [siderix_bd_object get_bd_pins rx_fifo_c/m_axis_aclk] [siderix_bd_object get_bd_pins rx_fifo_d/m_axis_aclk] [siderix_bd_object get_bd_pins vna_rx_fifo/m_axis_aclk] [siderix_bd_object get_bd_pins vna_tx_fifo/s_axis_aclk] [siderix_bd_object get_bd_pins ctrl_gpio/s_axi_aclk] [siderix_bd_object get_bd_pins spec_cfg0_gpio/s_axi_aclk] [siderix_bd_object get_bd_pins spec_cfg1_gpio/s_axi_aclk] [siderix_bd_object get_bd_pins scope_cfg0_gpio/s_axi_aclk] [siderix_bd_object get_bd_pins scope_cfg1_gpio/s_axi_aclk] [siderix_bd_object get_bd_pins spec_dma/s_axi_lite_aclk] [siderix_bd_object get_bd_pins spec_dma/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins spec_dma/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins scope_dma/s_axi_lite_aclk] [siderix_bd_object get_bd_pins scope_dma/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins scope_dma/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins vna_dma/s_axi_lite_aclk] [siderix_bd_object get_bd_pins vna_dma/m_axi_mm2s_aclk] [siderix_bd_object get_bd_pins vna_dma/m_axi_s2mm_aclk] [siderix_bd_object get_bd_pins raw_dma/s_axi_lite_aclk] [siderix_bd_object get_bd_pins raw_dma/m_axi_s2mm_aclk]
connect_bd_net -net ps_ext_rstn [siderix_bd_object get_bd_pins ps/pl_resetn0] [siderix_bd_object get_bd_pins ps_reset/ext_reset_in] [siderix_bd_object get_bd_pins adc_reset/ext_reset_in] [siderix_bd_object get_bd_pins dac_reset/ext_reset_in] [siderix_bd_object get_bd_pins pl_reset/ext_reset_in]
connect_bd_net -net mts_locked_net [siderix_bd_object get_bd_pins mts_clk_wiz/locked] [siderix_bd_object get_bd_pins adc_reset/dcm_locked] [siderix_bd_object get_bd_pins dac_reset/dcm_locked] [siderix_bd_object get_bd_pins sync_mts_locked/src_in]
connect_bd_net -net pl_locked_net [siderix_bd_object get_bd_pins pl_clk_wiz/locked] [siderix_bd_object get_bd_pins pl_reset/dcm_locked]
connect_bd_net -net const_one [siderix_bd_object get_bd_pins one/dout] [siderix_bd_object get_bd_pins ps_reset/dcm_locked]
connect_bd_net -net const_zero [siderix_bd_object get_bd_pins zero/dout] [siderix_bd_object get_bd_pins ps_reset/aux_reset_in] [siderix_bd_object get_bd_pins ps_reset/mb_debug_sys_rst] [siderix_bd_object get_bd_pins adc_reset/aux_reset_in] [siderix_bd_object get_bd_pins adc_reset/mb_debug_sys_rst] [siderix_bd_object get_bd_pins dac_reset/aux_reset_in] [siderix_bd_object get_bd_pins dac_reset/mb_debug_sys_rst] [siderix_bd_object get_bd_pins pl_reset/aux_reset_in] [siderix_bd_object get_bd_pins pl_reset/mb_debug_sys_rst]
connect_bd_net -net ps_ic_rstn [siderix_bd_object get_bd_pins ps_reset/interconnect_aresetn] [siderix_bd_object get_bd_pins control/aresetn]
connect_bd_net -net ps_periph_rstn [siderix_bd_object get_bd_pins ps_reset/peripheral_aresetn] [siderix_bd_object get_bd_pins rfdc/s_axi_aresetn] [siderix_bd_object get_bd_pins mts_clk_wiz/s_axi_aresetn]
connect_bd_net -net adc_periph_rstn [siderix_bd_object get_bd_pins adc_reset/peripheral_aresetn] [siderix_bd_object get_bd_pins rfdc/m0_axis_aresetn] [siderix_bd_object get_bd_pins rfdc/m2_axis_aresetn] [siderix_bd_object get_bd_pins adc_front/rst_n] [siderix_bd_object get_bd_pins rx_fifo_a/s_axis_aresetn] [siderix_bd_object get_bd_pins rx_fifo_b/s_axis_aresetn] [siderix_bd_object get_bd_pins rx_fifo_c/s_axis_aresetn] [siderix_bd_object get_bd_pins rx_fifo_d/s_axis_aresetn] [siderix_bd_object get_bd_pins vna_rx_fifo/s_axis_aresetn]
connect_bd_net -net dac_periph_rstn [siderix_bd_object get_bd_pins dac_reset/peripheral_aresetn] [siderix_bd_object get_bd_pins rfdc/s0_axis_aresetn] [siderix_bd_object get_bd_pins rfdc/s2_axis_aresetn] [siderix_bd_object get_bd_pins dac_tx_gate/rst_n]
connect_bd_net -net pl_ic_rstn [siderix_bd_object get_bd_pins pl_reset/interconnect_aresetn] [siderix_bd_object get_bd_pins hp0_sc/aresetn] [siderix_bd_object get_bd_pins hp1_sc/aresetn] [siderix_bd_object get_bd_pins disp_hp2_sc/aresetn]
connect_bd_net -net pl_periph_rstn [siderix_bd_object get_bd_pins pl_reset/peripheral_aresetn] [siderix_bd_object get_bd_pins pl_router/rst_n] [siderix_bd_object get_bd_pins sscope_spec_pl/rst_n] [siderix_bd_object get_bd_pins sscope_scope_pl/rst_n] [siderix_bd_object get_bd_pins sscope_vna_pl/rst_n] [siderix_bd_object get_bd_pins sscope_display_pl/rst_n] [siderix_bd_object get_bd_pins disp_cmd_conv/aresetn] [siderix_bd_object get_bd_pins disp_data_conv/aresetn] [siderix_bd_object get_bd_pins disp_data_fifo/s_axis_aresetn] [siderix_bd_object get_bd_pins disp_sts_conv/aresetn] [siderix_bd_object get_bd_pins disp_datamover/m_axi_s2mm_aresetn] [siderix_bd_object get_bd_pins disp_datamover/m_axis_s2mm_cmdsts_aresetn] [siderix_bd_object get_bd_pins disp_dma/axi_resetn] [siderix_bd_object get_bd_pins vna_tx_fifo/s_axis_aresetn] [siderix_bd_object get_bd_pins ctrl_gpio/s_axi_aresetn] [siderix_bd_object get_bd_pins spec_cfg0_gpio/s_axi_aresetn] [siderix_bd_object get_bd_pins spec_cfg1_gpio/s_axi_aresetn] [siderix_bd_object get_bd_pins scope_cfg0_gpio/s_axi_aresetn] [siderix_bd_object get_bd_pins scope_cfg1_gpio/s_axi_aresetn] [siderix_bd_object get_bd_pins spec_dma/axi_resetn] [siderix_bd_object get_bd_pins scope_dma/axi_resetn] [siderix_bd_object get_bd_pins vna_dma/axi_resetn] [siderix_bd_object get_bd_pins raw_dma/axi_resetn]
connect_bd_net -net user_sysref_adc_net [siderix_bd_object get_bd_pins sync_sysref_adc/dest_out] [siderix_bd_object get_bd_pins rfdc/user_sysref_adc]
connect_bd_net -net user_sysref_dac_net [siderix_bd_object get_bd_pins sync_sysref_dac/dest_out] [siderix_bd_object get_bd_pins rfdc/user_sysref_dac]
connect_bd_net -net cap_req_src_net [siderix_bd_object get_bd_pins pl_router/cap_req_o] [siderix_bd_object get_bd_pins sync_cap_req/src_in]
connect_bd_net -net cap_req_dst_net [siderix_bd_object get_bd_pins sync_cap_req/dest_out] [siderix_bd_object get_bd_pins adc_front/cap_req_sync]
connect_bd_net -net vna_rx_en_src_net [siderix_bd_object get_bd_pins pl_router/vna_rx_en_o] [siderix_bd_object get_bd_pins sync_vna_rx_en/src_in]
connect_bd_net -net vna_rx_en_dst_net [siderix_bd_object get_bd_pins sync_vna_rx_en/dest_out] [siderix_bd_object get_bd_pins adc_front/vna_rx_en_sync]
connect_bd_net -net tx_arm_src_net [siderix_bd_object get_bd_pins pl_router/tx_arm_o] [siderix_bd_object get_bd_pins sync_tx_arm/src_in]
connect_bd_net -net tx_arm_dst_net [siderix_bd_object get_bd_pins sync_tx_arm/dest_out] [siderix_bd_object get_bd_pins dac_tx_gate/tx_arm_sync]
connect_bd_net -net mts_locked_sync_net [siderix_bd_object get_bd_pins sync_mts_locked/dest_out] [siderix_bd_object get_bd_pins pl_router/mts_locked_sync]
connect_bd_net -net gpio_ctrl_out [siderix_bd_object get_bd_pins ctrl_gpio/gpio_io_o] [siderix_bd_object get_bd_pins pl_router/ctrl_i]
connect_bd_net -net gpio_status_in [siderix_bd_object get_bd_pins pl_router/status_o] [siderix_bd_object get_bd_pins ctrl_gpio/gpio2_io_i]
connect_bd_net -net gpio_spec_w0 [siderix_bd_object get_bd_pins spec_cfg0_gpio/gpio_io_o] [siderix_bd_object get_bd_pins pl_router/spec_w0_i]
connect_bd_net -net gpio_spec_w1 [siderix_bd_object get_bd_pins spec_cfg0_gpio/gpio2_io_o] [siderix_bd_object get_bd_pins pl_router/spec_w1_i]
connect_bd_net -net gpio_spec_w2 [siderix_bd_object get_bd_pins spec_cfg1_gpio/gpio_io_o] [siderix_bd_object get_bd_pins pl_router/spec_w2_i]
connect_bd_net -net gpio_spec_w3 [siderix_bd_object get_bd_pins spec_cfg1_gpio/gpio2_io_o] [siderix_bd_object get_bd_pins pl_router/spec_w3_i]
connect_bd_net -net gpio_scope_w0 [siderix_bd_object get_bd_pins scope_cfg0_gpio/gpio_io_o] [siderix_bd_object get_bd_pins pl_router/scope_w0_i]
connect_bd_net -net gpio_scope_w1 [siderix_bd_object get_bd_pins scope_cfg0_gpio/gpio2_io_o] [siderix_bd_object get_bd_pins pl_router/scope_w1_i]
connect_bd_net -net gpio_scope_w2 [siderix_bd_object get_bd_pins scope_cfg1_gpio/gpio_io_o] [siderix_bd_object get_bd_pins pl_router/scope_w2_i]
connect_bd_net -net gpio_scope_w3 [siderix_bd_object get_bd_pins scope_cfg1_gpio/gpio2_io_o] [siderix_bd_object get_bd_pins pl_router/scope_w3_i]
assign_bd_address -offset 0xa0000000 -range 0x00040000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs rfdc/s_axi/Reg] -force
assign_bd_address -offset 0xa0040000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs mts_clk_wiz/s_axi_lite/Reg] -force
assign_bd_address -offset 0xa0050000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs ctrl_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0xa0060000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs spec_cfg0_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0xa0070000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs spec_cfg1_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0xa0080000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs scope_cfg0_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0xa0090000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs scope_cfg1_gpio/S_AXI/Reg] -force
assign_bd_address -offset 0xa00a0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs spec_dma/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xa00b0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs scope_dma/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xa00c0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs vna_dma/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xa00d0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs raw_dma/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0xa00e0000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] [get_bd_addr_segs disp_dma/S_AXI_LITE/Reg] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces spec_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces spec_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces spec_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces spec_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces scope_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces scope_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces scope_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces scope_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP2/HP0_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces vna_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces vna_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces vna_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces vna_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces raw_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces raw_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP3/HP1_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces disp_datamover/Data_S2MM] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces disp_datamover/Data_S2MM] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces disp_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces disp_dma/Data_MM2S] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_HIGH] -force
assign_bd_address -offset 0x00000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces disp_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_LOW] -force
assign_bd_address -offset 0x800000000 -range 0x80000000 -target_address_space [get_bd_addr_spaces disp_dma/Data_S2MM] [get_bd_addr_segs ps/SAXIGP4/HP2_DDR_HIGH] -force
validate_bd_design
save_bd_design
