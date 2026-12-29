# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 sScope Contributors
# Strict timing and MTS SYSREF constraints for standalone `sscope_rfsoc4x2`.
# Pin locations and LVDS/TERM_NONE I/O standards for `radio_ref` (AN11/AP11) and
# `radio_sysref` (AP18/AR18) are defined in `constraints/rfsoc4x2_radio_diff_mts.xdc`.

# LMK04828 OUT8 122.88 MHz PL refclk -> MMCM VCO 1228.8 MHz -> 409.6 / 307.2 MHz
create_clock -period 8.138021 -name radio_ref_clk [get_ports {radio_ref_clk_p*}]

# LMK04828 OUT9 PL SYSREF is source-synchronous to LMK04828 OUT8 PL refclk (122.88 MHz)
# and sampled by `sync_sysref_{adc,dac}` (`xpm_cdc_single` with SRC_INPUT_REG=1).
set_input_delay -clock [get_clocks radio_ref_clk] -min 1.000 [get_ports {radio_sysref_clk_p*}]
set_input_delay -clock [get_clocks radio_ref_clk] -max 3.000 [get_ports {radio_sysref_clk_p*}]
