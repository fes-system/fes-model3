# SPDX-License-Identifier: GPL-3.0-or-later
# Additional timing constraints for the DE25-Nano Model 3 Option 2 managed shell.
# FES's clocks_min.sdc owns clk_sys, pixel_clk, scanout CDC, and GHRD clocks.

# Cut asynchronous paths into the 2-FF Bank B calibration & controller-ready
# synchronizers inside golden_top.v.
set m3_sync_regs [get_registers -nowarn {*m3_calibration_sync[0]* *m3_controller_sync[0]* *m3_ready_sync[0]*}]
if {[get_collection_size $m3_sync_regs] > 0} {
    set_false_path -to $m3_sync_regs
}

# Cut asynchronous paths across the Bank B EMIF ready / calibration status from
# 50 MHz AXI-Lite control into 100 MHz machine_clk.
set m3_cal_src [get_registers -nowarn {u_m3_cal|*}]
set m3_mach_dst [get_registers -nowarn {u_model3|* *m3_calibration_sync[0]*}]
if {[get_collection_size $m3_cal_src] > 0 && [get_collection_size $m3_mach_dst] > 0} {
    set_false_path -from $m3_cal_src -to $m3_mach_dst
}

# Cut asynchronous paths between the 50 MHz board refclk / EMIF calibration and
# the 100 MHz machine_clk domain for the async reset synchronizers only.
set m3_rst_regs [get_registers -nowarn {*m3_fabric_reset_n* *m3_cal_reset_n*}]
if {[get_collection_size $m3_rst_regs] > 0} {
    set_false_path -to $m3_rst_regs
}

# Cut pixel_clk -> machine_clk toggle beacon synchronizers in fes_de25_model3_standard
set m3_beacon_sync [get_registers -nowarn {*hdmi_vsync_sync[0]* *hdmi_line16_sync[0]*}]
if {[get_collection_size $m3_beacon_sync] > 0} {
    set_false_path -to $m3_beacon_sync
}
