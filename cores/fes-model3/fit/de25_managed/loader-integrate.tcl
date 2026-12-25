# SPDX-License-Identifier: GPL-3.0-or-later
# Integrate the 64-byte m3_hps_loader_bridge Avalon-MM crossing into subsys_periph
# at pb_cpu_0 offset 0x10440 (immediately after fes_de25_hps_window_control at
# 0x10400..0x1043F), matching FES's Dreamcast sidecar convention.
add_instance fes_m3_loader_reset altera_reset_bridge 19.2.0
set_instance_parameter_value fes_m3_loader_reset ACTIVE_LOW_RESET 1
set_instance_parameter_value fes_m3_loader_reset SYNCHRONOUS_EDGES deassert
set_instance_parameter_value fes_m3_loader_reset O_SYNCHRONOUS_EDGES deassert
set_instance_parameter_value fes_m3_loader_reset NUM_RESET_OUTPUTS 1
set_instance_parameter_value fes_m3_loader_reset USE_RESET_REQUEST 0
add_connection fes_machine_clk.out_clk fes_m3_loader_reset.clk
add_connection fes_scanout_system_reset.out_reset fes_m3_loader_reset.in_reset

add_instance fes_m3_loader_cdc mm_ccb 19.4.1
foreach {name value} {
    DATA_WIDTH 32 SYMBOL_WIDTH 8 ADDRESS_WIDTH 6 USE_AUTO_ADDRESS_WIDTH 0
    ADDRESS_UNITS SYMBOLS MAX_BURST_SIZE 1 COMMAND_FIFO_DEPTH 4 RESPONSE_FIFO_DEPTH 4
    MASTER_SYNC_DEPTH 2 SLAVE_SYNC_DEPTH 2 ENABLE_RESPONSE 1 SYNC_RESET 0 PIPELINE_ENABLE 0
} {
    set_instance_parameter_value fes_m3_loader_cdc $name $value
}
add_connection periph_clk.out_clk fes_m3_loader_cdc.s0_clk
add_connection periph_rst_in.out_reset fes_m3_loader_cdc.s0_reset
add_connection fes_machine_clk.out_clk fes_m3_loader_cdc.m0_clk
add_connection fes_m3_loader_reset.out_reset fes_m3_loader_cdc.m0_reset
add_connection pb_cpu_0.m0 fes_m3_loader_cdc.s0
set_connection_parameter_value pb_cpu_0.m0/fes_m3_loader_cdc.s0 baseAddress 0x10440

add_interface fes_m3_loader avalon start
set_interface_property fes_m3_loader EXPORT_OF fes_m3_loader_cdc.m0
