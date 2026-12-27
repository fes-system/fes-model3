# SPDX-License-Identifier: GPL-3.0-or-later
# Platform Designer component for the DE25-Nano Option 2 Model 3 shell wrapper.
package require -exact qsys 19.1
set_module_property NAME fes_de25_model3_standard
set_module_property VERSION 1.0
set_module_property GROUP "FES"
set_module_property DISPLAY_NAME "FES DE25 Model 3 Option 2 Shell"
set_module_property DESCRIPTION "Standard FES DE25 computer shell, minimal CPU-HDMI scanout, and HPS capture window exporting the Model 3 sidecar conduit."
set_module_property INTERNAL false
set_module_property EDITABLE false
add_parameter BUILD_ID STD_LOGIC_VECTOR 0x0
set_parameter_property BUILD_ID WIDTH 128
set_parameter_property BUILD_ID HDL_PARAMETER true
set_parameter_property BUILD_ID AFFECTS_GENERATION false

add_fileset QUARTUS_SYNTH QUARTUS_SYNTH
set_fileset_property QUARTUS_SYNTH TOP_LEVEL fes_de25_model3_standard
add_fileset_file fes_de25_model3_standard.sv SYSTEM_VERILOG PATH fes_de25_model3_standard.sv TOP_LEVEL_FILE
foreach file {fes_de25_computer_transport.v fes_gp_crossing.v
    fes_de25_hps_window_capture.v fes_de25_hps_window_control.v fes_hps_ddr_guard.v
    fes_de25_min_scanout.v fes_display_cdc.v} {
    add_fileset_file $file VERILOG PATH $file
}
foreach file {fes_computer_mailbox.v fes_de25_min_session_display.v fes_menu_control.v} {
    add_fileset_file $file SYSTEM_VERILOG PATH $file
}
foreach file {fes_de25_computer.vh fes_de25_scanout.vh fes_de25_hps_window.vh} {
    add_fileset_file generated/$file VERILOG_INCLUDE PATH generated/$file
}
foreach file {fes_computer.vh fes_application.vh fes_display_plane.vh fes_firmware_upload.vh} {
    add_fileset_file $file VERILOG_INCLUDE PATH generated/$file
}

foreach {clock port reset reset_port} {clk_sys clk_sys system_reset reset_n pixel_clk pixel_clk pixel_reset pixel_reset_n
        machine_clk machine_clk machine_reset machine_reset_n} {
    add_interface $clock clock sink
    add_interface_port $clock $port clk Input 1
    add_interface $reset reset sink
    set_interface_property $reset associatedClock $clock
    set_interface_property $reset synchronousEdges DEASSERT
    add_interface_port $reset $reset_port reset_n Input 1
}
add_interface reset reset sink
set_interface_property reset associatedClock clk_sys
set_interface_property reset synchronousEdges DEASSERT
add_interface_port reset scanout_reset_n reset_n Input 1

foreach {name prefix clock reset bits span} {
    computer computer_ clk_sys system_reset 5 32
    window window_ clk_sys system_reset 6 64
    loader loader_ clk_sys system_reset 6 64
    avs scanout_ clk_sys reset 7 128
} {
    add_interface $name avalon end
    set_interface_property $name associatedClock $clock
    set_interface_property $name associatedReset $reset
    set_interface_property $name explicitAddressSpan $span
    foreach {key value} {addressUnits SYMBOLS bitsPerSymbol 8
        maximumPendingReadTransactions 1 maximumPendingWriteTransactions 1 minimumResponseLatency 1
        readLatency 0 readWaitTime 0 writeWaitTime 0 waitrequestAllowance 0 setupTime 0 holdTime 0
        timingUnits Cycles isMemoryDevice false} {
        set_interface_property $name $key $value
    }
    add_interface_port $name ${prefix}address address Input $bits
    foreach {signal direction width} {read Input 1 write Input 1
        byteenable Input 4 writedata Input 32 readdata Output 32 readdatavalid Output 1
        waitrequest Output 1 writeresponsevalid Output 1 response Output 2} {
        add_interface_port $name ${prefix}${signal} $signal $direction $width
    }
}

add_interface avm avalon start
set_interface_property avm associatedClock clk_sys
set_interface_property avm associatedReset reset
foreach {key value} {addressUnits SYMBOLS bitsPerSymbol 8 burstcountUnits WORDS maximumPendingReadTransactions 16
    waitrequestAllowance 0 linewrapBursts false burstOnBurstBoundariesOnly false doStreamReads false doStreamWrites false} {
    set_interface_property avm $key $value
}
foreach {signal direction width} {address Output 32 burstcount Output 7 read Output 1 byteenable Output 16
    waitrequest Input 1 readdata Input 128 readdatavalid Input 1 response Input 2} {
    add_interface_port avm avm_$signal $signal $direction $width
}

add_interface win avalon start
set_interface_property win associatedClock machine_clk
set_interface_property win associatedReset machine_reset
foreach {key value} {addressUnits SYMBOLS bitsPerSymbol 8 burstcountUnits WORDS
    maximumPendingReadTransactions 32 maximumPendingWriteTransactions 16 waitrequestAllowance 0 linewrapBursts false
    burstOnBurstBoundariesOnly false doStreamReads false doStreamWrites false} {
    set_interface_property win $key $value
}
foreach {signal direction bits} {address Output 32 burstcount Output 8 read Output 1 write Output 1
    writedata Output 128 byteenable Output 16 waitrequest Input 1
    readdata Input 128 readdatavalid Input 1 writeresponsevalid Input 1 response Input 2} {
    add_interface_port win win_$signal $signal $direction $bits
}

add_interface video conduit end
foreach {port role width} {video_rgb rgb 24 video_de de 1 video_hs hs 1 video_vs vs 1} {
    add_interface_port video $port $role Output $width
}
add_interface ready conduit end
add_interface_port ready video_ready export Input 1
add_interface_port ready stream_ready stream_ready Input 1
add_interface clock_fault conduit end
add_interface_port clock_fault clock_fault export Input 1

add_interface audio conduit end
set_interface_property audio associatedClock machine_clk
add_interface_port audio audio_sample sample Output 16
add_interface_port audio exec_reset reset Output 1

add_interface m3_sidecar conduit end
set_interface_property m3_sidecar associatedClock machine_clk
foreach {port role direction width} {
    m3_cap_rst         cap_rst         Output 1
    m3_cap_address     cap_address     Input  28
    m3_cap_burstcount  cap_burstcount  Input  8
    m3_cap_write       cap_write       Input  1
    m3_cap_writedata   cap_writedata   Input  128
    m3_cap_byteenable  cap_byteenable  Input  16
    m3_cap_waitrequest cap_waitrequest Output 1
    m3_beacon_valid    beacon_valid    Output 1
    m3_beacon_word     beacon_word     Output 32
    m3_exec_hold       exec_hold       Output 1
    m3_grant_valid     grant_valid     Output 1
    m3_ext_sys_b0      ext_sys_b0      Output 8
    m3_ext_sys_b1      ext_sys_b1      Output 8
    m3_ext_p1          ext_p1          Output 8
    m3_ext_p2          ext_p2          Output 8
    m3_ldr_address     ldr_address     Output 6
    m3_ldr_read        ldr_read        Output 1
    m3_ldr_write       ldr_write       Output 1
    m3_ldr_byteenable  ldr_byteenable  Output 4
    m3_ldr_writedata   ldr_writedata   Output 32
    m3_ldr_readdata    ldr_readdata    Input  32
    m3_ldr_readdatavalid ldr_readdatavalid Input 1
    m3_ldr_writeresponsevalid ldr_writeresponsevalid Input 1
    m3_ldr_response    ldr_response    Input  2
    m3_ldr_waitrequest ldr_waitrequest Input  1
} {
    add_interface_port m3_sidecar $port $role $direction $width
}

add_interface observations conduit end
foreach {port direction width} {video Output 28 ui_active Output 1 display_faulted Output 1 display_quiesced Output 1} {
    add_interface_port observations $port $port $direction $width
    set_port_property $port TERMINATION true
}
