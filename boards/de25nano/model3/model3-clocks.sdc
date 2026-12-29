# SPDX-License-Identifier: GPL-3.0-or-later
# Managed Option 2 (CPU-HDMI) timing constraints for Sega Model 3 Step 1.0 on DE25-Nano.
# Staged as fes_mailbox/machine-clocks.sdc by boards/de25nano/model3/build.py.

# fes_de25_model3_standard wraps fes_de25_min_session_display (display), which wraps
# fes_de25_min_scanout (memory). Override min_base before sourcing clocks.sdc.
set fes_de25_min_scanout_base {soc_inst|subsys_periph|fes_scanout|fes_scanout|display|memory}
source [file join [file dirname [info script]] clocks.sdc]
unset fes_de25_min_scanout_base

# Ensure CLOCK1_50 (feeding fes_machine_pll) has a 50 MHz base clock only if the
# port has no clock assigned yet (avoids duplicate create_clock CLK-30032/TMC-20025).
if {[get_collection_size [get_clocks -nowarn -of_objects [get_ports {CLOCK1_50}]]] == 0} {
    create_clock -name CLOCK1_50 -period 20.000 [get_ports {CLOCK1_50}]
}

set base {soc_inst|subsys_periph|fes_scanout|fes_scanout}

# Explicit single-bit launch registers and first-stage D pins in fes_de25_model3_standard.
# Interstage paths and downstream logic retain ordinary receiving-clock setup/hold checks.
foreach {label source expected head second} {
    readiness        {video_ready_source}            1 {transport|video_ready_sync[0]}      {transport|video_ready_sync[1]}
    execution        {gp_mailbox|exec_reset}         1 {display|execution_sync[0]}          {display|execution_sync[1]}
    drained          {display|quiesced_source}       1 {display|quiesced_sync[0]}           {display|quiesced_sync[1]}
    request          {display|crossing|request_tag}  1 {display|crossing|request_sync[0]}   {display|crossing|request_sync[1]}
    response         {display|crossing|response_tag} 1 {display|crossing|response_sync[0]}  {display|crossing|response_sync[1]}
    transport_health {transport_ready_source}        1 {transport_ready_sync[0]}            {transport_ready_sync[1]}
    gp_request       {gp_crossing|request_payload[31]} 1 {gp_crossing|request_sync[0]}      {gp_crossing|request_sync[1]}
    gp_reply         {gp_crossing|reply_payload[23]} 1 {gp_crossing|reply_sync[0]}        {gp_crossing|reply_sync[1]}
    hdmi_vsync       {display|memory|hdmi_vsync_toggle} 1 {hdmi_vsync_sync[0]}              {hdmi_vsync_sync[1]}
    hdmi_line16      {display|memory|hdmi_line16_toggle} 1 {hdmi_line16_sync[0]}            {hdmi_line16_sync[1]}
    cpu_hdmi_owns    {cpu_hdmi_owns_scanout}         1 {cpu_hdmi_owns_sync[0]}              {cpu_hdmi_owns_sync[1]}
    cpu_hdmi_crop    {cpu_hdmi_crop_960}             1 {cpu_hdmi_crop_sync[0]}              {cpu_hdmi_crop_sync[1]}
    ldr_req_tgl      {ldr_req_toggle}                1 {ldr_req_sync[0]}                    {ldr_req_sync[1]}
    ldr_ack_tgl      {ldr_ack_toggle}                1 {ldr_ack_sync[0]}                    {ldr_ack_sync[1]}
} {
    set launches [get_registers -nowarn "${base}|${source}"]
    set first_d [get_pins -compatibility_mode -nocase -nowarn "${base}|${head}|d"]
    set next_stage [get_registers -nowarn "${base}|${second}"]
    if {[get_collection_size $launches] != $expected ||
        [get_collection_size $first_d] != 1 || [get_collection_size $next_stage] != 1} {
        error "DE25 Model 3 $label synchronizer endpoints changed (src=[get_collection_size $launches] d=[get_collection_size $first_d] s2=[get_collection_size $next_stage])"
    }
    set_false_path -from $launches -to $first_d
}

set machine_clock [get_clocks -nowarn {fes_machine_pll|machine_pll_outclk0}]
if {[get_collection_size $machine_clock] != 1} {
    set machine_clock [get_clocks -nowarn {*fes_machine_pll*outclk0*}]
}
if {[get_collection_size $machine_clock] != 1} {
    error "DE25 Model 3 machine clock is missing or ambiguous (count=[get_collection_size $machine_clock])"
}
set machine_period [get_clock_info -period $machine_clock]
set machine_bundle_max_ns [format %.3f [expr {min(10.0, (floor($machine_period * 1000.0) - 1.0) / 1000.0)}]]

# Verify the synchronous 150 MHz PPC clock output exists on the same IOPLL VCO.
# Do NOT cut clock groups or add false paths between outclk0 (100 MHz) and outclk2 (150 MHz).
set ppc_clock [get_clocks -nowarn {fes_machine_pll|machine_pll_outclk2}]
if {[get_collection_size $ppc_clock] != 1} {
    set ppc_clock [get_clocks -nowarn {*fes_machine_pll*outclk2*}]
}
if {[get_collection_size $ppc_clock] != 1} {
    error "DE25 Model 3 PPC clock (outclk2) is missing or ambiguous (count=[get_collection_size $ppc_clock])"
}
set ppc_period [get_clock_info -period $ppc_clock]
if {abs($ppc_period - 6.667) > 0.050} {
    error "DE25 Model 3 PPC clock period $ppc_period ns is outside 150 MHz expectation"
}

# Held bundles between clk_sys (100 MHz) and machine_clk (100 MHz, unrelated PLL).
foreach {label source sink expected} {
    command {display|crossing|payload[*]}
        {display|crossing|pixel_opcode[*] display|crossing|pixel_index[*] display|crossing|pixel_argument[*]} 31
    reply {display|crossing|returned_payload[*]}
        {display|crossing|response_error display|crossing|response_data[*]} 17
} {
    set launches [get_registers -nowarn "${base}|${source}"]
    set patterns {}
    foreach name $sink {lappend patterns "${base}|${name}"}
    set captures [get_registers -nowarn $patterns]
    if {[get_collection_size $launches] != $expected || [get_collection_size $captures] != $expected} {
        error "DE25 Model 3 held $label bundle endpoints changed (src=[get_collection_size $launches] dst=[get_collection_size $captures])"
    }
    set_net_delay -max $machine_bundle_max_ns -from $launches -to $captures
    set_data_delay $machine_bundle_max_ns -from $launches -to $captures
    set_max_skew $machine_bundle_max_ns -from $launches -to $captures
    set_max_delay $machine_bundle_max_ns -from $launches -to $captures
    set_min_delay 0.000 -from $launches -to $captures
}

foreach {label source sink launches_min launches_max} {
    ldr_req {ldr_req_wr ldr_req_addr[*] ldr_req_be[*] ldr_req_wdata[*]}
        {ldr_m_wr ldr_m_addr[*] ldr_m_be[*] ldr_m_wdata[*]} 37 43
    ldr_resp {ldr_resp_rdata[*] ldr_resp_code[*]}
        {ldr_resp_rdata_sys[*] ldr_resp_code_sys[*]} 32 34
} {
    set patterns_src {}
    foreach name $source {lappend patterns_src "${base}|${name}"}
    set launches [get_registers -nowarn $patterns_src]
    set patterns {}
    foreach name $sink {lappend patterns "${base}|${name}"}
    set captures [get_registers -nowarn $patterns]
    if {[get_collection_size $launches] < $launches_min || [get_collection_size $launches] > $launches_max ||
        [get_collection_size $captures] != [get_collection_size $launches]} {
        error "DE25 Model 3 held $label bundle endpoints changed (src=[get_collection_size $launches] dst=[get_collection_size $captures])"
    }
    set_net_delay -max $machine_bundle_max_ns -from $launches -to $captures
    set_data_delay $machine_bundle_max_ns -from $launches -to $captures
    set_max_skew $machine_bundle_max_ns -from $launches -to $captures
    set_max_delay $machine_bundle_max_ns -from $launches -to $captures
    set_min_delay 0.000 -from $launches -to $captures
}

foreach {label source sink toggle launches_expected captures_minimum} {
    gp_request request_payload machine_gpo 31 31 31
    gp_reply reply_payload gpi 23 31 17
} {
    set launches [remove_from_collection [get_registers -nowarn "${base}|gp_crossing|${source}\[*\]"] \
        [get_registers -nowarn "${base}|gp_crossing|${source}\[$toggle\]"]]
    set captures [remove_from_collection [get_registers -nowarn "${base}|gp_crossing|${sink}\[*\]"] \
        [get_registers -nowarn "${base}|gp_crossing|${sink}\[$toggle\]"]]
    if {[get_collection_size $launches] != $launches_expected ||
        [get_collection_size $captures] < $captures_minimum || [get_collection_size $captures] > 31} {
        error "DE25 Model 3 held $label bundle endpoints changed (src=[get_collection_size $launches] dst=[get_collection_size $captures])"
    }
    set_net_delay -max $machine_bundle_max_ns -from $launches -to $captures
    set_data_delay $machine_bundle_max_ns -from $launches -to $captures
    set_max_skew $machine_bundle_max_ns -from $launches -to $captures
    set_max_delay $machine_bundle_max_ns -from $launches -to $captures
    set_min_delay 0.000 -from $launches -to $captures
}

# Window control block (fes_de25_hps_window_control).
foreach {label source head expected} {
    window_drained       {window_control|drained_source}       {window_control|drained_sync[0]}       1
    window_held          {window_control|held_source}          {window_control|held_sync[0]}          1
    window_fault_request {window_control|fault_request}        {window_control|fault_request_sync[0]} 1
    window_fault_ack     {window_control|fault_ack}            {window_control|fault_ack_sync[0]}     1
    window_granted       {window_control|granted}              {window_control|granted_sync[0]}       1
    window_clear         {window_control|clear_toggle}         {window_control|clear_sync[0]}         1
} {
    set launches [get_registers -nowarn "${base}|${source}"]
    set first_d [get_pins -compatibility_mode -nocase -nowarn "${base}|${head}|d"]
    if {[get_collection_size $launches] != $expected || [get_collection_size $first_d] != 1} {
        error "DE25 Model 3 $label synchronizer endpoints changed"
    }
    set_false_path -from $launches -to $first_d
}

foreach {label sources sinks launches_min launches_max captures_min captures_max} {
    window_base         {window_control|base_lo[*] window_control|base_lo[*]~DUPLICATE*} {window_control|base_machine[*]} 20 64 20 32
    window_fault_record {window_control|fault_launch[*]}                                 {window_control|machine_fault[*]} 5 5 5 5
} {
    set patterns {}
    foreach name $sources {lappend patterns "${base}|${name}"}
    set launches [get_registers -nowarn $patterns]
    set captures [get_registers -nowarn "${base}|${sinks}"]
    if {[get_collection_size $launches] < $launches_min || [get_collection_size $launches] > $launches_max ||
        [get_collection_size $captures] < $captures_min || [get_collection_size $captures] > $captures_max} {
        error "DE25 Model 3 held $label bundle endpoints changed (src=[get_collection_size $launches] dst=[get_collection_size $captures])"
    }
    set_net_delay -max $machine_bundle_max_ns -from $launches -to $captures
    set_data_delay $machine_bundle_max_ns -from $launches -to $captures
    set_max_skew $machine_bundle_max_ns -from $launches -to $captures
    set_max_delay $machine_bundle_max_ns -from $launches -to $captures
    set_min_delay 0.000 -from $launches -to $captures
}

# Coherent PCM crossing (live stereo PCM from m3_sound_board via m3_audio_resampler).
set audio_sample [get_registers {fes_audio_inst|audio|held_sample[*]}]
set audio_pcm [get_registers {fes_audio_inst|audio|pcm[*]}]
if {[get_collection_size $audio_sample] == 0 || [get_collection_size $audio_sample] > 32 ||
    [get_collection_size $audio_pcm] == 0 || [get_collection_size $audio_pcm] > 32} {
    error "DE25 Model 3 audio crossing endpoints changed (src=[get_collection_size $audio_sample] dst=[get_collection_size $audio_pcm])"
}
set_net_delay -max 10.000 -from $audio_sample -to $audio_pcm
set_data_delay 10.000 -from $audio_sample -to $audio_pcm
set_max_skew 10.000 -from $audio_sample -to $audio_pcm
set_max_delay 10.000 -from $audio_sample -to $audio_pcm
set_min_delay 0.000 -from $audio_sample -to $audio_pcm
foreach {label source head} {
    pcm_request     {fes_audio_inst|audio|request}     {fes_audio_inst|audio|request_meta}
    pcm_acknowledge {fes_audio_inst|audio|acknowledge} {fes_audio_inst|audio|ack_meta}
    scanout_fault   {fes_video_inst|fault}             {fes_audio_inst|fault_sync[0]}
    pcm_mute        {fes_audio_inst|mute}              {fes_audio_inst|audio|hold_meta}
} {
    set launches [get_registers -nowarn $source]
    set first_d [get_pins -compatibility_mode -nocase -nowarn "${head}|d"]
    if {[get_collection_size $launches] == 1 && [get_collection_size $first_d] == 1} {
        set_false_path -from $launches -to $first_d
    }
}
set audio_clear [get_pins -compatibility_mode -nocase -nowarn {fes_audio_inst|audio|lock_meta|aclr fes_audio_inst|audio|lock_meta|clrn fes_audio_inst|audio|lock_sync|aclr fes_audio_inst|audio|lock_sync|clrn}]
if {[get_collection_size $audio_clear] > 0} {
    set_false_path -to $audio_clear
}

foreach {label bit edges port} {
    bit_clock  1 {3 7 11}     HDMI_SCLK
    word_clock 7 {255 511 767} HDMI_LRCLK
} {
    set phase_name [format {fes_audio_inst|audio|serializer|phase[%d]} $bit]
    set phase [get_registers -nowarn $phase_name]
    set source_clock [get_pins -compatibility_mode -nocase -nowarn "${phase_name}|clk"]
    set divided_clock [get_pins -compatibility_mode -nocase -nowarn "${phase_name}|q"]
    set target [get_ports -nowarn $port]
    if {[get_collection_size $phase] == 1 && [get_collection_size $source_clock] == 1 &&
        [get_collection_size $divided_clock] == 1 && [get_collection_size $target] == 1} {
        create_generated_clock -name "de25_i2s_${label}" -source $source_clock -edges $edges $phase
        create_generated_clock -name "de25_i2s_${label}_output" -master_clock "de25_i2s_${label}" \
            -source $divided_clock -divide_by 1 $target
    }
}
set i2s_data [get_ports -nowarn {HDMI_I2S}]
set i2s_launch [get_registers -nowarn {fes_audio_inst|audio|serializer|sdata}]
if {[get_collection_size $i2s_data] == 1 && [get_collection_size $i2s_launch] == 1 &&
    [get_collection_size [get_clocks -nowarn {de25_i2s_bit_clock_output}]] == 1} {
    set_output_delay -clock de25_i2s_bit_clock_output -max 2.000 $i2s_data
    set_output_delay -clock de25_i2s_bit_clock_output -min -2.000 $i2s_data
    set_false_path -hold -from $i2s_launch -to $i2s_data
    set i2s_lock [get_registers -nowarn {fes_machine_pll|machine_pll|tennm_ph2_iopll~pll_ctrl_reg}]
    if {[get_collection_size $i2s_lock] == 1} {
        set_false_path -from $i2s_lock -to $i2s_data
    }
}

# Model 3 Bank B calibration & reset 2-FF synchronizers in golden_top.v.
set m3_cal_launch [get_registers -nowarn {u_m3_cal|calibrated}]
set m3_cal_first [get_pins -compatibility_mode -nocase -nowarn {m3_cal_done_sync[0]|d}]
if {[get_collection_size $m3_cal_launch] != 1 || [get_collection_size $m3_cal_first] != 1} {
    error "DE25 Model 3 LPDDR4B calibration synchronizer endpoints changed (src=[get_collection_size $m3_cal_launch] d=[get_collection_size $m3_cal_first])"
}
set_false_path -from $m3_cal_launch -to $m3_cal_first
foreach head {m3_top_rst_sync[0] m3_pll_lock_sync[0] m3_cal_rst_sync[0] m3_cal_lock_sync[0]} {
    set first_d [get_pins -compatibility_mode -nocase -nowarn "${head}|d"]
    if {[get_collection_size $first_d] == 1} {
        set_false_path -to $first_d
    }
}
