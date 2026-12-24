# SPDX-License-Identifier: GPL-3.0-or-later
# Out-of-context virtual-pin timing characterization for ppc603e.
# Adapted from FES sources/misteross/boards/de25nano/x87/timing.tcl.
# Arguments: <output_dir> <period_ns> <clock_hz>
load_package sta
if {[llength $quartus(args)] != 3} {
    error "usage: timing.tcl <output_dir> <period_ns> <clock_hz>"
}
set output [file normalize [lindex $quartus(args) 0]]
set expected_period [expr {double([lindex $quartus(args) 1])}]
set clock_hz [lindex $quartus(args) 2]
cd [file join $output project]
project_open fes_ppc603e_ooc
create_timing_netlist
read_sdc
update_timing_netlist

set clocks [get_clocks *]
if {[get_collection_size $clocks] != 1} {error "expected exactly one ppc_clock"}
set clock [get_clocks ppc_clock]
set actual_period [get_clock_info -period $clock]
if {[get_collection_size $clock] != 1 || abs($actual_period - $expected_period) > 0.002} {
    error "ppc_clock period $actual_period does not match expected $expected_period"
}
if {[get_collection_size [all_registers]] < 1} {error "fitted ppc603e has no registers"}

set corners [get_available_operating_conditions -all]
if {[get_collection_size $corners] < 1} {error "missing published operating conditions"}

set stream [open [file join $output timing.tsv] w]
puts $stream "corner\thold_only\tcheck\tcoverage\tpaths\tworst_slack_ns\tfrom\tto"
set fmax_stream [open [file join $output fmax.tsv] w]
puts $fmax_stream "corner\thold_only\tfmax_mhz\trestricted_fmax_mhz"

set failed 0
set json_rows {}
set fmax_rows {}
set corner_index 0
foreach_in_collection corner $corners {
    set_operating_conditions $corner
    update_timing_netlist
    set name [get_operating_conditions_info -display_name $corner]
    set hold_only [get_operating_conditions_info -is_hold_only $corner]
    regsub -all {[\\"]} $name {\\&} json_name
    set analyses {}

    if {!$hold_only} {
        set fmax_rpt [file join $output "corner${corner_index}_fmax.rpt"]
        report_clock_fmax_summary -file $fmax_rpt
        set fh [open $fmax_rpt r]
        set fmax_text [read $fh]
        close $fh
        set fmax_val null
        set rfmax_val null
        if {[regexp {;\s*([0-9]+\.[0-9]+)\s*MHz\s*;\s*([0-9]+\.[0-9]+)\s*MHz\s*;\s*ppc_clock\s*;} $fmax_text -> f1 f2]} {
            set fmax_val $f1
            set rfmax_val $f2
        }
        puts $fmax_stream [join [list $name $hold_only $fmax_val $rfmax_val] "\t"]
        lappend fmax_rows "{\"corner\": \"$json_name\", \"fmax_mhz\": $fmax_val, \"restricted_fmax_mhz\": $rfmax_val}"
    }

    foreach check {setup hold recovery removal} {
        set coverage analyzed
        if {$hold_only && $check in {setup recovery}} {
            set paths {}
            set coverage unsupported_hold_only_model
        } else {
            set paths [get_timing_paths -$check -npaths 1]
        }
        set count [get_collection_size $paths]
        set slack null
        set from {}
        set to {}
        if {$count > 0} {
            foreach_in_collection path $paths {
                set slack [get_path_info -slack $path]
                set from [get_node_info -name [get_path_info -from $path]]
                set to [get_node_info -name [get_path_info -to $path]]
                if {![string is double -strict $slack] || [regexp -nocase {nan|inf} $slack]} {
                    error "nonfinite or nonnumeric $check slack"
                }
                if {$slack < 0 || [string match -* $slack]} {set failed 1}
            }
        } elseif {$coverage ne "unsupported_hold_only_model"} {
            if {$check in {setup hold}} {error "missing $check timing paths at $name"}
            set coverage not_applicable_synchronous_reset
        }
        puts $stream [join [list $name $hold_only $check $coverage $count $slack $from $to] "\t"]
        lappend analyses "\"$check\": {\"coverage\": \"$coverage\", \"paths\": $count, \"worst_slack_ns\": $slack}"
        if {$coverage ne "unsupported_hold_only_model"} {
            report_timing -$check -npaths 20 -nworst 1 -detail full_path \
                -file [file join $output "corner${corner_index}_${check}.rpt"]
        }
    }

    if {!$hold_only} {
        set internal_paths [get_timing_paths -setup -from [all_registers] -to [all_registers] -npaths 1]
        if {[get_collection_size $internal_paths] != 1} {
            error "missing internal register setup path at $name"
        }
        foreach_in_collection path $internal_paths {
            set slack [get_path_info -slack $path]
            puts $stream [join [list $name $hold_only internal_setup analyzed 1 $slack \
                [get_node_info -name [get_path_info -from $path]] \
                [get_node_info -name [get_path_info -to $path]]] "\t"]
            lappend analyses "\"internal_setup\": {\"coverage\": \"analyzed\", \"paths\": 1, \"worst_slack_ns\": $slack}"
        }
        report_timing -setup -from [all_registers] -to [all_registers] -npaths 20 -nworst 1 \
            -detail full_path -file [file join $output "corner${corner_index}_internal_setup.rpt"]
    }

    set pulses [get_min_pulse_width -nworst 1]
    if {[llength $pulses] < 1} {error "missing minimum pulse-width coverage at $name"}
    set pulse_slack Inf
    foreach pulse $pulses {
        set slack [lindex $pulse 0]
        if {![string is double -strict $slack] || [regexp -nocase {nan|inf} $slack]} {
            error "nonfinite or nonnumeric pulse-width slack"
        }
        if {$slack < 0 || [string match -* $slack]} {set failed 1}
        if {$slack < $pulse_slack} {set pulse_slack $slack}
    }
    puts $stream [join [list $name $hold_only minimum_pulse_width analyzed [llength $pulses] $pulse_slack {} {}] "\t"]
    lappend analyses "\"minimum_pulse_width\": {\"coverage\": \"analyzed\", \"paths\": [llength $pulses], \"worst_slack_ns\": $pulse_slack}"
    lappend json_rows "{\"corner\": \"$json_name\", \"hold_only\": [expr {$hold_only ? "true" : "false"}], \"analyses\": {[join $analyses ,]}}"
    incr corner_index
}
close $stream
close $fmax_stream

set summary [open [file join $output timing.json] w]
set status [expr {$failed ? "fail" : "pass"}]
puts $summary "{\"status\": \"$status\", \"clock_hz\": $clock_hz, \"period_ns\": $actual_period, \"corners\": \[[join $json_rows ,]\], \"fmax\": \[[join $fmax_rows ,]\]}"
close $summary
delete_timing_netlist
project_close
puts "TIMING_STATUS=$status across $corner_index corners at $actual_period ns"
