# SPDX-License-Identifier: GPL-3.0-or-later
# System Console helper for DE25-Nano Model 3 Step 1.0 JTAG-to-Avalon loader.
namespace eval m3de25 {}

set m3de25::REG_BASE 0x10000000

proc m3de25::rd32 {master addr} {
    set r [master_read_32 $master $addr 1]
    if {[llength $r] != 1} { error "short read at [format 0x%08x $addr]" }
    return [expr {[lindex $r 0] & 0xffffffff}]
}

proc m3de25::clear_ram {master {timeout_ms 60000}} {
    set base $m3de25::REG_BASE
    if {[m3de25::rd32 $master $base] != 0x4d334c31} {
        error "unexpected loader ID"
    }
    master_write_32 $master [expr {$base + 0x08}] {0x434c5221}
    set deadline [expr {[clock milliseconds] + $timeout_ms}]
    while {1} {
        set cst [m3de25::rd32 $master [expr {$base + 0x0c}]]
        if {$cst == 0x4d334302} { return }
        if {$cst == 0x4d334303} { error "RAM clear failed" }
        if {[clock milliseconds] >= $deadline} { error "RAM clear timed out" }
        after 25
    }
}

proc m3de25::stage_file {master base_addr path} {
    set ch [open $path rb]
    try { set data [read $ch] } finally { close $ch }
    if {[string length $data] % 4} { error "image not 4-byte aligned: $path" }
    binary scan $data iu* words
    set total [llength $words]
    for {set off 0} {$off < $total} {incr off 256} {
        set addr [expr {$base_addr + 4 * $off}]
        set chunk [lrange $words $off [expr {$off + 255}]]
        master_write_32 $master $addr $chunk
    }
}

proc m3de25::run_guest {master} {
    master_write_32 $master [expr {$m3de25::REG_BASE + 0x08}] {0x52554e21}
}

proc m3de25::stop_guest {master} {
    master_write_32 $master [expr {$m3de25::REG_BASE + 0x08}] {0x53544f50}
}

proc m3de25::status_dump {master} {
    set b $m3de25::REG_BASE
    return [dict create \
        id      [format 0x%08x [m3de25::rd32 $master $b]] \
        status  [format 0x%08x [m3de25::rd32 $master [expr {$b + 0x04}]]] \
        capinfo [format 0x%08x [m3de25::rd32 $master [expr {$b + 0x10}]]] \
        capseq  [format 0x%08x [m3de25::rd32 $master [expr {$b + 0x14}]]] \
        pc      [format 0x%08x [m3de25::rd32 $master [expr {$b + 0x18}]]] \
        retire  [m3de25::rd32 $master [expr {$b + 0x20}]] \
        px      [m3de25::rd32 $master [expr {$b + 0x24}]] \
        tris    [m3de25::rd32 $master [expr {$b + 0x28}]] \
        dropped [m3de25::rd32 $master [expr {$b + 0x48}]]]
}
