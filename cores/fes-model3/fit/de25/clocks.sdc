# SPDX-License-Identifier: GPL-3.0-or-later
# Timing constraints for DE25-Nano Model 3 Step 1.0 full-chip build.
# Single 100 MHz fabric domain from Agilex 5 IOPLL + 50 MHz calibration domain
# + EMIF LPDDR4 Bank B clocks. FVC1 capture runs synchronously on the 100 MHz
# fabric clock (no pixel-clock CDC inside m3_de25_system).

create_clock -name board_ref50 -period 20.000 [get_ports CLOCK0_50]
derive_clock_uncertainty

# 2-FF reset synchronizers: async assert, sync release on destination clock
foreach rst_chain {fabric_reset calibration_reset} {
    set rst_pins [get_pins -compatibility_mode -nocase -nowarn "${rst_chain}|sync_regs*|clrn"]
    if {[get_collection_size $rst_pins] == 0} {
        set rst_pins [get_pins -compatibility_mode -nocase -nowarn "${rst_chain}|sync_regs*|aclr"]
    }
    if {[get_collection_size $rst_pins] != 2} {
        error "Expected two asynchronous reset pins in $rst_chain"
    }
    set_false_path -to $rst_pins
}

# Explicit 2-FF CDC synchronizers (calibration/controller ready into 100 MHz)
foreach sync_reg {calibration_sync[0] controller_sync[0]} {
    set m3_sync_regs [get_registers -nowarn $sync_reg]
    if {[get_collection_size $m3_sync_regs] > 0} {
        set_false_path -to $m3_sync_regs
    }
}

# Active-low status LED outputs have no external synchronous timing contract
set m3_led_out [get_ports -nowarn LED[*]]
if {[get_collection_size $m3_led_out] > 0} {
    set_false_path -to $m3_led_out
}
