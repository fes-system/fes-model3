// SPDX-License-Identifier: GPL-3.0-or-later
module tb_hdmi;
    bit machine_clk, clk_sys, machine_reset_n, scanout_reset_n;
    bit display_request;
    wire display_quiesced = 0;
    bit [6:0] display_opcode = 7'h14;
    bit [7:0] display_index = 1;
    bit [15:0] display_argument;
    wire response_valid = 0, response_error = 0;
    wire [15:0] response_data = 0;

    // The FPGA wrapper uses power-on register initializers.
    /* verilator lint_off PROCASSINIT */
    `include "control.svh"
    /* verilator lint_on PROCASSINIT */

    always #5 machine_clk = !machine_clk;
    always #3 clk_sys = !clk_sys;

    task automatic command(input logic [15:0] arg, input bit owner, crop);
        @(negedge machine_clk);
        display_argument = arg;
        display_request = 1;
        @(negedge machine_clk);
        if (!display_mux_response_valid || display_mux_response_error ||
            display_mux_response_data != arg || display_forward_request)
            $fatal(1, "bad response for argument %d", arg);
        display_request = 0;
        repeat (4) @(negedge clk_sys);
        if (cpu_hdmi_owns_sync[1] != owner || crop_960_sys != crop)
            $fatal(1, "argument %d gave owner=%b crop=%b", arg,
                   cpu_hdmi_owns_sync[1], crop_960_sys);
    endtask

    initial begin
        repeat (2) @(negedge machine_clk);
        machine_reset_n = 1;
        scanout_reset_n = 1;
        command(1, 1, 0);
        command(7, 1, 1);
        command(3, 1, 0);
        command(5, 1, 1);
        command(0, 0, 0);
        $display("PASS: CPU HDMI width and ownership");
        $finish;
    end
endmodule
