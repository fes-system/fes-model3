// SPDX-License-Identifier: GPL-3.0-or-later
// Two bits per cycle, restoring significand divider for the PPC 603e FPU.
// Shared by fdiv, fdivs, and fres (fres passes 1.0 / frB).
// Inputs a, b are normalized 53-bit significands (MSB = 1). Produces a 56-bit
// quotient q (q[55] is the integer bit 1 or 0) and a sticky nonzero remainder.
// For a single result, 28 bits cover a one-bit left normalization,
// 24 significant bits, guard and round. Any omitted lower bits are
// represented exactly by the sticky remainder, even for underflow.

module ppc603e_fp_div (
    input  logic        clk,
    input  logic        rst,
    input  logic        start,
    input  logic        single_prec,
    input  logic [52:0] a,
    input  logic [52:0] b,
    output logic        busy,
    output logic        done,
    output logic [55:0] quot,
    output logic        rem_nz
);

    logic        running;
    logic        short_q;
    logic [4:0]  cnt;
    logic [53:1] rem_hi;
    logic        initial_lsb;
    logic [53:0] div_r;
    wire [53:0]  rem = {rem_hi, initial_lsb};
    logic [55:0] q_r;

    assign busy   = running;
    assign quot   = short_q ? {q_r[27:0], 28'd0} : q_r;
    assign rem_nz = (rem != 54'd0);

    // In both steps the input is below 2 * div_r. Each subtraction
    // leaves a reduced 53-bit remainder before the next doubling.
    wire [54:0] trial = {1'b0, rem} - {1'b0, div_r};
    wire [53:0] mid = {trial[54] ? rem[52:0] : trial[52:0], 1'b0};
    wire [54:0] second = {1'b0, mid} - {1'b0, div_r};

    // Bit 0 is present only on the accepted dividend. All later
    // remainders are doubled. Capture it as a one-cycle input pulse
    // so running need not clear opposite ends with opposite polarities.
    always_ff @(posedge clk)
        initial_lsb <= !rst && start && !running && a[0];

    always_ff @(posedge clk) begin
        if (rst) begin
            running <= 1'b0;
            done    <= 1'b0;
            short_q <= 1'b0;
            cnt     <= 5'd0;
            rem_hi  <= 53'd0;
            div_r   <= 54'd0;
            q_r     <= 56'd0;
        end else begin
            done <= 1'b0;
            if (!running) begin
                if (start) begin
                    rem_hi  <= {1'b0, a[52:1]};
                    div_r   <= {1'b0, b};
                    q_r     <= 56'd0;
                    short_q <= single_prec;
                    cnt     <= single_prec ? 5'd14 : 5'd28;
                    running <= 1'b1;
                end
            end else begin
                rem_hi <= second[54] ? mid[52:0] : second[52:0];
                q_r <= {q_r[53:0], !trial[54], !second[54]};
                if (cnt == 5'd1) begin
                    running <= 1'b0;
                    done    <= 1'b1;
                end else begin
                    cnt <= cnt - 5'd1;
                end
            end
        end
    end

endmodule
