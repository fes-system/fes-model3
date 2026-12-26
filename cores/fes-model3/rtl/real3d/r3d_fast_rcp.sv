// SPDX-License-Identifier: GPL-3.0-or-later
// 3-cycle, 24-bit precision pipelined IEEE-754 FP32 reciprocal (1 / a).
// Uses a 2048-entry Q0.16 seed LUT (2 M20Ks) + ONE Newton-Raphson iteration
// (2 DSPs on Agilex 5): |m*x0 - 1| <= 2^-12  =>  |m*x1 - 1| <= 2^-24 (<= 2 ULP).
// Flushes subnormals to zero.

module r3d_fast_rcp (
    input  logic        clk,
    input  logic        rst,
    input  logic        start,
    input  logic [31:0] a,
    output logic        done,
    output logic [31:0] res
);

    `include "r3d_fast_rcp_lut.svh"

    // Stage 1: registered M20K ROM seed lookup + operand capture
    logic        s1_valid, s1_sgn, s1_zero, s1_inf;
    logic [7:0]  s1_e;
    logic [23:0] s1_m;
    logic [15:0] x0_q16;

    // Stage 2: DSP #1 computes p = m * x0 (Q1.39), t = 2 - p (Q1.24)
    logic        s2_valid, s2_sgn, s2_zero, s2_inf;
    logic [7:0]  s2_e;
    logic [15:0] s2_x0;
    logic [24:0] s2_t_q24;

    wire [39:0] p_q39   = {16'd0, s1_m} * {24'd0, x0_q16};
    wire [40:0] two_m_p = 41'h100_0000_0000 - {1'b0, p_q39};

    // Stage 3: DSP #2 computes x1 = x0 * t (Q1.40), normalizes and rounds
    wire [40:0] prod_q40 = {25'd0, s2_x0} * {16'd0, s2_t_q24};

    always_ff @(posedge clk) begin
        if (rst) begin
            s1_valid <= 1'b0;
            s1_sgn   <= 1'b0;
            s1_zero  <= 1'b0;
            s1_inf   <= 1'b0;
            s1_e     <= 8'd0;
            s1_m     <= 24'd0;
            x0_q16   <= 16'd0;

            s2_valid <= 1'b0;
            s2_sgn   <= 1'b0;
            s2_zero  <= 1'b0;
            s2_inf   <= 1'b0;
            s2_e     <= 8'd0;
            s2_x0    <= 16'd0;
            s2_t_q24 <= 25'd0;

            done     <= 1'b0;
            res      <= 32'd0;
        end else begin
            // Stage 1
            s1_valid <= start;
            if (start) begin
                s1_sgn  <= a[31];
                s1_e    <= a[30:23];
                s1_m    <= {1'b1, a[22:0]};
                s1_zero <= (a[30:23] == 8'd0);
                s1_inf  <= (a[30:23] == 8'hFF);
                x0_q16  <= fast_rcp_seed(a[22:12]);
            end

            // Stage 2
            s2_valid <= s1_valid;
            if (s1_valid) begin
                s2_sgn   <= s1_sgn;
                s2_e     <= s1_e;
                s2_zero  <= s1_zero;
                s2_inf   <= s1_inf;
                s2_x0    <= x0_q16;
                s2_t_q24 <= two_m_p[39:15];
            end

            // Stage 3
            done <= s2_valid;
            if (s2_valid) begin
                if (s2_zero) begin
                    res <= {s2_sgn, 8'hFF, 23'd0};
                end else if (s2_inf) begin
                    res <= {s2_sgn, 31'd0};
                end else begin
                    logic signed [9:0] e_out;
                    logic [23:0]       mant_raw;
                    logic              rnd_bit;
                    logic [24:0]       mant_inc;

                    if (prod_q40[40]) begin
                        e_out    = 10'sd254 - {2'b00, s2_e};
                        mant_raw = prod_q40[40:17];
                        rnd_bit  = prod_q40[16];
                    end else begin
                        e_out    = 10'sd253 - {2'b00, s2_e};
                        mant_raw = prod_q40[39:16];
                        rnd_bit  = prod_q40[15];
                    end

                    mant_inc = {1'b0, mant_raw} + {24'd0, rnd_bit};
                    if (mant_inc[24]) begin
                        e_out    = e_out + 10'sd1;
                        mant_inc = mant_inc >> 1;
                    end

                    if (e_out >= 10'sd255)    res <= {s2_sgn, 8'hFF, 23'd0};
                    else if (e_out <= 10'sd0) res <= {s2_sgn, 31'd0};
                    else                      res <= {s2_sgn, e_out[7:0], mant_inc[22:0]};
                end
            end
        end
    end

endmodule
