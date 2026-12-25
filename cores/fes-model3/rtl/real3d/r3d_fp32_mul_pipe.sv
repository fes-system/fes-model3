// SPDX-License-Identifier: GPL-3.0-or-later
// Pure 2-stage feed-forward IEEE-754 FP32 multiplier (1 DSP on Agilex 5).
// 2-cycle latency, 1 op/cycle throughput, FTZ subnormals, RNE rounding.

module r3d_fp32_mul_pipe (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    input  logic [31:0] a,
    input  logic [31:0] b,
    output logic        out_valid,
    output logic [31:0] res
);

    function automatic logic [31:0] fp32_ftz(input logic [31:0] x);
        fp32_ftz = (x[30:23] == 8'd0) ? {x[31], 31'd0} : x;
    endfunction

    function automatic logic fp32_is_nan(input logic [31:0] x);
        fp32_is_nan = (x[30:23] == 8'hFF) && (x[22:0] != 23'd0);
    endfunction

    function automatic logic fp32_is_inf(input logic [31:0] x);
        fp32_is_inf = (x[30:23] == 8'hFF) && (x[22:0] == 23'd0);
    endfunction

    function automatic logic fp32_is_zero(input logic [31:0] x);
        fp32_is_zero = (x[30:23] == 8'd0);
    endfunction

    function automatic logic [31:0] fp32_pack(
        input logic              sgn,
        input logic signed [9:0] exp_i,
        input logic [26:0]       sig
    );
        logic              inc;
        logic [24:0]       mant_inc;
        logic signed [9:0] e;
        if (sig == 27'd0) begin
            fp32_pack = {sgn, 31'd0};
        end else begin
            inc      = sig[2] && (sig[1] || sig[0] || sig[3]);
            mant_inc = {1'b0, sig[26:3]} + {24'd0, inc};
            e        = exp_i;
            if (mant_inc[24]) begin
                e        = e + 10'sd1;
                mant_inc = mant_inc >> 1;
            end
            if (e >= 10'sd255)    fp32_pack = {sgn, 8'hFF, 23'd0};
            else if (e <= 10'sd0) fp32_pack = {sgn, 31'd0};
            else                  fp32_pack = {sgn, e[7:0], mant_inc[22:0]};
        end
    endfunction

    // Stage 1: 24x24 multiply + special case detection
    logic              s1_valid;
    logic              s1_sr;
    logic signed [9:0] s1_e_sum;
    logic [47:0]       s1_prod;
    logic              s1_special;
    logic [31:0]       s1_special_res;

    logic              m1_sr;
    logic signed [9:0] m1_e_sum;
    logic [47:0]       m1_prod;
    logic              m1_special;
    logic [31:0]       m1_special_res;

    always_comb begin
        logic [31:0] xa, xb;
        xa             = fp32_ftz(a);
        xb             = fp32_ftz(b);
        m1_sr          = xa[31] ^ xb[31];
        m1_e_sum       = {2'b00, xa[30:23]} + {2'b00, xb[30:23]} - 10'sd127;
        m1_prod        = {1'b1, xa[22:0]} * {1'b1, xb[22:0]};
        m1_special     = 1'b0;
        m1_special_res = 32'd0;
        if (fp32_is_nan(xa) || fp32_is_nan(xb) ||
            (fp32_is_inf(xa) && fp32_is_zero(xb)) ||
            (fp32_is_zero(xa) && fp32_is_inf(xb))) begin
            m1_special     = 1'b1;
            m1_special_res = 32'h7FC0_0000;
        end else if (fp32_is_inf(xa) || fp32_is_inf(xb)) begin
            m1_special     = 1'b1;
            m1_special_res = {m1_sr, 8'hFF, 23'd0};
        end else if (fp32_is_zero(xa) || fp32_is_zero(xb)) begin
            m1_special     = 1'b1;
            m1_special_res = {m1_sr, 31'd0};
        end
    end

    // Stage 2: normalize + RNE pack
    logic [31:0] mul_s2_res;
    always_comb begin
        logic signed [9:0] e_s;
        logic [26:0]       sig;
        e_s = 10'sd0;
        sig = 27'd0;
        if (s1_special) begin
            mul_s2_res = s1_special_res;
        end else if (s1_prod[47]) begin
            e_s        = s1_e_sum + 10'sd1;
            sig        = {s1_prod[47:22], |s1_prod[21:0]};
            mul_s2_res = fp32_pack(s1_sr, e_s, sig);
        end else begin
            e_s        = s1_e_sum;
            sig        = {s1_prod[46:21], |s1_prod[20:0]};
            mul_s2_res = fp32_pack(s1_sr, e_s, sig);
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            s1_valid       <= 1'b0;
            s1_sr          <= 1'b0;
            s1_e_sum       <= 10'sd0;
            s1_prod        <= 48'd0;
            s1_special     <= 1'b0;
            s1_special_res <= 32'd0;
            out_valid      <= 1'b0;
            res            <= 32'd0;
        end else begin
            s1_valid       <= in_valid;
            s1_sr          <= m1_sr;
            s1_e_sum       <= m1_e_sum;
            s1_prod        <= m1_prod;
            s1_special     <= m1_special;
            s1_special_res <= m1_special_res;
            out_valid      <= s1_valid;
            res            <= mul_s2_res;
        end
    end

endmodule
