// SPDX-License-Identifier: GPL-3.0-or-later

// Common FTZ and round-to-nearest-even helpers for the scalar conversions
// and the portable model of the Agilex FP32 DSP.
package r3d_float;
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
        logic        inc;
        logic [24:0] mant_inc;
        logic signed [9:0] e;
        if (sig == 27'd0) begin
            fp32_pack = {sgn, 31'd0};
        end else begin
            inc = sig[2] && (sig[1] || sig[0] || sig[3]);
            mant_inc = {1'b0, sig[26:3]} + {24'd0, inc};
            e = exp_i;
            if (mant_inc[24]) begin
                e = e + 10'sd1;
                mant_inc = mant_inc >> 1;
            end
            if (e >= 10'sd255)      fp32_pack = {sgn, 8'hFF, 23'd0};
            else if (e <= 10'sd0)   fp32_pack = {sgn, 31'd0};
            else                    fp32_pack = {sgn, e[7:0], mant_inc[22:0]};
        end
    endfunction

    function automatic logic [31:0] fp32_scale_exp(
        input logic              sgn,
        input logic [31:0]       x,
        input logic signed [9:0] delta
    );
        logic signed [9:0] e;
        e = {2'b00, x[30:23]} + delta;
        if (x[30:23] == 8'd0)   fp32_scale_exp = {sgn, 31'd0};
        else if (e >= 10'sd255) fp32_scale_exp = {sgn, 8'hFF, 23'd0};
        else if (e <= 10'sd0)   fp32_scale_exp = {sgn, 31'd0};
        else                    fp32_scale_exp = {sgn, e[7:0], x[22:0]};
    endfunction

    // Multiplication by +2 is exact until overflow. Keep the scalar
    // multiplier's flush-to-zero, sign and canonical NaN handling.
    function automatic logic [31:0] fp32_twice(input logic [31:0] x);
        return fp32_is_nan(x) ? 32'h7fc0_0000 : fp32_scale_exp(x[31], x, 10'sd1);
    endfunction

endpackage

// One independently rounded operation per clock. No fused MAC or
// reassociation. The caller delays its valid bit along with the data.
module r3d_fp32_lane #(
    parameter bit MUL = 1'b0
) (
    input  logic        clk,
    input  logic [31:0] a, b,
    output logic [31:0] q
);
    import r3d_float::*;
`ifdef QUARTUS
    wire [31:0] y;
    if (MUL) begin : gen_mul
        tennm_fp_mac #(.operation_mode("fp32_mult"), .output_clken("0")) u_mac (
            .clk, .ena(3'b111), .clr(2'b00),
            .fp32_mult_a(a), .fp32_mult_b(b), .fp32_result(y)
        );
    end else begin : gen_add
        tennm_fp_mac #(.operation_mode("fp32_add"), .output_clken("0")) u_mac (
            .clk, .ena(3'b111), .clr(2'b00),
            .fp32_adder_a(a), .fp32_adder_b(b), .fp32_result(y)
        );
    end
    assign q = fp32_ftz(y);
`else
    function automatic logic [4:0] clz28(input logic [27:0] v);
        logic [4:0] c;
        c = 5'd28;
        for (int i = 0; i < 28; i++) begin
            if (v[i]) c = 5'(27 - i);
        end
        clz28 = c;
    endfunction

    // Constant LUT for (27'd1 << sh) - 27'd1 to break ediff -> sub carry chain
    function automatic logic [26:0] sticky_mask27(input logic [4:0] sh);
        case (sh)
            5'd0:    sticky_mask27 = 27'h000_0000;
            5'd1:    sticky_mask27 = 27'h000_0001;
            5'd2:    sticky_mask27 = 27'h000_0003;
            5'd3:    sticky_mask27 = 27'h000_0007;
            5'd4:    sticky_mask27 = 27'h000_000F;
            5'd5:    sticky_mask27 = 27'h000_001F;
            5'd6:    sticky_mask27 = 27'h000_003F;
            5'd7:    sticky_mask27 = 27'h000_007F;
            5'd8:    sticky_mask27 = 27'h000_00FF;
            5'd9:    sticky_mask27 = 27'h000_01FF;
            5'd10:   sticky_mask27 = 27'h000_03FF;
            5'd11:   sticky_mask27 = 27'h000_07FF;
            5'd12:   sticky_mask27 = 27'h000_0FFF;
            5'd13:   sticky_mask27 = 27'h000_1FFF;
            5'd14:   sticky_mask27 = 27'h000_3FFF;
            5'd15:   sticky_mask27 = 27'h000_7FFF;
            5'd16:   sticky_mask27 = 27'h000_FFFF;
            5'd17:   sticky_mask27 = 27'h001_FFFF;
            5'd18:   sticky_mask27 = 27'h003_FFFF;
            5'd19:   sticky_mask27 = 27'h007_FFFF;
            5'd20:   sticky_mask27 = 27'h00F_FFFF;
            5'd21:   sticky_mask27 = 27'h01F_FFFF;
            5'd22:   sticky_mask27 = 27'h03F_FFFF;
            5'd23:   sticky_mask27 = 27'h07F_FFFF;
            5'd24:   sticky_mask27 = 27'h0FF_FFFF;
            5'd25:   sticky_mask27 = 27'h1FF_FFFF;
            5'd26:   sticky_mask27 = 27'h3FF_FFFF;
            default: sticky_mask27 = 27'h7FF_FFFF;
        endcase
    endfunction

    // ADD/SUB Stage 1 combinational (align + add/sub only)
    logic        a1_s_hi;
    logic [7:0]  a1_e_hi;
    logic [27:0] a1_sum_mag;
    logic        a1_special;
    logic [31:0] a1_special_res;

    always_comb begin
        logic [31:0] xa, xb;
        logic        sa, sb, s_lo, do_sub, sticky, a_ge_b;
        logic [7:0]  ea, eb, ediff;
        logic [8:0]  diff_ab, diff_ba;
        logic [23:0] ma, mb, m_hi, m_lo;
        logic [27:0] hi_ext, lo_ext;

        logic [26:0] shifted, dropped_mask;

        xa = fp32_ftz(a);
        xb = fp32_ftz(b);
        sa = xa[31]; ea = xa[30:23]; ma = (ea == 8'd0) ? 24'd0 : {1'b1, xa[22:0]};
        sb = xb[31]; eb = xb[30:23]; mb = (eb == 8'd0) ? 24'd0 : {1'b1, xb[22:0]};

        m_hi         = 24'd0; m_lo   = 24'd0;
        s_lo         = 1'b0;
        do_sub       = 1'b0;  ediff  = 8'd0;
        diff_ab      = 9'd0;  diff_ba = 9'd0;
        a_ge_b       = 1'b0;
        hi_ext       = 28'd0; lo_ext = 28'd0;
        sticky       = 1'b0;
        shifted      = 27'd0; dropped_mask = 27'd0;

        a1_s_hi        = 1'b0;
        a1_e_hi        = 8'd0;
        a1_sum_mag     = 28'd0;
        a1_special     = 1'b0;
        a1_special_res = 32'd0;

        if (fp32_is_nan(xa) || fp32_is_nan(xb)) begin
            a1_special = 1'b1; a1_special_res = 32'h7FC0_0000;
        end else if (fp32_is_inf(xa) && fp32_is_inf(xb)) begin
            a1_special = 1'b1; a1_special_res = (sa != sb) ? 32'h7FC0_0000 : xa;
        end else if (fp32_is_inf(xa)) begin
            a1_special = 1'b1; a1_special_res = xa;
        end else if (fp32_is_inf(xb)) begin
            a1_special = 1'b1; a1_special_res = xb;
        end else if (ea == 8'd0 && eb == 8'd0) begin
            a1_special = 1'b1; a1_special_res = {sa & sb, 31'd0};
        end else if (ea == 8'd0) begin
            a1_special = 1'b1; a1_special_res = xb;
        end else if (eb == 8'd0) begin
            a1_special = 1'b1; a1_special_res = xa;
        end else begin
            diff_ab = {1'b0, ea} - {1'b0, eb};
            diff_ba = {1'b0, eb} - {1'b0, ea};
            a_ge_b  = (!diff_ab[8]) && ((ea != eb) || (ma >= mb));
            if (a_ge_b) begin
                a1_s_hi = sa; a1_e_hi = ea; m_hi = ma;
                s_lo    = sb; m_lo    = mb; ediff = diff_ab[7:0];
            end else begin
                a1_s_hi = sb; a1_e_hi = eb; m_hi = mb;
                s_lo    = sa; m_lo    = ma; ediff = diff_ba[7:0];
            end
            do_sub = (a1_s_hi != s_lo);
            hi_ext = {1'b0, m_hi, 3'b000};
            if (ediff >= 8'd27) begin
                lo_ext = 28'd0;
                sticky = (m_lo != 24'd0);
            end else begin
                shifted      = {m_lo, 3'b000} >> ediff;
                dropped_mask = sticky_mask27(ediff[4:0]);
                sticky       = (({m_lo, 3'b000} & dropped_mask) != 27'd0);
                lo_ext       = {1'b0, shifted};
            end
            if (do_sub) a1_sum_mag = hi_ext + (~lo_ext) + {27'd0, ~sticky};
            else        a1_sum_mag = hi_ext + lo_ext;
            if (sticky) a1_sum_mag[0] = 1'b1;
        end
    end

    // MUL Stage 1 combinational (24x24 multiply only)
    logic        m1_sr;
    logic signed [9:0] m1_e_sum;
    logic [47:0] m1_prod;
    logic        m1_special;
    logic [31:0] m1_special_res;

    always_comb begin
        logic [31:0] xa, xb;
        xa = fp32_ftz(a);
        xb = fp32_ftz(b);
        m1_sr          = xa[31] ^ xb[31];
        m1_e_sum       = {2'b00, xa[30:23]} + {2'b00, xb[30:23]} - 10'sd127;
        m1_prod        = {1'b1, xa[22:0]} * {1'b1, xb[22:0]};
        m1_special     = 1'b0;
        m1_special_res = 32'd0;
        if (fp32_is_nan(xa) || fp32_is_nan(xb) ||
            (fp32_is_inf(xa) && fp32_is_zero(xb)) ||
            (fp32_is_zero(xa) && fp32_is_inf(xb))) begin
            m1_special = 1'b1; m1_special_res = 32'h7FC0_0000;
        end else if (fp32_is_inf(xa) || fp32_is_inf(xb)) begin
            m1_special = 1'b1; m1_special_res = {m1_sr, 8'hFF, 23'd0};
        end else if (fp32_is_zero(xa) || fp32_is_zero(xb)) begin
            m1_special = 1'b1; m1_special_res = {m1_sr, 31'd0};
        end
    end

    logic        add_s_hi;
    logic [7:0]  add_e_hi;
    logic [27:0] add_sum_mag;
    logic        add_special;
    logic [31:0] add_special_res;
    logic        mul_sr;
    logic signed [9:0] mul_e_sum;
    logic [47:0] mul_prod;
    logic        mul_special;
    logic [31:0] mul_special_res;
    always_ff @(posedge clk) begin
        add_s_hi        <= a1_s_hi;
        add_e_hi        <= a1_e_hi;
        add_sum_mag     <= a1_sum_mag;
        add_special     <= a1_special;
        add_special_res <= a1_special_res;
        mul_sr          <= m1_sr;
        mul_e_sum       <= m1_e_sum;
        mul_prod        <= m1_prod;
        mul_special     <= m1_special;
        mul_special_res <= m1_special_res;
    end

    // ADD/SUB Stage 2 combinational (clz + normalize + pack)
    logic [31:0] add_s2_res;
    always_comb begin
        logic [4:0]  lz, sh;
        logic signed [9:0] e_out;
        logic [26:0] sig_out;
        logic [27:0] norm_mag;
        lz       = 5'd0; sh = 5'd0;
        e_out    = 10'sd0;
        sig_out  = 27'd0;
        norm_mag = 28'd0;
        if (add_special) begin
            add_s2_res = add_special_res;
        end else if (add_sum_mag == 28'd0) begin
            add_s2_res = 32'h0000_0000;
        end else if (add_sum_mag[27]) begin
            e_out      = {2'b00, add_e_hi} + 10'sd1;
            sig_out    = {add_sum_mag[27:2], add_sum_mag[1] | add_sum_mag[0]};
            add_s2_res = fp32_pack(add_s_hi, e_out, sig_out);
        end else begin
            lz = clz28(add_sum_mag);
            if (lz > 5'd1) begin
                sh       = lz - 5'd1;
                norm_mag = add_sum_mag << sh;
                e_out    = {2'b00, add_e_hi} - {5'd0, sh};
            end else begin
                norm_mag = add_sum_mag;
                e_out    = {2'b00, add_e_hi};
            end
            add_s2_res = fp32_pack(add_s_hi, e_out, norm_mag[26:0]);
        end
    end

    // MUL Stage 2 combinational (normalize + pack)
    logic [31:0] mul_s2_res;
    always_comb begin
        logic signed [9:0] e_s;
        logic [26:0] sig;
        e_s = 10'sd0;
        sig = 27'd0;
        if (mul_special) begin
            mul_s2_res = mul_special_res;
        end else if (mul_prod[47]) begin
            e_s        = mul_e_sum + 10'sd1;
            sig        = {mul_prod[47:22], |mul_prod[21:0]};
            mul_s2_res = fp32_pack(mul_sr, e_s, sig);
        end else begin
            e_s        = mul_e_sum;
            sig        = {mul_prod[46:21], |mul_prod[20:0]};
            mul_s2_res = fp32_pack(mul_sr, e_s, sig);
        end
    end

    assign q = MUL ? mul_s2_res : add_s2_res;
`endif
endmodule

// Area-folded, 2-stage pipelined IEEE-754 FP32 multi-op ALU for the Real3D
// Step 1.0 renderer. Subnormals are flushed to zero (standard GPU convention).
// Separate registered add and multiply lanes feed the scalar result register.
// Ops:
//   FP32_ADD / FP32_SUB: round-to-nearest-even (2 cycles, exact on normals)
//   FP32_MUL:            single 24x24 multiplier (2 cycles, RNE)
//   FP32_RCP:            256-entry seed LUT + 2 Newton-Raphson iterations
//   FP32_RSQRT:          256-entry seed LUT + 2 Newton-Raphson iterations
//   FP32_LOG2:           unbiased exp + 256-entry Q0.24 linear-interp LUT
//   FP32_ITOF:           signed 32-bit int -> FP32 (1 cycle, RNE)
//   FP32_FTOI:           FP32 -> signed 32-bit int (1 cycle, trunc, sat)
//   FP32_PF16:           unsigned 16-bit Real3D ProFloat -> FP32 (1 cycle)
//   FP32_CMP:            {unord, gt, eq, lt} in cmp_flags (1 cycle)

module r3d_fp32
    import r3d_pkg::*;
    import r3d_float::*;
#(
    // The shared renderer uses only viewport integer conversions. The
    // standalone unit retains full-width conversions and scalar LOG2.
    parameter bit RENDER_ONLY = 1'b0
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         start,
    input  r3d_fp32_op_t op,
    input  logic [31:0]  a,
    input  logic [31:0]  b,
    output logic         busy,
    output logic         done,
    output logic         done_next,
    output logic [31:0]  res,
    output logic [3:0]   cmp_flags // {unord, gt, eq, lt}
);

    `include "r3d_fp32_luts.svh"

    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_ADD_S2   = 4'd1,
        ST_MUL_S2   = 4'd2,
        ST_RCP_AX   = 4'd3,
        ST_RCP_2MAX = 4'd4,
        ST_RCP_XMUL = 4'd5,
        ST_RSQ_AY   = 4'd6,
        ST_RSQ_AYY  = 4'd7,
        ST_RSQ_15M  = 4'd8,
        ST_RSQ_YMUL = 4'd9,
        ST_LOG2_FIN = 4'd10
    } state_t;

    // Destination tags for shared 2-stage ADD and MUL pipelines
    localparam logic [2:0] DST_OUT     = 3'd0;
    localparam logic [2:0] DST_RCP_AX  = 3'd1;
    localparam logic [2:0] DST_RCP_2M  = 3'd2;
    localparam logic [2:0] DST_RCP_X   = 3'd3;
    localparam logic [2:0] DST_RSQ_AY  = 3'd4;
    localparam logic [2:0] DST_RSQ_AYY = 3'd5;
    localparam logic [2:0] DST_RSQ_15  = 3'd6;
    localparam logic [2:0] DST_RSQ_Y   = 3'd7;

    state_t       state;
    logic         iter;
    logic [31:0]  norm_a;
    logic [31:0]  cur_x;
    logic [31:0]  cur_tmp;
    logic         cur_sign;
    logic signed [9:0] cur_exp_adj;
    logic signed [31:0] log_fixed;

    logic [2:0]  add_dst;
    logic [2:0]  mul_dst;

    assign busy = (state != ST_IDLE);
    // Pulses 1 cycle before `done` on registered-output states so FSM callers
    // can transition on the same posedge `res` latches (saves 1 cycle/op).
    assign done_next = (state == ST_ADD_S2 && add_dst != DST_RCP_2M && add_dst != DST_RSQ_15) ||
                       (state == ST_MUL_S2 && mul_dst != DST_RCP_AX && mul_dst != DST_RSQ_AY && mul_dst != DST_RSQ_AYY &&
                        !((mul_dst == DST_RCP_X || mul_dst == DST_RSQ_Y) && !iter)) ||
                       (state == ST_LOG2_FIN);


    function automatic logic [5:0] clz32(input logic [31:0] v);
        logic [5:0] c;
        c = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (v[i]) c = 6'(31 - i);
        end
        clz32 = c;
    endfunction


    // -------------------------------------------------------------------------
    // Stage-1 muxes for the registered ADD/SUB and MUL lanes
    // -------------------------------------------------------------------------
    logic [31:0] add_in_a, add_in_b;
    logic [31:0] mul_in_a, mul_in_b;

    always_comb begin
        add_in_a = a;
        add_in_b = (op == FP32_SUB) ? {~b[31], b[30:0]} : b;
        // Viewport fields fit a signed 17-bit value. Binary32 numbers in
        // [2^23, 2^24) are spaced one unit apart. Flip the sign bit to
        // encode 2^23 + 65536 + a, then subtract that bias exactly.
        if (RENDER_ONLY && op == FP32_ITOF) begin
            add_in_a = {1'b0, 8'd150, 6'd0, ~a[16], a[15:0]};
            add_in_b = 32'hcb01_0000;
        end
        unique case (state)
            ST_RCP_2MAX: begin
                add_in_a = 32'h4000_0000; // 2.0
                add_in_b = {~cur_tmp[31], cur_tmp[30:0]};
            end
            ST_RSQ_15M: begin
                add_in_a = 32'h3FC0_0000; // 1.5
                add_in_b = {~cur_tmp[31], cur_tmp[30:0]};
            end
            default: ;
        endcase
    end

    always_comb begin
        mul_in_a = a;
        mul_in_b = b;
        unique case (state)
            ST_RCP_AX:   begin mul_in_a = norm_a;  mul_in_b = cur_x;   end
            ST_RCP_XMUL: begin mul_in_a = cur_x;   mul_in_b = cur_tmp; end
            ST_RSQ_AY:   begin mul_in_a = norm_a;  mul_in_b = cur_x;   end
            ST_RSQ_AYY:  begin mul_in_a = cur_tmp; mul_in_b = cur_x;   end
            ST_RSQ_YMUL: begin mul_in_a = cur_x;   mul_in_b = cur_tmp; end
            default:     begin mul_in_a = a;       mul_in_b = b;       end
        endcase
    end

    logic [31:0] add_s2_res, mul_s2_res;
    r3d_fp32_lane u_add (.clk, .a(add_in_a), .b(add_in_b), .q(add_s2_res));
    r3d_fp32_lane #(.MUL(1)) u_mul (.clk, .a(mul_in_a), .b(mul_in_b), .q(mul_s2_res));

    function automatic logic [31:0] fp32_itof(input logic [31:0] x);
        logic        sgn;
        logic [31:0] mag;
        logic [5:0]  lz;
        logic signed [9:0] e;
        logic [31:0] shifted;
        if (x == 32'd0) begin
            fp32_itof = 32'd0;
        end else begin
            sgn = x[31];
            mag = sgn ? (32'd0 - x) : x;
            lz  = clz32(mag);
            e   = 10'sd158 - {4'd0, lz};
            shifted = mag << lz;
            fp32_itof = fp32_pack(sgn, e, {shifted[31:6], |shifted[5:0]});
        end
    endfunction

    function automatic logic [31:0] fp32_ftoi(input logic [31:0] x);
        logic [31:0] xa;
        logic        sgn;
        logic signed [9:0] e_unb;
        logic [31:0] mag;
        xa = fp32_ftz(x);
        sgn = xa[31];
        e_unb = {2'b00, xa[30:23]} - 10'sd127;
        if (fp32_is_nan(xa)) begin
            fp32_ftoi = 32'd0;
        end else if (fp32_is_inf(xa) || e_unb >= 10'sd31) begin
            fp32_ftoi = sgn ? 32'h8000_0000 : 32'h7FFF_FFFF;
        end else if (e_unb < 10'sd0) begin
            fp32_ftoi = 32'd0;
        end else begin
            if (e_unb >= 10'sd23)
                mag = {8'd0, 1'b1, xa[22:0]} << (e_unb - 10'sd23);
            else
                mag = {8'd0, 1'b1, xa[22:0]} >> (10'sd23 - e_unb);
            fp32_ftoi = sgn ? (32'd0 - mag) : mag;
        end
    endfunction

    function automatic logic [3:0] fp32_cmp_func(input logic [31:0] ia, input logic [31:0] ib);
        logic [31:0] xa, xb;
        logic        az, bz, lt, eq, gt;
        xa = fp32_ftz(ia);
        xb = fp32_ftz(ib);
        if (fp32_is_nan(xa) || fp32_is_nan(xb)) begin
            fp32_cmp_func = 4'b1000;
        end else begin
            az = fp32_is_zero(xa);
            bz = fp32_is_zero(xb);
            if (az && bz) begin
                eq = 1'b1; lt = 1'b0; gt = 1'b0;
            end else if (xa[31] != xb[31]) begin
                eq = 1'b0; lt = xa[31]; gt = !xa[31];
            end else if (xa[30:0] == xb[30:0]) begin
                eq = 1'b1; lt = 1'b0; gt = 1'b0;
            end else begin
                eq = 1'b0;
                lt = xa[31] ? (xa[30:0] > xb[30:0]) : (xa[30:0] < xb[30:0]);
                gt = !lt;
            end
            fp32_cmp_func = {1'b0, gt, eq, lt};
        end
    endfunction

    function automatic logic [31:0] q8_24_to_f32(input logic signed [31:0] v);
        logic        sgn;
        logic [31:0] mag;
        logic [5:0]  lz;
        logic signed [9:0] e;
        logic [31:0] shifted;
        if (v == 32'sd0) begin
            q8_24_to_f32 = 32'd0;
        end else begin
            sgn = v[31];
            mag = sgn ? (32'd0 - v) : v;
            lz  = clz32(mag);
            e   = 10'sd134 - {4'd0, lz};
            shifted = mag << lz;
            q8_24_to_f32 = fp32_pack(sgn, e, {shifted[31:6], |shifted[5:0]});
        end
    endfunction

    // Helper tasks to launch shared 2-stage pipelines
    task automatic launch_add(input logic [2:0] dst_i);
        add_dst         <= dst_i;
        state           <= ST_ADD_S2;
    endtask

    task automatic launch_mul(input logic [2:0] dst_i);
        mul_dst         <= dst_i;
        state           <= ST_MUL_S2;
    endtask

    always_ff @(posedge clk) begin
        if (rst) begin
            state           <= ST_IDLE;
            iter            <= 1'b0;
            norm_a          <= 32'd0;
            cur_x           <= 32'd0;
            cur_tmp         <= 32'd0;
            cur_sign        <= 1'b0;
            cur_exp_adj     <= 10'sd0;
            log_fixed       <= 32'sd0;
            add_dst         <= DST_OUT;
            mul_dst         <= DST_OUT;
            done            <= 1'b0;
            res             <= 32'd0;
            cmp_flags       <= 4'd0;
        end else begin
            done <= 1'b0;
            unique case (state)
                ST_IDLE: begin
                    if (start) begin
                        unique case (op)
                            FP32_ADD,
                            FP32_SUB:  launch_add(DST_OUT);
                            FP32_MUL:  launch_mul(DST_OUT);
                            FP32_ITOF: if (RENDER_ONLY) begin
`ifndef SYNTHESIS
                                if (a[31:17] != {15{a[16]}})
                                    $fatal(1, "Renderer integer outside signed 17-bit range");
`endif
                                launch_add(DST_OUT);
                            end else begin
                                res <= fp32_itof(a);
                                done <= 1'b1;
                            end

                            FP32_CMP:  begin cmp_flags <= fp32_cmp_func(a, b); res <= {28'd0, fp32_cmp_func(a, b)}; done <= 1'b1; end

                            FP32_RCP: begin
                                logic [31:0] xa;
                                xa = fp32_ftz(a);
                                if (fp32_is_nan(xa)) begin
                                    res <= 32'h7FC0_0000; done <= 1'b1;
                                end else if (fp32_is_inf(xa)) begin
                                    res <= {xa[31], 31'd0}; done <= 1'b1;
                                end else if (fp32_is_zero(xa)) begin
                                    res <= {xa[31], 8'hFF, 23'd0}; done <= 1'b1;
                                end else begin
                                    cur_sign    <= xa[31];
                                    cur_exp_adj <= 10'sd127 - {2'b00, xa[30:23]};
                                    norm_a      <= {1'b0, 8'd127, xa[22:0]};
                                    cur_x       <= rcp_seed_lut(xa[22:15]);
                                    iter        <= 1'b0;
                                    state       <= ST_RCP_AX;
                                end
                            end

                            FP32_RSQRT: begin
                                logic [31:0] xa;
                                logic signed [9:0] e_unb;
                                xa = fp32_ftz(a);
                                e_unb = {2'b00, xa[30:23]} - 10'sd127;
                                if (fp32_is_nan(xa) || (xa[31] && !fp32_is_zero(xa))) begin
                                    res <= 32'h7FC0_0000; done <= 1'b1;
                                end else if (fp32_is_inf(xa)) begin
                                    res <= 32'd0; done <= 1'b1;
                                end else if (fp32_is_zero(xa)) begin
                                    res <= {xa[31], 8'hFF, 23'd0}; done <= 1'b1;
                                end else begin
                                    logic odd;
                                    odd = e_unb[0];
                                    cur_sign    <= 1'b0;
                                    cur_exp_adj <= -(odd ? ((e_unb - 10'sd1) >>> 1) : (e_unb >>> 1));
                                    norm_a      <= {1'b0, odd ? 8'd128 : 8'd127, xa[22:0]};
                                    cur_x       <= rsqrt_seed_lut({odd, xa[22:16]});
                                    iter        <= 1'b0;
                                    state       <= ST_RSQ_AY;
                                end
                            end

                            FP32_FTOI, FP32_PF16, FP32_LOG2: if (RENDER_ONLY) begin
                                res <= 32'h7FC0_0000;
                                done <= 1'b1;
`ifndef SYNTHESIS
                                $fatal(1, "Unsupported renderer conversion or LOG2");
`endif
                            end else if (op == FP32_FTOI) begin
                                res <= fp32_ftoi(a);
                                done <= 1'b1;
                            end else if (op == FP32_PF16) begin
                                res <= r3d_pf16_to_f32(a[15:0]);
                                done <= 1'b1;
                            end else begin
                                logic [31:0] xa;
                                xa = fp32_ftz(a);
                                if (fp32_is_nan(xa) || (xa[31] && !fp32_is_zero(xa))) begin
                                    res <= 32'h7FC0_0000; done <= 1'b1;
                                end else if (fp32_is_zero(xa)) begin
                                    res <= 32'hFF80_0000; done <= 1'b1;
                                end else if (fp32_is_inf(xa)) begin
                                    res <= 32'h7F80_0000; done <= 1'b1;
                                end else begin
                                    logic signed [9:0] e_unb;
                                    logic [7:0]  idx;
                                    logic [14:0] frac;
                                    logic [24:0] l0, l1, d;
                                    logic [39:0] prod_l;
                                    logic [23:0] log_m;
                                    e_unb     = {2'b00, xa[30:23]} - 10'sd127;
                                    idx       = xa[22:15];
                                    frac      = xa[14:0];
                                    l0        = {1'b0, log2_lut(idx)};
                                    l1        = (idx == 8'hFF) ? 25'h100_0000 : {1'b0, log2_lut(idx + 8'd1)};
                                    d         = l1 - l0;
                                    prod_l    = d * {10'd0, frac};
                                    log_m     = l0[23:0] + prod_l[38:15];
                                    log_fixed <= ({e_unb[7:0], 24'd0} | {8'd0, log_m});
                                    state     <= ST_LOG2_FIN;
                                end
                            end

                            default: begin res <= 32'd0; done <= 1'b1; end
                        endcase
                    end
                end

                ST_ADD_S2: begin
                    unique case (add_dst)
                        DST_RCP_2M: begin cur_tmp <= add_s2_res; state <= ST_RCP_XMUL; end
                        DST_RSQ_15: begin cur_tmp <= add_s2_res; state <= ST_RSQ_YMUL; end
                        default:    begin res <= add_s2_res; done <= 1'b1; state <= ST_IDLE; end
                    endcase
                end

                ST_MUL_S2: begin
                    unique case (mul_dst)
                        DST_RCP_AX:  begin cur_tmp <= mul_s2_res; state <= ST_RCP_2MAX; end
                        DST_RCP_X: begin
                            if (!iter) begin
                                cur_x <= mul_s2_res;
                                iter  <= 1'b1;
                                state <= ST_RCP_AX;
                            end else begin
                                res   <= fp32_scale_exp(cur_sign, mul_s2_res, cur_exp_adj);
                                done  <= 1'b1;
                                state <= ST_IDLE;
                            end
                        end
                        DST_RSQ_AY:  begin cur_tmp <= mul_s2_res; state <= ST_RSQ_AYY; end
                        DST_RSQ_AYY: begin cur_tmp <= fp32_scale_exp(mul_s2_res[31], mul_s2_res, -10'sd1); state <= ST_RSQ_15M; end
                        DST_RSQ_Y: begin
                            if (!iter) begin
                                cur_x <= mul_s2_res;
                                iter  <= 1'b1;
                                state <= ST_RSQ_AY;
                            end else begin
                                res   <= fp32_scale_exp(1'b0, mul_s2_res, cur_exp_adj);
                                done  <= 1'b1;
                                state <= ST_IDLE;
                            end
                        end
                        default: begin res <= mul_s2_res; done <= 1'b1; state <= ST_IDLE; end
                    endcase
                end

                ST_RCP_AX:   launch_mul(DST_RCP_AX);
                ST_RCP_2MAX: launch_add(DST_RCP_2M);
                ST_RCP_XMUL: launch_mul(DST_RCP_X);

                ST_RSQ_AY:   launch_mul(DST_RSQ_AY);
                ST_RSQ_AYY:  launch_mul(DST_RSQ_AYY);
                ST_RSQ_15M:  launch_add(DST_RSQ_15);
                ST_RSQ_YMUL: launch_mul(DST_RSQ_Y);

                ST_LOG2_FIN: begin
                    res   <= q8_24_to_f32(log_fixed);
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule

// Feed-forward form of FP32_RCP. A 256-entry seed and two rounded
// Newton steps give the same result as the scalar ALU, including FTZ.
// Seven clocks from a to q, one independent operand per clock.
module r3d_rcp_pipe (
    input  logic clk,
    input  logic [31:0] a,
    output logic [31:0] q
);
    import r3d_float::*;
    `include "r3d_fp32_luts.svh"
    logic [31:0] seed, estimate1, estimate2;
    logic [31:0] norm [0:3];
    logic [8:0] sign_exp [0:6];
    logic [6:0] nan_q;
    always_ff @(posedge clk) begin
        seed <= rcp_seed_lut(a[22:15]);
        norm[0] <= {1'b0, 8'd127, a[22:0]};
        for (int i = 1; i < 4; ++i) norm[i] <= norm[i-1];
        sign_exp[0] <= a[31:23];
        for (int i = 1; i < 7; ++i) sign_exp[i] <= sign_exp[i-1];
        nan_q <= {nan_q[5:0], fp32_is_nan(a)};
    end
    r3d_rcp_step first (.clk, .a(norm[0]), .x(seed), .q(estimate1));
    r3d_rcp_step second (.clk, .a(norm[3]), .x(estimate1), .q(estimate2));
    always_comb begin
        case (sign_exp[6][7:0])
            8'h00: q = {sign_exp[6][8], 8'hff, 23'd0};
            8'hff: q = nan_q[6] ? 32'h7fc0_0000 : {sign_exp[6][8], 31'd0};
            default: q = fp32_scale_exp(sign_exp[6][8], estimate2,
                                        10'sd127 - {2'b0, sign_exp[6][7:0]});
        endcase
    end
endmodule

module r3d_rcp_step (
    input  logic clk,
    input  logic [31:0] a, x,
    output logic [31:0] q
);
    logic [31:0] ax, corr, x1, x2;
    always_ff @(posedge clk) begin
        x1 <= x;
        x2 <= x1;
    end
    r3d_fp32_lane #(.MUL(1)) mul (.clk, .a, .b(x), .q(ax));
    r3d_fp32_lane sub (.clk, .a(32'h4000_0000), .b({~ax[31], ax[30:0]}), .q(corr));
    r3d_fp32_lane #(.MUL(1)) refine (.clk, .a(x2), .b(corr), .q);
endmodule
