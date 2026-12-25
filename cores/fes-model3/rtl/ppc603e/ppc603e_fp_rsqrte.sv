// SPDX-License-Identifier: GPL-3.0-or-later
// PowerPC 603e frsqrte reciprocal square-root estimate LUT.
// 64-entry table indexed by {exp_odd, frac[51:47]} returning a 12-bit mantissa
// fraction (implied leading 1) with relative error well under 2^-5.

module ppc603e_fp_rsqrte (
    input  logic        exp_odd,
    input  logic [4:0]  frac_hi,
    output logic [11:0] est_frac
);

    // For x in [1, 2) (exp_odd=0), 1/sqrt(x) in (0.7071, 1.0].
    // For x in [2, 4) (exp_odd=1), 1/sqrt(x) in (0.5, 0.7071].
    // Scaled by 2 to lie in [1.0, 2.0) (exponent adjusted by caller):
    //   exp_odd=0 -> 2/sqrt(x) in (sqrt(2), 2.0], or 1/sqrt(x) in [1/sqrt(2), 1]
    // Here est_frac stores the fractional bits of 2^12 * (val - 1.0) where
    // val = 1/sqrt(m) * (exp_odd ? 1 : 2) — wait: let caller handle exponent
    // cleanly: normalize output into [1.0, 2.0) directly:
    //   if exp_odd=0: m in [1,2), 1/sqrt(m) in (0.7071, 1] -> 2/sqrt(m) in (1.4142, 2.0]
    //     (for m=1.0 exact, clamp to 1.0000 with exp adjustment in caller)
    //   if exp_odd=1: m in [1,2), 1/sqrt(2m) in (0.5, 0.7071] -> 2/sqrt(2m) in (1.0, 1.4142]
    // Midpoint per bin [k, k+1)/32 gives max relative error < 0.8% (< 2^-6.9).
    logic [5:0] idx;
    assign idx = {exp_odd, frac_hi};

    always_comb begin
        unique case (idx)
            // exp_odd = 0: 2/sqrt(1 + (k+0.5)/32) -> fractional part of [1, 2)
            6'd0:  est_frac = 12'd4033;
            6'd1:  est_frac = 12'd3910;
            6'd2:  est_frac = 12'd3794;
            6'd3:  est_frac = 12'd3682;
            6'd4:  est_frac = 12'd3574;
            6'd5:  est_frac = 12'd3471;
            6'd6:  est_frac = 12'd3373;
            6'd7:  est_frac = 12'd3277;
            6'd8:  est_frac = 12'd3186;
            6'd9:  est_frac = 12'd3098;
            6'd10: est_frac = 12'd3012;
            6'd11: est_frac = 12'd2930;
            6'd12: est_frac = 12'd2851;
            6'd13: est_frac = 12'd2774;
            6'd14: est_frac = 12'd2700;
            6'd15: est_frac = 12'd2628;
            6'd16: est_frac = 12'd2558;
            6'd17: est_frac = 12'd2491;
            6'd18: est_frac = 12'd2425;
            6'd19: est_frac = 12'd2361;
            6'd20: est_frac = 12'd2300;
            6'd21: est_frac = 12'd2240;
            6'd22: est_frac = 12'd2181;
            6'd23: est_frac = 12'd2124;
            6'd24: est_frac = 12'd2069;
            6'd25: est_frac = 12'd2015;
            6'd26: est_frac = 12'd1963;
            6'd27: est_frac = 12'd1912;
            6'd28: est_frac = 12'd1862;
            6'd29: est_frac = 12'd1813;
            6'd30: est_frac = 12'd1766;
            6'd31: est_frac = 12'd1719;
            // exp_odd = 1: 2/sqrt(2*(1 + (k+0.5)/32)) -> fractional part of [1, 2)
            6'd32: est_frac = 12'd1652;
            6'd33: est_frac = 12'd1565;
            6'd34: est_frac = 12'd1483;
            6'd35: est_frac = 12'd1404;
            6'd36: est_frac = 12'd1328;
            6'd37: est_frac = 12'd1255;
            6'd38: est_frac = 12'd1185;
            6'd39: est_frac = 12'd1118;
            6'd40: est_frac = 12'd1053;
            6'd41: est_frac = 12'd991;
            6'd42: est_frac = 12'd930;
            6'd43: est_frac = 12'd872;
            6'd44: est_frac = 12'd816;
            6'd45: est_frac = 12'd762;
            6'd46: est_frac = 12'd709;
            6'd47: est_frac = 12'd658;
            6'd48: est_frac = 12'd609;
            6'd49: est_frac = 12'd561;
            6'd50: est_frac = 12'd515;
            6'd51: est_frac = 12'd470;
            6'd52: est_frac = 12'd426;
            6'd53: est_frac = 12'd384;
            6'd54: est_frac = 12'd343;
            6'd55: est_frac = 12'd302;
            6'd56: est_frac = 12'd263;
            6'd57: est_frac = 12'd225;
            6'd58: est_frac = 12'd188;
            6'd59: est_frac = 12'd152;
            6'd60: est_frac = 12'd117;
            6'd61: est_frac = 12'd82;
            6'd62: est_frac = 12'd49;
            6'd63: est_frac = 12'd16;
        endcase
    end

endmodule
