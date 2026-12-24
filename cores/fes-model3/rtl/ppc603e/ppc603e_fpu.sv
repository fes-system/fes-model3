// SPDX-License-Identifier: GPL-3.0-or-later
// Sequenced IEEE 754 FP64 FPU for the FES PowerPC 603e core.
// Handles all 603e floating-point arithmetic, fused multiply-add, fdiv/fres,
// frsqrte, fsel, frsp, fctiw/fctiwz, move/abs/neg, compare, and FPSCR ops.
// Keeps at most one heavy block (27x27 partial mul, wide shift, wide add, or
// LZC) per clock cycle for clean 100 MHz timing closure on Agilex 5.

module ppc603e_fpu
    import ppc603e_fp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    input  logic        start,
    input  fp_op_t      op,
    input  logic [63:0] fra,
    input  logic [63:0] frb,
    input  logic [63:0] frc,
    input  logic [31:0] fpscr_in,
    input  logic [7:0]  fm,       // mtfsf field mask
    input  logic [3:0]  imm4,     // mtfsfi immediate
    input  logic [4:0]  crb_d,    // mtfsb0/1 bit index
    input  logic [2:0]  crf_s,    // mcrfs source field
    input  logic [1:0]  fe_mode,  // {MSR[FE0], MSR[FE1]}

    output logic        busy,
    output logic        done,
    output logic        wr_fpr,
    output logic [63:0] fpr_res,
    output logic        wr_fpscr,
    output logic [31:0] fpscr_out,
    output logic        wr_crf,
    output logic [3:0]  crf_out,
    output logic        fp_trap   // precise FP-enabled program exception (SRR1_PROG_FP)
);

    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_PRENORM  = 4'd1,
        ST_MUL_WAIT = 4'd2,
        ST_DIV_WAIT = 4'd3,
        ST_ALIGN    = 4'd4,
        ST_ADD      = 4'd5,
        ST_LZC      = 4'd6,
        ST_NORM     = 4'd7,
        ST_ROUND    = 4'd8,
        ST_CTIW     = 4'd9
    } state_t;

    state_t      state;
    fp_op_t      cur_op;
    logic [31:0] cur_fpscr;
    logic [1:0]  cur_fe;
    logic        cur_single;
    logic        cur_has_a, cur_has_b, cur_has_c;
    logic        cur_is_fma, cur_is_mul, cur_is_div, cur_is_add, cur_is_sub;
    logic        cur_neg_all, cur_is_fres, cur_is_frsp;

    // Unpacked operands (normalized 53-bit significand, signed unbiased exp)
    logic        sa, sb, sc;
    logic signed [13:0] ea, eb, ec;
    logic [52:0] ma, mb, mc;
    logic        a_zero, b_zero, c_zero;
    logic        a_inf, b_inf, c_inf;
    logic        a_nan, b_nan, c_nan;
    logic        a_snan, b_snan, c_snan;
    logic [63:0] a_raw, b_raw, c_raw;

    // Prenormalize step index (0=A, 1=B, 2=C)
    logic [1:0]  pn_step;

    // Intermediate wide pipeline registers
    logic               p_sign, y_sign;
    logic signed [13:0] p_exp, y_exp;
    logic [109:0]       p_mag, y_mag; // leading 1 at bit 109 (when nonzero)
    logic               p_sticky, y_sticky;

    logic               al_hi_sign, al_lo_sign;
    logic signed [13:0] al_exp;
    logic [111:0]       al_hi_mag, al_lo_mag; // leading 1 at bit 109
    logic               al_sticky;
    logic               al_sub;

    logic               sum_sign;
    logic signed [13:0] sum_exp;
    logic [111:0]       sum_mag;
    logic               sum_sticky;

    logic [6:0]         norm_lzc;

    // Rounded-pre-pack registers
    logic               rnd_sign;
    logic signed [13:0] rnd_exp;
    logic [52:0]        rnd_sig; // leading 1 at bit 52 (for normal) or < 2^52 (for subnormal)
    logic               rnd_g, rnd_r, rnd_s;
    logic               rnd_tiny_before;
    logic [31:0]        rnd_exc_in; // extra VX flags accumulated
    logic               rnd_is_zero;
    logic               rnd_zero_sign;

    // Submodule hooks
    logic         mul_start, mul_busy, mul_done;
    logic [105:0] mul_prod;
    ppc603e_fp_mul u_mul (
        .clk     (clk),
        .rst     (rst),
        .start   (mul_start),
        .a       (ma),
        .b       (mc),
        .busy    (mul_busy),
        .done    (mul_done),
        .product (mul_prod)
    );

    logic        div_start, div_busy, div_done;
    logic [55:0] div_quot;
    logic        div_rem_nz;
    ppc603e_fp_div u_div (
        .clk    (clk),
        .rst    (rst),
        .start  (div_start),
        .a      (cur_is_fres ? 53'h10_0000_0000_0000 : ma),
        .b      (mb),
        .busy   (div_busy),
        .done   (div_done),
        .quot   (div_quot),
        .rem_nz (div_rem_nz)
    );

    logic [11:0] rsq_frac;
    ppc603e_fp_rsqrte u_rsqrte (
        .exp_odd  (eb[0]),
        .frac_hi  (mb[51:47]),
        .est_frac (rsq_frac)
    );

    assign busy = (state != ST_IDLE);

    // Helper: pick highest-priority NaN payload (A, then B, then C) and quiet it.
    function automatic logic [63:0] pick_qnan(
        input logic an, input logic [63:0] ar,
        input logic bn, input logic [63:0] br,
        input logic cn, input logic [63:0] cr
    );
        if (an)      pick_qnan = ar | 64'h0008_0000_0000_0000;
        else if (bn) pick_qnan = br | 64'h0008_0000_0000_0000;
        else if (cn) pick_qnan = cr | 64'h0008_0000_0000_0000;
        else         pick_qnan = FP_DEFAULT_QNAN;
    endfunction

    // Helper: apply sticky exception bits, FX, FR, FI, FPRF, and recompute VX/FEX.
    function automatic logic [31:0] apply_fpscr(
        input logic [31:0] base_f,
        input logic [31:0] new_flags,
        input logic        fr_bit,
        input logic        fi_bit,
        input logic [63:0] res_bits,
        input logic        upd_fprf,
        input logic        upd_frfi
    );
        logic [31:0] f;
        logic [31:0] added;
        f     = base_f;
        added = new_flags & ~(base_f & FPSCR_STICKY_EXC);
        f     = f | new_flags;
        if (added != 32'd0)
            f[FPSCR_FX] = 1'b1;
        if (upd_frfi) begin
            f[FPSCR_FR] = fr_bit;
            f[FPSCR_FI] = fi_bit;
        end
        if (upd_fprf)
            f[16:12] = fp_classify_fprf(res_bits);
        apply_fpscr = fpscr_recompute(f);
    endfunction

    // Helper: right shift 112-bit value capturing sticky bit of discarded bits.
    function automatic logic [112:0] rshift112_sticky(
        input logic [111:0] v,
        input logic [13:0]  sh
    );
        logic [111:0] out;
        logic         stk;
        logic [111:0] mask;
        if (sh == 14'd0) begin
            out = v;
            stk = 1'b0;
        end else if (sh >= 14'd112) begin
            out = 112'd0;
            stk = |v;
        end else begin
            out  = v >> sh[6:0];
            mask = (112'd1 << sh[6:0]) - 112'd1;
            stk  = |(v & mask);
        end
        rshift112_sticky = {stk, out};
    endfunction

    // Emit completion task-like helper via combinational next signals in always_ff.
    // Note: keep all heavy operations in distinct states.
    logic [5:0]   pn_lz;
    logic [51:0]  pn_frac;

    // Select active operand fraction for prenormalization LZC (1 cycle).
    always_comb begin
        unique case (pn_step)
            2'd0:    pn_frac = ma[51:0];
            2'd1:    pn_frac = mb[51:0];
            default: pn_frac = mc[51:0];
        endcase
        pn_lz = lzc52(pn_frac);
    end

    // Combinational round & pack stage (runs in ST_ROUND only, from registered inputs).
    logic [63:0]  pack_res;
    logic [31:0]  pack_flags;
    logic         pack_fr, pack_fi;
    always_comb begin
        logic [1:0]         rn;
        logic               oe, ue;
        logic signed [13:0] emin, emax, adj;
        logic               inc;
        logic               lsb_bit;
        logic [53:0]        q_inc;
        logic [52:0]        sig_f;
        logic signed [13:0] exp_f;
        logic               inexact;
        logic               to_inf;
        logic [10:0]        b_exp;
        logic [51:0]        b_frac;
        logic [5:0]         slz;
        logic [51:0]        sfn;

        rn      = cur_fpscr[1:0];
        oe      = cur_fpscr[FPSCR_OE];
        ue      = cur_fpscr[FPSCR_UE];
        emin    = cur_single ? -14'sd126 : -14'sd1022;
        emax    = cur_single ?  14'sd127 :  14'sd1023;
        adj     = cur_single ?  14'sd192 :  14'sd1536;
        inexact = 1'b0;
        inc     = 1'b0;
        lsb_bit = 1'b0;
        q_inc   = 54'd0;
        sig_f   = 53'd0;
        exp_f   = 14'd0;
        to_inf  = 1'b0;
        b_exp   = 11'd0;
        b_frac  = 52'd0;
        slz     = 6'd0;
        sfn     = 52'd0;

        pack_flags = rnd_exc_in;
        pack_fr    = 1'b0;
        pack_fi    = 1'b0;
        pack_res   = FP_POS_ZERO;

        if (rnd_is_zero) begin
            pack_res = {rnd_zero_sign, 63'd0};
        end else begin
            inexact = rnd_g | rnd_r | rnd_s;
            lsb_bit = cur_single ? rnd_sig[29] : rnd_sig[0];
            inc     = 1'b0;
            unique case (rn)
                2'd0: inc = rnd_g && (rnd_r || rnd_s || lsb_bit); // RN
                2'd1: inc = 1'b0;                                 // RZ
                2'd2: inc = (!rnd_sign) && inexact;               // RP
                2'd3: inc = (rnd_sign)  && inexact;               // RM
            endcase
            if (inexact) begin
                pack_fi = 1'b1;
                pack_flags[FPSCR_XX] = 1'b1;
            end
            if (inc)
                pack_fr = 1'b1;

            q_inc = {1'b0, rnd_sig} + (inc ? (cur_single ? (54'd1 << 29) : 54'd1) : 54'd0);

            // Detect carry out of mantissa.
            if (rnd_exp < emin) begin
                // Subnormal path (rnd_sig has leading 1 below bit 52).
                if (q_inc[52]) begin
                    exp_f = emin;
                    sig_f = q_inc[52:0];
                end else begin
                    exp_f = emin - 14'sd1;
                    sig_f = q_inc[52:0];
                end
            end else begin
                if (q_inc[53]) begin
                    exp_f = rnd_exp + 14'sd1;
                    sig_f = q_inc[53:1];
                end else begin
                    exp_f = rnd_exp;
                    sig_f = q_inc[52:0];
                end
            end

            // Wait: single-precision subnormal rounding uses bit 29 as LSB!
            if (cur_single) begin
                // In ST_NORM, single-precision values are already aligned to
                // bit [52:29] (24-bit significand) with G/R/S from bits 28:0.
            end

            if (rnd_tiny_before && (inexact || ue))
                pack_flags[FPSCR_UX] = 1'b1;

            if (exp_f > emax) begin
                pack_flags[FPSCR_OX] = 1'b1;
                pack_flags[FPSCR_XX] = 1'b1;
                pack_fi = 1'b1;
                if (oe) begin
                    b_exp  = 11'(exp_f - adj + 14'sd1023);
                    b_frac = cur_single ? {sig_f[51:29], 29'd0} : sig_f[51:0];
                    pack_res = {rnd_sign, b_exp, b_frac};
                end else begin
                    to_inf = (rn == 2'd0) || (rn == 2'd2 && !rnd_sign) || (rn == 2'd3 && rnd_sign);
                    if (to_inf) begin
                        pack_fr  = 1'b1;
                        pack_res = {rnd_sign, 11'h7FF, 52'd0};
                    end else begin
                        pack_fr  = 1'b0;
                        b_exp    = 11'(emax + 14'sd1023);
                        b_frac   = cur_single ? {23'h7F_FFFF, 29'd0} : 52'hF_FFFF_FFFF_FFFF;
                        pack_res = {rnd_sign, b_exp, b_frac};
                    end
                end
            end else if (sig_f == 53'd0) begin
                pack_res = {rnd_sign, 63'd0};
            end else if (exp_f < emin) begin
                if (cur_single) begin
                    // Store subnormal single as normalized double.
                    slz    = lzc52(sig_f[51:0]);
                    sfn    = sig_f[51:0] << (slz + 6'd1);
                    b_exp  = 11'(14'sd1022 - 14'sd126 - {8'd0, slz});
                    b_frac = {sfn[51:29], 29'd0};
                    pack_res = {rnd_sign, b_exp, b_frac};
                end else begin
                    pack_res = {rnd_sign, 11'd0, sig_f[51:0]};
                end
            end else begin
                b_exp    = 11'(exp_f + 14'sd1023);
                b_frac   = cur_single ? {sig_f[51:29], 29'd0} : sig_f[51:0];
                pack_res = {rnd_sign, b_exp, b_frac};
            end
        end
    end

    // Main sequential FSM
    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            done       <= 1'b0;
            wr_fpr     <= 1'b0;
            fpr_res    <= 64'd0;
            wr_fpscr   <= 1'b0;
            fpscr_out  <= 32'd0;
            wr_crf     <= 1'b0;
            crf_out    <= 4'd0;
            fp_trap    <= 1'b0;
            mul_start  <= 1'b0;
            div_start  <= 1'b0;
            cur_op     <= FP_NONE;
            cur_fpscr  <= 32'd0;
            cur_fe     <= 2'b00;
            cur_single <= 1'b0;
            pn_step    <= 2'd0;
            rnd_exc_in <= 32'd0;
        end else begin
            done      <= 1'b0;
            wr_fpr    <= 1'b0;
            wr_fpscr  <= 1'b0;
            wr_crf    <= 1'b0;
            fp_trap   <= 1'b0;
            mul_start <= 1'b0;
            div_start <= 1'b0;

            unique case (state)
                ST_IDLE: begin
                    if (start) begin
                        logic        s_a, s_b, s_c;
                        logic [10:0] e_a, e_b, e_c;
                        logic [51:0] f_a, f_b, f_c;
                        logic        az, bz, cz, ai, bi, ci, an, bn, cn, asn, bsn, csn;
                        logic        has_a, has_b, has_c;
                        logic        is_s, is_fma, is_mul, is_div, is_add, is_sub, neg_all, is_fres, is_frsp;
                        logic        any_nan, any_snan;
                        logic [31:0] ef, nf;
                        logic [63:0] qn;

                        s_a = fra[63]; e_a = fra[62:52]; f_a = fra[51:0];
                        s_b = frb[63]; e_b = frb[62:52]; f_b = frb[51:0];
                        s_c = frc[63]; e_c = frc[62:52]; f_c = frc[51:0];

                        az = (e_a == 11'd0) && (f_a == 52'd0);
                        bz = (e_b == 11'd0) && (f_b == 52'd0);
                        cz = (e_c == 11'd0) && (f_c == 52'd0);
                        ai = (e_a == 11'h7FF) && (f_a == 52'd0);
                        bi = (e_b == 11'h7FF) && (f_b == 52'd0);
                        ci = (e_c == 11'h7FF) && (f_c == 52'd0);
                        an = (e_a == 11'h7FF) && (f_a != 52'd0);
                        bn = (e_b == 11'h7FF) && (f_b != 52'd0);
                        cn = (e_c == 11'h7FF) && (f_c != 52'd0);
                        asn = an && !f_a[51];
                        bsn = bn && !f_b[51];
                        csn = cn && !f_c[51];

                        cur_op    <= op;
                        cur_fpscr <= fpscr_in;
                        cur_fe    <= fe_mode;
                        a_raw <= fra; b_raw <= frb; c_raw <= frc;
                        sa <= s_a; sb <= s_b; sc <= s_c;
                        ea <= (e_a == 11'd0) ? -14'sd1022 : ({3'd0, e_a} - 14'sd1023);
                        eb <= (e_b == 11'd0) ? -14'sd1022 : ({3'd0, e_b} - 14'sd1023);
                        ec <= (e_c == 11'd0) ? -14'sd1022 : ({3'd0, e_c} - 14'sd1023);
                        ma <= {(e_a != 11'd0), f_a};
                        mb <= {(e_b != 11'd0), f_b};
                        mc <= {(e_c != 11'd0), f_c};
                        a_zero <= az; b_zero <= bz; c_zero <= cz;
                        a_inf  <= ai; b_inf  <= bi; c_inf  <= ci;
                        a_nan  <= an; b_nan  <= bn; c_nan  <= cn;
                        a_snan <= asn; b_snan <= bsn; c_snan <= csn;

                        is_s = (op == FP_ADDS || op == FP_SUBS || op == FP_MULS || op == FP_DIVS ||
                                op == FP_MADDS || op == FP_MSUBS || op == FP_NMADDS || op == FP_NMSUBS ||
                                op == FP_RES || op == FP_RSP);
                        is_fma = (op == FP_MADD || op == FP_MADDS || op == FP_MSUB || op == FP_MSUBS ||
                                  op == FP_NMADD || op == FP_NMADDS || op == FP_NMSUB || op == FP_NMSUBS);
                        is_mul = (op == FP_MUL || op == FP_MULS);
                        is_div = (op == FP_DIV || op == FP_DIVS || op == FP_RES);
                        is_add = (op == FP_ADD || op == FP_ADDS);
                        is_sub = (op == FP_SUB || op == FP_SUBS || op == FP_MSUB || op == FP_MSUBS ||
                                  op == FP_NMSUB || op == FP_NMSUBS);
                        neg_all = (op == FP_NMADD || op == FP_NMADDS || op == FP_NMSUB || op == FP_NMSUBS);
                        is_fres = (op == FP_RES);
                        is_frsp = (op == FP_RSP);

                        has_a = is_add || (op == FP_SUB || op == FP_SUBS) || is_mul || is_fma ||
                                (op == FP_DIV || op == FP_DIVS);
                        has_b = is_add || (op == FP_SUB || op == FP_SUBS) || is_fma || is_div || is_frsp ||
                                (op == FP_CTIW || op == FP_CTIWZ || op == FP_RSQRTE);
                        has_c = is_mul || is_fma;

                        cur_single  <= is_s;
                        cur_has_a   <= has_a;
                        cur_has_b   <= has_b;
                        cur_has_c   <= has_c;
                        cur_is_fma  <= is_fma;
                        cur_is_mul  <= is_mul;
                        cur_is_div  <= is_div;
                        cur_is_add  <= is_add || (op == FP_SUB || op == FP_SUBS);
                        cur_is_sub  <= is_sub;
                        cur_neg_all <= neg_all;
                        cur_is_fres <= is_fres;
                        cur_is_frsp <= is_frsp;
                        rnd_exc_in  <= 32'd0;

                        // Fast 1-cycle instructions.
                        unique case (op)
                            FP_MR: begin
                                wr_fpr <= 1'b1; fpr_res <= frb; done <= 1'b1;
                            end
                            FP_NEG: begin
                                wr_fpr <= 1'b1; fpr_res <= {~frb[63], frb[62:0]}; done <= 1'b1;
                            end
                            FP_ABS: begin
                                wr_fpr <= 1'b1; fpr_res <= {1'b0, frb[62:0]}; done <= 1'b1;
                            end
                            FP_NABS: begin
                                wr_fpr <= 1'b1; fpr_res <= {1'b1, frb[62:0]}; done <= 1'b1;
                            end
                            FP_SEL: begin
                                // >= 0.0 (including -0.0) -> frC; < 0.0 or NaN -> frB
                                wr_fpr <= 1'b1;
                                fpr_res <= (!an && (!s_a || az)) ? frc : frb;
                                done <= 1'b1;
                            end
                            FP_MFFS: begin
                                wr_fpr  <= 1'b1;
                                fpr_res <= {32'd0, fpscr_in};
                                done    <= 1'b1;
                            end
                            FP_MTFSF: begin
                                nf = fpscr_in;
                                for (int k = 0; k < 8; k = k + 1) begin
                                    if (fm[7 - k])
                                        nf[31 - 4*k -: 4] = frb[31 - 4*k -: 4];
                                end
                                nf = fpscr_recompute(nf);
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                done      <= 1'b1;
                            end
                            FP_MTFSFI: begin
                                nf = fpscr_in;
                                nf[31 - 4*int'(crb_d[4:2]) -: 4] = imm4;
                                nf = fpscr_recompute(nf);
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                done      <= 1'b1;
                            end
                            FP_MTFSB0: begin
                                nf = fpscr_in;
                                if (crb_d != 5'd1 && crb_d != 5'd2 && crb_d != 5'd20)
                                    nf[31 - int'(crb_d)] = 1'b0;
                                nf = fpscr_recompute(nf);
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                done      <= 1'b1;
                            end
                            FP_MTFSB1: begin
                                nf = fpscr_in;
                                if (crb_d != 5'd1 && crb_d != 5'd2 && crb_d != 5'd20) begin
                                    nf[31 - int'(crb_d)] = 1'b1;
                                    // MPCFPE32B §8-135: setting an exception bit sets FX if 0->1.
                                    if (((32'd1 << (31 - int'(crb_d))) & FPSCR_STICKY_EXC) != 32'd0 &&
                                        !fpscr_in[31 - int'(crb_d)])
                                        nf[FPSCR_FX] = 1'b1;
                                end
                                nf = fpscr_recompute(nf);
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                done      <= 1'b1;
                            end
                            FP_MCRFS: begin
                                logic [3:0] nib;
                                nib = fpscr_in[31 - 4*int'(crf_s) -: 4];
                                nf  = fpscr_in;
                                // Clear sticky exception bits in the selected nibble.
                                unique case (crf_s)
                                    3'd0: nf[31:28] = nib & 4'b0110; // keep FEX, VX (recomputed)
                                    3'd1: nf[27:24] = 4'b0000;
                                    3'd2: nf[23:20] = 4'b0000;
                                    3'd3: nf[19:16] = nib & 4'b0111; // clear VXVC only
                                    3'd4: nf[15:12] = nib;
                                    3'd5: nf[11:8]  = 4'b0000;       // clear VXSOFT/SQRT/CVI
                                    default: ;
                                endcase
                                nf = fpscr_recompute(nf);
                                wr_crf    <= 1'b1;
                                crf_out   <= nib;
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                done      <= 1'b1;
                            end
                            FP_CMPU, FP_CMPO: begin
                                logic [3:0] cc;
                                logic       lt, gt, eq;
                                logic       ve_ze_trap;
                                ef = 32'd0;
                                if (an || bn) begin
                                    cc = 4'b0001; // unordered
                                    if (asn || bsn)
                                        ef[FPSCR_VXSNAN] = 1'b1;
                                    if (op == FP_CMPO && (!(asn || bsn) || !fpscr_in[FPSCR_VE]))
                                        ef[FPSCR_VXVC] = 1'b1;
                                end else if (az && bz) begin
                                    cc = 4'b0010;
                                end else if (s_a != s_b) begin
                                    cc = s_a ? 4'b1000 : 4'b0100;
                                end else begin
                                    eq = (e_a == e_b) && (f_a == f_b);
                                    lt = ({e_a, f_a} < {e_b, f_b});
                                    gt = !eq && !lt;
                                    if (eq) cc = 4'b0010;
                                    else    cc = (s_a ? gt : lt) ? 4'b1000 : 4'b0100;
                                end
                                nf = apply_fpscr(fpscr_in, ef, 1'b0, 1'b0, 64'd0, 1'b0, 1'b0);
                                ve_ze_trap = (|fe_mode) &&
                                             ((|(ef & FPSCR_VX_MASK) && fpscr_in[FPSCR_VE]));
                                if (ve_ze_trap) begin
                                    nf[FPSCR_FR] = 1'b0;
                                    nf[FPSCR_FI] = 1'b0;
                                end else begin
                                    nf[16:12] = {1'b0, cc};
                                end
                                wr_crf    <= !ve_ze_trap;
                                crf_out   <= cc;
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                done      <= 1'b1;
                            end
                            default: begin
                                // Arithmetic / convert / estimate path: check NaN / SNaN first.
                                any_snan = (has_a && asn) || (has_b && bsn) || (has_c && csn);
                                any_nan  = (has_a && an)  || (has_b && bn)  || (has_c && cn);
                                ef = any_snan ? (32'd1 << FPSCR_VXSNAN) : 32'd0;
                                if (any_nan) begin
                                    logic ve_trap;
                                    if (op == FP_CTIW || op == FP_CTIWZ) begin
                                        ef[FPSCR_VXCVI] = 1'b1;
                                        ve_trap = (|fe_mode) && fpscr_in[FPSCR_VE];
                                        nf = apply_fpscr(fpscr_in, ef, 1'b0, 1'b0, 64'd0, 1'b0, 1'b1);
                                        wr_fpr    <= !ve_trap;
                                        fpr_res   <= 64'h0000_0000_8000_0000;
                                        wr_fpscr  <= 1'b1;
                                        fpscr_out <= nf;
                                        fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                        done      <= 1'b1;
                                    end else begin
                                        qn = pick_qnan(has_a && an, fra, has_b && bn, frb, has_c && cn, frc);
                                        ve_trap = (|fe_mode) && (|(ef & FPSCR_VX_MASK)) && fpscr_in[FPSCR_VE];
                                        nf = apply_fpscr(fpscr_in, ef, 1'b0, 1'b0, qn, !ve_trap, 1'b1);
                                        wr_fpr    <= !ve_trap;
                                        fpr_res   <= qn;
                                        wr_fpscr  <= 1'b1;
                                        fpscr_out <= nf;
                                        fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                        done      <= 1'b1;
                                    end
                                end else begin
                                    // Special cases (inf / zero / negative sqrt).
                                    logic done_special;
                                    logic [63:0] sres;
                                    logic s_upd_fprf;
                                    done_special = 1'b0;
                                    sres         = FP_POS_ZERO;
                                    s_upd_fprf   = 1'b1;

                                    if (op == FP_RSQRTE) begin
                                        if (bz) begin
                                            ef[FPSCR_ZX] = 1'b1;
                                            sres = {s_b, 11'h7FF, 52'd0};
                                            done_special = 1'b1;
                                        end else if (s_b) begin
                                            ef[FPSCR_VXSQRT] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                            done_special = 1'b1;
                                        end else if (bi) begin
                                            sres = FP_POS_ZERO;
                                            done_special = 1'b1;
                                        end
                                    end else if (op == FP_CTIW || op == FP_CTIWZ) begin
                                        s_upd_fprf = 1'b0;
                                        if (bi) begin
                                            ef[FPSCR_VXCVI] = 1'b1;
                                            sres = s_b ? 64'h0000_0000_8000_0000 : 64'h0000_0000_7FFF_FFFF;
                                            done_special = 1'b1;
                                        end else if (bz) begin
                                            sres = 64'd0;
                                            done_special = 1'b1;
                                        end
                                    end else if (is_frsp) begin
                                        if (bi || bz) begin
                                            sres = frb;
                                            done_special = 1'b1;
                                        end
                                    end else if (is_add || (op == FP_SUB || op == FP_SUBS)) begin
                                        logic s_be;
                                        s_be = s_b ^ is_sub;
                                        if (ai && bi) begin
                                            if (s_a != s_be) begin
                                                ef[FPSCR_VXISI] = 1'b1;
                                                sres = FP_DEFAULT_QNAN;
                                            end else sres = fra;
                                            done_special = 1'b1;
                                        end else if (ai) begin
                                            sres = fra; done_special = 1'b1;
                                        end else if (bi) begin
                                            sres = {s_be, frb[62:0]}; done_special = 1'b1;
                                        end else if (az && bz) begin
                                            sres = {(s_a == s_be) ? s_a : (fpscr_in[1:0] == 2'd3), 63'd0};
                                            done_special = 1'b1;
                                        end
                                    end else if (is_mul) begin
                                        logic zs;
                                        zs = s_a ^ s_c;
                                        if ((ai && cz) || (az && ci)) begin
                                            ef[FPSCR_VXIMZ] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                        end else if (ai || ci) sres = {zs, 11'h7FF, 52'd0};
                                        else if (az || cz)     sres = {zs, 63'd0};
                                        if (ai || ci || az || cz) done_special = 1'b1;
                                    end else if (is_div) begin
                                        logic da_z, da_i, da_s, zs;
                                        da_z = is_fres ? 1'b0 : az;
                                        da_i = is_fres ? 1'b0 : ai;
                                        da_s = is_fres ? 1'b0 : s_a;
                                        zs   = da_s ^ s_b;
                                        if (da_z && bz) begin
                                            ef[FPSCR_VXZDZ] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                            done_special = 1'b1;
                                        end else if (da_i && bi) begin
                                            ef[FPSCR_VXIDI] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                            done_special = 1'b1;
                                        end else if (bz) begin
                                            ef[FPSCR_ZX] = 1'b1;
                                            sres = {zs, 11'h7FF, 52'd0};
                                            done_special = 1'b1;
                                        end else if (bi || da_z) begin
                                            sres = {zs, 63'd0};
                                            done_special = 1'b1;
                                        end else if (da_i) begin
                                            sres = {zs, 11'h7FF, 52'd0};
                                            done_special = 1'b1;
                                        end
                                    end else if (is_fma) begin
                                        logic pi, pz, ps, bs;
                                        pi = ai || ci;
                                        pz = az || cz;
                                        ps = s_a ^ s_c;
                                        bs = s_b ^ is_sub;
                                        if ((ai && cz) || (az && ci)) begin
                                            ef[FPSCR_VXIMZ] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                            done_special = 1'b1;
                                        end else if (pi && bi && (ps != bs)) begin
                                            ef[FPSCR_VXISI] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                            done_special = 1'b1;
                                        end else if (pi) begin
                                            sres = {ps ^ neg_all, 11'h7FF, 52'd0};
                                            done_special = 1'b1;
                                        end else if (bi) begin
                                            sres = {bs ^ neg_all, 11'h7FF, 52'd0};
                                            done_special = 1'b1;
                                        end else if (pz && bz) begin
                                            logic rs;
                                            rs = (ps == bs) ? ps : (fpscr_in[1:0] == 2'd3);
                                            sres = {rs ^ neg_all, 63'd0};
                                            done_special = 1'b1;
                                        end
                                    end

                                    if (done_special) begin
                                        logic vz_trap;
                                        vz_trap = (|fe_mode) &&
                                                  (((ef & FPSCR_VX_MASK) != 32'd0 && fpscr_in[FPSCR_VE]) ||
                                                   (ef[FPSCR_ZX] && fpscr_in[FPSCR_ZE]));
                                        nf = apply_fpscr(fpscr_in, ef, 1'b0, 1'b0, sres, s_upd_fprf && !vz_trap, 1'b1);
                                        wr_fpr    <= !vz_trap;
                                        fpr_res   <= sres;
                                        wr_fpscr  <= 1'b1;
                                        fpscr_out <= nf;
                                        fp_trap   <= (|fe_mode) && nf[FPSCR_FEX];
                                        done      <= 1'b1;
                                    end else begin
                                        // Proceed to prenormalization (handles denormals cleanly).
                                        pn_step <= 2'd0;
                                        state   <= ST_PRENORM;
                                    end
                                end
                            end
                        endcase
                    end
                end

                ST_PRENORM: begin
                    // One operand per cycle: normalize denormal if needed.
                    unique case (pn_step)
                        2'd0: begin
                            if (cur_has_a && !a_zero && !ma[52]) begin
                                ma <= {1'b1, ma[51:0] << (pn_lz + 6'd1)};
                                ea <= ea - {8'd0, pn_lz} - 14'sd1;
                            end
                            pn_step <= 2'd1;
                        end
                        2'd1: begin
                            if (cur_has_b && !b_zero && !mb[52]) begin
                                mb <= {1'b1, mb[51:0] << (pn_lz + 6'd1)};
                                eb <= eb - {8'd0, pn_lz} - 14'sd1;
                            end
                            pn_step <= 2'd2;
                        end
                        default: begin
                            logic [52:0] mc_n;
                            logic signed [13:0] ec_n;
                            mc_n = mc;
                            ec_n = ec;
                            if (cur_has_c && !c_zero && !mc[52]) begin
                                mc_n = {1'b1, mc[51:0] << (pn_lz + 6'd1)};
                                ec_n = ec - {8'd0, pn_lz} - 14'sd1;
                            end
                            mc <= mc_n;
                            ec <= ec_n;

                            // Dispatch into execution unit.
                            if (cur_op == FP_RSQRTE) begin
                                logic signed [13:0] re;
                                logic [63:0] res_q;
                                logic [31:0] nf;
                                re    = 14'sd1022 - (eb >>> 1);
                                res_q = {1'b0, re[10:0], rsq_frac, 40'd0};
                                nf    = apply_fpscr(cur_fpscr, 32'd0, 1'b0, 1'b0, res_q, 1'b1, 1'b1);
                                wr_fpr    <= 1'b1;
                                fpr_res   <= res_q;
                                wr_fpscr  <= 1'b1;
                                fpscr_out <= nf;
                                fp_trap   <= (|cur_fe) && nf[FPSCR_FEX];
                                done      <= 1'b1;
                                state     <= ST_IDLE;
                            end else if (cur_op == FP_CTIW || cur_op == FP_CTIWZ) begin
                                state <= ST_CTIW;
                            end else if (cur_is_frsp) begin
                                sum_sign   <= sb;
                                sum_exp    <= eb;
                                sum_mag    <= {2'b00, mb, 57'd0};
                                sum_sticky <= 1'b0;
                                state      <= ST_LZC;
                            end else if (cur_is_div) begin
                                div_start <= 1'b1;
                                state     <= ST_DIV_WAIT;
                            end else if (cur_is_mul || cur_is_fma) begin
                                mul_start <= 1'b1;
                                state     <= ST_MUL_WAIT;
                            end else begin
                                // fadd / fsub
                                p_sign   <= sa;
                                p_exp    <= ea;
                                p_mag    <= {ma, 57'd0};
                                p_sticky <= 1'b0;
                                y_sign   <= sb ^ cur_is_sub;
                                y_exp    <= eb;
                                y_mag    <= b_zero ? 110'd0 : {mb, 57'd0};
                                y_sticky <= 1'b0;
                                state    <= ST_ALIGN;
                            end
                        end
                    endcase
                end

                ST_MUL_WAIT: begin
                    if (mul_done) begin
                        logic ps;
                        logic signed [13:0] pe;
                        logic [109:0] pm;
                        ps = sa ^ sc;
                        if (mul_prod[105]) begin
                            pe = ea + ec + 14'sd1;
                            pm = {mul_prod[105:0], 4'd0};
                        end else begin
                            pe = ea + ec;
                            pm = {mul_prod[104:0], 5'd0};
                        end
                        if (cur_is_mul) begin
                            sum_sign   <= ps;
                            sum_exp    <= pe;
                            sum_mag    <= {2'b00, pm};
                            sum_sticky <= 1'b0;
                            state      <= ST_LZC;
                        end else begin
                            // FMA: align product with frB (handle zero product / zero frB).
                            p_sign   <= ps ^ cur_neg_all;
                            p_exp    <= (a_zero || c_zero) ? -14'sd4096 : pe;
                            p_mag    <= (a_zero || c_zero) ? 110'd0 : pm;
                            p_sticky <= 1'b0;
                            y_sign   <= sb ^ cur_is_sub ^ cur_neg_all;
                            y_exp    <= b_zero ? -14'sd4096 : eb;
                            y_mag    <= b_zero ? 110'd0 : {mb, 57'd0};
                            y_sticky <= 1'b0;
                            state    <= ST_ALIGN;
                        end
                    end
                end

                ST_DIV_WAIT: begin
                    if (div_done) begin
                        logic ds;
                        logic signed [13:0] de;
                        logic [109:0] dm;
                        ds = (cur_is_fres ? 1'b0 : sa) ^ sb;
                        de = (cur_is_fres ? 14'sd0 : ea) - eb;
                        if (div_quot[55]) begin
                            dm = {div_quot[55:0], 54'd0};
                        end else begin
                            dm = {div_quot[54:0], 55'd0};
                            de = de - 14'sd1;
                        end
                        sum_sign   <= ds;
                        sum_exp    <= de;
                        sum_mag    <= {2'b00, dm};
                        sum_sticky <= div_rem_nz;
                        state      <= ST_LZC;
                    end
                end

                ST_ALIGN: begin
                    // Order operands so al_hi has >= magnitude order (by exponent).
                    logic               hi_s, lo_s;
                    logic signed [13:0] hi_e, diff;
                    logic [111:0]       hi_m, lo_m;
                    logic [112:0]       al_sh;
                    if (p_mag == 110'd0) begin
                        hi_s = y_sign; hi_e = y_exp; hi_m = {2'b00, y_mag};
                        lo_s = p_sign; lo_m = 112'd0; diff = 14'd0;
                    end else if (y_mag == 110'd0) begin
                        hi_s = p_sign; hi_e = p_exp; hi_m = {2'b00, p_mag};
                        lo_s = y_sign; lo_m = 112'd0; diff = 14'd0;
                    end else if (p_exp >= y_exp) begin
                        hi_s = p_sign; hi_e = p_exp; hi_m = {2'b00, p_mag};
                        lo_s = y_sign; lo_m = {2'b00, y_mag}; diff = p_exp - y_exp;
                    end else begin
                        hi_s = y_sign; hi_e = y_exp; hi_m = {2'b00, y_mag};
                        lo_s = p_sign; lo_m = {2'b00, p_mag}; diff = y_exp - p_exp;
                    end
                    al_sh = rshift112_sticky(lo_m, diff);
                    al_hi_sign <= hi_s;
                    al_lo_sign <= lo_s;
                    al_exp     <= hi_e;
                    al_hi_mag  <= hi_m;
                    al_lo_mag  <= al_sh[111:0];
                    al_sticky  <= al_sh[112];
                    al_sub     <= (hi_s != lo_s);
                    state      <= ST_ADD;
                end

                ST_ADD: begin
                    logic [111:0] res_m;
                    logic         res_s;
                    logic         res_stk;
                    if (!al_sub) begin
                        res_m   = al_hi_mag + al_lo_mag;
                        res_s   = al_hi_sign;
                        res_stk = al_sticky;
                    end else begin
                        if (al_hi_mag > al_lo_mag) begin
                            // Subtracting a nonzero sticky bit borrows 1 LSB from magnitude.
                            res_m   = al_hi_mag - al_lo_mag - (al_sticky ? 112'd1 : 112'd0);
                            res_s   = al_hi_sign;
                            res_stk = al_sticky;
                        end else if (al_hi_mag < al_lo_mag) begin
                            res_m   = al_lo_mag - al_hi_mag;
                            res_s   = al_lo_sign;
                            res_stk = al_sticky;
                        end else if (al_sticky) begin
                            res_m   = 112'd0;
                            res_s   = al_lo_sign;
                            res_stk = 1'b1;
                        end else begin
                            res_m   = 112'd0;
                            res_s   = (cur_fpscr[1:0] == 2'd3); // RM gives -0
                            res_stk = 1'b0;
                        end
                    end
                    sum_sign   <= res_s;
                    sum_exp    <= al_exp;
                    sum_mag    <= res_m;
                    sum_sticky <= res_stk;
                    state      <= ST_LZC;
                end

                ST_LZC: begin
                    norm_lzc <= lzc112(sum_mag);
                    state    <= ST_NORM;
                end

                ST_NORM: begin
                    logic signed [13:0] emin, e_n, den_sh;
                    logic [111:0]       m_n;
                    logic               tiny;
                    logic [112:0]       sh_l, den_l;
                    emin = cur_single ? -14'sd126 : -14'sd1022;
                    if (sum_mag == 112'd0 && !sum_sticky) begin
                        rnd_is_zero     <= 1'b1;
                        rnd_zero_sign   <= sum_sign;
                        rnd_tiny_before <= 1'b0;
                        rnd_sign        <= sum_sign;
                        rnd_exp         <= 14'd0;
                        rnd_sig         <= 53'd0;
                        rnd_g <= 1'b0; rnd_r <= 1'b0; rnd_s <= 1'b0;
                    end else begin
                        rnd_is_zero <= 1'b0;
                        // Normalize so leading 1 sits at bit 109 (since sum_exp corresponds to bit 109).
                        if (norm_lzc < 7'd2) begin
                            // Right shift by (2 - norm_lzc)
                            sh_l   = rshift112_sticky(sum_mag, 14'd2 - {7'd0, norm_lzc});
                            m_n    = sh_l[111:0];
                            e_n    = sum_exp + (14'sd2 - {7'd0, norm_lzc});
                            tiny   = (e_n < emin);
                            den_sh = sh_l[112] ? 14'd1 : 14'd0; // reuse as extra sticky flag
                        end else begin
                            m_n    = sum_mag << (norm_lzc - 7'd2);
                            e_n    = sum_exp - ({7'd0, norm_lzc} - 14'sd2);
                            tiny   = (e_n < emin);
                            den_sh = 14'd0;
                        end
                        rnd_sign        <= sum_sign;
                        rnd_tiny_before <= tiny;

                        // If tiny and UE=0, denormalize to emin right here.
                        if (tiny && !cur_fpscr[FPSCR_UE]) begin
                            den_l   = rshift112_sticky(m_n, emin - e_n);
                            m_n     = den_l[111:0];
                            e_n     = emin - 14'sd1;
                            den_sh  = (den_sh != 14'd0 || den_l[112]) ? 14'd1 : 14'd0;
                        end else if (tiny && cur_fpscr[FPSCR_UE]) begin
                            // Underflow trap enabled: adjust exponent up by 1536 (d) or 192 (s).
                            e_n = e_n + (cur_single ? 14'sd192 : 14'sd1536);
                        end

                        rnd_exp <= e_n;
                        if (cur_single) begin
                            // Bit 109 is MSB of 24-bit significand -> [109:86] maps to rnd_sig[52:29].
                            rnd_sig <= {m_n[109:86], 29'd0};
                            rnd_g   <= m_n[85];
                            rnd_r   <= m_n[84];
                            rnd_s   <= (|m_n[83:0]) || sum_sticky || (den_sh != 14'd0);
                        end else begin
                            // Bit 109 is MSB of 53-bit significand -> [109:57].
                            rnd_sig <= m_n[109:57];
                            rnd_g   <= m_n[56];
                            rnd_r   <= m_n[55];
                            rnd_s   <= (|m_n[54:0]) || sum_sticky || (den_sh != 14'd0);
                        end
                    end
                    state <= ST_ROUND;
                end

                ST_ROUND: begin
                    logic [31:0] nf;
                    nf = apply_fpscr(cur_fpscr, pack_flags, pack_fr, pack_fi, pack_res, 1'b1, 1'b1);
                    wr_fpr    <= 1'b1;
                    fpr_res   <= pack_res;
                    wr_fpscr  <= 1'b1;
                    fpscr_out <= nf;
                    fp_trap   <= (|cur_fe) && nf[FPSCR_FEX];
                    done      <= 1'b1;
                    state     <= ST_IDLE;
                end

                ST_CTIW: begin
                    logic [1:0]         rm;
                    logic [63:0]        shifted;
                    logic               g, r, s, inexact, inc;
                    logic [32:0]        mag;
                    logic signed [33:0] sval;
                    logic [31:0]        ef, nf;
                    logic [31:0]        ires;
                    rm = (cur_op == FP_CTIWZ) ? 2'd1 : cur_fpscr[1:0];
                    ef = 32'd0;
                    if (eb > 14'sd31) begin
                        ef[FPSCR_VXCVI] = 1'b1;
                        ires    = sb ? 32'h8000_0000 : 32'h7FFF_FFFF;
                        inc     = 1'b0;
                        inexact = 1'b0;
                    end else if (eb < -14'sd1) begin
                        // |x| < 0.5
                        inexact = 1'b1;
                        ef[FPSCR_XX] = 1'b1;
                        inc     = (rm == 2'd2 && !sb) || (rm == 2'd3 && sb);
                        ires    = inc ? (sb ? 32'hFFFF_FFFF : 32'd1) : 32'd0;
                    end else begin
                        // Align bit 52 (value 2^0) to shifted[32] when eb=32... shift right by (52 - eb).
                        logic [5:0] rsh;
                        logic [52:0] mask;
                        rsh     = 6'(14'sd52 - eb);
                        shifted = {11'd0, mb} >> rsh;
                        g       = (rsh != 6'd0) ? mb[rsh - 6'd1] : 1'b0;
                        r       = (rsh >= 6'd2) ? mb[rsh - 6'd2] : 1'b0;
                        mask    = (rsh >= 6'd3) ? ((53'd1 << (rsh - 6'd2)) - 53'd1) : 53'd0;
                        s       = |(mb & mask);
                        inexact = g | r | s;
                        unique case (rm)
                            2'd0: inc = g && (r || s || shifted[0]);
                            2'd1: inc = 1'b0;
                            2'd2: inc = !sb && inexact;
                            2'd3: inc = sb && inexact;
                        endcase
                        mag  = {1'b0, shifted[31:0]} + (inc ? 33'd1 : 33'd0);
                        sval = sb ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
                        if (sval > 34'sh0_7FFF_FFFF) begin
                            ef[FPSCR_VXCVI] = 1'b1;
                            ires = 32'h7FFF_FFFF;
                            inc  = 1'b0;
                            inexact = 1'b0;
                        end else if (sval < -34'sh0_8000_0000) begin
                            ef[FPSCR_VXCVI] = 1'b1;
                            ires = 32'h8000_0000;
                            inc  = 1'b0;
                            inexact = 1'b0;
                        end else begin
                            ires = sval[31:0];
                            if (inexact) ef[FPSCR_XX] = 1'b1;
                        end
                    end
                    nf = apply_fpscr(cur_fpscr, ef, inc, inexact, 64'd0, 1'b0, 1'b1);
                    begin
                        logic ve_trap;
                        ve_trap = (|cur_fe) && ef[FPSCR_VXCVI] && cur_fpscr[FPSCR_VE];
                        wr_fpr    <= !ve_trap;
                        fpr_res   <= {32'd0, ires};
                        wr_fpscr  <= 1'b1;
                        fpscr_out <= nf;
                        fp_trap   <= (|cur_fe) && nf[FPSCR_FEX];
                        done      <= 1'b1;
                        state     <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
