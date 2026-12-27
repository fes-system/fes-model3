// SPDX-License-Identifier: GPL-3.0-or-later
// Area-folded, sequenced IEEE 754 FP64 FPU for the PowerPC 603e core.
//
// Datapath sharing for Agilex 5 area:
//   - Four parallel 27-bit partial products (ppc603e_fp_mul, 3 cycles)
//   - Single two-bit restoring divider (ppc603e_fp_div, shared by fdiv/fdivs/fres)
//   - Multi-cycle {16, 4, 1} shifter operating only on acc_a (shared by
//     alignment, ST_NORM, ST_DENORM, ST_CTIW, and single-subnormal repack)
//   - Two 112-bit accumulators (acc_a, acc_b) reused across all pipeline stages
//   - Single 113-bit adder/subtractor in ST_ADD (operands ordered hi >= lo during operand selection)
//   - Single apply_fpscr / fp_classify_fprf call in ST_FINISH
// Exact 112-bit fused multiply-add, full denormal handling, all 4 IEEE rounding
// modes, VE/OE/UE/ZE/XE enabled trap semantics, and MPCFPE32B FPSCR/FPRF rules.

module ppc603e_fpu
    import ppc603e_fp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    input  logic        start,
    input  logic        hold_result,
    input  fp_op_t      op,
    input  logic [63:0] fra,
    input  logic [63:0] frb,
    input  logic [63:0] frc,
    input  logic [31:0] fpscr_in,
    input  logic [7:0]  fm,
    input  logic [3:0]  imm4,
    input  logic [4:0]  crb_d,
    input  logic [2:0]  crf_s,
    input  logic [1:0]  fe_mode,

    output logic        busy,
    output logic        done,
    output logic        wr_fpr,
    output logic [63:0] fpr_res,
    output logic        wr_fpscr,
    output logic [31:0] fpscr_out,
    output logic        wr_crf,
    output logic [3:0]  crf_out,
    output logic        fp_trap
);

    typedef enum logic [3:0] {
        ST_IDLE        = 4'd0,
        ST_PRENORM     = 4'd1,
        ST_MUL_WAIT    = 4'd2,
        ST_DIV_WAIT    = 4'd3,
        ST_SHIFT_R     = 4'd5,
        ST_ADD         = 4'd6,
        ST_NORM        = 4'd7,
        ST_DENORM_DONE = 4'd8,
        ST_ROUND       = 4'd9,
        ST_PACK_SN     = 4'd10,
        ST_CTIW_DONE   = 4'd11,
        ST_FINISH      = 4'd12
    } state_t;

    state_t      state, sh_ret;
    fp_op_t      cur_op;
    logic [31:0] cur_fpscr;
    logic [1:0]  cur_fe;
    logic        cur_single;
    logic        cur_has_a, cur_has_b, cur_has_c;
    logic        cur_is_fma, cur_is_mul, cur_is_div, cur_is_sub, cur_neg_all;
    logic        cur_is_fres, cur_is_frsp;

    // Unpacked operands
    logic               sa, sb, sc;
    logic signed [13:0] ea, eb, ec;
    logic [52:0]        ma, mb, mc;
    logic               a_zero, b_zero, c_zero;
    logic [1:0]         pn_step;

    // Shared 112-bit accumulators (reused across align/add/norm/denorm/round/ctiw/pack_sn)
    logic               sign_a, sign_b;
    logic signed [13:0] exp_a, exp_b;
    logic [111:0]       acc_a, acc_b;
    logic               acc_sticky;
    logic               al_sub;
    logic [13:0]        sh_rem;

    // Round staging (sign=sign_a, exp=exp_a, sig derived from acc_a[109:57])
    logic               rnd_is_zero, rnd_zero_sign, rnd_tiny_before;
    logic               rnd_g, rnd_r, rnd_s;

    // Finish staging (single apply_fpscr / FPRF classifier)
    logic [63:0] fin_res;
    logic [31:0] fin_flags;
    logic        fin_fr, fin_fi, fin_upd_frfi, fin_upd_fprf;
    logic        fin_wr_fpr, fin_wr_crf, fin_is_cmp, fin_vz_trap;
    logic [3:0]  fin_crf_val;
    logic fin_move, fin_control;

    // Sub-unit interfaces
    // The multiplier is a fixed three-stage pipeline. Capture
    // normal operands on the issue edge and use the registered
    // significands when a subnormal goes through ST_PRENORM.
    logic [1:0] mul_wait;
    always_ff @(posedge clk) begin
        if (state != ST_MUL_WAIT) mul_wait <= 2'd2;
        else mul_wait <= mul_wait - 2'd1;
    end
    logic [105:0] full_product;
    logic [53:0] upper;
    wire short_product = (ma[25:0] == 0) && (mc[25:0] == 0);
    wire [105:0] mul_prod = short_product ? {upper, 52'd0} : full_product;
    ppc603e_fp_mul u_mul (
        .clk     (clk),
        .a       (!busy ? {|fra[62:52], fra[51:0]} : ma),
        .b       (!busy ? {|frc[62:52], frc[51:0]} : mc),
        .upper   (upper),
        .product (full_product)
    );

    logic        div_start, div_busy, div_done;
    logic [55:0] div_quot;
    logic        div_rem_nz;
    ppc603e_fp_div u_div (
        .clk    (clk),
        .rst    (rst),
        .start  (div_start),
        .single_prec(cur_single),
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

    assign busy = state != ST_IDLE && !done;

    // Helpers
    function automatic logic [63:0] pick_qnan(
        input logic        an, input logic [63:0] av,
        input logic        bn, input logic [63:0] bv,
        input logic        cn, input logic [63:0] cv
    );
        if (an)      pick_qnan = {av[63:52], 1'b1, av[50:0]};
        else if (bn) pick_qnan = {bv[63:52], 1'b1, bv[50:0]};
        else if (cn) pick_qnan = {cv[63:52], 1'b1, cv[50:0]};
        else         pick_qnan = FP_DEFAULT_QNAN;
    endfunction

    function automatic logic [31:0] apply_fpscr(
        input logic [31:0] f_in,
        input logic [31:0] exc_flags,
        input logic        fr_bit,
        input logic        fi_bit,
        input logic [63:0] res_bits,
        input logic        upd_fprf,
        input logic        upd_frfi
    );
        logic [31:0] f;
        logic [31:0] added;
        f     = f_in;
        added = exc_flags & ~f_in & FPSCR_STICKY_EXC;
        f     = f | (exc_flags & FPSCR_STICKY_EXC);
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

    logic signed [13:0] norm_emin;
    assign norm_emin = cur_single ? -14'sd126 : -14'sd1022;

    // Combinational round & pack stage (runs in ST_ROUND only, from acc_a/exp_a/sign_a).
    logic [63:0] pack_res;
    logic [31:0] pack_flags;
    logic        pack_fr, pack_fi;
    logic        pack_need_sn;
    logic [51:0] pack_sn_frac;
    always_comb begin
        logic [1:0]         rn;
        logic               oe, ue;
        logic signed [13:0] emin, emax, adj;
        logic               inc, lsb_bit, inexact, to_inf;
        logic [52:0]        rnd_sig;
        logic [53:0]        q_inc;
        logic [52:0]        sig_f;
        logic signed [13:0] exp_f;
        logic [10:0]        b_exp;
        logic [51:0]        b_frac;

        rn      = cur_fpscr[1:0];
        oe      = cur_fpscr[FPSCR_OE];
        ue      = cur_fpscr[FPSCR_UE];
        emin    = norm_emin;
        emax    = cur_single ?  14'sd127 :  14'sd1023;
        adj     = cur_single ?  14'sd192 :  14'sd1536;
        rnd_sig = cur_single ? {acc_a[109:86], 29'd0} : acc_a[109:57];
        inexact = 1'b0;
        inc     = 1'b0;
        lsb_bit = 1'b0;
        q_inc   = 54'd0;
        sig_f   = 53'd0;
        exp_f   = 14'd0;
        to_inf  = 1'b0;
        b_exp   = 11'd0;
        b_frac  = 52'd0;

        pack_flags   = 32'd0;
        pack_fr      = 1'b0;
        pack_fi      = 1'b0;
        pack_res     = FP_POS_ZERO;
        pack_need_sn = 1'b0;
        pack_sn_frac = 52'd0;

        if (rnd_is_zero) begin
            pack_res = {rnd_zero_sign, 63'd0};
        end else begin
            inexact = rnd_g | rnd_r | rnd_s;
            lsb_bit = cur_single ? rnd_sig[29] : rnd_sig[0];
            unique case (rn)
                2'd0: inc = rnd_g && (rnd_r || rnd_s || lsb_bit);
                2'd1: inc = 1'b0;
                2'd2: inc = (!sign_a) && inexact;
                2'd3: inc = (sign_a)  && inexact;
            endcase
            if (inexact) begin
                pack_fi = 1'b1;
                pack_flags[FPSCR_XX] = 1'b1;
            end
            if (inc)
                pack_fr = 1'b1;

            q_inc = {1'b0, rnd_sig} + (inc ? (cur_single ? (54'd1 << 29) : 54'd1) : 54'd0);

            if (exp_a < emin) begin
                exp_f = q_inc[52] ? emin : (emin - 14'sd1);
                sig_f = q_inc[52:0];
            end else if (q_inc[53]) begin
                exp_f = exp_a + 14'sd1;
                sig_f = q_inc[53:1];
            end else begin
                exp_f = exp_a;
                sig_f = q_inc[52:0];
            end

            if (rnd_tiny_before && (inexact || ue))
                pack_flags[FPSCR_UX] = 1'b1;

            if (exp_f > emax) begin
                pack_flags[FPSCR_OX] = 1'b1;
                pack_flags[FPSCR_XX] = 1'b1;
                pack_fi = 1'b1;
                if (oe) begin
                    b_exp    = 11'(exp_f - adj + 14'sd1023);
                    b_frac   = cur_single ? {sig_f[51:29], 29'd0} : sig_f[51:0];
                    pack_res = {sign_a, b_exp, b_frac};
                end else begin
                    to_inf = (rn == 2'd0) || (rn == 2'd2 && !sign_a) || (rn == 2'd3 && sign_a);
                    if (to_inf) begin
                        pack_fr  = 1'b1;
                        pack_res = {sign_a, 11'h7FF, 52'd0};
                    end else begin
                        pack_fr  = 1'b0;
                        b_exp    = 11'(emax + 14'sd1023);
                        b_frac   = cur_single ? {23'h7F_FFFF, 29'd0} : 52'hF_FFFF_FFFF_FFFF;
                        pack_res = {sign_a, b_exp, b_frac};
                    end
                end
            end else if (sig_f == 53'd0) begin
                pack_res = {sign_a, 63'd0};
            end else if (exp_f < emin) begin
                if (cur_single) begin
                    // Repack single-precision subnormal into double via ST_PACK_SN.
                    pack_need_sn = 1'b1;
                    pack_sn_frac = sig_f[51:0];
                end else begin
                    pack_res = {sign_a, 11'd0, sig_f[51:0]};
                end
            end else begin
                b_exp    = 11'(exp_f + 14'sd1023);
                b_frac   = cur_single ? {sig_f[51:29], 29'd0} : sig_f[51:0];
                pack_res = {sign_a, b_exp, b_frac};
            end
        end
    end

    // Select the source before the magnitude comparison and aligner.
    // Plain normal adds enter on the issue edge. Subnormal operands
    // arrive from ST_PRENORM and fused adds use the unrounded product.
    wire signed [13:0] product_exp = ea + ec + 14'(mul_prod[105]);
    wire [109:0] product_mag = mul_prod[105] ? {mul_prod, 4'd0} : {mul_prod[104:0], 5'd0};
    wire issuing = state == ST_IDLE || state == ST_FINISH;
    wire fusing = state == ST_MUL_WAIT;
    // On the direct path either exponent zero implies an exact zero.
    // Nonzero subnormals always take the normalization path.
    wire xzero = issuing ? (fra[62:52] == 0) : a_zero || (fusing && c_zero);
    wire yzero = issuing ? (frb[62:52] == 0) : b_zero;
    wire signed [13:0] ex = issuing ? $signed({3'd0, fra[62:52]}) - 14'sd1023 :
                             fusing ? product_exp : ea;
    wire signed [13:0] ey = issuing ? $signed({3'd0, frb[62:52]}) - 14'sd1023 : eb;
    wire [109:0] mx = xzero ? 110'd0 : issuing ? {1'b1, fra[51:0], 57'd0} :
                      fusing ? product_mag : {ma, 57'd0};
    wire [109:0] my = yzero ? 110'd0 : {(issuing ? {1'b1, frb[51:0]} : mb), 57'd0};
    // my[56:0] is always zero, so mx >= my reduces to the upper 53 bits.
    // When ex == ey (and !converting), distance and fine are 0, so the
    // barrel shifter can run in parallel with the equal-exponent compare.
    wire exp_gt = ex > ey;
    wire exp_eq = ex == ey;
    wire mx_ge_my = mx[109:57] >= my[109:57];
    wire swap_neq = !xzero && (yzero || exp_gt);
    wire swap = swap_neq || (!xzero && exp_eq && mx_ge_my);
    wire [13:0] exp_diff_xy = ex - ey;
    wire [13:0] exp_diff_yx = ey - ex;
    wire [13:0] distance = (xzero || yzero || exp_eq) ? 14'd0 :
                           (exp_gt ? exp_diff_xy : exp_diff_yx);
    // Integer conversions share the alignment shifter with add/FMA.
    // The integer part has eb+1 bits, so shift the significand by
    // (31-eb) mod 8 here, then pick the byte boundary on the next edge.
    wire converting = issuing && (op == FP_CTIW || op == FP_CTIWZ);
    wire [109:0] pre_smaller = (converting || swap_neq) ? my : mx;
    wire [2:0] fine = converting ? ~ey[2:0] : distance[2:0];
    wire [109:0] shifted_smaller = pre_smaller >> fine;
    wire [109:0] eq_smaller = swap ? my : mx;
    wire [109:0] aligned = (!converting && exp_eq) ? eq_smaller : shifted_smaller;
    // The product has at least four trailing zeros and an addend
    // has 57, so only shifts of five to seven can lose low bits.
    task automatic align_terms(input logic sx, sy);
        begin
            sign_b     <= swap ? sx : sy;
            exp_b      <= swap ? ex : ey;
            acc_b      <= {2'd0, swap ? mx : my};
            acc_a      <= {2'd0, aligned};
            acc_sticky <= distance[2] &&
                ((|distance[1:0] && pre_smaller[4]) ||
                 (distance[1] && pre_smaller[5]) || (&distance[1:0] && pre_smaller[6]));
            al_sub     <= sx != sy;
            sh_rem     <= {distance[13:3], 3'b000};
            sh_ret     <= ST_ADD;
            state      <= distance < 14'd8 ? ST_ADD : ST_SHIFT_R;
        end
    endtask

    // A normal single result below the overflow boundary can be
    // rounded and widened directly. The increment carries across
    // the fraction into the biased exponent on a rounding carry.
    task automatic finish_single(
        input logic negative,
        input logic signed [13:0] pe,
        input logic [108:85] pm,
        input logic tail_bits
    );
        begin
            logic increment, inexact;
            logic [33:0] bits;
            inexact = pm[85] || tail_bits;
            case (cur_fpscr[1:0])
                2'd0: increment = pm[85] && (pm[86] || tail_bits);
                2'd1: increment = 1'b0;
                2'd2: increment = !negative && inexact;
                default: increment = negative && inexact;
            endcase
            bits = {11'(pe + 14'sd1023), pm[108:86]} + 34'(increment);
            fin_res      <= {negative, bits, 29'd0};
            fin_flags    <= 32'(inexact) << FPSCR_XX;
            fin_fr       <= increment;
            fin_fi       <= inexact;
            fin_upd_frfi <= 1'b1;
            fin_upd_fprf <= 1'b1;
            fin_wr_fpr   <= 1'b1;
            fin_wr_crf   <= 1'b0;
            fin_is_cmp   <= 1'b0;
            state        <= ST_FINISH;
        end
    endtask

    // Share the same normal single-precision rounding rules after the
    // main adder and after coarse cancellation shifts. The callers
    // bound the leading one to bits 110..106 and exclude exceptional
    // exponents before entering this path.
    task automatic finish_aligned(
        input logic negative,
        input logic signed [13:0] power_in,
        input logic [110:0] mag
    );
        begin
            logic signed [13:0] power;
            logic [23:0] fraction;
            logic tail_bits;
            tail_bits = acc_sticky || |mag[81:0];
            if (mag[110]) begin
                power = power_in + 14'sd1;
                fraction = mag[109:86];
                tail_bits = tail_bits || |mag[85:82];
            end else if (mag[109]) begin
                power = power_in;
                fraction = mag[108:85];
                tail_bits = tail_bits || |mag[84:82];
            end else if (mag[108]) begin
                power = power_in - 14'sd1;
                fraction = mag[107:84];
                tail_bits = tail_bits || |mag[83:82];
            end else if (mag[107]) begin
                power = power_in - 14'sd2;
                fraction = mag[106:83];
                tail_bits = tail_bits || mag[82];
            end else begin
                power = power_in - 14'sd3;
                fraction = mag[105:82];
            end
            finish_single(negative, power, fraction, tail_bits);
        end
    endtask

    // The result and exception inputs are already registered. Use
    // them at the commit edge and accept a new operation on that
    // same edge. Moves leave FPSCR unchanged. Status instructions
    // supply the complete new FPSCR, including the MCRFS clears.
    always_comb begin
        done      = state == ST_FINISH && !hold_result;
        wr_fpr    = done && fin_wr_fpr;
        fpr_res   = fin_res;
        wr_crf    = done && fin_wr_crf;
        crf_out   = fin_crf_val;
        wr_fpscr  = done && !fin_move;
        fpscr_out = fin_control ? fin_flags :
            apply_fpscr(cur_fpscr, fin_flags, fin_fr, fin_fi, fin_res, fin_upd_fprf, fin_upd_frfi);
        if (fin_is_cmp) begin
            if (fin_vz_trap) begin
                fpscr_out[FPSCR_FR] = 1'b0;
                fpscr_out[FPSCR_FI] = 1'b0;
            end else begin
                fpscr_out[16:12] = {1'b0, fin_crf_val};
            end
        end
        fp_trap = wr_fpscr && cur_op != FP_MCRFS && (|cur_fe) && fpscr_out[FPSCR_FEX];
    end

    // Main sequential FSM
    always_ff @(posedge clk) begin
        if (rst) begin
            state        <= ST_IDLE;
            sh_ret       <= ST_ADD;
            fin_move     <= 1'b0;
            fin_control  <= 1'b0;
            div_start    <= 1'b0;
            cur_op       <= FP_NONE;
            cur_fpscr    <= 32'd0;
            cur_fe       <= 2'b00;
            cur_single   <= 1'b0;
            pn_step      <= 2'd0;
            sh_rem       <= 14'd0;
            acc_sticky   <= 1'b0;
            fin_res      <= 64'd0;
            fin_flags    <= 32'd0;
            fin_fr       <= 1'b0;
            fin_fi       <= 1'b0;
            fin_upd_frfi <= 1'b0;
            fin_upd_fprf <= 1'b0;
            fin_wr_fpr   <= 1'b0;
            fin_wr_crf   <= 1'b0;
            fin_is_cmp   <= 1'b0;
            fin_vz_trap  <= 1'b0;
            fin_crf_val  <= 4'd0;
        end else begin
            div_start <= 1'b0;

            unique case (state)
                ST_IDLE, ST_FINISH: begin
                    // Preserve both the exception status and the FPR result
                    // when the LSU uses the one physical write port.
                    if (state == ST_IDLE || done) state <= ST_IDLE;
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

                        az  = (e_a == 11'd0) && (f_a == 52'd0);
                        bz  = (e_b == 11'd0) && (f_b == 52'd0);
                        cz  = (e_c == 11'd0) && (f_c == 52'd0);
                        ai  = (e_a == 11'h7FF) && (f_a == 52'd0);
                        bi  = (e_b == 11'h7FF) && (f_b == 52'd0);
                        ci  = (e_c == 11'h7FF) && (f_c == 52'd0);
                        an  = (e_a == 11'h7FF) && (f_a != 52'd0);
                        bn  = (e_b == 11'h7FF) && (f_b != 52'd0);
                        cn  = (e_c == 11'h7FF) && (f_c != 52'd0);
                        asn = an && !f_a[51];
                        bsn = bn && !f_b[51];
                        csn = cn && !f_c[51];

                        cur_op    <= op;
                        cur_fpscr <= fpscr_in;
                        cur_fe    <= fe_mode;
                        sa <= s_a; sb <= s_b; sc <= s_c;
                        ea <= (e_a == 11'd0) ? -14'sd1022 : ({3'd0, e_a} - 14'sd1023);
                        eb <= (e_b == 11'd0) ? -14'sd1022 : ({3'd0, e_b} - 14'sd1023);
                        ec <= (e_c == 11'd0) ? -14'sd1022 : ({3'd0, e_c} - 14'sd1023);
                        ma <= {(e_a != 11'd0), f_a};
                        mb <= {(e_b != 11'd0), f_b};
                        mc <= {(e_c != 11'd0), f_c};
                        a_zero <= az; b_zero <= bz; c_zero <= cz;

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
                        cur_is_sub  <= is_sub;
                        cur_neg_all <= neg_all;
                        cur_is_fres <= is_fres;
                        cur_is_frsp <= is_frsp;

                        // Stage alignment datapath unconditionally on start so the 224-bit
                        // acc_a/acc_b clock enables depend only on start, not on 52-bit
                        // zero/NaN special-case detection. Non-add/convert paths ignore or
                        // overwrite these registers before ST_ADD.
                        sign_b     <= swap ? s_a : (s_b ^ is_sub);
                        exp_b      <= swap ? ex : ey;
                        acc_b      <= {2'd0, swap ? mx : my};
                        acc_a      <= {2'd0, aligned};
                        acc_sticky <= distance[2] &&
                            ((|distance[1:0] && pre_smaller[4]) ||
                             (distance[1] && pre_smaller[5]) || (&distance[1:0] && pre_smaller[6]));
                        al_sub     <= s_a != (s_b ^ is_sub);
                        sh_rem     <= {distance[13:3], 3'b000};
                        sh_ret     <= ST_ADD;

                        fin_move    <= 1'b0;
                        fin_control <= 1'b0;
                        fin_wr_fpr  <= 1'b0;
                        fin_fr      <= 1'b0;
                        fin_fi      <= 1'b0;
                        fin_wr_crf  <= 1'b0;
                        fin_is_cmp  <= 1'b0;
                        fin_vz_trap <= 1'b0;
                        fin_crf_val <= 4'd0;

                        unique case (op)
                            FP_MR, FP_NEG, FP_ABS, FP_NABS, FP_SEL, FP_MFFS: begin
                                fin_move   <= 1'b1;
                                fin_wr_fpr <= 1'b1;
                                case (op)
                                    FP_NEG:  fin_res <= {~frb[63], frb[62:0]};
                                    FP_ABS:  fin_res <= {1'b0, frb[62:0]};
                                    FP_NABS: fin_res <= {1'b1, frb[62:0]};
                                    FP_SEL:  fin_res <= (!an && (!s_a || az)) ? frc : frb;
                                    FP_MFFS: fin_res <= {32'd0, fpscr_in};
                                    default: fin_res <= frb;
                                endcase
                                state <= ST_FINISH;
                            end
                            FP_MTFSF: begin
                                nf = fpscr_in;
                                for (int k = 0; k < 8; k = k + 1) begin
                                    if (fm[7 - k])
                                        nf[31 - 4*k -: 4] = frb[31 - 4*k -: 4];
                                end
                                nf = fpscr_recompute(nf);
                                fin_control <= 1'b1;
                                fin_flags   <= nf;
                                state       <= ST_FINISH;
                            end
                            FP_MTFSFI: begin
                                nf = fpscr_in;
                                nf[31 - 4*int'(crb_d[4:2]) -: 4] = imm4;
                                nf = fpscr_recompute(nf);
                                fin_control <= 1'b1;
                                fin_flags   <= nf;
                                state       <= ST_FINISH;
                            end
                            FP_MTFSB0: begin
                                nf = fpscr_in;
                                if (crb_d != 5'd1 && crb_d != 5'd2 && crb_d != 5'd20)
                                    nf[31 - int'(crb_d)] = 1'b0;
                                nf = fpscr_recompute(nf);
                                fin_control <= 1'b1;
                                fin_flags   <= nf;
                                state       <= ST_FINISH;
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
                                fin_control <= 1'b1;
                                fin_flags   <= nf;
                                state       <= ST_FINISH;
                            end
                            FP_MCRFS: begin
                                logic [3:0] nib;
                                nib = fpscr_in[31 - 4*int'(crf_s) -: 4];
                                nf  = fpscr_in;
                                unique case (crf_s)
                                    3'd0: nf[31:28] = nib & 4'b0110;
                                    3'd1: nf[27:24] = 4'b0000;
                                    3'd2: nf[23:20] = 4'b0000;
                                    3'd3: nf[19:16] = nib & 4'b0111;
                                    3'd4: nf[15:12] = nib;
                                    3'd5: nf[11:8]  = 4'b0000;
                                    default: ;
                                endcase
                                nf = fpscr_recompute(nf);
                                fin_wr_crf  <= 1'b1;
                                fin_crf_val <= nib;
                                fin_control <= 1'b1;
                                fin_flags   <= nf;
                                state       <= ST_FINISH;
                            end
                            FP_CMPU, FP_CMPO: begin
                                logic [3:0] cc;
                                logic       lt, gt, eq, ve_trap;
                                ef = 32'd0;
                                if (an || bn) begin
                                    cc = 4'b0001;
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
                                ve_trap      = (|fe_mode) && (|(ef & FPSCR_VX_MASK)) && fpscr_in[FPSCR_VE];
                                fin_res      <= 64'd0;
                                fin_flags    <= ef;
                                fin_upd_frfi <= 1'b0;
                                fin_upd_fprf <= 1'b0;
                                fin_wr_fpr   <= 1'b0;
                                fin_wr_crf   <= !ve_trap;
                                fin_crf_val  <= cc;
                                fin_is_cmp   <= 1'b1;
                                fin_vz_trap  <= ve_trap;
                                state        <= ST_FINISH;
                            end
                            default: begin
                                any_snan = (has_a && asn) || (has_b && bsn) || (has_c && csn);
                                any_nan  = (has_a && an)  || (has_b && bn)  || (has_c && cn);
                                ef = any_snan ? (32'd1 << FPSCR_VXSNAN) : 32'd0;
                                if (any_nan) begin
                                    logic ve_trap;
                                    if (op == FP_CTIW || op == FP_CTIWZ) begin
                                        ef[FPSCR_VXCVI] = 1'b1;
                                        ve_trap      = (|fe_mode) && fpscr_in[FPSCR_VE];
                                        fin_res      <= 64'h0000_0000_8000_0000;
                                        fin_upd_fprf <= 1'b0;
                                    end else begin
                                        qn           = pick_qnan(has_a && an, fra, has_b && bn, frb, has_c && cn, frc);
                                        ve_trap      = (|fe_mode) && (|(ef & FPSCR_VX_MASK)) && fpscr_in[FPSCR_VE];
                                        fin_res      <= qn;
                                        fin_upd_fprf <= !ve_trap;
                                    end
                                    fin_flags    <= ef;
                                    fin_upd_frfi <= 1'b1;
                                    fin_wr_fpr   <= !ve_trap;
                                    state        <= ST_FINISH;
                                end else begin
                                    logic        done_special, s_upd_fprf, vz_trap;
                                    logic [63:0] sres;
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
                                        vz_trap = (|fe_mode) &&
                                                  (((ef & FPSCR_VX_MASK) != 32'd0 && fpscr_in[FPSCR_VE]) ||
                                                   (ef[FPSCR_ZX] && fpscr_in[FPSCR_ZE]));
                                        fin_res      <= sres;
                                        fin_flags    <= ef;
                                        fin_upd_frfi <= 1'b1;
                                        fin_upd_fprf <= s_upd_fprf && !vz_trap;
                                        fin_wr_fpr   <= !vz_trap;
                                        state        <= ST_FINISH;
                                    end else if (converting) begin
                                        // All nonzero subnormals round like any
                                        // nonzero magnitude below one half.
                                        state <= ST_CTIW_DONE;
                                    end else begin
                                        // Only a nonzero subnormal needs a shift.
                                        // Stage 2 also dispatches the operation.
                                        if (has_a && e_a == 0 && !az) pn_step <= 2'd0;
                                        else if (has_b && e_b == 0 && !bz) pn_step <= 2'd1;
                                        else pn_step <= 2'd2;
                                        if ((is_mul || is_fma) && e_a != 0 && e_c != 0 &&
                                            (!is_fma || e_b != 0 || bz))
                                            state <= ST_MUL_WAIT;
                                        else if ((is_add || op == FP_SUB || op == FP_SUBS) &&
                                                 (e_a != 0 || az) && (e_b != 0 || bz)) begin
                                            state <= distance < 14'd8 ? ST_ADD : ST_SHIFT_R;
                                        end else
                                            state <= ST_PRENORM;
                                    end
                                end
                            end
                        endcase
                    end
                end

                ST_PRENORM: begin
                    unique case (pn_step)
                        2'd0: begin
                            if (cur_has_a && !a_zero && !ma[52]) begin
                                if (ma[51:36] == 16'd0) begin
                                    ma <= {ma[36:0], 16'd0};
                                    ea <= ea - 14'sd16;
                                end else if (ma[51:48] == 4'd0) begin
                                    ma <= {ma[48:0], 4'd0};
                                    ea <= ea - 14'sd4;
                                end else begin
                                    ma <= {ma[51:0], 1'd0};
                                    ea <= ea - 14'sd1;
                                end
                            end else begin
                                pn_step <= 2'd1;
                            end
                        end
                        2'd1: begin
                            if (cur_has_b && !b_zero && !mb[52]) begin
                                if (mb[51:36] == 16'd0) begin
                                    mb <= {mb[36:0], 16'd0};
                                    eb <= eb - 14'sd16;
                                end else if (mb[51:48] == 4'd0) begin
                                    mb <= {mb[48:0], 4'd0};
                                    eb <= eb - 14'sd4;
                                end else begin
                                    mb <= {mb[51:0], 1'd0};
                                    eb <= eb - 14'sd1;
                                end
                            end else begin
                                pn_step <= 2'd2;
                            end
                        end
                        default: begin
                            if (cur_has_c && !c_zero && !mc[52]) begin
                                if (mc[51:36] == 16'd0) begin
                                    mc <= {mc[36:0], 16'd0};
                                    ec <= ec - 14'sd16;
                                end else if (mc[51:48] == 4'd0) begin
                                    mc <= {mc[48:0], 4'd0};
                                    ec <= ec - 14'sd4;
                                end else begin
                                    mc <= {mc[51:0], 1'd0};
                                    ec <= ec - 14'sd1;
                                end
                            end else if (cur_op == FP_RSQRTE) begin
                                logic signed [13:0] re;
                                re           = 14'sd1022 - (eb >>> 1);
                                fin_res      <= {1'b0, re[10:0], rsq_frac, 40'd0};
                                fin_flags    <= 32'd0;
                                fin_fr       <= 1'b0;
                                fin_fi       <= 1'b0;
                                fin_upd_frfi <= 1'b1;
                                fin_upd_fprf <= 1'b1;
                                fin_wr_fpr   <= 1'b1;
                                fin_wr_crf   <= 1'b0;
                                fin_is_cmp   <= 1'b0;
                                state        <= ST_FINISH;
                            end else if (cur_is_frsp) begin
                                sign_a     <= sb;
                                exp_a      <= eb;
                                acc_a      <= {2'b00, mb, 57'd0};
                                acc_sticky <= 1'b0;
                                state      <= ST_NORM;
                            end else if (cur_is_div) begin
                                div_start <= 1'b1;
                                state     <= ST_DIV_WAIT;
                            end else if (cur_is_mul || cur_is_fma) begin
                                state     <= ST_MUL_WAIT;
                            end else begin
                                align_terms(sa, sb ^ cur_is_sub);
                            end
                        end
                    endcase
                end

                ST_MUL_WAIT: begin
                    if (short_product || mul_wait == 0) begin
                        logic ps;
                        logic signed [13:0] pe;
                        logic [109:0] pm;
                        ps = sa ^ sc;
                        pe = product_exp;
                        pm = product_mag;
                        // A nonzero product plus signed zero needs just
                        // one rounding, including negated fused forms.
                        if (cur_is_mul || (b_zero && !a_zero && !c_zero)) begin
                            sign_a     <= ps ^ cur_neg_all;
                            exp_a      <= pe;
                            acc_a      <= {2'b00, pm};
                            acc_sticky <= 1'b0;
                            // Both significands were normalized before
                            // multiplication. Only underflow needs more
                            // shifting before rounding.
                            if (cur_single && pe >= -14'sd126 && pe < 14'sd127) begin
                                finish_single(ps ^ cur_neg_all, pe, pm[108:85], |pm[84:0]);
                            end else if (pe >= norm_emin) begin
                                rnd_is_zero     <= 1'b0;
                                rnd_tiny_before <= 1'b0;
                                rnd_g <= cur_single ? pm[85] : pm[56];
                                rnd_r <= cur_single ? pm[84] : pm[55];
                                rnd_s <= cur_single ? |pm[83:0] : |pm[54:0];
                                state <= ST_ROUND;
                            end else state <= ST_NORM;
                        end else begin
                            align_terms(ps ^ cur_neg_all, sb ^ cur_is_sub ^ cur_neg_all);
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
                        sign_a     <= ds;
                        exp_a      <= de;
                        acc_a      <= {2'b00, dm};
                        acc_sticky <= div_rem_nz;
                        state      <= ST_NORM;
                    end
                end

                ST_SHIFT_R: begin
                    if (sh_rem == 14'd0) begin
                        state <= sh_ret;
                    end else if (sh_rem >= 14'd112) begin
                        acc_sticky <= acc_sticky | (|acc_a);
                        acc_a      <= 112'd0;
                        sh_rem     <= 14'd0;
                        state      <= sh_ret;
                    end else if (sh_rem >= 14'd16) begin
                        acc_sticky <= acc_sticky | (|acc_a[15:0]);
                        acc_a      <= {16'd0, acc_a[111:16]};
                        sh_rem     <= sh_rem - 14'd16;
                        if (sh_rem == 14'd16) state <= sh_ret;
                    end else if (sh_rem >= 14'd8) begin
                        acc_sticky <= acc_sticky | (|acc_a[7:0]);
                        acc_a      <= {8'd0, acc_a[111:8]};
                        sh_rem     <= sh_rem - 14'd8;
                        if (sh_rem == 14'd8) state <= sh_ret;
                    end else if (sh_rem >= 14'd4) begin
                        acc_sticky <= acc_sticky | (|acc_a[3:0]);
                        acc_a      <= {4'd0, acc_a[111:4]};
                        sh_rem     <= sh_rem - 14'd4;
                        if (sh_rem == 14'd4) state <= sh_ret;
                    end else begin
                        acc_sticky <= acc_sticky | acc_a[0];
                        acc_a      <= {1'b0, acc_a[111:1]};
                        sh_rem     <= sh_rem - 14'd1;
                        if (sh_rem == 14'd1) state <= sh_ret;
                    end
                end

                ST_ADD: begin
                    // Single 113-bit carry chain. Since align_terms guarantees hi >= lo:
                    //   add (al_sub=0):             hi + lo
                    //   sub, acc_sticky=0 (exact):  hi + ~lo + 1 = hi - lo
                    //   sub, acc_sticky=1 (borrow): hi + ~lo + 0 = hi - lo - 1
                    logic [112:0] add_sum;
                    add_sum = {1'b0, acc_b} +
                              {1'b0, al_sub ? ~acc_a : acc_a} +
                              {112'd0, (al_sub && !acc_sticky)};
                    acc_a <= add_sum[111:0];
                    if (al_sub && (add_sum[111:0] == 112'd0) && !acc_sticky)
                        sign_a <= (cur_fpscr[1:0] == 2'd3) ^ cur_neg_all; // RM gives -0; fnm* negates
                    else
                        sign_a <= sign_b;
                    // Most sums need no leading-zero scan. Move a
                    // carry past bit 109 into the exponent here and
                    // keep the exact guard, round and sticky bits.
                    exp_a <= exp_b;
                    state <= ST_NORM;
                    if ((|add_sum[110:109]) && exp_b >= norm_emin) begin
                        logic [110:0] normalized;
                        normalized = add_sum[110] ? add_sum[111:1] : add_sum[110:0];
                        if (add_sum[110]) begin
                            exp_a <= exp_b + 14'sd1;
                            acc_a <= {1'b0, normalized};
                        end
                        rnd_is_zero     <= 1'b0;
                        rnd_tiny_before <= 1'b0;
                        rnd_g <= cur_single ? normalized[85] : normalized[56];
                        rnd_r <= cur_single ? normalized[84] : normalized[55];
                        rnd_s <= acc_sticky || add_sum[0] ||
                                 (cur_single ? |normalized[83:0] : |normalized[54:0]);
                        state <= ST_ROUND;
                    end
                end

                ST_NORM: begin
                    if (acc_a == 112'd0 && !acc_sticky) begin
                        rnd_is_zero     <= 1'b1;
                        rnd_zero_sign   <= sign_a;
                        rnd_tiny_before <= 1'b0;
                        rnd_g <= 1'b0; rnd_r <= 1'b0; rnd_s <= 1'b0;
                        state <= ST_ROUND;
                    end else if (acc_a[111] || acc_a[110]) begin
                        acc_sticky <= acc_sticky | acc_a[0];
                        acc_a      <= {1'b0, acc_a[111:1]};
                        exp_a      <= exp_a + 14'sd1;
                    end else if (cur_single && exp_a < 14'sd126 &&
                                 ((exp_a >= -14'sd123 && |acc_a[109:106]) ||
                                  (exp_a >= -14'sd111 && |acc_a[105:94]))) begin
                        // A close subtraction can cancel several nibbles.
                        // Only 28 upper bits and a sticky bit need to
                        // move into the shared single rounding window.
                        logic [1:0] nibbles;
                        logic [27:0] window_bits;
                        logic sticky;
                        if (|acc_a[109:106]) begin
                            nibbles = 2'd0;
                            window_bits = acc_a[109:82];
                            sticky = |acc_a[81:0];
                        end else if (|acc_a[105:102]) begin
                            nibbles = 2'd1;
                            window_bits = acc_a[105:78];
                            sticky = |acc_a[77:0];
                        end else if (|acc_a[101:98]) begin
                            nibbles = 2'd2;
                            window_bits = acc_a[101:74];
                            sticky = |acc_a[73:0];
                        end else begin
                            nibbles = 2'd3;
                            window_bits = acc_a[97:70];
                            sticky = |acc_a[69:0];
                        end
                        finish_aligned(sign_a, exp_a - $signed({10'b0, nibbles, 2'b00}),
                                       {1'b0, window_bits, sticky, 81'd0});
                    end else if (acc_a[109:94] == 16'd0) begin
                        acc_a <= {acc_a[95:0], 16'd0};
                        exp_a <= exp_a - 14'sd16;
                    end else if (acc_a[109:106] == 4'd0) begin
                        acc_a <= {acc_a[107:0], 4'd0};
                        exp_a <= exp_a - 14'sd4;
                    end else if (!acc_a[109]) begin
                        acc_a <= {acc_a[110:0], 1'd0};
                        exp_a <= exp_a - 14'sd1;
                    end else begin
                        logic tiny;
                        tiny = (exp_a < norm_emin);
                        if (tiny && !cur_fpscr[FPSCR_UE]) begin
                            sh_rem <= norm_emin - exp_a;
                            sh_ret <= ST_DENORM_DONE;
                            state  <= ST_SHIFT_R;
                        end else begin
                            rnd_is_zero     <= 1'b0;
                            rnd_tiny_before <= tiny;
                            if (tiny)
                                exp_a <= exp_a + (cur_single ? 14'sd192 : 14'sd1536);
                            if (cur_single) begin
                                rnd_g <= acc_a[85];
                                rnd_r <= acc_a[84];
                                rnd_s <= (|acc_a[83:0]) || acc_sticky;
                            end else begin
                                rnd_g <= acc_a[56];
                                rnd_r <= acc_a[55];
                                rnd_s <= (|acc_a[54:0]) || acc_sticky;
                            end
                            state <= ST_ROUND;
                        end
                    end
                end

                ST_DENORM_DONE: begin
                    rnd_is_zero     <= 1'b0;
                    rnd_tiny_before <= 1'b1;
                    exp_a           <= norm_emin - 14'sd1;
                    if (cur_single) begin
                        rnd_g <= acc_a[85];
                        rnd_r <= acc_a[84];
                        rnd_s <= (|acc_a[83:0]) || acc_sticky;
                    end else begin
                        rnd_g <= acc_a[56];
                        rnd_r <= acc_a[55];
                        rnd_s <= (|acc_a[54:0]) || acc_sticky;
                    end
                    state <= ST_ROUND;
                end

                ST_ROUND: begin
                    fin_res      <= pack_res;
                    fin_flags    <= pack_flags;
                    fin_fr       <= pack_fr;
                    fin_fi       <= pack_fi;
                    fin_upd_frfi <= 1'b1;
                    fin_upd_fprf <= 1'b1;
                    fin_wr_fpr   <= 1'b1;
                    fin_wr_crf   <= 1'b0;
                    fin_is_cmp   <= 1'b0;
                    if (pack_need_sn) begin
                        acc_a <= {pack_sn_frac, 60'd0};
                        exp_a <= 14'sd1022 - 14'sd126;
                        state <= ST_PACK_SN;
                    end else begin
                        state <= ST_FINISH;
                    end
                end

                ST_PACK_SN: begin
                    if (acc_a[111:96] == 16'd0) begin
                        acc_a <= {acc_a[95:0], 16'd0};
                        exp_a <= exp_a - 14'sd16;
                    end else if (acc_a[111:108] == 4'd0) begin
                        acc_a <= {acc_a[107:0], 4'd0};
                        exp_a <= exp_a - 14'sd4;
                    end else if (!acc_a[111]) begin
                        acc_a <= {acc_a[110:0], 1'd0};
                        exp_a <= exp_a - 14'sd1;
                    end else begin
                        fin_res <= {sign_a, exp_a[10:0], acc_a[110:88], 29'd0};
                        state   <= ST_FINISH;
                    end
                end

                ST_CTIW_DONE: begin
                    logic [1:0]         rm;
                    logic               g, r, s, inexact, inc, ve_trap;
                    logic [31:0]        whole;
                    logic               overflow;
                    logic [31:0]        ef, ires;
                    rm = (cur_op == FP_CTIWZ) ? 2'd1 : cur_fpscr[1:0];
                    ef = 32'd0;
                    if (eb > 14'sd31) begin
                        ef[FPSCR_VXCVI] = 1'b1;
                        ires    = sb ? 32'h8000_0000 : 32'h7FFF_FFFF;
                        inc     = 1'b0;
                        inexact = 1'b0;
                    end else if (eb < -14'sd1) begin
                        inexact      = 1'b1;
                        ef[FPSCR_XX] = 1'b1;
                        inc          = (rm == 2'd2 && !sb) || (rm == 2'd3 && sb);
                        ires         = inc ? (sb ? 32'hFFFF_FFFF : 32'd1) : 32'd0;
                    end else begin
                        // The remaining shift is 0, 8, 16, 24 or 32.
                        // Preserve all low bits through the sticky reduction.
                        if (eb == -14'sd1)
                            {whole,g,r,s} = {32'd0, acc_a[109:108], |acc_a[107:0]};
                        else unique case (eb[4:3])
                            2'd0: {whole,g,r,s} = {24'd0, acc_a[109:100], |acc_a[99:0]};
                            2'd1: {whole,g,r,s} = {16'd0, acc_a[109:92],  |acc_a[91:0]};
                            2'd2: {whole,g,r,s} = { 8'd0, acc_a[109:84],  |acc_a[83:0]};
                            2'd3: {whole,g,r,s} = {       acc_a[109:76],  |acc_a[75:0]};
                        endcase
                        inexact = g | r | s;
                        unique case (rm)
                            2'd0: inc = g && (r || s || whole[0]);
                            2'd1: inc = 1'b0;
                            2'd2: inc = !sb && inexact;
                            2'd3: inc = sb && inexact;
                        endcase
                        // A negative integer may have magnitude 2^31.
                        // Invert the rounding carry for two's complement.
                        overflow = sb ? (whole[31] && (|whole[30:0] || inc)) :
                                        (whole[31] || (&whole[30:0] && inc));
                        if (overflow) begin
                            ef[FPSCR_VXCVI] = 1'b1;
                            ires    = sb ? 32'h8000_0000 : 32'h7FFF_FFFF;
                            inc     = 1'b0;
                            inexact = 1'b0;
                        end else begin
                            ires = (whole ^ {32{sb}}) + 32'(sb ^ inc);
                            if (inexact) ef[FPSCR_XX] = 1'b1;
                        end
                    end
                    ve_trap      = (|cur_fe) && ef[FPSCR_VXCVI] && cur_fpscr[FPSCR_VE];
                    fin_res      <= {32'd0, ires};
                    fin_flags    <= ef;
                    fin_fr       <= inc;
                    fin_fi       <= inexact;
                    fin_upd_frfi <= 1'b1;
                    fin_upd_fprf <= 1'b0;
                    fin_wr_fpr   <= !ve_trap;
                    fin_wr_crf   <= 1'b0;
                    fin_is_cmp   <= 1'b0;
                    state        <= ST_FINISH;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
