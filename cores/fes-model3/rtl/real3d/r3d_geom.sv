// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D geometry, culling, matrix stack, T&L, and clipper.
// Uses pipelined FP32 dot products and M20K matrix/traversal stacks.
// Matches r3d_ref Step 1.0 traversal order and equations.

module r3d_geom
    import r3d_pkg::*;
#(
    parameter bit EXT_FPU = 1'b0
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         step15,

    input  logic         start,
    input  logic         sun_clamp,
    input  logic [1:0]   pass_pri,
    input  logic         pass_overlay,
    input  logic         pass_layered,
    output logic         busy,
    output logic         done,
    output logic         found_overlay,
    output logic         found_layered,

    // Optional external shared FP32 ALU client port (active when EXT_FPU=1)
    output logic         ext_fpu_req,
    output r3d_fp32_op_t ext_fpu_op,
    output logic [31:0]  ext_fpu_a,
    output logic [31:0]  ext_fpu_b,
    input  logic         ext_fpu_gnt,
    input  logic         ext_fpu_done,
    input  logic [31:0]  ext_fpu_res,
    input  logic [3:0]   ext_fpu_cmp,

    // 32-bit read-only memory port (region: 0=cull_lo, 1=cull_hi, 2=poly_ram, 3=vrom)
    output logic        mem_req,
    output logic [1:0]  mem_region,
    output logic [22:0] mem_addr,
    input  logic        mem_ack,
    input  logic [31:0] mem_rdata,

    // Active viewport notification (1-cycle pulse before its triangles stream)
    output logic        vp_valid,
    input  logic        vp_hold,
    output r3d_vp_t     vp_cfg,

    // Clipped screen-space triangle stream
    output logic        tri_valid,
    input  logic        tri_ready,
    output r3d_tri_t    tri_out,

    // Telemetry
    output logic [10:0] stage_events,
    output logic [31:0] dbg_nodes_visited,
    output logic [31:0] dbg_nodes_culled,
    output logic [31:0] dbg_tris_out
);

    // FP32 constants
    localparam logic [31:0] F32_ZERO    = 32'h0000_0000;
    localparam logic [31:0] F32_ONE     = 32'h3f80_0000;
    localparam logic [31:0] F32_MONE    = 32'hbf80_0000;
    localparam logic [31:0] F32_HALF    = 32'h3f00_0000;
    localparam logic [31:0] F32_INV128  = 32'h3c00_0000; // 1/128
    localparam logic [31:0] F32_INV4096 = 32'h3980_0000; // 1/4096
    localparam logic [31:0] F32_INV4M   = 32'h3480_0000; // 1/4194304
    localparam logic [31:0] F32_INV255  = 32'h3b80_8081; // 1/255
    localparam logic [31:0] F32_INV16   = 32'h3d80_0000; // 1/16
    localparam logic [31:0] F32_INV4    = 32'h3e80_0000; // 1/4
    localparam logic [31:0] F32_INV32   = 32'h3d00_0000; // 1/32
    localparam logic [31:0] F32_31_32   = 32'h3f78_0000; // 31/32
    localparam logic [31:0] F32_TWO     = 32'h4000_0000;
    localparam logic [31:0] F32_BIG     = 32'h7f00_0000;

    // -------------------------------------------------------------------------
    // Single-DSP FP32 ALU (internal when EXT_FPU=0, shared external when EXT_FPU=1)
    // -------------------------------------------------------------------------
    logic         fpu_start, fpu_done, fpu_fin, fpu_gnt;
    r3d_fp32_op_t fpu_op;
    logic [31:0]  fpu_a, fpu_b, fpu_res;
    logic [3:0]   fpu_cmp;

    assign ext_fpu_req = EXT_FPU ? (state == ST_FPU_WAIT && fpu_start) : 1'b0;
    assign ext_fpu_op  = fpu_op;
    assign ext_fpu_a   = fpu_a;
    assign ext_fpu_b   = fpu_b;

    generate
        if (!EXT_FPU) begin : g_int_fpu
            logic int_busy, int_done_next;
            r3d_fp32 u_fpu (
                .clk       (clk),
                .rst       (rst),
                .start     (fpu_start),
                .op        (fpu_op),
                .a         (fpu_a),
                .b         (fpu_b),
                .busy      (int_busy),
                .done      (fpu_done),
                .done_next (int_done_next),
                .res       (fpu_res),
                .cmp_flags (fpu_cmp)
            );
            assign fpu_gnt = 1'b1;
            assign fpu_fin = fpu_done || int_done_next;
        end else begin : g_ext_fpu
            assign fpu_gnt  = ext_fpu_gnt;
            assign fpu_done = ext_fpu_done;
            assign fpu_fin  = ext_fpu_done;
            assign fpu_res  = ext_fpu_res;
            assign fpu_cmp  = ext_fpu_cmp;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // M20K Matrix Stack (64 deep x 16 x 32b = 2 M20K) + Step 1.5 NodeAttr Stack
    // -------------------------------------------------------------------------
    logic        mstk_we, mstk_re, nastk_we, nastk_re;
    logic [9:0]  mstk_waddr, mstk_raddr;
    logic [31:0] mstk_wdata, mstk_rdata;
    logic [6:0]  mat_sp; // 0..64

    logic [31:0] cur_model_scale, inv_model_scale;
    logic [31:0] sun_eff_x, sun_eff_y, sun_eff_z;
    logic        cur_disable_cull, cur_tex_page;
    logic [5:0]  cur_tex_off_x;
    logic [4:0]  cur_tex_off_y;
    logic [31:0] node_ext1, node_ext2;
    logic [42:0] nastk_rdata;
    wire  [42:0] nastk_wdata = {cur_model_scale[31:2], cur_disable_cull, cur_tex_page,
                                cur_tex_off_x, cur_tex_off_y};
    r3d_sdpram #(.WIDTH(43), .DEPTH(64)) u_nastk (
        .clk   (clk),
        .we    (nastk_we),
        .waddr (mat_sp[5:0]),
        .wdata (nastk_wdata),
        .re    (nastk_re),
        .raddr (mat_sp[5:0]),
        .rdata (nastk_rdata)
    );

    r3d_sdpram #(.WIDTH(32), .DEPTH(1024)) u_mat_stk (
        .clk   (clk),
        .we    (mstk_we),
        .waddr (mstk_waddr),
        .wdata (mstk_wdata),
        .re    (mstk_re),
        .raddr (mstk_raddr),
        .rdata (mstk_rdata)
    );

    // -------------------------------------------------------------------------
    // M20K Traversal Stack (128 deep x 96b = 1 M20K)
    //   [2:0]   kind: 1=POP_MAT, 2=NODE_BODY, 3=PLIST, 4=LOD_SECOND
    //   [26:3]  addr (24-bit word address)
    //   [38:27] aux_idx (12-bit pointer-list index)
    //   [70:39] saved_alpha (FP32)
    //   [94:71] saved_flag_or_aux
    //   [95]    flag (is_model for LOD_SECOND)
    // -------------------------------------------------------------------------
    localparam logic [2:0] FRM_POP_MAT    = 3'd1;
    localparam logic [2:0] FRM_NODE_BODY  = 3'd2;
    localparam logic [2:0] FRM_PLIST      = 3'd3;
    localparam logic [2:0] FRM_LOD_SECOND = 3'd4;

    logic        tstk_we, tstk_re;
    logic [8:0]  tstk_waddr, tstk_raddr;
    logic [95:0] tstk_wdata, tstk_rdata;
    logic [9:0]  trav_sp; // 0..512

    r3d_sdpram #(.WIDTH(96), .DEPTH(512)) u_trav_stk (
        .clk   (clk),
        .we    (tstk_we),
        .waddr (tstk_waddr),
        .wdata (tstk_wdata),
        .re    (tstk_re),
        .raddr (tstk_raddr),
        .rdata (tstk_rdata)
    );

    // -------------------------------------------------------------------------
    // M20K Matrix / Frustum / LOD Scratchpads (2 M20K total)
    //   u_mram_a (32x64):
    //     6'h00..6'h0F : mat bank 0 (cur_mat or tmp_mat)
    //     6'h10..6'h1F : mat bank 1 (tmp_mat or cur_mat)
    //     6'h20..6'h28 : coord_rot[0..8]
    //     6'h2C..6'h2F : lod_ptrs[0..3]
    //     6'h30..6'h37 : frust_p[0..7]
    //     6'h38..6'h3F : lod_tbl[0..7]
    //   u_mram_b (32x32):
    //     5'h00..5'h0F : arg_mat[0..15]
    // -------------------------------------------------------------------------
    logic        mram_a_we, mram_a_re;
    logic [5:0]  mram_a_waddr, mram_a_raddr;
    logic [31:0] mram_a_wdata, mram_a_rdata;
    logic        mram_b_we, mram_b_re;
    logic [4:0]  mram_b_waddr, mram_b_raddr;
    logic [31:0] mram_b_wdata, mram_b_rdata;
    logic        mat_bank;
    logic [31:0] inv_t0, inv_t1, inv_t2;

    logic       mram_a_re_eff;
    logic [5:0] mram_a_raddr_eff;

    r3d_sdpram #(.WIDTH(32), .DEPTH(64)) u_mram_a (
        .clk   (clk),
        .we    (mram_a_we),
        .waddr (mram_a_waddr),
        .wdata (mram_a_wdata),
        .re    (mram_a_re_eff),
        .raddr (mram_a_raddr_eff),
        .rdata (mram_a_rdata)
    );

    r3d_sdpram #(.WIDTH(32), .DEPTH(32)) u_mram_b (
        .clk   (clk),
        .we    (mram_b_we),
        .waddr (mram_b_waddr),
        .wdata (mram_b_wdata),
        .re    (mram_b_re),
        .raddr (mram_b_raddr),
        .rdata (mram_b_rdata)
    );

    // -------------------------------------------------------------------------
    logic vc_bank;
    logic [2:0] sh_src;

    // Viewport projection parameters
    logic [31:0] p00, p11, p02, p12;
    logic [31:0] vp_xf, vp_yf, vp_wf, vp_hf;
    logic [23:0] vp_next_addr, vp_child_addr, vp_mat_base, vp_lod_base;
    logic [2:0]  vp_child_kind;
    logic        vp_next_end;
    logic [11:0] vp_env_idx;
    logic        vp_disabled;
    logic [23:0] color_table_addr;
    logic [31:0] cur_alpha;

    // Helper: map 0..8 -> row-major 3x3 index inside 4x4 matrix
    function automatic logic [3:0] crot_idx(input logic [3:0] k);
        case (k)
            4'd0:    crot_idx = 4'd0;
            4'd1:    crot_idx = 4'd1;
            4'd2:    crot_idx = 4'd2;
            4'd3:    crot_idx = 4'd4;
            4'd4:    crot_idx = 4'd5;
            4'd5:    crot_idx = 4'd6;
            4'd6:    crot_idx = 4'd8;
            4'd7:    crot_idx = 4'd9;
            default: crot_idx = 4'd10;
        endcase
    endfunction

    // Operand source mux codes for ST_FPU_RD1 -> ST_FPU_RD2
    localparam logic [1:0] SRC_IMM = 2'd0;
    localparam logic [1:0] SRC_MA  = 2'd1;
    localparam logic [1:0] SRC_MB  = 2'd2;
    logic [1:0]  fpu_a_src, fpu_b_src;
    logic [31:0] fpu_a_imm, fpu_b_imm;

    // Helper: decode 24-bit culling RAM word address into {region, addr}
    function automatic logic cull_addr_ok(input logic [23:0] a);
        cull_addr_ok = ((a >= 24'h80_0000) && (a < 24'h84_0000)) || (a < 24'h10_0000);
    endfunction
    function automatic logic [1:0] cull_region(input logic [23:0] a);
        cull_region = (a >= 24'h80_0000) ? 2'd1 : 2'd0;
    endfunction
    function automatic logic [22:0] cull_offset(input logic [23:0] a);
        cull_offset = (a >= 24'h80_0000) ? {5'd0, a[17:0]} : {3'd0, a[19:0]};
    endfunction

    function automatic logic [3:0] shared_cnt(input logic [3:0] m);
        shared_cnt = {3'd0, m[0]} + {3'd0, m[1]} + {3'd0, m[2]} + {3'd0, m[3]};
    endfunction

    // -------------------------------------------------------------------------
    // Main FSM
    // -------------------------------------------------------------------------
    typedef enum logic [6:0] {
        ST_IDLE          = 7'd0,
        ST_FPU_WAIT      = 7'd2,
        ST_VP_START      = 7'd3,
        ST_VP_RD         = 7'd4,
        ST_VP_CHECK      = 7'd5,
        ST_VP_PROJ       = 7'd6,
        ST_VP_SPOT       = 7'd7,
        ST_VP_MAT_INIT   = 7'd8,
        ST_MAT_RD        = 7'd9,
        ST_MAT_INV_CALC  = 7'd11,
        ST_MM_STEP       = 7'd12,
        ST_NODE_ENTER    = 7'd15,
        ST_NODE_RD       = 7'd16,
        ST_NODE_DISPATCH = 7'd17,
        ST_NODE_BODY     = 7'd18,
        ST_PUSH_MAT      = 7'd19,
        ST_NODE_XFORM    = 7'd20,
        ST_RESET_MAT     = 7'd21,
        ST_FRUST_CALC    = 7'd22,
        ST_LOD_RD        = 7'd23,
        ST_LOD_CALC      = 7'd24,
        ST_LOD_EVAL      = 7'd25,
        ST_LOD_TBL_RD    = 7'd26,
        ST_LOD_PICK      = 7'd27,
        ST_DESC_PTR      = 7'd28,
        ST_PLIST_RD      = 7'd29,
        ST_TRAV_POP      = 7'd30,
        ST_TRAV_POP_WAIT = 7'd31,
        ST_POP_MAT       = 7'd32,
        ST_POP_MAT_WAIT  = 7'd33,
        ST_MODEL_START   = 7'd34,
        ST_POLY_HDR_RD   = 7'd35,
        ST_POLY_HDR_EVAL = 7'd36,
        ST_POLY_CTBL_RD  = 7'd37,
        ST_POLY_VERT_RD  = 7'd38,
        ST_POLY_VERT_CVT = 7'd39,
        ST_POLY_EMIT_SET = 7'd40,
        ST_TX_VERT       = 7'd42,
        ST_TRI_SETUP     = 7'd43,
        ST_TRI_CLIP      = 7'd45,
        ST_TRI_DIV       = 7'd46,
        ST_TRI_EMIT      = 7'd47,
        ST_POLY_NEXT     = 7'd48,
        ST_VP_NEXT       = 7'd49,
        ST_DONE          = 7'd50,
        ST_FPU_RD1       = 7'd51,
        ST_FPU_RD2       = 7'd52,
        ST_TX_MATRIX     = 7'd53
    } state_t;

    state_t state, fpu_ret, mm_ret;
    assign busy = (state != ST_IDLE);

    // Scratch registers for sequencing
    logic [5:0]  step, sub_step;
    logic [1:0]  mm_i;
    logic [6:0] mm_cycle;
    logic [31:0] mm_product, mm_first, mm_sum;
    // One term per edge. Start each dot with its exact first product,
    // including signed zero, then round each of the three additions.
    logic [31:0] acc, reg_a, reg_b, reg_c, reg_d;
    // Use the matrix multiplier and adder for the four frustum
    // distances. Pair each Z term with either -X or +Y.
    wire frustum = state == ST_FRUST_CALC;
    wire [31:0] plane_term = sub_step[0] ? reg_c :
                             (sub_step[1] ? {~reg_a[31], reg_a[30:0]} : reg_b);
    // Broadcast each right-hand operand to all four rows. Three
    // extra read ports mirror the matrix and use the same registered
    // addresses and product/add order as row zero. A write always
    // targets the opposite page while these ports are reading.
    logic [31:0] rows [1:3], pending_rows [1:3];
    always_ff @(posedge clk) begin
        if (mm_cycle[1:0] == 3) begin
            for (int r = 1; r < 4; r++) pending_rows[r] <= rows[r];
        end else begin
            pending_rows[1] <= pending_rows[2];
            pending_rows[2] <= pending_rows[3];
        end
    end

    // round(2047 / max(1, size)) >= k iff size <= floor(4094 / (2k-1)).
    // A nonzero displacement is at least 1/8, so all scales >= 8 are
    // equivalent. The thresholds also cover zero and unbounded radii.
    function automatic logic [3:0] spot_scale(input logic [15:0] raw);
        if      (raw <= 16'd272)  spot_scale = 4'd8;
        else if (raw <= 16'd314)  spot_scale = 4'd7;
        else if (raw <= 16'd372)  spot_scale = 4'd6;
        else if (raw <= 16'd454)  spot_scale = 4'd5;
        else if (raw <= 16'd584)  spot_scale = 4'd4;
        else if (raw <= 16'd818)  spot_scale = 4'd3;
        else if (raw <= 16'd1364) spot_scale = 4'd2;
        else if (raw <= 16'd4094) spot_scale = 4'd1;
        else                      spot_scale = 4'd0;
    endfunction
    wire [3:0] vp_scale = spot_scale(mem_rdata[31:16]);

    logic [23:0] cur_vp_addr, cur_node_addr, cur_plist_addr;
    logic [11:0] cur_plist_idx;
    logic        node_body_resume;
    logic [31:0] node_w [0:7];
    logic [31:0] lod_scale, cull_r, blend_r, node_alpha_val, saved_alpha_tmp;
    logic [1:0]  mlod;
    logic        no_lod_tbl, is_inv_mat, mat_is_env, mat_to_reset;
    logic        lod_is_model;
    logic [23:0] lod_child_ptr;

    // Model / polygon / vertex state
    logic [23:0] model_addr;
    logic        model_is_vrom;
    logic [23:0] model_max_words;
    logic [23:0] poly_pos;
    assign tstk_re    = (state == ST_TRAV_POP) && (trav_sp != 10'd0);
    assign tstk_raddr = trav_sp[8:0] - 9'd1;
    // After priming word 0, stream the rest of the matrix one word
    // per clock. The previous word goes to the separate matrix RAM.
    assign mstk_re    = state == ST_POP_MAT || (state == ST_POP_MAT_WAIT && step != 15);
    assign mstk_raddr = {mat_sp[5:0], state == ST_POP_MAT ? 4'd0 : step[3:0] + 4'd1};
    assign nastk_we   = mstk_we && (step == 6'd15);
    assign nastk_re   = (state == ST_POP_MAT);

    logic [31:0] poly_hdr [0:6];
    logic [2:0]  poly_nverts, poly_nshared, poly_vidx;
    logic        poly_flip_pass;
    logic [7:0]  poly_r, poly_g, poly_b, poly_orig_a;
    logic [31:0] poly_alpha_f, poly_tex_np;
    logic [3:0] u_shift, v_shift;
    logic [31:0] poly_fnorm [0:2];
    logic [31:0] poly_vfnorm [0:2]; // view-space face normal
    logic        poly_match_pass;

    // Convert header and vertex words as the geometry port returns them.
    // The top 24 bits are exact binary fractions. The normal bytes use
    // (2*s+1)/255, except for unsigned fixed shade with specular enabled.
    logic reading_header, last_polygon;
    logic [31:0] tx_tex_np;
    wire hdr_word = reading_header && mem_ack;
    wire header_last = hdr_word && step == 6'd6;
    wire tex_word = hdr_word && step == 6'd5;
    wire attr_word = state == ST_POLY_VERT_CVT && mem_ack;
    wire alpha_word = state == ST_POLY_VERT_RD && sub_step == 0 && sh_src == 0;
    wire [8:0] attr_byte = alpha_word ? {1'b0, poly_orig_a} :
        ((!poly_hdr[1][3] && poly_hdr[0][7]) ? {1'b0, mem_rdata[7:0]} :
                                              {mem_rdata[7:0], 1'b1});
    logic [31:0] fraction, attr_raw, attr_scaled, alpha_scaled, position;
    r3d_fixed_float position_or_header (
        .clk, .data(mem_rdata[31:8]), .is_signed(!tex_word),
        .fractional_bits(tex_word ? (step15 ? 5'd14 : 5'd12)
                        : hdr_word ? 5'd22
                                   : (step15 ? 5'd11 : 5'd7)),
        .q(fraction));
    r3d_fixed_float #(.W(9)) normal_or_alpha (
        .clk, .data(attr_byte), .is_signed(1'b1), .fractional_bits(5'd0), .q(attr_raw));
    r3d_fp32_lane #(.MUL(1)) mul_attr (.clk, .a(attr_raw), .b(F32_INV255), .q(attr_scaled));
    r3d_fp32_lane #(.MUL(1)) mul_alpha (.clk, .a(attr_scaled), .b(cur_alpha), .q(alpha_scaled));

    logic [1:0] hdr_valid;
    logic [2:0] hdr_index [0:1];
    logic [3:0] alpha_valid;
    logic [2:0] attr_valid;
    logic [1:0] dst_index [0:2];
    logic [1:0] axis [0:2];
    always_ff @(posedge clk) begin
        hdr_valid   <= rst ? '0 : {hdr_valid[0], hdr_word};
        attr_valid  <= rst ? '0 : {attr_valid[1:0], attr_word && step < 3};
        alpha_valid <= rst ? '0 : {alpha_valid[2:0], alpha_word};
        hdr_index[0] <= step[2:0];
        hdr_index[1] <= hdr_index[0];
        dst_index[0] <= poly_vidx[1:0];
        dst_index[1] <= dst_index[0];
        dst_index[2] <= dst_index[1];
        axis[0] <= step[1:0];
        axis[1] <= axis[0];
        axis[2] <= axis[1];
        position <= fraction;
        if (hdr_valid[1]) begin
            for (int i = 0; i < 3; ++i)
                if (hdr_index[1] == 3'(i+1)) poly_fnorm[i] <= fraction;
            if (hdr_index[1] == 3'd5) poly_tex_np <= fraction;
        end
        if (alpha_valid[3]) poly_alpha_f <= alpha_scaled;
    end

    // Two polygon pages with a separate RAM for each field. Shared
    // vertices copy in one clock. Preserve their original raw UVs for
    // polygons that use a different texture scale.
    wire shared_read = state == ST_POLY_VERT_RD && sub_step == 0 &&
                       sh_src < 4 && poly_hdr[0][{3'd0, sh_src[1:0]}];
    wire tx_read = state == ST_TX_VERT && !sub_step[0] && sub_step[5:1] < {2'd0, poly_nverts};
    wire [2:0] read_addr = shared_read ? {~vc_bank, sh_src[1:0]} : {vc_bank, sub_step[2:1]};
    logic [31:0] vertex [0:7];
    logic copy_q, copy_zero;
    logic [1:0] copy_index;
    logic [2:0] prev_count;
    always_ff @(posedge clk) begin
        if (rst) prev_count <= 3'd0;
        else if (state == ST_POLY_NEXT) prev_count <= poly_nverts;
        copy_q <= !rst && shared_read;
        copy_zero <= sh_src >= prev_count;
        copy_index <= poly_vidx[1:0];
    end
    for (genvar f = 0; f < 8; ++f) begin : gen_vram
        logic fresh;
        logic [31:0] value;
        wire [31:0] copied = copy_zero ? F32_ZERO : vertex[f];
        if (f < 3) begin : pos
            assign fresh = attr_valid[2] && axis[2] == 2'(f);
            assign value = copy_q ? copied : position;
        end else if (f < 6) begin : norm
            assign fresh = attr_valid[2] && axis[2] == 2'(f-3);
            assign value = !poly_hdr[1][3] ? poly_fnorm[f-3] : (copy_q ? copied : attr_scaled);
        end else if (f == 6) begin : fixed_shade
            assign fresh = attr_valid[2] && axis[2] == 0;
            assign value = copy_q ? copied : ((!poly_hdr[1][3] && poly_hdr[1][5]) ? attr_scaled : F32_ZERO);
        end else begin : uv
            assign fresh = attr_word && step == 6'd3;
            assign value = copy_q ? copied : mem_rdata;
        end
        r3d_sdpram #(.WIDTH(32), .DEPTH(8), .RAM_STYLE("MLAB, no_rw_check")) u_bank (
            .clk, .we(fresh || copy_q), .waddr({vc_bank, copy_q ? copy_index : (f == 7 ? poly_vidx[1:0] : dst_index[2])}),
            .wdata(value), .re(shared_read || tx_read), .raddr(read_addr), .rdata(vertex[f])
        );
    end

    // Transformed-vertex flags only (coords/attrs live in u_cl_ram[9'h100..9'h13F])
    logic [4:0]  tv_inp [0:3];
    logic [3:0]  tv_pos_w, tv_bf_pos, tv_bf_neg;
    // The second orientation negates every term in the face dot
    // products. With round-to-nearest a strictly negative finite dot
    // becomes strictly positive. If all vertices agree, both halves
    // of a quad would take the pre-clip backface cull. Keep both
    // passes for zero, exceptional values and mixed orientations.
    wire repeat_orientation = poly_flip_pass &&
                              !(&tv_bf_neg[2:0] && (poly_nverts == 3 || tv_bf_neg[3]));
    logic [31:0] flat_sun_f, flat_spec_rz;
    logic [1:0]  tri_idx; // 0 = (0,1,2), 1 = (0,2,3)

    // Two eight-vertex clip banks at 0..15 and four transformed
    // polygon vertices at 16..19. A vertex occupies nine field RAMs.
    typedef struct packed {
        logic [31:0] cx, cy, cw, vz, u, v, sh, fd, lb;
    } cvert_t;
    cvert_t cl_prv_v, cl_cur_v;
    logic        cl_ram_re;
    logic [4:0]  cl_ram_raddr;
    logic        cl_bank;
    logic        cl_fast;
    logic [2:0]  cl_plane;
    logic [3:0]  cl_nin, cl_nout, cl_i, cl_f, cl_emitted;
    logic [31:0] cl_t;

    // Keep the current vertex on the RAM outputs until the edge is
    // finished. Forward inside vertices in one cycle. Intersections write
    // one independently rounded attribute per cycle to the other bank.
    logic [31:0] cl_fields [0:8];
    assign cl_cur_v = {cl_fields[0], cl_fields[1], cl_fields[2], cl_fields[3], cl_fields[4],
                       cl_fields[5], cl_fields[6], cl_fields[7], cl_fields[8]};
    wire copying = state == ST_TRI_CLIP && sub_step == 6'd40;
    wire lerping = state == ST_TRI_CLIP && sub_step == 6'd28;
    logic [31:0] cl_lerp;
    logic [8:0] tx_we;
    logic [31:0] tx_data [0:8];
    logic [1:0] tx_index [0:8];
    for (genvar f = 0; f < 9; ++f) begin : gen_clip_ram
        wire put = lerping && cl_f == 4'(f+3);
        wire [31:0] value = f == 2 && cl_plane == 0 ? R3D_NEAR_PLANE : cl_lerp;
        r3d_sdpram #(.WIDTH(32), .DEPTH(32), .RAM_STYLE("MLAB, no_rw_check")) u_bank (
            .clk, .we(tx_we[f] || copying || put),
            .waddr(tx_we[f] ? {3'b100, tx_index[f]} : {1'b0, ~cl_bank, cl_nout[2:0]}),
            .wdata(tx_we[f] ? tx_data[f] : (copying ? cl_fields[f] : value)),
            .re(cl_ram_re), .raddr(cl_ram_raddr), .rdata(cl_fields[f])
        );
    end

    // Vertices arrive on consecutive clocks. Read W at 0..2, X and Y
    // at 7..9, and the unchanged attributes at 11..13. All operations
    // round separately, in the same order as the scalar transform.
    logic [31:0] inv, inv_q [0:3];
    logic [31:0] unit_y, scaled_y;
    r3d_svert_t projected;
    logic quad_prepared;
    // The projected fourth vertex emerges on the first emit clock.
    // Only the projection pipeline advances under backpressure. The
    // other fields stay on the clip RAM outputs through TRI_SETUP.
    logic [31:0] fourth_x, fourth_y, fourth_iw;
    always_ff @(posedge clk) begin
        if (state == ST_TRI_EMIT && !tri_valid && quad_prepared) begin
            fourth_x  <= projected.sx;
            fourth_y  <= projected.sy;
            fourth_iw <= projected.inv_w;
        end
    end
    r3d_rcp_pipe divide (.clk, .a(cl_fields[2]), .q(inv));
    always_ff @(posedge clk) begin
        inv_q[0] <= inv;
        for (int i = 1; i < 4; ++i) inv_q[i] <= inv_q[i-1];
    end
    // Matrix composition and screen projection are disjoint states.
    // Reuse three product/sum pairs for the two perspective divides
    // and X viewport scale. Keep both roundings at each step.
    wire projecting = state == ST_TRI_DIV;
    wire [31:0] div_a[1:3], div_b[1:3];
    assign div_a[1] = cl_fields[0];
    assign div_a[2] = cl_fields[1];
    assign div_a[3] = rows[1];
    assign div_b[1] = inv;
    assign div_b[2] = inv;
    assign div_b[3] = vp_wf;
    for (genvar r = 1; r < 4; r++) begin : gen_mm_row
        logic [31:0] value, product, first;
        r3d_sdpram #(.WIDTH(32), .DEPTH(64), .RAM_STYLE("M20K, no_rw_check")) mirror (
            .clk, .we(mram_a_we), .waddr(mram_a_waddr), .wdata(mram_a_wdata),
            .re(state == ST_MM_STEP && mram_a_re),
            .raddr({mram_a_raddr[5:2], 2'(r)}), .rdata(value));
        r3d_fp32_lane #(.MUL(1)) mul (.clk, .a(projecting ? div_a[r] : value),
                                     .b(projecting ? div_b[r] : mram_b_rdata), .q(product));
        always_ff @(posedge clk) first <= product;
        wire [31:0] biased = r == 3 ? product : f32_exp_sub(product, 5'd1);
        wire [31:0] offset = r == 3 ? vp_xf : F32_HALF;
        r3d_fp32_lane add (.clk, .a(projecting ? biased : mm_cycle[1:0] == 0 ? first : rows[r]),
                           .b(projecting ? offset : product), .q(rows[r]));
    end
    assign unit_y = rows[2];
    assign projected.sx = rows[3];
    r3d_fp32_lane #(.MUL(1)) scale_y (.clk, .a(unit_y), .b(vp_hf), .q(scaled_y));
    r3d_fp32_lane shift_y (.clk, .a(scaled_y), .b(vp_yf), .q(projected.sy));
    assign projected.inv_w    = inv_q[3];
    assign projected.view_z   = cl_fields[3];
    assign projected.u        = cl_fields[4];
    assign projected.v        = cl_fields[5];
    assign projected.shade    = cl_fields[6];
    assign projected.face_dot = cl_fields[7];
    assign projected.lod_base = cl_fields[8];

    function automatic logic f32_in_plane(input cvert_t v, input logic [2:0] p);
        case (p)
            3'd0:    f32_in_plane = !v.cw[31] && (v.cw >= R3D_NEAR_PLANE);
            3'd1:    f32_in_plane = !v.cw[31] && (!v.cx[31] || (v.cx[30:0] <= v.cw[30:0])); // cx >= -cw
            3'd2:    f32_in_plane = !v.cw[31] && ( v.cx[31] || (v.cx[30:0] <= v.cw[30:0])); // cx <=  cw
            3'd3:    f32_in_plane = !v.cw[31] && (!v.cy[31] || (v.cy[30:0] <= v.cw[30:0])); // cy >= -cw
            default: f32_in_plane = !v.cw[31] && ( v.cy[31] || (v.cy[30:0] <= v.cw[30:0])); // cy <=  cw
        endcase
    endfunction

    function automatic logic [31:0] cvert_get(input cvert_t v, input logic [3:0] f);
        case (f)
            4'd0:    cvert_get = v.cx;
            4'd1:    cvert_get = v.cy;
            4'd2:    cvert_get = v.cw;
            4'd3:    cvert_get = v.vz;
            4'd4:    cvert_get = v.u;
            4'd5:    cvert_get = v.v;
            4'd6:    cvert_get = v.sh;
            4'd7:    cvert_get = v.fd;
            default: cvert_get = v.lb;
        endcase
    endfunction

    // Current viewport scratch
    logic [31:0] vp_cv, vp_cw, vp_io, vp_jo;

    // FP32 helper tasks
    // Load the affine matrix once per model. The traversal engine owns
    // mram_a again as soon as the last element has been sampled.
    logic [31:0] tx_mat [0:14];
    wire tx_load = state == ST_TX_MATRIX;
    assign mram_a_re_eff    = tx_load || mram_a_re;
    assign mram_a_raddr_eff = tx_load ? {1'b0, mat_bank, sub_step[3:0]} : mram_a_raddr;

    for (genvar i = 0; i < 15; ++i) begin : gen_tx_mat
        if ((i % 4) != 3) begin : gen_element
            always_ff @(posedge clk)
                if (tx_load && sub_step == 6'(i + 1)) tx_mat[i] <= mram_a_rdata;
        end
    end

    // The same three dot products handle face normals, positions and
    // smooth normals. Translation only applies to the position result.
    // Use the vertex RAM read cycle to launch the face normal. It
    // reaches dot_face before the first translated position is ready.
    wire face = state == ST_TX_VERT && sub_step == 0;
    // Fetch a vertex on every even clock. Position and normal launch
    // on consecutive edges using the same dot products. The corresponding
    // output fields land in independent banks at fixed offsets.
    wire transforming = state == ST_TX_VERT;
    wire normal_src = face || !sub_step[0];
    wire [31:0] nx = face ? poly_fnorm[0] : vertex[3];
    wire [31:0] ny = face ? poly_fnorm[1] : vertex[4];
    wire [31:0] nz = face ? poly_fnorm[2] : vertex[5];
    wire [31:0] tx_x = normal_src ? {nx[31] ^ poly_flip_pass, nx[30:0]} : vertex[0];
    wire [31:0] tx_y = normal_src ? {ny[31] ^ poly_flip_pass, ny[30:0]} : vertex[1];
    wire [31:0] tx_z = normal_src ? {nz[31] ^ poly_flip_pass, nz[30:0]} : vertex[2];
    logic [31:0] rotated [0:2], translated [0:2];
    for (genvar i = 0; i < 3; ++i) begin : gen_tx_row
        r3d_dot3 dot (.clk, .ax(tx_mat[i]), .ay(tx_mat[4+i]), .az(tx_mat[8+i]),
                      .bx(tx_x), .by(tx_y), .bz(tx_z), .q(rotated[i]));
        r3d_fp32_lane translate (.clk, .a(rotated[i]), .b(tx_mat[12+i]), .q(translated[i]));
    end

    logic [31:0] sun, spec_z, spec_twice, spec_rz;
    r3d_dot3 dot_sun (.clk, .ax(sun_eff_x), .ay(sun_eff_y), .az(sun_eff_z),
                      .bx(rotated[0]), .by(rotated[1]), .bz(rotated[2]), .q(sun));
    // For Step 1.5 scaled models, fsViewNormal = rotated / modelScale.
    // sun = dot(sun_dir / modelScale, rotated) already carries one 1/modelScale factor;
    // multiply poly_vfnorm[2] by inv_model_scale to get the second factor for R.z.
    logic [31:0] vfnorm_z_scaled;
    r3d_fp32_lane #(.MUL(1)) scale_vfnz (.clk, .a(poly_vfnorm[2]), .b(inv_model_scale), .q(vfnorm_z_scaled));
    r3d_fp32_lane #(.MUL(1)) spec_mul (.clk, .a(sun), .b(vfnorm_z_scaled), .q(spec_z));
    // Keep the pipeline stage without spending a DSP on a power of two.
    always_ff @(posedge clk) spec_twice <= r3d_float::fp32_twice(spec_z);
    r3d_fp32_lane spec_sub (.clk, .a(spec_twice), .b({~vp_cfg.sun_dir_z[31], vp_cfg.sun_dir_z[30:0]}), .q(spec_rz));

    logic [31:0] px, py, pzx, pzy, clip_x, clip_y, face_dot, lod, lod_bias;
    r3d_fp32_lane #(.MUL(1)) proj_x (.clk, .a(p00), .b(translated[0]), .q(px));
    r3d_fp32_lane #(.MUL(1)) proj_y (.clk, .a(p11), .b(translated[1]), .q(py));
    r3d_fp32_lane #(.MUL(1)) proj_zx (.clk, .a(p02), .b(translated[2]), .q(pzx));
    r3d_fp32_lane #(.MUL(1)) proj_zy (.clk, .a(p12), .b(translated[2]), .q(pzy));
    r3d_fp32_lane proj_cx (.clk, .a(px), .b(pzx), .q(clip_x));
    r3d_fp32_lane proj_cy (.clk, .a(py), .b(pzy), .q(clip_y));
    r3d_dot3 dot_face (.clk, .ax(translated[0]), .ay(translated[1]), .az(translated[2]),
                       .bx(poly_vfnorm[0]), .by(poly_vfnorm[1]), .bz(poly_vfnorm[2]), .q(face_dot));
    r3d_fp32_lane #(.MUL(1)) mul_lod (.clk, .a(face_dot), .b({~vp_cfg.cota[31], vp_cfg.cota[30:0]}), .q(lod));
    r3d_fp32_lane #(.MUL(1)) mul_bias (.clk, .a(lod), .b(tx_tex_np), .q(lod_bias));

    // Unsigned 16-bit texel coordinates and the power-of-two scale are
    // exact in FP32. Normalize once and adjust the exponent directly.
    function automatic logic [31:0] uv_float(input logic [15:0] uv, input logic [3:0] scale);
        logic [3:0] hi;
        logic [15:0] mag;
        logic [7:0] exponent;
        hi = 4'd0;
        for (int i = 0; i < 16; ++i)
            if (uv[i]) hi = 4'(i);
        mag = uv << (4'd15 - hi);
        exponent = 8'd127 + {4'd0, hi} - {4'd0, scale};
        uv_float = (uv == 16'd0) ? 32'd0 : {1'b0, exponent, mag[14:0], 8'd0};
    endfunction
    wire [31:0] uv_scaled = uv_float(sub_step[0] ? vertex[7][31:16] : vertex[7][15:0],
                                     sub_step[0] ? u_shift : v_shift);
    wire [31:0] tx_value [0:8];
    assign tx_value[0] = clip_x;
    assign tx_value[1] = clip_y;
    assign tx_value[2] = {~translated[2][31], translated[2][30:0]};
    assign tx_value[3] = translated[2];
    assign tx_value[4] = tri_out.textured ? uv_scaled : F32_ZERO;
    assign tx_value[5] = tx_value[4];
    assign tx_value[6] = tri_out.smooth_shading ? sun : (tri_out.fixed_shading ? vertex[6] : flat_sun_f);
    assign tx_value[7] = face_dot;
    assign tx_value[8] = tri_out.textured ? lod_bias : F32_ZERO;

    // Position at 1, translation at 5, clip coordinates at 7 and
    // face dot at 8. Normal at 2, smooth sun at 8. A fixed shade must
    // be sampled at 2 while this vertex is still on the RAM outputs.
    localparam int TX_TIME [0:8] = '{7, 7, 5, 5, 1, 2, 8, 8, 10};
    for (genvar f = 0; f < 9; ++f) begin : gen_tx_write
        wire [5:0] delay = f == 6 && tri_out.fixed_shading ? 6'd2 : 6'(TX_TIME[f]);
        wire [5:0] offset = sub_step - delay;
        assign tx_we[f] = transforming && !offset[0] && offset[5:1] < {2'd0, poly_nverts};
        assign tx_index[f] = offset[2:1];
        assign tx_data[f] = tx_value[f];
    end

    // Delay W for the two clocks between translation and clip X/Y.
    logic [31:0] tx_w, tx_w_q;
    always_ff @(posedge clk) begin
        tx_w <= tx_value[2];
        tx_w_q <= tx_w;
    end

    task automatic call_fpu(
        input r3d_fp32_op_t op_i,
        input logic [31:0]  a_i,
        input logic [31:0]  b_i,
        input state_t       ret_i
    );
        fpu_start <= 1'b1;
        fpu_op    <= op_i;
        fpu_a     <= a_i;
        fpu_b     <= b_i;
        fpu_ret   <= ret_i;
        state     <= ST_FPU_WAIT;
    endtask

    task automatic call_fpu_m(
        input r3d_fp32_op_t op_i,
        input logic [1:0]   a_src_i,
        input logic [31:0]  a_imm_i,
        input logic [1:0]   b_src_i,
        input logic [31:0]  b_imm_i,
        input logic [5:0]   ma_addr_i,
        input logic [4:0]   mb_addr_i,
        input state_t       ret_i
    );
        fpu_op    <= op_i;
        fpu_a_src <= a_src_i;
        fpu_a_imm <= a_imm_i;
        fpu_b_src <= b_src_i;
        fpu_b_imm <= b_imm_i;
        fpu_ret   <= ret_i;
        if (a_src_i == SRC_MA || b_src_i == SRC_MA) begin
            mram_a_re    <= 1'b1;
            mram_a_raddr <= ma_addr_i;
        end
        if (a_src_i == SRC_MB || b_src_i == SRC_MB) begin
            mram_b_re    <= 1'b1;
            mram_b_raddr <= mb_addr_i;
        end
        state <= ST_FPU_RD1;
    endtask

    task automatic call_mem(
        input logic [1:0]  reg_i,
        input logic [22:0] addr_i,
        input state_t      ret_i
    );
        mem_req    <= 1'b1;
        mem_region <= reg_i;
        mem_addr   <= addr_i;
        // A read state consumes the word on the acknowledgement edge
        // and can issue its successor on the same edge.
        state      <= ret_i;
    endtask

    // FP32 compare helpers (active right after ST_FPU_WAIT of FP32_CMP)
    logic fcmp_lt, fcmp_gt;
    assign fcmp_lt = fpu_cmp[0];
    assign fcmp_gt = fpu_cmp[2];

    // Convenience: map vertex index for active triangle
    function automatic logic [1:0] tri_vmap(input logic t_idx, input logic [1:0] k);
        if (!t_idx) tri_vmap = k;
        else        tri_vmap = (k == 2'd0) ? 2'd0 : ((k == 2'd1) ? 2'd2 : 2'd3);
    endfunction

    // Lerp A + (B-A)*t with the same three rounding points as the FPU.
    wire [31:0] cl_a_val = cvert_get(cl_prv_v, cl_f);
    wire [31:0] cl_b_val = cvert_get(cl_cur_v, cl_f);
    logic [31:0] cl_a_q, cl_a_qq, cl_diff;
    always_ff @(posedge clk) begin
        cl_a_q <= cl_a_val;
        cl_a_qq <= cl_a_q;
    end
    r3d_fp32_lane lerp_diff (.clk, .a(cl_b_val), .b({~cl_a_val[31], cl_a_val[30:0]}), .q(cl_diff));
    // Clipping, matrix products and frustum tests never overlap.
    // The last two stages of A + (B-A)*t use row zero's existing
    // multiplier and adder, with exactly the same rounding points.
    wire lerp = state == ST_TRI_CLIP;
    r3d_fp32_lane #(.MUL(1)) mm_mul (
        .clk, .a(lerp ? cl_diff : mram_a_rdata),
        .b(lerp ? cl_t : frustum ? plane_term : mram_b_rdata), .q(mm_product));
    always_ff @(posedge clk) mm_first <= mm_product;
    r3d_fp32_lane mm_add (
        .clk, .a(lerp ? cl_a_qq : (frustum || mm_cycle[1:0] == 0) ? mm_first : mm_sum),
        .b(mm_product), .q(mm_sum));
    assign cl_lerp = mm_sum;

    always_comb begin
        logic [3:0] p_idx;
        logic [5:0] rf;
        logic [3:0] ev;
        logic [1:0] vi_rd;
        p_idx        = 4'd0;
        rf           = 6'd0;
        ev           = 4'd0;
        vi_rd        = 2'd0;
        cl_ram_re    = 1'b0;
        cl_ram_raddr = 5'd0;
        if (state == ST_TX_VERT) begin
            // W reaches the three first vertices at 5, 7 and 9.
            // Read W in the last six clocks of the transform, leaving
            // its reciprocal ready for X/Y at division step 7. Clipped
            // triangles and the second half of a quad start at step 0.
            rf = sub_step - {2'd0, poly_nverts, 1'b0} - 6'd3;
            cl_ram_re = rf < {3'd0, poly_nverts};
            cl_ram_raddr = {3'b100, rf[1:0]};
        end else if (state == ST_TRI_CLIP) begin
            // Start the chain with the closing edge. The first plane
            // reads the transformed vertices directly. Subsequent planes
            // consume the compacted list in the previous output bank.
            cl_ram_re = sub_step <= 1 || (sub_step == 50 && cl_i + 4'd1 < cl_nin);
            if (sub_step == 0) p_idx = cl_nin - 4'd1;
            else if (sub_step == 50) p_idx = cl_i + 4'd1;
            cl_ram_raddr = cl_plane == 0 ? {3'b100, tri_vmap(tri_idx[0], p_idx[1:0])} :
                                           {1'b0, cl_bank, p_idx[2:0]};
        end else if (state == ST_TRI_DIV) begin
            case (sub_step)
                6'd0, 6'd7, 6'd11: begin cl_ram_re = 1'b1; vi_rd = 2'd0; end
                6'd1, 6'd8, 6'd12: begin cl_ram_re = 1'b1; vi_rd = 2'd1; end
                6'd2, 6'd9, 6'd13: begin cl_ram_re = 1'b1; vi_rd = 2'd2; end
                default: ;
            endcase
            ev = vi_rd == 2'd0 ? 4'd0 : cl_emitted + {2'd0, vi_rd};
            cl_ram_raddr = cl_fast ? {1'b1, 2'b00, tri_vmap(tri_idx[0], vi_rd)} :
                                     {1'b0, cl_bank, ev[2:0]};
            if (quad_prepared && (sub_step == 10 || sub_step == 14)) begin
                cl_ram_re = 1'b1;
                cl_ram_raddr = 5'b10011;
            end
        end
    end

    // Helper: push traversal stack frame
    task automatic tstk_push(input logic [95:0] entry);
        tstk_we    <= 1'b1;
        tstk_waddr <= trav_sp[8:0];
        tstk_wdata <= entry;
        trav_sp    <= trav_sp + 10'd1;
    endtask

    always_ff @(posedge clk) begin
        if (rst) begin
            state             <= ST_IDLE;
            done              <= 1'b0;
            found_overlay     <= 1'b0;
            found_layered     <= 1'b0;
            reading_header    <= 1'b0;
            mem_req           <= 1'b0;
            mem_region        <= 2'd0;
            mem_addr          <= 23'd0;
            fpu_start         <= 1'b0;
            fpu_op            <= FP32_ADD;
            fpu_a             <= 32'd0;
            fpu_b             <= 32'd0;
            vp_valid          <= 1'b0;
            vp_cfg            <= '0;
            tri_valid         <= 1'b0;
            tri_out           <= '0;
            mstk_we           <= 1'b0;
            mstk_waddr        <= 10'd0;
            mstk_wdata        <= 32'd0;
            tstk_we           <= 1'b0;
            tstk_waddr        <= 9'd0;
            tstk_wdata        <= 96'd0;
            mram_a_we         <= 1'b0;
            mram_a_re         <= 1'b0;
            mram_a_waddr      <= 6'd0;
            mram_a_raddr      <= 6'd0;
            mram_a_wdata      <= 32'd0;
            mram_b_we         <= 1'b0;
            mram_b_re         <= 1'b0;
            mram_b_waddr      <= 5'd0;
            mram_b_raddr      <= 5'd0;
            mram_b_wdata      <= 32'd0;
            mat_bank          <= 1'b0;
            inv_t0            <= 32'd0;
            inv_t1            <= 32'd0;
            inv_t2            <= 32'd0;
            fpu_a_src         <= SRC_IMM;
            fpu_b_src         <= SRC_IMM;
            fpu_a_imm         <= 32'd0;
            fpu_b_imm         <= 32'd0;
            vc_bank           <= 1'b0;
            sh_src            <= 3'd0;
            mat_sp            <= 7'd0;
            trav_sp           <= 10'd0;
            dbg_nodes_visited <= 32'd0;
            dbg_nodes_culled  <= 32'd0;
            dbg_tris_out      <= 32'd0;
            color_table_addr  <= 24'h000400;
            cur_alpha         <= F32_ONE;
            cur_model_scale   <= F32_ONE;
            inv_model_scale   <= F32_ONE;
            sun_eff_x         <= F32_ZERO;
            sun_eff_y         <= F32_ZERO;
            sun_eff_z         <= F32_ZERO;
            cur_disable_cull  <= 1'b0;
            cur_tex_page      <= 1'b0;
            cur_tex_off_x     <= 6'd0;
            cur_tex_off_y     <= 5'd0;
            node_ext1         <= 32'd0;
            node_ext2         <= 32'd0;
            step              <= 6'd0;
            sub_step          <= 6'd0;
            mm_i              <= 2'd0;
            mm_cycle          <= 7'd0;
            acc               <= 32'd0;
            reg_a             <= 32'd0;
            reg_b             <= 32'd0;
            reg_c             <= 32'd0;
            reg_d             <= 32'd0;
            node_body_resume  <= 1'b0;
            vp_child_kind     <= 3'd0;
            vp_next_end       <= 1'b0;
            poly_flip_pass    <= 1'b0;
            quad_prepared     <= 1'b0;
            poly_match_pass   <= 1'b0;
            no_lod_tbl        <= 1'b0;
            is_inv_mat        <= 1'b0;
            mat_is_env        <= 1'b0;
            mat_to_reset      <= 1'b0;
            lod_is_model      <= 1'b0;
            cur_vp_addr       <= 24'd0;
            cur_node_addr     <= 24'd0;
            cur_plist_addr    <= 24'd0;
            cur_plist_idx     <= 12'd0;
            cl_bank           <= 1'b0;
            cl_fast           <= 1'b0;
            cl_plane          <= 3'd0;
            cl_nin            <= 4'd0;
            cl_nout           <= 4'd0;
            cl_i              <= 4'd0;
            cl_f              <= 4'd0;
            cl_emitted        <= 4'd0;
            cl_prv_v          <= '0;
            tri_idx           <= 2'd0;
            mlod              <= 2'd0;
            tv_pos_w          <= 4'd0;
            tv_bf_pos         <= 4'd0;
            for (int i = 0; i < 4; i++) tv_inp[i] <= 5'd0;
        end else begin
            done      <= 1'b0;
            vp_valid  <= 1'b0;
            mstk_we   <= 1'b0;
            tstk_we   <= 1'b0;
            mram_a_we <= 1'b0;
            mram_b_we <= 1'b0;
            // The final orientation consumes the face normal at
            // sub-step 0. While the vertices transform, clip and
            // project, stream the next seven header words into the
            // vacated registers. Wait for any tail in ST_POLY_HDR_RD.
            if (!last_polygon &&
                ((state == ST_TX_VERT && !poly_flip_pass && sub_step == 0) ||
                 (state == ST_POLY_NEXT && (!poly_match_pass || poly_flip_pass)))) begin
                mem_req <= 1'b1;
                mem_region <= model_is_vrom ? 2'd3 : 2'd2;
                mem_addr <= model_addr[22:0] + poly_pos[22:0];
                reading_header <= 1'b1;
                step <= 0;
            end else if (hdr_word) begin
                poly_hdr[step[2:0]] <= mem_rdata;
                if (header_last) begin
                    reading_header <= 1'b0;
                    mem_req <= 1'b0;
                end else begin
                    step <= step + 6'd1;
                    mem_addr <= mem_addr + 23'd1;
                end
            end
            if (!EXT_FPU || state != ST_FPU_WAIT || fpu_gnt) fpu_start <= 1'b0;

            unique case (state)
                ST_IDLE: begin
                    mem_req   <= 1'b0;
                    tri_valid <= 1'b0;
                    if (start) begin
                        found_overlay     <= 1'b0;
                        found_layered     <= 1'b0;
                        dbg_nodes_visited <= 32'd0;
                        dbg_nodes_culled  <= 32'd0;
                        dbg_tris_out      <= 32'd0;
                        color_table_addr  <= 24'h000400;
                        cur_vp_addr       <= R3D_VP_ROOT;
                        state             <= ST_VP_START;
                    end
                end

                ST_FPU_RD1: begin
                    mram_a_re <= 1'b0;
                    mram_b_re <= 1'b0;
                    state     <= ST_FPU_RD2;
                end

                ST_FPU_RD2: begin
                    fpu_start <= 1'b1;
                    fpu_a     <= (fpu_a_src == SRC_MA) ? mram_a_rdata :
                                 (fpu_a_src == SRC_MB) ? mram_b_rdata : fpu_a_imm;
                    fpu_b     <= (fpu_b_src == SRC_MA) ? mram_a_rdata :
                                 (fpu_b_src == SRC_MB) ? mram_b_rdata : fpu_b_imm;
                    state     <= ST_FPU_WAIT;
                end

                ST_FPU_WAIT: begin
                    if (fpu_fin) begin
                        state <= fpu_ret;
                    end
                end

                // =============================================================
                // Viewport list walk
                // =============================================================
                // Keep vp_cfg stable until the rasterizer has consumed
                // the previous notification at its triangle boundary.
                ST_VP_START: if (!vp_hold) begin
                    if ((cur_vp_addr == 24'd0) || !cull_addr_ok(cur_vp_addr)) begin
                        state <= ST_DONE;
                    end else begin
                        cur_model_scale  <= F32_ONE;
                        inv_model_scale  <= F32_ONE;
                        cur_disable_cull <= 1'b0;
                        cur_tex_page     <= 1'b0;
                        cur_tex_off_x    <= 6'd0;
                        cur_tex_off_y    <= 5'd0;
                        step <= 6'd0;
                        call_mem(cull_region(cur_vp_addr), cull_offset(cur_vp_addr), ST_VP_RD);
                    end
                end

                ST_VP_RD: if (mem_ack) begin
                    mem_req <= 1'b0;
                    // Read words 0x00..0x25 directly into viewport registers
                    case (step)
                        6'h00: begin
                            vp_cfg.priority_lvl <= mem_rdata[4:3];
                            vp_disabled         <= mem_rdata[5];
                        end
                        6'h01: begin vp_next_addr <= mem_rdata[23:0]; vp_next_end <= (mem_rdata == 32'h0100_0000); end
                        6'h02: begin vp_child_addr <= mem_rdata[23:0]; vp_child_kind <= {mem_rdata[26], 1'b0, mem_rdata[24]}; end
                        6'h03: vp_cfg.cota   <= mem_rdata;
                        6'h04: vp_cfg.sun_dir_z <= {~mem_rdata[31], mem_rdata[30:0]};
                        6'h05: vp_cfg.sun_dir_x <= mem_rdata;
                        6'h06: vp_cfg.sun_dir_y <= {~mem_rdata[31], mem_rdata[30:0]};
                        6'h07: vp_cfg.sun_int   <= mem_rdata; // clamp below
                        6'h08: vp_cv <= mem_rdata;
                        6'h09: vp_cw <= mem_rdata;
                        6'h0A: vp_io <= mem_rdata;
                        6'h0B: vp_jo <= mem_rdata;
                        6'h0C, 6'h0D, 6'h0E, 6'h0F,
                        6'h10, 6'h11, 6'h12, 6'h13: begin
                            mram_a_we    <= 1'b1;
                            mram_a_waddr <= 6'd48 + (step - 6'h0C);
                            mram_a_wdata <= mem_rdata;
                        end
                        6'h14: begin
                            vp_cfg.vp_w <= {2'd0, mem_rdata[15:2]};
                            vp_cfg.vp_h <= {2'd0, mem_rdata[31:18]};
                        end
                        6'h15: vp_env_idx  <= mem_rdata[11:0];
                        6'h16: vp_mat_base <= mem_rdata[23:0];
                        6'h17: vp_lod_base <= mem_rdata[23:0];
                        6'h1A: begin
                            vp_cfg.vp_x <= {4'd0, mem_rdata[15:4]};
                            // GL bottom-up y = 384 - (raw_y + vp_h)
                            vp_cfg.vp_y <= 16'd384 - ({4'd0, mem_rdata[31:20]} + vp_cfg.vp_h);
                        end
                        6'h1C: begin
                            vp_cfg.los_x <= (mem_rdata[15:0] + 16'd8) >> 4;
                            vp_cfg.los_y <= (mem_rdata[31:16] + 16'd8) >> 4;
                        end
                        6'h1D: begin
                            vp_cfg.spot_y8 <= 16'd3072 - mem_rdata[15:0];
                            vp_cfg.spot_ry <= vp_scale;
                        end
                        6'h1E: begin
                            vp_cfg.spot_x8 <= mem_rdata[15:0];
                            vp_cfg.spot_rx <= vp_scale;
                        end
                        6'h1F: vp_cfg.spot_extent <= mem_rdata;
                        6'h20: begin
                            vp_cfg.scroll_fog   <= mem_rdata[7:0];
                            vp_cfg.spot_fog_col <= mem_rdata[10:8];
                            vp_cfg.spot_col     <= mem_rdata[13:11];
                        end
                        6'h21: vp_cfg.spot_start <= mem_rdata; // rcp below
                        6'h22: begin
                            vp_cfg.fog_r <= mem_rdata[23:16];
                            vp_cfg.fog_g <= mem_rdata[15:8];
                            vp_cfg.fog_b <= mem_rdata[7:0];
                        end
                        6'h23: vp_cfg.fog_density <= ({1'b0, mem_rdata[30:0]} >= 32'h47C3_4F80) ? F32_ZERO : {1'b0, mem_rdata[30:0]};
                        6'h24: begin
                            vp_cfg.fog_atten  <= mem_rdata[23:16];
                            vp_cfg.scroll_att <= mem_rdata[7:0];
                            reg_a             <= {24'd0, mem_rdata[15:8]}; // ambient u8
                        end
                        6'h25: begin
                            vp_cfg.fog_ambient <= mem_rdata[23:16];
                            reg_b              <= {{16{mem_rdata[15]}}, mem_rdata[15:0]}; // fog_start s16
                        end
                        default: ;
                    endcase

                    if (step == 6'h00 && mem_rdata[4:3] != pass_pri) begin
                        // Wrong priority: skip ahead to word 0x01 only!
                        step <= 6'h01;
                        call_mem(cull_region(cur_vp_addr + 24'd1), cull_offset(cur_vp_addr + 24'd1), ST_VP_CHECK);
                    end else if (step == 6'h25) begin
                        vp_cfg.sun_clamp <= sun_clamp;
                        // Clamp sun_int to [0, 1]
                        if (vp_cfg.sun_int[31]) vp_cfg.sun_int <= F32_ZERO;
                        else if ({1'b0, vp_cfg.sun_int[30:0]} > F32_ONE) vp_cfg.sun_int <= F32_ONE;
                        sub_step <= 6'd0;
                        state    <= ST_VP_PROJ;
                    end else begin
                        step <= step + 6'd1;
                        call_mem(cull_region(cur_vp_addr + {18'd0, step + 6'd1}),
                                 cull_offset(cur_vp_addr + {18'd0, step + 6'd1}), ST_VP_RD);
                    end
                end

                ST_VP_CHECK: if (mem_ack) begin
                    mem_req <= 1'b0;
                    cur_vp_addr <= mem_rdata[23:0];
                    if (mem_rdata == 32'h0100_0000 || mem_rdata[23:0] == 24'd0)
                        state <= ST_DONE;
                    else
                        state <= ST_VP_START;
                end

                ST_VP_PROJ: begin
                    // Compute FrustumRZ terms, ambient_int, fog_start, viewport floats
                    case (sub_step)
                        6'd0: begin sub_step <= 6'd1; call_fpu(FP32_ITOF, reg_a, 32'd0, ST_VP_PROJ); end
                        6'd1: begin sub_step <= 6'd2; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_VP_PROJ); end
                        6'd2: begin vp_cfg.ambient_int <= fpu_res; sub_step <= 6'd3; call_fpu(FP32_ITOF, reg_b, 32'd0, ST_VP_PROJ); end
                        6'd3: begin sub_step <= 6'd4; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_VP_PROJ); end
                        6'd4: begin vp_cfg.fog_start <= fpu_res; sub_step <= 6'd5; call_fpu(FP32_ITOF, {16'd0, vp_cfg.vp_x}, 32'd0, ST_VP_PROJ); end
                        6'd5: begin vp_xf <= fpu_res; sub_step <= 6'd6; call_fpu(FP32_ITOF, {{16{vp_cfg.vp_y[15]}}, vp_cfg.vp_y}, 32'd0, ST_VP_PROJ); end
                        6'd6: begin vp_yf <= fpu_res; sub_step <= 6'd7; call_fpu(FP32_ITOF, {16'd0, vp_cfg.vp_w}, 32'd0, ST_VP_PROJ); end
                        6'd7: begin vp_wf <= fpu_res; sub_step <= 6'd8; call_fpu(FP32_ITOF, {16'd0, vp_cfg.vp_h}, 32'd0, ST_VP_PROJ); end
                        6'd8: begin
                            vp_hf <= fpu_res;
                            if (vp_cv[30:23] == 8'd0 || vp_cw[30:23] == 8'd0) begin
                                reg_c    <= F32_ONE;
                                reg_d    <= F32_ONE;
                                p00      <= F32_ONE;
                                p02      <= F32_ZERO;
                                p11      <= F32_ONE;
                                p12      <= F32_ZERO;
                                sub_step <= 6'd0;
                                state    <= ST_VP_SPOT;
                            end else begin
                                sub_step <= 6'd9;
                                call_fpu(FP32_RCP, vp_cv, 32'd0, ST_VP_PROJ);
                            end
                        end
                        6'd9: begin reg_c <= fpu_res; sub_step <= 6'd10; call_fpu(FP32_RCP, vp_cw, 32'd0, ST_VP_PROJ); end
                        6'd10: begin
                            reg_d <= fpu_res; // 1/cw = t - b
                            // l = -jo/cv, r = (1-jo)/cv -> p00 = 2/(r-l) = 2*cv, p02 = (r+l)/(r-l) = 1 - 2*jo
                            sub_step <= 6'd11;
                            call_fpu(FP32_MUL, F32_TWO, vp_cv, ST_VP_PROJ);
                        end
                        6'd11: begin p00 <= fpu_res; sub_step <= 6'd12; call_fpu(FP32_MUL, F32_TWO, vp_cw, ST_VP_PROJ); end
                        6'd12: begin p11 <= fpu_res; sub_step <= 6'd13; call_fpu(FP32_MUL, F32_TWO, vp_jo, ST_VP_PROJ); end
                        6'd13: begin sub_step <= 6'd14; call_fpu(FP32_SUB, F32_ONE, fpu_res, ST_VP_PROJ); end
                        6'd14: begin p02 <= fpu_res; sub_step <= 6'd15; call_fpu(FP32_MUL, F32_TWO, vp_io, ST_VP_PROJ); end
                        6'd15: begin sub_step <= 6'd16; call_fpu(FP32_SUB, fpu_res, F32_ONE, ST_VP_PROJ); end
                        6'd16: begin
                            p12 <= fpu_res;
                            sub_step <= 6'd0;
                            state    <= ST_VP_SPOT;
                        end
                        default: state <= ST_VP_SPOT;
                    endcase
                end

                ST_VP_SPOT: begin
                    if (sub_step == 0 && vp_cfg.spot_start != F32_ZERO) begin
                        sub_step <= 6'd1;
                        call_fpu(FP32_RCP, vp_cfg.spot_start, 32'd0, ST_VP_SPOT);
                    end else begin
                        vp_cfg.spot_start <= sub_step == 0 ? F32_BIG : fpu_res;
                        vp_valid <= 1'b1;
                        step <= 6'd0;
                        sub_step <= 6'd0;
                        state <= vp_disabled ? ST_VP_NEXT : ST_VP_MAT_INIT;
                    end
                end

                ST_VP_MAT_INIT: begin
                    // Sequential init of Real3D Z,X,Y fix-up matrix in cur_mat (+ coord_rot when env_idx!=0)
                    if (sub_step == 6'd0) begin
                        mram_a_we    <= 1'b1;
                        mram_a_waddr <= {1'b0, mat_bank, step[3:0]};
                        case (step[3:0])
                            4'd2:    mram_a_wdata <= F32_MONE;
                            4'd4:    mram_a_wdata <= F32_ONE;
                            4'd9:    mram_a_wdata <= F32_MONE;
                            4'd15:   mram_a_wdata <= F32_ONE;
                            default: mram_a_wdata <= F32_ZERO;
                        endcase
                        if (step == 6'd15) begin
                            cur_alpha <= F32_ONE;
                            mat_sp    <= 7'd0;
                            trav_sp   <= 10'd0;
                            step      <= 6'd0;
                            if (vp_env_idx == 12'd0) begin
                                is_inv_mat <= 1'b0;
                                mat_is_env <= 1'b1;
                                call_mem(cull_region(vp_mat_base), cull_offset(vp_mat_base), ST_MAT_RD);
                            end else begin
                                sub_step <= 6'd1;
                            end
                        end else begin
                            step <= step + 6'd1;
                        end
                    end else begin
                        mram_a_we    <= 1'b1;
                        mram_a_waddr <= 6'h20 + {2'd0, step[3:0]};
                        case (step[3:0])
                            4'd2:    mram_a_wdata <= F32_MONE;
                            4'd3:    mram_a_wdata <= F32_ONE;
                            4'd7:    mram_a_wdata <= F32_MONE;
                            default: mram_a_wdata <= F32_ZERO;
                        endcase
                        if (step == 6'd8) begin
                            is_inv_mat <= 1'b1;
                            mat_is_env <= 1'b1;
                            step       <= 6'd0;
                            sub_step   <= 6'd0;
                            call_mem(cull_region(vp_mat_base + {12'd0, vp_env_idx} * 24'd12),
                                     cull_offset(vp_mat_base + {12'd0, vp_env_idx} * 24'd12), ST_MAT_RD);
                        end else begin
                            step <= step + 6'd1;
                        end
                    end
                end

                ST_MAT_RD: if (step >= 6'd12 || mem_ack) begin
                    mem_req <= 1'b0;
                    if (step < 6'd12) begin
                        if (!is_inv_mat) begin
                            mram_b_we    <= 1'b1;
                            mram_b_wdata <= mem_rdata;
                            case (step[3:0])
                                4'd0:    mram_b_waddr <= 5'd12;
                                4'd1:    mram_b_waddr <= 5'd13;
                                4'd2:    mram_b_waddr <= 5'd14;
                                4'd3:    mram_b_waddr <= 5'd0;
                                4'd4:    mram_b_waddr <= 5'd4;
                                4'd5:    mram_b_waddr <= 5'd8;
                                4'd6:    mram_b_waddr <= 5'd1;
                                4'd7:    mram_b_waddr <= 5'd5;
                                4'd8:    mram_b_waddr <= 5'd9;
                                4'd9:    mram_b_waddr <= 5'd2;
                                4'd10:   mram_b_waddr <= 5'd6;
                                default: mram_b_waddr <= 5'd10;
                            endcase
                        end else begin
                            case (step[3:0])
                                4'd0: inv_t0 <= mem_rdata;
                                4'd1: inv_t1 <= mem_rdata;
                                4'd2: inv_t2 <= mem_rdata;
                                default: begin
                                    mram_b_we    <= 1'b1;
                                    mram_b_wdata <= mem_rdata;
                                    case (step[3:0])
                                        4'd3:    mram_b_waddr <= 5'd0;
                                        4'd4:    mram_b_waddr <= 5'd1;
                                        4'd5:    mram_b_waddr <= 5'd2;
                                        4'd6:    mram_b_waddr <= 5'd4;
                                        4'd7:    mram_b_waddr <= 5'd5;
                                        4'd8:    mram_b_waddr <= 5'd6;
                                        4'd9:    mram_b_waddr <= 5'd8;
                                        4'd10:   mram_b_waddr <= 5'd9;
                                        default: mram_b_waddr <= 5'd10;
                                    endcase
                                end
                            endcase
                        end
                        if (step == 6'd11) begin
                            step <= 6'd12;
                        end else begin
                            logic [23:0] mbase;
                            mbase = mat_is_env ? (vp_mat_base + {12'd0, vp_env_idx} * 24'd12)
                                               : (vp_mat_base + {12'd0, node_w[1][11:0]} * 24'd12);
                            step <= step + 6'd1;
                            call_mem(cull_region(mbase + {18'd0, step + 6'd1}),
                                     cull_offset(mbase + {18'd0, step + 6'd1}), ST_MAT_RD);
                        end
                    end else begin
                        mram_b_we <= 1'b1;
                        case (step[3:0])
                            4'd12:   begin mram_b_waddr <= 5'd3;  mram_b_wdata <= F32_ZERO; end
                            4'd13:   begin mram_b_waddr <= 5'd7;  mram_b_wdata <= F32_ZERO; end
                            4'd14:   begin mram_b_waddr <= 5'd11; mram_b_wdata <= F32_ZERO; end
                            default: begin mram_b_waddr <= 5'd15; mram_b_wdata <= F32_ONE;  end
                        endcase
                        if (step == 6'd15) begin
                            step <= 6'd0;
                            if (!is_inv_mat) begin
                                mm_i <= 2'd0; mm_cycle <= 7'd0; acc <= F32_ZERO;
                                step <= 6'd0;
                                sub_step <= 6'd0;
                                mm_ret <= mat_is_env ? ST_VP_NEXT : (mat_to_reset ? ST_RESET_MAT : ST_FRUST_CALC);
                                state  <= ST_MM_STEP;
                            end else begin
                                sub_step <= 6'd0;
                                state    <= ST_MAT_INV_CALC;
                            end
                        end else begin
                            step <= step + 6'd1;
                        end
                    end
                end

                ST_MAT_INV_CALC: begin
                    case (sub_step)
                        6'd0:  begin sub_step <= 6'd1;  call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t0, 6'd0, 5'd0, ST_MAT_INV_CALC); end
                        6'd1:  begin acc <= fpu_res; sub_step <= 6'd2;  call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t1, 6'd0, 5'd4, ST_MAT_INV_CALC); end
                        6'd2:  begin sub_step <= 6'd3;  call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd3:  begin acc <= fpu_res; sub_step <= 6'd4;  call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t2, 6'd0, 5'd8, ST_MAT_INV_CALC); end
                        6'd4:  begin sub_step <= 6'd5;  call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd5:  begin
                            mram_b_we <= 1'b1; mram_b_waddr <= 5'd12; mram_b_wdata <= {~fpu_res[31], fpu_res[30:0]};
                            sub_step <= 6'd6;  call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t0, 6'd0, 5'd1, ST_MAT_INV_CALC);
                        end
                        6'd6:  begin acc <= fpu_res; sub_step <= 6'd7;  call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t1, 6'd0, 5'd5, ST_MAT_INV_CALC); end
                        6'd7:  begin sub_step <= 6'd8;  call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd8:  begin acc <= fpu_res; sub_step <= 6'd9;  call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t2, 6'd0, 5'd9, ST_MAT_INV_CALC); end
                        6'd9:  begin sub_step <= 6'd10; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd10: begin
                            mram_b_we <= 1'b1; mram_b_waddr <= 5'd13; mram_b_wdata <= {~fpu_res[31], fpu_res[30:0]};
                            sub_step <= 6'd11; call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t0, 6'd0, 5'd2, ST_MAT_INV_CALC);
                        end
                        6'd11: begin acc <= fpu_res; sub_step <= 6'd12; call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t1, 6'd0, 5'd6, ST_MAT_INV_CALC); end
                        6'd12: begin sub_step <= 6'd13; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd13: begin acc <= fpu_res; sub_step <= 6'd14; call_fpu_m(FP32_MUL, SRC_MB, 32'd0, SRC_IMM, inv_t2, 6'd0, 5'd10, ST_MAT_INV_CALC); end
                        6'd14: begin sub_step <= 6'd15; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd15: begin
                            mram_b_we <= 1'b1; mram_b_waddr <= 5'd14; mram_b_wdata <= {~fpu_res[31], fpu_res[30:0]};
                            mm_i <= 2'd0; mm_cycle <= 7'd0; acc <= F32_ZERO;
                            sub_step <= 6'd0;
                            mm_ret <= ST_VP_NEXT;
                            state  <= ST_MM_STEP;
                        end
                        default: state <= ST_VP_NEXT;
                    endcase
                end

                // Issue one k per clock. Column zero is ready on
                // clock 7. Serialize it into the alternate page while
                // accumulating the next column, finishing on clock 22.
                ST_MM_STEP: begin
                    mm_cycle <= mm_cycle + 7'd1;
                    mram_a_re <= mm_cycle < 16;
                    mram_b_re <= mm_cycle < 16;
                    mram_a_raddr <= {1'b0, mat_bank, mm_cycle[1:0], 2'd0};
                    mram_b_raddr <= {1'b0, mm_cycle[3:0]};
                    if (mm_cycle >= 7) begin
                        mram_a_we <= 1'b1;
                        mram_a_waddr <= {1'b0, ~mat_bank, mm_cycle[3:0] - 4'd7};
                        mram_a_wdata <= mm_cycle[1:0] == 3 ? mm_sum : pending_rows[1];
                    end
                    if (mm_cycle == 7'd22) begin
                        mat_bank <= ~mat_bank;
                        state <= mm_ret;
                    end
                end

                ST_VP_NEXT: begin
                    if (mat_is_env) begin
                        if (vp_env_idx == 12'd0) begin
                            // Copy cur_mat[0,1,2,4,5,6,8,9,10] -> coord_rot[0..8] in u_mram_a
                            case (sub_step)
                                6'd0: begin
                                    mram_a_re    <= 1'b1;
                                    mram_a_raddr <= {1'b0, mat_bank, crot_idx(step[3:0])};
                                    sub_step     <= 6'd1;
                                end
                                6'd1: begin
                                    mram_a_re <= 1'b0;
                                    sub_step  <= 6'd2;
                                end
                                default: begin
                                    mram_a_we    <= 1'b1;
                                    mram_a_waddr <= 6'h20 + {2'd0, step[3:0]};
                                    mram_a_wdata <= mram_a_rdata;
                                    sub_step     <= 6'd0;
                                    if (step == 6'd8) begin
                                        step             <= 6'd0;
                                        mat_is_env       <= 1'b0;
                                        cur_node_addr    <= vp_child_addr;
                                        sub_step         <= {3'd0, vp_child_kind};
                                        node_body_resume <= 1'b0;
                                        state            <= ST_DESC_PTR;
                                    end else begin
                                        step <= step + 6'd1;
                                    end
                                end
                            endcase
                        end else begin
                            mat_is_env       <= 1'b0;
                            cur_node_addr    <= vp_child_addr;
                            sub_step         <= {3'd0, vp_child_kind};
                            node_body_resume <= 1'b0;
                            state            <= ST_DESC_PTR;
                        end
                    end else begin
                        cur_vp_addr <= vp_next_addr;
                        if (vp_next_addr == 24'd0 || vp_next_end)
                            state <= ST_DONE;
                        else
                            state <= ST_VP_START;
                    end
                end

                // =============================================================
                // Traversal dispatch (node / model / pointer list)
                // =============================================================
                ST_DESC_PTR: begin
                    if (cur_node_addr == 24'd0) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        // Callers place 3-bit pointer mode in sub_step[2:0] (0=node, 1=model, 4=plist).
                        case (sub_step[2:0])
                            3'd0: state <= ST_NODE_ENTER;
                            3'd1: begin model_addr <= cur_node_addr; step <= 6'd0; sub_step <= 6'd0; state <= ST_MODEL_START; end
                            3'd4: begin cur_plist_addr <= cur_node_addr; cur_plist_idx <= 12'd0; state <= ST_PLIST_RD; end
                            default: state <= ST_TRAV_POP;
                        endcase
                    end
                end

                ST_PLIST_RD: begin
                    if (!cull_addr_ok(cur_plist_addr + {12'd0, cur_plist_idx}) || cur_plist_idx >= 12'd4095) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        call_mem(cull_region(cur_plist_addr + {12'd0, cur_plist_idx}),
                                 cull_offset(cur_plist_addr + {12'd0, cur_plist_idx}), ST_NODE_ENTER);
                        node_body_resume <= 1'b0;
                        step <= 6'h3F; // sentinel: came from plist!
                    end
                end

                ST_NODE_ENTER: if (step != 6'h3F || mem_ack) begin
                    mem_req <= 1'b0;
                    if (step == 6'h3F) begin
                        // mem_rdata holds pointer list entry
                        step <= 6'd0;
                        if (!(mem_rdata[25]) && (cur_plist_idx < 12'd4095)) begin
                            tstk_push({1'b0, 24'd0, cur_alpha, cur_plist_idx + 12'd1, cur_plist_addr, FRM_PLIST});
                        end
                        if (!mem_rdata[24] && mem_rdata[23:0] != 24'd0 && trav_sp < 10'd500) begin
                            cur_node_addr    <= mem_rdata[23:0];
                            node_body_resume <= 1'b0;
                            sub_step         <= 6'd0;
                            state            <= ST_NODE_ENTER;
                        end else begin
                            state <= ST_TRAV_POP;
                        end
                    end else if (cur_node_addr == 24'd0 || !cull_addr_ok(cur_node_addr) || trav_sp >= 10'd500) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        step <= 6'd0;
                        call_mem(cull_region(cur_node_addr), cull_offset(cur_node_addr), ST_NODE_RD);
                    end
                end

                ST_NODE_RD: if (mem_ack) begin
                    mem_req <= 1'b0;
                    if (!step15) begin
                        node_w[step[2:0]] <= mem_rdata;
                        if (step == 6'd7) begin
                            node_ext1 <= 32'd0;
                            node_ext2 <= 32'd0;
                            state     <= ST_NODE_DISPATCH;
                        end else begin
                            step <= step + 6'd1;
                            call_mem(cull_region(cur_node_addr + {18'd0, step + 6'd1}),
                                     cull_offset(cur_node_addr + {18'd0, step + 6'd1}), ST_NODE_RD);
                        end
                    end else begin
                        // Step 1.5 10-word culling node:
                        //   raw[0]    -> node_w[0]
                        //   raw[1]    -> node_ext1 (modelScale / disableCulling)
                        //   raw[2]    -> node_ext2 (texOffsetX/Y / page)
                        //   raw[3..9] -> node_w[1..7]
                        if (step == 6'd0)      node_w[0] <= mem_rdata;
                        else if (step == 6'd1) node_ext1 <= mem_rdata;
                        else if (step == 6'd2) node_ext2 <= mem_rdata;
                        else                   node_w[step[2:0] - 3'd2] <= mem_rdata;
                        if (step == 6'd9) begin
                            state <= ST_NODE_DISPATCH;
                        end else begin
                            step <= step + 6'd1;
                            call_mem(cull_region(cur_node_addr + {18'd0, step + 6'd1}),
                                     cull_offset(cur_node_addr + {18'd0, step + 6'd1}), ST_NODE_RD);
                        end
                    end
                end

                ST_NODE_DISPATCH: begin
                    logic [31:0] w0;
                    logic        is_ctbl, pt_ref;
                    logic [23:0] sib_addr;
                    w0       = node_w[0];
                    is_ctbl  = (w0[2:0] == 3'b110);
                    pt_ref   = w0[28];
                    sib_addr = node_w[6][23:0];
                    if (!node_body_resume) begin
                        dbg_nodes_visited <= dbg_nodes_visited + 32'd1;
                        if (w0[1:0] == 2'd0) begin
                            state <= ST_TRAV_POP;
                        end else if (w0[9:8] == 2'b11) begin
                            dbg_nodes_culled <= dbg_nodes_culled + 32'd1;
                            state <= ST_TRAV_POP;
                        end else if ((!is_ctbl || pt_ref) && !node_w[6][24] && (sib_addr != 24'd0)) begin
                            // Visit sibling first, preserving this node to run its body afterward.
                            tstk_push({1'b0, 24'd0, cur_alpha, 12'd0, cur_node_addr, FRM_NODE_BODY});
                            cur_node_addr    <= sib_addr;
                            node_body_resume <= 1'b0;
                            state            <= ST_NODE_ENTER;
                        end else begin
                            state <= ST_NODE_BODY;
                        end
                    end else begin
                        node_body_resume <= 1'b0;
                        state <= ST_NODE_BODY;
                    end
                end

                ST_NODE_BODY: begin
                    if (node_w[0][2]) begin
                        color_table_addr <= {4'd0, node_w[6][27:25], node_w[5][31:28], node_w[1][31:19]};
                    end
                    if (mat_sp >= 7'd63 || trav_sp >= 10'd506) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        step     <= 6'd0;
                        sub_step <= 6'd0;
                        state    <= ST_PUSH_MAT;
                    end
                end

                ST_PUSH_MAT: begin
                    // Pipelined 18-cycle copy u_mram_a[mat_bank, 0..15] -> u_mat_stk[mat_sp, 0..15]
                    if (sub_step == 6'd0) begin
                        mram_a_re    <= 1'b1;
                        mram_a_raddr <= {1'b0, mat_bank, 4'd0};
                        sub_step     <= 6'd1;
                    end else if (sub_step == 6'd1) begin
                        mram_a_raddr <= {1'b0, mat_bank, 4'd1};
                        step         <= 6'd0;
                        sub_step     <= 6'd2;
                    end else begin
                        mstk_we    <= 1'b1;
                        mstk_waddr <= {mat_sp[5:0], step[3:0]};
                        mstk_wdata <= mram_a_rdata;
                        if (step == 6'd15) begin
                            mram_a_re    <= 1'b0;
                            mat_sp       <= mat_sp + 7'd1;
                            tstk_push({1'b0, 24'd0, cur_alpha, 12'd0, 24'd0, FRM_POP_MAT});
                            // Apply Step 1.5 node attributes AFTER saving parent attrs in u_nastk.
                            if (step15) begin
                                if (node_ext1[0])
                                    cur_model_scale <= {node_ext1[31:2], 2'b00};
                                if (node_ext1[1])
                                    cur_disable_cull <= 1'b1;
                                if (node_ext2[15]) begin
                                    cur_tex_off_x <= node_ext2[12:7];
                                    cur_tex_off_y <= node_ext2[4:0];
                                    cur_tex_page  <= node_ext2[14];
                                end
                            end
                            mat_to_reset <= node_w[0][7];
                            step         <= 6'd0;
                            sub_step     <= 6'd0;
                            state        <= ST_NODE_XFORM;
                        end else begin
                            mram_a_raddr <= {1'b0, mat_bank, step[3:0] + 4'd2};
                            step         <= step + 6'd1;
                        end
                    end
                end

                ST_NODE_XFORM: begin
                    if (node_w[0][4]) begin
                        // Translate(node_w[2], node_w[3], node_w[4]) into u_mram_b (16 cycles)
                        mram_b_we    <= 1'b1;
                        mram_b_waddr <= {1'b0, step[3:0]};
                        case (step[3:0])
                            4'd0, 4'd5, 4'd10, 4'd15: mram_b_wdata <= F32_ONE;
                            4'd12:   mram_b_wdata <= node_w[2];
                            4'd13:   mram_b_wdata <= node_w[3];
                            4'd14:   mram_b_wdata <= node_w[4];
                            default: mram_b_wdata <= F32_ZERO;
                        endcase
                        if (step == 6'd15) begin
                            step     <= 6'd0;
                            sub_step <= 6'd0;
                            mm_i <= 2'd0; mm_cycle <= 7'd0;
                            mm_ret <= mat_to_reset ? ST_RESET_MAT : ST_FRUST_CALC;
                            state  <= ST_MM_STEP;
                        end else begin
                            step <= step + 6'd1;
                        end
                    end else if (node_w[1][11:0] != 12'd0) begin
                        is_inv_mat <= 1'b0;
                        mat_is_env <= 1'b0;
                        step       <= 6'd0;
                        sub_step   <= 6'd0;
                        call_mem(cull_region(vp_mat_base + {12'd0, node_w[1][11:0]} * 24'd12),
                                 cull_offset(vp_mat_base + {12'd0, node_w[1][11:0]} * 24'd12), ST_MAT_RD);
                    end else if (mat_to_reset) begin
                        step     <= 6'd0;
                        sub_step <= 6'd0;
                        state    <= ST_RESET_MAT;
                    end else begin
                        step     <= 6'd0;
                        sub_step <= 6'd0;
                        state    <= ST_FRUST_CALC;
                    end
                end

                ST_RESET_MAT: begin
                    // Folded 3-row normalize of transposed 3x3 columns, then multiply by coord_rot
                    case (sub_step)
                        6'd0: begin
                            mram_b_we    <= 1'b1;
                            mram_b_waddr <= {1'b0, step[3:0]};
                            mram_b_wdata <= (step == 6'd15) ? F32_ONE : F32_ZERO;
                            if (step == 6'd15) begin
                                step     <= 6'd0;
                                mm_i     <= 2'd0;
                                sub_step <= 6'd1;
                            end else begin
                                step <= step + 6'd1;
                            end
                        end
                        6'd1: begin
                            mram_a_re    <= 1'b1;
                            mram_a_raddr <= {1'b0, mat_bank, 2'b00, mm_i};
                            sub_step     <= 6'd2;
                        end
                        6'd2: begin
                            mram_a_raddr <= {1'b0, mat_bank, 2'b01, mm_i};
                            sub_step     <= 6'd3;
                        end
                        6'd3: begin
                            reg_a        <= mram_a_rdata;
                            mram_a_raddr <= {1'b0, mat_bank, 2'b10, mm_i};
                            sub_step     <= 6'd4;
                        end
                        6'd4: begin
                            reg_b     <= mram_a_rdata;
                            mram_a_re <= 1'b0;
                            sub_step  <= 6'd5;
                        end
                        6'd5: begin
                            reg_c    <= mram_a_rdata;
                            sub_step <= 6'd6;
                            call_fpu(FP32_MUL, reg_a, reg_a, ST_RESET_MAT);
                        end
                        6'd6:  begin acc <= fpu_res; sub_step <= 6'd7;  call_fpu(FP32_MUL, reg_b, reg_b, ST_RESET_MAT); end
                        6'd7:  begin sub_step <= 6'd8;  call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                        6'd8:  begin acc <= fpu_res; sub_step <= 6'd9;  call_fpu(FP32_MUL, reg_c, reg_c, ST_RESET_MAT); end
                        6'd9:  begin sub_step <= 6'd10; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                        6'd10: begin sub_step <= 6'd11; call_fpu(FP32_RSQRT, (fpu_res[30:23] == 8'd0) ? F32_ONE : fpu_res, 32'd0, ST_RESET_MAT); end
                        6'd11: begin reg_d <= fpu_res; sub_step <= 6'd12; call_fpu(FP32_MUL, reg_a, fpu_res, ST_RESET_MAT); end
                        6'd12: begin
                            mram_b_we <= 1'b1; mram_b_waddr <= {1'b0, mm_i, 2'd0}; mram_b_wdata <= fpu_res;
                            sub_step <= 6'd13; call_fpu(FP32_MUL, reg_b, reg_d, ST_RESET_MAT);
                        end
                        6'd13: begin
                            mram_b_we <= 1'b1; mram_b_waddr <= {1'b0, mm_i, 2'd1}; mram_b_wdata <= fpu_res;
                            sub_step <= 6'd14; call_fpu(FP32_MUL, reg_c, reg_d, ST_RESET_MAT);
                        end
                        6'd14: begin
                            mram_b_we <= 1'b1; mram_b_waddr <= {1'b0, mm_i, 2'd2}; mram_b_wdata <= fpu_res;
                            if (mm_i == 2'd2) begin
                                step     <= 6'd0;
                                sub_step <= 6'd15;
                                mm_i <= 2'd0; mm_cycle <= 7'd0;
                                mm_ret <= ST_RESET_MAT;
                                state  <= ST_MM_STEP;
                            end else begin
                                mm_i     <= mm_i + 2'd1;
                                sub_step <= 6'd1;
                            end
                        end
                        6'd15: begin
                            // Clear u_mram_b with identity before loading coord_rot[0..8]
                            mram_b_we    <= 1'b1;
                            mram_b_waddr <= {1'b0, step[3:0]};
                            mram_b_wdata <= (step == 6'd15) ? F32_ONE : F32_ZERO;
                            if (step == 6'd15) begin
                                step     <= 6'd0;
                                sub_step <= 6'd16;
                            end else begin
                                step <= step + 6'd1;
                            end
                        end
                        6'd16: begin
                            mram_a_re    <= 1'b1;
                            mram_a_raddr <= 6'h20 + {2'd0, step[3:0]};
                            sub_step     <= 6'd17;
                        end
                        6'd17: begin
                            mram_a_re <= 1'b0;
                            sub_step  <= 6'd18;
                        end
                        default: begin
                            mram_b_we    <= 1'b1;
                            mram_b_waddr <= {1'b0, crot_idx(step[3:0])};
                            mram_b_wdata <= mram_a_rdata;
                            if (step == 6'd8) begin
                                step     <= 6'd0;
                                sub_step <= 6'd0;
                                mm_i <= 2'd0; mm_cycle <= 7'd0;
                                mm_ret <= ST_FRUST_CALC;
                                state  <= ST_MM_STEP;
                            end else begin
                                step     <= step + 6'd1;
                                sub_step <= 6'd16;
                            end
                        end
                    endcase
                end

                ST_FRUST_CALC: begin
                    // On Step 1.5 with non-unit modelScale, pre-scale cull_r and blend_r
                    // using step=0..2 before launching the unmodified sub_step=0..14 pipeline.
                    if (step15 && cur_model_scale != F32_ONE && step < 6'd3) begin
                        mram_a_re <= 1'b0;
                        if (step == 6'd0) begin
                            step <= 6'd1;
                            call_fpu(FP32_MUL, r3d_pf16_to_f32(node_w[7][15:0]), cur_model_scale, ST_FRUST_CALC);
                        end else if (step == 6'd1) begin
                            cull_r <= fpu_res;
                            step   <= 6'd2;
                            call_fpu(FP32_MUL, r3d_pf16_to_f32(node_w[7][31:16]), cur_model_scale, ST_FRUST_CALC);
                        end else begin
                            blend_r  <= fpu_res;
                            step     <= 6'd3;
                            sub_step <= 6'd0;
                        end
                    end else begin
                        // Fetch the translation then the eight plane coefficients.
                        // RAM reads take two clocks. Products at 6..13 yield
                        // distances at 8, 10, 12 and 14. The radius is a
                        // positive ProFloat, so positive ordered FP32 bit
                        // patterns can be compared directly.
                        sub_step <= sub_step + 6'd1;
                        mram_a_re <= sub_step <= 6'd10;
                        mram_a_raddr <= sub_step < 3 ? {1'b0, mat_bank, 2'b11, sub_step[1:0]} :
                                                       6'd45 + sub_step;
                        if (sub_step == 2) reg_a <= mram_a_rdata;
                        if (sub_step == 3) reg_b <= mram_a_rdata;
                        if (sub_step == 4) begin
                            reg_c      <= mram_a_rdata;
                            if (!(step15 && cur_model_scale != F32_ONE)) begin
                                cull_r  <= r3d_pf16_to_f32(node_w[7][15:0]);
                                blend_r <= r3d_pf16_to_f32(node_w[7][31:16]);
                            end
                            no_lod_tbl <= node_w[1][18:12] == 7'h7F;
                        end
                        if (sub_step >= 8 && !sub_step[0] &&
                            !(step15 && cur_disable_cull) &&
                            !mm_sum[31] &&
                            !r3d_float::fp32_is_nan(mm_sum) && mm_sum[30:0] > cull_r[30:0]) begin
                            mram_a_re <= 1'b0;
                            dbg_nodes_culled <= dbg_nodes_culled + 32'd1;
                            state <= ST_TRAV_POP;
                        end else if (sub_step == 14) begin
                            if (no_lod_tbl || (step15 && cur_disable_cull)) begin
                                lod_scale <= F32_BIG;
                                state     <= ST_LOD_EVAL;
                            end else begin
                                step <= 6'd0;
                                call_mem(cull_region(vp_lod_base + {14'd0, node_w[1][18:12], 3'b000}),
                                         cull_offset(vp_lod_base + {14'd0, node_w[1][18:12], 3'b000}), ST_LOD_RD);
                            end
                        end
                    end
                end

                ST_LOD_RD: if (mem_ack) begin
                    mem_req <= 1'b0;
                    mram_a_we    <= 1'b1;
                    mram_a_waddr <= {3'b111, step[2:0]};
                    mram_a_wdata <= mem_rdata;
                    if (step == 6'd7) begin
                        sub_step <= 6'd0;
                        state    <= ST_LOD_CALC;
                    end else begin
                        step <= step + 6'd1;
                        call_mem(cull_region(vp_lod_base + {14'd0, node_w[1][18:12], 3'b000} + {18'd0, step + 6'd1}),
                                 cull_offset(vp_lod_base + {14'd0, node_w[1][18:12], 3'b000} + {18'd0, step + 6'd1}), ST_LOD_RD);
                    end
                end

                ST_LOD_CALC: begin
                    case (sub_step)
                        6'd0: begin sub_step <= 6'd1; call_fpu(FP32_MUL, reg_a, reg_a, ST_LOD_CALC); end
                        6'd1: begin acc <= fpu_res; sub_step <= 6'd2; call_fpu(FP32_MUL, reg_b, reg_b, ST_LOD_CALC); end
                        6'd2: begin sub_step <= 6'd3; call_fpu(FP32_ADD, acc, fpu_res, ST_LOD_CALC); end
                        6'd3: begin acc <= fpu_res; sub_step <= 6'd4; call_fpu(FP32_MUL, reg_c, reg_c, ST_LOD_CALC); end
                        6'd4: begin sub_step <= 6'd5; call_fpu(FP32_ADD, acc, fpu_res, ST_LOD_CALC); end
                        6'd5: begin
                            if (fpu_res[30:23] == 8'd0) begin
                                lod_scale <= F32_BIG;
                                state     <= ST_LOD_EVAL;
                            end else begin
                                sub_step <= 6'd6;
                                call_fpu(FP32_RSQRT, fpu_res, 32'd0, ST_LOD_CALC);
                            end
                        end
                        6'd6: begin sub_step <= 6'd7; call_fpu(FP32_MUL, blend_r, fpu_res, ST_LOD_CALC); end
                        6'd7: begin
                            lod_scale <= fpu_res[31] ? F32_ZERO : fpu_res;
                            state     <= ST_LOD_EVAL;
                        end
                        default: state <= ST_LOD_EVAL;
                    endcase
                end

                ST_LOD_EVAL: begin
                    if (no_lod_tbl || (step15 && cur_disable_cull)) begin
                        if (node_w[0][3]) begin
                            step <= 6'd0;
                            lod_child_ptr <= node_w[5][23:0];
                            lod_is_model  <= node_w[5][24];
                            call_mem(cull_region(node_w[5][23:0]), cull_offset(node_w[5][23:0]), ST_LOD_TBL_RD);
                        end else begin
                            cur_node_addr    <= node_w[5][23:0];
                            sub_step         <= {3'd0, node_w[5][26], 1'b0, node_w[5][24]};
                            node_body_resume <= 1'b0;
                            state            <= ST_DESC_PTR;
                        end
                    end else begin
                        sub_step <= 6'd0;
                        call_fpu_m(FP32_CMP, SRC_IMM, lod_scale, SRC_MA, 32'd0, 6'd62, 5'd0, ST_LOD_PICK);
                    end
                end

                ST_LOD_TBL_RD: if (mem_ack) begin
                    mem_req <= 1'b0;
                    mram_a_we    <= 1'b1;
                    mram_a_waddr <= {4'b1011, step[1:0]};
                    mram_a_wdata <= mem_rdata;
                    if (step == 6'd3) begin
                        mlod     <= 2'd0;
                        sub_step <= 6'd10;
                        state    <= ST_LOD_PICK;
                    end else begin
                        step <= step + 6'd1;
                        call_mem(cull_region(lod_child_ptr + {21'd0, step[1:0] + 2'd1}),
                                 cull_offset(lod_child_ptr + {21'd0, step[1:0] + 2'd1}), ST_LOD_TBL_RD);
                    end
                end

                ST_LOD_PICK: begin
                    case (sub_step)
                        6'd0: begin
                            if (fcmp_lt) begin
                                dbg_nodes_culled <= dbg_nodes_culled + 32'd1;
                                state <= ST_TRAV_POP;
                            end else if (node_w[0][3]) begin
                                step <= 6'd0;
                                lod_child_ptr <= node_w[5][23:0];
                                lod_is_model  <= node_w[5][24];
                                call_mem(cull_region(node_w[5][23:0]), cull_offset(node_w[5][23:0]), ST_LOD_TBL_RD);
                            end else begin
                                sub_step <= 6'd1;
                                call_fpu_m(FP32_SUB, SRC_IMM, lod_scale, SRC_MA, 32'd0, 6'd62, 5'd0, ST_LOD_PICK);
                            end
                        end
                        6'd1: begin sub_step <= 6'd2; call_fpu_m(FP32_MUL, SRC_MA, 32'd0, SRC_IMM, fpu_res, 6'd63, 5'd0, ST_LOD_PICK); end
                        6'd2: begin
                            logic [31:0] na;
                            na = fpu_res[31] ? F32_ZERO : (({1'b0, fpu_res[30:0]} > F32_ONE) ? F32_ONE : fpu_res);
                            sub_step <= 6'd3;
                            call_fpu(FP32_MUL, cur_alpha, na, ST_LOD_PICK);
                        end
                        6'd3: begin
                            cur_alpha        <= fpu_res;
                            cur_node_addr    <= node_w[5][23:0];
                            sub_step         <= {3'd0, node_w[5][26], 1'b0, node_w[5][24]};
                            node_body_resume <= 1'b0;
                            state            <= ST_DESC_PTR;
                        end
                        // 4-element LOD selection
                        6'd10: begin
                            if (no_lod_tbl || (step15 && cur_disable_cull)) begin
                                mlod <= 2'd0;
                                saved_alpha_tmp <= cur_alpha;
                                node_alpha_val  <= F32_ONE;
                                sub_step        <= 6'd15;
                            end else if (mlod == 2'd3) begin
                                sub_step <= 6'd12;
                                call_fpu_m(FP32_SUB, SRC_IMM, lod_scale, SRC_MA, 32'd0, {3'b111, mlod, 1'b0}, 5'd0, ST_LOD_PICK);
                            end else begin
                                sub_step <= 6'd11;
                                call_fpu_m(FP32_CMP, SRC_IMM, lod_scale, SRC_MA, 32'd0, {3'b111, mlod, 1'b0}, 5'd0, ST_LOD_PICK);
                            end
                        end
                        6'd11: begin
                            if (fcmp_lt) begin
                                mlod     <= mlod + 2'd1;
                                sub_step <= 6'd10;
                            end else begin
                                mram_a_re    <= 1'b1;
                                mram_a_raddr <= {4'b1011, mlod};
                                sub_step     <= 6'd20;
                            end
                        end
                        6'd20: begin mram_a_re <= 1'b0; sub_step <= 6'd21; end
                        6'd21: begin
                            if (mram_a_rdata[24]) begin
                                sub_step <= 6'd12;
                                call_fpu_m(FP32_SUB, SRC_IMM, lod_scale, SRC_MA, 32'd0, {3'b111, mlod, 1'b0}, 5'd0, ST_LOD_PICK);
                            end else begin
                                mlod     <= mlod + 2'd1;
                                sub_step <= 6'd10;
                            end
                        end
                        6'd12: begin sub_step <= 6'd13; call_fpu_m(FP32_MUL, SRC_MA, 32'd0, SRC_IMM, fpu_res, {3'b111, mlod, 1'b1}, 5'd0, ST_LOD_PICK); end
                        6'd13: begin
                            logic [31:0] na;
                            na = fpu_res[31] ? F32_ZERO : (({1'b0, fpu_res[30:0]} > F32_ONE) ? F32_ONE : fpu_res);
                            if (na > F32_31_32)      na = F32_ONE;
                            else if (na < F32_INV32) na = F32_ZERO;
                            node_alpha_val  <= na;
                            saved_alpha_tmp <= cur_alpha;
                            sub_step        <= 6'd14;
                            call_fpu(FP32_MUL, cur_alpha, na, ST_LOD_PICK);
                        end
                        6'd14: begin cur_alpha <= fpu_res; sub_step <= 6'd15; end
                        6'd15: begin
                            if (node_alpha_val < F32_ONE && mlod != 2'd3) begin
                                sub_step <= 6'd16;
                                call_fpu(FP32_SUB, F32_ONE, node_alpha_val, ST_LOD_PICK);
                            end else begin
                                mram_a_re    <= 1'b1;
                                mram_a_raddr <= {4'b1011, mlod};
                                sub_step     <= 6'd22;
                            end
                        end
                        6'd22: begin mram_a_re <= 1'b0; sub_step <= 6'd23; end
                        6'd23: begin
                            cur_node_addr    <= mram_a_rdata[23:0];
                            sub_step         <= lod_is_model ? 6'd1 : 6'd0;
                            node_body_resume <= 1'b0;
                            state            <= ST_DESC_PTR;
                        end
                        6'd16: begin sub_step <= 6'd17; call_fpu(FP32_MUL, saved_alpha_tmp, fpu_res, ST_LOD_PICK); end
                        6'd17: begin
                            reg_a        <= fpu_res;
                            mram_a_re    <= 1'b1;
                            mram_a_raddr <= {4'b1011, mlod + 2'd1};
                            sub_step     <= 6'd24;
                        end
                        6'd24: begin mram_a_re <= 1'b0; sub_step <= 6'd25; end
                        6'd25: begin
                            tstk_push({lod_is_model, 24'd0, reg_a, 12'd0, mram_a_rdata[23:0], FRM_LOD_SECOND});
                            mram_a_re    <= 1'b1;
                            mram_a_raddr <= {4'b1011, mlod};
                            sub_step     <= 6'd26;
                        end
                        6'd26: begin mram_a_re <= 1'b0; sub_step <= 6'd27; end
                        6'd27: begin
                            cur_node_addr    <= mram_a_rdata[23:0];
                            sub_step         <= lod_is_model ? 6'd1 : 6'd0;
                            node_body_resume <= 1'b0;
                            state            <= ST_DESC_PTR;
                        end
                        default: state <= ST_TRAV_POP;
                    endcase
                end

                // =============================================================
                // Traversal stack pop
                // =============================================================
                ST_TRAV_POP: begin
                    if (trav_sp == 10'd0) begin
                        state <= ST_VP_NEXT;
                    end else begin
                        trav_sp <= trav_sp - 10'd1;
                        state   <= ST_TRAV_POP_WAIT;
                    end
                end

                ST_TRAV_POP_WAIT: begin
                    case (tstk_rdata[2:0])
                        FRM_POP_MAT: begin
                            cur_alpha <= tstk_rdata[70:39];
                            mat_sp    <= mat_sp - 7'd1;
                            step      <= 6'd0;
                            state     <= ST_POP_MAT;
                        end
                        FRM_NODE_BODY: begin
                            cur_node_addr    <= tstk_rdata[26:3];
                            node_body_resume <= 1'b1;
                            state            <= ST_NODE_ENTER;
                        end
                        FRM_PLIST: begin
                            cur_plist_addr <= tstk_rdata[26:3];
                            cur_plist_idx  <= tstk_rdata[38:27];
                            state          <= ST_PLIST_RD;
                        end
                        FRM_LOD_SECOND: begin
                            cur_alpha        <= tstk_rdata[70:39];
                            cur_node_addr    <= tstk_rdata[26:3];
                            sub_step         <= tstk_rdata[95] ? 6'd1 : 6'd0;
                            node_body_resume <= 1'b0;
                            state            <= ST_DESC_PTR;
                        end
                        default: state <= ST_TRAV_POP;
                    endcase
                end

                ST_POP_MAT: begin
                    state <= ST_POP_MAT_WAIT;
                end

                ST_POP_MAT_WAIT: begin
                    if (step == 6'd0) begin
                        cur_model_scale  <= {nastk_rdata[42:13], 2'b00};
                        cur_disable_cull <= nastk_rdata[12];
                        cur_tex_page     <= nastk_rdata[11];
                        cur_tex_off_x    <= nastk_rdata[10:5];
                        cur_tex_off_y    <= nastk_rdata[4:0];
                    end
                    mram_a_we    <= 1'b1;
                    mram_a_waddr <= {1'b0, mat_bank, step[3:0]};
                    mram_a_wdata <= mstk_rdata;
                    if (step == 6'd15) state <= ST_TRAV_POP;
                    else step <= step + 6'd1;
                end

                // =============================================================
                // Model / polygon / vertex decode & T&L
                // =============================================================
                ST_MODEL_START: begin
                    model_is_vrom   <= (model_addr >= 24'h10_0000);
                    // Upper 32 MiB VROM mirrors the lower 32 MiB (addr[22:0] wraps).
                    model_max_words <= (model_addr >= 24'h10_0000) ? (24'd0 - model_addr) : (24'h10_0000 - model_addr);
                    poly_pos        <= 24'd0;
                    step            <= 6'd0;
                    if (step15 && cur_model_scale != F32_ONE && cur_model_scale[30:23] != 8'd0) begin
                        // Compute inv_model_scale and sun_eff_{x,y,z} = sun_dir * inv_model_scale once per model.
                        if (sub_step == 6'd0) begin
                            sub_step <= 6'd1;
                            call_fpu(FP32_RCP, cur_model_scale, F32_ZERO, ST_MODEL_START);
                        end else if (sub_step == 6'd1) begin
                            inv_model_scale <= fpu_res;
                            sub_step <= 6'd2;
                            call_fpu(FP32_MUL, vp_cfg.sun_dir_x, fpu_res, ST_MODEL_START);
                        end else if (sub_step == 6'd2) begin
                            sun_eff_x <= fpu_res;
                            sub_step <= 6'd3;
                            call_fpu(FP32_MUL, vp_cfg.sun_dir_y, inv_model_scale, ST_MODEL_START);
                        end else if (sub_step == 6'd3) begin
                            sun_eff_y <= fpu_res;
                            sub_step <= 6'd4;
                            call_fpu(FP32_MUL, vp_cfg.sun_dir_z, inv_model_scale, ST_MODEL_START);
                        end else begin
                            sun_eff_z <= fpu_res;
                            sub_step  <= 6'd0;
                            state     <= ST_TX_MATRIX;
                        end
                    end else begin
                        inv_model_scale <= F32_ONE;
                        sun_eff_x       <= vp_cfg.sun_dir_x;
                        sun_eff_y       <= vp_cfg.sun_dir_y;
                        sun_eff_z       <= vp_cfg.sun_dir_z;
                        sub_step        <= 6'd0;
                        state           <= ST_TX_MATRIX;
                    end
                end

                ST_TX_MATRIX: begin
                    sub_step <= sub_step + 6'd1;
                    if (sub_step == 6'd15) begin
                        mem_req <= 1'b1;
                        mem_region <= model_is_vrom ? 2'd3 : 2'd2;
                        mem_addr <= model_addr[22:0];
                        reading_header <= 1'b1;
                        state <= ST_POLY_HDR_RD;
                    end
                end

                ST_POLY_HDR_RD: if (header_last) state <= ST_POLY_HDR_EVAL;

                ST_POLY_HDR_EVAL: begin
                    logic [2:0] nv;
                    logic [3:0] ns;
                    nv = poly_hdr[0][6] ? 3'd4 : 3'd3;
                    ns = shared_cnt(poly_hdr[0][3:0]);
                    poly_nverts  <= nv;
                    poly_nshared <= ns[2:0];
                    if (poly_hdr[6] == 32'd0 || (poly_pos + 24'd7 + {18'd0, ({1'b0, nv} - ns), 2'b00}) > model_max_words) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        logic [2:0] twc, thc;
                        logic [7:0] a8;
                        logic [13:0] a_prod;
                        twc = (poly_hdr[3][5:3] >= 3'd6) ? 3'd0 : poly_hdr[3][5:3];
                        thc = (poly_hdr[3][2:0] >= 3'd6) ? 3'd0 : poly_hdr[3][2:0];
                        u_shift <= {1'b0, twc} + (poly_hdr[1][6] ? 4'd5 : 4'd8);
                        v_shift <= {1'b0, thc} + (poly_hdr[1][6] ? 4'd5 : 4'd8);
                        if (poly_hdr[6][23]) a8 = 8'd255;
                        else begin
                            a_prod = {9'd0, poly_hdr[6][22:18]} * 14'd255;
                            a8 = a_prod[12:5];
                        end
                        if (poly_hdr[0][9] && !poly_hdr[0][8]) a8 = a8 >> 1;
                        poly_orig_a <= a8;

                        // Latch overlay/layered presence for pass skipping
                        if (poly_hdr[6][4]) found_overlay <= 1'b1;
                        if (poly_hdr[6][3]) found_layered <= 1'b1;
                        poly_match_pass <= (poly_hdr[6][4] == pass_overlay) &&
                                           (poly_hdr[6][3] == pass_layered) &&
                                           !(poly_hdr[0][9] && poly_hdr[0][8]) &&
                                           (a8 != 8'd0);

                        if (poly_hdr[1][1]) begin
                            poly_r <= poly_hdr[4][31:24];
                            poly_g <= poly_hdr[4][23:16];
                            poly_b <= poly_hdr[4][15:8];
                            poly_vidx <= 3'd0;
                            sh_src    <= 3'd0;
                            step      <= 6'd0;
                            sub_step  <= 6'd0;
                            state     <= ST_POLY_VERT_RD;
                        end else begin
                            logic [19:0] caddr;
                            caddr = (color_table_addr[19:0] + {8'd0, poly_hdr[4][19:8]});
                            call_mem(2'd2, {3'd0, caddr}, ST_POLY_CTBL_RD);
                        end
                    end
                end

                ST_POLY_CTBL_RD: if (mem_ack) begin
                    mem_req <= 1'b0;
                    poly_r    <= mem_rdata[23:16];
                    poly_g    <= mem_rdata[15:8];
                    poly_b    <= mem_rdata[7:0];
                    poly_vidx <= 3'd0;
                    sh_src    <= 3'd0;
                    step      <= 6'd0;
                    sub_step  <= 6'd0;
                    state     <= ST_POLY_VERT_RD;
                end

                // Pack the selected shared vertices in source order. The
                // new vertices are one contiguous stream of four-word
                // packets, starting immediately after the header.
                ST_POLY_VERT_RD: begin
                    if (poly_vidx < poly_nshared && sh_src < 4) begin
                        sh_src <= sh_src + 3'd1;
                        if (shared_read) poly_vidx <= poly_vidx + 3'd1;
                    end else if (poly_vidx < poly_nverts) begin
                        logic [23:0] va;
                        va = model_addr + poly_pos + 24'd7;
                        call_mem(model_is_vrom ? 2'd3 : 2'd2, va[22:0], ST_POLY_VERT_CVT);
                    end else begin
                        state <= ST_POLY_EMIT_SET;
                    end
                end

                ST_POLY_VERT_CVT: if (mem_ack) begin
                    mem_addr <= mem_addr + 23'd1;
                    if (step == 3) begin
                        poly_vidx <= poly_vidx + 3'd1;
                        step <= 0;
                        if (poly_vidx + 3'd1 == poly_nverts) begin
                            mem_req <= 1'b0;
                            state <= ST_POLY_EMIT_SET;
                        end
                    end else begin
                        step <= step + 6'd1;
                    end
                end

                ST_POLY_EMIT_SET: begin
                    // Decode material before reusing the header registers.
                    logic [23:0] npos;
                    logic [2:0] twc, thc;
                    logic [3:0] orig_f;
                    logic       at, smu, smv;
                    twc    = (poly_hdr[3][5:3] >= 3'd6) ? 3'd0 : poly_hdr[3][5:3];
                    thc    = (poly_hdr[3][2:0] >= 3'd6) ? 3'd0 : poly_hdr[3][2:0];
                    at     = poly_hdr[6][31];
                    orig_f = {1'b0, poly_hdr[6][9:7]};
                    if (poly_hdr[6][10] && at && orig_f >= 4'd1 && orig_f <= 4'd4)
                        orig_f = orig_f + 4'd7;
                    if (orig_f == 4'd7) at = 1'b0;
                    smu = at ? 1'b0 : poly_hdr[3][7];
                    smv = at ? 1'b0 : poly_hdr[3][6];

                    tri_out.textured       <= poly_hdr[6][10];
                    tri_out.alpha_test     <= at;
                    tri_out.trans_edge     <= poly_hdr[1][7];
                    tri_out.texture_alpha  <= (poly_hdr[6][2:0] != 3'd0);
                    tri_out.poly_alpha     <= !poly_hdr[6][23];
                    tri_out.lighting       <= !poly_hdr[6][16];
                    tri_out.smooth_shading <= poly_hdr[1][3];
                    tri_out.fixed_shading  <= poly_hdr[1][5] && !poly_hdr[1][3];
                    tri_out.high_priority  <= poly_hdr[6][4];
                    tri_out.layered        <= poly_hdr[6][3];
                    tri_out.trans_layer    <= poly_hdr[6][17];
                    tri_out.translator_map <= poly_hdr[4][7];
                    tri_out.no_los_return  <= poly_hdr[1][0];
                    tri_out.specular       <= poly_hdr[0][7];
                    tri_out.inverted       <= (poly_hdr[6][30:24] == 7'd2);
                    tri_out.micro_tex      <= poly_hdr[2][4];
                    tri_out.micro_id       <= poly_hdr[2][7:5];
                    tri_out.micro_min_lod  <= poly_hdr[2][3:2];
                    tri_out.tex_fmt        <= orig_f;
                    tri_out.tex_x          <= step15 ? {({poly_hdr[4][4:0], poly_hdr[5][7]} + cur_tex_off_x), 5'b00000}
                                                     : {poly_hdr[4][4:0], poly_hdr[5][7], 5'b00000};
                    tri_out.tex_y          <= step15 ? {(poly_hdr[5][4:0] + cur_tex_off_y), 5'b00000}
                                                     : {poly_hdr[5][4:0], 5'b00000};
                    tri_out.tex_w_code     <= twc;
                    tri_out.tex_h_code     <= thc;
                    tri_out.tex_page       <= step15 ? (poly_hdr[4][6] ^ cur_tex_page) : poly_hdr[4][6];
                    tri_out.wrap_u         <= poly_hdr[2][1] ? 2'd2 : (smu ? 2'd0 : 2'd1);
                    tri_out.wrap_v         <= poly_hdr[2][0] ? 2'd2 : (smv ? 2'd0 : 2'd1);
                    tri_out.shininess      <= poly_hdr[6][6:5];
                    tri_out.spec_val       <= poly_hdr[0][31:26];
                    tri_out.fog_mod        <= poly_hdr[6][15:11];
                    tri_out.col_r          <= poly_r;
                    tri_out.col_g          <= poly_g;
                    tri_out.col_b          <= poly_b;
                    npos = poly_pos + 24'd7 + {19'd0, (poly_nverts - poly_nshared), 2'b00};
                    poly_pos <= npos;
                    last_polygon <= poly_hdr[1][2] || (npos + 24'd7 > model_max_words);
                    tx_tex_np <= poly_tex_np;
                    poly_flip_pass <= poly_hdr[1][4];
                    state <= poly_match_pass ? ST_TX_VERT : ST_POLY_NEXT;
                end

                ST_TX_VERT: begin
                    sub_step <= sub_step + 6'd1;
                    if (sub_step == 6'd3)
                        for (int i = 0; i < 3; ++i) poly_vfnorm[i] <= rotated[i];
                    if (sub_step == 6'd6) flat_sun_f <= sun;
                    if (sub_step == 6'd9)
                        flat_spec_rz <= tri_out.specular && !spec_rz[31] ? spec_rz : F32_ZERO;
                    if (tx_we[0]) begin
                        cvert_t v;
                        v = '0;
                        v.cx = clip_x;
                        v.cy = clip_y;
                        v.cw = tx_w_q;
                        for (int p = 0; p < 5; ++p)
                            tv_inp[tx_index[0]][p] <= f32_in_plane(v, 3'(p));
                        tv_pos_w[tx_index[0]] <= !tx_w_q[31];
                    end
                    if (tx_we[7]) begin
                        tv_bf_pos[tx_index[7]] <= !face_dot[31] && (face_dot[30:23] != 8'd0);
                        tv_bf_neg[tx_index[7]] <= face_dot[31] && (face_dot[30:23] != 8'd0) &&
                                                  (face_dot[30:23] != 8'hff);
                    end
                    if (sub_step == 6'd8 + {2'd0, poly_nverts, 1'b0}) begin
                        tri_idx <= 2'd0;
                        sub_step <= 6'd0;
                        state <= ST_TRI_SETUP;
                    end
                end

                ST_TRI_SETUP: begin
                    logic [1:0] i0, i1, i2;
                    logic [4:0] inp0, inp1, inp2;
                    logic       all_pos_w, t_rej, t_acc, bf_cull;
                    cl_emitted <= 4'd0;
                    i0   = tri_vmap(tri_idx[0], 2'd0);
                    i1   = tri_vmap(tri_idx[0], 2'd1);
                    i2   = tri_vmap(tri_idx[0], 2'd2);
                    inp0 = tv_inp[i0];
                    inp1 = tv_inp[i1];
                    inp2 = tv_inp[i2];
                    all_pos_w = tv_pos_w[i0] && tv_pos_w[i1] && tv_pos_w[i2];
                    bf_cull   = tv_bf_pos[i0] && tv_bf_pos[i1] && tv_bf_pos[i2];
                    t_rej = !(inp0[0] || inp1[0] || inp2[0]) ||
                            (all_pos_w && (
                                !(inp0[1] || inp1[1] || inp2[1]) ||
                                !(inp0[2] || inp1[2] || inp2[2]) ||
                                !(inp0[3] || inp1[3] || inp2[3]) ||
                                !(inp0[4] || inp1[4] || inp2[4])));
                    t_acc = (inp0 == 5'h1F) && (inp1 == 5'h1F) && (inp2 == 5'h1F);

                    quad_prepared <= !tri_idx[0] && poly_nverts == 4 && t_acc && !bf_cull;
                    if (bf_cull || t_rej) begin
                        if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1;
                        end else if (repeat_orientation) begin
                            poly_flip_pass <= 1'b0;
                            sub_step       <= 6'd0;
                            state          <= ST_TX_VERT;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end else if (t_acc && tri_idx == 1 && quad_prepared) begin
                        r3d_svert_t fourth;
                        fourth = projected;
                        fourth.sx = fourth_x;
                        fourth.sy = fourth_y;
                        fourth.inv_w = fourth_iw;
                        tri_out.v1 <= tri_out.v2;
                        tri_out.v2 <= fourth;
                        state <= ST_TRI_EMIT;
                    end else if (t_acc) begin
                        // Fast path: all 3 vertices inside all 5 frustum planes -> skip clipper banks
                        cl_fast        <= 1'b1;
                        cl_nin         <= 4'd3;
                        cl_i           <= 4'd0;
                        sub_step       <= tri_idx == 0 ? 6'd7 : 6'd0;
                        state          <= ST_TRI_DIV;
                    end else begin
                        cl_fast        <= 1'b0;
                        cl_bank        <= 1'b0;
                        cl_i           <= 4'd0;
                        cl_f           <= 4'd0;
                        cl_nin         <= 4'd3;
                        cl_nout        <= 4'd0;
                        cl_plane       <= 3'd0;
                        sub_step       <= 6'd0;
                        state          <= ST_TRI_CLIP;
                    end
                end

                // 5-plane Sutherland-Hodgman frustum clip using MLAB ping-pong buffers
                //   Plane 0: cw >= NEAR_PLANE
                //   Plane 1: cx >= -cw   (d = cx + cw)
                //   Plane 2: cx <=  cw   (d = cw - cx)
                //   Plane 3: cy >= -cw   (d = cy + cw)
                //   Plane 4: cy <=  cw   (d = cw - cy)
                ST_TRI_CLIP: begin
                    if (sub_step == 6'd0) begin
                        sub_step <= 6'd1;
                    end else if (sub_step == 6'd1) begin
                        cl_prv_v <= cl_cur_v;
                        sub_step <= 6'd20;
                    end else if (sub_step == 6'd20) begin
                        logic cur_in, prv_in;
                        cur_in = f32_in_plane(cl_cur_v, cl_plane);
                        prv_in = f32_in_plane(cl_prv_v, cl_plane);
                        if ((cur_in != prv_in) && (cl_nout < 4'd8)) begin
                            sub_step <= 6'd21;
                            case (cl_plane)
                                3'd0:    call_fpu(FP32_SUB, cl_prv_v.cw, R3D_NEAR_PLANE, ST_TRI_CLIP);
                                3'd1:    call_fpu(FP32_ADD, cl_prv_v.cx, cl_prv_v.cw,    ST_TRI_CLIP);
                                3'd2:    call_fpu(FP32_SUB, cl_prv_v.cw, cl_prv_v.cx,    ST_TRI_CLIP);
                                3'd3:    call_fpu(FP32_ADD, cl_prv_v.cy, cl_prv_v.cw,    ST_TRI_CLIP);
                                default: call_fpu(FP32_SUB, cl_prv_v.cw, cl_prv_v.cy,    ST_TRI_CLIP);
                            endcase
                        end else if (cur_in && (cl_nout < 4'd8)) begin
                            cl_f     <= 4'd0;
                            sub_step <= 6'd40;
                        end else begin
                            sub_step <= 6'd50;
                        end
                    end else if (sub_step == 6'd21) begin
                        reg_a    <= fpu_res; // d_prv
                        sub_step <= 6'd22;
                        case (cl_plane)
                            3'd0:    call_fpu(FP32_SUB, cl_cur_v.cw, R3D_NEAR_PLANE, ST_TRI_CLIP);
                            3'd1:    call_fpu(FP32_ADD, cl_cur_v.cx, cl_cur_v.cw,    ST_TRI_CLIP);
                            3'd2:    call_fpu(FP32_SUB, cl_cur_v.cw, cl_cur_v.cx,    ST_TRI_CLIP);
                            3'd3:    call_fpu(FP32_ADD, cl_cur_v.cy, cl_cur_v.cw,    ST_TRI_CLIP);
                            default: call_fpu(FP32_SUB, cl_cur_v.cw, cl_cur_v.cy,    ST_TRI_CLIP);
                        endcase
                    end else if (sub_step == 6'd22) begin
                        reg_b    <= fpu_res; // d_cur
                        sub_step <= 6'd23;
                        call_fpu(FP32_SUB, reg_a, fpu_res, ST_TRI_CLIP);
                    end else if (sub_step == 6'd23) begin
                        if (fpu_res[30:23] == 8'd0) begin
                            cl_t     <= F32_ZERO;
                            cl_f     <= 4'd0;
                            sub_step <= 6'd28;
                        end else begin
                            sub_step <= 6'd24;
                            call_fpu(FP32_RCP, fpu_res, 32'd0, ST_TRI_CLIP);
                        end
                    end else if (sub_step == 6'd24) begin
                        sub_step <= 6'd25;
                        call_fpu(FP32_MUL, reg_a, fpu_res, ST_TRI_CLIP);
                    end else if (sub_step == 6'd25) begin
                        if (fpu_res[31])                         cl_t <= F32_ZERO;
                        else if ({1'b0, fpu_res[30:0]} > F32_ONE) cl_t <= F32_ONE;
                        else                                     cl_t <= fpu_res;
                        cl_f     <= 4'd0;
                        sub_step <= 6'd28;
                    end else if (sub_step == 6'd28) begin
                        // Launch fields 0..8, retire them in cycles 3..11.
                        if (cl_f == 4'd11) begin
                            cl_nout  <= cl_nout + 4'd1;
                            sub_step <= 6'd32;
                        end else cl_f <= cl_f + 4'd1;
                    end else if (sub_step == 6'd32) begin
                        if (f32_in_plane(cl_cur_v, cl_plane) && (cl_nout < 4'd8)) begin
                            cl_f     <= 4'd0;
                            sub_step <= 6'd40;
                        end else begin
                            sub_step <= 6'd50;
                        end
                    end else if (sub_step == 6'd40) begin
                        cl_nout  <= cl_nout + 4'd1;
                        sub_step <= 6'd50;
                    end else if (sub_step == 6'd50) begin
                        cl_prv_v <= cl_cur_v;
                        if (cl_i + 4'd1 >= cl_nin) begin
                            if (cl_nout < 4'd3) begin
                                if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                                    tri_idx <= 2'd1; state <= ST_TRI_SETUP;
                                end else if (repeat_orientation) begin
                                    poly_flip_pass <= 1'b0; sub_step <= 6'd0; state <= ST_TX_VERT;
                                end else begin
                                    state <= ST_POLY_NEXT;
                                end
                            end else if (cl_plane == 3'd4) begin
                                cl_bank  <= ~cl_bank;
                                cl_nin   <= cl_nout;
                                cl_i     <= 4'd0;
                                sub_step <= 6'd0;
                                state    <= ST_TRI_DIV;
                            end else begin
                                cl_bank  <= ~cl_bank;
                                cl_nin   <= cl_nout;
                                cl_plane <= cl_plane + 3'd1;
                                cl_i     <= 4'd0;
                                cl_nout  <= 4'd0;
                                sub_step <= 6'd0;
                            end
                        end else begin
                            cl_i     <= cl_i + 4'd1;
                            sub_step <= 6'd20;
                        end
                    end
                end

                // Project the whole fan triangle, including newly
                // interpolated vertices when a clip plane cut an edge.
                ST_TRI_DIV: begin
                    if (cl_nin < 4'd3) begin
                        if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1; state <= ST_TRI_SETUP;
                        end else if (repeat_orientation) begin
                            poly_flip_pass <= 1'b0; sub_step <= 6'd0; state <= ST_TX_VERT;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end else begin
                        sub_step <= sub_step + 6'd1;
                        case (sub_step)
                            6'd12: tri_out.v0 <= projected;
                            // Use the same shift for (0,1,2) and (0,2,3).
                            6'd13: tri_out.v2 <= projected;
                            6'd14: begin
                                tri_out.v1 <= tri_out.v2;
                                tri_out.v2 <= projected;
                                state <= ST_TRI_EMIT;
                            end
                            default: ;
                        endcase
                    end
                end

                ST_TRI_EMIT: begin
                    if (!tri_valid &&
                                 !tri_out.v0.face_dot[31] && (tri_out.v0.face_dot[30:23] != 8'd0) &&
                                 !tri_out.v1.face_dot[31] && (tri_out.v1.face_dot[30:23] != 8'd0) &&
                                 !tri_out.v2.face_dot[31] && (tri_out.v2.face_dot[30:23] != 8'd0)) begin
                        // Post-clip backface cull (matches r3d_ref.cpp:1335).
                        if (cl_emitted + 4'd3 < cl_nin) begin
                            state <= ST_TRI_DIV;
                            cl_emitted <= cl_emitted + 4'd1;
                            sub_step   <= 6'd0;
                        end else if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1;
                            state   <= ST_TRI_SETUP;
                        end else if (repeat_orientation) begin
                            poly_flip_pass <= 1'b0;
                            sub_step       <= 6'd0;
                            state          <= ST_TX_VERT;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end else if (!tri_valid) begin
                        tri_out.col_a          <= poly_alpha_f;
                        tri_out.orig_col_a     <= poly_orig_a;
                        tri_out.flat_spec_rz   <= flat_spec_rz;
                        tri_out.proj_3_2       <= R3D_NEAR_PLANE;
                        tri_valid              <= 1'b1;
                        dbg_tris_out           <= dbg_tris_out + 32'd1;
                    end else if (tri_ready) begin
                        tri_valid <= 1'b0;
                        if (cl_emitted + 4'd3 < cl_nin) begin
                            state <= ST_TRI_DIV;
                            cl_emitted <= cl_emitted + 4'd1;
                            sub_step   <= 6'd0;
                        end else if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1;
                            state   <= ST_TRI_SETUP;
                        end else if (repeat_orientation) begin
                            poly_flip_pass <= 1'b0;
                            sub_step       <= 6'd0;
                            state          <= ST_TX_VERT;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end
                end

                ST_POLY_NEXT: begin
                    vc_bank <= ~vc_bank;
                    if (last_polygon) state <= ST_TRAV_POP;
                    else if (!poly_match_pass || poly_flip_pass || (reading_header && !header_last))
                        state <= ST_POLY_HDR_RD;
                    else state <= ST_POLY_HDR_EVAL;
                end

                ST_DONE: begin
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Helper: exact power-of-2 scale (x * 2^-sh) with FTZ underflow
    function automatic logic [31:0] f32_exp_sub(input logic [31:0] x, input logic [4:0] sh);
        if (x[30:23] <= {3'd0, sh}) f32_exp_sub = {x[31], 31'd0};
        else                        f32_exp_sub = {x[31], x[30:23] - {3'd0, sh}, x[22:0]};
    endfunction

    // Private performance counters. Map wait states to their caller.
    wire state_t active = state == ST_FPU_WAIT || state == ST_FPU_RD1 ||
                          state == ST_FPU_RD2 ? fpu_ret : state;
    always_ff @(posedge clk) begin
        stage_events[0] <= active >= ST_VP_START && active < ST_MODEL_START;
        stage_events[1] <= active == ST_MODEL_START || active == ST_TX_MATRIX;
        stage_events[2] <= active == ST_POLY_HDR_RD || active == ST_POLY_HDR_EVAL || active == ST_POLY_CTBL_RD;
        stage_events[3] <= active == ST_POLY_VERT_RD || active == ST_POLY_VERT_CVT;
        stage_events[4] <= active == ST_TX_VERT || active == ST_POLY_EMIT_SET;
        stage_events[5] <= active == ST_TRI_SETUP || active == ST_POLY_NEXT;
        stage_events[6] <= active == ST_TRI_CLIP;
        stage_events[7] <= active == ST_TRI_DIV;
        stage_events[8] <= active == ST_TRI_EMIT;
        stage_events[9] <= state == ST_FPU_WAIT || state == ST_FPU_RD1 || state == ST_FPU_RD2;
        stage_events[10] <= mem_req && !mem_ack;
    end
endmodule

// Keep the scalar evaluation order (x*x' + y*y') + z*z'. Every
// multiply and add rounds separately. The result is valid three clocks
// after sampling all six inputs.
module r3d_dot3 (
    input  logic        clk,
    input  logic [31:0] ax, ay, az, bx, by, bz,
    output logic [31:0] q
);
    logic [31:0] x, y, z, z_d, xy;
    r3d_fp32_lane #(.MUL(1)) mul_x (.clk, .a(ax), .b(bx), .q(x));
    r3d_fp32_lane #(.MUL(1)) mul_y (.clk, .a(ay), .b(by), .q(y));
    r3d_fp32_lane #(.MUL(1)) mul_z (.clk, .a(az), .b(bz), .q(z));
    always_ff @(posedge clk) z_d <= z;
    r3d_fp32_lane add_xy (.clk, .a(x), .b(y), .q(xy));
    r3d_fp32_lane add_z (.clk, .a(xy), .b(z_d), .q);
endmodule

// All Model 3 polygon components have at most 24 significant bits.
// Absolute value and normalization are separate stages. Signed minimum
// and unsigned maximum both fit without a rounding step.
module r3d_fixed_float #(
    parameter int W = 24
) (
    input  logic clk,
    input  logic [W-1:0] data,
    input  logic is_signed,
    input  logic [4:0] fractional_bits,
    output logic [31:0] q
);
    logic [W-1:0] magnitude;
    logic negative;
    logic [7:0] bias;
    always_ff @(posedge clk) begin
        logic [4:0] hi;
        logic [23:0] value;
        negative <= is_signed && data[W-1];
        magnitude <= is_signed && data[W-1] ? -data : data;
        bias <= 8'd127 - {3'd0, fractional_bits};
        hi = 5'd0;
        for (int i = 0; i < W; ++i)
            if (magnitude[i]) hi = 5'(i);
        value = 24'(magnitude) << (5'd23 - hi);
        q <= (magnitude == '0) ? 32'd0 : {negative, bias + {3'd0, hi}, value[22:0]};
    end
endmodule
