// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D geometry, culling, matrix stack, T&L, and clipper.
// Uses ONE shared r3d_fp32 (1 DSP) and M20K matrix/traversal stacks via r3d_sdpram.
// Matches r3d_ref Step 1.0 traversal order and equations.

module r3d_geom
    import r3d_pkg::*;
#(
    parameter bit EXT_FPU = 1'b0
) (
    input  logic         clk,
    input  logic         rst,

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
    output r3d_vp_t     vp_cfg,

    // Clipped screen-space triangle stream
    output logic        tri_valid,
    input  logic        tri_ready,
    output r3d_tri_t    tri_out,

    // Telemetry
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
    localparam logic [31:0] F32_INV8    = 32'h3e00_0000; // 1/8
    localparam logic [31:0] F32_INV4    = 32'h3e80_0000; // 1/4
    localparam logic [31:0] F32_INV32   = 32'h3d00_0000; // 1/32
    localparam logic [31:0] F32_31_32   = 32'h3f78_0000; // 31/32
    localparam logic [31:0] F32_2047    = 32'h44ff_e000; // 2047.0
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
    // M20K Matrix Stack (64 deep x 16 x 32b = 2 M20K)
    // -------------------------------------------------------------------------
    logic        mstk_we, mstk_re;
    logic [9:0]  mstk_waddr, mstk_raddr;
    logic [31:0] mstk_wdata, mstk_rdata;
    logic [6:0]  mat_sp; // 0..64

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
    logic [6:0]  tstk_waddr, tstk_raddr;
    logic [95:0] tstk_wdata, tstk_rdata;
    logic [7:0]  trav_sp; // 0..128

    r3d_sdpram #(.WIDTH(96), .DEPTH(128)) u_trav_stk (
        .clk   (clk),
        .we    (tstk_we),
        .waddr (tstk_waddr),
        .wdata (tstk_wdata),
        .re    (tstk_re),
        .raddr (tstk_raddr),
        .rdata (tstk_rdata)
    );

    // Active matrix, coordinate rotation, viewport projection parameters
    logic [31:0] cur_mat [0:15];
    logic [31:0] tmp_mat [0:15];
    logic [31:0] arg_mat [0:15];
    logic [31:0] coord_rot [0:8]; // top-left 3x3 only
    logic [31:0] p00, p11, p02, p12;
    logic [31:0] vp_xf, vp_yf, vp_wf, vp_hf;
    logic [31:0] frust_p [0:7]; // bnlu..bnbw
    logic [23:0] vp_next_addr, vp_child_addr, vp_mat_base, vp_lod_base;
    logic [2:0]  vp_child_kind;
    logic        vp_next_end;
    logic [11:0] vp_env_idx;
    logic        vp_disabled;
    logic [23:0] color_table_addr;
    logic [31:0] cur_alpha;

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

    // Helper: sign-extend 8-bit normal/fixed-shade to int32 -> (2*b+1)
    function automatic logic [31:0] s8_to_2bp1(input logic [7:0] b);
        logic signed [31:0] s;
        s = {{24{b[7]}}, b};
        s8_to_2bp1 = (s <<< 1) + 32'sd1;
    endfunction

    function automatic logic [3:0] shared_cnt(input logic [3:0] m);
        shared_cnt = {3'd0, m[0]} + {3'd0, m[1]} + {3'd0, m[2]} + {3'd0, m[3]};
    endfunction

    // -------------------------------------------------------------------------
    // Main FSM
    // -------------------------------------------------------------------------
    typedef enum logic [6:0] {
        ST_IDLE          = 7'd0,
        ST_MEM_WAIT      = 7'd1,
        ST_FPU_WAIT      = 7'd2,
        ST_VP_START      = 7'd3,
        ST_VP_RD         = 7'd4,
        ST_VP_CHECK      = 7'd5,
        ST_VP_PROJ       = 7'd6,
        ST_VP_SPOT       = 7'd7,
        ST_VP_MAT_INIT   = 7'd8,
        ST_MAT_RD        = 7'd9,
        ST_MAT_BUILD     = 7'd10,
        ST_MAT_INV_CALC  = 7'd11,
        ST_MM_STEP       = 7'd12,
        ST_MM_MUL_DONE   = 7'd13,
        ST_MM_ADD_DONE   = 7'd14,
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
        ST_TX_FACE_NORM  = 7'd41,
        ST_TX_VERT       = 7'd42,
        ST_TRI_SETUP     = 7'd43,
        ST_CL_LOAD       = 7'd44,
        ST_TRI_CLIP      = 7'd45,
        ST_TRI_DIV       = 7'd46,
        ST_TRI_EMIT      = 7'd47,
        ST_POLY_NEXT     = 7'd48,
        ST_VP_NEXT       = 7'd49,
        ST_DONE          = 7'd50
    } state_t;

    state_t state, mem_ret, fpu_ret, mm_ret;
    assign busy = (state != ST_IDLE);

    // Scratch registers for sequencing
    logic [5:0]  step, sub_step;
    logic [1:0]  mm_i, mm_j, mm_k;
    logic [31:0] acc, reg_a, reg_b, reg_c, reg_d;
    logic [31:0] vp_raw [0:1];
    logic [23:0] cur_vp_addr, cur_node_addr, cur_plist_addr;
    logic [11:0] cur_plist_idx;
    logic        node_body_resume;
    logic [31:0] node_w [0:7];
    logic [31:0] lod_tbl [0:7]; // 4x {del_sz, blend_fac}
    logic [31:0] lod_ptrs [0:3];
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
    assign tstk_re    = (state == ST_TRAV_POP) && (trav_sp != 8'd0);
    assign tstk_raddr = trav_sp[6:0] - 7'd1;
    assign mstk_re    = (state == ST_POP_MAT);
    assign mstk_raddr = {mat_sp[5:0], step[3:0]};

    logic [31:0] poly_hdr [0:6];
    logic [2:0]  poly_nverts, poly_nshared, poly_vidx;
    logic        poly_flip_pass;
    logic [7:0]  poly_r, poly_g, poly_b, poly_orig_a;
    logic [31:0] poly_alpha_f, poly_tex_np, poly_inv_tex_w_f, poly_inv_tex_h_f;
    logic [31:0] poly_fnorm [0:2];
    logic [31:0] poly_vfnorm [0:2]; // view-space face normal
    logic        poly_match_pass;

    // 4-entry vertex cache (local/raw coords)
    logic [31:0] vc_px [0:3], vc_py [0:3], vc_pz [0:3];
    logic [31:0] vc_nx [0:3], vc_ny [0:3], vc_nz [0:3];
    logic [31:0] vc_fx [0:3];
    logic [15:0] vc_ru [0:3], vc_rv [0:3];

    // Previous polygon vertex cache (for SharedVertex)
    logic [31:0] pv_px [0:3], pv_py [0:3], pv_pz [0:3];
    logic [31:0] pv_nx [0:3], pv_ny [0:3], pv_nz [0:3];
    logic [31:0] pv_fx [0:3];
    logic [15:0] pv_ru [0:3], pv_rv [0:3];

    // Raw 4 words of vertex read
    logic [31:0] vraw [0:3];

    // Transformed 4 vertices of current polygon (view/clip space)
    logic [31:0] tv_cx [0:3], tv_cy [0:3], tv_cw [0:3];
    logic [31:0] tvx, tvy, tv_vz [0:3];
    logic [31:0] tnx, tny, tnz;
    logic [31:0] tv_u  [0:3], tv_v  [0:3];
    logic [31:0] tv_fd [0:3], tv_lb [0:3], tv_sh [0:3];
    logic [31:0] flat_sun_f, flat_spec_rz;
    logic [1:0]  tri_idx; // 0 = (0,1,2), 1 = (0,2,3)

    // 5-plane Sutherland-Hodgman clipper (2 ping-pong x 8 verts x 9 fields in 1 M20K)
    typedef struct packed {
        logic [31:0] cx, cy, cw, vz, u, v, sh, fd, lb;
    } cvert_t;
    cvert_t cl_prv_v, cl_cur_v;
    logic        cl_ram_we, cl_ram_re;
    logic [7:0]  cl_ram_waddr, cl_ram_raddr;
    logic [31:0] cl_ram_wdata, cl_ram_rdata;
    logic        cl_bank;
    logic        cl_trivial_acc;
    logic        cl_fast;
    logic [2:0]  cl_plane;
    logic [3:0]  cl_nin, cl_nout, cl_i, cl_f, cl_emitted;
    logic [1:0]  cl_ld_slot;
    logic [31:0] cl_t;

    r3d_sdpram #(.WIDTH(32), .DEPTH(256)) u_cl_ram (
        .clk   (clk),
        .we    (cl_ram_we),
        .waddr (cl_ram_waddr),
        .wdata (cl_ram_wdata),
        .re    (cl_ram_re),
        .raddr (cl_ram_raddr),
        .rdata (cl_ram_rdata)
    );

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

    task automatic call_mem(
        input logic [1:0]  reg_i,
        input logic [22:0] addr_i,
        input state_t      ret_i
    );
        mem_req    <= 1'b1;
        mem_region <= reg_i;
        mem_addr   <= addr_i;
        mem_ret    <= ret_i;
        state      <= ST_MEM_WAIT;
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

    // Combinational read address for clipper M20K + selected field lerp
    logic [31:0] cl_a_val, cl_b_val;
    always_comb begin
        logic [3:0] p_idx;
        logic [5:0] rf;
        logic [3:0] ev;
        p_idx        = 4'd0;
        rf           = 6'd0;
        ev           = 4'd0;
        cl_a_val     = cvert_get(cl_prv_v, cl_f);
        cl_b_val     = cvert_get(cl_cur_v, cl_f);

        cl_ram_re    = 1'b0;
        cl_ram_raddr = 8'd0;
        if (state == ST_TRI_CLIP) begin
            if (sub_step <= 6'd8) begin
                p_idx        = cl_nin - 4'd1;
                cl_ram_re    = 1'b1;
                cl_ram_raddr = {cl_bank, p_idx[2:0], sub_step[3:0]};
            end else if (sub_step >= 6'd10 && sub_step <= 6'd18) begin
                rf           = sub_step - 6'd10;
                cl_ram_re    = 1'b1;
                cl_ram_raddr = {cl_bank, cl_i[2:0], rf[3:0]};
            end
        end else if (state == ST_TRI_DIV && !cl_fast && sub_step <= 6'd2) begin
            cl_ram_re    = 1'b1;
            cl_ram_raddr = {cl_bank, cl_i[2:0], sub_step[3:0]};
        end else if (state == ST_TRI_EMIT && cl_ld_slot != 2'd3 && sub_step <= 6'd8) begin
            if (cl_ld_slot == 2'd0)      ev = 4'd0;
            else if (cl_ld_slot == 2'd1) ev = cl_emitted + 4'd1;
            else                         ev = cl_emitted + 4'd2;
            cl_ram_re    = 1'b1;
            cl_ram_raddr = {cl_bank, ev[2:0], sub_step[3:0]};
        end
    end

    // Helper: push traversal stack frame
    task automatic tstk_push(input logic [95:0] entry);
        tstk_we    <= 1'b1;
        tstk_waddr <= trav_sp[6:0];
        tstk_wdata <= entry;
        trav_sp    <= trav_sp + 8'd1;
    endtask

    always_ff @(posedge clk) begin
        if (rst) begin
            state             <= ST_IDLE;
            done              <= 1'b0;
            found_overlay     <= 1'b0;
            found_layered     <= 1'b0;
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
            tstk_waddr        <= 7'd0;
            tstk_wdata        <= 96'd0;
            mat_sp            <= 7'd0;
            trav_sp           <= 8'd0;
            dbg_nodes_visited <= 32'd0;
            dbg_nodes_culled  <= 32'd0;
            dbg_tris_out      <= 32'd0;
            color_table_addr  <= 24'h000400;
            cur_alpha         <= F32_ONE;
            step              <= 6'd0;
            sub_step          <= 6'd0;
            mm_i              <= 2'd0;
            mm_j              <= 2'd0;
            mm_k              <= 2'd0;
            acc               <= 32'd0;
            reg_a             <= 32'd0;
            reg_b             <= 32'd0;
            reg_c             <= 32'd0;
            reg_d             <= 32'd0;
            node_body_resume  <= 1'b0;
            vp_child_kind     <= 3'd0;
            vp_next_end       <= 1'b0;
            poly_flip_pass    <= 1'b0;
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
            cl_ram_we         <= 1'b0;
            cl_ram_waddr      <= 8'd0;
            cl_ram_wdata      <= 32'd0;
            cl_bank           <= 1'b0;
            cl_trivial_acc    <= 1'b0;
            cl_fast           <= 1'b0;
            cl_plane          <= 3'd0;
            cl_nin            <= 4'd0;
            cl_nout           <= 4'd0;
            cl_i              <= 4'd0;
            cl_f              <= 4'd0;
            cl_emitted        <= 4'd0;
            cl_ld_slot        <= 2'd0;
            cl_prv_v          <= '0;
            cl_cur_v          <= '0;
            tri_idx           <= 2'd0;
            mlod              <= 2'd0;
            tvx               <= 32'd0;
            tvy               <= 32'd0;
            for (int i = 0; i < 16; i++) begin cur_mat[i] <= 32'd0; tmp_mat[i] <= 32'd0; arg_mat[i] <= 32'd0; end
            for (int i = 0; i < 9;  i++) coord_rot[i] <= 32'd0;
            for (int i = 0; i < 4;  i++) begin
                pv_px[i] <= 32'd0; pv_py[i] <= 32'd0; pv_pz[i] <= 32'd0;
                pv_nx[i] <= 32'd0; pv_ny[i] <= 32'd0; pv_nz[i] <= 32'd0;
                pv_fx[i] <= 32'd0; pv_ru[i] <= 16'd0; pv_rv[i] <= 16'd0;
            end
        end else begin
            done      <= 1'b0;
            vp_valid  <= 1'b0;
            mstk_we   <= 1'b0;
            tstk_we   <= 1'b0;
            cl_ram_we <= 1'b0;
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

                ST_MEM_WAIT: begin
                    if (mem_ack) begin
                        mem_req <= 1'b0;
                        state   <= mem_ret;
                    end
                end

                ST_FPU_WAIT: begin
                    if (fpu_fin) begin
                        state <= fpu_ret;
                    end
                end

                // =============================================================
                // Viewport list walk
                // =============================================================
                ST_VP_START: begin
                    if ((cur_vp_addr == 24'd0) || !cull_addr_ok(cur_vp_addr)) begin
                        state <= ST_DONE;
                    end else begin
                        step <= 6'd0;
                        call_mem(cull_region(cur_vp_addr), cull_offset(cur_vp_addr), ST_VP_RD);
                    end
                end

                ST_VP_RD: begin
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
                        6'h0C: frust_p[0] <= mem_rdata;
                        6'h0D: frust_p[1] <= mem_rdata;
                        6'h0E: frust_p[2] <= mem_rdata;
                        6'h0F: frust_p[3] <= mem_rdata;
                        6'h10: frust_p[4] <= mem_rdata;
                        6'h11: frust_p[5] <= mem_rdata;
                        6'h12: frust_p[6] <= mem_rdata;
                        6'h13: frust_p[7] <= mem_rdata;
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
                            vp_raw[0] <= mem_rdata;
                        end
                        6'h1E: begin
                            vp_raw[1] <= mem_rdata;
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

                ST_VP_CHECK: begin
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
                    case (sub_step)
                        6'd0: begin
                            // spot_start = 1 / vp_raw_start
                            if (vp_cfg.spot_start == 32'd0) begin vp_cfg.spot_start <= F32_BIG; sub_step <= 6'd2; end
                            else begin sub_step <= 6'd1; call_fpu(FP32_RCP, vp_cfg.spot_start, 32'd0, ST_VP_SPOT); end
                        end
                        6'd1: begin vp_cfg.spot_start <= fpu_res; sub_step <= 6'd2; end
                        6'd2: begin
                            // spot_cx = s16(vp_raw[1][15:0]) / 8
                            sub_step <= 6'd3;
                            call_fpu(FP32_ITOF, {{16{vp_raw[1][15]}}, vp_raw[1][15:0]}, 32'd0, ST_VP_SPOT);
                        end
                        6'd3: begin sub_step <= 6'd4; call_fpu(FP32_MUL, fpu_res, F32_INV8, ST_VP_SPOT); end
                        6'd4: begin
                            vp_cfg.spot_cx <= fpu_res;
                            sub_step <= 6'd5;
                            call_fpu(FP32_ITOF, {{16{vp_raw[0][15]}}, vp_raw[0][15:0]}, 32'd0, ST_VP_SPOT);
                        end
                        6'd5: begin sub_step <= 6'd6; call_fpu(FP32_MUL, fpu_res, F32_INV8, ST_VP_SPOT); end
                        6'd6: begin sub_step <= 6'd7; call_fpu(FP32_SUB, 32'h43c0_0000, fpu_res, ST_VP_SPOT); end // 384 - y
                        6'd7: begin
                            vp_cfg.spot_cy <= fpu_res;
                            sub_step <= 6'd8;
                            call_fpu(FP32_ITOF, {16'd0, (vp_raw[1][31:16] == 16'd0) ? 16'd1 : vp_raw[1][31:16]}, 32'd0, ST_VP_SPOT);
                        end
                        6'd8: begin sub_step <= 6'd9; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_VP_SPOT); end
                        6'd9: begin sub_step <= 6'd10; call_fpu(FP32_MUL, fpu_res, F32_2047, ST_VP_SPOT); end
                        6'd10: begin sub_step <= 6'd11; call_fpu(FP32_ADD, fpu_res, F32_HALF, ST_VP_SPOT); end
                        6'd11: begin sub_step <= 6'd12; call_fpu(FP32_FTOI, fpu_res, 32'd0, ST_VP_SPOT); end
                        6'd12: begin sub_step <= 6'd13; call_fpu(FP32_ITOF, fpu_res, 32'd0, ST_VP_SPOT); end
                        6'd13: begin
                            vp_cfg.spot_rx_inv <= fpu_res;
                            sub_step <= 6'd14;
                            call_fpu(FP32_ITOF, {16'd0, (vp_raw[0][31:16] == 16'd0) ? 16'd1 : vp_raw[0][31:16]}, 32'd0, ST_VP_SPOT);
                        end
                        6'd14: begin sub_step <= 6'd15; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_VP_SPOT); end
                        6'd15: begin sub_step <= 6'd16; call_fpu(FP32_MUL, fpu_res, F32_2047, ST_VP_SPOT); end
                        6'd16: begin sub_step <= 6'd17; call_fpu(FP32_ADD, fpu_res, F32_HALF, ST_VP_SPOT); end
                        6'd17: begin sub_step <= 6'd18; call_fpu(FP32_FTOI, fpu_res, 32'd0, ST_VP_SPOT); end
                        6'd18: begin sub_step <= 6'd19; call_fpu(FP32_ITOF, fpu_res, 32'd0, ST_VP_SPOT); end
                        6'd19: begin
                            vp_cfg.spot_ry_inv <= fpu_res;
                            vp_valid <= 1'b1;
                            if (vp_disabled) begin
                                state <= ST_VP_NEXT;
                            end else begin
                                state <= ST_VP_MAT_INIT;
                            end
                        end
                        default: state <= ST_VP_MAT_INIT;
                    endcase
                end

                ST_VP_MAT_INIT: begin
                    // Load Real3D Z,X,Y fix-up matrix into cur_mat
                    for (int i = 0; i < 16; i++) cur_mat[i] <= F32_ZERO;
                    cur_mat[2]  <= F32_MONE;
                    cur_mat[4]  <= F32_ONE;
                    cur_mat[9]  <= F32_MONE;
                    cur_mat[15] <= F32_ONE;
                    cur_alpha   <= F32_ONE;
                    mat_sp      <= 7'd0;
                    trav_sp     <= 8'd0;
                    if (vp_env_idx == 12'd0) begin
                        is_inv_mat <= 1'b0;
                        mat_is_env <= 1'b1;
                        step       <= 6'd0;
                        call_mem(cull_region(vp_mat_base), cull_offset(vp_mat_base), ST_MAT_RD);
                    end else begin
                        coord_rot[0] <= F32_ZERO; coord_rot[1] <= F32_ZERO; coord_rot[2] <= F32_MONE;
                        coord_rot[3] <= F32_ONE;  coord_rot[4] <= F32_ZERO; coord_rot[5] <= F32_ZERO;
                        coord_rot[6] <= F32_ZERO; coord_rot[7] <= F32_MONE; coord_rot[8] <= F32_ZERO;
                        is_inv_mat   <= 1'b1;
                        mat_is_env   <= 1'b1;
                        step         <= 6'd0;
                        call_mem(cull_region(vp_mat_base + {12'd0, vp_env_idx} * 24'd12),
                                 cull_offset(vp_mat_base + {12'd0, vp_env_idx} * 24'd12), ST_MAT_RD);
                    end
                end

                ST_MAT_RD: begin
                    if (!is_inv_mat) begin
                        case (step[3:0])
                            4'd0:  arg_mat[12] <= mem_rdata;
                            4'd1:  arg_mat[13] <= mem_rdata;
                            4'd2:  arg_mat[14] <= mem_rdata;
                            4'd3:  arg_mat[0]  <= mem_rdata;
                            4'd4:  arg_mat[4]  <= mem_rdata;
                            4'd5:  arg_mat[8]  <= mem_rdata;
                            4'd6:  arg_mat[1]  <= mem_rdata;
                            4'd7:  arg_mat[5]  <= mem_rdata;
                            4'd8:  arg_mat[9]  <= mem_rdata;
                            4'd9:  arg_mat[2]  <= mem_rdata;
                            4'd10: arg_mat[6]  <= mem_rdata;
                            default: arg_mat[10] <= mem_rdata;
                        endcase
                    end else begin
                        case (step[3:0])
                            4'd0:  tmp_mat[0]  <= mem_rdata;
                            4'd1:  tmp_mat[1]  <= mem_rdata;
                            4'd2:  tmp_mat[2]  <= mem_rdata;
                            4'd3:  arg_mat[0]  <= mem_rdata;
                            4'd4:  arg_mat[1]  <= mem_rdata;
                            4'd5:  arg_mat[2]  <= mem_rdata;
                            4'd6:  arg_mat[4]  <= mem_rdata;
                            4'd7:  arg_mat[5]  <= mem_rdata;
                            4'd8:  arg_mat[6]  <= mem_rdata;
                            4'd9:  arg_mat[8]  <= mem_rdata;
                            4'd10: arg_mat[9]  <= mem_rdata;
                            default: arg_mat[10] <= mem_rdata;
                        endcase
                    end
                    if (step == 6'd11) begin
                        arg_mat[3]  <= F32_ZERO;
                        arg_mat[7]  <= F32_ZERO;
                        arg_mat[11] <= F32_ZERO;
                        arg_mat[15] <= F32_ONE;
                        if (!is_inv_mat) begin
                            mm_i <= 2'd0; mm_j <= 2'd0; mm_k <= 2'd0; acc <= F32_ZERO;
                            sub_step <= 6'd0;
                            mm_ret <= mat_is_env ? ST_VP_NEXT : (mat_to_reset ? ST_RESET_MAT : ST_FRUST_CALC);
                            state  <= ST_MM_STEP;
                        end else begin
                            sub_step <= 6'd0;
                            state    <= ST_MAT_INV_CALC;
                        end
                    end else begin
                        logic [23:0] mbase;
                        mbase = mat_is_env ? (vp_mat_base + {12'd0, vp_env_idx} * 24'd12)
                                           : (vp_mat_base + {12'd0, node_w[1][11:0]} * 24'd12);
                        step <= step + 6'd1;
                        call_mem(cull_region(mbase + {18'd0, step + 6'd1}),
                                 cull_offset(mbase + {18'd0, step + 6'd1}), ST_MAT_RD);
                    end
                end

                ST_MAT_BUILD: begin
                    state <= ST_MM_STEP;
                end

                ST_MAT_INV_CALC: begin
                    case (sub_step)
                        6'd0:  begin sub_step <= 6'd1; call_fpu(FP32_MUL, arg_mat[0], tmp_mat[0], ST_MAT_INV_CALC); end
                        6'd1:  begin acc <= fpu_res; sub_step <= 6'd2; call_fpu(FP32_MUL, arg_mat[4], tmp_mat[1], ST_MAT_INV_CALC); end
                        6'd2:  begin sub_step <= 6'd3; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd3:  begin acc <= fpu_res; sub_step <= 6'd4; call_fpu(FP32_MUL, arg_mat[8], tmp_mat[2], ST_MAT_INV_CALC); end
                        6'd4:  begin sub_step <= 6'd5; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd5:  begin arg_mat[12] <= {~fpu_res[31], fpu_res[30:0]}; sub_step <= 6'd6; call_fpu(FP32_MUL, arg_mat[1], tmp_mat[0], ST_MAT_INV_CALC); end
                        6'd6:  begin acc <= fpu_res; sub_step <= 6'd7; call_fpu(FP32_MUL, arg_mat[5], tmp_mat[1], ST_MAT_INV_CALC); end
                        6'd7:  begin sub_step <= 6'd8; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd8:  begin acc <= fpu_res; sub_step <= 6'd9; call_fpu(FP32_MUL, arg_mat[9], tmp_mat[2], ST_MAT_INV_CALC); end
                        6'd9:  begin sub_step <= 6'd10; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd10: begin arg_mat[13] <= {~fpu_res[31], fpu_res[30:0]}; sub_step <= 6'd11; call_fpu(FP32_MUL, arg_mat[2], tmp_mat[0], ST_MAT_INV_CALC); end
                        6'd11: begin acc <= fpu_res; sub_step <= 6'd12; call_fpu(FP32_MUL, arg_mat[6], tmp_mat[1], ST_MAT_INV_CALC); end
                        6'd12: begin sub_step <= 6'd13; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd13: begin acc <= fpu_res; sub_step <= 6'd14; call_fpu(FP32_MUL, arg_mat[10], tmp_mat[2], ST_MAT_INV_CALC); end
                        6'd14: begin sub_step <= 6'd15; call_fpu(FP32_ADD, acc, fpu_res, ST_MAT_INV_CALC); end
                        6'd15: begin
                            arg_mat[14] <= {~fpu_res[31], fpu_res[30:0]};
                            mm_i <= 2'd0; mm_j <= 2'd0; mm_k <= 2'd0; acc <= F32_ZERO;
                            mm_ret <= ST_VP_NEXT;
                            state  <= ST_MM_STEP;
                        end
                        default: state <= ST_VP_NEXT;
                    endcase
                end

                // Shared 4x4 matrix multiply: tmp_mat = cur_mat * arg_mat, then copy to cur_mat
                ST_MM_STEP: begin
                    call_fpu(FP32_MUL, cur_mat[{mm_k, mm_i}], arg_mat[{mm_j, mm_k}], ST_MM_MUL_DONE);
                end
                ST_MM_MUL_DONE: begin
                    if (mm_k == 2'd0) begin
                        acc  <= fpu_res;
                        mm_k <= 2'd1;
                        state <= ST_MM_STEP;
                    end else begin
                        call_fpu(FP32_ADD, acc, fpu_res, ST_MM_ADD_DONE);
                    end
                end
                ST_MM_ADD_DONE: begin
                    if (mm_k == 2'd3) begin
                        tmp_mat[{mm_j, mm_i}] <= fpu_res;
                        mm_k <= 2'd0;
                        if (mm_i == 2'd3) begin
                            mm_i <= 2'd0;
                            if (mm_j == 2'd3) begin
                                for (int i = 0; i < 15; i++) cur_mat[i] <= tmp_mat[i];
                                cur_mat[15] <= fpu_res;
                                state <= mm_ret;
                            end else begin
                                mm_j  <= mm_j + 2'd1;
                                state <= ST_MM_STEP;
                            end
                        end else begin
                            mm_i  <= mm_i + 2'd1;
                            state <= ST_MM_STEP;
                        end
                    end else begin
                        acc   <= fpu_res;
                        mm_k  <= mm_k + 2'd1;
                        state <= ST_MM_STEP;
                    end
                end

                ST_VP_NEXT: begin
                    if (mat_is_env) begin
                        mat_is_env <= 1'b0;
                        if (vp_env_idx == 12'd0) begin
                            coord_rot[0] <= cur_mat[0]; coord_rot[1] <= cur_mat[1]; coord_rot[2] <= cur_mat[2];
                            coord_rot[3] <= cur_mat[4]; coord_rot[4] <= cur_mat[5]; coord_rot[5] <= cur_mat[6];
                            coord_rot[6] <= cur_mat[8]; coord_rot[7] <= cur_mat[9]; coord_rot[8] <= cur_mat[10];
                        end
                        // Start descending viewport child!
                        cur_node_addr    <= vp_child_addr;
                        sub_step         <= {3'd0, vp_child_kind};
                        node_body_resume <= 1'b0;
                        state            <= ST_DESC_PTR;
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
                            3'd1: begin model_addr <= cur_node_addr; state <= ST_MODEL_START; end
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

                ST_NODE_ENTER: begin
                    if (step == 6'h3F) begin
                        // mem_rdata holds pointer list entry
                        step <= 6'd0;
                        if (!(mem_rdata[25]) && (cur_plist_idx < 12'd4095)) begin
                            tstk_push({1'b0, 24'd0, cur_alpha, cur_plist_idx + 12'd1, cur_plist_addr, FRM_PLIST});
                        end
                        if (!mem_rdata[24] && mem_rdata[23:0] != 24'd0 && trav_sp < 8'd120) begin
                            cur_node_addr    <= mem_rdata[23:0];
                            node_body_resume <= 1'b0;
                            sub_step         <= 6'd0;
                            state            <= ST_NODE_ENTER;
                        end else begin
                            state <= ST_TRAV_POP;
                        end
                    end else if (cur_node_addr == 24'd0 || !cull_addr_ok(cur_node_addr) || trav_sp >= 8'd120) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        step <= 6'd0;
                        call_mem(cull_region(cur_node_addr), cull_offset(cur_node_addr), ST_NODE_RD);
                    end
                end

                ST_NODE_RD: begin
                    node_w[step[2:0]] <= mem_rdata;
                    if (step == 6'd7) begin
                        state <= ST_NODE_DISPATCH;
                    end else begin
                        step <= step + 6'd1;
                        call_mem(cull_region(cur_node_addr + {18'd0, step + 6'd1}),
                                 cull_offset(cur_node_addr + {18'd0, step + 6'd1}), ST_NODE_RD);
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
                    if (mat_sp >= 7'd63 || trav_sp >= 8'd126) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        step  <= 6'd0;
                        state <= ST_PUSH_MAT;
                    end
                end

                ST_PUSH_MAT: begin
                    mstk_we    <= 1'b1;
                    mstk_waddr <= {mat_sp[5:0], step[3:0]};
                    mstk_wdata <= cur_mat[step[3:0]];
                    if (step == 6'd15) begin
                        mat_sp <= mat_sp + 7'd1;
                        tstk_push({1'b0, 24'd0, cur_alpha, 12'd0, 24'd0, FRM_POP_MAT});
                        mat_to_reset <= node_w[0][7];
                        state        <= ST_NODE_XFORM;
                    end else begin
                        step <= step + 6'd1;
                    end
                end

                ST_NODE_XFORM: begin
                    if (node_w[0][4]) begin
                        // Translate(node_w[2], node_w[3], node_w[4])
                        for (int i = 0; i < 16; i++) arg_mat[i] <= F32_ZERO;
                        arg_mat[0]  <= F32_ONE; arg_mat[5]  <= F32_ONE; arg_mat[10] <= F32_ONE; arg_mat[15] <= F32_ONE;
                        arg_mat[12] <= node_w[2]; arg_mat[13] <= node_w[3]; arg_mat[14] <= node_w[4];
                        mm_i <= 2'd0; mm_j <= 2'd0; mm_k <= 2'd0;
                        sub_step <= 6'd0;
                        mm_ret <= mat_to_reset ? ST_RESET_MAT : ST_FRUST_CALC;
                        state  <= ST_MM_STEP;
                    end else if (node_w[1][11:0] != 12'd0) begin
                        is_inv_mat <= 1'b0;
                        mat_is_env <= 1'b0;
                        step       <= 6'd0;
                        sub_step   <= 6'd0;
                        call_mem(cull_region(vp_mat_base + {12'd0, node_w[1][11:0]} * 24'd12),
                                 cull_offset(vp_mat_base + {12'd0, node_w[1][11:0]} * 24'd12), ST_MAT_RD);
                    end else if (mat_to_reset) begin
                        sub_step <= 6'd0;
                        state    <= ST_RESET_MAT;
                    end else begin
                        sub_step <= 6'd0;
                        state    <= ST_FRUST_CALC;
                    end
                end

                ST_RESET_MAT: begin
                    // Normalize transposed 3x3 columns and multiply by coord_rot (sub_step 0..29)
                    if (sub_step == 6'd0) begin
                        for (int i = 0; i < 16; i++) arg_mat[i] <= F32_ZERO;
                        arg_mat[15] <= F32_ONE;
                        reg_a <= cur_mat[0]; reg_b <= cur_mat[4]; reg_c <= cur_mat[8];
                        sub_step <= 6'd1;
                        call_fpu(FP32_MUL, cur_mat[0], cur_mat[0], ST_RESET_MAT);
                    end else if (sub_step == 6'd1) begin acc <= fpu_res; sub_step <= 6'd2; call_fpu(FP32_MUL, reg_b, reg_b, ST_RESET_MAT); end
                    else if (sub_step == 6'd2) begin sub_step <= 6'd3; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd3) begin acc <= fpu_res; sub_step <= 6'd4; call_fpu(FP32_MUL, reg_c, reg_c, ST_RESET_MAT); end
                    else if (sub_step == 6'd4) begin sub_step <= 6'd5; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd5) begin sub_step <= 6'd6; call_fpu(FP32_RSQRT, (fpu_res[30:23] == 8'd0) ? F32_ONE : fpu_res, 32'd0, ST_RESET_MAT); end
                    else if (sub_step == 6'd6) begin reg_d <= fpu_res; sub_step <= 6'd7; call_fpu(FP32_MUL, reg_a, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd7) begin arg_mat[0] <= fpu_res; sub_step <= 6'd8; call_fpu(FP32_MUL, reg_b, reg_d, ST_RESET_MAT); end
                    else if (sub_step == 6'd8) begin arg_mat[1] <= fpu_res; sub_step <= 6'd9; call_fpu(FP32_MUL, reg_c, reg_d, ST_RESET_MAT); end
                    else if (sub_step == 6'd9) begin
                        arg_mat[2] <= fpu_res;
                        reg_a <= cur_mat[1]; reg_b <= cur_mat[5]; reg_c <= cur_mat[9];
                        sub_step <= 6'd10;
                        call_fpu(FP32_MUL, cur_mat[1], cur_mat[1], ST_RESET_MAT);
                    end else if (sub_step == 6'd10) begin acc <= fpu_res; sub_step <= 6'd11; call_fpu(FP32_MUL, reg_b, reg_b, ST_RESET_MAT); end
                    else if (sub_step == 6'd11) begin sub_step <= 6'd12; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd12) begin acc <= fpu_res; sub_step <= 6'd13; call_fpu(FP32_MUL, reg_c, reg_c, ST_RESET_MAT); end
                    else if (sub_step == 6'd13) begin sub_step <= 6'd14; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd14) begin sub_step <= 6'd15; call_fpu(FP32_RSQRT, (fpu_res[30:23] == 8'd0) ? F32_ONE : fpu_res, 32'd0, ST_RESET_MAT); end
                    else if (sub_step == 6'd15) begin reg_d <= fpu_res; sub_step <= 6'd16; call_fpu(FP32_MUL, reg_a, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd16) begin arg_mat[4] <= fpu_res; sub_step <= 6'd17; call_fpu(FP32_MUL, reg_b, reg_d, ST_RESET_MAT); end
                    else if (sub_step == 6'd17) begin arg_mat[5] <= fpu_res; sub_step <= 6'd18; call_fpu(FP32_MUL, reg_c, reg_d, ST_RESET_MAT); end
                    else if (sub_step == 6'd18) begin
                        arg_mat[6] <= fpu_res;
                        reg_a <= cur_mat[2]; reg_b <= cur_mat[6]; reg_c <= cur_mat[10];
                        sub_step <= 6'd19;
                        call_fpu(FP32_MUL, cur_mat[2], cur_mat[2], ST_RESET_MAT);
                    end else if (sub_step == 6'd19) begin acc <= fpu_res; sub_step <= 6'd20; call_fpu(FP32_MUL, reg_b, reg_b, ST_RESET_MAT); end
                    else if (sub_step == 6'd20) begin sub_step <= 6'd21; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd21) begin acc <= fpu_res; sub_step <= 6'd22; call_fpu(FP32_MUL, reg_c, reg_c, ST_RESET_MAT); end
                    else if (sub_step == 6'd22) begin sub_step <= 6'd23; call_fpu(FP32_ADD, acc, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd23) begin sub_step <= 6'd24; call_fpu(FP32_RSQRT, (fpu_res[30:23] == 8'd0) ? F32_ONE : fpu_res, 32'd0, ST_RESET_MAT); end
                    else if (sub_step == 6'd24) begin reg_d <= fpu_res; sub_step <= 6'd25; call_fpu(FP32_MUL, reg_a, fpu_res, ST_RESET_MAT); end
                    else if (sub_step == 6'd25) begin arg_mat[8] <= fpu_res; sub_step <= 6'd26; call_fpu(FP32_MUL, reg_b, reg_d, ST_RESET_MAT); end
                    else if (sub_step == 6'd26) begin arg_mat[9] <= fpu_res; sub_step <= 6'd27; call_fpu(FP32_MUL, reg_c, reg_d, ST_RESET_MAT); end
                    else if (sub_step == 6'd27) begin
                        arg_mat[10] <= fpu_res;
                        sub_step <= 6'd28;
                        mm_i <= 2'd0; mm_j <= 2'd0; mm_k <= 2'd0;
                        mm_ret <= ST_RESET_MAT;
                        state  <= ST_MM_STEP;
                    end else if (sub_step == 6'd28) begin
                        for (int i = 0; i < 16; i++) arg_mat[i] <= F32_ZERO;
                        arg_mat[0] <= coord_rot[0]; arg_mat[1] <= coord_rot[1]; arg_mat[2] <= coord_rot[2];
                        arg_mat[4] <= coord_rot[3]; arg_mat[5] <= coord_rot[4]; arg_mat[6] <= coord_rot[5];
                        arg_mat[8] <= coord_rot[6]; arg_mat[9] <= coord_rot[7]; arg_mat[10] <= coord_rot[8];
                        arg_mat[15] <= F32_ONE;
                        sub_step <= 6'd0;
                        mm_i <= 2'd0; mm_j <= 2'd0; mm_k <= 2'd0;
                        mm_ret <= ST_FRUST_CALC;
                        state  <= ST_MM_STEP;
                    end
                end

                ST_FRUST_CALC: begin
                    case (sub_step)
                        6'd0: begin
                            cull_r     <= r3d_pf16_to_f32(node_w[7][15:0]);
                            blend_r    <= r3d_pf16_to_f32(node_w[7][31:16]);
                            no_lod_tbl <= (node_w[1][18:12] == 7'h7F);
                            // Plane 0: tz*bnlu - tx*bnlv > cull_r
                            sub_step <= 6'd1; call_fpu(FP32_MUL, cur_mat[14], frust_p[0], ST_FRUST_CALC);
                        end
                        6'd1: begin acc <= fpu_res; sub_step <= 6'd2; call_fpu(FP32_MUL, cur_mat[12], frust_p[1], ST_FRUST_CALC); end
                        6'd2: begin sub_step <= 6'd3; call_fpu(FP32_SUB, acc, fpu_res, ST_FRUST_CALC); end
                        6'd3: begin sub_step <= 6'd4; call_fpu(FP32_CMP, fpu_res, cull_r, ST_FRUST_CALC); end
                        6'd4: begin
                            if (fcmp_gt) begin dbg_nodes_culled <= dbg_nodes_culled + 32'd1; state <= ST_TRAV_POP; end
                            else begin sub_step <= 6'd5; call_fpu(FP32_MUL, cur_mat[14], frust_p[2], ST_FRUST_CALC); end
                        end
                        // Plane 1: tz*bntu + ty*bntw > cull_r
                        6'd5: begin acc <= fpu_res; sub_step <= 6'd6; call_fpu(FP32_MUL, cur_mat[13], frust_p[3], ST_FRUST_CALC); end
                        6'd6: begin sub_step <= 6'd7; call_fpu(FP32_ADD, acc, fpu_res, ST_FRUST_CALC); end
                        6'd7: begin sub_step <= 6'd8; call_fpu(FP32_CMP, fpu_res, cull_r, ST_FRUST_CALC); end
                        6'd8: begin
                            if (fcmp_gt) begin dbg_nodes_culled <= dbg_nodes_culled + 32'd1; state <= ST_TRAV_POP; end
                            else begin sub_step <= 6'd9; call_fpu(FP32_MUL, cur_mat[14], frust_p[4], ST_FRUST_CALC); end
                        end
                        // Plane 2: tz*bnru - tx*bnrv > cull_r
                        6'd9:  begin acc <= fpu_res; sub_step <= 6'd10; call_fpu(FP32_MUL, cur_mat[12], frust_p[5], ST_FRUST_CALC); end
                        6'd10: begin sub_step <= 6'd11; call_fpu(FP32_SUB, acc, fpu_res, ST_FRUST_CALC); end
                        6'd11: begin sub_step <= 6'd12; call_fpu(FP32_CMP, fpu_res, cull_r, ST_FRUST_CALC); end
                        6'd12: begin
                            if (fcmp_gt) begin dbg_nodes_culled <= dbg_nodes_culled + 32'd1; state <= ST_TRAV_POP; end
                            else begin sub_step <= 6'd13; call_fpu(FP32_MUL, cur_mat[14], frust_p[6], ST_FRUST_CALC); end
                        end
                        // Plane 3: tz*bnbu + ty*bnbw > cull_r
                        6'd13: begin acc <= fpu_res; sub_step <= 6'd14; call_fpu(FP32_MUL, cur_mat[13], frust_p[7], ST_FRUST_CALC); end
                        6'd14: begin sub_step <= 6'd15; call_fpu(FP32_ADD, acc, fpu_res, ST_FRUST_CALC); end
                        6'd15: begin sub_step <= 6'd16; call_fpu(FP32_CMP, fpu_res, cull_r, ST_FRUST_CALC); end
                        6'd16: begin
                            if (fcmp_gt) begin
                                dbg_nodes_culled <= dbg_nodes_culled + 32'd1;
                                state <= ST_TRAV_POP;
                            end else if (no_lod_tbl) begin
                                lod_scale <= F32_BIG;
                                state     <= ST_LOD_EVAL;
                            end else begin
                                step <= 6'd0;
                                call_mem(cull_region(vp_lod_base + {14'd0, node_w[1][18:12], 3'b000}),
                                         cull_offset(vp_lod_base + {14'd0, node_w[1][18:12], 3'b000}), ST_LOD_RD);
                            end
                        end
                        default: state <= ST_TRAV_POP;
                    endcase
                end

                ST_LOD_RD: begin
                    lod_tbl[step[2:0]] <= mem_rdata;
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
                        6'd0: begin sub_step <= 6'd1; call_fpu(FP32_MUL, cur_mat[12], cur_mat[12], ST_LOD_CALC); end
                        6'd1: begin acc <= fpu_res; sub_step <= 6'd2; call_fpu(FP32_MUL, cur_mat[13], cur_mat[13], ST_LOD_CALC); end
                        6'd2: begin sub_step <= 6'd3; call_fpu(FP32_ADD, acc, fpu_res, ST_LOD_CALC); end
                        6'd3: begin acc <= fpu_res; sub_step <= 6'd4; call_fpu(FP32_MUL, cur_mat[14], cur_mat[14], ST_LOD_CALC); end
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
                    if (no_lod_tbl) begin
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
                        call_fpu(FP32_CMP, lod_scale, lod_tbl[6], ST_LOD_PICK);
                        sub_step <= 6'd0;
                    end
                end

                ST_LOD_TBL_RD: begin
                    lod_ptrs[step[1:0]] <= mem_rdata;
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
                                call_fpu(FP32_SUB, lod_scale, lod_tbl[6], ST_LOD_PICK);
                            end
                        end
                        6'd1: begin sub_step <= 6'd2; call_fpu(FP32_MUL, lod_tbl[7], fpu_res, ST_LOD_PICK); end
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
                            if (no_lod_tbl) begin
                                mlod <= 2'd0;
                                saved_alpha_tmp <= cur_alpha;
                                node_alpha_val  <= F32_ONE;
                                sub_step        <= 6'd15;
                            end else if (mlod == 2'd3) begin
                                sub_step <= 6'd12;
                                call_fpu(FP32_SUB, lod_scale, lod_tbl[{mlod, 1'b0}], ST_LOD_PICK);
                            end else begin
                                sub_step <= 6'd11;
                                call_fpu(FP32_CMP, lod_scale, lod_tbl[{mlod, 1'b0}], ST_LOD_PICK);
                            end
                        end
                        6'd11: begin
                            if (!fcmp_lt && lod_ptrs[mlod][24]) begin
                                sub_step <= 6'd12;
                                call_fpu(FP32_SUB, lod_scale, lod_tbl[{mlod, 1'b0}], ST_LOD_PICK);
                            end else begin
                                mlod     <= mlod + 2'd1;
                                sub_step <= 6'd10;
                            end
                        end
                        6'd12: begin sub_step <= 6'd13; call_fpu(FP32_MUL, lod_tbl[{mlod, 1'b1}], fpu_res, ST_LOD_PICK); end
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
                                cur_node_addr    <= lod_ptrs[mlod][23:0];
                                sub_step         <= lod_is_model ? 6'd1 : 6'd0;
                                node_body_resume <= 1'b0;
                                state            <= ST_DESC_PTR;
                            end
                        end
                        6'd16: begin sub_step <= 6'd17; call_fpu(FP32_MUL, saved_alpha_tmp, fpu_res, ST_LOD_PICK); end
                        6'd17: begin
                            tstk_push({lod_is_model, 24'd0, fpu_res, 12'd0, lod_ptrs[mlod + 2'd1][23:0], FRM_LOD_SECOND});
                            cur_node_addr    <= lod_ptrs[mlod][23:0];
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
                    if (trav_sp == 8'd0) begin
                        state <= ST_VP_NEXT;
                    end else begin
                        trav_sp <= trav_sp - 8'd1;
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
                    cur_mat[step[3:0]] <= mstk_rdata;
                    if (step == 6'd15) state <= ST_TRAV_POP;
                    else begin step <= step + 6'd1; state <= ST_POP_MAT; end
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
                    call_mem((model_addr >= 24'h10_0000) ? 2'd3 : 2'd2, model_addr[22:0], ST_POLY_HDR_RD);
                end

                ST_POLY_HDR_RD: begin
                    poly_hdr[step[2:0]] <= mem_rdata;
                    if (step == 6'd6) begin
                        state <= ST_POLY_HDR_EVAL;
                    end else begin
                        logic [23:0] a;
                        a = model_addr + poly_pos + {18'd0, step + 6'd1};
                        step <= step + 6'd1;
                        call_mem(model_is_vrom ? 2'd3 : 2'd2, a[22:0], ST_POLY_HDR_RD);
                    end
                end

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
                        poly_inv_tex_w_f <= f32_inv_pow2_32(twc);
                        poly_inv_tex_h_f <= f32_inv_pow2_32(thc);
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
                            sub_step  <= 6'd0;
                            state     <= ST_POLY_VERT_RD;
                        end else begin
                            logic [19:0] caddr;
                            caddr = (color_table_addr[19:0] + {8'd0, poly_hdr[4][19:8]});
                            call_mem(2'd2, {3'd0, caddr}, ST_POLY_CTBL_RD);
                        end
                    end
                end

                ST_POLY_CTBL_RD: begin
                    poly_r    <= mem_rdata[23:16];
                    poly_g    <= mem_rdata[15:8];
                    poly_b    <= mem_rdata[7:0];
                    poly_vidx <= 3'd0;
                    sub_step  <= 6'd0;
                    state     <= ST_POLY_VERT_RD;
                end

                // Read shared verts into vc_* then fetch new verts from memory
                ST_POLY_VERT_RD: begin
                    if (sub_step == 6'd0) begin
                        // Populate shared verts in one step
                        int j;
                        j = 0;
                        for (int i = 0; i < 4; i++) begin
                            if (poly_hdr[0][i] && j < 4) begin
                                vc_px[j] <= pv_px[i]; vc_py[j] <= pv_py[i]; vc_pz[j] <= pv_pz[i];
                                vc_nx[j] <= pv_nx[i]; vc_ny[j] <= pv_ny[i]; vc_nz[j] <= pv_nz[i];
                                vc_fx[j] <= pv_fx[i]; vc_ru[j] <= pv_ru[i]; vc_rv[j] <= pv_rv[i];
                                j = j + 1;
                            end
                        end
                        poly_vidx <= poly_nshared;
                        step      <= 6'd0;
                        sub_step  <= 6'd1;
                    end else if (poly_vidx < poly_nverts) begin
                        logic [23:0] va;
                        va = model_addr + poly_pos + 24'd7 + {19'd0, (poly_vidx - poly_nshared), 2'b00} + {22'd0, step[1:0]};
                        call_mem(model_is_vrom ? 2'd3 : 2'd2, va[22:0], ST_POLY_VERT_CVT);
                    end else begin
                        sub_step <= 6'd0;
                        state    <= ST_POLY_EMIT_SET;
                    end
                end

                ST_POLY_VERT_CVT: begin
                    if (step < 6'd4) begin
                        vraw[step[1:0]] <= mem_rdata;
                        if (step == 6'd3) begin
                            step     <= 6'd4;
                            sub_step <= 6'd1;
                            // Convert ix >> 8 to float
                            call_fpu(FP32_ITOF, {{8{vraw[0][31]}}, vraw[0][31:8]}, 32'd0, ST_POLY_VERT_CVT);
                        end else begin
                            logic [23:0] va;
                            va = model_addr + poly_pos + 24'd7 + {19'd0, (poly_vidx - poly_nshared), 2'b00} + {22'd0, step[1:0] + 2'd1};
                            step <= step + 6'd1;
                            call_mem(model_is_vrom ? 2'd3 : 2'd2, va[22:0], ST_POLY_VERT_CVT);
                        end
                    end else begin
                        case (step)
                            6'd4:  begin vc_px[poly_vidx[1:0]] <= f32_exp_sub(fpu_res, 5'd7); step <= 6'd6; call_fpu(FP32_ITOF, {{8{vraw[1][31]}}, vraw[1][31:8]}, 32'd0, ST_POLY_VERT_CVT); end
                            6'd6:  begin vc_py[poly_vidx[1:0]] <= f32_exp_sub(fpu_res, 5'd7); step <= 6'd8; call_fpu(FP32_ITOF, {{8{vraw[2][31]}}, vraw[2][31:8]}, 32'd0, ST_POLY_VERT_CVT); end
                            6'd8: begin
                                vc_pz[poly_vidx[1:0]] <= f32_exp_sub(fpu_res, 5'd7);
                                vc_ru[poly_vidx[1:0]] <= vraw[3][31:16];
                                vc_rv[poly_vidx[1:0]] <= vraw[3][15:0];
                                if (poly_hdr[1][3]) begin
                                    step <= 6'd10; call_fpu(FP32_ITOF, s8_to_2bp1(vraw[0][7:0]), 32'd0, ST_POLY_VERT_CVT);
                                end else if (poly_hdr[1][5]) begin
                                    if (poly_hdr[0][7]) begin step <= 6'd16; call_fpu(FP32_ITOF, {24'd0, vraw[0][7:0]}, 32'd0, ST_POLY_VERT_CVT); end
                                    else begin step <= 6'd15; call_fpu(FP32_ITOF, s8_to_2bp1(vraw[0][7:0]), 32'd0, ST_POLY_VERT_CVT); end
                                end else begin
                                    step <= 6'd18;
                                end
                            end
                            6'd10: begin step <= 6'd11; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_POLY_VERT_CVT); end
                            6'd11: begin vc_nx[poly_vidx[1:0]] <= fpu_res; step <= 6'd12; call_fpu(FP32_ITOF, s8_to_2bp1(vraw[1][7:0]), 32'd0, ST_POLY_VERT_CVT); end
                            6'd12: begin step <= 6'd13; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_POLY_VERT_CVT); end
                            6'd13: begin vc_ny[poly_vidx[1:0]] <= fpu_res; step <= 6'd14; call_fpu(FP32_ITOF, s8_to_2bp1(vraw[2][7:0]), 32'd0, ST_POLY_VERT_CVT); end
                            6'd14: begin step <= 6'd15; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_POLY_VERT_CVT); end
                            6'd15: begin
                                if (poly_hdr[1][3]) vc_nz[poly_vidx[1:0]] <= fpu_res;
                                else                vc_fx[poly_vidx[1:0]] <= fpu_res;
                                if (!poly_hdr[1][3]) begin
                                    step <= 6'd17; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_POLY_VERT_CVT);
                                end else begin
                                    step <= 6'd18;
                                end
                            end
                            6'd16: begin step <= 6'd17; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_POLY_VERT_CVT); end
                            6'd17: begin vc_fx[poly_vidx[1:0]] <= fpu_res; step <= 6'd18; end
                            6'd18: begin
                                poly_vidx <= poly_vidx + 3'd1;
                                step      <= 6'd0;
                                sub_step  <= 6'd1;
                                state     <= ST_POLY_VERT_RD;
                            end
                            default: state <= ST_POLY_VERT_RD;
                        endcase
                    end
                end

                ST_POLY_EMIT_SET: begin
                    // Save prev_verts for next polygon's SharedVertex mask
                    if (sub_step == 6'd0) begin
                        for (int i = 0; i < 4; i++) begin
                            pv_px[i] <= vc_px[i]; pv_py[i] <= vc_py[i]; pv_pz[i] <= vc_pz[i];
                            pv_nx[i] <= vc_nx[i]; pv_ny[i] <= vc_ny[i]; pv_nz[i] <= vc_nz[i];
                            pv_fx[i] <= vc_fx[i]; pv_ru[i] <= vc_ru[i]; pv_rv[i] <= vc_rv[i];
                        end
                        if (!poly_match_pass) begin
                            state <= ST_POLY_NEXT;
                        end else begin
                            sub_step <= 6'd1;
                            call_fpu(FP32_ITOF, {{8{poly_hdr[1][31]}}, poly_hdr[1][31:8]}, 32'd0, ST_POLY_EMIT_SET);
                        end
                    end else begin
                        case (sub_step)
                            6'd1: begin poly_fnorm[0] <= f32_exp_sub(fpu_res, 5'd22); sub_step <= 6'd3; call_fpu(FP32_ITOF, {{8{poly_hdr[2][31]}}, poly_hdr[2][31:8]}, 32'd0, ST_POLY_EMIT_SET); end
                            6'd3: begin poly_fnorm[1] <= f32_exp_sub(fpu_res, 5'd22); sub_step <= 6'd5; call_fpu(FP32_ITOF, {{8{poly_hdr[3][31]}}, poly_hdr[3][31:8]}, 32'd0, ST_POLY_EMIT_SET); end
                            6'd5: begin poly_fnorm[2] <= f32_exp_sub(fpu_res, 5'd22); sub_step <= 6'd7; call_fpu(FP32_ITOF, {8'd0, poly_hdr[5][31:8]}, 32'd0, ST_POLY_EMIT_SET); end
                            6'd7: begin poly_tex_np   <= f32_exp_sub(fpu_res, 5'd12); sub_step <= 6'd9; call_fpu(FP32_ITOF, {24'd0, poly_orig_a}, 32'd0, ST_POLY_EMIT_SET); end
                            6'd9: begin sub_step <= 6'd10; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_POLY_EMIT_SET); end
                            6'd10: begin sub_step <= 6'd11; call_fpu(FP32_MUL, fpu_res, cur_alpha, ST_POLY_EMIT_SET); end
                            6'd11: begin
                                poly_alpha_f   <= fpu_res;
                                poly_flip_pass <= poly_hdr[1][4]; // double-sided: emit flipped pass first
                                poly_vidx      <= 3'd0;
                                sub_step       <= 6'd0;
                                state          <= ST_TX_FACE_NORM;
                            end
                            default: state <= ST_POLY_NEXT;
                        endcase
                    end
                end

                // Transform face normal into view space + compute flat sun/spec scalars
                ST_TX_FACE_NORM: begin
                    logic [31:0] fn0, fn1, fn2;
                    fn0 = poly_flip_pass ? {~poly_fnorm[0][31], poly_fnorm[0][30:0]} : poly_fnorm[0];
                    fn1 = poly_flip_pass ? {~poly_fnorm[1][31], poly_fnorm[1][30:0]} : poly_fnorm[1];
                    fn2 = poly_flip_pass ? {~poly_fnorm[2][31], poly_fnorm[2][30:0]} : poly_fnorm[2];
                    case (sub_step)
                        6'd0:  begin sub_step <= 6'd1;  call_fpu(FP32_MUL, cur_mat[0], fn0, ST_TX_FACE_NORM); end
                        6'd1:  begin acc <= fpu_res; sub_step <= 6'd2;  call_fpu(FP32_MUL, cur_mat[4], fn1, ST_TX_FACE_NORM); end
                        6'd2:  begin sub_step <= 6'd3;  call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd3:  begin acc <= fpu_res; sub_step <= 6'd4;  call_fpu(FP32_MUL, cur_mat[8], fn2, ST_TX_FACE_NORM); end
                        6'd4:  begin sub_step <= 6'd5;  call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd5:  begin poly_vfnorm[0] <= fpu_res; sub_step <= 6'd6;  call_fpu(FP32_MUL, cur_mat[1], fn0, ST_TX_FACE_NORM); end
                        6'd6:  begin acc <= fpu_res; sub_step <= 6'd7;  call_fpu(FP32_MUL, cur_mat[5], fn1, ST_TX_FACE_NORM); end
                        6'd7:  begin sub_step <= 6'd8;  call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd8:  begin acc <= fpu_res; sub_step <= 6'd9;  call_fpu(FP32_MUL, cur_mat[9], fn2, ST_TX_FACE_NORM); end
                        6'd9:  begin sub_step <= 6'd10; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd10: begin poly_vfnorm[1] <= fpu_res; sub_step <= 6'd11; call_fpu(FP32_MUL, cur_mat[2], fn0, ST_TX_FACE_NORM); end
                        6'd11: begin acc <= fpu_res; sub_step <= 6'd12; call_fpu(FP32_MUL, cur_mat[6], fn1, ST_TX_FACE_NORM); end
                        6'd12: begin sub_step <= 6'd13; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd13: begin acc <= fpu_res; sub_step <= 6'd14; call_fpu(FP32_MUL, cur_mat[10], fn2, ST_TX_FACE_NORM); end
                        6'd14: begin sub_step <= 6'd15; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd15: begin
                            poly_vfnorm[2] <= fpu_res;
                            sub_step <= 6'd16; call_fpu(FP32_MUL, vp_cfg.sun_dir_x, poly_vfnorm[0], ST_TX_FACE_NORM);
                        end
                        6'd16: begin acc <= fpu_res; sub_step <= 6'd17; call_fpu(FP32_MUL, vp_cfg.sun_dir_y, poly_vfnorm[1], ST_TX_FACE_NORM); end
                        6'd17: begin sub_step <= 6'd18; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd18: begin acc <= fpu_res; sub_step <= 6'd19; call_fpu(FP32_MUL, vp_cfg.sun_dir_z, poly_vfnorm[2], ST_TX_FACE_NORM); end
                        6'd19: begin sub_step <= 6'd20; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_FACE_NORM); end
                        6'd20: begin
                            flat_sun_f <= fpu_res;
                            if (poly_hdr[0][7]) begin
                                // rz = -sun_dir.z + 2*ndotl*vfnorm.z
                                sub_step <= 6'd21; call_fpu(FP32_MUL, fpu_res, poly_vfnorm[2], ST_TX_FACE_NORM);
                            end else begin
                                flat_spec_rz <= F32_ZERO;
                                poly_vidx    <= 3'd0;
                                sub_step     <= 6'd0;
                                state        <= ST_TX_VERT;
                            end
                        end
                        6'd21: begin sub_step <= 6'd22; call_fpu(FP32_MUL, fpu_res, F32_TWO, ST_TX_FACE_NORM); end
                        6'd22: begin sub_step <= 6'd23; call_fpu(FP32_SUB, fpu_res, vp_cfg.sun_dir_z, ST_TX_FACE_NORM); end
                        6'd23: begin
                            flat_spec_rz <= fpu_res[31] ? F32_ZERO : fpu_res;
                            poly_vidx    <= 3'd0;
                            sub_step     <= 6'd0;
                            state        <= ST_TX_VERT;
                        end
                        default: state <= ST_TX_VERT;
                    endcase
                end

                // Transform each vertex (view_pos, clip, normal, face_dot, lod_base, u, v, shade)
                ST_TX_VERT: begin
                    logic [1:0] vi;
                    logic [31:0] vn0, vn1, vn2;
                    vi  = poly_vidx[1:0];
                    vn0 = poly_flip_pass ? {~vc_nx[vi][31], vc_nx[vi][30:0]} : vc_nx[vi];
                    vn1 = poly_flip_pass ? {~vc_ny[vi][31], vc_ny[vi][30:0]} : vc_ny[vi];
                    vn2 = poly_flip_pass ? {~vc_nz[vi][31], vc_nz[vi][30:0]} : vc_nz[vi];
                    case (sub_step)
                        // view_x = m0*x + m4*y + m8*z + m12
                        6'd0:  begin sub_step <= 6'd1;  call_fpu(FP32_MUL, cur_mat[0], vc_px[vi], ST_TX_VERT); end
                        6'd1:  begin acc <= fpu_res; sub_step <= 6'd2;  call_fpu(FP32_MUL, cur_mat[4], vc_py[vi], ST_TX_VERT); end
                        6'd2:  begin sub_step <= 6'd3;  call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd3:  begin acc <= fpu_res; sub_step <= 6'd4;  call_fpu(FP32_MUL, cur_mat[8], vc_pz[vi], ST_TX_VERT); end
                        6'd4:  begin sub_step <= 6'd5;  call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd5:  begin sub_step <= 6'd6;  call_fpu(FP32_ADD, fpu_res, cur_mat[12], ST_TX_VERT); end
                        6'd6:  begin tvx <= fpu_res; sub_step <= 6'd7;  call_fpu(FP32_MUL, cur_mat[1], vc_px[vi], ST_TX_VERT); end
                        // view_y
                        6'd7:  begin acc <= fpu_res; sub_step <= 6'd8;  call_fpu(FP32_MUL, cur_mat[5], vc_py[vi], ST_TX_VERT); end
                        6'd8:  begin sub_step <= 6'd9;  call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd9:  begin acc <= fpu_res; sub_step <= 6'd10; call_fpu(FP32_MUL, cur_mat[9], vc_pz[vi], ST_TX_VERT); end
                        6'd10: begin sub_step <= 6'd11; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd11: begin sub_step <= 6'd12; call_fpu(FP32_ADD, fpu_res, cur_mat[13], ST_TX_VERT); end
                        6'd12: begin tvy <= fpu_res; sub_step <= 6'd13; call_fpu(FP32_MUL, cur_mat[2], vc_px[vi], ST_TX_VERT); end
                        // view_z
                        6'd13: begin acc <= fpu_res; sub_step <= 6'd14; call_fpu(FP32_MUL, cur_mat[6], vc_py[vi], ST_TX_VERT); end
                        6'd14: begin sub_step <= 6'd15; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd15: begin acc <= fpu_res; sub_step <= 6'd16; call_fpu(FP32_MUL, cur_mat[10], vc_pz[vi], ST_TX_VERT); end
                        6'd16: begin sub_step <= 6'd17; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd17: begin sub_step <= 6'd18; call_fpu(FP32_ADD, fpu_res, cur_mat[14], ST_TX_VERT); end
                        6'd18: begin
                            tv_vz[vi] <= fpu_res;
                            tv_cw[vi] <= {~fpu_res[31], fpu_res[30:0]}; // clip_w = -view_z
                            sub_step <= 6'd19; call_fpu(FP32_MUL, p00, tvx, ST_TX_VERT);
                        end
                        // clip_x = p00*vx + p02*vz, clip_y = p11*vy + p12*vz
                        6'd19: begin acc <= fpu_res; sub_step <= 6'd20; call_fpu(FP32_MUL, p02, tv_vz[vi], ST_TX_VERT); end
                        6'd20: begin sub_step <= 6'd21; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd21: begin tv_cx[vi] <= fpu_res; sub_step <= 6'd22; call_fpu(FP32_MUL, p11, tvy, ST_TX_VERT); end
                        6'd22: begin acc <= fpu_res; sub_step <= 6'd23; call_fpu(FP32_MUL, p12, tv_vz[vi], ST_TX_VERT); end
                        6'd23: begin sub_step <= 6'd24; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd24: begin
                            tv_cy[vi] <= fpu_res;
                            // face_dot = dot(vpos, vfnorm)
                            sub_step <= 6'd25; call_fpu(FP32_MUL, tvx, poly_vfnorm[0], ST_TX_VERT);
                        end
                        6'd25: begin acc <= fpu_res; sub_step <= 6'd26; call_fpu(FP32_MUL, tvy, poly_vfnorm[1], ST_TX_VERT); end
                        6'd26: begin sub_step <= 6'd27; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd27: begin acc <= fpu_res; sub_step <= 6'd28; call_fpu(FP32_MUL, tv_vz[vi], poly_vfnorm[2], ST_TX_VERT); end
                        6'd28: begin sub_step <= 6'd29; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd29: begin
                            tv_fd[vi] <= fpu_res;
                            if (poly_hdr[6][10]) begin
                                // lod_base = face_dot * (-cota) * tex_np
                                sub_step <= 6'd30; call_fpu(FP32_MUL, fpu_res, {~vp_cfg.cota[31], vp_cfg.cota[30:0]}, ST_TX_VERT);
                            end else begin
                                tv_lb[vi] <= F32_ZERO;
                                if (poly_hdr[1][3]) begin
                                    sub_step <= 6'd32; call_fpu(FP32_MUL, cur_mat[0], vn0, ST_TX_VERT);
                                end else if (poly_hdr[1][5]) begin
                                    tv_sh[vi] <= vc_fx[vi];
                                    sub_step  <= 6'd52;
                                end else begin
                                    tv_sh[vi] <= flat_sun_f;
                                    sub_step  <= 6'd52;
                                end
                            end
                        end
                        6'd30: begin sub_step <= 6'd31; call_fpu(FP32_MUL, fpu_res, poly_tex_np, ST_TX_VERT); end
                        6'd31: begin
                            tv_lb[vi] <= fpu_res;
                            if (poly_hdr[1][3]) begin
                                // Smooth shading: transform vertex normal
                                sub_step <= 6'd32; call_fpu(FP32_MUL, cur_mat[0], vn0, ST_TX_VERT);
                            end else if (poly_hdr[1][5]) begin
                                tv_sh[vi] <= vc_fx[vi];
                                sub_step  <= 6'd52;
                            end else begin
                                tv_sh[vi] <= flat_sun_f;
                                sub_step  <= 6'd52;
                            end
                        end
                        6'd32: begin acc <= fpu_res; sub_step <= 6'd33; call_fpu(FP32_MUL, cur_mat[4], vn1, ST_TX_VERT); end
                        6'd33: begin sub_step <= 6'd34; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd34: begin acc <= fpu_res; sub_step <= 6'd35; call_fpu(FP32_MUL, cur_mat[8], vn2, ST_TX_VERT); end
                        6'd35: begin sub_step <= 6'd36; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd36: begin tnx <= fpu_res; sub_step <= 6'd37; call_fpu(FP32_MUL, cur_mat[1], vn0, ST_TX_VERT); end
                        6'd37: begin acc <= fpu_res; sub_step <= 6'd38; call_fpu(FP32_MUL, cur_mat[5], vn1, ST_TX_VERT); end
                        6'd38: begin sub_step <= 6'd39; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd39: begin acc <= fpu_res; sub_step <= 6'd40; call_fpu(FP32_MUL, cur_mat[9], vn2, ST_TX_VERT); end
                        6'd40: begin sub_step <= 6'd41; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd41: begin tny <= fpu_res; sub_step <= 6'd42; call_fpu(FP32_MUL, cur_mat[2], vn0, ST_TX_VERT); end
                        6'd42: begin acc <= fpu_res; sub_step <= 6'd43; call_fpu(FP32_MUL, cur_mat[6], vn1, ST_TX_VERT); end
                        6'd43: begin sub_step <= 6'd44; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd44: begin acc <= fpu_res; sub_step <= 6'd45; call_fpu(FP32_MUL, cur_mat[10], vn2, ST_TX_VERT); end
                        6'd45: begin sub_step <= 6'd46; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd46: begin
                            tnz <= fpu_res;
                            sub_step <= 6'd47; call_fpu(FP32_MUL, vp_cfg.sun_dir_x, tnx, ST_TX_VERT);
                        end
                        6'd47: begin acc <= fpu_res; sub_step <= 6'd48; call_fpu(FP32_MUL, vp_cfg.sun_dir_y, tny, ST_TX_VERT); end
                        6'd48: begin sub_step <= 6'd49; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd49: begin acc <= fpu_res; sub_step <= 6'd50; call_fpu(FP32_MUL, vp_cfg.sun_dir_z, tnz, ST_TX_VERT); end
                        6'd50: begin sub_step <= 6'd51; call_fpu(FP32_ADD, acc, fpu_res, ST_TX_VERT); end
                        6'd51: begin tv_sh[vi] <= fpu_res; sub_step <= 6'd52; end
                        // Texture coordinates u, v
                        6'd52: begin
                            if (poly_hdr[6][10]) begin
                                sub_step <= 6'd53; call_fpu(FP32_ITOF, {16'd0, vc_ru[vi]}, 32'd0, ST_TX_VERT);
                            end else begin
                                tv_u[vi] <= F32_ZERO; tv_v[vi] <= F32_ZERO; sub_step <= 6'd60;
                            end
                        end
                        6'd53: begin
                            logic [31:0] us;
                            us = poly_hdr[1][6] ? fpu_res : f32_exp_sub(fpu_res, 5'd3);
                            sub_step <= 6'd56; call_fpu(FP32_MUL, us, poly_inv_tex_w_f, ST_TX_VERT);
                        end
                        6'd56: begin tv_u[vi] <= fpu_res; sub_step <= 6'd57; call_fpu(FP32_ITOF, {16'd0, vc_rv[vi]}, 32'd0, ST_TX_VERT); end
                        6'd57: begin
                            logic [31:0] vs;
                            vs = poly_hdr[1][6] ? fpu_res : f32_exp_sub(fpu_res, 5'd3);
                            sub_step <= 6'd60; call_fpu(FP32_MUL, vs, poly_inv_tex_h_f, ST_TX_VERT);
                        end
                        6'd60: begin
                            if (poly_hdr[6][10]) tv_v[vi] <= fpu_res;
                            sub_step <= 6'd0;
                            if (poly_vidx + 3'd1 >= poly_nverts) begin
                                tri_idx <= 2'd0;
                                state   <= ST_TRI_SETUP;
                            end else begin
                                poly_vidx <= poly_vidx + 3'd1;
                            end
                        end
                        default: state <= ST_TRI_SETUP;
                    endcase
                end

                ST_TRI_SETUP: begin
                    logic [1:0] i0, i1, i2;
                    cvert_t     vv0, vv1, vv2;
                    logic [4:0] inp0, inp1, inp2;
                    logic       all_pos_w, t_rej, t_acc, bf_cull;
                    i0  = tri_vmap(tri_idx[0], 2'd0);
                    i1  = tri_vmap(tri_idx[0], 2'd1);
                    i2  = tri_vmap(tri_idx[0], 2'd2);
                    vv0 = '{tv_cx[i0], tv_cy[i0], tv_cw[i0], tv_vz[i0], tv_u[i0], tv_v[i0], tv_sh[i0], tv_fd[i0], tv_lb[i0]};
                    vv1 = '{tv_cx[i1], tv_cy[i1], tv_cw[i1], tv_vz[i1], tv_u[i1], tv_v[i1], tv_sh[i1], tv_fd[i1], tv_lb[i1]};
                    vv2 = '{tv_cx[i2], tv_cy[i2], tv_cw[i2], tv_vz[i2], tv_u[i2], tv_v[i2], tv_sh[i2], tv_fd[i2], tv_lb[i2]};
                    for (int p = 0; p < 5; p++) begin
                        inp0[p] = f32_in_plane(vv0, 3'(p));
                        inp1[p] = f32_in_plane(vv1, 3'(p));
                        inp2[p] = f32_in_plane(vv2, 3'(p));
                    end
                    all_pos_w = !vv0.cw[31] && !vv1.cw[31] && !vv2.cw[31];
                    bf_cull = !tv_fd[i0][31] && (tv_fd[i0][30:23] != 8'd0) &&
                              !tv_fd[i1][31] && (tv_fd[i1][30:23] != 8'd0) &&
                              !tv_fd[i2][31] && (tv_fd[i2][30:23] != 8'd0);
                    t_rej = !(inp0[0] || inp1[0] || inp2[0]) ||
                            (all_pos_w && (
                                !(inp0[1] || inp1[1] || inp2[1]) ||
                                !(inp0[2] || inp1[2] || inp2[2]) ||
                                !(inp0[3] || inp1[3] || inp2[3]) ||
                                !(inp0[4] || inp1[4] || inp2[4])));
                    t_acc = (inp0 == 5'h1F) && (inp1 == 5'h1F) && (inp2 == 5'h1F);

                    if (bf_cull || t_rej) begin
                        if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1;
                        end else if (poly_flip_pass) begin
                            poly_flip_pass <= 1'b0;
                            sub_step       <= 6'd0;
                            state          <= ST_TX_FACE_NORM;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end else if (t_acc) begin
                        // Fast path: all 3 vertices inside all 5 frustum planes -> skip clipper M20K
                        cl_trivial_acc <= 1'b1;
                        cl_fast        <= 1'b1;
                        cl_nin         <= 4'd3;
                        cl_i           <= 4'd0;
                        sub_step       <= 6'd0;
                        state          <= ST_TRI_DIV;
                    end else begin
                        cl_trivial_acc <= 1'b0;
                        cl_fast        <= 1'b0;
                        cl_bank        <= 1'b0;
                        cl_i           <= 4'd0;
                        cl_f           <= 4'd0;
                        cl_nin         <= 4'd3;
                        cl_nout        <= 4'd0;
                        cl_plane       <= 3'd0;
                        sub_step       <= 6'd0;
                        state          <= ST_CL_LOAD;
                    end
                end

                // Load triangle's 3 vertices into clipper M20K bank 0 (27 cycles)
                ST_CL_LOAD: begin
                    logic [1:0] vi;
                    cvert_t     vv;
                    vi = tri_vmap(tri_idx[0], cl_i[1:0]);
                    vv = '{tv_cx[vi], tv_cy[vi], tv_cw[vi], tv_vz[vi], tv_u[vi], tv_v[vi], tv_sh[vi], tv_fd[vi], tv_lb[vi]};
                    cl_ram_we    <= 1'b1;
                    cl_ram_waddr <= {1'b0, cl_i[2:0], cl_f};
                    cl_ram_wdata <= cvert_get(vv, cl_f);
                    if (cl_f == 4'd8) begin
                        cl_f <= 4'd0;
                        if (cl_i == 4'd2) begin
                            cl_i     <= 4'd0;
                            sub_step <= 6'd0;
                            state    <= cl_trivial_acc ? ST_TRI_DIV : ST_TRI_CLIP;
                        end else begin
                            cl_i <= cl_i + 4'd1;
                        end
                    end else begin
                        cl_f <= cl_f + 4'd1;
                    end
                end

                // 5-plane Sutherland-Hodgman frustum clip using M20K ping-pong buffers
                //   Plane 0: cw >= NEAR_PLANE
                //   Plane 1: cx >= -cw   (d = cx + cw)
                //   Plane 2: cx <=  cw   (d = cw - cx)
                //   Plane 3: cy >= -cw   (d = cy + cw)
                //   Plane 4: cy <=  cw   (d = cw - cy)
                ST_TRI_CLIP: begin
                    if (sub_step == 6'd0) begin
                        sub_step <= 6'd1; // comb read of cl_prv_v field 0
                    end else if (sub_step >= 6'd1 && sub_step <= 6'd9) begin
                        case (sub_step)
                            6'd1: cl_prv_v.cx <= cl_ram_rdata;
                            6'd2: cl_prv_v.cy <= cl_ram_rdata;
                            6'd3: cl_prv_v.cw <= cl_ram_rdata;
                            6'd4: cl_prv_v.vz <= cl_ram_rdata;
                            6'd5: cl_prv_v.u  <= cl_ram_rdata;
                            6'd6: cl_prv_v.v  <= cl_ram_rdata;
                            6'd7: cl_prv_v.sh <= cl_ram_rdata;
                            6'd8: cl_prv_v.fd <= cl_ram_rdata;
                            default: cl_prv_v.lb <= cl_ram_rdata;
                        endcase
                        sub_step <= sub_step + 6'd1;
                    end else if (sub_step == 6'd10) begin
                        sub_step <= 6'd11; // comb read of cl_cur_v field 0
                    end else if (sub_step >= 6'd11 && sub_step <= 6'd19) begin
                        case (sub_step)
                            6'd11: cl_cur_v.cx <= cl_ram_rdata;
                            6'd12: cl_cur_v.cy <= cl_ram_rdata;
                            6'd13: cl_cur_v.cw <= cl_ram_rdata;
                            6'd14: cl_cur_v.vz <= cl_ram_rdata;
                            6'd15: cl_cur_v.u  <= cl_ram_rdata;
                            6'd16: cl_cur_v.v  <= cl_ram_rdata;
                            6'd17: cl_cur_v.sh <= cl_ram_rdata;
                            6'd18: cl_cur_v.fd <= cl_ram_rdata;
                            default: cl_cur_v.lb <= cl_ram_rdata;
                        endcase
                        sub_step <= sub_step + 6'd1;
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
                        if (cl_plane == 3'd0 && cl_f == 4'd2) begin
                            cl_ram_we    <= 1'b1;
                            cl_ram_waddr <= {~cl_bank, cl_nout[2:0], 4'd2};
                            cl_ram_wdata <= R3D_NEAR_PLANE;
                            cl_f         <= 4'd3;
                        end else begin
                            sub_step <= 6'd29;
                            call_fpu(FP32_SUB, cl_b_val, cl_a_val, ST_TRI_CLIP);
                        end
                    end else if (sub_step == 6'd29) begin
                        sub_step <= 6'd30;
                        call_fpu(FP32_MUL, fpu_res, cl_t, ST_TRI_CLIP);
                    end else if (sub_step == 6'd30) begin
                        sub_step <= 6'd31;
                        call_fpu(FP32_ADD, cl_a_val, fpu_res, ST_TRI_CLIP);
                    end else if (sub_step == 6'd31) begin
                        cl_ram_we    <= 1'b1;
                        cl_ram_waddr <= {~cl_bank, cl_nout[2:0], cl_f};
                        cl_ram_wdata <= fpu_res;
                        if (cl_f == 4'd8) begin
                            cl_nout  <= cl_nout + 4'd1;
                            sub_step <= 6'd32;
                        end else begin
                            cl_f     <= cl_f + 4'd1;
                            sub_step <= 6'd28;
                        end
                    end else if (sub_step == 6'd32) begin
                        if (f32_in_plane(cl_cur_v, cl_plane) && (cl_nout < 4'd8)) begin
                            cl_f     <= 4'd0;
                            sub_step <= 6'd40;
                        end else begin
                            sub_step <= 6'd50;
                        end
                    end else if (sub_step == 6'd40) begin
                        cl_ram_we    <= 1'b1;
                        cl_ram_waddr <= {~cl_bank, cl_nout[2:0], cl_f};
                        cl_ram_wdata <= cvert_get(cl_cur_v, cl_f);
                        if (cl_f == 4'd8) begin
                            cl_nout  <= cl_nout + 4'd1;
                            sub_step <= 6'd50;
                        end else begin
                            cl_f <= cl_f + 4'd1;
                        end
                    end else if (sub_step == 6'd50) begin
                        cl_prv_v <= cl_cur_v;
                        if (cl_i + 4'd1 >= cl_nin) begin
                            if (cl_nout < 4'd3) begin
                                if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                                    tri_idx <= 2'd1; state <= ST_TRI_SETUP;
                                end else if (poly_flip_pass) begin
                                    poly_flip_pass <= 1'b0; sub_step <= 6'd0; state <= ST_TX_FACE_NORM;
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
                            sub_step <= 6'd10;
                        end
                    end
                end

                // Perspective divide & viewport transform for all cl_nin verts (fast path bypasses M20K)
                ST_TRI_DIV: begin
                    if (cl_nin < 4'd3) begin
                        if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1; state <= ST_TRI_SETUP;
                        end else if (poly_flip_pass) begin
                            poly_flip_pass <= 1'b0; sub_step <= 6'd0; state <= ST_TX_FACE_NORM;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end else if (cl_i >= cl_nin) begin
                        cl_emitted <= 4'd0;
                        cl_ld_slot <= cl_fast ? 2'd3 : 2'd0;
                        sub_step   <= 6'd0;
                        state      <= ST_TRI_EMIT;
                    end else begin
                        logic [1:0] fvi;
                        fvi = tri_vmap(tri_idx[0], cl_i[1:0]);
                        case (sub_step)
                            6'd0: begin
                                if (cl_fast) begin
                                    cl_cur_v.cx <= tv_cx[fvi];
                                    cl_cur_v.cy <= tv_cy[fvi];
                                    cl_cur_v.cw <= tv_cw[fvi];
                                    sub_step    <= 6'd4;
                                    call_fpu(FP32_RCP, tv_cw[fvi], 32'd0, ST_TRI_DIV);
                                end else begin
                                    sub_step <= 6'd1; // comb read field 0 (cx)
                                end
                            end
                            6'd1:  begin cl_cur_v.cx <= cl_ram_rdata; sub_step <= 6'd2; end // comb read 1 (cy)
                            6'd2:  begin cl_cur_v.cy <= cl_ram_rdata; sub_step <= 6'd3; end // comb read 2 (cw)
                            6'd3:  begin cl_cur_v.cw <= cl_ram_rdata; sub_step <= 6'd4; call_fpu(FP32_RCP, cl_ram_rdata, 32'd0, ST_TRI_DIV); end
                            6'd4:  begin cl_cur_v.cw <= fpu_res; sub_step <= 6'd5; call_fpu(FP32_MUL, cl_cur_v.cx, fpu_res, ST_TRI_DIV); end
                            6'd5:  begin sub_step <= 6'd6; call_fpu(FP32_ADD, f32_exp_sub(fpu_res, 5'd1), F32_HALF, ST_TRI_DIV); end
                            6'd6:  begin sub_step <= 6'd7; call_fpu(FP32_MUL, fpu_res, vp_wf, ST_TRI_DIV); end
                            6'd7:  begin sub_step <= 6'd8; call_fpu(FP32_ADD, fpu_res, vp_xf, ST_TRI_DIV); end
                            6'd8:  begin
                                if (cl_fast) begin
                                    case (cl_i[1:0])
                                        2'd0:    tri_out.v0.sx <= fpu_res;
                                        2'd1:    tri_out.v1.sx <= fpu_res;
                                        default: tri_out.v2.sx <= fpu_res;
                                    endcase
                                end else begin
                                    cl_ram_we    <= 1'b1;
                                    cl_ram_waddr <= {cl_bank, cl_i[2:0], 4'd0};
                                    cl_ram_wdata <= fpu_res;
                                end
                                sub_step <= 6'd9;
                                call_fpu(FP32_MUL, cl_cur_v.cy, cl_cur_v.cw, ST_TRI_DIV);
                            end
                            6'd9:  begin sub_step <= 6'd10; call_fpu(FP32_ADD, f32_exp_sub(fpu_res, 5'd1), F32_HALF, ST_TRI_DIV); end
                            6'd10: begin sub_step <= 6'd11; call_fpu(FP32_MUL, fpu_res, vp_hf, ST_TRI_DIV); end
                            6'd11: begin sub_step <= 6'd12; call_fpu(FP32_ADD, fpu_res, vp_yf, ST_TRI_DIV); end
                            6'd12: begin
                                if (cl_fast) begin
                                    case (cl_i[1:0])
                                        2'd0: begin
                                            tri_out.v0.sy       <= fpu_res;
                                            tri_out.v0.inv_w    <= cl_cur_v.cw;
                                            tri_out.v0.u        <= tv_u[fvi];
                                            tri_out.v0.v        <= tv_v[fvi];
                                            tri_out.v0.shade    <= tv_sh[fvi];
                                            tri_out.v0.view_z   <= tv_vz[fvi];
                                            tri_out.v0.face_dot <= tv_fd[fvi];
                                            tri_out.v0.lod_base <= tv_lb[fvi];
                                        end
                                        2'd1: begin
                                            tri_out.v1.sy       <= fpu_res;
                                            tri_out.v1.inv_w    <= cl_cur_v.cw;
                                            tri_out.v1.u        <= tv_u[fvi];
                                            tri_out.v1.v        <= tv_v[fvi];
                                            tri_out.v1.shade    <= tv_sh[fvi];
                                            tri_out.v1.view_z   <= tv_vz[fvi];
                                            tri_out.v1.face_dot <= tv_fd[fvi];
                                            tri_out.v1.lod_base <= tv_lb[fvi];
                                        end
                                        default: begin
                                            tri_out.v2.sy       <= fpu_res;
                                            tri_out.v2.inv_w    <= cl_cur_v.cw;
                                            tri_out.v2.u        <= tv_u[fvi];
                                            tri_out.v2.v        <= tv_v[fvi];
                                            tri_out.v2.shade    <= tv_sh[fvi];
                                            tri_out.v2.view_z   <= tv_vz[fvi];
                                            tri_out.v2.face_dot <= tv_fd[fvi];
                                            tri_out.v2.lod_base <= tv_lb[fvi];
                                        end
                                    endcase
                                    cl_i     <= cl_i + 4'd1;
                                    sub_step <= 6'd0;
                                end else begin
                                    cl_ram_we    <= 1'b1;
                                    cl_ram_waddr <= {cl_bank, cl_i[2:0], 4'd1};
                                    cl_ram_wdata <= fpu_res;
                                    sub_step     <= 6'd13;
                                end
                            end
                            6'd13: begin
                                cl_ram_we    <= 1'b1;
                                cl_ram_waddr <= {cl_bank, cl_i[2:0], 4'd2};
                                cl_ram_wdata <= cl_cur_v.cw;
                                cl_i         <= cl_i + 4'd1;
                                sub_step     <= 6'd0;
                            end
                            default: begin
                                cl_emitted <= 4'd0;
                                cl_ld_slot <= cl_fast ? 2'd3 : 2'd0;
                                sub_step   <= 6'd0;
                                state      <= ST_TRI_EMIT;
                            end
                        endcase
                    end
                end

                // Stream triangle fan (0, k+1, k+2) for k = 0 .. cl_nin - 3 from cl_ram[cl_bank]
                ST_TRI_EMIT: begin
                    if (cl_ld_slot != 2'd3) begin
                        if (sub_step == 6'd0) begin
                            sub_step <= 6'd1; // comb read field 0
                        end else if (sub_step >= 6'd1 && sub_step <= 6'd9) begin
                            case (cl_ld_slot)
                                2'd0: case (sub_step)
                                    6'd1: tri_out.v0.sx       <= cl_ram_rdata;
                                    6'd2: tri_out.v0.sy       <= cl_ram_rdata;
                                    6'd3: tri_out.v0.inv_w    <= cl_ram_rdata;
                                    6'd4: tri_out.v0.view_z   <= cl_ram_rdata;
                                    6'd5: tri_out.v0.u        <= cl_ram_rdata;
                                    6'd6: tri_out.v0.v        <= cl_ram_rdata;
                                    6'd7: tri_out.v0.shade    <= cl_ram_rdata;
                                    6'd8: tri_out.v0.face_dot <= cl_ram_rdata;
                                    default: tri_out.v0.lod_base <= cl_ram_rdata;
                                endcase
                                2'd1: case (sub_step)
                                    6'd1: tri_out.v1.sx       <= cl_ram_rdata;
                                    6'd2: tri_out.v1.sy       <= cl_ram_rdata;
                                    6'd3: tri_out.v1.inv_w    <= cl_ram_rdata;
                                    6'd4: tri_out.v1.view_z   <= cl_ram_rdata;
                                    6'd5: tri_out.v1.u        <= cl_ram_rdata;
                                    6'd6: tri_out.v1.v        <= cl_ram_rdata;
                                    6'd7: tri_out.v1.shade    <= cl_ram_rdata;
                                    6'd8: tri_out.v1.face_dot <= cl_ram_rdata;
                                    default: tri_out.v1.lod_base <= cl_ram_rdata;
                                endcase
                                default: case (sub_step)
                                    6'd1: tri_out.v2.sx       <= cl_ram_rdata;
                                    6'd2: tri_out.v2.sy       <= cl_ram_rdata;
                                    6'd3: tri_out.v2.inv_w    <= cl_ram_rdata;
                                    6'd4: tri_out.v2.view_z   <= cl_ram_rdata;
                                    6'd5: tri_out.v2.u        <= cl_ram_rdata;
                                    6'd6: tri_out.v2.v        <= cl_ram_rdata;
                                    6'd7: tri_out.v2.shade    <= cl_ram_rdata;
                                    6'd8: tri_out.v2.face_dot <= cl_ram_rdata;
                                    default: tri_out.v2.lod_base <= cl_ram_rdata;
                                endcase
                            endcase
                            if (sub_step == 6'd9) begin
                                sub_step <= 6'd0;
                                if (cl_ld_slot == 2'd0)      cl_ld_slot <= 2'd1;
                                else if (cl_ld_slot == 2'd1) cl_ld_slot <= 2'd2;
                                else                         cl_ld_slot <= 2'd3;
                            end else begin
                                sub_step <= sub_step + 6'd1;
                            end
                        end
                    end else if (!tri_valid &&
                                 !tri_out.v0.face_dot[31] && (tri_out.v0.face_dot[30:23] != 8'd0) &&
                                 !tri_out.v1.face_dot[31] && (tri_out.v1.face_dot[30:23] != 8'd0) &&
                                 !tri_out.v2.face_dot[31] && (tri_out.v2.face_dot[30:23] != 8'd0)) begin
                        // Post-clip backface cull (matches r3d_ref.cpp:1335).
                        if (cl_emitted + 4'd3 < cl_nin) begin
                            tri_out.v1 <= tri_out.v2;
                            cl_emitted <= cl_emitted + 4'd1;
                            cl_ld_slot <= 2'd2;
                            sub_step   <= 6'd0;
                        end else if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1;
                            state   <= ST_TRI_SETUP;
                        end else if (poly_flip_pass) begin
                            poly_flip_pass <= 1'b0;
                            sub_step       <= 6'd0;
                            state          <= ST_TX_FACE_NORM;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end else if (!tri_valid) begin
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
                        tri_out.tex_x          <= {poly_hdr[4][4:0], poly_hdr[5][7], 5'b00000};
                        tri_out.tex_y          <= {poly_hdr[5][4:0], 5'b00000};
                        tri_out.tex_w_code     <= twc;
                        tri_out.tex_h_code     <= thc;
                        tri_out.tex_page       <= poly_hdr[4][6];
                        tri_out.wrap_u         <= poly_hdr[2][1] ? 2'd2 : (smu ? 2'd0 : 2'd1);
                        tri_out.wrap_v         <= poly_hdr[2][0] ? 2'd2 : (smv ? 2'd0 : 2'd1);
                        tri_out.shininess      <= poly_hdr[6][6:5];
                        tri_out.spec_val       <= poly_hdr[0][31:26];
                        tri_out.fog_mod        <= poly_hdr[6][15:11];
                        tri_out.col_r          <= poly_r;
                        tri_out.col_g          <= poly_g;
                        tri_out.col_b          <= poly_b;
                        tri_out.col_a          <= poly_alpha_f;
                        tri_out.orig_col_a     <= poly_orig_a;
                        tri_out.flat_spec_rz   <= flat_spec_rz;
                        tri_out.proj_3_2       <= R3D_NEAR_PLANE;
                        tri_valid              <= 1'b1;
                        dbg_tris_out           <= dbg_tris_out + 32'd1;
                    end else if (tri_ready) begin
                        tri_valid <= 1'b0;
                        if (cl_emitted + 4'd3 < cl_nin) begin
                            tri_out.v1 <= tri_out.v2;
                            cl_emitted <= cl_emitted + 4'd1;
                            cl_ld_slot <= 2'd2;
                            sub_step   <= 6'd0;
                        end else if (poly_nverts == 3'd4 && tri_idx == 2'd0) begin
                            tri_idx <= 2'd1;
                            state   <= ST_TRI_SETUP;
                        end else if (poly_flip_pass) begin
                            poly_flip_pass <= 1'b0;
                            sub_step       <= 6'd0;
                            state          <= ST_TX_FACE_NORM;
                        end else begin
                            state <= ST_POLY_NEXT;
                        end
                    end
                end

                ST_POLY_NEXT: begin
                    if (poly_hdr[1][2]) begin
                        state <= ST_TRAV_POP;
                    end else begin
                        logic [23:0] npos;
                        npos = poly_pos + 24'd7 + {19'd0, (poly_nverts - poly_nshared), 2'b00};
                        poly_pos <= npos;
                        step     <= 6'd0;
                        if (npos + 24'd7 > model_max_words) state <= ST_TRAV_POP;
                        else begin
                            logic [23:0] naddr;
                            naddr = model_addr + npos;
                            call_mem(model_is_vrom ? 2'd3 : 2'd2, naddr[22:0], ST_POLY_HDR_RD);
                        end
                    end
                end

                ST_DONE: begin
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Helper: 1 / (32 << code) as exact IEEE-754 FP32 (code in 0..5 -> 1/32..1/1024)
    function automatic logic [31:0] f32_inv_pow2_32(input logic [2:0] code);
        case (code)
            3'd0:    f32_inv_pow2_32 = 32'h3d00_0000; // 1/32
            3'd1:    f32_inv_pow2_32 = 32'h3c80_0000; // 1/64
            3'd2:    f32_inv_pow2_32 = 32'h3c00_0000; // 1/128
            3'd3:    f32_inv_pow2_32 = 32'h3b80_0000; // 1/256
            3'd4:    f32_inv_pow2_32 = 32'h3b00_0000; // 1/512
            default: f32_inv_pow2_32 = 32'h3a80_0000; // 1/1024
        endcase
    endfunction

    // Helper: exact power-of-2 scale (x * 2^-sh) with FTZ underflow
    function automatic logic [31:0] f32_exp_sub(input logic [31:0] x, input logic [4:0] sh);
        if (x[30:23] <= {3'd0, sh}) f32_exp_sub = {x[31], 31'd0};
        else                        f32_exp_sub = {x[31], x[30:23] - {3'd0, sh}, x[22:0]};
    endfunction

endmodule
