// SPDX-License-Identifier: GPL-3.0-or-later
// 16 KiB, 4-way set-associative VIPT data cache for PowerPC 603e.
//   - 128 sets x 4 ways x 32-byte lines (4 x 64-bit beats per line)
//   - Index from effective address [11:5]; physical tag [31:12]
//   - 3-bit binary-tree PLRU replacement in M20K (ppc603e_sdpram)
//   - Valid and dirty bits in FFs for single-cycle flash invalidation (HID0[DCFI])
//   - Write-back / write-allocate (W=0, I=0), write-through (W=1, no WA),
//     uncached bypass (I=1 or CI_* window or DLOCK miss).
//   - Supports dcbf (1), dcbst (2), dcbi (3), dcbz (4).
//   - Combinational bypass in ST_IDLE when DCE=0 (or I=1) for normal accesses.

module ppc603e_dcache (
    input  logic        clk,
    input  logic        rst,

    // Control
    input  logic        dce,
    input  logic        dlock,
    input  logic        flash_inv,
    input  logic        ci_en,
    input  logic [31:0] ci_base,
    input  logic [31:0] ci_mask,

    // LSU interface (held stable while cpu_req=1)
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic [2:0]  cpu_cmo,    // 0=normal, 1=dcbf, 2=dcbst, 3=dcbi, 4=dcbz
    input  logic [31:3] cpu_vaddr,
    input  logic [31:3] cpu_paddr,
    input  logic [7:0]  cpu_be,
    input  logic [63:0] cpu_wdata,
    input  logic [3:0]  cpu_wimg,
    output logic        cpu_ack,
    output logic [63:0] cpu_rdata,

    // External 64-bit big-endian data bus
    output logic        mem_req,
    output logic        mem_we,
    output logic [31:3] mem_addr,
    output logic [7:0]  mem_be,
    output logic [63:0] mem_wdata,
    input  logic        mem_ack,
    input  logic [63:0] mem_rdata,

    // Optional performance stat pulses
    output logic        stat_hit,
    output logic        stat_miss
);

    localparam logic [2:0] CMO_NONE  = 3'd0;
    localparam logic [2:0] CMO_DCBF  = 3'd1;
    localparam logic [2:0] CMO_DCBST = 3'd2;
    localparam logic [2:0] CMO_DCBI  = 3'd3;
    localparam logic [2:0] CMO_DCBZ  = 3'd4;

    typedef enum logic [3:0] {
        ST_IDLE      = 4'd0,
        ST_TAG       = 4'd1,
        ST_WB_RD     = 4'd2,
        ST_WB_WR     = 4'd3,
        ST_FILL      = 4'd4,
        ST_DCBZ_FILL = 4'd5,
        ST_BYPASS    = 4'd6,
        ST_RESP      = 4'd7
    } state_t;

    state_t      state, wb_after;
    logic        req_we, req_w_bit;
    logic [2:0]  req_cmo;
    logic [6:0]  req_set;
    logic [1:0]  req_beat;
    logic [19:0] req_ptag;
    logic [7:0]  req_be;
    logic [63:0] req_wdata;
    logic [1:0]  fill_way, wb_way;
    logic [1:0]  fill_beat, wb_beat;
    logic [19:0] wb_tag;
    logic        wb_inv;
    logic [63:0] resp_data;
    logic        op_aborted;

    logic [3:0]  valid [0:127];
    logic [3:0]  dirty [0:127];

    // Tag, data, and PLRU block RAMs
    logic [6:0]  tag_raddr, plru_raddr;
    logic [8:0]  data_raddr;
    logic        ram_re;
    logic [19:0] tag_q  [0:3];
    logic [63:0] data_q [0:3];
    logic [2:0]  plru_q;

    logic [3:0]  tag_we, data_we;
    logic [8:0]  data_waddr;
    logic [63:0] data_wdata;
    logic        plru_we;
    logic [2:0]  plru_wdata;

    genvar w;
    generate
        for (w = 0; w < 4; w = w + 1) begin : g_way
            ppc603e_sdpram #(.WIDTH(20), .DEPTH(128)) u_tag (
                .clk   (clk),
                .we    (tag_we[w]),
                .waddr (req_set),
                .wdata (req_ptag),
                .re    (ram_re),
                .raddr (tag_raddr),
                .rdata (tag_q[w])
            );

            ppc603e_sdpram #(.WIDTH(64), .DEPTH(512)) u_data (
                .clk   (clk),
                .we    (data_we[w]),
                .waddr (data_waddr),
                .wdata (data_wdata),
                .re    (ram_re),
                .raddr (data_raddr),
                .rdata (data_q[w])
            );
        end
    endgenerate

    ppc603e_sdpram #(.WIDTH(3), .DEPTH(128)) u_plru (
        .clk   (clk),
        .we    (plru_we),
        .waddr (req_set),
        .wdata (plru_wdata),
        .re    (ram_re),
        .raddr (plru_raddr),
        .rdata (plru_q)
    );

    // Helpers
    function automatic logic [1:0] pick_victim(input logic [3:0] v, input logic [2:0] p);
        if (!v[0])      pick_victim = 2'd0;
        else if (!v[1]) pick_victim = 2'd1;
        else if (!v[2]) pick_victim = 2'd2;
        else if (!v[3]) pick_victim = 2'd3;
        else if (!p[2]) pick_victim = p[1] ? 2'd1 : 2'd0;
        else            pick_victim = p[0] ? 2'd3 : 2'd2;
    endfunction

    function automatic logic [2:0] next_plru(input logic [2:0] p, input logic [1:0] way);
        next_plru = p;
        unique case (way)
            2'd0: begin next_plru[2] = 1'b1; next_plru[1] = 1'b1; end
            2'd1: begin next_plru[2] = 1'b1; next_plru[1] = 1'b0; end
            2'd2: begin next_plru[2] = 1'b0; next_plru[0] = 1'b1; end
            2'd3: begin next_plru[2] = 1'b0; next_plru[0] = 1'b0; end
        endcase
    endfunction

    function automatic logic [63:0] merge_be(
        input logic [63:0] old_d,
        input logic [63:0] new_d,
        input logic [7:0]  be
    );
        for (int i = 0; i < 8; i++)
            merge_be[63 - 8*i -: 8] = be[7 - i] ? new_d[63 - 8*i -: 8] : old_d[63 - 8*i -: 8];
    endfunction

    logic cpu_ci_hit, cpu_i_eff;
    assign cpu_ci_hit = ci_en && (({cpu_paddr, 3'b000} & ci_mask) == (ci_base & ci_mask));
    assign cpu_i_eff  = cpu_wimg[2] || cpu_ci_hit;

    logic bypass_now;
    assign bypass_now = (state == ST_IDLE) && (cpu_cmo == CMO_NONE) && (!dce || cpu_i_eff);

    // Hit detection (valid in ST_TAG)
    logic [3:0] hit_vec;
    logic       any_hit;
    logic [1:0] hit_way, victim_way;
    always_comb begin
        for (int i = 0; i < 4; i++)
            hit_vec[i] = valid[req_set][i] && (tag_q[i] == req_ptag);
        any_hit    = |hit_vec;
        hit_way    = hit_vec[0] ? 2'd0 :
                     hit_vec[1] ? 2'd1 :
                     hit_vec[2] ? 2'd2 : 2'd3;
        victim_way = pick_victim(valid[req_set], plru_q);
    end

    // Combinational RAM / external bus control
    always_comb begin
        ram_re     = 1'b0;
        tag_raddr  = cpu_vaddr[11:5];
        data_raddr = cpu_vaddr[11:3];
        plru_raddr = cpu_vaddr[11:5];
        tag_we     = 4'd0;
        data_we    = 4'd0;
        data_waddr = {req_set, fill_beat};
        data_wdata = mem_rdata;
        plru_we    = 1'b0;
        plru_wdata = 3'd0;

        mem_req    = 1'b0;
        mem_we     = 1'b0;
        mem_addr   = cpu_paddr;
        mem_be     = cpu_be;
        cpu_ack    = 1'b0;

        unique case (state)
            ST_IDLE: begin
                if (bypass_now) begin
                    mem_req   = cpu_req;
                    mem_we    = cpu_we;
                    mem_addr  = cpu_paddr;
                    mem_be    = cpu_be;
                    cpu_ack   = mem_ack;
                end else if (cpu_req) begin
                    ram_re     = 1'b1;
                    tag_raddr  = cpu_vaddr[11:5];
                    data_raddr = cpu_vaddr[11:3];
                    plru_raddr = cpu_vaddr[11:5];
                end
            end

            ST_TAG: begin
                if (req_cmo == CMO_NONE && any_hit && !op_aborted && !flash_inv) begin
                    plru_we    = 1'b1;
                    plru_wdata = next_plru(plru_q, hit_way);
                    if (req_we) begin
                        data_we[hit_way] = 1'b1;
                        data_waddr       = {req_set, req_beat};
                        data_wdata       = merge_be(data_q[hit_way], req_wdata, req_be);
                    end
                end
            end

            ST_WB_RD: begin
                ram_re     = 1'b1;
                data_raddr = {req_set, wb_beat};
                plru_raddr = req_set;
            end

            ST_WB_WR: begin
                mem_req   = 1'b1;
                mem_we    = 1'b1;
                mem_addr  = {wb_tag, req_set, wb_beat};
                mem_be    = 8'hFF;
            end

            ST_FILL: begin
                mem_req  = 1'b1;
                mem_we   = 1'b0;
                mem_addr = {req_ptag, req_set, fill_beat};
                mem_be   = 8'hFF;
                if (mem_ack && !op_aborted && !flash_inv) begin
                    data_we[fill_way] = 1'b1;
                    data_waddr        = {req_set, fill_beat};
                    data_wdata        = (req_we && fill_beat == req_beat)
                                      ? merge_be(mem_rdata, req_wdata, req_be)
                                      : mem_rdata;
                    if (fill_beat == 2'd3) begin
                        tag_we[fill_way] = 1'b1;
                        plru_we          = 1'b1;
                        plru_wdata       = next_plru(plru_q, fill_way);
                    end
                end
            end

            ST_DCBZ_FILL: begin
                if (!op_aborted && !flash_inv) begin
                    data_we[fill_way] = 1'b1;
                    data_waddr        = {req_set, fill_beat};
                    data_wdata        = 64'd0;
                    if (fill_beat == 2'd3) begin
                        tag_we[fill_way] = 1'b1;
                        plru_we          = 1'b1;
                        plru_wdata       = next_plru(plru_q, fill_way);
                    end
                end
            end

            ST_BYPASS: begin
                mem_req   = 1'b1;
                mem_we    = req_we;
                mem_addr  = {req_ptag, req_set, req_beat};
                mem_be    = req_be;
            end

            ST_RESP: begin
                cpu_ack   = 1'b1;
            end

            default: ;
        endcase
    end

    // Separate continuous assigns avoid false UNOPTFLAT loop through LSU's shared rotator.
    assign mem_wdata = (state == ST_WB_WR) ? data_q[wb_way] :
                       (state == ST_BYPASS) ? req_wdata :
                       cpu_wdata;
    assign cpu_rdata = (state == ST_IDLE && bypass_now) ? mem_rdata : resp_data;

    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            wb_after   <= ST_RESP;
            req_we     <= 1'b0;
            req_w_bit  <= 1'b0;
            req_cmo    <= CMO_NONE;
            req_set    <= 7'd0;
            req_beat   <= 2'd0;
            req_ptag   <= 20'd0;
            req_be     <= 8'd0;
            req_wdata  <= 64'd0;
            fill_way   <= 2'd0;
            fill_beat  <= 2'd0;
            wb_way     <= 2'd0;
            wb_beat    <= 2'd0;
            wb_tag     <= 20'd0;
            wb_inv     <= 1'b0;
            resp_data  <= 64'd0;
            op_aborted <= 1'b0;
            stat_hit   <= 1'b0;
            stat_miss  <= 1'b0;
            for (int s = 0; s < 128; s++) begin
                valid[s] <= 4'd0;
                dirty[s] <= 4'd0;
            end
        end else begin
            stat_hit  <= 1'b0;
            stat_miss <= 1'b0;

            if (flash_inv) begin
                for (int s = 0; s < 128; s++) begin
                    valid[s] <= 4'd0;
                    dirty[s] <= 4'd0;
                end
                if (state != ST_IDLE && state != ST_RESP)
                    op_aborted <= 1'b1;
            end

            unique case (state)
                ST_IDLE: begin
                    op_aborted <= 1'b0;
                    if (!bypass_now && cpu_req) begin
                        req_we    <= cpu_we;
                        req_w_bit <= cpu_wimg[3];
                        req_cmo   <= cpu_cmo;
                        req_set   <= cpu_vaddr[11:5];
                        req_beat  <= cpu_vaddr[4:3];
                        req_ptag  <= cpu_paddr[31:12];
                        req_be    <= cpu_be;
                        req_wdata <= cpu_wdata;
                        state     <= ST_TAG;
                    end
                end

                ST_TAG: begin
                    if (op_aborted || flash_inv) begin
                        state <= (req_cmo == CMO_NONE) ? ST_BYPASS : ST_RESP;
                    end else begin
                        unique case (req_cmo)
                            CMO_DCBF: begin
                                if (any_hit && dirty[req_set][hit_way]) begin
                                    wb_way   <= hit_way;
                                    wb_tag   <= req_ptag;
                                    wb_beat  <= 2'd0;
                                    wb_inv   <= 1'b1;
                                    wb_after <= ST_RESP;
                                    state    <= ST_WB_RD;
                                end else begin
                                    if (any_hit) begin
                                        valid[req_set][hit_way] <= 1'b0;
                                        dirty[req_set][hit_way] <= 1'b0;
                                    end
                                    state <= ST_RESP;
                                end
                            end

                            CMO_DCBST: begin
                                if (any_hit && dirty[req_set][hit_way]) begin
                                    wb_way   <= hit_way;
                                    wb_tag   <= req_ptag;
                                    wb_beat  <= 2'd0;
                                    wb_inv   <= 1'b0;
                                    wb_after <= ST_RESP;
                                    state    <= ST_WB_RD;
                                end else begin
                                    state <= ST_RESP;
                                end
                            end

                            CMO_DCBI: begin
                                if (any_hit) begin
                                    valid[req_set][hit_way] <= 1'b0;
                                    dirty[req_set][hit_way] <= 1'b0;
                                end
                                state <= ST_RESP;
                            end

                            CMO_DCBZ: begin
                                fill_beat <= 2'd0;
                                if (any_hit) begin
                                    stat_hit <= 1'b1;
                                    fill_way <= hit_way;
                                    state    <= ST_DCBZ_FILL;
                                end else begin
                                    stat_miss <= 1'b1;
                                    fill_way  <= victim_way;
                                    if (valid[req_set][victim_way] && dirty[req_set][victim_way]) begin
                                        wb_way   <= victim_way;
                                        wb_tag   <= tag_q[victim_way];
                                        wb_beat  <= 2'd0;
                                        wb_inv   <= 1'b0;
                                        wb_after <= ST_DCBZ_FILL;
                                        state    <= ST_WB_RD;
                                    end else begin
                                        state <= ST_DCBZ_FILL;
                                    end
                                end
                            end

                            default: begin // CMO_NONE
                                if (any_hit) begin
                                    stat_hit <= 1'b1;
                                    if (req_we) begin
                                        if (req_w_bit) begin
                                            state <= ST_BYPASS; // write-through updates line + bus
                                        end else begin
                                            dirty[req_set][hit_way] <= 1'b1;
                                            state <= ST_RESP;
                                        end
                                    end else begin
                                        resp_data <= data_q[hit_way];
                                        state     <= ST_RESP;
                                    end
                                end else begin
                                    stat_miss <= 1'b1;
                                    if (dlock || (req_we && req_w_bit)) begin
                                        state <= ST_BYPASS;
                                    end else begin
                                        fill_way  <= victim_way;
                                        fill_beat <= 2'd0;
                                        if (valid[req_set][victim_way] && dirty[req_set][victim_way]) begin
                                            wb_way   <= victim_way;
                                            wb_tag   <= tag_q[victim_way];
                                            wb_beat  <= 2'd0;
                                            wb_inv   <= 1'b0;
                                            wb_after <= ST_FILL;
                                            state    <= ST_WB_RD;
                                        end else begin
                                            state <= ST_FILL;
                                        end
                                    end
                                end
                            end
                        endcase
                    end
                end

                ST_WB_RD: begin
                    state <= ST_WB_WR;
                end

                ST_WB_WR: begin
                    if (mem_ack) begin
                        if (wb_beat == 2'd3) begin
                            if (!op_aborted && !flash_inv) begin
                                dirty[req_set][wb_way] <= 1'b0;
                                if (wb_inv)
                                    valid[req_set][wb_way] <= 1'b0;
                            end
                            fill_beat <= 2'd0;
                            state     <= wb_after;
                        end else begin
                            wb_beat <= wb_beat + 2'd1;
                            state   <= ST_WB_RD;
                        end
                    end
                end

                ST_FILL: begin
                    if (mem_ack) begin
                        if (!req_we && fill_beat == req_beat)
                            resp_data <= mem_rdata;
                        if (fill_beat == 2'd3) begin
                            if (!op_aborted && !flash_inv) begin
                                valid[req_set][fill_way] <= 1'b1;
                                dirty[req_set][fill_way] <= req_we;
                            end
                            state <= ST_RESP;
                        end else begin
                            fill_beat <= fill_beat + 2'd1;
                        end
                    end
                end

                ST_DCBZ_FILL: begin
                    if (fill_beat == 2'd3) begin
                        if (!op_aborted && !flash_inv) begin
                            valid[req_set][fill_way] <= 1'b1;
                            dirty[req_set][fill_way] <= 1'b1;
                        end
                        state <= ST_RESP;
                    end else begin
                        fill_beat <= fill_beat + 2'd1;
                    end
                end

                ST_BYPASS: begin
                    if (mem_ack) begin
                        resp_data <= mem_rdata;
                        state     <= ST_RESP;
                    end
                end

                ST_RESP: begin
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
