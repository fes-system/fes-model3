// SPDX-License-Identifier: GPL-3.0-or-later
// 16 KiB, 4-way set-associative VIPT data cache for PowerPC 603e.
//   - 128 sets x 4 ways x 32-byte lines (4 x 64-bit beats per line)
//   - Index from effective address [11:5]; physical tag [31:12]
//   - {valid[3:0], dirty[3:0], plru[2:0]} metadata stored in a 128x11 MLAB array
//     and cleared by a 128-cycle background loop on reset/DCFI
//   - Write-back / write-allocate (W=0, I=0), write-through (W=1, no WA),
//     uncached bypass (I=1 or CI_* window or DLOCK miss).
//   - Supports dcbf (1), dcbst (2), dcbi (3), dcbz (4).
//   - Combinational bypass in ST_IDLE when DCE=0 (or I=1) for normal accesses.

module ppc603e_dcache #(
    parameter bit COHERENT_WT = 1'b0
) (
    input  logic        clk,
    input  logic        rst,

    // Control
    input  logic        dce,
    input  logic        dlock,
    input  logic        flash_inv,
    input  logic        ci_en,
    input  logic [31:0] ci_base,
    input  logic [31:0] ci_mask,
    input  logic        snoop_inv_en,
    input  logic [6:0]  snoop_inv_set,

    // LSU interface (held stable while cpu_req=1)
    input  logic        post_ok,
    output logic        store_pending,
    input  logic        probe,
    input  logic [11:3] probe_index,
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
    output logic        mem_fill, // 32-byte line, wrapping within the line
    output logic        mem_we,
    output logic [31:3] mem_addr,
    output logic [7:0]  mem_be,
    output logic [63:0] mem_wdata,
    input  logic        mem_ack,
    input  logic [63:0] mem_rdata,

    // Optional performance stat pulses
    output logic        stat_hit,
    output logic [3:0]  port_class,
    output logic        stat_miss
);

    localparam logic [2:0] CMO_NONE  = 3'd0;
    localparam logic [2:0] CMO_DCBF  = 3'd1;
    localparam logic [2:0] CMO_DCBST = 3'd2;
    localparam logic [2:0] CMO_DCBI  = 3'd3;
    localparam logic [2:0] CMO_DCBZ  = 3'd4;

    typedef enum logic [2:0] {
        ST_IDLE      = 3'd0,
        ST_TAG       = 3'd1,
        ST_WB_RD     = 3'd2,
        ST_WB_WR     = 3'd3,
        ST_FILL      = 3'd4,
        ST_DCBZ_FILL = 3'd5,
        ST_BYPASS    = 3'd6,
        ST_RESP      = 3'd7
    } state_t;

    state_t      state, wb_after;
    assign mem_fill = state == ST_FILL;
    logic        req_we, req_w_bit;
    logic [2:0]  req_cmo;
    logic [6:0]  req_set;
    logic [1:0]  req_beat;
    logic [19:0] req_ptag;
    logic [7:0]  req_be;
    logic [63:0] req_wdata;
    logic [1:0]  fill_way, wb_way;
    logic [1:0]  fill_beat, wb_beat;
    // The coherent read stream starts with the requested beat. The
    // conventional write-back path still starts at the line boundary.
    wire fill_last = fill_beat == (COHERENT_WT ? req_beat - 2'd1 : 2'd3);
    logic [19:0] wb_tag;
    logic        wb_inv;
    logic [63:0] resp_data;
    logic        op_aborted;

    // 128-cycle background clear state for reset and HID0[DCFI]
    logic         inv_active;
    logic [6:0]   inv_idx;
    logic [127:0] snoop_pend;
    // A DMA invalidation dirties the validity of just one set.
    // Invalidate it on its next access, avoiding an encoder and stalls
    // on unrelated sets. An arriving snoop wins a same-set collision.
    wire [6:0] snoop_pick = cpu_vaddr[11:5];
    wire snoop_conflict = COHERENT_WT && snoop_inv_en && snoop_inv_set == snoop_pick;
    wire snoop_due = COHERENT_WT && cpu_req && (snoop_pend[snoop_pick] || snoop_conflict);
    logic probed;

    // Tag, data, and metadata ({valid[3:0], dirty[3:0], plru[2:0]}) RAMs
    logic [6:0]  tag_raddr, meta_raddr, meta_waddr;
    logic [8:0]  data_raddr;
    logic        ram_re, meta_re, meta_we;
    logic [19:0] tag_q  [0:3];
    logic [63:0] data_q [0:3];
    logic [10:0] meta_q, meta_wdata;

    logic [3:0]  tag_we, data_we;
    logic        hold_written;
    logic [8:0]  data_waddr;
    logic [63:0] data_wdata;

    genvar w;
    generate
        for (w = 0; w < 4; w = w + 1) begin : g_way
            // Keep the 128x20 way tags in local MLAB arrays next to the tag
            // comparators (tag_we in ST_FILL/ST_DCBZ_FILL and ram_re are disjoint).
            (* ramstyle = "MLAB" *) logic [19:0] tag_mem [0:127];
            always_ff @(posedge clk) begin
                if (tag_we[w]) tag_mem[req_set] <= req_ptag;
                if (ram_re)    tag_q[w] <= tag_mem[tag_raddr];
            end

            ppc603e_sdpram #(.WIDTH(64), .DEPTH(512)) u_data (
                .clk   (clk),
                .we    (data_we[w]),
                .waddr (data_waddr),
                .wdata (data_wdata),
                .re    (ram_re && !(hold_written && data_we[w])),
                .raddr (data_raddr),
                .rdata (data_q[w])
            );
        end
    endgenerate

    // The validity bits gate both the returning load and instruction
    // issue. Keep the 128-entry metadata close to the tag comparators.
    // Same-set updates use the existing bypass and suppress the read.
    (* ramstyle = "MLAB" *) logic [10:0] meta [0:127];
    always_ff @(posedge clk) begin
        if (meta_we) meta[meta_waddr] <= meta_wdata;
        if (meta_re) meta_q <= meta[meta_raddr];
    end

    logic [3:0] valid_q, dirty_q;
    logic [2:0] plru_q;
    assign valid_q = meta_q[10:7];
    // With forced write-through, neither stores nor dcbz dirty a
    // line. Do not infer the write-back datapath from RAM don't-cares.
    assign dirty_q = COHERENT_WT ? 4'd0 : meta_q[6:3];
    logic [2:0] latest_plru;
    logic retain_meta;
    assign plru_q  = retain_meta ? latest_plru : meta_q[2:0];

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
    assign bypass_now = (state == ST_IDLE) && !snoop_due && (cpu_cmo == CMO_NONE) && (!dce || cpu_i_eff);

    // A virtual probe cannot issue a transaction. Authorize a hit
    // only on the following cycle with the real translated request.
    // After a posted store, the following load can probe while the
    // store updates its way. Never read the beat being modified.
    // On a shared set the metadata read is suppressed below.
    logic [11:3] probe_q;
    wire probe_slot = state == ST_IDLE ||
                      (state == ST_TAG && store_pending && probe_index != {req_set, req_beat});

    wire [19:0] lookup_ptag = state == ST_IDLE ? cpu_paddr[31:12] : req_ptag;
    // Hit detection (valid in ST_TAG or on the probed load)
    logic [3:0] hit_vec;
    logic       any_hit;
    logic [1:0] hit_way, victim_way;
    always_comb begin
        for (int i = 0; i < 4; i++)
            hit_vec[i] = valid_q[i] && (tag_q[i] == lookup_ptag);
        any_hit    = |hit_vec;
        hit_way    = hit_vec[0] ? 2'd0 :
                     hit_vec[1] ? 2'd1 :
                     hit_vec[2] ? 2'd2 : 2'd3;
        victim_way = pick_victim(valid_q, plru_q);
    end

    // Precomputed updated metadata vectors
    logic [3:0] v_inv_hit, d_inv_hit, d_set_hit, v_wb_next, d_wb_next, v_fill_next, d_fill_next;
    always_comb begin
        v_inv_hit            = valid_q;
        v_inv_hit[hit_way]   = 1'b0;
        d_inv_hit            = dirty_q;
        d_inv_hit[hit_way]   = 1'b0;
        d_set_hit            = dirty_q;
        d_set_hit[hit_way]   = 1'b1;
        v_wb_next            = valid_q;
        if (wb_inv) v_wb_next[wb_way] = 1'b0;
        d_wb_next            = dirty_q;
        d_wb_next[wb_way]    = 1'b0;
        v_fill_next          = valid_q;
        v_fill_next[fill_way] = 1'b1;
        d_fill_next          = dirty_q;
        d_fill_next[fill_way] = (state == ST_DCBZ_FILL) ? !req_w_bit : (req_we && !req_w_bit);
    end

    // Combinational RAM / external bus control
    // The request registers keep the newest posted store. Once its
    // tag update has completed, a second store can take those registers
    // while the first one waits on the external port. Keep the oldest
    // payload unchanged until its own acknowledgement. Read hits may
    // still use the cache. Misses, bypasses and CMOs wait for both.
    logic older;
    logic [31:3] older_addr;
    logic [7:0] older_be;
    logic [63:0] older_data;
    wire wt_issue = state == ST_TAG && !op_aborted && !flash_inv &&
                    req_cmo == CMO_NONE && req_we && req_w_bit;

    wire post = COHERENT_WT && post_ok && cpu_we && cpu_cmo == CMO_NONE;
    wire load_probe = probed && !cpu_we && (cpu_cmo == CMO_NONE) &&
                      cpu_vaddr[11:3] == probe_q;
    wire probe_hit = load_probe && any_hit;
    // A hit leaves the RAM read port free for the next load.
    // On the same set only PLRU changes. Keep the old valid/dirty
    // bits and forward the new PLRU instead of colliding with its write.
    wire on_hit = state == ST_IDLE && !snoop_due && !bypass_now && cpu_req && probe_hit;
    wire tag_hit = state == ST_TAG && !req_we && req_cmo == CMO_NONE &&
                   !op_aborted && any_hit;
    wire take_probe = ((probe_slot && !cpu_req) || on_hit || tag_hit || state == ST_RESP) &&
                      probe && !inv_active && !flash_inv;
    wire same_set = (on_hit && probe_index[11:5] == probe_q[11:5]) ||
                    ((tag_hit || (state == ST_TAG && store_pending)) && probe_index[11:5] == req_set);
    wire final_ack = mem_ack && !older;
    wire may_replace = !store_pending || final_ack || (post && (!older || mem_ack));

    // The tag of a posted store is independent of the next store's
    // request. Look ahead on this edge too when both ports are free.
    // Forward a consecutive update to the same word. Hold the
    // output of the way being written, but refresh all other ways
    // even for the same index (for example A, alias B, then A).
    wire same_word = cpu_vaddr[11:3] == {req_set, req_beat};
    logic bypass_write;
    logic [1:0] prior_way;
    logic [63:0] prior_word;
    wire following_post = state == ST_TAG && store_pending && cpu_req && post &&
                          !op_aborted && !flash_inv && !snoop_due && !cpu_i_eff && dce &&
                          (!older || mem_ack);
    // If a successor load launched on the previous store's acceptance
    // cycle its speculative lookup lost the read port. Retry it while
    // updating the store, using the same collision bypass as a post.
    wire following_load = state == ST_TAG && store_pending && cpu_req && !cpu_we &&
                          cpu_cmo == CMO_NONE && !snoop_due && !op_aborted &&
                          !flash_inv && !cpu_i_eff && dce;
    wire ahead = following_post || following_load;
    wire post_same = ahead && any_hit && cpu_vaddr[11:5] == req_set;
    always_ff @(posedge clk) begin
        bypass_write <= !rst && post_same && same_word;
        prior_word <= data_wdata;
        prior_way <= hit_way;
        retain_meta <= !rst && ((take_probe && same_set) || post_same);
        latest_plru <= meta_wdata[2:0];
    end

    logic normal_ram_re, normal_meta_re, non_hit_ack;
    logic [6:0] normal_tag_raddr, normal_meta_raddr;
    logic [8:0] normal_data_raddr;
    always_comb begin
        normal_ram_re     = 1'b0;
        normal_meta_re    = 1'b0;
        normal_tag_raddr  = cpu_vaddr[11:5];
        normal_data_raddr = cpu_vaddr[11:3];
        normal_meta_raddr = cpu_vaddr[11:5];
        tag_we     = 4'd0;
        data_we    = 4'd0;
        data_waddr = {req_set, fill_beat};
        data_wdata = mem_rdata;
        meta_we    = 1'b0;
        meta_waddr = req_set;
        meta_wdata = meta_q;

        mem_req     = 1'b0;
        mem_we      = 1'b0;
        mem_addr    = cpu_paddr;
        mem_be      = cpu_be;
        non_hit_ack = 1'b0;

        unique case (state)
            ST_IDLE: begin
                if (inv_active) begin
                    meta_we    = 1'b1;
                    meta_waddr = inv_idx;
                    meta_wdata = 11'd0;
                end else if (!flash_inv && snoop_due) begin
                    meta_we    = 1'b1;
                    meta_waddr = snoop_pick;
                    meta_wdata = 11'd0;
                end else if (!flash_inv && !bypass_now && cpu_req && probe_hit) begin
                    meta_we = 1'b1;
                    meta_waddr = probe_q[11:5];
                    meta_wdata = {valid_q, dirty_q, next_plru(plru_q, hit_way)};
                end else if (!flash_inv && !bypass_now && cpu_req && may_replace) begin
                    non_hit_ack       = post;
                    normal_ram_re     = 1'b1;
                    normal_meta_re    = 1'b1;
                    normal_tag_raddr  = cpu_vaddr[11:5];
                    normal_data_raddr = cpu_vaddr[11:3];
                    normal_meta_raddr = cpu_vaddr[11:5];
                end
                if (store_pending) begin
                    mem_req  = 1'b1;
                    mem_we   = 1'b1;
                    mem_addr = {req_ptag, req_set, req_beat};
                    mem_be   = req_be;
                end else if (bypass_now) begin
                    mem_req     = cpu_req;
                    mem_we      = cpu_we;
                    mem_addr    = cpu_paddr;
                    mem_be      = cpu_be;
                    non_hit_ack = mem_ack;
                end
            end

            ST_TAG: begin
                // A write-through store goes to memory on both a hit
                // and a miss. Launch in parallel with the tag check.
                if (wt_issue) begin
                    mem_req     = 1'b1;
                    mem_we      = 1'b1;
                    mem_addr    = {req_ptag, req_set, req_beat};
                    mem_be      = req_be;
                    non_hit_ack = !ahead && mem_ack && !store_pending;
                end
                if (!op_aborted && !flash_inv) begin
                    if (req_cmo == CMO_NONE && any_hit) begin
                        meta_we    = 1'b1;
                        meta_wdata = {valid_q, (req_we && !req_w_bit) ? d_set_hit : dirty_q, next_plru(plru_q, hit_way)};
                        if (req_we) begin
                            data_we[hit_way] = 1'b1;
                            data_waddr       = {req_set, req_beat};
                            data_wdata       = merge_be(bypass_write && hit_way == prior_way ?
                                                        prior_word : data_q[hit_way], req_wdata, req_be);
                        end
                    end else if ((req_cmo == CMO_DCBF && any_hit && !dirty_q[hit_way]) ||
                                 (req_cmo == CMO_DCBI && any_hit)) begin
                        meta_we    = 1'b1;
                        meta_wdata = {v_inv_hit, d_inv_hit, plru_q};
                    end
                end
                if (ahead) begin
                    non_hit_ack    = following_post;
                    normal_ram_re  = 1'b1;
                    normal_meta_re = !post_same;
                end
            end

            ST_WB_RD: if (!COHERENT_WT) begin
                normal_ram_re     = 1'b1;
                normal_data_raddr = {req_set, wb_beat};
            end

            ST_WB_WR: if (!COHERENT_WT) begin
                mem_req  = 1'b1;
                mem_we   = 1'b1;
                mem_addr = {wb_tag, req_set, wb_beat};
                mem_be   = 8'hFF;
                if (mem_ack && wb_beat == 2'd3 && wb_after == ST_RESP && !op_aborted && !flash_inv) begin
                    meta_we    = 1'b1;
                    meta_wdata = {v_wb_next, d_wb_next, plru_q};
                end
            end

            ST_FILL: begin
                mem_req  = 1'b1;
                mem_we   = 1'b0;
                mem_addr = {req_ptag, req_set, fill_beat};
                mem_be   = 8'hFF;
                // Forced write-through never allocates a store miss.
                // The first beat belongs to the demand load. A later
                // load may consume its own beat as it arrives, provided
                // the translation matches and no invalidation intervenes.
                if (COHERENT_WT) non_hit_ack = mem_ack && (fill_beat == req_beat ||
                    (cpu_req && !cpu_we && cpu_cmo == CMO_NONE && dce && !cpu_i_eff &&
                     !op_aborted && !flash_inv && !snoop_due && cpu_paddr == mem_addr));
                if (mem_ack && !op_aborted && !flash_inv) begin
                    data_we[fill_way] = 1'b1;
                    data_waddr        = {req_set, fill_beat};
                    data_wdata        = (!COHERENT_WT && req_we && fill_beat == req_beat)
                                      ? merge_be(mem_rdata, req_wdata, req_be)
                                      : mem_rdata;
                    if (fill_last) begin
                        tag_we[fill_way] = 1'b1;
                        meta_we          = 1'b1;
                        meta_wdata       = {v_fill_next, d_fill_next, next_plru(plru_q, fill_way)};
                    end
                end
            end

            ST_DCBZ_FILL: begin
                if (req_w_bit) begin
                    mem_req  = 1'b1;
                    mem_we   = 1'b1;
                    mem_addr = {req_ptag, req_set, fill_beat};
                    mem_be   = 8'hFF;
                    if (mem_ack && !op_aborted && !flash_inv) begin
                        data_we[fill_way] = 1'b1;
                        data_waddr        = {req_set, fill_beat};
                        data_wdata        = 64'd0;
                        if (fill_beat == 2'd3) begin
                            tag_we[fill_way] = 1'b1;
                            meta_we          = 1'b1;
                            meta_wdata       = {v_fill_next, d_fill_next, next_plru(plru_q, fill_way)};
                        end
                    end
                end else if (!op_aborted && !flash_inv) begin
                    data_we[fill_way] = 1'b1;
                    data_waddr        = {req_set, fill_beat};
                    data_wdata        = 64'd0;
                    if (fill_beat == 2'd3) begin
                        tag_we[fill_way] = 1'b1;
                        meta_we          = 1'b1;
                        meta_wdata       = {v_fill_next, d_fill_next, next_plru(plru_q, fill_way)};
                    end
                end
            end

            ST_BYPASS: begin
                non_hit_ack = mem_ack && !store_pending;
                mem_req     = 1'b1;
                mem_we      = req_we;
                mem_addr    = {req_ptag, req_set, req_beat};
                mem_be      = req_be;
            end

            ST_RESP: begin
                non_hit_ack = 1'b1;
            end

            default: ;
        endcase
        if (older) begin
            mem_req  = 1'b1;
            mem_we   = 1'b1;
            mem_addr = older_addr;
            mem_be   = older_be;
        end
    end

    // One-hot external port activity. A posted store can own the
    // port even when the current request is a load or a bypass.
    always_comb begin
        port_class = '0;
        if (mem_req) begin
            if (older || store_pending || wt_issue)
                port_class[3] = 1'b1;
            else if (state == ST_FILL)
                port_class[0] = 1'b1;
            else if (state == ST_BYPASS || bypass_now)
                port_class[2:1] = {mem_we, !mem_we};
        end
    end

    // Factor cpu_ack so hit_vec[3:0] feeds a single final LUT instead of
    // routing through the high-fanout any_hit node.
    wire idle_hit_ack_en = (state == ST_IDLE) && !inv_active && !flash_inv && !snoop_due &&
                           !bypass_now && cpu_req && load_probe;
    wire tag_hit_ack_en  = (state == ST_TAG) && !ahead && !op_aborted && !flash_inv &&
                           (req_cmo == CMO_NONE) && !store_pending &&
                           (!req_we || !req_w_bit || mem_ack);
    wire hit_ack_en = idle_hit_ack_en || tag_hit_ack_en;
    assign cpu_ack = non_hit_ack || (hit_ack_en && (hit_vec[0] | hit_vec[1] | hit_vec[2] | hit_vec[3]));

    assign hold_written = ahead && same_word;
    assign ram_re = take_probe || normal_ram_re;
    assign meta_re = take_probe ? !same_set : normal_meta_re;
    assign tag_raddr = take_probe ? probe_index[11:5] : normal_tag_raddr;
    assign data_raddr = take_probe ? probe_index : normal_data_raddr;
    assign meta_raddr = take_probe ? probe_index[11:5] : normal_meta_raddr;

    // Separate continuous assigns avoid false UNOPTFLAT loop through LSU's shared rotator.
    assign mem_wdata = older ? older_data :
                       (!COHERENT_WT && state == ST_WB_WR) ? data_q[wb_way] :
                       (state == ST_BYPASS || wt_issue || store_pending) ? req_wdata :
                       (state == ST_DCBZ_FILL) ? 64'd0 :
                       cpu_wdata;
    wire read_bus = state == ST_BYPASS || bypass_now || (COHERENT_WT && state == ST_FILL);
    wire use_hit_way = COHERENT_WT || state == ST_TAG || state == ST_IDLE;
    logic [63:0] way_rdata [0:3];
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            way_rdata[i] = (state == ST_IDLE && bypass_write && (2'(i) == prior_way))
                         ? prior_word : data_q[i];
        end
    end
    wire [63:0] hit_rdata = hit_vec[0] ? way_rdata[0] :
                            hit_vec[1] ? way_rdata[1] :
                            hit_vec[2] ? way_rdata[2] : way_rdata[3];
    assign cpu_rdata = read_bus ? mem_rdata : (use_hit_way ? hit_rdata : resp_data);

    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            probed     <= 1'b0;
            store_pending <= 1'b0;
            older      <= 1'b0;
            wb_after   <= ST_RESP;
            req_we     <= 1'b0;
            req_w_bit  <= COHERENT_WT;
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
            inv_active <= 1'b1;
            inv_idx    <= 7'd0;
            snoop_pend <= 128'd0;
            stat_hit   <= 1'b0;
            stat_miss  <= 1'b0;
        end else begin
            probed    <= take_probe || following_load;
            if (take_probe) probe_q <= probe_index;
            else if (following_load) probe_q <= cpu_vaddr[11:3];
            if (mem_ack) older <= 1'b0;
            if (store_pending && final_ack) store_pending <= 1'b0;
            stat_hit  <= 1'b0;
            stat_miss <= 1'b0;

            if (flash_inv) begin
                inv_active <= 1'b1;
                inv_idx    <= 7'd0;
                snoop_pend <= 128'd0;
                if (state != ST_IDLE && state != ST_RESP)
                    op_aborted <= 1'b1;
            end else if (COHERENT_WT && snoop_inv_en) begin
                snoop_pend[snoop_inv_set] <= 1'b1;
                if (state != ST_IDLE && state != ST_RESP && req_set == snoop_inv_set)
                    op_aborted <= 1'b1;
            end

            unique case (state)
                ST_IDLE: begin
                    op_aborted <= 1'b0;
                    if (inv_active && !flash_inv) begin
                        if (inv_idx == 7'd127)
                            inv_active <= 1'b0;
                        else
                            inv_idx <= inv_idx + 7'd1;
                    end else if (!flash_inv && snoop_due) begin
                        if (!(COHERENT_WT && snoop_inv_en && snoop_inv_set == snoop_pick))
                            snoop_pend[snoop_pick] <= 1'b0;
                    end else if (!flash_inv && !bypass_now && cpu_req && probe_hit) begin
                        stat_hit <= 1'b1;
                    end
                end

                ST_TAG: begin
                    if (op_aborted || flash_inv) begin
                        state <= (req_cmo == CMO_NONE) ? ST_BYPASS : ST_RESP;
                    end else begin
                        unique case (req_cmo)
                            CMO_DCBF: begin
                                if (any_hit && dirty_q[hit_way]) begin
                                    wb_way   <= hit_way;
                                    wb_tag   <= req_ptag;
                                    wb_beat  <= 2'd0;
                                    wb_inv   <= 1'b1;
                                    wb_after <= ST_RESP;
                                    state    <= ST_WB_RD;
                                end else begin
                                    state <= ST_RESP;
                                end
                            end

                            CMO_DCBST: begin
                                if (any_hit && dirty_q[hit_way]) begin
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
                                    if (valid_q[victim_way] && dirty_q[victim_way]) begin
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
                                    state <= req_we && req_w_bit && !mem_ack && !store_pending ? ST_BYPASS : ST_IDLE;
                                end else begin
                                    stat_miss <= 1'b1;
                                    if (dlock || (req_we && req_w_bit)) begin
                                        state <= (wt_issue && (mem_ack || store_pending)) ? ST_IDLE : ST_BYPASS;
                                    end else begin
                                        fill_way  <= victim_way;
                                        fill_beat <= COHERENT_WT ? req_beat : 2'd0;
                                        if (valid_q[victim_way] && dirty_q[victim_way]) begin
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

                ST_WB_RD: if (!COHERENT_WT) begin
                    state <= ST_WB_WR;
                end

                ST_WB_WR: if (!COHERENT_WT) begin
                    if (mem_ack) begin
                        if (wb_beat == 2'd3) begin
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
                        if (COHERENT_WT) stat_hit <= cpu_ack && fill_beat != req_beat;
                        if (!COHERENT_WT && !req_we && fill_beat == req_beat)
                            resp_data <= mem_rdata;
                        if (fill_last)
                            state <= COHERENT_WT ? ST_IDLE : ST_RESP;
                        else
                            fill_beat <= fill_beat + 2'd1;
                    end
                end

                ST_DCBZ_FILL: begin
                    if (!req_w_bit || mem_ack) begin
                        if (fill_beat == 2'd3)
                            state <= ST_RESP;
                        else
                            fill_beat <= fill_beat + 2'd1;
                    end
                end

                ST_BYPASS: if (final_ack) state <= ST_IDLE;

                ST_RESP: begin
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
            if (following_post || (state == ST_IDLE && !inv_active && !flash_inv && !snoop_due &&
                    !bypass_now && cpu_req && !probe_hit && may_replace)) begin
                if (store_pending && !final_ack) begin
                    // Also handles replacement on an older ack.
                    older      <= 1'b1;
                    older_addr <= {req_ptag, req_set, req_beat};
                    older_be   <= req_be;
                    older_data <= req_wdata;
                end
                // A snoop may have matched the preceding tag on this
                // edge. snoop_due excluded any match on the new set.
                op_aborted <= 1'b0;
                store_pending <= post;
                req_we    <= cpu_we;
                req_w_bit <= cpu_wimg[3] || COHERENT_WT;
                req_cmo   <= cpu_cmo;
                req_set   <= cpu_vaddr[11:5];
                req_beat  <= cpu_vaddr[4:3];
                req_ptag  <= cpu_paddr[31:12];
                req_be    <= cpu_be;
                req_wdata <= cpu_wdata;
                // The translated load has already read all four tags.
                // With forced write-through, a replacement cannot need
                // write-back. Reuse its victim decision on a probed miss.
                if (COHERENT_WT && state == ST_IDLE && load_probe && !dlock) begin
                    stat_miss <= 1'b1;
                    fill_way  <= victim_way;
                    fill_beat <= cpu_vaddr[4:3];
                    state     <= ST_FILL;
                end else begin
                    state <= ST_TAG;
                end
            end

        end
    end

endmodule
