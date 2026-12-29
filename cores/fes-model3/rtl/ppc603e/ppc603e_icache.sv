// SPDX-License-Identifier: GPL-3.0-or-later
// 16 KiB, 4-way set-associative VIPT instruction cache for PowerPC 603e.
//   - 128 sets x 4 ways x 32-byte lines (8 x 32-bit words per line)
//   - Index from effective address [11:5]; physical tag [31:12]
//   - {valid[3:0], plru[2:0]} metadata packed in one 128x7 M20K (ppc603e_sdpram)
//     cleared by a 128-cycle background loop on reset or HID0[ICFI]
//   - Supports HID0[ICE], HID0[ILOCK], WIMG I-bit, CI_* window, and icbi.
//   - Combinational bypass in ST_IDLE when ICE=0 or I=1 (zero extra cycles).

module ppc603e_icache (
    input  logic        clk,
    input  logic        rst,

    // Control
    input  logic        ice,
    input  logic        ilock,
    input  logic        flash_inv,
    input  logic        ci_en,
    input  logic [31:0] ci_base,
    input  logic [31:0] ci_mask,

    // Core fetch interface (vaddr/paddr held stable while cpu_req=1)
    input  logic        cpu_req,
    input  logic [31:2] cpu_vaddr,
    input  logic [31:2] cpu_paddr,
    input  logic [3:0]  cpu_wimg,
    input  logic [11:2] next_index,    // speculative virtual address, RAM only
    input  logic        discard,       // branch kills the current fetch
    output logic        cpu_ack,
    output logic [31:0] cpu_rdata,
    input  logic [15:0] link_hint,
    output logic [15:0] branch_hint,   // taken, page XOR and word within the page
    output logic [1:0]  confidence,
    input  logic        train,
    input  logic [13:2] train_pc,
    input  logic [1:0]  train_value,

    // icbi invalidate request from LSU
    input  logic        icbi_req,
    input  logic [6:0]  icbi_vidx,
    input  logic [19:0] icbi_ptag,
    output logic        icbi_ack,

    // External 32-bit instruction bus
    output logic        mem_req,
    output logic        mem_fill, // complete 32-byte line in ascending address order
    output logic [31:2] mem_addr,
    input  logic        mem_ack,
    input  logic [31:0] mem_rdata,

    // Optional performance stat pulses
    output logic        stat_hit,
    output logic        stat_miss,
    output logic        victim2, victim8,
    output logic        demand_return
);

    typedef enum logic [2:0] {
        ST_IDLE      = 3'd0,
        ST_TAG       = 3'd1,
        ST_FILL      = 3'd2,
        ST_BYPASS    = 3'd3,
        ST_RESP      = 3'd4,
        ST_ICBI_TAG  = 3'd5,
        ST_ICBI_DONE = 3'd6
    } state_t;

    state_t      state;
    assign mem_fill = state == ST_FILL;

    logic [6:0]  req_set;
    logic [2:0]  req_word;
    logic [19:0] req_ptag;
    logic [1:0]  fill_way;
    logic [2:0]  fill_beat;
    // Only the word that initiated this fill, never a streamed successor.
    assign demand_return = mem_fill && mem_ack && cpu_req && fill_beat == req_word;
    logic [31:0] resp_data;
    logic        op_aborted;

    // 128-cycle background clear state for reset and HID0[ICFI]
    logic        inv_active;
    logic [6:0]  inv_idx;

    // Tag, data, and metadata ({valid[3:0], plru[2:0]}) block RAMs
    logic [6:0]  tag_raddr, meta_raddr, meta_waddr;
    logic [9:0]  data_raddr;
    logic        ram_re, meta_re, meta_we;
    logic [19:0] tag_q  [0:3];
    logic [39:0] data_q [0:3];
    logic [6:0]  meta_q, meta_ram, meta_wdata, meta_bypass;
    logic        use_bypass;
    logic [3:0]  tag_we, data_we;

    // A relative B within a 128 KiB block has seven redundant sign
    // bits in the displacement. A page-local BC has two. Store target
    // bits there and restore the sign extension on every hit, even on
    // a predicted fall-through. 0xff in the low byte denotes verbatim
    // instructions and excludes word 255 of each 1 KiB region.
    // XOR page numbers so a hit through an unrelated virtual alias
    // can still take a page-local branch without a new translation.
    wire [15:0] dest = {1'b0, req_ptag[4:0], req_set, fill_beat} + mem_rdata[17:2];
    wire [10:0] page_word = {1'b0, req_set, fill_beat} + mem_rdata[12:2];
    wire local_b = mem_rdata[31:26] == 6'd18 && !mem_rdata[1] && !dest[15] &&
                   ((&mem_rdata[25:17]) || !(|mem_rdata[25:17]));
    wire local_bc = mem_rdata[31:26] == 6'd16 && !mem_rdata[1] && !page_word[10] &&
                    ((&mem_rdata[15:12]) || !(|mem_rdata[15:12]));
    wire [6:0] block_bits = {dest[14:10] ^ req_ptag[4:0], dest[9:8]};
    wire [39:0] fill_data = dest[7:0] == 8'hff ? {8'hff, mem_rdata} :
        local_b  ? {dest[7:0], mem_rdata[31:25], block_bits, mem_rdata[17:0]} :
        local_bc ? {dest[7:0], mem_rdata[31:15], dest[9:8], mem_rdata[12:0]} :
                   {8'hff, mem_rdata};
    logic [11:2] peek_index;

    // Two-bit counters record disagreement with the static direction
    // (backward taken, forward untaken). A stale or aliased history
    // entry can change only the direction, never the target. During
    // initialization use the static direction. Bypass a concurrent
    // update of the same word so the RAM needs no read/write mode.
    (* ramstyle = "M20K, no_rw_check" *) logic [1:0] directions [0:4095];
    logic [12:0] clear_ptr;
    logic [1:0] dir_q, bypass_dir;
    logic use_dir;
    logic [11:0] dir_index;
    logic        dir_eq_wr;
    wire [11:0] write_index = clear_ptr[12] ? train_pc : clear_ptr[11:0];
    wire [1:0] write_value = clear_ptr[12] ? train_value : 2'd1;
    wire update = !clear_ptr[12] || train;
    always_ff @(posedge clk) begin
        if (rst) clear_ptr <= 0;
        else if (!clear_ptr[12]) clear_ptr <= clear_ptr + 13'd1;
        if (update && !rst) directions[write_index] <= write_value;
        if (ram_re) begin
            use_dir <= !clear_ptr[12] || (train && dir_eq_wr);
            bypass_dir <= write_value;
            if (!update || !dir_eq_wr) dir_q <= directions[dir_index];
        end
    end
    assign confidence = !clear_ptr[12] ? 2'd1 : use_dir ? bypass_dir : dir_q;
    logic [7:0] hint_target;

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

            ppc603e_sdpram #(.WIDTH(40), .DEPTH(1024)) u_data (
                .clk   (clk),
                .we    (data_we[w]),
                .waddr ({req_set, fill_beat}),
                .wdata (fill_data),
                .re    (ram_re),
                .raddr (data_raddr),
                .rdata (data_q[w])
            );
        end
    endgenerate

    ppc603e_sdpram #(.WIDTH(7), .DEPTH(128)) u_meta (
        .clk   (clk),
        .we    (meta_we),
        .waddr (meta_waddr),
        .wdata (meta_wdata),
        .re    (meta_re),
        .raddr (meta_raddr),
        .rdata (meta_ram)
    );

    logic [3:0] valid_q;
    logic [2:0] plru_q;
    assign meta_q = use_bypass ? meta_bypass : meta_ram;
    assign valid_q = meta_q[6:3];
    assign plru_q  = meta_q[2:0];

    // 3-bit PLRU helpers (MPC603EUM Fig. 3-5)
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

    logic cpu_ci_hit, cpu_i_eff;
    assign cpu_ci_hit = ci_en && (({cpu_paddr, 2'b00} & ci_mask) == (ci_base & ci_mask));
    assign cpu_i_eff  = cpu_wimg[2] || cpu_ci_hit;

    logic bypass_now;
    assign bypass_now = (state == ST_IDLE) && !icbi_req && (!ice || cpu_i_eff);

    // A hit can look up the next sequential word, including across
    // lines, or the branch target. A hint never issues a bus cycle or
    // updates PLRU. Only an actual cacheable fetch with a matching
    // physical tag can consume the read.
    logic next_valid, peek;
    wire match_next = next_valid && cpu_vaddr[11:2] == {req_set, req_word};
    wire [19:0] lookup_ptag = state == ST_IDLE ? cpu_paddr[31:12] : req_ptag;

    logic [3:0] hit_vec;
    logic       any_hit;
    logic [1:0] hit_way;
    always_comb begin
        for (int i = 0; i < 4; i++)
            hit_vec[i] = valid_q[i] && (tag_q[i] == lookup_ptag);
        any_hit = |hit_vec;
        hit_way = hit_vec[0] ? 2'd0 :
                  hit_vec[1] ? 2'd1 :
                  hit_vec[2] ? 2'd2 : 2'd3;
    end

    logic [3:0] valid_fill_next, valid_icbi_next;
    always_comb begin
        valid_fill_next           = valid_q;
        valid_fill_next[fill_way] = 1'b1;
        valid_icbi_next           = valid_q;
        valid_icbi_next[hit_way]  = 1'b0;
    end

    // Precompute branch hint per way in parallel with tag comparison and
    // pre-gate with hit eligibility so the 32-bit blr compare and paddr
    // window check stay off the hit_vec -> M20K portbre path.
    wire paddr_spec_ok = (cpu_paddr[31:23] == 9'd0) || (cpu_paddr[31:23] == 9'h1ff);
    wire cached_hit_en = (state == ST_IDLE)
                       ? (!inv_active && !flash_inv && !icbi_req && !bypass_now && cpu_req && match_next)
                       : ((state == ST_TAG) && !op_aborted && !flash_inv);
    wire hint_en = cached_hit_en && paddr_spec_ok;
    logic [15:0] way_hint      [0:3];
    logic [9:0]  way_peek_idx  [0:3];
    logic [11:0] way_dir_idx   [0:3];
    logic [3:0]  way_dir_eq_wr;
    wire [11:0]  miss_dir_idx    = {cpu_vaddr[13:12], next_index};
    wire         miss_dir_eq_wr  = (miss_dir_idx == write_index);
    wire         npeek_dir_eq_wr = (cpu_vaddr[13:2] == write_index);
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            logic [7:0]  ht;
            logic [31:0] dw;
            logic [15:0] raw_hint;
            logic        w_take;
            {ht, dw} = data_q[i];
            if (ht != 8'hff) begin
                raw_hint = {
                    dw[27] || (dw[15] ^ confidence[1]),
                    dw[27] ? dw[24:18] : {5'd0, dw[14:13]},
                    ht
                };
            end else if (dw == 32'h4e80_0020) begin
                raw_hint = link_hint;
            end else begin
                raw_hint = 16'd0;
            end
            way_hint[i]      = hint_en ? raw_hint : 16'd0;
            w_take           = !discard && way_hint[i][15];
            way_peek_idx[i]  = w_take ? way_hint[i][9:0] : next_index;
            way_dir_idx[i]   = {cpu_vaddr[13:12] ^ (w_take ? way_hint[i][11:10] : 2'b00), way_peek_idx[i]};
            way_dir_eq_wr[i] = (way_dir_idx[i] == write_index);
        end
    end

    // Diagnostic only. Model a FIFO of the last eight valid evictions.
    // The tags and metadata hold their lookup values through the last
    // fill beat. A swap removes the requested line and shifts in the
    // displaced one. Invalidations leave holes until they age out.
    logic [26:0] evicted [0:7];
    logic [7:0] occupied, matches_line;
    always_comb begin
        for (int i = 0; i < 8; i++)
            matches_line[i] = occupied[i] && evicted[i] == {req_ptag, req_set};
    end

    always_ff @(posedge clk) begin
        victim2 <= 1'b0;
        victim8 <= 1'b0;
        if (rst || flash_inv) begin
            occupied <= '0;
        end else if (state == ST_ICBI_TAG) begin
            occupied <= occupied & ~matches_line;
        end else if (|tag_we) begin
            victim2 <= |matches_line[1:0];
            victim8 <= |matches_line;
            if (valid_q[fill_way]) begin
                occupied <= {occupied[6:0] & ~matches_line[6:0], 1'b1};
                evicted[0] <= {tag_q[fill_way], req_set};
                for (int i = 1; i < 8; i++)
                    evicted[i] <= evicted[i-1];
            end else begin
                occupied <= occupied & ~matches_line;
            end
        end
    end

    // Combinational RAM/bus control
    always_comb begin
        peek       = 1'b0;
        ram_re     = 1'b0;
        meta_re    = 1'b0;
        tag_raddr  = cpu_vaddr[11:5];
        data_raddr = cpu_vaddr[11:2];
        meta_raddr = cpu_vaddr[11:5];
        tag_we     = 4'd0;
        data_we    = 4'd0;
        meta_we    = 1'b0;
        meta_waddr = req_set;
        meta_wdata = meta_q;

        mem_req    = 1'b0;
        mem_addr   = cpu_paddr;
        cpu_ack    = 1'b0;
        cpu_rdata  = resp_data;
        hint_target = 8'hff;
        icbi_ack   = (state == ST_ICBI_DONE);

        if (state == ST_IDLE) begin
            if (inv_active) begin
                meta_we    = 1'b1;
                meta_waddr = inv_idx;
                meta_wdata = 7'd0;
            end else if (!flash_inv && icbi_req) begin
                ram_re     = 1'b1;
                meta_re    = 1'b1;
                tag_raddr  = icbi_vidx;
                meta_raddr = icbi_vidx;
            end else if (!flash_inv && !bypass_now) begin
                if (cpu_req && match_next && any_hit) begin
                    {hint_target, cpu_rdata} = data_q[hit_way];
                end
                if (discard) begin
                    cpu_ack = cpu_req;
                    peek    = 1'b1;
                end else if (cpu_req && match_next && any_hit) begin
                    cpu_ack    = 1'b1;
                    meta_we    = 1'b1;
                    meta_wdata = {valid_q, next_plru(plru_q, hit_way)};
                    peek       = 1'b1;
                end else if (cpu_req) begin
                    ram_re     = 1'b1;
                    meta_re    = 1'b1;
                end
            end
            if (bypass_now) begin
                mem_req   = cpu_req;
                mem_addr  = cpu_paddr;
                cpu_ack   = mem_ack;
                cpu_rdata = mem_rdata;
            end
        end else if (state == ST_TAG) begin
            if (any_hit && !op_aborted && !flash_inv) begin
                {hint_target, cpu_rdata} = data_q[hit_way];
            end
            if (discard && !op_aborted && !flash_inv) begin
                cpu_ack    = 1'b1;
                peek       = !icbi_req;
            end else if (any_hit && !op_aborted && !flash_inv) begin
                cpu_ack    = 1'b1;
                peek       = !icbi_req;
                meta_we    = 1'b1;
                meta_wdata = {valid_q, next_plru(plru_q, hit_way)};
            end
        end else if (state == ST_FILL) begin
            mem_req  = 1'b1;
            mem_addr = {req_ptag, req_set, fill_beat};
            // Return the demand word on arrival. A new fetch can also
            // consume its own beat from this line when its translation
            // matches. Never reuse a killed, inhibited or invalidated
            // line for a successor. Finish all eight beats regardless.
            if (mem_ack && cpu_req && (fill_beat == req_word ||
                (fill_beat > req_word && ice && !cpu_i_eff && !icbi_req &&
                 !flash_inv && !op_aborted && cpu_paddr == mem_addr))) begin
                cpu_ack   = 1'b1;
                cpu_rdata = mem_rdata;
            end
            if (mem_ack && !op_aborted && !flash_inv) begin
                data_we[fill_way] = 1'b1;
                if (fill_beat == 3'd7) begin
                    tag_we[fill_way] = 1'b1;
                    meta_we          = 1'b1;
                    meta_wdata       = {valid_fill_next, next_plru(plru_q, fill_way)};
                end
            end
        end else if (state == ST_BYPASS) begin
            mem_req  = 1'b1;
            mem_addr = {req_ptag, req_set, req_word};
        end else if (state == ST_RESP) begin
            cpu_ack   = 1'b1;
            cpu_rdata = resp_data;
        end else if (state == ST_ICBI_TAG) begin
            if (any_hit && !op_aborted && !flash_inv) begin
                meta_we    = 1'b1;
                meta_wdata = {valid_icbi_next, plru_q};
            end
        end

        // A taken hint only comes from an actual, cacheable hit.
        // A redirect always overrides it. Limit speculation to the
        // Model 3 main RAM and CROM physical windows on that bus.
        if (hint_target != 8'hff) begin
            if (cpu_rdata[27]) cpu_rdata[24:18] = {7{cpu_rdata[25]}};
            else               cpu_rdata[14:13] = {2{cpu_rdata[15]}};
        end
        branch_hint = hit_vec[0] ? way_hint[0] :
                      hit_vec[1] ? way_hint[1] :
                      hit_vec[2] ? way_hint[2] :
                      hit_vec[3] ? way_hint[3] : 16'd0;
        peek_index  = hit_vec[0] ? way_peek_idx[0] :
                      hit_vec[1] ? way_peek_idx[1] :
                      hit_vec[2] ? way_peek_idx[2] :
                      hit_vec[3] ? way_peek_idx[3] : next_index;
        dir_index   = !peek      ? cpu_vaddr[13:2] :
                      hit_vec[0] ? way_dir_idx[0] :
                      hit_vec[1] ? way_dir_idx[1] :
                      hit_vec[2] ? way_dir_idx[2] :
                      hit_vec[3] ? way_dir_idx[3] : miss_dir_idx;
        dir_eq_wr   = !peek      ? npeek_dir_eq_wr :
                      hit_vec[0] ? way_dir_eq_wr[0] :
                      hit_vec[1] ? way_dir_eq_wr[1] :
                      hit_vec[2] ? way_dir_eq_wr[2] :
                      hit_vec[3] ? way_dir_eq_wr[3] : miss_dir_eq_wr;
        if (peek) begin
            ram_re     = 1'b1;
            data_raddr = peek_index;
            tag_raddr  = peek_index[11:5];
            meta_raddr = peek_index[11:5];
            meta_re    = !meta_we || peek_index[11:5] != req_set;
        end
    end

    // When the next word maps to the set just updated, forward its
    // metadata instead of asking the M20K to read and write that set.
    always_ff @(posedge clk) begin
        if (rst || meta_re) use_bypass <= 1'b0;
        else if (peek) begin
            meta_bypass <= meta_wdata;
            use_bypass <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            next_valid <= 1'b0;
            req_set    <= 7'd0;
            req_word   <= 3'd0;
            req_ptag   <= 20'd0;
            fill_way   <= 2'd0;
            fill_beat  <= 3'd0;
            resp_data  <= 32'd0;
            op_aborted <= 1'b0;
            inv_active <= 1'b1;
            inv_idx    <= 7'd0;
            stat_hit   <= 1'b0;
            stat_miss  <= 1'b0;
        end else begin
            stat_hit  <= 1'b0;
            stat_miss <= 1'b0;

            if (flash_inv || inv_active || icbi_req || !ice || cpu_i_eff)
                next_valid <= 1'b0;

            if (flash_inv) begin
                inv_active <= 1'b1;
                inv_idx    <= 7'd0;
                if (state != ST_IDLE && state != ST_RESP)
                    op_aborted <= 1'b1;
            end

            if (peek) begin
                req_set    <= peek_index[11:5];
                req_word   <= peek_index[4:2];
                next_valid <= 1'b1;
            end

            unique case (state)
                ST_IDLE: begin
                    op_aborted <= 1'b0;
                    if (inv_active && !flash_inv) begin
                        if (inv_idx == 7'd127)
                            inv_active <= 1'b0;
                        else
                            inv_idx <= inv_idx + 7'd1;
                    end else if (!flash_inv && icbi_req) begin
                        req_set  <= icbi_vidx;
                        req_ptag <= icbi_ptag;
                        state    <= ST_ICBI_TAG;
                    end else if (!flash_inv && !bypass_now && cpu_req) begin
                        if (peek) begin
                            stat_hit <= !discard;
                        end else begin
                            next_valid <= 1'b0;
                            req_set    <= cpu_vaddr[11:5];
                            req_word   <= cpu_vaddr[4:2];
                            req_ptag   <= cpu_paddr[31:12];
                            state      <= ST_TAG;
                        end
                    end
                end

                ST_TAG: begin
                    if ((any_hit || discard) && !op_aborted && !flash_inv) begin
                        stat_hit   <= !discard;
                        state      <= ST_IDLE;
                    end else begin
                        stat_miss <= 1'b1;
                        if (ilock || op_aborted || flash_inv) begin
                            state <= ST_BYPASS;
                        end else begin
                            fill_way  <= pick_victim(valid_q, plru_q);
                            fill_beat <= 3'd0;
                            state     <= ST_FILL;
                        end
                    end
                end

                ST_FILL: begin
                    if (mem_ack) begin
                        stat_hit <= cpu_ack && fill_beat != req_word && !discard;
                        if (fill_beat == 3'd7)
                            state <= ST_IDLE;
                        else
                            fill_beat <= fill_beat + 3'd1;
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

                ST_ICBI_TAG: begin
                    state <= ST_ICBI_DONE;
                end

                ST_ICBI_DONE: begin
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
