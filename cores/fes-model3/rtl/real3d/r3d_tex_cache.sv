// SPDX-License-Identifier: GPL-3.0-or-later
// 2-way set-associative M20K texture cache for the Model 3 Step 1.0 Real3D renderer.
// Geometry: 256 sets x 2 ways x 8 texels x 16 bits = 64 KiB (9 M20K blocks on Agilex 5).
// 256 sets indexed by {y[3:0], x[6:3]} for 2D spatial locality:
//   tag = {page, y[9:4], x[10:7]} (11 bits)
//   set = {y[3:0], x[6:3]}        (8 bits)
//   off = x[2:0]                  (3 bits)

module r3d_tex_cache (
    input  logic         clk,
    input  logic         rst,
    input  logic         flush,

    // Single-texel lookup interface
    input  logic         req_valid,
    input  logic         req_page,
    input  logic [10:0]  req_x,
    input  logic [9:0]   req_y,
    output logic         resp_valid,
    output logic [15:0]  resp_texel,
    output logic [15:0]  resp_texel1,
    output logic         busy,

    // 128-bit (8-texel) memory refill interface
    output logic         mem_req,
    output logic [18:0]  mem_addr,   // {page, y[9:0], x[10:3]}
    input  logic         mem_ack,
    input  logic [127:0] mem_rdata,

    // Telemetry
    output logic [31:0]  dbg_hits,
    output logic [31:0]  dbg_misses
);

    typedef enum logic [1:0] {
        ST_IDLE   = 2'd0,
        ST_LOOKUP = 2'd1,
        ST_REFILL = 2'd2,
        ST_FLUSH  = 2'd3
    } state_t;

    state_t state;

    // 256 sets x 2 ways of 128-bit cache lines + {lru, val1, val0, tag1, tag0} in M20K
    logic         way0_we, way1_we, tag_we, ram_re;
    logic [7:0]   ram_waddr, ram_raddr;
    logic [127:0] ram_wdata, way0_rdata, way1_rdata;
    logic [24:0]  tag_wdata, tag_rdata;

    r3d_sdpram #(.WIDTH(128), .DEPTH(256)) u_way0 (
        .clk   (clk),
        .we    (way0_we),
        .waddr (ram_waddr),
        .wdata (ram_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (way0_rdata)
    );

    r3d_sdpram #(.WIDTH(128), .DEPTH(256)) u_way1 (
        .clk   (clk),
        .we    (way1_we),
        .waddr (ram_waddr),
        .wdata (ram_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (way1_rdata)
    );

    r3d_sdpram #(.WIDTH(25), .DEPTH(256)) u_tags (
        .clk   (clk),
        .we    (tag_we),
        .waddr (ram_waddr),
        .wdata (tag_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (tag_rdata)
    );

    // Saved metadata for tag write-back on refill & flush walk state
    logic [10:0]  other_tag;
    logic         other_val;
    logic [7:0]   flush_idx;
    logic         pend_req;

    logic        cur_page;
    logic [10:0] cur_x;
    logic [9:0]  cur_y;
    logic [7:0]  cur_set;
    logic [10:0] cur_tag;
    logic [2:0]  cur_off;
    logic        repl_way;

    wire [7:0]  req_set = {req_y[3:0], req_x[6:3]};
    wire [10:0] req_tag = {req_page, req_y[9:4], req_x[10:7]};
    wire        hit0          = tag_rdata[22] && (tag_rdata[10:0]  == cur_tag);
    wire        hit1          = tag_rdata[23] && (tag_rdata[21:11] == cur_tag);
    wire        flush_we      = !rst && !flush && (state == ST_FLUSH);
    wire        hit_lru_we    = !rst && !flush && (state == ST_LOOKUP) && (hit0 || hit1);
    wire        refill_commit = !rst && !flush && (state == ST_REFILL) && mem_ack;

    assign ram_re    = (state == ST_IDLE) && req_valid && !flush;
    assign ram_raddr = req_set;
    assign way0_we   = refill_commit && !repl_way;
    assign way1_we   = refill_commit &&  repl_way;
    assign tag_we    = flush_we || hit_lru_we || refill_commit;
    assign ram_waddr = flush_we ? flush_idx : cur_set;
    assign ram_wdata = mem_rdata;
    assign tag_wdata = flush_we   ? 25'd0 :
                       hit_lru_we ? {hit0 ? 1'b1 : 1'b0, tag_rdata[23:0]} :
                       repl_way   ? {1'b0, 1'b1, other_val, cur_tag, other_tag} :
                                    {1'b1, other_val, 1'b1, other_tag, cur_tag};
    assign busy      = (state != ST_IDLE);

    always_ff @(posedge clk) begin
        if (rst) begin
            state       <= ST_FLUSH;
            flush_idx   <= 8'd0;
            pend_req    <= 1'b0;
            other_tag   <= 11'd0;
            other_val   <= 1'b0;
            resp_valid  <= 1'b0;
            resp_texel  <= 16'd0;
            resp_texel1 <= 16'd0;
            mem_req     <= 1'b0;
            mem_addr    <= 19'd0;
            cur_page    <= 1'b0;
            cur_x       <= 11'd0;
            cur_y       <= 10'd0;
            cur_set     <= 8'd0;
            cur_tag     <= 11'd0;
            cur_off     <= 3'd0;
            repl_way    <= 1'b0;
            dbg_hits    <= 32'd0;
            dbg_misses  <= 32'd0;
        end else begin
            resp_valid <= 1'b0;

            if (flush) begin
                state      <= ST_FLUSH;
                flush_idx  <= 8'd0;
                pend_req   <= 1'b0;
                mem_req    <= 1'b0;
                dbg_hits   <= 32'd0;
                dbg_misses <= 32'd0;
            end else begin
                unique case (state)
                    ST_FLUSH: begin
                        if (req_valid && !pend_req) begin
                            pend_req <= 1'b1;
                            cur_page <= req_page;
                            cur_x    <= req_x;
                            cur_y    <= req_y;
                            cur_set  <= req_set;
                            cur_tag  <= req_tag;
                            cur_off  <= req_x[2:0];
                        end
                        if (flush_idx == 8'd255) begin
                            if (pend_req || req_valid) begin
                                repl_way   <= 1'b0;
                                other_tag  <= 11'd0;
                                other_val  <= 1'b0;
                                mem_req    <= 1'b1;
                                mem_addr   <= pend_req ? {cur_page, cur_y, cur_x[10:3]} :
                                                         {req_page, req_y, req_x[10:3]};
                                pend_req   <= 1'b0;
                                dbg_misses <= dbg_misses + 32'd1;
                                state      <= ST_REFILL;
                            end else begin
                                state <= ST_IDLE;
                            end
                        end else begin
                            flush_idx <= flush_idx + 8'd1;
                        end
                    end

                    ST_IDLE: begin
                        if (req_valid) begin
                            cur_page <= req_page;
                            cur_x    <= req_x;
                            cur_y    <= req_y;
                            cur_set  <= req_set;
                            cur_tag  <= req_tag;
                            cur_off  <= req_x[2:0];
                            state    <= ST_LOOKUP;
                        end
                    end

                    ST_LOOKUP: begin
                        if (hit0 || hit1) begin
                            logic [127:0] line;
                            logic [2:0]   off1;
                            line = hit0 ? way0_rdata : way1_rdata;
                            off1 = cur_off + 3'd1;
                            resp_texel   <= line[{cur_off, 4'b0000} +: 16];
                            resp_texel1  <= line[{off1,    4'b0000} +: 16];
                            resp_valid   <= 1'b1;
                            dbg_hits     <= dbg_hits + 32'd1;
                            state        <= ST_IDLE;
                        end else begin
                            // Miss: pick invalid way if available, else LRU way
                            logic w;
                            if (!tag_rdata[22])      w = 1'b0;
                            else if (!tag_rdata[23]) w = 1'b1;
                            else                     w = tag_rdata[24];
                            repl_way   <= w;
                            other_tag  <= w ? tag_rdata[10:0]  : tag_rdata[21:11];
                            other_val  <= w ? tag_rdata[22]    : tag_rdata[23];
                            mem_req    <= 1'b1;
                            mem_addr   <= {cur_page, cur_y, cur_x[10:3]};
                            dbg_misses <= dbg_misses + 32'd1;
                            state      <= ST_REFILL;
                        end
                    end

                    ST_REFILL: begin
                        if (mem_ack) begin
                            logic [2:0] off1;
                            off1 = cur_off + 3'd1;
                            mem_req     <= 1'b0;
                            resp_texel  <= mem_rdata[{cur_off, 4'b0000} +: 16];
                            resp_texel1 <= mem_rdata[{off1,    4'b0000} +: 16];
                            resp_valid  <= 1'b1;
                            state       <= ST_IDLE;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
