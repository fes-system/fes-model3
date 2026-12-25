// SPDX-License-Identifier: GPL-3.0-or-later
// 2-way set-associative M20K texture cache for the Model 3 Step 1.0 Real3D renderer.
// Geometry: 64 sets x 2 ways x 8 texels x 16 bits = 16 KiB (8 M20K blocks on Agilex 5).
// Line address is {page, y[9:0], x[10:3]} (19 bits); tag is 13 bits ({page, y[9:0], x[10:9]}).
// Wait: 64 sets indexed by {y[2:0], x[5:3]} for better 2D spatial locality!
//   tag = {page, y[9:3], x[10:6]} (13 bits)
//   set = {y[2:0], x[5:3]}        (6 bits)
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
        ST_REFILL = 2'd2
    } state_t;

    state_t state;

    // 64 sets x 2 ways of 128-bit cache lines + 26-bit tag pair in M20K
    logic         way0_we, way1_we, tag_we, ram_re;
    logic [5:0]   ram_waddr, ram_raddr;
    logic [127:0] ram_wdata, way0_rdata, way1_rdata;
    logic [25:0]  tag_wdata, tag_rdata;

    r3d_sdpram #(.WIDTH(128), .DEPTH(64)) u_way0 (
        .clk   (clk),
        .we    (way0_we),
        .waddr (ram_waddr),
        .wdata (ram_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (way0_rdata)
    );

    r3d_sdpram #(.WIDTH(128), .DEPTH(64)) u_way1 (
        .clk   (clk),
        .we    (way1_we),
        .waddr (ram_waddr),
        .wdata (ram_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (way1_rdata)
    );

    r3d_sdpram #(.WIDTH(26), .DEPTH(64)) u_tags (
        .clk   (clk),
        .we    (tag_we),
        .waddr (ram_waddr),
        .wdata (tag_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (tag_rdata)
    );

    // Compact valid/LRU state in registers (64 sets x 3 = 192 FFs)
    logic [63:0] val0, val1, lru; // lru[s]=0 -> replace way0 next, 1 -> replace way1 next
    logic [12:0] other_tag;

    logic        cur_page;
    logic [10:0] cur_x;
    logic [9:0]  cur_y;
    logic [5:0]  cur_set;
    logic [12:0] cur_tag;
    logic [2:0]  cur_off;
    logic        repl_way;

    wire [5:0]  req_set = {req_y[2:0], req_x[5:3]};
    wire [12:0] req_tag = {req_page, req_y[9:3], req_x[10:6]};
    wire        refill_commit = !rst && !flush && (state == ST_REFILL) && mem_ack;

    assign ram_re    = (state == ST_IDLE) && req_valid && !flush;
    assign ram_raddr = req_set;
    assign way0_we   = refill_commit && !repl_way;
    assign way1_we   = refill_commit &&  repl_way;
    assign tag_we    = refill_commit;
    assign ram_waddr = cur_set;
    assign ram_wdata = mem_rdata;
    assign tag_wdata = repl_way ? {cur_tag, other_tag} : {other_tag, cur_tag};
    assign busy      = (state != ST_IDLE);

    logic hit0, hit1;
    assign hit0 = val0[cur_set] && (tag_rdata[12:0]  == cur_tag);
    assign hit1 = val1[cur_set] && (tag_rdata[25:13] == cur_tag);

    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= ST_IDLE;
            val0       <= 64'd0;
            val1       <= 64'd0;
            lru        <= 64'd0;
            other_tag  <= 13'd0;
            resp_valid <= 1'b0;
            resp_texel <= 16'd0;
            mem_req    <= 1'b0;
            mem_addr   <= 19'd0;
            cur_page   <= 1'b0;
            cur_x      <= 11'd0;
            cur_y      <= 10'd0;
            cur_set    <= 6'd0;
            cur_tag    <= 13'd0;
            cur_off    <= 3'd0;
            repl_way   <= 1'b0;
            dbg_hits   <= 32'd0;
            dbg_misses <= 32'd0;
        end else begin
            resp_valid <= 1'b0;

            if (flush) begin
                val0       <= 64'd0;
                val1       <= 64'd0;
                lru        <= 64'd0;
                mem_req    <= 1'b0;
                state      <= ST_IDLE;
                dbg_hits   <= 32'd0;
                dbg_misses <= 32'd0;
            end else begin
                unique case (state)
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
                            line = hit0 ? way0_rdata : way1_rdata;
                            resp_texel   <= line[{cur_off, 4'b0000} +: 16];
                            resp_valid   <= 1'b1;
                            lru[cur_set] <= hit0 ? 1'b1 : 1'b0;
                            dbg_hits     <= dbg_hits + 32'd1;
                            state        <= ST_IDLE;
                        end else begin
                            // Miss: pick invalid way if available, else LRU way
                            logic w;
                            if (!val0[cur_set])      w = 1'b0;
                            else if (!val1[cur_set]) w = 1'b1;
                            else                     w = lru[cur_set];
                            repl_way   <= w;
                            other_tag  <= w ? tag_rdata[12:0] : tag_rdata[25:13];
                            mem_req    <= 1'b1;
                            mem_addr   <= {cur_page, cur_y, cur_x[10:3]};
                            dbg_misses <= dbg_misses + 32'd1;
                            state      <= ST_REFILL;
                        end
                    end

                    ST_REFILL: begin
                        if (mem_ack) begin
                            mem_req <= 1'b0;
                            if (!repl_way) begin
                                val0[cur_set] <= 1'b1;
                                lru[cur_set]  <= 1'b1;
                            end else begin
                                val1[cur_set] <= 1'b1;
                                lru[cur_set]  <= 1'b0;
                            end
                            resp_texel <= mem_rdata[{cur_off, 4'b0000} +: 16];
                            resp_valid <= 1'b1;
                            state      <= ST_IDLE;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
