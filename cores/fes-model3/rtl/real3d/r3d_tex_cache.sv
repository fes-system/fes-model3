// SPDX-License-Identifier: GPL-3.0-or-later
// 64 KiB texture cache. Each of the 128 entries holds a 16x16 tile.
// Hits accept a new lookup every cycle. A miss blocks the next lookup
// until all 16 rows of the aligned, 512-byte AXI burst have arrived.
module r3d_tex_cache (
    input  logic         clk,
    input  logic         rst,
    input  logic         flush,

    // Hold req_* until !busy. The second texel is the next one in this row.
    input  logic         req_valid,
    input  logic         req_page,
    input  logic [10:0]  req_x,
    input  logic [9:0]   req_y,
    output logic         resp_valid,
    output logic [15:0]  resp_texel,
    output logic [15:0]  resp_texel1,
    output logic         busy,

    // Tile address {page, y[9:4], x[10:4]}. mem_ack qualifies one row.
    output logic         mem_req,
    output logic [13:0]  mem_addr,
    input  logic         mem_ack,
    input  logic [3:0]   mem_row,
    input  logic [255:0] mem_rdata,

    output logic [31:0]  dbg_hits,
    output logic [31:0]  dbg_misses
);

    typedef enum logic [2:0] {
        ST_FLUSH, ST_IDLE, ST_LOOKUP, ST_REFILL, ST_RETRY
    } state_t;
    state_t state;

    // Fold high bits of the tile coordinates into the index to separate
    // textures sharing aligned origins. The seven unindexed bits form the tag.
    wire [13:0] tile = {req_page, req_y[9:4], req_x[10:4]};
    wire [6:0] index_in = {tile[11:7], tile[1:0]} ^
                          {tile[2], 3'd0, tile[13:12], 1'b0};
    logic [6:0] index_q, flush_idx;
    logic [3:0] row_q, x_q;
    logic [7:0] tag_q;
    logic replay_q;
    logic [255:0] data_q;
    wire [7:0] tag = {1'b1, mem_addr[13:12], mem_addr[6:2]};
    wire hit = (tag_q == tag);
    wire retry = state == ST_RETRY;
    wire refill = mem_req && mem_ack && !rst && !flush;
    wire last = refill && (&mem_row);
    wire scrubbing = state == ST_FLUSH;
    assign busy = rst || flush || !(state == ST_IDLE || (state == ST_LOOKUP && hit));
    assign mem_req = state == ST_REFILL;
    wire accept = req_valid && !busy;
    wire [6:0] rd_index = retry ? index_q : index_in;
    wire [3:0] rd_row = retry ? row_q : req_y[3:0];

    // Lookup, refill and scrub cycles are mutually exclusive. ST_RETRY
    // deliberately re-reads after the last write (no mixed-port bypass).
    r3d_sdpram #(.WIDTH(256), .DEPTH(2048), .RAM_STYLE("M20K, no_rw_check")) u_data (
        .clk(clk),
        .we(refill), .waddr({index_q, mem_row}), .wdata(mem_rdata),
        .re(accept || retry), .raddr({rd_index, rd_row}), .rdata(data_q)
    );
    r3d_sdpram #(.WIDTH(8), .DEPTH(128), .RAM_STYLE("M20K, no_rw_check")) u_tags (
        .clk(clk),
        .we(scrubbing || last), .waddr(scrubbing ? flush_idx : index_q),
        .wdata(scrubbing ? 8'd0 : tag),
        .re(accept || retry), .raddr(rd_index), .rdata(tag_q)
    );

    always_ff @(posedge clk) begin
        resp_valid <= 1'b0;
        if (rst || flush) begin
            state       <= ST_FLUSH;
            flush_idx   <= '0;
            index_q     <= '0;
            row_q       <= '0;
            x_q         <= '0;
            mem_addr    <= '0;
            replay_q    <= 1'b0;
            dbg_hits    <= '0;
            dbg_misses  <= '0;
            resp_texel  <= '0;
            resp_texel1 <= '0;
        end else begin
            replay_q <= retry;
            if (accept) begin
                index_q  <= index_in;
                row_q    <= req_y[3:0];
                x_q      <= req_x[3:0];
                mem_addr <= tile;
            end
            case (state)
                ST_FLUSH: begin
                    flush_idx <= flush_idx + 7'd1;
                    if (&flush_idx) state <= ST_IDLE;
                end
                ST_IDLE: if (accept) state <= ST_LOOKUP;
                ST_LOOKUP: begin
                    if (hit) begin
                        resp_valid  <= 1'b1;
                        resp_texel  <= data_q[{x_q, 4'd0} +: 16];
                        resp_texel1 <= data_q[{(x_q + 4'd1), 4'd0} +: 16];
                        if (!replay_q) dbg_hits <= dbg_hits + 32'd1;
                        state       <= accept ? ST_LOOKUP : ST_IDLE;
                    end else begin
                        dbg_misses <= dbg_misses + 32'd1;
                        state      <= ST_REFILL;
                    end
                end
                ST_REFILL: if (last) state <= ST_RETRY;
                ST_RETRY: state <= ST_LOOKUP;
                default: state <= ST_FLUSH;
            endcase
        end
    end
endmodule
