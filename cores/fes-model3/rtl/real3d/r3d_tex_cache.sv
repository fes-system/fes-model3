// SPDX-License-Identifier: GPL-3.0-or-later
// 64 KiB texture cache. Each of the 128 entries holds a 16x16 tile.
// A hit in the last used way accepts another lookup in the same cycle.
// The second way adds one read. A miss blocks the next lookup
// until all 16 rows of the aligned, 512-byte AXI burst have arrived.
module r3d_tex_cache (
    input  logic         clk,
    input  logic         rst,
    input  logic         flush,

    // Hold req_* until !busy. Return a 2x2 group in row-major order.
    // The client only uses neighbours within the same tile.
    input  logic         req_valid,
    input  logic         req_page,
    input  logic [10:0]  req_x,
    input  logic [9:0]   req_y,
    output logic         resp_valid,
    output logic [15:0]  resp_texel,
    output logic [15:0]  resp_texel1,
    output logic [15:0]  resp_texel2,
    output logic [15:0]  resp_texel3,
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

    // Two ways per set. Predict the most recently used way to keep
    // both data banks single-read. Read both tags on every lookup
    // and repeat the data read on a hit in the other way.
    wire [13:0] tile = {req_page, req_y[9:4], req_x[10:4]};
    wire [5:0] set_in = {tile[9:7], tile[2:0]} ^
                        {tile[3], tile[13:12], tile[6:4]};
    logic [63:0] recent;
    wire [6:0] index_in = {recent[set_in], set_in};
    logic [6:0] index_q;
    logic [5:0] flush_idx;
    logic [3:0] row_q, x_q;
    logic [17:0] tags_q;
    logic replay_q;
    logic [255:0] even_q, odd_q;
    wire [8:0] tag = {1'b1, mem_addr[13:10], mem_addr[6:3]};
    wire hit0 = tags_q[8:0] == tag;
    wire hit1 = tags_q[17:9] == tag;
    wire hit = index_q[6] ? hit1 : hit0;
    wire other = state == ST_LOOKUP && !hit && (hit0 || hit1);
    wire [17:0] updated = index_q[6] ? {tag, tags_q[8:0]} : {tags_q[17:9], tag};
    wire retry = state == ST_RETRY;
    wire refill = mem_req && mem_ack && !rst && !flush;
    wire last = refill && (&mem_row);
    wire scrubbing = state == ST_FLUSH;
    assign busy = rst || flush || !(state == ST_IDLE || (state == ST_LOOKUP && hit));
    assign mem_req = state == ST_REFILL;
    wire accept = req_valid && !busy;
    wire [6:0] rd_index = other ? {~index_q[6], index_q[5:0]} : retry ? index_q : index_in;
    wire [3:0] rd_row = (retry || other) ? row_q : req_y[3:0];

    // Lookup, refill and scrub cycles are mutually exclusive. ST_RETRY
    // deliberately re-reads after the last write (no mixed-port bypass).
    // Interleave even and odd rows to read both without duplicating
    // storage. An odd starting row needs the next even row.
    wire [2:0] even_row = rd_row[3:1] + {2'd0, rd_row[0]};
    r3d_sdpram #(.WIDTH(256), .DEPTH(1024), .RAM_STYLE("M20K, no_rw_check")) u_even (
        .clk, .we(refill && !mem_row[0]), .waddr({index_q, mem_row[3:1]}), .wdata(mem_rdata),
        .re(accept || retry || other), .raddr({rd_index, even_row}), .rdata(even_q)
    );
    r3d_sdpram #(.WIDTH(256), .DEPTH(1024), .RAM_STYLE("M20K, no_rw_check")) u_odd (
        .clk, .we(refill && mem_row[0]), .waddr({index_q, mem_row[3:1]}), .wdata(mem_rdata),
        .re(accept || retry || other), .raddr({rd_index, rd_row[3:1]}), .rdata(odd_q)
    );
    wire [15:0] e0 = even_q[{x_q, 4'd0} +: 16];
    wire [15:0] e1 = even_q[{(x_q + 4'd1), 4'd0} +: 16];
    wire [15:0] o0 = odd_q[{x_q, 4'd0} +: 16];
    wire [15:0] o1 = odd_q[{(x_q + 4'd1), 4'd0} +: 16];
    r3d_sdpram #(.WIDTH(18), .DEPTH(64), .RAM_STYLE("M20K, no_rw_check")) u_tags (
        .clk(clk),
        .we(scrubbing || last), .waddr(scrubbing ? flush_idx : index_q[5:0]),
        .wdata(scrubbing ? 18'd0 : updated),
        .re(accept || retry), .raddr(rd_index[5:0]), .rdata(tags_q)
    );

    always_ff @(posedge clk) begin
        resp_valid <= 1'b0;
        if (rst || flush) begin
            state       <= ST_FLUSH;
            flush_idx   <= '0;
            recent      <= '0;
            index_q     <= '0;
            row_q       <= '0;
            x_q         <= '0;
            mem_addr    <= '0;
            replay_q    <= 1'b0;
            dbg_hits    <= '0;
            dbg_misses  <= '0;
            resp_texel  <= '0;
            resp_texel1 <= '0;
            resp_texel2 <= '0;
            resp_texel3 <= '0;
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
                    flush_idx <= flush_idx + 6'd1;
                    if (&flush_idx) state <= ST_IDLE;
                end
                ST_IDLE: if (accept) state <= ST_LOOKUP;
                ST_LOOKUP: begin
                    if (hit) begin
                        recent[index_q[5:0]] <= index_q[6];
                        resp_valid  <= 1'b1;
                        resp_texel  <= row_q[0] ? o0 : e0;
                        resp_texel1 <= row_q[0] ? o1 : e1;
                        resp_texel2 <= row_q[0] ? e0 : o0;
                        resp_texel3 <= row_q[0] ? e1 : o1;
                        if (!replay_q) dbg_hits <= dbg_hits + 32'd1;
                        state       <= accept ? ST_LOOKUP : ST_IDLE;
                    end else if (other) begin
                        index_q[6] <= ~index_q[6];
                    end else begin
                        index_q[6] <= ~recent[index_q[5:0]];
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
