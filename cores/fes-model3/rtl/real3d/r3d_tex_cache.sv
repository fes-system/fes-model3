// SPDX-License-Identifier: GPL-3.0-or-later
// 64 KiB texture cache. Each of the 128 entries holds a 16x16 tile.
// Look up upcoming tags during a fill. A FIFO keeps the data reads
// in order. A tap can read a partial fill once both rows are present.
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
    output logic [14:0]  mem_next,
    input  logic         mem_ack,
    input  logic [3:0]   mem_row,
    input  logic [255:0] mem_rdata,

    output logic [31:0]  dbg_hits,
    output logic [31:0]  dbg_misses
);

    wire [13:0] tile = {req_page, req_y[9:4], req_x[10:4]};
    wire [5:0] set_in = {tile[9:7], tile[2:0]} ^
                        {tile[3], tile[13:12], tile[6:4]};
    logic [63:0] recent;
    logic [5:0] flush_idx;
    logic scrubbing, lookup, reserved;
    logic [5:0] set_q;
    logic [13:0] tile_q;
    logic [7:0] offset_q;
    logic [6:0] fill_index;
    logic [17:0] fill_tags, tags_q;
    logic [3:0] row_q;
    wire [8:0] tag = {1'b1, tile_q[13:10], tile_q[6:3]};
    // Forward the reservation to younger lookups. The tags in RAM
    // change only when every row has arrived. Keep forwarding the
    // most recent fill if a lookup was held across its final beat.
    wire [17:0] tags = reserved && set_q == fill_index[5:0] ? fill_tags : tags_q;
    wire hit0 = tags[8:0] == tag;
    wire hit1 = tags[17:9] == tag;
    wire hit = hit0 || hit1;
    assign mem_next = {mem_req && lookup && !hit && !rst && !flush, tile_q};
    wire way = hit ? hit1 : ~recent[set_q];
    wire [6:0] index_q = {way, set_q};
    wire [17:0] updated = way ? {tag, tags[8:0]} : {tags[17:9], tag};
    wire refill = mem_req && mem_ack && !rst && !flush;
    wire last = refill && (&mem_row);

    // A replacement may not overwrite a way with older queued reads.
    // The mask may conservatively retain a group until the FIFO drains.
    (* ramstyle = "MLAB, no_rw_check" *) logic [14:0] taps [0:31];
    logic [4:0] put, get;
    logic [15:0] rows;
    logic [15:0] readers;
    wire empty = put == get;
    wire full = put + 1'b1 == get;
    wire [3:0] group_idx = {way, set_q[2:0]};
    wire conflict = !empty && readers[group_idx];
    // Row 15 writes the old address, tags and data at this edge. A
    // waiting miss may reserve the next way at the same edge if it
    // has no pending readers. The new row mask starts empty.
    wire submit = lookup && !full && (hit || ((!mem_req || last) && !conflict));
    wire accept = req_valid && !busy;
    assign busy = rst || flush || scrubbing || (lookup && !submit) ||
                  (last && set_in == fill_index[5:0]);
    wire [6:0] rd_index = taps[get][14:8];
    wire [3:0] rd_row = taps[get][7:4];

    // Only read rows written on earlier clocks, never the active
    // write port of a no_rw_check RAM. Even a one-texel tap reads
    // both banks. Keep the final request queued until the tag commits
    // so the sampler cannot finish a triangle with a fill in flight.
    wire ready_pair = rows[rd_row] && rows[rd_row + 4'd1];
    wire another = get + 1'b1 != put;
    wire issue = !empty && (!mem_req ||
                 (another && (rd_index != fill_index || ready_pair)));

    // Interleave even and odd rows to read both without duplicating
    // storage. An odd starting row needs the next even row.
    wire [2:0] even_row = rd_row[3:1] + {2'd0, rd_row[0]};
    wire [3:0] rd_x = taps[get][3:0];
    wire [15:0] e0, e1, o0, o1;
    r3d_tex_rows u_even (
        .clk, .we(refill && !mem_row[0]), .waddr({fill_index, mem_row[3:1]}), .wdata(mem_rdata),
        .re(issue), .raddr({rd_index, even_row}), .x(rd_x), .first(e0), .second(e1)
    );
    r3d_tex_rows u_odd (
        .clk, .we(refill && mem_row[0]), .waddr({fill_index, mem_row[3:1]}), .wdata(mem_rdata),
        .re(issue), .raddr({rd_index, rd_row[3:1]}), .x(rd_x), .first(o0), .second(o1)
    );
    r3d_sdpram #(.WIDTH(18), .DEPTH(64), .RAM_STYLE("M20K, no_rw_check")) u_tags (
        .clk(clk),
        .we(scrubbing || last), .waddr(scrubbing ? flush_idx : fill_index[5:0]),
        .wdata(scrubbing ? 18'd0 : fill_tags),
        .re(accept), .raddr(set_in), .rdata(tags_q)
    );

    logic read_q;
    always_ff @(posedge clk) begin
        if (rst || flush) begin
            scrubbing <= 1'b1;
            flush_idx <= '0;
            recent <= '0;
            reserved <= 1'b0;
            mem_req <= 1'b0;
            mem_addr <= '0;
            put <= '0;
            get <= '0;
            lookup <= 1'b0;
            read_q <= 1'b0;
            resp_valid <= 1'b0;
            dbg_hits <= '0;
            dbg_misses <= '0;
        end else begin
            if (scrubbing) begin
                flush_idx <= flush_idx + 1'b1;
                if (&flush_idx) scrubbing <= 1'b0;
            end
            if (accept || submit) lookup <= accept;
            if (accept) begin
                set_q <= set_in;
                tile_q <= tile;
                offset_q <= {req_y[3:0], req_x[3:0]};
            end
            if (empty) readers <= '0;
            if (refill) rows[mem_row] <= 1'b1;
            if (last) mem_req <= 1'b0;
            if (submit) begin
                taps[put] <= {index_q, offset_q};
                readers[group_idx] <= 1'b1;
                put <= put + 1'b1;
                recent[set_q] <= way;
                if (hit) dbg_hits <= dbg_hits + 1'b1;
                else begin
                    mem_req <= 1'b1;
                    mem_addr <= tile_q;
                    rows <= '0;
                    reserved <= 1'b1;
                    fill_index <= index_q;
                    fill_tags <= updated;
                    dbg_misses <= dbg_misses + 1'b1;
                end
            end
            read_q <= issue;
            if (issue) begin
                row_q <= rd_row;
                get <= get + 1'b1;
            end
            resp_valid <= read_q;
            if (read_q) begin
                resp_texel  <= row_q[0] ? o0 : e0;
                resp_texel1 <= row_q[0] ? o1 : e1;
                resp_texel2 <= row_q[0] ? e0 : o0;
                resp_texel3 <= row_q[0] ? e1 : o1;
            end
        end
    end
endmodule

// Each tap needs adjacent columns of one 16-texel row. For an odd x,
// the second texel is in the next even column. Read two 15-bit values
// per parity from mixed-width RAM and keep bit 15 of all 16 texels
// together. This keeps both ports within the original 13 M20Ks per row
// bank and removes the two full-row selectors from each read port.
module r3d_tex_rows (
    input  logic         clk, we, re,
    input  logic [9:0]   waddr, raddr,
    input  logic [255:0] wdata,
    input  logic [3:0]   x,
    output logic [15:0]  first, second
);
    (* ramstyle = "M20K, no_rw_check" *) logic [3:0][29:0] even [0:1023], odd [0:1023];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] msb [0:1023];
    wire [119:0] weven, wodd;
    wire [15:0] wmsb;
    for (genvar n = 0; n < 8; ++n) begin : gen_columns
        assign weven[n*15 +: 15] = wdata[n*32 +: 15];
        assign wodd[n*15 +: 15] = wdata[n*32+16 +: 15];
        assign wmsb[2*n +: 2] = {wdata[n*32+31], wdata[n*32+15]};
    end

    wire [2:0] ex = x[3:1] + {2'd0, x[0]};
    logic [29:0] even_q, odd_q;
    logic [15:0] msb_q;
    logic [3:0] x_q;
    logic upper_q;
    always_ff @(posedge clk) begin
        if (we) begin
            even[waddr] <= weven;
            odd[waddr] <= wodd;
            msb[waddr] <= wmsb;
        end
        if (re) begin
            even_q <= even[raddr][ex[2:1]];
            odd_q <= odd[raddr][x[3:2]];
            msb_q <= msb[raddr];
            x_q <= x;
            upper_q <= ex[0];
        end
    end
    wire [14:0] e = upper_q ? even_q[29:15] : even_q[14:0];
    wire [14:0] o = x_q[1] ? odd_q[29:15] : odd_q[14:0];
    assign first  = {msb_q[x_q], x_q[0] ? o : e};
    assign second = {msb_q[x_q + 4'd1], x_q[0] ? e : o};
endmodule
