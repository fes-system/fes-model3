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
    logic [31:0] even_q, odd_q;
    logic odd_first;
    wire [8:0] tag = {1'b1, tile_q[13:10], tile_q[6:3]};
    // Write the tag on allocation. A younger tap for the same set
    // uses the forwarded reservation instead of a colliding RAM read.
    // The data reads below guard both ways that can be in flight.
    logic [6:0] newest;
    logic [13:0] upcoming;
    logic pending;
    wire [17:0] tags = reserved && newest[5:0] == set_q ? fill_tags : tags_q;
    wire hit0 = tags[8:0] == tag;
    wire hit1 = tags[17:9] == tag;
    wire hit = hit0 || hit1;
    assign mem_next = {mem_req && (pending || (lookup && !hit)) && !rst && !flush,
                       pending ? upcoming : tile_q};
    wire way = hit ? hit1 : ~recent[set_q];
    wire [6:0] index_q = {way, set_q};
    wire [17:0] updated = way ? {tag, tags[8:0]} : {tags[17:9], tag};
    wire refill = mem_req && mem_ack && !rst && !flush;
    wire last = refill && (&mem_row);

    // A replacement may not overwrite a way with older queued reads.
    // Each group remembers the last position that references it.
    // The FIFO leaves one position free, so this identity is unique
    // for the lifetime of the entry, including across pointer wrap.
    (* ramstyle = "MLAB, no_rw_check" *) logic [14:0] taps [0:31];
    logic [4:0] put, get;
    logic [15:0] rows;
    logic [15:0] readers;
    wire empty = put == get;
    wire full = put + 1'b1 == get;
    wire [3:0] group_idx = {way, set_q[2:0]};
    wire another = get + 1'b1 != put;
    (* ramstyle = "MLAB, no_rw_check" *) logic [4:0] tail [0:15];
    wire conflict = readers[group_idx];
    // A second miss may reserve its way before the current fill
    // finishes. Issue younger hits into the FIFO in program order.
    wire submit = lookup && !full && (hit || (!pending && !conflict));
    wire allocate = submit && !hit;
    wire accept = req_valid && !busy;
    assign busy = rst || flush || scrubbing || (lookup && !submit);
    wire [6:0] rd_index = taps[get][14:8];
    wire [3:0] rd_row = taps[get][7:4];

    // Read only rows written on earlier clocks, never the active
    // write port of a no_rw_check RAM. Even a one-texel tap reads
    // both banks. Protect the last response until the fill commits.
    // The pending tile cannot read until it becomes the active one.
    // A younger accepted tag also keeps the client waiting, even if
    // it misses. That tag must either submit or be held in lookup.
    wire ready_pair = rows[rd_row] && rows[rd_row + 4'd1];
    wire issue = !empty && (!mem_req ||
                 ((another || lookup || last) &&
                  (rd_index != fill_index || ready_pair) &&
                  (!pending || rd_index != newest)));

    wire [3:0] retiring = {rd_index[6], rd_index[2:0]};
    // A same-group submit always sets the bit, overriding a clear.
    // Its data does not depend on the result of that read.
    wire keep = submit && group_idx == retiring;
    always_ff @(posedge clk) if (submit) tail[group_idx] <= put;

    // Interleave even and odd rows to read both without duplicating
    // storage. An odd starting row needs the next even row.
    wire [2:0] even_row = rd_row[3:1] + {2'd0, rd_row[0]};
    wire [3:0] column = taps[get][3:0];
    r3d_tex_row u_even (
        .clk, .we(refill && !mem_row[0]), .waddr({fill_index, mem_row[3:1]}), .wdata(mem_rdata),
        .re(issue), .raddr({rd_index, even_row}), .column, .pair(even_q)
    );
    r3d_tex_row u_odd (
        .clk, .we(refill && mem_row[0]), .waddr({fill_index, mem_row[3:1]}), .wdata(mem_rdata),
        .re(issue), .raddr({rd_index, rd_row[3:1]}), .column, .pair(odd_q)
    );
    r3d_sdpram #(.WIDTH(18), .DEPTH(64), .RAM_STYLE("M20K, no_rw_check")) u_tags (
        .clk(clk),
        .we(scrubbing || allocate), .waddr(scrubbing ? flush_idx : set_q),
        .wdata(scrubbing ? 18'd0 : updated),
        .re(accept && !(allocate && set_in == set_q)), .raddr(set_in), .rdata(tags_q)
    );

    logic read_q;
    always_ff @(posedge clk) begin
        if (rst || flush) begin
            scrubbing <= 1'b1;
            flush_idx <= '0;
            recent <= '0;
            reserved <= 1'b0;
            readers <= '0;
            pending <= 1'b0;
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
            if (issue && !keep && tail[retiring] == get)
                readers[retiring] <= 1'b0;
            if (refill) rows[mem_row] <= 1'b1;
            if (last) begin
                mem_req <= pending;
                pending <= 1'b0;
                if (pending) begin
                    fill_index <= newest;
                    mem_addr <= upcoming;
                    rows <= '0;
                end
            end
            if (submit) begin
                taps[put] <= {index_q, offset_q};
                readers[group_idx] <= 1'b1;
                put <= put + 1'b1;
                recent[set_q] <= way;
                if (hit) dbg_hits <= dbg_hits + 1'b1;
                else begin
                    newest <= index_q;
                    upcoming <= tile_q;
                    reserved <= 1'b1;
                    if (!mem_req || last) begin
                        mem_req <= 1'b1;
                        mem_addr <= tile_q;
                        fill_index <= index_q;
                        rows <= '0;
                    end else pending <= 1'b1;
                    fill_tags <= updated;
                    dbg_misses <= dbg_misses + 1'b1;
                end
            end
            read_q <= issue;
            if (issue) begin
                odd_first <= rd_row[0];
                get <= get + 1'b1;
            end
            resp_valid <= read_q;
            if (read_q) begin
                {resp_texel,  resp_texel1} <= odd_first ? odd_q : even_q;
                {resp_texel2, resp_texel3} <= odd_first ? even_q : odd_q;
            end
        end
    end
endmodule

// A 2x2 tap uses one even and one odd column in each row. Split the
// columns before writing. Each 120-bit port accepts eight low 15-bit
// fields and reads two at a time. The remaining bit of each texel
// uses a single 16-bit port. No extra cycle or read port is needed.
module r3d_tex_row (
    input  logic         clk, we,
    input  logic [9:0]   waddr,
    input  logic [255:0] wdata,
    input  logic         re,
    input  logic [9:0]   raddr,
    input  logic [3:0]   column,
    output logic [31:0]  pair
);
    (* ramstyle = "M20K, no_rw_check" *) logic [3:0][29:0] even [0:1023];
    (* ramstyle = "M20K, no_rw_check" *) logic [3:0][29:0] odd  [0:1023];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] high [0:1023];

    wire [119:0] even_word, odd_word;
    wire [15:0] high_word;
    for (genvar n = 0; n < 8; n++) begin : gen_columns
        assign even_word[15*n +: 15] = wdata[32*n +: 15];
        assign odd_word[15*n +: 15] = wdata[32*n+16 +: 15];
        assign high_word[2*n] = wdata[32*n+15];
        assign high_word[2*n+1] = wdata[32*n+31];
    end

    wire [2:0] even_x = column[3:1] + {2'd0, column[0]};
    logic [29:0] even_q, odd_q;
    logic [15:0] high_q;
    logic [2:0] ex, ox;
    logic swap;
    always_ff @(posedge clk) begin
        if (we) begin
            even[waddr] <= even_word;
            odd[waddr] <= odd_word;
            high[waddr] <= high_word;
        end
        if (re) begin
            even_q <= even[raddr][even_x[2:1]];
            odd_q <= odd[raddr][column[3:2]];
            high_q <= high[raddr];
            ex <= even_x;
            ox <= column[3:1];
            swap <= column[0];
        end
    end

    wire [15:0] e = {high_q[{ex, 1'b0}], ex[0] ? even_q[29:15] : even_q[14:0]};
    wire [15:0] o = {high_q[{ox, 1'b1}], ox[0] ? odd_q[29:15] : odd_q[14:0]};
    assign pair = swap ? {o, e} : {e, o};
endmodule
