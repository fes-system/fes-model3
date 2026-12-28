// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D VROM texture upload de-swizzler.
// Accepts a single 24-bit VROM word address (0x90000000 texture port),
// parses the packet length/header, de-swizzles 8x8/8x4/8x2 tiled 16-bit and
// byte-replicated 8-bit (odd row-swapped) texture data + mipmap chains via
// pure bit permutations, and writes directly to texture RAM with byte enables.

module r3d_tex_upload (
    input  logic        clk,
    input  logic        rst,

    input  logic        start,
    input  logic [23:0] vrom_word_addr,
    input  logic        direct_en,
    input  logic [31:0] direct_hdr,
    output logic        busy,
    output logic        done,

    // 32-bit VROM read port (hold req/addr stable until ack)
    output logic        vrom_req,
    output logic [23:0] vrom_addr,
    input  logic        vrom_ack,
    input  logic [31:0] vrom_rdata,

    // 16-bit Texture RAM write port with byte enables (no RMW needed)
    output logic        tex_req,
    output logic [21:0] tex_addr,  // {page, y[9:0], x[10:0]}
    output logic [1:0]  tex_be,    // {write_msb, write_lsb}
    output logic [15:0] tex_wdata,
    input  logic        tex_ack
);

    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_RD_LEN   = 3'd1,
        ST_RD_HDR   = 3'd2,
        ST_LVL_INIT = 3'd3,
        ST_PIX_REQ  = 3'd4,
        ST_PIX_WAIT = 3'd5,
        ST_PIX_WR   = 3'd6,
        ST_LVL_NEXT = 3'd7
    } state_t;

    state_t state;
    assign busy = (state != ST_IDLE);

    // Packet metadata
    logic        direct_mode;
    logic [23:0] pkt_base;
    logic [23:0] pkt_num_words;
    logic [23:0] pkt_max_u16;
    logic [23:0] cur_u16_base;

    // Decoded header fields
    logic [10:0] hdr_x;
    logic [9:0]  hdr_y;
    logic        hdr_page;
    logic [11:0] hdr_w;
    logic [11:0] hdr_h;
    logic [7:0]  hdr_type;
    logic        hdr_16bit;
    logic        hdr_wr_msb;
    logic        hdr_wr_lsb;

    // Active mip level state
    logic [3:0]  lvl;
    logic [10:0] lvl_x;
    logic [9:0]  lvl_y;
    logic [11:0] lvl_w;
    logic [11:0] lvl_h;
    logic [3:0]  tile_x;
    logic [3:0]  tile_y;
    logic [11:0] tx_base;
    logic [11:0] ty_base;
    logic [3:0]  xx;
    logic [3:0]  yy;
    logic [23:0] tile_u16_off;
    logic [23:0] tile_step_u16;

    // 1-word VROM read cache
    logic        cache_valid;
    logic [23:0] cache_addr;
    logic [31:0] cache_data;

    // Mipmap base tables (per 2048x1024 page)
    function automatic logic [10:0] mip_x_base(input logic [3:0] l);
        case (l)
            4'd0:  mip_x_base = 11'd0;
            4'd1:  mip_x_base = 11'd1024;
            4'd2:  mip_x_base = 11'd1536;
            4'd3:  mip_x_base = 11'd1792;
            4'd4:  mip_x_base = 11'd1920;
            4'd5:  mip_x_base = 11'd1984;
            4'd6:  mip_x_base = 11'd2016;
            4'd7:  mip_x_base = 11'd2032;
            4'd8:  mip_x_base = 11'd2040;
            4'd9:  mip_x_base = 11'd2044;
            4'd10: mip_x_base = 11'd2046;
            default: mip_x_base = 11'd2047;
        endcase
    endfunction

    function automatic logic [9:0] mip_y_base(input logic [3:0] l);
        case (l)
            4'd0:  mip_y_base = 10'd0;
            4'd1:  mip_y_base = 10'd512;
            4'd2:  mip_y_base = 10'd768;
            4'd3:  mip_y_base = 10'd896;
            4'd4:  mip_y_base = 10'd960;
            4'd5:  mip_y_base = 10'd992;
            4'd6:  mip_y_base = 10'd1008;
            4'd7:  mip_y_base = 10'd1016;
            4'd8:  mip_y_base = 10'd1020;
            4'd9:  mip_y_base = 10'd1022;
            default: mip_y_base = 10'd1023;
        endcase
    endfunction

    // Pure bit-permutation de-swizzle matching Real3D DECODE_8X8 / 8X4 / 8X2
    function automatic logic [5:0] swizzle_idx(
        input logic [3:0] tx_sz,
        input logic [2:0] lx,
        input logic [2:0] ly
    );
        if (tx_sz == 4'd8)
            swizzle_idx = {ly[2:1], lx[2:1], ly[0], ~lx[0]};
        else if (tx_sz == 4'd4)
            swizzle_idx = {1'b0, ly[2:1], lx[1], ly[0], ~lx[0]};
        else
            swizzle_idx = {2'b00, ly[2:0], ~lx[0]};
    endfunction

    // Compute current texel source u16 offset & byte select
    logic [23:0] cur_sidx_u16;
    logic [23:0] cur_vrom_word;
    logic        cur_half_hi;
    logic [10:0] cur_dst_x;
    logic [9:0]  cur_dst_y;

    always_comb begin
        logic [2:0] lx_eff, ly_eff;
        logic [5:0] sidx;
        if (hdr_16bit) begin
            lx_eff = xx[2:0];
            ly_eff = yy[2:0];
            sidx   = swizzle_idx(tile_x, lx_eff, ly_eff);
            cur_sidx_u16 = tile_u16_off + {18'd0, sidx};
        end else begin
            lx_eff = xx[2:0] ^ 3'b001;
            ly_eff = yy[2:0] ^ 3'b001;
            sidx   = swizzle_idx(tile_x, lx_eff, ly_eff);
            cur_sidx_u16 = tile_u16_off + {19'd0, sidx[5:1]};
        end
        cur_vrom_word = pkt_base + (direct_mode ? 24'd0 : 24'd2) + cur_sidx_u16[23:1];
        cur_half_hi   = cur_sidx_u16[0];
        cur_dst_x     = lvl_x + tx_base[10:0] + {7'd0, xx};
        cur_dst_y     = lvl_y + ty_base[9:0]  + {6'd0, yy};
    end

    // Prepare write data & byte enables from cached VROM word
    logic [15:0] sel_u16;
    logic [7:0]  sel_byte;
    always_comb begin
        sel_u16  = cur_half_hi ? cache_data[31:16] : cache_data[15:0];
        sel_byte = (xx[0] == 1'b0) ? sel_u16[15:8] : sel_u16[7:0];
    end

    // Advance (xx, yy, tx_base, ty_base) helper
    logic pixel_last_in_tile;
    logic tile_last_in_lvl;
    assign pixel_last_in_tile = (xx + 4'd1 >= tile_x) && (yy + 4'd1 >= tile_y);
    assign tile_last_in_lvl   = pixel_last_in_tile &&
                                (tx_base + {8'd0, tile_x} >= lvl_w) &&
                                (ty_base + {8'd0, tile_y} >= lvl_h);

    always_ff @(posedge clk) begin
        if (rst) begin
            state         <= ST_IDLE;
            done          <= 1'b0;
            vrom_req      <= 1'b0;
            vrom_addr     <= 24'd0;
            tex_req       <= 1'b0;
            tex_addr      <= 22'd0;
            tex_be        <= 2'b00;
            tex_wdata     <= 16'd0;
            direct_mode   <= 1'b0;
            pkt_base      <= 24'd0;
            pkt_num_words <= 24'd0;
            pkt_max_u16   <= 24'd0;
            cur_u16_base  <= 24'd0;
            hdr_x         <= 11'd0;
            hdr_y         <= 10'd0;
            hdr_page      <= 1'b0;
            hdr_w         <= 12'd0;
            hdr_h         <= 12'd0;
            hdr_type      <= 8'd0;
            hdr_16bit     <= 1'b0;
            hdr_wr_msb    <= 1'b0;
            hdr_wr_lsb    <= 1'b0;
            lvl           <= 4'd0;
            lvl_x         <= 11'd0;
            lvl_y         <= 10'd0;
            lvl_w         <= 12'd0;
            lvl_h         <= 12'd0;
            tile_x        <= 4'd8;
            tile_y        <= 4'd8;
            tx_base       <= 12'd0;
            ty_base       <= 12'd0;
            xx            <= 4'd0;
            yy            <= 4'd0;
            tile_u16_off  <= 24'd0;
            tile_step_u16 <= 24'd0;
            cache_valid   <= 1'b0;
            cache_addr    <= 24'd0;
            cache_data    <= 32'd0;
        end else begin
            done <= 1'b0;
            unique case (state)
                ST_IDLE: begin
                    vrom_req <= 1'b0;
                    tex_req  <= 1'b0;
                    if (start) begin
                        direct_mode <= direct_en;
                        pkt_base    <= vrom_word_addr;
                        cache_valid <= 1'b0;
                        if (direct_en) begin
                            logic [7:0]  tcode;
                            logic [11:0] w0, h0;
                            pkt_num_words <= 24'd0;
                            pkt_max_u16   <= 24'hFF_FFFF;
                            hdr_x         <= {direct_hdr[5:0], 5'b00000};
                            hdr_y         <= {direct_hdr[11:7], 5'b00000};
                            w0            = 12'd32 << direct_hdr[16:14];
                            h0            = 12'd32 << direct_hdr[19:17];
                            hdr_w         <= w0;
                            hdr_h         <= h0;
                            hdr_page      <= direct_hdr[20];
                            hdr_wr_lsb    <= direct_hdr[21];
                            hdr_wr_msb    <= direct_hdr[22];
                            hdr_16bit     <= direct_hdr[23];
                            tcode         = direct_hdr[31:24];
                            hdr_type      <= tcode;
                            cur_u16_base  <= 24'd0;
                            if (tcode == 8'h00 || tcode == 8'h01) begin
                                lvl   <= 4'd0;
                                lvl_x <= {direct_hdr[5:0], 5'b00000};
                                lvl_y <= {direct_hdr[11:7], 5'b00000};
                                lvl_w <= w0;
                                lvl_h <= h0;
                                state <= ST_LVL_INIT;
                            end else if (tcode == 8'h02) begin
                                lvl   <= 4'd0;
                                lvl_w <= w0;
                                lvl_h <= h0;
                                state <= ST_LVL_NEXT;
                            end else begin
                                done  <= 1'b1;
                                state <= ST_IDLE;
                            end
                        end else begin
                            vrom_req  <= 1'b1;
                            vrom_addr <= vrom_word_addr;
                            state     <= ST_RD_LEN;
                        end
                    end
                end

                ST_RD_LEN: begin
                    if (vrom_ack) begin
                        logic [23:0] nwords;
                        // Step 1.0 packet length: (2 + vrom[addr]/2) / 4
                        nwords = (24'd2 + vrom_rdata[24:1]) >> 2;
                        if (nwords < 24'd2 || (pkt_base + nwords) > 24'h80_0000) begin
                            vrom_req <= 1'b0;
                            done     <= 1'b1;
                            state    <= ST_IDLE;
                        end else begin
                            pkt_num_words <= nwords;
                            pkt_max_u16   <= (nwords - 24'd2) << 1;
                            vrom_addr     <= pkt_base + 24'd1;
                            state         <= ST_RD_HDR;
                        end
                    end
                end

                ST_RD_HDR: begin
                    if (vrom_ack) begin
                        logic [7:0]  tcode;
                        logic [11:0] w0, h0;
                        vrom_req   <= 1'b0;
                        hdr_x      <= {vrom_rdata[5:0], 5'b00000};
                        hdr_y      <= {vrom_rdata[11:7], 5'b00000};
                        w0         = 12'd32 << vrom_rdata[16:14];
                        h0         = 12'd32 << vrom_rdata[19:17];
                        hdr_w      <= w0;
                        hdr_h      <= h0;
                        hdr_page   <= vrom_rdata[20];
                        hdr_wr_lsb <= vrom_rdata[21];
                        hdr_wr_msb <= vrom_rdata[22];
                        hdr_16bit  <= vrom_rdata[23];
                        tcode      = vrom_rdata[31:24];
                        hdr_type   <= tcode;
                        cur_u16_base <= 24'd0;

                        if (tcode == 8'h00 || tcode == 8'h01) begin
                            lvl   <= 4'd0;
                            lvl_x <= {vrom_rdata[5:0], 5'b00000};
                            lvl_y <= {vrom_rdata[11:7], 5'b00000};
                            lvl_w <= w0;
                            lvl_h <= h0;
                            state <= ST_LVL_INIT;
                        end else if (tcode == 8'h02) begin
                            lvl   <= 4'd0;
                            lvl_w <= w0;
                            lvl_h <= h0;
                            state <= ST_LVL_NEXT;
                        end else begin
                            // 0x80 gamma table / unknown: no-op
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end
                    end
                end

                ST_LVL_INIT: begin
                    logic [3:0] tx_s, ty_s;
                    logic [7:0] tprod;
                    tx_s  = (lvl_w >= 12'd8) ? 4'd8 : lvl_w[3:0];
                    ty_s  = (lvl_h >= 12'd8) ? 4'd8 : lvl_h[3:0];
                    tprod = {4'd0, tx_s} * {4'd0, ty_s};
                    tile_x        <= tx_s;
                    tile_y        <= ty_s;
                    tile_step_u16 <= hdr_16bit ? {16'd0, tprod} : ((tprod <= 8'd1) ? 24'd1 : {17'd0, tprod[7:1]});
                    tx_base       <= 12'd0;
                    ty_base       <= 12'd0;
                    xx            <= 4'd0;
                    yy            <= 4'd0;
                    tile_u16_off  <= cur_u16_base;
                    state         <= ST_PIX_REQ;
                end

                ST_PIX_REQ: begin
                    if (!hdr_16bit && !hdr_wr_lsb && !hdr_wr_msb) begin
                        // Byte-selects both off: skip write cleanly.
                        state <= ST_PIX_WR;
                    end else if (cur_sidx_u16 >= pkt_max_u16) begin
                        // Guard against truncated packet.
                        state <= ST_LVL_NEXT;
                    end else if (cache_valid && (cache_addr == cur_vrom_word)) begin
                        state <= ST_PIX_WR;
                    end else begin
                        vrom_req  <= 1'b1;
                        vrom_addr <= cur_vrom_word;
                        state     <= ST_PIX_WAIT;
                    end
                end

                ST_PIX_WAIT: begin
                    if (vrom_ack) begin
                        vrom_req    <= 1'b0;
                        cache_valid <= 1'b1;
                        cache_addr  <= cur_vrom_word;
                        cache_data  <= vrom_rdata;
                        state       <= ST_PIX_WR;
                    end
                end

                ST_PIX_WR: begin
                    if (!tex_req) begin
                        if (!hdr_16bit && !hdr_wr_lsb && !hdr_wr_msb) begin
                            // Skip write, advance pixel immediately.
                            if (tile_last_in_lvl) begin
                                cur_u16_base <= tile_u16_off + tile_step_u16;
                                state        <= ST_LVL_NEXT;
                            end else begin
                                if (xx + 4'd1 >= tile_x) begin
                                    xx <= 4'd0;
                                    if (yy + 4'd1 >= tile_y) begin
                                        yy           <= 4'd0;
                                        tile_u16_off <= tile_u16_off + tile_step_u16;
                                        if (tx_base + {8'd0, tile_x} >= lvl_w) begin
                                            tx_base <= 12'd0;
                                            ty_base <= ty_base + {8'd0, tile_y};
                                        end else begin
                                            tx_base <= tx_base + {8'd0, tile_x};
                                        end
                                    end else begin
                                        yy <= yy + 4'd1;
                                    end
                                end else begin
                                    xx <= xx + 4'd1;
                                end
                                state <= ST_PIX_REQ;
                            end
                        end else begin
                            tex_req   <= 1'b1;
                            tex_addr  <= {hdr_page, cur_dst_y, cur_dst_x};
                            tex_be    <= hdr_16bit ? 2'b11 : {hdr_wr_msb, hdr_wr_lsb};
                            tex_wdata <= hdr_16bit ? sel_u16 : {sel_byte, sel_byte};
                        end
                    end else if (tex_ack) begin
                        tex_req <= 1'b0;
                        if (tile_last_in_lvl) begin
                            cur_u16_base <= tile_u16_off + tile_step_u16;
                            state        <= ST_LVL_NEXT;
                        end else begin
                            if (xx + 4'd1 >= tile_x) begin
                                xx <= 4'd0;
                                if (yy + 4'd1 >= tile_y) begin
                                    yy           <= 4'd0;
                                    tile_u16_off <= tile_u16_off + tile_step_u16;
                                    if (tx_base + {8'd0, tile_x} >= lvl_w) begin
                                        tx_base <= 12'd0;
                                        ty_base <= ty_base + {8'd0, tile_y};
                                    end else begin
                                        tx_base <= tx_base + {8'd0, tile_x};
                                    end
                                end else begin
                                    yy <= yy + 4'd1;
                                end
                            end else begin
                                xx <= xx + 4'd1;
                            end
                            state <= ST_PIX_REQ;
                        end
                    end
                end

                ST_LVL_NEXT: begin
                    if (hdr_type == 8'h01 || lvl >= 4'd10 || lvl_w < 12'd4 || lvl_h < 12'd4 || cur_u16_base >= pkt_max_u16) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        logic [3:0] nl;
                        nl    = lvl + 4'd1;
                        lvl   <= nl;
                        lvl_x <= mip_x_base(nl) + (hdr_x >> nl);
                        lvl_y <= mip_y_base(nl) + (hdr_y >> nl);
                        lvl_w <= lvl_w >> 1;
                        lvl_h <= lvl_h >> 1;
                        state <= ST_LVL_INIT;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
