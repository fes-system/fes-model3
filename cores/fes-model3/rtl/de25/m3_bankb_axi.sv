// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room DE25-Nano LPDDR4 Bank B 256-bit AXI4 memory bridge & arbiter.
// M4c-1 upgrades:
//   - Decoupled AXI4 Read (AR/R) and Write (AW/W/B) engines
//   - 16-entry posted Write FIFO with per-class & per-slot RAW hazard guards
//   - Four 3D framebuffer slots (0x01C0_0000..0x01FF_FFFF)
//     plus separate depth/stencil buffer (0x0180_0000..0x019F_FFFF)
//   - 16-beat 256-bit bulk clear bursts (1,488 fb_col / 1,488 fb_ds bursts)
//   - 64 aligned 16x8 depth/stencil tiles and 16x16 texture refills
//   - 16 KiB geometry read cache with posted-write invalidation
//   - 32 KiB M20K Tilegen read cache with posted-write invalidation
//   - 16 KiB two-way sound cache with posted byte updates
//   - 16-beat (128 px / 512 B) burst fb_scan read buffer (60 Hz scanout)
//
// Bank B 29-bit address map (zero-extended to 30-bit EMIF address):
//   0x0000_0000 (  8 MiB): Main RAM (sys_mem reg 0, BE64 <-> LE64 swapped)
//   0x0080_0000 (  8 MiB): Fixed CROM (sys_mem reg 1, guest R/O)
//   0x0100_0000 (128 KiB): Backup RAM (sys_mem reg 3, BE64 <-> LE64 swapped)
//   0x0102_0000 (128 KiB): 315-5881 Security RAM (sys_mem reg 3, BE64 <-> LE64 swapped)
//   0x0140_0000 (  1 MiB): Tilegen VRAM (tg_vram, LE32)
//   0x0150_0000 (128 KiB): Tilegen Palette (tg_pal, LE32)
//   0x0180_0000 (  2 MiB): Real3D Depth/Stencil (16x8 tiles, 4 B/px)
//   0x01C0_0000 (  4 MiB): Real3D Color FB (4x1 MiB, 4 B/px)
//   0x0200_0000 (  4 MiB): Real3D cull_lo (r3d_mem reg 0, LE32)
//   0x0240_0000 (  1 MiB): Real3D cull_hi (r3d_mem reg 1, LE32)
//   0x0280_0000 (  4 MiB): Real3D poly_ram (r3d_mem reg 2, LE32)
//   0x02C0_0000 (  1 MiB): Real3D tex_fifo (r3d_mem reg 4, LE32)
//   0x02E0_0000 (  2 MiB): Real3D upd_log  (r3d_mem reg 5, LE32)
//   0x0300_0000 (  8 MiB): Real3D Texture RAM (tex_wr 16b / tc_mem 16x256b)
//   0x0380_0000 (  1 MiB): Real3D triangle overflow (8192 x 128 B)
//   0x0400_0000 ( 32 MiB): Real3D VROM low  (r3d_mem reg 3, [23]==0, guest R/O)
//   0x1000_0000 ( 32 MiB): Real3D VROM high (r3d_mem reg 3, [23]==1 & cfg_vrom64=1, guest R/O)
//   0x0600_0000 (  1 MiB): Sound Master SCSP RAM (snd_mem reg 0, BE16 <-> LE16)
//   0x0610_0000 (  1 MiB): Sound Slave  SCSP RAM (snd_mem reg 1, BE16 <-> LE16)
//   0x0620_0000 (512 KiB): Sound 68K Program ROM (snd_mem reg 2, guest R/O)
//   0x0628_0000 (128 KiB): DSB2 68K Program ROM (snd_mem reg 4, guest R/O)
//   0x062A_0000 (128 KiB): DSB2 Work RAM (snd_mem reg 5)
//   0x1200_0000 ( 32 MiB): DSB2 Layer II ROM (snd_mem regs 6, 7, guest R/O)
//   0x0700_0000 ( 16 MiB): Sound Sample ROM (snd_mem reg 3, guest R/O)
//   0x0800_0000 (128 MiB): Banked CROM (sys_mem reg 2, guest R/O)

module m3_bankb_axi (
    input  logic         clk,
    input  logic         rst,
    input  logic         guest_rst,
    input  logic         memory_ready,
    input  logic         cfg_vrom64 = 1'b0,
    output logic         axi_fault,
    output logic         axi_idle,

    // model3_sys: 64-bit BE system memory
    input  logic         sys_mem_req,
    input  logic         sys_mem_we,
    input  logic [1:0]   sys_mem_region,
    input  logic [23:0]  sys_mem_addr,
    input  logic [7:0]   sys_mem_be,
    input  logic [63:0]  sys_mem_wdata,
    output logic         sys_mem_ack,
    output logic [255:0] sys_mem_line,

    // model3_sys: 32-bit LE Real3D memory
    input  logic         r3d_mem_req,
    input  logic         r3d_mem_we,
    input  logic [2:0]   r3d_mem_region,
    input  logic [23:0]  r3d_mem_addr,
    input  logic [3:0]   r3d_mem_be,
    input  logic [63:0]  r3d_mem_wdata,
    output logic         r3d_mem_ack,
    output logic [63:0]  r3d_mem_rdata,

    // model3_sys: Texture RAM write (16b) & refill read (16x256b)
    input  logic         tex_req,
    input  logic [21:0]  tex_addr,
    input  logic [15:0]  tex_wdata,
    input  logic [1:0]   tex_be,
    output logic         tex_ack,

    input  logic         tri_wr_req,
    input  logic [14:0]  tri_wr_addr,
    input  logic [255:0] tri_wr_data,
    output logic         tri_wr_grant,
    output logic [5:0]   tri_wr_pending,
    input  logic         tri_rd_req,
    input  logic [12:0]  tri_rd_addr,
    input  logic         tri_rd_four,
    output logic         tri_rd_valid,
    output logic [255:0] tri_rd_data,
    output logic         tri_rd_last,

    input  logic         tc_mem_req,
    input  logic [13:0]  tc_mem_addr,
    input  logic [14:0]  tc_mem_next,
    output logic         tc_mem_ack,
    output logic [3:0]   tc_mem_row,
    output logic [255:0] tc_mem_rdata,

    // model3_sys: Real3D internal framebuffer R/W/scanout/bulk-clear/sync
    input  logic         fb_rd_req,
    input  logic         fb_rd_need_rgba,
    input  logic [17:0]  fb_rd_addr,
    output logic         fb_rd_ack,
    output logic [31:0]  fb_rd_rgba,
    output logic [31:0]  fb_rd_depth,
    output logic [7:0]   fb_rd_stencil,

    input  logic         fb_wr_req,
    input  logic [17:0]  fb_wr_addr,
    input  logic         fb_wr_rgba_we,
    input  logic [31:0]  fb_wr_rgba,
    input  logic         fb_wr_mark,
    input  logic         fb_wr_ds_we,
    input  logic [31:0]  fb_wr_depth,
    input  logic [7:0]   fb_wr_stencil,
    output logic         fb_wr_ack,

    // Colour fills cover [left, right) x [top, bottom) before
    // geometry. A depth clear always covers the entire surface.
    input  logic         fb_clr_req,
    input  logic         fb_clr_is_fb,
    input  logic [8:0]   fb_clr_left,
    input  logic [8:0]   fb_clr_right,
    input  logic [8:0]   fb_clr_top,
    input  logic [8:0]   fb_clr_bottom,
    input  logic [31:0]  fb_clr_rgba,
    output logic         fb_clr_ack,
    input  logic         fb_frame_start,
    input  logic         fb_frame_done,
    input  logic         fb_scan_sof,
    input  logic [3:0]   tg_live_order,
    input  logic [3:0]   fb_frame_order,
    input  logic         fb_pending,
    output logic [3:0]   tg_scan_order,
    input  logic         fb_flush,
    input  logic         fb_vblank,
    output logic         fb_scan_ready,
    output logic         fb_scan_fresh,

    input  logic         fb_scan_req,
    input  logic [17:0]  fb_scan_addr,
    output logic         fb_scan_ack,
    output logic [31:0]  fb_scan_rgba,
    output logic         fb_scan_mark,

    // model3_sys: Tilegen VRAM (1 MiB) & Palette (128 KiB)
    input  logic         tg_snapshot_req,
    output logic         tg_snapshot_ack,
    input  logic         tg_vram_scan,
    input  logic         tg_vram_req,
    input  logic         tg_vram_we,
    input  logic [17:0]  tg_vram_addr,
    input  logic [3:0]   tg_vram_be,
    input  logic [31:0]  tg_vram_wdata,
    output logic         tg_vram_ack,
    output logic [31:0]  tg_vram_rdata,

    input  logic         tg_pal_req,
    input  logic         tg_pal_we,
    input  logic [14:0]  tg_pal_addr,
    input  logic [3:0]   tg_pal_be,
    input  logic [31:0]  tg_pal_wdata,
    output logic         tg_pal_ack,
    output logic [31:0]  tg_pal_rdata,

    // Snoop writes into on-chip Tilegen Palette shadow RAM for loader writes/clears
    output logic         tg_pal_snoop_we,
    output logic [14:0]  tg_pal_snoop_addr,
    output logic [1:0]   tg_pal_snoop_be,
    output logic [15:0]  tg_pal_snoop_wdata,

    // Sound board 16-bit memory port. Regions 0..3 serve the SCSP board.
    // Regions 4..7 select the DSB2 program, work RAM and two ROM banks.
    input  logic         snd_mem_req,
    input  logic         snd_mem_we,
    input  logic [2:0]   snd_mem_region,
    input  logic [23:1]  snd_mem_addr,
    input  logic [1:0]   snd_mem_be,
    input  logic [15:0]  snd_mem_wdata,
    output logic         snd_mem_ack,
    output logic [15:0]  snd_mem_rdata,

    // Host Avalon-MM loader port (32-bit word or 32-byte zero-clear beat)
    input  logic         ldr_req,
    input  logic         ldr_we,
    input  logic         ldr_clear_beat,
    input  logic [28:2]  ldr_addr,
    input  logic [3:0]   ldr_be,
    input  logic [31:0]  ldr_wdata,
    output logic         ldr_started,
    output logic         ldr_ack,
    output logic [31:0]  ldr_rdata,

    // 256-bit AXI4 master interface (LPDDR4 Bank B, 288 MiB active window)
    output logic [28:0]  axi_awaddr,
    output logic [7:0]   axi_awlen,
    output logic         axi_awvalid,
    input  logic         axi_awready,
    output logic [255:0] axi_wdata,
    output logic [31:0]  axi_wstrb,
    output logic         axi_wlast,
    output logic         axi_wvalid,
    input  logic         axi_wready,
    input  logic         axi_bvalid,
    input  logic [1:0]   axi_bresp,
    output logic         axi_bready,

    output logic [28:0]  axi_araddr,
    output logic [7:0]   axi_arlen,
    output logic         axi_arvalid,
    input  logic         axi_arready,
    input  logic [255:0] axi_rdata,
    input  logic [1:0]   axi_rresp,
    input  logic         axi_rlast,
    input  logic         axi_rvalid,
    output logic         axi_rready
);

    // -------------------------------------------------------------------------
    // Helper functions
    // -------------------------------------------------------------------------
    function automatic logic [63:0] swap64(input logic [63:0] v);
        swap64 = {v[7:0], v[15:8], v[23:16], v[31:24],
                  v[39:32], v[47:40], v[55:48], v[63:56]};
    endfunction

    function automatic logic [7:0] swap8(input logic [7:0] b);
        swap8 = {b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]};
    endfunction

    function automatic logic [63:0] ext_sys64(input logic [255:0] beat, input logic [1:0] lane);
        ext_sys64 = swap64(beat[lane * 64 +: 64]);
    endfunction

    function automatic logic [31:0] ext_w32(input logic [255:0] beat, input logic [2:0] lane);
        ext_w32 = beat[lane * 32 +: 32];
    endfunction

    // A passing z is non-negative or signed zero. The multiplier
    // flushes subnormals, leaving payload 1 available for minus zero.
    // The rasterizer only writes the line-of-sight bit of the stencil.
`ifdef VERILATOR
    always_ff @(posedge clk) begin
        if (!rst && !guest_rst && fb_wr_req && fb_wr_ds_we) begin
            if ((fb_wr_depth[31] && |fb_wr_depth[30:0]) ||
                fb_wr_depth == 32'd1 || |fb_wr_stencil[6:0])
                $fatal(1, "Unrepresentable Real3D depth/stencil write");
        end
    end
`endif
    function automatic logic [31:0] pack_ds(input logic [31:0] z, input logic los);
        pack_ds = {los, z[31] ? 31'd1 : z[30:0]};
    endfunction

    function automatic logic [39:0] unpack_ds(input logic [31:0] word);
        unpack_ds = {word[31], 7'd0, word[30:0] == 31'd1 ? 32'h8000_0000 : {1'b0, word[30:0]}};
    endfunction

    function automatic logic [39:0] ext_ds(input logic [255:0] beat, input logic [2:0] lane);
        ext_ds = unpack_ds(beat[lane * 32 +: 32]);
    endfunction

    function automatic logic [1:0] pick_free_slot(input logic [3:0] used);
        if (!used[0]) return 2'd0;
        if (!used[1]) return 2'd1;
        if (!used[2]) return 2'd2;
        return 2'd3;
    endfunction

    // -------------------------------------------------------------------------
    // Write tracking classes
    // -------------------------------------------------------------------------
    localparam logic [3:0] CLS_SYS    = 4'd0;
    localparam logic [3:0] CLS_R3D    = 4'd1;
    localparam logic [3:0] CLS_TEX    = 4'd2;
    localparam logic [3:0] CLS_FB_DS  = 4'd3;
    localparam logic [3:0] CLS_FB_COL = 4'd4;
    localparam logic [3:0] CLS_TGV    = 4'd5;
    localparam logic [3:0] CLS_TGP    = 4'd6;
    localparam logic [3:0] CLS_SND    = 4'd7;
    localparam logic [3:0] CLS_LDR    = 4'd8;
    localparam logic [3:0] CLS_LOG    = 4'd9;
    localparam logic [3:0] CLS_TRI    = 4'd10;
    localparam logic [7:0] TRI_BASE   = 8'h38;  // 1 MiB, immediately above texture RAM

    // -------------------------------------------------------------------------
    // A draw and the live tile layers for that draw reach the display
    // at different times. Wait for two starts of active guest video,
    // counting from the command flush, including time in the renderer.
    logic [1:0] scan_slot, work_slot;
    logic [1:0] done_slot [0:2], done_count;
    logic [2:0] done_wait [0:2], flush_wait, work_wait;
    logic scan_has_frame, was_blank;
    wire active_edge = was_blank && !fb_vblank;

    // Bits [2:1] count down two active edges. A slow camera change
    // can span a second guest tick before its background arrives.
    // If the next command misses edge two, bit 0 holds the image
    // through that field. Always release on edge three, even at idle.
    function automatic logic [2:0] advance(input logic [2:0] wait_bits);
        if (active_edge)
            return {1'b0, wait_bits[2], wait_bits[1] && wait_bits[0] && !fb_flush};
        if (fb_flush && wait_bits[1])
            return {wait_bits[2:1], 1'b0};
        return wait_bits;
    endfunction

    // Newest completion in entry 0. Keep all three until a scan takes
    // the oldest, or a new draw needs the slot. Neither a completion
    // nor a guest raster edge may change a scan already in progress.
    wire [1:0] head_slot = done_count == 3 ? done_slot[2] :
                           done_count == 2 ? done_slot[1] :
                           done_count == 1 ? done_slot[0] : work_slot;
    wire [2:0] head_wait = done_count == 3 ? done_wait[2] :
                           done_count == 2 ? done_wait[1] :
                           done_count == 1 ? done_wait[0] : work_wait;
    // A request may be pending before the head becomes eligible. Report
    // eligibility continuously, and consume only at the actual scan start.
    assign fb_scan_ready = (done_count != 0 || fb_frame_done) &&
                           advance(head_wait) == 0 && !guest_rst && memory_ready && !rst;
    assign fb_scan_fresh = fb_scan_sof && fb_scan_ready;
    wire [1:0] next_scan = fb_scan_fresh ? head_slot : scan_slot;
    wire pop = fb_scan_fresh || (fb_frame_start && done_count == 3);
    wire [1:0] next_count = done_count + 2'(fb_frame_done) - 2'(pop);

    // Four bits select which tile planes appear above the 3D image.
    // Carry them with the surface, even on a completion at scan start.
    logic frame_open;
    logic [3:0] work_order, field_order;
    logic [3:0] slot_order [0:3];
    always_ff @(posedge clk) begin
        if (rst || guest_rst || !memory_ready) begin
            work_order    <= '0;
            field_order   <= '0;
            tg_scan_order <= '0;
        end else begin
            if (fb_frame_start) work_order <= fb_frame_order;
            if (fb_frame_done)  slot_order[work_slot] <= work_order;
            if (active_edge)    field_order <= tg_live_order;
            if (fb_scan_sof) begin
                if (fb_scan_fresh)
                    tg_scan_order <= done_count == 0 ? work_order : slot_order[head_slot];
                else if (!scan_has_frame)
                    tg_scan_order <= tg_live_order;
                // Tile-only updates advance at guest field boundaries
                // when no submitted scene is waiting or in flight.
                else if (done_count == 0 && !frame_open && !fb_frame_start && !fb_pending &&
                         !fb_flush && flush_wait == 0)
                    tg_scan_order <= active_edge ? tg_live_order : field_order;
            end
        end
    end

    // At draw start the scan and at most two waiting surfaces are
    // reserved. A scan on the same clock frees its old slot immediately.
    wire [3:0] reserved = (4'b1 << next_scan) |
                          ({3'd0, next_count >= 1} << done_slot[0]) |
                          ({3'd0, next_count >= 2} << done_slot[1]);

    always_ff @(posedge clk) begin
        if (rst || guest_rst || !memory_ready) begin
            was_blank      <= 1'b0;
            scan_slot      <= 2'd0;
            scan_has_frame <= 1'b0;
            done_count     <= 2'd0;
            flush_wait      <= 3'd0;
            work_wait       <= 3'd0;
            for (int i = 0; i < 3; ++i) begin
                done_slot[i] <= 2'd0;
                done_wait[i] <= 3'd0;
            end
        end else begin
            was_blank  <= fb_vblank;
            scan_slot  <= next_scan;
            done_count <= next_count;
            if (fb_scan_fresh) scan_has_frame <= 1'b1;
            flush_wait <= fb_flush ? 3'b111 : advance(flush_wait);
            work_wait <= advance(fb_frame_start ? flush_wait : work_wait);
            if (fb_frame_done) done_slot[0] <= work_slot;
            done_wait[0] <= advance(fb_frame_done ? work_wait : done_wait[0]);
            for (int i = 1; i < 3; ++i) begin
                if (fb_frame_done) done_slot[i] <= done_slot[i-1];
                done_wait[i] <= advance(fb_frame_done ? done_wait[i-1] : done_wait[i]);
            end
        end
    end

    // -------------------------------------------------------------------------
    // Region address translation
    // -------------------------------------------------------------------------
    logic [27:0] sys_byte_addr;
    always_comb begin
        unique case (sys_mem_region)
            2'd0:    sys_byte_addr = {5'b0000_0, sys_mem_addr[19:0], 3'b000};
            2'd1:    sys_byte_addr = {5'b0000_1, sys_mem_addr[19:0], 3'b000};
            2'd2:    sys_byte_addr = {1'b1, sys_mem_addr[23:0], 3'b000};
            default: sys_byte_addr = {10'b0001_0000_00, sys_mem_addr[14:0], 3'b000};
        endcase
    end
    wire sys_ro = (sys_mem_region == 2'd1) || (sys_mem_region == 2'd2);

    logic [28:0] r3d_byte_addr;
    always_comb begin
        unique case (r3d_mem_region)
            3'd0:    r3d_byte_addr = {7'b0_0010_00, r3d_mem_addr[19:0], 2'b00};
            3'd1:    r3d_byte_addr = {9'b0_0010_0100, r3d_mem_addr[17:0], 2'b00};
            3'd2:    r3d_byte_addr = {7'b0_0010_10, r3d_mem_addr[19:0], 2'b00};
            3'd3:    r3d_byte_addr = (cfg_vrom64 && r3d_mem_addr[23])
                                   ? {4'b1_000, r3d_mem_addr[22:0], 2'b00}
                                   : {4'b0_010, r3d_mem_addr[22:0], 2'b00};
            3'd5:    r3d_byte_addr = {8'b0_0010_111, r3d_mem_addr[18:0], 2'b00};
            default: r3d_byte_addr = {9'b0_0010_1100, r3d_mem_addr[17:0], 2'b00};
        endcase
    end
    wire r3d_ro = (r3d_mem_region == 3'd3);

    // Store each 16x16 tile contiguously. The upload port is still
    // linear and byte-enabled. The two pages occupy the same 8 MiB.
    wire [27:0] tex_byte_addr      = {5'b0011_0, tex_addr[21:15], tex_addr[10:4],
                                      tex_addr[14:11], tex_addr[3:0], 1'b0};
    wire [27:0] tc_byte_addr       = {5'b0011_0, tc_mem_addr, 9'd0};
    // Keep the 496-pixel linear port and colour buffer. Store depth and
    // stencil as 31x48 tiles of 16x8, one aligned 16-beat burst per tile.
    // Split q = pixel/16 into base-32 digits a,b,c. Since 32 = 31+1,
    // q = 31 * (33*a + b) + (a + b + c). The digit sum is at most
    // 77, so two comparisons suffice to finish both the quotient
    // (row) and the remainder (tile column) without using a DSP.
    function automatic logic [17:0] depth_pixel(input logic [17:0] pixel);
        logic [6:0] sum;
        logic [1:0] carry;
        logic [8:0] y;
        logic [4:0] col;
        logic [10:0] tile;
        sum = {3'd0, pixel[17:14]} + {2'd0, pixel[13:9]} + {2'd0, pixel[8:4]};
        carry = sum >= 7'd62 ? 2'd2 : {1'b0, sum >= 7'd31};
        y = pixel[17:9] + {5'd0, pixel[17:14]} + {7'd0, carry};
        col = sum[4:0] + {3'd0, carry};
        tile = {y[8:3], col} - {5'b0, y[8:3]};
        depth_pixel = {tile, y[2:0], pixel[3:0]};
    endfunction
    function automatic logic [5:0] depth_index(input logic [17:0] pixel);
        depth_index = pixel[12:7] ^ {pixel[14:13], 4'd0};
    endfunction
    function automatic logic [9:0] depth_beat(input logic [17:0] pixel);
        depth_beat = {depth_index(pixel), pixel[6:3]};
    endfunction

    wire [17:0] ds_read = depth_pixel(fb_rd_addr);
    wire [17:0] ds_write = depth_pixel(fb_wr_addr);
    wire [27:0] fb_wr_ds_byte      = {8'h18, ds_write, 2'b00};
    wire [27:0] fb_wr_col_byte     = {6'b0001_11, work_slot, fb_wr_addr, 2'b00};
    wire [27:0] fb_sc_burst_byte   = {6'b0001_11, scan_slot, fb_scan_addr[17:7], 9'd0};
    wire [27:0] tgv_byte_addr      = {8'b0001_0100, tg_vram_addr, 2'b00};
    wire [27:0] tgp_byte_addr      = {11'b0001_0101_000, tg_pal_addr, 2'b00};

    logic [28:0] snd_byte_addr;
    always_comb begin
        unique case (snd_mem_region)
            3'd0, 3'd1: snd_byte_addr = {8'h30, snd_mem_region[0], snd_mem_addr[19:1], 1'b0};
            3'd2:       snd_byte_addr = {10'h0c4, snd_mem_addr[18:1], 1'b0};
            3'd3:       snd_byte_addr = {5'h07, snd_mem_addr[23:1], 1'b0};
            3'd4, 3'd5: snd_byte_addr = {11'h18a, snd_mem_region[0], snd_mem_addr[16:1], 1'b0};
            default:    snd_byte_addr = {4'h9, snd_mem_region[0], snd_mem_addr[23:1], 1'b0};
        endcase
    end
    wire snd_ro = snd_mem_region[1] || snd_mem_region == 3'd4;

    // -------------------------------------------------------------------------
    // 1-line (32-byte) coherent read-hit buffers
    // -------------------------------------------------------------------------
    logic         sys_buf_v, fbc_buf_v;
    logic [27:5]  sys_buf_tag, fbc_buf_tag;
    logic [255:0] sys_buf_data, fbc_buf_data;
    // Register the selected lane with the response. A hit keeps the
    // stored beat and a miss replaces it on the acknowledgement edge.
    logic [2:0] col_return_lane;
    assign fb_rd_rgba = ext_w32(fbc_buf_data, col_return_lane);

    // The full line stays stable from the registered read acknowledgement
    // until the next system read. No other client overwrites sys_buf_data.
    // Present bytes in ascending address order from the MSB as on the PPC.
    assign sys_mem_line = {ext_sys64(sys_buf_data, 2'd0), ext_sys64(sys_buf_data, 2'd1),
                           ext_sys64(sys_buf_data, 2'd2), ext_sys64(sys_buf_data, 2'd3)};

    // -------------------------------------------------------------------------
    // Sixty-four direct-mapped depth tiles with eight independently
    // writable lanes per beat for single-pixel write-through updates.
    (* ramstyle = "MLAB, no_rw_check" *) logic [20:0] fbds_tag [0:63];
    logic [63:0] fbds_valid;

    logic [255:0] fbds_q;
    logic [20:0] fbds_tag_q, fbds_update_tag_q;
    // The second registered tag read port lets a posted write check its
    // resident line in parallel with a new fragment's depth lookup.
    logic [5:0]  fbds_update_index;

    logic        fbds_rd_en, fbds_checked, fbds_line_valid;
    logic        fbds_prefix, fbds_prefix_q, ds_replied, ds_fill_error;
    logic [9:0]  fbds_rd_set, fbds_wr_set;
    logic [7:0]  fbds_wr_en;
    logic        fbds_wr_tag_en;
    logic [20:0] fbds_wr_tag_d;
    logic [255:0] fbds_wr_data;

    for (genvar n = 0; n < 8; n++) begin : gen_fbds_lane
        (* ramstyle = "M20K, no_rw_check" *) logic [31:0] data [0:1023];
        always_ff @(posedge clk) begin
            if (fbds_wr_en[n]) data[fbds_wr_set] <= fbds_wr_data[32*n +: 32];
            if (fbds_rd_en) fbds_q[32*n +: 32] <= data[fbds_rd_set];
        end
    end
    always_ff @(posedge clk) begin
        if (fbds_wr_tag_en) fbds_tag[fbds_wr_set[9:4]] <= fbds_wr_tag_d;
        fbds_update_tag_q <= fbds_tag[fbds_update_index];
        if (fbds_rd_en && !fbds_prefix) fbds_tag_q <= fbds_tag[fbds_rd_set[9:4]];
    end

    // -------------------------------------------------------------------------
    // Keep scanout in rows 0..15. The other rows in the same seven
    // M20Ks hold prefetched system lines. Scanout keeps read priority.
    // The ordered AXI read channel can only fill one row per cycle.
    // -------------------------------------------------------------------------
    (* ramstyle = "M20K, no_rw_check" *) logic [255:0] fbs_buf [0:511];
    logic         fbs_valid, fbs_hit_pending;
    logic [12:0]  fbs_tag; // {scan_slot[1:0], addr[17:7]}
    logic [255:0] fbs_buf_q;
    logic         fbs_we, fbs_re;
    logic [3:0]   fbs_waddr, fbs_raddr;

    // -------------------------------------------------------------------------
    // 16-entry posted Write FIFO ({slot[1:0], cls[3:0], beat[27:5], wstrb[31:0], wdata[255:0]})
    // -------------------------------------------------------------------------
    logic [316:256] wf_q;
    logic [3:0]   wf_wr_ptr, wf_rd_ptr;
    logic [4:0]   wf_cnt;
    logic         wf_q_valid;
    logic         wf_push, wf_re;

    // -------------------------------------------------------------------------
    // 32-entry B-response class FIFO ({is_bulk, slot[1:0], cls[3:0]})
    // -------------------------------------------------------------------------
    // Only 224 bits are needed. New writes require b_cnt < 32,
    // and a response can only consume a previously issued burst.
    (* ramstyle = "MLAB, no_rw_check" *) logic [6:0] b_fifo [0:31];
    logic [4:0] b_wr_ptr, b_rd_ptr;
    logic [5:0] b_cnt;

    // Per-class (0..10) and per-FB-slot (0..3) outstanding write counters
    logic [5:0] wr_cls_cnt  [0:10];
    logic [5:0] slot_wr_cnt [0:3];
    // Depth writes carry the low tile bits in the otherwise unused
    // slot field. A miss only needs to drain its own group of tiles.
    logic [5:0] ds_wr_cnt [0:3];
    // Posted system writes retain a two-bit group through the B response.
    // Hash only physical line bits, so all lanes and aliases of a refill
    // see the same fence. Unrelated groups can issue reads in parallel.
    function automatic logic [1:0] line_group(input logic [27:5] addr);
        line_group = addr[6:5] ^ addr[11:10] ^ addr[18:17];
    endfunction
    wire [1:0] sys_group = line_group(sys_byte_addr[27:5]);
    logic [5:0] sys_wr_cnt [0:3];
    wire [1:0] snd_group = snd_byte_addr[6:5] ^ snd_byte_addr[11:10];
    logic [5:0] snd_wr_cnt [0:3];

    // -------------------------------------------------------------------------
    // States
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        RD_IDLE      = 4'd0,
        RD_AR        = 4'd1,
        RD_R         = 4'd2,
        RD_FBDS_TAG  = 4'd3,
        RD_FBDS_FILL = 4'd4,
        RD_FBC_CHK   = 4'd5,
        RD_FBC_AR    = 4'd6,
        RD_FBC_R     = 4'd7,
        RD_FBS_FILL  = 4'd8,
        RD_TC_FILL   = 4'd9,
        RD_R3D_FILL  = 4'd10,
        RD_VERIFY    = 4'd11,
        RD_TRI_FILL  = 4'd12
    } rd_state_t;

    typedef enum logic [2:0] {
        WR_IDLE      = 3'd0,
        WR_ISSUE     = 3'd2,
        WR_CLR_DRAIN = 3'd3,
        WR_CLR_BURST = 3'd4,
        WR_CLR_WAIT  = 3'd5
    } wr_state_t;

    typedef enum logic [3:0] {
        RCL_SYS    = 4'd0,
        RCL_R3D    = 4'd1,
        RCL_TC     = 4'd2,
        RCL_FB_RD  = 4'd3,
        RCL_FB_SCN = 4'd4,
        RCL_TGV    = 4'd5,
        RCL_TGP    = 4'd6,
        RCL_SND    = 4'd7,
        RCL_LDR    = 4'd8,
        RCL_MAP    = 4'd9,
        RCL_TRI    = 4'd10
    } rclient_t;

    rd_state_t  rd_state;
    wr_state_t  wr_state;
    rclient_t   rd_client;
    logic tri_aborted;
    // All clients use ARID zero. Replies follow the current owner,
    // then held (AR accepted), then queued (AR may still be stalled).
    // Only the oldest request can consume R data. Keep the second
    // address and lane when reusing the AR registers for a third.
    typedef enum logic [2:0] { NEXT_NONE, NEXT_SYS, NEXT_TC, NEXT_GEO, NEXT_DS, NEXT_SND } follow_t;
    follow_t queued, held;
    logic [28:5] held_beat;
    logic [3:0] held_lane;
    wire already_sent = held != NEXT_NONE;
    wire follow_t first = already_sent ? held : queued;
    wire sys_follow = first == NEXT_SYS;
    wire depth_follow = first == NEXT_DS;
    wire depth_reserved = depth_follow || queued == NEXT_DS;
    wire has_follow = already_sent || queued != NEXT_NONE;
    logic [2:0] chain;
    wire followed = |chain;
    logic [3:0] follow_lane;
    wire snd_follow = first == NEXT_SND;
    logic snd_aborted;
    logic sys_aborted;
    wire sys_outstanding = sys_follow || queued == NEXT_SYS ||
        ((rd_state == RD_AR || rd_state == RD_R) && rd_client == RCL_SYS);
    logic [2:0] rd_rr_ptr;
    logic [7:0] wr_mask;
    logic       wf_push_c;
    logic [3:0] wf_push_cls_c;

    logic [28:5] rd_beat;
    // R replies are ordered. Every narrow return path can share one
    // word selector, including scanout and the requested depth pixel.
    // Sound puts its halfword select above the common three word bits.
    logic [3:0]  rd_sub;
    wire [31:0] return_word = ext_w32(axi_rdata, rd_sub[2:0]);
    logic [3:0]  rd_fill_cnt;
    logic [17:0] rd_fb_addr_r, rd_ds_addr_r;
    logic        rd_fb_need_rgba_r;
    logic [1:0]  rd_scan_slot_r;
    logic [12:0] rd_scan_tag_r;

    wire stream_active = rd_state == RD_TRI_FILL || rd_state == RD_R3D_FILL || rd_state == RD_TC_FILL ||
                         rd_state == RD_FBS_FILL ||
                        (rd_state == RD_FBDS_FILL && !rd_fb_need_rgba_r);

    // Captured fb_ds data for fb_rd when need_rgba=1
    logic [31:0] fbrd_depth_r;
    logic [7:0]  fbrd_stencil_r;

    // Write push helper latches (dual FB_COL+FB_DS write staging + fb_ds cache update)
    logic        fb_ds_pend;
    logic [17:0] fb_ds_pend_addr;
    logic [31:0] fb_ds_pend_data;
    logic        ds_upd_active;
    logic [9:0]  ds_upd_set;
    logic [4:0]  ds_upd_tag;
    logic [2:0]  ds_upd_lane;
    logic [31:0] ds_upd_data;

    // Write issue state
    logic        aw_done, w_done;
    logic [3:0]  wr_cur_cls;
    logic [1:0]  wr_cur_slot;
    logic        wr_cur_is_ldr;
    logic [3:0]  clr_beat_cnt;
    logic [11:0] clr_burst_rem;
    logic [27:5] clr_next_beat;
    logic [31:0] clr_color;
    logic [8:0]  clr_left, clr_right, clr_top, clr_bottom, clr_row;
    wire full_clear = clr_left == 0 && clr_right == 496 && clr_top == 0 && clr_bottom == 384;
    logic [5:0]  clr_word;
    // Beats are contiguous across burst boundaries. Count 62 per
    // row, advancing only when the data channel accepts a beat.
    wire [5:0] clr_next_word = (clr_word == 6'd61) ? 6'd0 : clr_word + 6'd1;
    wire [5:0] clr_issue_word = axi_wvalid ? clr_next_word : clr_word;
    wire [8:0] clr_issue_row = axi_wvalid && clr_word == 6'd61 ? clr_row + 9'd1 : clr_row;
    wire in_row = clr_issue_row >= clr_top && clr_issue_row < clr_bottom;
    wire [31:0] clr_strobe;
    for (genvar lane = 0; lane < 8; ++lane) begin : gen_clr_strobe
        wire [8:0] x = {clr_issue_word, 3'(lane)};
        assign clr_strobe[4*lane +: 4] = {4{in_row && x >= clr_left && x < clr_right}};
    end
    logic        clr_is_fb_r;
    logic        clr_pending, interleaved;
    logic [2:0]  clear_gap;

    // Loader read/write serialization flag & palette clear snoop state
    logic        ldr_wr_inflight;
    logic        ldr_rd_inflight;
    logic        pal_clr_active;
    logic [11:0] pal_clr_base;
    logic [2:0]  pal_clr_idx;
    logic        ldr_wr_b_pend;

    // Clear one spare during the draw. Neither the displayed
    // surface nor any waiting frame may be used for clear bursts.
    logic [1:0] spare_slot;
    logic [10:0] spare_bursts;
    logic preparing, prepared, background;
    wire start_spare = wr_state == WR_IDLE && preparing && spare_bursts != 11'd1488 &&
                       !guest_rst && memory_ready && !axi_fault && !fb_frame_done && !fb_frame_start &&
                       !ldr_req && !ldr_wr_inflight && !ldr_rd_inflight && !pal_clr_active &&
                       !fb_clr_req && !clr_pending && b_cnt < 6'd32 && wf_cnt == 0 &&
                       !wf_q_valid && !fb_ds_pend && spare_slot != scan_slot &&
                       (done_count < 2 || spare_slot != done_slot[1]) &&
                       (done_count < 3 || spare_slot != done_slot[2]) &&
                       (done_count == 0 || spare_slot != done_slot[0]) && spare_slot != work_slot;
    logic geo_hint;
    assign axi_idle = !tg_snapshot_req && !geo_hint && !start_spare && !has_follow && (rd_state == RD_IDLE) &&
                      !fbs_hit_pending && !fbds_checked &&
                      (wr_state == WR_IDLE) &&
                      (wf_cnt == 5'd0) &&
                      (b_cnt == 6'd0) &&
                      !fb_ds_pend &&
                      !ds_upd_active &&
                      !fb_clr_req &&
                      !clr_pending &&
                      !ldr_wr_inflight &&
                      !ldr_rd_inflight &&
                      !pal_clr_active &&
                      !ldr_wr_b_pend;

    // Masked request signals
    logic sys_ack_q;
    // An accepted store owns its FIFO entry immediately. Reads and
    // discarded ROM writes retain their registered response.
    wire sys_post;
    assign sys_mem_ack = sys_ack_q || sys_post;
    wire req_sys_rd = sys_mem_req && !sys_mem_we && !sys_ack_q;
    wire req_sys_wr = sys_mem_req &&  sys_mem_we && !sys_ack_q;
    logic geo_ack_q, geo_buffered;
    logic [28:5] geo_beat;
    wire geo_forward = r3d_mem_req && !r3d_mem_we && !geo_ack_q && geo_buffered &&
                       geo_beat == r3d_byte_addr[28:5] && !guest_rst && memory_ready &&
                       !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight;
    wire req_r3d_rd = r3d_mem_req && !r3d_mem_we && !geo_ack_q && !geo_forward;
    wire req_r3d_wr = r3d_mem_req &&  r3d_mem_we && !geo_ack_q;
    logic tc_error;
    logic anticipating, cancelled;
    logic [4:0] verify_limit;
    wire req_tc     = tc_mem_req  && !tc_mem_ack;
    wire req_tex    = tex_req     && !tex_ack;
    wire req_fb_rd  = fb_rd_req   && !fb_rd_ack;
    // A previous fragment can complete while the next depth read is
    // pending. Never write into a tile being filled from older DDR data.
    wire depth_locked = depth_reserved || (rd_state == RD_FBDS_TAG) || (rd_state == RD_FBDS_FILL) ||
                        ((rd_state == RD_AR) && rd_client == RCL_FB_RD) ||
                        rd_state == RD_FBC_CHK || rd_state == RD_FBC_AR || rd_state == RD_FBC_R;
    wire filling_depth = depth_reserved || rd_state == RD_FBDS_FILL || (rd_state == RD_AR && rd_client == RCL_FB_RD);
    // A held request may overlap a fill after checking the set on
    // the previous edge. The rasterizer cannot change the address
    // until ack. Never carry the comparison into a new depth read.
    logic different_set, pair_depth;
    // A neighbouring depth tile is safe to fetch only when both
    // write groups are idle. Align the pair to 1 KiB within a page.
    wire pair_safe = !rd_fb_need_rgba_r && !rd_ds_addr_r[7] &&
                     ds_wr_cnt[{rd_ds_addr_r[8], 1'b1}] == 0;
    always_ff @(posedge clk) begin
        different_set <= depth_locked && fb_wr_req && !fb_wr_ack &&
                         (depth_index(ds_write) >> 1) != (depth_index(rd_ds_addr_r) >> 1);
    end
    wire independent_write = filling_depth && !rd_fb_need_rgba_r && different_set;
    // A dual write uses the tag port on its second cycle. Its colour
    // half can overlap a previous depth update even in the same set.
    wire req_fb_wr  = fb_wr_req && !fb_wr_ack && !fb_ds_pend &&
                      (!ds_upd_active || fb_wr_rgba_we) && (!depth_locked || independent_write);
    // Capture the Tilegen layout before fetching the first row. The 8 KiB
    // table area and four 8 KiB name tables end at the top of VRAM.
    // Fetch 80 aligned 512-byte bursts, one scanout arbitration turn
    // each. CPU reads and scan reads below the tables stay live.
    logic [6:0] map_block;
    logic map_aborted, map_valid, map_pending;
    wire map_busy = tg_snapshot_req && !tg_snapshot_ack;
    wire map_return = rd_state == RD_FBS_FILL && rd_client == RCL_MAP &&
                      axi_rready && axi_rvalid && map_busy && !map_aborted;
    wire map_last = map_return && axi_rlast && rd_fill_cnt == 4'd15;
    wire map_area = tg_vram_addr >= 18'h3D800;
    wire map_read = tg_vram_scan && map_area && map_valid;
    wire map_request = tg_vram_req && !tg_vram_we && !tg_vram_ack && map_read;
    wire [27:0] map_burst_byte = {12'h14F, map_block, 9'd0};

    // Fill an entire AXI beat but address a pair of words on the RAM
    // read port. Tilegen holds the word address through acknowledgement.
    (* ramstyle = "M20K, no_rw_check" *) logic [3:0][63:0] map_rows [0:255];
    logic [63:0] names_q, rows_q;
    m3_tile_pairs u_names (
        .clk, .we(map_return && map_block[6]), .waddr({map_block[5:0], rd_fill_cnt}), .wdata(axi_rdata),
        .re(map_request), .raddr(tg_vram_addr[12:1]), .rdata(names_q)
    );
    always_ff @(posedge clk) begin
        if (map_return && !map_block[6])
            map_rows[{map_block[3:0], rd_fill_cnt}] <= axi_rdata;
        if (map_request)
            rows_q <= map_rows[tg_vram_addr[10:3]][tg_vram_addr[2:1]];
    end

    // There is no need to reset the contents. A partial capture can
    // never make data visible, including when a reset interrupts AXI.
    always_ff @(posedge clk) begin
        map_pending <= map_request && !map_pending;
        if (rd_state == RD_IDLE) map_aborted <= 1'b0;
        if (rst || guest_rst || !memory_ready || !tg_snapshot_req) begin
            map_block <= 7'd48;
            tg_snapshot_ack <= 1'b0;
            if (rd_state != RD_IDLE) map_aborted <= 1'b1;
        end else if (map_last) begin
            map_block <= map_block + 1'd1;
            if (&map_block) tg_snapshot_ack <= 1'b1;
        end
        if (rst || guest_rst || !memory_ready) begin
            map_pending <= 1'b0;
            map_aborted <= 1'b1;
            map_valid   <= 1'b0;
        end else if (map_busy) begin
            // The final beat can itself report an error. Retire the
            // capture but never select damaged data for the renderer.
            map_valid <= map_last && (&map_block) && !axi_fault && axi_rresp == 0;
        end
    end

    wire req_fb_scn = fb_scan_req && !fb_scan_ack && !tg_snapshot_req;
    wire req_tgv_rd = tg_vram_req && !tg_vram_we && !tg_vram_ack && !map_read;
    // Drain any preceding VRAM stores before the first burst. Hold
    // writes to the tables until the last burst, even on a late scan.
    wire req_tgv_wr = tg_vram_req && tg_vram_we && !tg_vram_ack &&
                      !(map_busy && (map_area || map_block == 7'd48));
    wire req_tgp_rd = tg_pal_req  && !tg_pal_we  && !tg_pal_ack;
    wire req_tgp_wr = tg_pal_req  &&  tg_pal_we  && !tg_pal_ack;
    wire req_snd_rd = snd_mem_req && !snd_mem_we && !snd_mem_ack;
    wire req_snd_wr = snd_mem_req &&  snd_mem_we && !snd_mem_ack;
    wire req_ldr    = ldr_req     && !ldr_ack && !ldr_started;

    // Per-client RAW-safe read eligibility
    wire sys_rd_hit   = sys_buf_v && (sys_buf_tag == sys_byte_addr[27:5]);
    // Geometry and texture upload streams advance by 32-bit words. Use
    // a 16 KiB cache of 32 aligned 512-byte lines. Hits can run while
    // scanout, texture and depth bursts occupy the AXI read channel.
    (* ramstyle = "M20K, no_rw_check" *) logic [255:0] geo_data [0:511];
    (* ramstyle = "MLAB, no_rw_check" *) logic [14:0] geo_tag [0:31];
    logic [31:0] geo_valid;
    logic [255:0] geo_q;
    logic [2:0] geo_lane;
    logic geo_error;
    // Adjacent polygon words normally share a beat. The RAM output
    // already holds all eight lanes. Forward a matching word directly,
    // preserving the selected lane for clients sampling after ack.
    // A write is complete at the enqueue edge. Never accept a new
    // one during the registered reply to a read or a discarded ROM write.
    wire geo_post;
    assign r3d_mem_ack = geo_ack_q || geo_forward || geo_post;

    wire [4:0] geo_set = r3d_byte_addr[13:9];
    wire r3d_rd_hit = geo_valid[geo_set] && geo_tag[geo_set] == r3d_byte_addr[28:14];
    wire geo_re = req_r3d_rd && r3d_rd_hit && !guest_rst && memory_ready &&
                  !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight;
    wire geo_fill = rd_state == RD_R3D_FILL && axi_rready && axi_rvalid;
    wire log_entry = r3d_mem_region == 3'd5;
    wire geo_stale = req_r3d_wr && (log_entry == (rd_beat[28:21] == 8'b0_0010_111));
    wire geo_commit = geo_fill && &rd_fill_cnt && axi_rlast && !geo_error && !geo_stale &&
                      axi_rresp == 2'b00 && !guest_rst && memory_ready;
    // The host posts the destination of every update before
    // requesting the following pair. Use the store cycle to read
    // the next beat only inside a verified, resident line.
    logic log_advance;
    always_ff @(posedge clk) begin
        log_advance <= !rst && geo_forward && log_entry && r3d_rd_hit &&
                       &r3d_byte_addr[4:3] && !(&r3d_byte_addr[8:5]);
    end
    wire read_ahead_log = log_advance && req_r3d_wr && !log_entry && !req_ldr;
    wire [28:5] geo_source = read_ahead_log ? {geo_beat[28:9], geo_beat[8:5] + 4'd1} :
                                               r3d_byte_addr[28:5];
    always_ff @(posedge clk) begin
        if (geo_fill)
            geo_data[{rd_beat[13:9], rd_fill_cnt}] <= axi_rdata;
        if (geo_commit)
            geo_tag[rd_beat[13:9]] <= rd_beat[28:14];
        if (rst || guest_rst || !memory_ready || (ldr_req && ldr_we) ||
            (req_r3d_wr && geo_beat == r3d_byte_addr[28:5]))
            geo_buffered <= 1'b0;
        else if (geo_re)
            geo_buffered <= 1'b1;
        if (geo_re || read_ahead_log) begin
            geo_q    <= geo_data[geo_source[13:5]];
            geo_beat <= geo_source;
        end
        if (geo_re || geo_forward) geo_lane <= r3d_byte_addr[4:2];
    end
    // Updates in the private log are aligned {value, metadata} pairs.
    // All other regions retain the indexed 32-bit lane in the low word.
    wire [2:0] geo_selected = geo_forward ? r3d_byte_addr[4:2] : geo_lane;
    wire [63:0] geo_pair = geo_q[geo_selected[2:1] * 64 +: 64];
    assign r3d_mem_rdata = {geo_pair[63:32], geo_selected[0] ? geo_pair[63:32] : geo_pair[31:0]};
    wire [7:0] geo_mask = log_entry ? 8'hFF :
                          ({4'd0, r3d_mem_be} << {r3d_byte_addr[2], 2'b00});
    // Equal offsets in different 32 KiB pattern pages are common
    // across layers. Mix the page into both halves of the set index.
    // The full page stays in the tag, so the original offset is unique.
    function automatic logic [9:0] tile_set(input logic [17:3] line);
        tile_set = line[12:3] ^ {2{line[17:13]}};
    endfunction
    wire [9:0] tgv_set = tile_set(tg_vram_addr[17:3]);
    wire [9:0] tgv_fill_set = tile_set(rd_beat[19:5]);

    // Tile patterns recur across rows. The single VRAM port holds the
    // request (including address) through ack, so a lookup cannot race a
    // CPU write. Invalidate the affected line as soon as the write posts.
    // Misses still wait for outstanding TGV writes before going to DDR.
    (* ramstyle = "M20K, no_rw_check" *) logic [5:0] tgv_tags [0:1023];
    logic [63:0] tgv_q;
    logic [5:0] tgv_tag_q;
    logic [10:0] tgv_init;
    logic tgv_checked;
    wire tgv_reset = rst || guest_rst || !memory_ready || (ldr_req && ldr_we);
    wire tgv_fill = rd_state == RD_R && rd_client == RCL_TGV && axi_rready && axi_rvalid;
    wire tgv_lookup = req_tgv_rd && !tgv_checked && tgv_init[10] && !tgv_reset;
    wire tgv_rd_hit = tgv_checked && tgv_tag_q == {1'b1, tg_vram_addr[17:13]};
    always_ff @(posedge clk) begin
        if (tgv_reset) begin
            tgv_init    <= 11'd0;
            tgv_checked <= 1'b0;
        end else begin
            if (!tgv_init[10]) tgv_init <= tgv_init + 11'd1;
            tgv_checked <= req_tgv_rd && (tgv_checked || tgv_lookup);
        end
    end

    m3_tile_pairs u_patterns (
        .clk, .we(tgv_fill && tgv_init[10]), .waddr(tgv_fill_set), .wdata(axi_rdata),
        .re(tgv_lookup), .raddr({tgv_set, tg_vram_addr[2:1]}), .rdata(tgv_q)
    );

    // A valid bit in the tag RAM avoids a wide resettable register array.
    // The scrub starts on guest release, before the first active scanline.
    always_ff @(posedge clk) begin
        if (!tgv_init[10]) begin
            tgv_tags[tgv_init[9:0]] <= 6'd0;
        end else if (tgv_fill) begin
            tgv_tags[tgv_fill_set] <= {axi_rresp == 2'b00 && axi_rlast, rd_beat[19:15]};
        end else if (req_tgv_wr) begin
            tgv_tags[tgv_set] <= 6'd0;
        end
        if (tgv_lookup) tgv_tag_q <= tgv_tags[tgv_set];
    end

    // The two SCSPs walk multiple independent delay lines. Interleave
    // pages and chips across 256 sets, keeping two 32-byte lines per set.
    // Mix the chip bit (20) into both halves of the index so 4 KiB
    // strides on one SCSP do not alias the other chip's samples.
    // The upper address bits in each tag recover all bits folded into
    // the index. Both the cache and the write FIFO use physical addresses.
    function automatic logic [7:0] sound_set(input logic [27:5] line);
        // Adjacent sample banks often advance at slightly different
        // pitches. Spread successive page bits across the set index
        // so their changing sample offsets don't cancel the page.
        logic [7:0] page;
        page = {line[20], line[14], line[16], line[18],
                line[13], line[15], line[17], line[19]};
        sound_set = line[12:5] ^ page ^ {2'd0, line[20], line[24:20]};
    endfunction
    wire [7:0] snd_set = sound_set(snd_byte_addr[27:5]);
    // Directory word: most recently read way, {valid, tag} for ways 1 and 0.
    (* ramstyle = "M20K, no_rw_check" *) logic [32:0] snd_tags [0:255];
    logic [32:0] snd_tags_q;
    logic [27:1] snd_addr_q;
    logic [7:0] snd_set_q;
    logic [1:0] snd_be_q;
    logic [15:0] snd_wdata_q;
    logic [127:0] snd_q [0:1];
    logic snd_checked, snd_patch, snd_cold_q;
    logic snd_fill_tail, snd_fill_way;
    wire snd_cold = !(|tgv_init[10:8]);
    wire snd_ready = !tgv_reset && !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight;
    wire snd_store = wf_push_c && wf_push_cls_c == CLS_SND;
    wire snd_lookup = req_snd_rd && snd_ready && !snd_checked && !snd_fill_tail;
    wire [1:0] snd_hits = {snd_tags_q[31:16] == {1'b1, snd_addr_q[27:13]},
                           snd_tags_q[15:0]  == {1'b1, snd_addr_q[27:13]}};
    wire snd_rd_hit = req_snd_rd && snd_ready && snd_checked && !snd_cold_q && |snd_hits;
    wire snd_victim = snd_tags_q[15] && (!snd_tags_q[31] || !snd_tags_q[32]);
    wire snd_fill = rd_state == RD_R && rd_client == RCL_SND && axi_rready && axi_rvalid &&
                    !snd_aborted && snd_ready && snd_checked && !snd_cold_q &&
                    axi_rresp == 2'b00 && axi_rlast;
    wire [15:0] snd_entry = {1'b1, snd_addr_q[27:13]};

    // Scrub the valid bits alongside the existing VRAM initialization.
    // Until then reads use DDR directly. A request holds the port through
    // ack, so no other lookup can modify the selected set during a miss.
    always_ff @(posedge clk) begin
        if (snd_cold)
            snd_tags[tgv_init[7:0]] <= '0;
        else if (snd_fill)
            snd_tags[snd_set_q] <= snd_victim ? {1'b1, snd_entry, snd_tags_q[15:0]} :
                                               {1'b0, snd_tags_q[31:16], snd_entry};
        else if (snd_rd_hit)
            snd_tags[snd_set_q] <= {snd_hits[1], snd_tags_q[31:0]};
        if (snd_lookup || snd_store) begin
            snd_tags_q  <= snd_tags[snd_set];
            snd_set_q   <= snd_set;
            // Bit 27 is zero in both physical sound windows. Include bit
            // 28 instead so the high read-only ROM has distinct tags.
            snd_addr_q  <= {snd_byte_addr[28], snd_byte_addr[26:1]};
            snd_cold_q  <= snd_cold;
            snd_be_q    <= snd_mem_be;
            snd_wdata_q <= snd_mem_wdata;
        end
        snd_patch <= snd_store && !tgv_reset && !snd_cold;
        if (!snd_ready || !req_snd_rd || snd_rd_hit || snd_fill)
            snd_checked <= 1'b0;
        else if (snd_lookup)
            snd_checked <= 1'b1;

        // Write the lower half on the AXI response and the upper half
        // during the registered ack. No requester can start a lookup in
        // either cycle. The next request sees the complete line in RAM.
        snd_fill_tail <= !tgv_reset && snd_fill;
        if (snd_fill) snd_fill_way <= snd_victim;
    end

    // Write four 32-bit banks together. Each uses one 512-deep
    // M20K with byte enables, so a refill takes two clocks per line.
    // Patch a hit in the posted write's ack cycle without reading and
    // merging the old word. The normal AXI write fence still covers misses.
    wire snd_refill = snd_fill || snd_fill_tail;
    wire [8:0] snd_dest = {snd_set_q, snd_refill ? snd_fill_tail : snd_addr_q[4]};
    wire [127:0] snd_line_data = snd_fill ? axi_rdata[127:0] :
                                 snd_fill_tail ? tc_mem_rdata[255:128] : {8{snd_wdata_q}};
    wire [15:0] snd_mask = snd_refill ? 16'hffff : {14'd0, snd_be_q} << {snd_addr_q[3:1], 1'b0};
    for (genvar w = 0; w < 2; w++) begin : gen_sound_way
        wire refill = snd_refill && (snd_fill ? snd_victim : snd_fill_way) == (w != 0);
        wire patch = snd_patch && snd_hits[w];
        for (genvar n = 0; n < 4; ++n) begin : gen_word
            m3_sound_cache_word u_word (
                .clk, .we(refill || patch), .waddr(snd_dest),
                .be(snd_mask[n*4 +: 4]), .wdata(snd_line_data[n*32 +: 32]),
                .re(snd_lookup), .raddr({snd_set, snd_byte_addr[4]}),
                .rdata(snd_q[w][n*32 +: 32])
            );
        end
    end
    wire [127:0] snd_hit_word = snd_hits[1] ? snd_q[1] : snd_q[0];
    wire fbs_rd_hit   = fbs_valid && (fbs_tag == {scan_slot, fb_scan_addr[17:7]});

    // A 32-byte critical line is returned immediately. For aligned
    // system reads, continue to the end of the enclosing 512-byte
    // block without crossing a page or a memory-region boundary.
    // A posted store may alias a later line, even when the demand
    // line is safe. Snapshot the eligible groups at AR allocation.
    // After the critical line, accesses can use any index outside
    // the unreturned tail. This also excludes same-index accesses
    // to other physical tags during a speculative fill.
    localparam int PF_BITS = 4;
    logic [PF_BITS-1:0] sys_left;
    logic [3:0] sys_safe;
    logic sys_first;
    wire [3:0] safe_now;
    for (genvar i = 0; i < 4; i++) begin : gen_read_safe
        assign safe_now[i] = sys_ro || sys_wr_cnt[i] == 0;
    end
    wire pf_reset = tgv_reset || axi_fault;
    wire pf_eligible = tgv_init[10] && !pf_reset && sys_byte_addr[13:9] != 0 &&
                       sys_mem_region != 2'd3;
    wire [PF_BITS-1:0] read_ahead = pf_eligible && sys_byte_addr[4:3] == 0 ?
                                    ~sys_byte_addr[5 +: PF_BITS] : '0;
    (* ramstyle = "M20K, no_rw_check" *) logic [14:0] pf_tag [0:511];
    logic [14:0] pf_q;
    logic pf_checked;
    wire behind_tail = rd_state == RD_R && rd_client == RCL_SYS && !sys_first && !sys_aborted &&
                       (rd_beat[13:9] != sys_byte_addr[13:9] ||
                        sys_byte_addr[8:5] < rd_beat[8:5]);
    wire sys_port_free = !sys_outstanding || behind_tail;
    wire pf_can_read = req_sys_rd && !sys_rd_hit && sys_port_free && pf_eligible &&
                       !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight;
    wire pf_lookup = pf_can_read && !pf_checked && !fbs_re;
    wire pf_hit = pf_checked && pf_q == {1'b1, sys_byte_addr[27:14]};
    wire pf_reply = pf_can_read && pf_hit;
    wire sys_reply = rd_state == RD_R && rd_client == RCL_SYS && axi_rvalid &&
                     sys_first && !sys_aborted && memory_ready && !guest_rst;

    // The CPU's response line stays put through every prefetch tail.
    // Use a single write enable for its tag and all four doublewords.
    always_ff @(posedge clk) begin
        if (rst) begin
            sys_buf_tag  <= '0;
            sys_buf_data <= '0;
        end else if (sys_reply || pf_reply) begin
            sys_buf_tag  <= sys_reply ? rd_beat[27:5] : sys_byte_addr[27:5];
            sys_buf_data <= sys_reply ? axi_rdata : fbs_buf_q;
        end
    end

    wire pf_fill = rd_state == RD_R && rd_client == RCL_SYS && axi_rready && axi_rvalid &&
                   !sys_aborted && !pf_reset && tgv_init[10] && rd_beat[13:9] != 0 &&
                   sys_safe[line_group(rd_beat[27:5])] && axi_rresp == 0 && axi_rlast == (sys_left == 0);
    wire sys_rd_elig = req_sys_rd && !sys_rd_hit && !sys_outstanding &&
                       (!pf_eligible || (pf_checked && !pf_hit)) && safe_now[sys_group];
    // Replay reads the disjoint log while posting the resulting writes
    // to cull or polygon RAM. Fence each region against its own writes
    // through B, including the last log entry at the start of replay.
    wire r3d_clear = log_entry ? wr_cls_cnt[CLS_LOG] == 0 : wr_cls_cnt[CLS_R3D] == 0;
    wire r3d_rd_elig  = req_r3d_rd && !r3d_rd_hit && (r3d_ro || r3d_clear);
    // Vertex packets and the private update log are contiguous.
    // Log replay consumes four entries per beat, interleaved with
    // writes to disjoint cull and polygon addresses. Start its hint
    // earlier and fence only the matching side of the transfer.
    logic [28:9] hint_line;
    wire hint_log = hint_line[28:21] == 8'b0_0010_111;
    wire hint_write = req_r3d_wr && (log_entry == hint_log);
    wire hint_safe = hint_log ? wr_cls_cnt[CLS_LOG] == 0 : wr_cls_cnt[CLS_R3D] == 0;
    wire start_hint = !guest_rst && memory_ready && !req_ldr && !ldr_wr_inflight &&
                      !ldr_rd_inflight && geo_hint && !hint_write && !axi_fault && hint_safe;
    wire next_packet = (r3d_mem_region == 3'd2 || r3d_mem_region == 3'd3) &&
                       r3d_byte_addr[8:5] == 4'd12 && !(&r3d_byte_addr[21:9]);
    wire next_log = log_entry && r3d_byte_addr[8:2] == 7'd32 && !(&r3d_byte_addr[20:9]);
    always_ff @(posedge clk) begin
        if (rst || guest_rst || !memory_ready || req_ldr || fb_frame_done ||
            hint_write || r3d_rd_elig || (rd_state == RD_IDLE && !has_follow && start_hint))
            geo_hint <= 1'b0;
        else if ((geo_re && next_packet) || ((geo_re || geo_forward) && next_log)) begin
            geo_hint <= 1'b1;
            hint_line <= r3d_byte_addr[28:9] + 1'b1;
        end
    end

    wire tc_rd_elig   = req_tc     && (wr_cls_cnt[CLS_TEX] == 6'd0);
    // A write can change the beat-valid mask in its tile tag.
    // Avoid same-address mixed-port accesses to either RAM.
    wire ds_collision = (ds_upd_active && ds_upd_set[9:4] == depth_index(ds_read)) ||
                        (fb_ds_pend && fb_ds_pend_addr == ds_read) ||
                        (req_fb_wr && fb_wr_addr == fb_rd_addr);
    // Check the tag and data before competing for AXI. A pure
    // depth hit can finish while unrelated bursts continue.
    // After forwarding the requested beat the rasterizer often needs
    // adjacent pixels before the rest of the 16x8 tile has arrived. Read
    // only beats strictly behind the fill pointer. The tag is not valid
    // yet, and its RAM port can be writing the final beat.
    assign fbds_prefix = rd_state == RD_FBDS_FILL && ds_replied && !ds_fill_error &&
                         !(fb_wr_req && fb_wr_ds_we && fb_wr_addr == fb_rd_addr) &&
                         !fb_rd_need_rgba && ds_read[17:7] == rd_ds_addr_r[17:7] &&
                         ds_read[6:3] < rd_fill_cnt;
    // Once the first tile is complete, let it hit while its neighbour
    // fills. A miss cannot compete for AR until the whole burst drains.
    wire outside_fill = rd_state == RD_FBDS_FILL && ds_replied && !ds_fill_error &&
                        !fb_rd_need_rgba && (pair_depth ?
                           (depth_index(ds_read) >> 1) != (depth_index(rd_ds_addr_r) >> 1) :
                           depth_index(ds_read) != depth_index(rd_ds_addr_r));
    // Capture the tiled address with the cache data. Both a hit and
    // cached lane reuse refer to this same beat. Keep the address
    // conversion off the acknowledgement path back to the rasterizer.
    logic [17:3] fetched_beat;
    always_ff @(posedge clk) begin
        if (fbds_rd_en) fetched_beat <= ds_read[17:3];
    end
    wire fbds_hit = fbds_prefix_q || (fbds_line_valid && fbds_tag_q[20:16] == fetched_beat[17:13]);
    // The client holds its request until ack. Return the registered
    // synchronous RAM output directly on hits, avoiding a response bubble.
    logic slow_ack;
    logic [31:0] held_depth;
    logic [7:0] held_stencil;
    wire [39:0] fbds_data = !fbds_prefix_q && !fbds_tag_q[{1'b0, fetched_beat[6:3]}] ? 40'd0 :
                            ext_ds(fbds_q, fb_rd_addr[2:0]);
    // A hit leaves all eight lanes on the registered outputs. The
    // next depth-only request can use any lane of that word, including
    // a checkerboard step of two. Keep the same exclusions for stores,
    // a replacement of this set, reset, loader and clear.
    logic reuse_valid;
    logic [17:3] previous_word;
    wire modifying_beat = (fb_ds_pend && fb_ds_pend_addr[17:3] == fetched_beat[17:3]) ||
                          (fb_wr_req && fb_wr_ds_we && fb_wr_addr[17:3] == fb_rd_addr[17:3]) ||
                          (ds_upd_active && ds_upd_set == depth_beat({fetched_beat, 3'd0}));
    // A hit during a fill is either behind the write pointer or
    // outside all sets still being filled. The remaining AXI beats
    // cannot replace it. Keep the per-word write checks in both cases.
    wire stable_fill = rd_state == RD_FBDS_FILL && ds_replied &&
                       !ds_fill_error && !depth_reserved;
    wire reuse_blocked = rst || guest_rst || !memory_ready || req_ldr ||
                         ldr_wr_inflight || ldr_rd_inflight || fb_clr_req || clr_pending ||
                         (depth_locked && !stable_fill) || modifying_beat || axi_fault;
    wire same_word = reuse_valid && fb_rd_req && !reuse_blocked &&
                     !slow_ack && fb_rd_addr[17:3] == previous_word;
    wire fast_depth = ((fbds_checked && fbds_hit) || same_word) &&
                      !fb_rd_need_rgba && !guest_rst && memory_ready;
    always_ff @(posedge clk) begin
        reuse_valid <= fast_depth && !reuse_blocked;
        previous_word <= fb_rd_addr[17:3];
    end
    assign fb_rd_ack = fast_depth || slow_ack;
    assign fb_rd_depth = fast_depth ? fbds_data[31:0] : held_depth;
    assign fb_rd_stencil = fast_depth ? fbds_data[39:32] : held_stencil;
    wire fb_rd_elig   = req_fb_rd && fbds_checked && (!fbds_hit || fb_rd_need_rgba);

    always_ff @(posedge clk) begin
        if (rst || guest_rst || !memory_ready || !req_fb_rd) fbds_checked <= 1'b0;
        else if (fbds_rd_en) fbds_checked <= 1'b1;
        if (fbds_rd_en) fbds_prefix_q <= fbds_prefix;
        if (fbds_rd_en) fbds_line_valid <= fbds_valid[depth_index(ds_read)];
    end
    wire fbs_rd_elig  = map_busy ? (map_block != 7'd48 || wr_cls_cnt[CLS_TGV] == 0) :
                         req_fb_scn && !fbs_rd_hit && !fbs_hit_pending && (slot_wr_cnt[scan_slot] == 6'd0);
    wire tgv_rd_elig  = req_tgv_rd && tgv_checked && !tgv_rd_hit && (wr_cls_cnt[CLS_TGV] == 6'd0);
    wire tgp_rd_elig  = req_tgp_rd && (wr_cls_cnt[CLS_TGP] == 6'd0);
    wire snd_outstanding = snd_follow || queued == NEXT_SND || (rd_state != RD_IDLE && rd_client == RCL_SND);
    wire snd_rd_elig     = req_snd_rd && snd_checked && !snd_rd_hit &&
                           !snd_outstanding && !snd_fill_tail &&
                           (snd_ro || (snd_wr_cnt[snd_group] == 6'd0));

    // Texture and geometry each hold their request through service.
    // Never queue a second copy, including behind an accepted AR.
    wire follow_slot = queued == NEXT_NONE && !(&chain) && memory_ready && !guest_rst &&
                       !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight;
    wire follow_tc = tc_rd_elig && held != NEXT_TC && rd_state != RD_TC_FILL;
    wire follow_geo = r3d_rd_elig && held != NEXT_GEO && rd_state != RD_R3D_FILL;
    // A one-beat read keeps its own address and lane in rd_beat
    // and rd_sub. Its response is ordered ahead of the follow-up,
    // just as for a burst. Leave loader transfers exclusive.
    wire ordinary_read = rd_state == RD_R && rd_client != RCL_LDR;
    // Stop extending the graphics chain when a scan or Tilegen read
    // needs its round-robin turn. Urgent and system reads still have
    // priority in free slots, subject to the same handover limit.
    wire wait_for_turn = followed && (fbs_rd_elig || tgv_rd_elig || tgp_rd_elig);
    wire allow_graphics = !wait_for_turn && (stream_active || ordinary_read);
    wire allow_depth = !wait_for_turn &&
                       (rd_state == RD_R3D_FILL || rd_state == RD_TC_FILL ||
                        rd_state == RD_FBS_FILL || rd_state == RD_TRI_FILL || ordinary_read);
    wire allow_system = stream_active || (ordinary_read && rd_client != RCL_SYS);

    // snd_rd_elig gets strict read priority in RD_IDLE ahead of rd_pick.
    wire [7:0] rd_elig_v = {
        tri_rd_req && !axi_fault, tgp_rd_elig, tgv_rd_elig, fbs_rd_elig, fb_rd_elig,
        tc_rd_elig, r3d_rd_elig, sys_rd_elig
    };

    logic       rd_found;
    logic [2:0] rd_pick;
    always_comb begin
        rd_found = 1'b0;
        rd_pick  = 3'd0;
        for (int i = 0; i < 8; i++) begin
            logic [2:0] idx;
            idx = rd_rr_ptr + 3'(i);
            if (!rd_found && rd_elig_v[idx]) begin
                rd_found = 1'b1;
                rd_pick  = idx;
            end
        end
    end

    // The local queue has reserved room for the entire burst. Drain a
    // reset transaction on AXI without handing its tail to a new guest.
    assign tri_rd_valid = rd_state == RD_TRI_FILL && axi_rvalid && axi_rready &&
                          !tri_aborted && !guest_rst && memory_ready &&
                          !axi_fault && axi_rresp == 0 && axi_rlast == (rd_fill_cnt == 0);
    assign tri_rd_data = axi_rdata;
    assign tri_rd_last = axi_rlast;

    // Write-push arbiter (round-robin among 8 guest write clients)
    wire clearing = wr_state == WR_CLR_BURST || interleaved;
    wire [7:0] wr_reqv = {
        tri_wr_req && !axi_fault,
        req_snd_wr && !snd_fill_tail, req_tgp_wr, req_tgv_wr, req_fb_wr && (!clearing || background), req_tex, req_r3d_wr, req_sys_wr && sys_port_free
    };

    // Prefer clients above the last winner. If none are waiting,
    // start again from client zero. Keep the low two grants on the
    // direct path back to the CPU and geometry host.
    wire [7:0] wr_above = wr_reqv & wr_mask;
    wire [7:0] wr_choices = |wr_above ? wr_above : wr_reqv;
    wire wr_found = |wr_reqv;
    logic [2:0] wr_pick;
    always_comb begin
        wr_pick = 3'd0;
        for (int i = 7; i >= 0; --i)
            if (wr_choices[i]) wr_pick = 3'(i);
    end
    wire [7:0] wr_mask_next = 8'hff << (wr_pick + 3'd1);

    wire can_push_wr   = memory_ready && !guest_rst && !req_ldr && !ldr_wr_inflight &&
                         !ldr_rd_inflight && (clearing ||
                         (!fb_clr_req && !clr_pending && wr_state != WR_CLR_DRAIN && wr_state != WR_CLR_WAIT));

    wire wr_room = can_push_wr && !fb_ds_pend && (wf_cnt < 5'd16);
    assign sys_post = wr_room && wr_choices[0] && !sys_ro;
    assign geo_post = wr_room && wr_choices[1] && !wr_choices[0] && !r3d_ro;

    // Combinational drive for wf_push / wf_re / fbds_* / fbs_* RAM ports
    logic [1:0] wf_push_slot_c;
    // Most clients broadcast one 32-bit word. Only system writes
    // and replay log entries need a different word in odd lanes.
    wire [63:0] sys_swapped = swap64(sys_mem_wdata);
    struct packed {
        logic [28:0] header;
        logic [1:0]  pair_idx;
        logic [7:0]  pair_be;
        logic [31:0] word_data;
    } wf_push_data_c;
    wire [27:0] wf_dsa  = {8'h18, fb_ds_pend_addr, 2'b00};
    wire [31:0] wf_dsd  = pack_ds(fb_wr_depth, fb_wr_stencil[7]);

    // Select write push source (fb_ds_pend takes priority so dual FB_WR finishes cleanly)
    always_comb begin
        wf_push_c      = 1'b0;
        wf_push_cls_c  = CLS_SYS;
        wf_push_slot_c = 2'd0;
        wf_push_data_c = '0;

        if (fb_ds_pend && (wf_cnt < 5'd16)) begin
            wf_push_c      = 1'b1;
            wf_push_cls_c  = CLS_FB_DS;
            wf_push_slot_c = fb_ds_pend_addr[8:7];
            wf_push_data_c = {wf_push_slot_c, CLS_FB_DS, wf_dsa[27:5],
                              wf_dsa[4:3], (wf_dsa[2] ? 8'hF0 : 8'h0F),
                              fb_ds_pend_data};
        end else if (can_push_wr && wr_found && (wf_cnt < 5'd16)) begin
            unique case (wr_pick)
                3'd0: begin // sys_wr
                    if (!sys_ro) begin
                        wf_push_c      = 1'b1;
                        wf_push_cls_c  = CLS_SYS;
                        wf_push_slot_c = sys_group;
                        wf_push_data_c = {sys_group, CLS_SYS, sys_byte_addr[27:5],
                                          sys_byte_addr[4:3], swap8(sys_mem_be),
                                          sys_swapped[31:0]};
                    end
                end
                3'd1: begin // r3d_wr
                    if (!r3d_ro) begin
                        wf_push_c      = 1'b1;
                        wf_push_cls_c  = log_entry ? CLS_LOG : CLS_R3D;
                        wf_push_data_c = {2'd0, wf_push_cls_c, r3d_byte_addr[27:5],
                                          r3d_byte_addr[4:3], geo_mask, r3d_mem_wdata[31:0]};
                    end
                end
                3'd2: begin // tex_wr
                    wf_push_c      = 1'b1;
                    wf_push_cls_c  = CLS_TEX;
                    wf_push_data_c = {2'd0, CLS_TEX, tex_byte_addr[27:5],
                                      tex_byte_addr[4:3], ({6'd0, tex_be} << {tex_byte_addr[2:1], 1'b0}),
                                      {2{tex_wdata}}};
                end
                3'd3: begin // fb_wr
                    if (fb_wr_rgba_we) begin
                        if (!(fb_wr_ds_we && wf_cnt >= 5'd15)) begin
                            wf_push_c      = 1'b1;
                            wf_push_cls_c  = CLS_FB_COL;
                            wf_push_slot_c = work_slot;
                            wf_push_data_c = {work_slot, CLS_FB_COL, fb_wr_col_byte[27:5],
                                              fb_wr_col_byte[4:3], (fb_wr_col_byte[2] ? 8'hF0 : 8'h0F),
                                              fb_wr_rgba};
                        end
                    end else if (fb_wr_ds_we) begin
                        wf_push_c      = 1'b1;
                        wf_push_cls_c  = CLS_FB_DS;
                        wf_push_slot_c = ds_write[8:7];
                        wf_push_data_c = {wf_push_slot_c, CLS_FB_DS, fb_wr_ds_byte[27:5],
                                          fb_wr_ds_byte[4:3], (fb_wr_ds_byte[2] ? 8'hF0 : 8'h0F),
                                          wf_dsd};
                    end
                end
                3'd4: begin // tgv_wr
                    wf_push_c      = 1'b1;
                    wf_push_cls_c  = CLS_TGV;
                    wf_push_data_c = {2'd0, CLS_TGV, tgv_byte_addr[27:5],
                                      tgv_byte_addr[4:3], ({4'd0, tg_vram_be} << {tgv_byte_addr[2], 2'b00}),
                                      tg_vram_wdata};
                end
                3'd5: begin // tgp_wr
                    wf_push_c      = 1'b1;
                    wf_push_cls_c  = CLS_TGP;
                    wf_push_data_c = {2'd0, CLS_TGP, tgp_byte_addr[27:5],
                                      tgp_byte_addr[4:3], ({4'd0, tg_pal_be} << {tgp_byte_addr[2], 2'b00}),
                                      tg_pal_wdata};
                end
                3'd6: begin // snd_wr
                    if (!snd_ro) begin
                        wf_push_c      = 1'b1;
                        wf_push_cls_c  = CLS_SND;
                        wf_push_slot_c = snd_group;
                        wf_push_data_c = {snd_group, CLS_SND, snd_byte_addr[27:5],
                                          snd_byte_addr[4:3], ({6'd0, snd_mem_be} << {snd_byte_addr[2:1], 1'b0}),
                                          {2{snd_mem_wdata}}};
                    end
                end
                3'd7: begin
                    wf_push_c      = 1'b1;
                    wf_push_cls_c  = CLS_TRI;
                    wf_push_data_c = {2'd0, CLS_TRI, TRI_BASE, tri_wr_addr, 2'd0, 8'd0, 32'd0};
                end
            endcase
        end
    end

    // Spill writes use all eight lanes, with one credit returned per
    // B response. The FIFO reserves the RAM slot at this grant.
    assign tri_wr_grant = wf_push_c && wf_push_cls_c == CLS_TRI;
    assign tri_wr_pending = wr_cls_cnt[CLS_TRI];

    // Never suppress wf_re on clr_pending or req_ldr: can_push_wr stops new guest
    // writes while wf_mem strictly drains to zero before clear/loader runs.
    // Hold the most recent colour and depth beats in their existing
    // FIFO slots. Adjacent pixels update lanes in place, including the
    // common interleaved C,D,C,D case. The first pixel reserves the
    // slot and the outstanding-write credit until its B response.
    typedef struct packed {
        logic        active;
        logic [3:0]  slot;
        logic [4:0]  age;
        logic [22:0] beat;
        logic [7:0]  mask;
    } combine_t;
    combine_t col_group, ds_group, upd_group;
    // During replay each region-5 read is followed by a write to
    // polygon or culling memory. Do not hold ordinary guest stores.
    logic replay_dest;
    always_ff @(posedge clk) begin
        if (rst || guest_rst || !memory_ready || req_ldr || !r3d_mem_req)
            replay_dest <= 1'b0;
        else if (r3d_mem_ack)
            replay_dest <= log_entry && !r3d_mem_we;
    end
    // Compare each producer before arbitration. In particular, keep the
    // depth address multiplier out of the arbiter-to-FIFO address path.
    wire [22:0] col_beat = fb_wr_col_byte[27:5];
    wire [22:0] ds_beat = fb_ds_pend ? wf_dsa[27:5] : fb_wr_ds_byte[27:5];
    // All clients except a triangle spill write within one 64-bit pair.
    // Select the pair and eight strobes first. Expand once before grouping.
    wire [31:0] next_mask = wf_push_cls_c == CLS_TRI ? 32'hffff_ffff :
        ({24'd0, wf_push_data_c.pair_be} << {wf_push_data_c.pair_idx, 3'b000});
    wire add_col = wf_push_c && wf_push_cls_c == CLS_FB_COL;
    wire add_ds = wf_push_c && wf_push_cls_c == CLS_FB_DS;
    wire add_geo = wf_push_c && wf_push_cls_c == CLS_R3D;
    wire add_upd = add_geo && replay_dest && &r3d_mem_be;
    wire [22:0] upd_beat = r3d_byte_addr[27:5];
    wire join_upd = upd_group.active && add_upd && upd_beat == upd_group.beat;
    wire join_col = col_group.active && add_col && col_beat == col_group.beat;
    wire join_ds = ds_group.active && add_ds && ds_beat == ds_group.beat;
    wire [7:0] prior_lanes = join_col ? col_group.mask : join_ds ? ds_group.mask :
                             join_upd ? upd_group.mask : 8'd0;
    wire [7:0] lanes;
    wire [3:0] insert_at = join_col ? col_group.slot : join_ds ? ds_group.slot :
                            join_upd ? upd_group.slot : wf_wr_ptr;
    wire open_head = (col_group.active && wf_rd_ptr == col_group.slot) ||
                     (ds_group.active && wf_rd_ptr == ds_group.slot) ||
                     (upd_group.active && wf_rd_ptr == upd_group.slot);
    assign wf_push = wf_push_c && !(join_col || join_ds || join_upd);

    // Updating the mask separately permits arbitrary byte writes from
    // other clients. Only full 32-bit lanes can merge. A partial
    // update must seal the prior group before later lanes can combine.
    (* ramstyle = "MLAB, no_rw_check" *) logic [60:0] headers [0:15];
    wire [31:0] accumulated;
    always_ff @(posedge clk) begin
        if (wf_push_c) headers[insert_at] <= {wf_push_data_c.header, accumulated};
        if (wf_re) wf_q[316:256] <= headers[wf_rd_ptr];
    end
    // Bounded from the first pixel even for continuous writes to one
    // address. Close on reset or a fence so that the queue can drain.
    wire close_groups = guest_rst || !memory_ready || req_ldr || fb_clr_req ||
                        clr_pending || fb_frame_done;
    // A region-5 read addresses disjoint memory. Close before
    // any other geometry read, intervening partial store or idle.
    wire close_upd = !r3d_mem_req || (!r3d_mem_we && !log_entry) ||
                     (add_geo && !add_upd);
    for (genvar j = 0; j < 3; j++) begin : gen_group
        combine_t group_q;
        wire add = (j == 0) ? add_col : (j == 1) ? add_ds : add_upd;
        wire reuse = (j == 0) ? join_col : (j == 1) ? join_ds : join_upd;
        if (j == 0) begin : gen_col
            assign col_group = group_q;
        end else if (j == 1) begin : gen_ds
            assign ds_group = group_q;
        end else begin : gen_upd
            assign upd_group = group_q;
        end
        always_ff @(posedge clk) begin
            if (add) begin
                group_q.slot <= insert_at;
                group_q.beat <= j == 0 ? col_beat : j == 1 ? ds_beat : upd_beat;
                group_q.mask <= prior_lanes | lanes;
            end
            if (rst || close_groups || (j == 2 && close_upd)) begin
                group_q.active <= 1'b0;
                group_q.age <= 0;
            end else if (add && !reuse) begin
                group_q.active <= 1'b1;
                group_q.age <= 0;
            end else if (group_q.active) begin
                if (group_q.age == 5'd15 || (add && &(prior_lanes | lanes)))
                    group_q.active <= 1'b0;
                group_q.age <= group_q.age + 1'b1;
            end
        end
    end

    // wf_cnt includes the registered RAM output until it moves to AW/W.
    // The read pointer already points at the next unread entry. Prefetch
    // it on issue, so a ready bus accepts consecutive queued writes.
    // Reserve a B slot for the pair finishing in WR_ISSUE.
    wire write_sent = (aw_done || axi_awready) && (w_done || axi_wready);
    // A depth clear spans 23,808 data beats. Between 16-beat
    // bursts serve up to four unrelated writes from the same FIFO.
    // No framebuffer transaction can enter during this interval.
    // Each gap ends immediately if the queue runs dry.
    wire gap_issue = wr_state == WR_CLR_BURST && !axi_awvalid && !axi_wvalid &&
                     clear_gap != 0 && clr_burst_rem != 0;
    // A continuous stream of posted writes can keep the memory
    // controller in write service even after it accepts a read.
    // After 128 clocks with no data, allow up to 384 clocks for
    // the posted writes to drain. The counter wraps so a long read
    // stall cannot block writes. Never withdraw an issued AW or W.
    logic [8:0] read_wait;
    always_ff @(posedge clk) begin
        if (rst || guest_rst || !memory_ready || axi_rvalid ||
            (!axi_arvalid && !axi_rready))
            read_wait <= 9'd0;
        else
            read_wait <= read_wait + 1'd1;
    end
    wire wf_issue = wf_q_valid && memory_ready && !(|read_wait[8:7]) &&
                    (((wr_state == WR_IDLE || gap_issue) && b_cnt < 6'd32) ||
                     (wr_state == WR_ISSUE && !interleaved && !wr_cur_is_ldr &&
                      write_sent && b_cnt < 6'd31));
    assign wf_re = !open_head && (!wf_q_valid || wf_issue) && wf_cnt > {4'd0, wf_q_valid};

    // Look ahead at headers only. wf_cnt keeps the payload allocated
    // through wf_issue, so the registered data output can drive AXI
    // directly and hold across independent W and AW stalls. Use spare
    // rows in each lane for the three broadcast sources.
    localparam logic [4:0] ZERO_ROW = 5'd16, CLEAR_ROW = 5'd17, LOADER_ROW = 5'd18;
    logic [3:0] payload_slot;
    logic loader_staged;
    wire stage_loader = wr_state == WR_IDLE && req_ldr && ldr_we &&
                        !loader_staged && !wf_push_c && memory_ready;
    wire stage_clear = wr_state == WR_CLR_DRAIN && !wf_push_c;
    wire [4:0] data_slot = rst ? ZERO_ROW : stage_loader ? LOADER_ROW :
                           stage_clear ? CLEAR_ROW : {1'b0, insert_at};
    wire [4:0] out_slot = wf_issue ? {1'b0, payload_slot} :
                          wr_state == WR_CLR_BURST ? CLEAR_ROW :
                          loader_staged && req_ldr && ldr_we ? LOADER_ROW : ZERO_ROW;
    wire send_payload = wf_issue || wr_state == WR_IDLE ||
                        (wr_state == WR_CLR_BURST && !axi_awvalid && !axi_wvalid);
    always_ff @(posedge clk) begin
        if (wf_re) payload_slot <= wf_rd_ptr;
        if (rst || !req_ldr || !ldr_we || !memory_ready) loader_staged <= 1'b0;
        else if (stage_loader) loader_staged <= 1'b1;
    end
    wire [31:0] word_data = rst ? 32'd0 : stage_clear ? clr_color :
                            stage_loader ? (ldr_clear_beat ? 32'd0 : ldr_wdata) :
                            wf_push_data_c.word_data;
    wire normal_push = !rst && !stage_loader && !stage_clear;
    wire [31:0] odd_data = normal_push && sys_post ? sys_swapped[63:32] :
                           normal_push && geo_post && log_entry ? r3d_mem_wdata[63:32] : word_data;
    for (genvar n = 0; n < 8; n++) begin : gen_wf_lane
        (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] data [0:18];
        assign lanes[n] = |next_mask[4*n +: 4];
        assign accumulated[4*n +: 4] = next_mask[4*n +: 4] | {4{prior_lanes[n]}};
        wire [31:0] value = !rst && tri_wr_grant ? tri_wr_data[32*n +: 32] :
                            (n%2 != 0 ? odd_data : word_data);
        always_ff @(posedge clk) begin
            if (rst || stage_loader || stage_clear || (wf_push_c && lanes[n]))
                data[data_slot] <= value;
            if (!rst && send_payload) axi_wdata[32*n +: 32] <= data[out_slot];
        end
    end

    // After clearing all 1,488 depth tiles, only a write can make
    // one nonzero. Skip both reads and clears of clean tiles. Keep
    // DDR itself up to date, including unmodified lanes in dirty tiles.
    // A loader write, reset or fault forces a fresh full sweep.
    (* ramstyle = "M20K, no_rw_check" *) logic ds_written [0:2047];
    logic ds_written_q, ds_map_valid, ds_map_collision;
    wire [10:0] ds_upd_tile = {ds_upd_tag, ds_upd_set[9:4] ^ {ds_upd_tag[1:0], 4'd0}};
    wire ds_clear_tile = wr_state == WR_CLR_BURST && !background && !clr_is_fb_r && axi_awvalid && axi_awready;
    wire [10:0] ds_map_addr = ds_clear_tile ? axi_awaddr[19:9] : ds_upd_tile;
    // The rasterizer issues a clear in place of depth requests.
    // Look up the next tile during the current burst. A skipped
    // tile only needs the synchronous tag lookup and advance.
    wire check_clear = clearing && !background && !clr_is_fb_r && ds_map_valid;
    logic [10:0] checked_tile;
    logic checked_clear;
    wire check_ready = checked_clear && checked_tile == clr_next_beat[19:9];
    always_ff @(posedge clk) begin
        if (ds_clear_tile || ds_upd_active) ds_written[ds_map_addr] <= !ds_clear_tile;
        checked_tile <= clr_next_beat[19:9];
        checked_clear <= check_clear;
        ds_written_q <= ds_written[check_clear ? clr_next_beat[19:9] : ds_read[17:7]];
        ds_map_collision <= ds_upd_active && ds_upd_tile == ds_read[17:7];
        if (rst || guest_rst || !memory_ready || (ldr_req && ldr_we) || axi_fault)
            ds_map_valid <= 1'b0;
        else if (fb_clr_ack && !clr_is_fb_r) ds_map_valid <= 1'b1;
    end
    wire ds_allocate_zero = rd_state == RD_FBDS_TAG && !fbds_hit && ds_map_valid &&
                            !ds_written_q && !ds_map_collision && !ds_upd_active && !fb_ds_pend;
    // Reserve the single cache write port one cycle ahead. AXI holds
    // the refill beat until the posted update has used that port.
    wire updating_next = wf_push_c && wf_push_cls_c == CLS_FB_DS;
    // Only queue an actual depth miss. Leave clean tiles for local
    // zero allocation and reads needing colour for the two-step path.
    // Scanout retains rd_fb_addr_r. A depth-only reply gets its
    // lane from rd_ds_addr_r, which uses the same low bits.
    wire follow_depth = fb_rd_elig && held != NEXT_DS && !fb_rd_need_rgba && !fb_clr_req && !clr_pending &&
                        !fb_ds_pend && !ds_upd_active && !req_fb_wr && !ds_map_collision &&
                        (!ds_map_valid || ds_written_q) && ds_wr_cnt[ds_read[8:7]] == 0;
    wire follow_pair = !ds_read[7] && ds_wr_cnt[{ds_read[8], 1'b1}] == 0;
    wire ds_start_beat = !fbds_update_tag_q[{1'b0, ds_upd_set[3:0]}];

    // fb_ds cache RAM control
    always_comb begin
        fbds_rd_en     = 1'b0;
        fbds_rd_set    = '0;
        fbds_wr_en     = '0;
        for (int i = 0; i < 8; ++i)
            fbds_wr_data[i*32 +: 32] = ds_upd_lane == 3'(i) ? ds_upd_data : 32'd0;
        fbds_wr_tag_en = 1'b0;
        fbds_wr_set    = '0;
        fbds_wr_tag_d  = '0;

        if (rd_state == RD_FBDS_FILL && axi_rvalid && axi_rready) begin
            fbds_wr_en     = '1;
            fbds_wr_data   = axi_rdata;
            fbds_wr_tag_en = &rd_fill_cnt;
            fbds_wr_set    = {depth_index(rd_ds_addr_r), rd_fill_cnt};
            fbds_wr_tag_d  = {rd_ds_addr_r[17:13], 16'hffff};
        end else if (ds_allocate_zero) begin
            // No data writes needed. Each unset bit represents a beat
            // containing eight untouched zero-valued pixels.
            fbds_wr_tag_en = 1'b1;
            fbds_wr_set    = {depth_index(rd_ds_addr_r), 4'd0};
            fbds_wr_tag_d  = {rd_ds_addr_r[17:13], 16'd0};
        end else if (ds_upd_active && fbds_valid[ds_upd_set[9:4]] &&
                     fbds_update_tag_q[20:16] == ds_upd_tag) begin
            fbds_wr_set = ds_upd_set;
            fbds_wr_tag_en = ds_start_beat;
            fbds_wr_tag_d = fbds_update_tag_q;
            fbds_wr_tag_d[{1'b0, ds_upd_set[3:0]}] = 1'b1;
            // A first store also materializes the seven untouched
            // zero lanes. Later stores update just one lane.
            for (int i = 0; i < 8; ++i)
                fbds_wr_en[i] = ds_start_beat || ds_upd_lane == 3'(i);
        end

        fbds_update_index = fb_ds_pend ? depth_index(fb_ds_pend_addr) : depth_index(ds_write);
        if (req_fb_rd && !fbds_checked && !ds_collision && (!depth_locked || fbds_prefix || outside_fill) &&
            memory_ready && !guest_rst && !req_ldr && !ldr_rd_inflight && !ldr_wr_inflight) begin
            fbds_rd_en  = 1'b1;
            fbds_rd_set = depth_beat(ds_read);
        end
    end

    // Port A installs speculative lines. Port B looks up or
    // invalidates the client's index, including partial stores.
    // The address check above excludes mixed-port collisions.
    always_ff @(posedge clk) begin
        if (!tgv_init[10] && !tgv_init[9]) pf_tag[tgv_init[8:0]] <= 15'd0;
        else if (pf_fill) pf_tag[rd_beat[13:5]] <= {1'b1, rd_beat[27:14]};
    end
    always_ff @(posedge clk) begin
        if (wf_push_c && wf_push_cls_c == CLS_SYS && tgv_init[10])
            pf_tag[sys_byte_addr[13:5]] <= 15'd0;
        else if (pf_lookup) pf_q <= pf_tag[sys_byte_addr[13:5]];
        pf_checked <= pf_can_read && (pf_checked || pf_lookup);
        if (fbs_we || pf_fill)
            fbs_buf[fbs_we ? {5'd0, fbs_waddr} : rd_beat[13:5]] <= axi_rdata;
        if (fbs_re || pf_lookup)
            fbs_buf_q <= fbs_buf[fbs_re ? {5'd0, fbs_raddr} : sys_byte_addr[13:5]];
    end

    // fb_scan burst buffer RAM control
    assign fbs_we    = rd_state == RD_FBS_FILL && rd_client == RCL_FB_SCN && axi_rvalid && axi_rready;
    assign fbs_waddr = rd_fill_cnt;
    // Hit traffic has its own RAM port and must not wait behind LPDDR
    // reads or consume read-arbiter turns.
    assign fbs_re    = req_fb_scn && fbs_rd_hit && !fbs_hit_pending &&
                       memory_ready && !guest_rst && !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight;
    assign fbs_raddr = fb_scan_addr[6:3];

    // -------------------------------------------------------------------------
    // Keep colour and its priority marks in the same slot. A depth
    // clear must leave both untouched. Each 128-pixel colour burst
    // fits in thirteen 10-bit words. Bits 0..7 hold pixels 0..103,
    // bits 8..9 hold the remaining 24 pixels in pairs. A clear can
    // therefore reset one complete word on each of its first 13 beats.
    function automatic logic [14:0] mark_word(input logic [17:0] pixel);
        logic [3:0] group;
        logic [5:0] base;
        // Interleave banks in runs of 512 bursts. The three runs use
        // 39 pages of 512 words, fitting ten 4096 x 5 M20Ks per slot.
        group = pixel[6:3] < 4'd13 ? pixel[6:3] : {~pixel[4:3], pixel[2:1]};
        base = pixel[17] ? 6'd26 : pixel[16] ? 6'd13 : 6'd0;
        return {base + {2'd0, group}, pixel[15:7]};
    endfunction

    function automatic logic [3:0] mark_lane(input logic [6:0] pixel);
        return pixel[6:3] < 4'd13 ? {1'b0, pixel[2:0]} : {3'b100, pixel[0]};
    endfunction

    // Partial fills are only issued over a uniform, unmarked region
    // before triangle drawing. Leave all other marks untouched.
    wire mark_clear = wr_state == WR_CLR_BURST && (background || (clr_is_fb_r && full_clear)) &&
                      axi_wvalid && axi_wready && clr_beat_cnt < 4'd13;
    wire mark_write = wf_push_c && wf_push_cls_c == CLS_FB_COL;
    wire [14:0] clear_word = mark_word({axi_awaddr[19:9], clr_beat_cnt, 3'd0});
    wire [14:0] colour_word = mark_word(fb_wr_addr);
    wire [14:0] scan_word = mark_word(fb_scan_addr);
    logic [14:0] mark_addr_q;
    logic [9:0] mark_mask_q;
    logic mark_bit_q;
    logic [9:0] mark_q [0:3];

    always_ff @(posedge clk) begin
        mark_addr_q <= colour_word;
        mark_mask_q <= 10'b1 << mark_lane(fb_wr_addr[6:0]);
        mark_bit_q  <= fb_wr_mark;
    end
    for (genvar i = 0; i < 4; ++i) begin : gen_mark
        // Colour writes leave at least one cycle between accepts. Use
        // that cycle for the write half of the read-modify-write.
        logic update;
        logic [2:0] bank_q;
        logic [9:0] data_q [0:4];
        wire patch = mark_write && work_slot == 2'(i);
        wire clear = mark_clear && axi_awaddr[21:20] == 2'(i);
        wire scan = req_fb_scn && scan_slot == 2'(i);
        wire [9:0] changed = (mark_q[i] & ~mark_mask_q) | ({10{mark_bit_q}} & mark_mask_q);
        wire [14:0] write_word = clear ? clear_word : mark_addr_q;
        wire [14:0] read_word = patch ? colour_word : scan_word;
        assign mark_q[i] = data_q[bank_q];
        always_ff @(posedge clk) begin
            update <= !rst && !guest_rst && memory_ready && patch;
            if (patch || scan) bank_q <= read_word[14:12];
        end
        for (genvar j = 0; j < 5; ++j) begin : gen_bank
            (* ramstyle = "M20K, no_rw_check" *) logic [9:0] bits [0:4095];
            always_ff @(posedge clk) begin
                if ((update || clear) && write_word[14:12] == 3'(j))
                    bits[write_word[11:0]] <= clear ? '0 : changed;
                if ((patch || scan) && read_word[14:12] == 3'(j))
                    data_q[j] <= bits[read_word[11:0]];
            end
        end
    end
    assign fb_scan_mark = scan_has_frame && mark_q[scan_slot][mark_lane(fb_scan_addr[6:0])];

    // -------------------------------------------------------------------------
    // Main sequential logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        sys_ack_q <= 1'b0;
        geo_ack_q <= 1'b0;
        tex_ack     <= 1'b0;
        tc_mem_ack  <= 1'b0;
        slow_ack   <= 1'b0;
        fb_wr_ack   <= 1'b0;
        fb_clr_ack  <= 1'b0;
        fb_scan_ack <= 1'b0;
        tg_vram_ack <= 1'b0;
        tg_pal_ack      <= 1'b0;
        tg_pal_snoop_we <= 1'b0;
        snd_mem_ack     <= 1'b0;
        ldr_started     <= 1'b0;
        ldr_ack         <= 1'b0;

        if (rst) begin
            rd_state          <= RD_IDLE;
            queued            <= NEXT_NONE;
            held              <= NEXT_NONE;
            chain             <= 3'd0;
            sys_left          <= '0;
            sys_first         <= 1'b0;
            sys_safe          <= 4'd0;
            follow_lane       <= 4'd0;
            snd_aborted       <= 1'b0;
            sys_aborted       <= 1'b0;
            wr_state          <= WR_IDLE;
            spare_slot        <= 2'd2;
            spare_bursts      <= 11'd0;
            preparing         <= 1'b0;
            frame_open         <= 1'b0;
            prepared          <= 1'b0;
            background        <= 1'b0;
            rd_client         <= RCL_SYS;
            rd_rr_ptr         <= 3'd0;
            wr_mask           <= 8'hff;
            rd_beat           <= 24'd0;
            rd_sub            <= 4'd0;
            rd_fill_cnt       <= 4'd0;
            tri_aborted       <= 1'b0;
            rd_fb_addr_r      <= 18'd0;
            rd_ds_addr_r      <= 18'd0;
            rd_fb_need_rgba_r <= 1'b0;
            rd_scan_slot_r    <= 2'd0;
            rd_scan_tag_r     <= 13'd0;
            ds_replied        <= 1'b0;
            pair_depth        <= 1'b0;
            ds_fill_error     <= 1'b0;
            fbrd_depth_r      <= 32'd0;
            fbrd_stencil_r    <= 8'd0;
            work_slot         <= 2'd1;
            axi_fault         <= 1'b0;
            axi_awaddr        <= 29'd0;
            axi_awlen         <= 8'd0;
            axi_awvalid       <= 1'b0;
            axi_wstrb         <= 32'd0;
            axi_wlast         <= 1'b1;
            axi_wvalid        <= 1'b0;
            axi_bready        <= 1'b1;
            axi_araddr        <= 29'd0;
            axi_arlen         <= 8'd0;
            axi_arvalid       <= 1'b0;
            axi_rready        <= 1'b0;
            geo_error         <= 1'b0;
            tc_mem_row        <= 4'd0;
            tc_mem_rdata      <= 256'd0;
            tc_error          <= 1'b0;
            anticipating      <= 1'b0;
            cancelled         <= 1'b0;
            verify_limit      <= '0;
            col_return_lane   <= 3'd0;
            held_depth       <= 32'd0;
            held_stencil     <= 8'd0;
            fb_scan_rgba      <= 32'd0;
            tg_vram_rdata     <= 32'd0;
            tg_pal_rdata      <= 32'd0;
            snd_mem_rdata     <= 16'd0;
            ldr_rdata         <= 32'd0;
            sys_buf_v         <= 1'b0;
            geo_valid         <= 32'd0;
            fbc_buf_v         <= 1'b0;
            fbc_buf_tag       <= 23'd0;
            fbc_buf_data      <= 256'd0;
            fbds_valid        <= 64'd0;
            fbs_valid         <= 1'b0;
            fbs_hit_pending   <= 1'b0;
            fbs_tag           <= 13'd0;
            wf_wr_ptr         <= 4'd0;
            wf_rd_ptr         <= 4'd0;
            wf_cnt            <= 5'd0;
            wf_q_valid        <= 1'b0;
            b_wr_ptr          <= 5'd0;
            b_rd_ptr          <= 5'd0;
            b_cnt             <= 6'd0;
            for (int i = 0; i < 4; i++) sys_wr_cnt[i] <= 6'd0;
            for (int i = 0; i < 4; i++) snd_wr_cnt[i] <= 6'd0;
            for (int i = 0; i < 4; i++) ds_wr_cnt[i] <= 6'd0;
            for (int i = 0; i < 11; i++) wr_cls_cnt[i]  <= 6'd0;
            for (int i = 0; i < 4; i++) slot_wr_cnt[i] <= 6'd0;
            fb_ds_pend        <= 1'b0;
            fb_ds_pend_addr   <= 18'd0;
            fb_ds_pend_data   <= 32'd0;
            ds_upd_active     <= 1'b0;
            ds_upd_set        <= '0;
            ds_upd_tag        <= '0;
            ds_upd_lane       <= 3'd0;
            ds_upd_data       <= 32'd0;
            aw_done           <= 1'b0;
            w_done            <= 1'b0;
            wr_cur_cls        <= 4'd0;
            wr_cur_slot       <= 2'd0;
            wr_cur_is_ldr     <= 1'b0;
            clr_beat_cnt      <= 4'd0;
            clr_burst_rem     <= 12'd0;
            clr_next_beat     <= 23'd0;
            clr_is_fb_r       <= 1'b0;
            clr_pending       <= 1'b0;
            interleaved       <= 1'b0;
            clear_gap         <= 3'd0;
            ldr_wr_inflight   <= 1'b0;
            ldr_rd_inflight   <= 1'b0;
            pal_clr_active    <= 1'b0;
            pal_clr_base      <= 12'd0;
            pal_clr_idx       <= 3'd0;
            ldr_wr_b_pend     <= 1'b0;
            tg_pal_snoop_addr <= 15'd0;
            tg_pal_snoop_be   <= 2'b00;
            tg_pal_snoop_wdata <= 16'd0;
        end else begin
            // The one AXI read channel returns either a texture row
            // (RD_TC_FILL) or a sound line (RD_R). Share the response
            // register for the second half of a sound refill. Texture
            // RAM only consumes rows qualified by tc_mem_ack.
            if (snd_fill || (rd_state == RD_TC_FILL && axi_rvalid))
                tc_mem_rdata <= axi_rdata;
            // A LOS query uses the stencil and depth on different
            // clocks after ack. Retain the last response on both paths.
            if (fast_depth) begin
                held_depth   <= fbds_data[31:0];
                held_stencil <= fbds_data[39:32];
            end
            // A 32-byte PPC line refill repeats accesses to one beat.
            // Buffer hits use no AR bandwidth and can run beside a burst.
            if (req_sys_rd && sys_rd_hit && sys_port_free && !guest_rst && memory_ready &&
                !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight) begin
                sys_ack_q   <= 1'b1;
            end
            if (pf_reply) begin
                sys_buf_v     <= 1'b1;
                sys_ack_q   <= 1'b1;
            end
            if (geo_re) geo_ack_q <= 1'b1;
            if (snd_rd_hit) begin
                snd_mem_rdata <= snd_hit_word[snd_addr_q[3:1] * 16 +: 16];
                snd_mem_ack   <= 1'b1;
            end
            fbs_hit_pending <= fbs_re;
            if (fbs_hit_pending && !guest_rst && memory_ready) begin
                fb_scan_rgba <= ext_w32(fbs_buf_q, fb_scan_addr[2:0]);
                fb_scan_ack  <= 1'b1;
            end
            if (map_pending && map_request && !tgv_reset) begin
                tg_vram_rdata <= tg_vram_addr[13] ? names_q[tg_vram_addr[0]*32 +: 32] :
                                                  rows_q[tg_vram_addr[0]*32 +: 32];
                tg_vram_ack   <= 1'b1;
            end else if (req_tgv_rd && tgv_rd_hit && !tgv_reset && !req_ldr &&
                !ldr_wr_inflight && !ldr_rd_inflight) begin
                tg_vram_rdata <= tgv_q[tg_vram_addr[0]*32 +: 32];
                tg_vram_ack   <= 1'b1;
            end

            // Always accept B responses immediately
            axi_bready <= 1'b1;

            // Track B responses & decrement per-class / per-slot counters
            begin
                logic       b_hs;
                logic [6:0] b_meta;
                logic       b_is_ldr;
                logic [3:0] b_cls;
                logic [1:0] b_slot;
                logic       push_b;
                logic [6:0] push_b_meta;
                logic       cnt_inc_cls, cnt_dec_cls;
                logic [3:0] inc_cls, dec_cls;
                logic [1:0] inc_slot, dec_slot;
                logic       ldr_b_arrived;
                logic       pal_clr_done;

                b_hs        = axi_bvalid && axi_bready && (b_cnt != 6'd0);
                b_meta      = b_fifo[b_rd_ptr];
                b_is_ldr    = b_meta[6];
                b_slot      = b_meta[5:4];
                b_cls       = b_meta[3:0];
                push_b      = 1'b0;
                push_b_meta = 7'd0;
                cnt_inc_cls = 1'b0;
                inc_cls     = 4'd0;
                inc_slot    = 2'd0;
                cnt_dec_cls = b_hs && !b_is_ldr;
                dec_cls     = b_cls;
                dec_slot    = b_slot;

                ldr_b_arrived = b_hs && b_is_ldr && (b_cls == CLS_LDR);
                pal_clr_done  = pal_clr_active && (pal_clr_idx == 3'd7);

                if (b_hs) begin
                    if (axi_bresp != 2'b00) axi_fault <= 1'b1;
                    b_rd_ptr <= b_rd_ptr + 5'd1;
                end

                // Sweep all 8 words of a 32-byte loader clear beat into the on-chip palette shadow.
                if (pal_clr_active) begin
                    tg_pal_snoop_we    <= 1'b1;
                    tg_pal_snoop_addr  <= {pal_clr_base, pal_clr_idx};
                    tg_pal_snoop_be    <= 2'b11;
                    tg_pal_snoop_wdata <= 16'd0;
                    if (pal_clr_idx == 3'd7) begin
                        pal_clr_active <= 1'b0;
                    end else begin
                        pal_clr_idx <= pal_clr_idx + 3'd1;
                    end
                end

                // Ensure ldr_ack waits for both AXI B and any active 8-word palette clear sweep.
                if (ldr_b_arrived) begin
                    if (!pal_clr_active || pal_clr_done) begin
                        ldr_ack         <= 1'b1;
                        ldr_wr_inflight <= 1'b0;
                        ldr_wr_b_pend   <= 1'b0;
                    end else begin
                        ldr_wr_b_pend <= 1'b1;
                    end
                end else if (ldr_wr_b_pend && pal_clr_done) begin
                    ldr_ack         <= 1'b1;
                    ldr_wr_inflight <= 1'b0;
                    ldr_wr_b_pend   <= 1'b0;
                end

                // Reset guest caches/slots on guest_rst or !memory_ready
                if (guest_rst || !memory_ready) begin
                    sys_buf_v     <= 1'b0;
                    geo_valid     <= 32'd0;
                    fbc_buf_v     <= 1'b0;
                    fbds_valid  <= 64'd0;
                    fbs_valid   <= 1'b0;
                    frame_open   <= 1'b0;
                    preparing    <= 1'b0;
                    prepared     <= 1'b0;
                    spare_bursts <= 11'd0;
                    work_slot   <= 2'd1;
                    fb_ds_pend  <= 1'b0;
                    ds_upd_active <= 1'b0;
                    clr_pending <= 1'b0;
                end else begin
                    if (fb_scan_sof) fbs_valid <= 1'b0;
                    // Start only once geometry has reached its first
                    // depth pass. A colour clear alone may be a fill.
                    if (frame_open && fb_clr_ack && !clr_is_fb_r) preparing <= 1'b1;
                    if (fb_frame_done) begin
                        frame_open <= 1'b0;
                        preparing <= 1'b0;
                    end
                    if (fb_clr_ack || (fb_wr_req && fb_wr_rgba_we)) prepared <= 1'b0;
                    if (fb_frame_start) begin
                        logic [1:0] target;
                        logic ready;
                        ready = spare_bursts == 11'd1488 && !reserved[spare_slot];
                        target = ready ? spare_slot : pick_free_slot(reserved);
                        work_slot <= target;
                        prepared <= ready;
                        frame_open <= 1'b1;
                        preparing <= 1'b0;
                        // If all four are occupied, the current scan
                        // becomes the next spare only after a page flip.
                        spare_slot <= &(reserved | (4'b1 << target)) ?
                                      next_scan : pick_free_slot(reserved | (4'b1 << target));
                        spare_bursts <= 11'd0;
                        fbc_buf_v <= 1'b0;
                    end
                    if ((ldr_req && ldr_we) || axi_fault) begin
                        frame_open <= 1'b0;
                        preparing <= 1'b0;
                        prepared <= 1'b0;
                        spare_bursts <= 11'd0;
                    end
                    if (fb_clr_req && !fb_clr_ack && !interleaved && !clr_pending && (wr_state != WR_CLR_DRAIN) &&
                        (wr_state != WR_CLR_BURST) && (wr_state != WR_CLR_WAIT)) begin
                        clr_pending <= 1'b1;
                        clr_is_fb_r <= fb_clr_is_fb;
                        clr_color <= fb_clr_is_fb ? fb_clr_rgba : 32'd0;
                        clr_left   <= fb_clr_is_fb ? fb_clr_left   : 9'd0;
                        clr_right  <= fb_clr_is_fb ? fb_clr_right  : 9'd496;
                        clr_top    <= fb_clr_is_fb ? fb_clr_top    : 9'd0;
                        clr_bottom <= fb_clr_is_fb ? fb_clr_bottom : 9'd384;
                        clr_row  <= 9'd0;
                        clr_word <= 6'd0;
                    end
                end

                // Clear ds_upd_active after 1-cycle write-update completes
                if (ds_upd_active) ds_upd_active <= 1'b0;

                // Guest Write Push -> Write FIFO
                if (wf_push) wf_wr_ptr <= wf_wr_ptr + 4'd1;
                if (wf_push_c) begin
                    cnt_inc_cls  = wf_push;
                    inc_cls      = wf_push_cls_c;
                    inc_slot     = wf_push_slot_c;

                    if (fb_ds_pend) begin
                        // Second half of dual FB_COL + FB_DS write
                        fb_ds_pend <= 1'b0;
                        ds_upd_active <= 1'b1;
                        ds_upd_set    <= depth_beat(fb_ds_pend_addr);
                        ds_upd_tag    <= fb_ds_pend_addr[17:13];
                        ds_upd_lane   <= fb_ds_pend_addr[2:0];
                        ds_upd_data   <= fb_ds_pend_data;
                    end else begin
                        wr_mask <= wr_mask_next;
                        unique case (wr_pick)
                            3'd0: begin
                                sys_buf_v   <= 1'b0;
                            end
                            3'd1: begin
                                // A store to another physical line may map to the
                                // update log's set. Keep the matching data hot.
                                if (r3d_rd_hit) geo_valid[geo_set] <= 1'b0;
                            end
                            3'd2: begin
                                tex_ack <= 1'b1;
                            end
                            3'd3: begin
                                fbc_buf_v <= 1'b0;
                                // The FIFO has space for both halves. Capture
                                // all depth fields before releasing the client.
                                fb_wr_ack <= 1'b1;
                                if (fb_wr_rgba_we && fb_wr_ds_we) begin
                                    fb_ds_pend      <= 1'b1;
                                    fb_ds_pend_addr <= ds_write;
                                    fb_ds_pend_data <= wf_dsd;
                                end else begin
                                    if (fb_wr_ds_we) begin
                                        ds_upd_active <= 1'b1;
                                        ds_upd_set    <= depth_beat(ds_write);
                                        ds_upd_tag    <= ds_write[17:13];
                                        ds_upd_lane   <= fb_wr_addr[2:0];
                                        ds_upd_data   <= wf_dsd;
                                    end
                                end
                            end
                            3'd4: begin
                                tg_vram_ack <= 1'b1;
                            end
                            3'd5: begin
                                tg_pal_ack <= 1'b1;
                            end
                            3'd6: snd_mem_ack <= 1'b1;
                            default: ;
                        endcase
                    end
                end else if (can_push_wr && wr_found &&
                             ((wr_pick == 3'd0 && sys_ro) ||
                              (wr_pick == 3'd1 && r3d_ro) ||
                              (wr_pick == 3'd3 && !fb_wr_rgba_we && !fb_wr_ds_we) ||
                              (wr_pick == 3'd6 && snd_ro))) begin
                    // Drop guest R/O writes or empty FB writes immediately
                    wr_mask <= wr_mask_next;
                    if (wr_pick == 3'd0)      sys_ack_q <= 1'b1;
                    else if (wr_pick == 3'd1) geo_ack_q <= 1'b1;
                    else if (wr_pick == 3'd3) fb_wr_ack   <= 1'b1;
                    else                      snd_mem_ack <= 1'b1;
                end

                // Read-side wf_mem prefetch flag
                if (wf_re) wf_rd_ptr <= wf_rd_ptr + 4'd1;
                if (wf_re || wf_issue) wf_q_valid <= wf_re;

                // -------------------------------------------------------------
                // AXI4 Write Engine (independent of Read Engine)
                // -------------------------------------------------------------
                unique case (wr_state)
                    WR_IDLE: begin
                        axi_awvalid <= 1'b0;
                        axi_wvalid  <= 1'b0;
                        axi_awlen   <= 8'd0;
                        axi_wlast   <= 1'b1;

                        if (memory_ready) begin
                            // Strictly drain wf_mem BEFORE entering clear or loader paths.
                            if (clr_pending && (wf_cnt == 5'd0) && !wf_q_valid &&
                                         !fb_ds_pend && !ds_upd_active) begin
                                wr_state <= WR_CLR_DRAIN;
                            end else if (req_ldr && ldr_we && loader_staged && (wf_cnt == 5'd0) && !wf_q_valid &&
                                         (b_cnt == 6'd0) && (rd_state == RD_IDLE) && !has_follow && !fb_ds_pend &&
                                         !ds_upd_active && !pal_clr_active && !ldr_wr_b_pend) begin
                                ldr_started     <= 1'b1;
                                ldr_wr_inflight <= 1'b1;
                                sys_buf_v       <= 1'b0;
                                geo_valid       <= 32'd0;
                                fbc_buf_v       <= 1'b0;
                                fbds_valid      <= 64'd0;
                                fbs_valid       <= 1'b0;
                                wr_cur_is_ldr   <= 1'b1;
                                wr_cur_cls      <= CLS_LDR;
                                wr_cur_slot     <= 2'd0;
                                axi_awaddr      <= {ldr_addr[28:5], 5'b00000};
                                axi_awlen       <= 8'd0;
                                axi_awvalid     <= 1'b1;
                                axi_wvalid      <= 1'b1;
                                axi_wlast       <= 1'b1;
                                aw_done         <= 1'b0;
                                w_done          <= 1'b0;
                                if (!ldr_addr[28] && ldr_addr[27:17] == 11'b0001_0101_000) begin
                                    if (ldr_clear_beat) begin
                                        pal_clr_active <= 1'b1;
                                        pal_clr_base   <= ldr_addr[16:5];
                                        pal_clr_idx    <= 3'd0;
                                    end else begin
                                        tg_pal_snoop_we    <= 1'b1;
                                        tg_pal_snoop_addr  <= ldr_addr[16:2];
                                        tg_pal_snoop_be    <= ldr_be[1:0];
                                        tg_pal_snoop_wdata <= ldr_wdata[15:0];
                                    end
                                end
                                if (ldr_clear_beat) begin
                                    axi_wstrb <= 32'hFFFF_FFFF;
                                end else begin
                                    axi_wstrb <= {28'd0, ldr_be} << {ldr_addr[4:2], 2'b00};
                                end
                                wr_state <= WR_ISSUE;
                            end else if (start_spare) begin
                                wr_state <= WR_CLR_BURST;
                                background <= 1'b1;
                                spare_bursts <= spare_bursts + 1'b1;
                                axi_awaddr <= {7'b0_0001_11, spare_slot, spare_bursts, 9'd0};
                                axi_awlen <= 8'd15;
                                axi_awvalid <= 1'b1;
                                axi_wvalid <= 1'b1;
                                axi_wstrb <= '1;
                                axi_wlast <= 1'b0;
                                aw_done <= 1'b0;
                                w_done <= 1'b0;
                                clr_beat_cnt <= 0;
                            end
                        end
                    end

                    WR_ISSUE: begin
                        if (axi_awvalid && axi_awready) begin
                            axi_awvalid <= 1'b0;
                            aw_done     <= 1'b1;
                        end
                        if (axi_wvalid && axi_wready) begin
                            axi_wvalid <= 1'b0;
                            w_done     <= 1'b1;
                        end
                        if (write_sent) begin
                            push_b      = 1'b1;
                            push_b_meta = {wr_cur_is_ldr, wr_cur_slot, wr_cur_cls};
                            wr_state    <= interleaved ? WR_CLR_BURST : WR_IDLE;
                            interleaved <= 1'b0;
                        end
                    end

                    WR_CLR_DRAIN: begin
                        if (!filling_depth && (wf_cnt == 5'd0) && !wf_q_valid && (b_cnt == 6'd0) && !fb_ds_pend && !ds_upd_active) begin
                            clr_pending <= 1'b0;
                            clear_gap   <= 3'd0;
                            if (clr_is_fb_r) begin
                                fbc_buf_v     <= 1'b0;
                                clr_next_beat <= {6'b0001_11, work_slot, 15'd0};
                                clr_burst_rem <= prepared && clr_color == 0 && full_clear ?
                                                 12'd0 : 12'd1488; // 1488 x 16 x 8 px = 190,464
                            end else begin
                                fbds_valid    <= 64'd0;
                                clr_next_beat <= 23'h0C_0000; // 0x0180_0000 >> 5
                                clr_burst_rem <= 12'd1488; // 1488 x 16 x 8 px = 190,464
                            end
                            wr_state <= WR_CLR_BURST;
                        end
                    end

                    WR_CLR_BURST: begin
                        if (!axi_awvalid && !axi_wvalid) begin
                            if (clr_burst_rem == 12'd0) begin
                                wr_state <= WR_CLR_WAIT;
                            end else if (wf_issue) begin
                                interleaved <= 1'b1;
                                clear_gap   <= clear_gap - 3'd1;
                            end else if (check_clear && check_ready && !ds_written_q) begin
                                clr_next_beat <= clr_next_beat + 23'd16;
                                clr_burst_rem <= clr_burst_rem - 12'd1;
                                // A long clean run must also leave room for
                                // unrelated producers, just like a burst.
                                if (clr_next_beat[11:9] == 3'd7)
                                    clear_gap <= 3'd4;
                            end else if (b_cnt < 6'd32 && (!check_clear || check_ready)) begin
                                axi_awaddr    <= {1'b0, clr_next_beat, 5'b00000};
                                axi_awlen     <= 8'd15;
                                axi_awvalid   <= 1'b1;
                                axi_wstrb     <= clr_strobe;
                                axi_wvalid    <= 1'b1;
                                axi_wlast     <= 1'b0;
                                aw_done       <= 1'b0;
                                w_done        <= 1'b0;
                                clr_beat_cnt  <= 4'd0;
                                clr_next_beat <= clr_next_beat + 23'd16;
                                clr_burst_rem <= clr_burst_rem - 12'd1;
                            end
                        end else begin
                            logic aw_ok, last_hs;
                            aw_ok   = aw_done || axi_awready;
                            last_hs = 1'b0;
                            if (axi_awvalid && axi_awready) begin
                                axi_awvalid <= 1'b0;
                                aw_done     <= 1'b1;
                            end
                            if (axi_wvalid && axi_wready) begin
                                if (!background) begin
                                    clr_word <= clr_next_word;
                                    clr_row  <= clr_issue_row;
                                    axi_wstrb <= clr_strobe;
                                end
                                if (clr_beat_cnt == 4'd15) begin
                                    axi_wvalid <= 1'b0;
                                    axi_wlast  <= 1'b0;
                                    last_hs     = 1'b1;
                                end else begin
                                    clr_beat_cnt <= clr_beat_cnt + 4'd1;
                                    axi_wlast    <= (clr_beat_cnt == 4'd14);
                                end
                            end
                            if (aw_ok && (last_hs || !axi_wvalid)) begin
                                push_b      = 1'b1;
                                // Bulk clear suppresses wr_cls_cnt decrement (bit 5=1) and ldr_ack (cls!=CLS_LDR).
                                push_b_meta = {1'b1, 2'd0, CLS_SYS};
                                clear_gap <= 3'd4;
                                if (background) begin
                                    background <= 1'b0;
                                    wr_state <= WR_IDLE;
                                end
                                aw_done     <= 1'b0;
                            end
                        end
                    end

                    WR_CLR_WAIT: begin
                        if (b_cnt == 6'd0) begin
                            fb_clr_ack <= 1'b1;
                            wr_state   <= WR_IDLE;
                        end
                    end

                    default: wr_state <= WR_IDLE;
                endcase

                // Reload the output registers only once both halves of any
                // previous AXI transaction have been accepted.
                if (wf_issue) begin
                    wr_cur_is_ldr  <= 1'b0;
                    wr_cur_slot    <= wf_q[316:315];
                    wr_cur_cls     <= wf_q[314:311];
                    axi_awaddr     <= {1'b0, wf_q[310:288], 5'b00000};
                    axi_awlen      <= 8'd0;
                    axi_awvalid    <= 1'b1;
                    axi_wstrb      <= wf_q[287:256];
                    axi_wlast      <= 1'b1;
                    axi_wvalid     <= 1'b1;
                    aw_done        <= 1'b0;
                    w_done         <= 1'b0;
                    wr_state       <= WR_ISSUE;
                end

                // Maintain wf_cnt, b_cnt, wr_cls_cnt, slot_wr_cnt atomically
                case ({wf_push, wf_issue})
                    2'b10:   wf_cnt <= wf_cnt + 5'd1;
                    2'b01:   wf_cnt <= wf_cnt - 5'd1;
                    default: ;
                endcase

                if (push_b) begin
                    b_fifo[b_wr_ptr] <= push_b_meta;
                    b_wr_ptr         <= b_wr_ptr + 5'd1;
                end
                case ({push_b, b_hs})
                    2'b10:   b_cnt <= b_cnt + 6'd1;
                    2'b01:   b_cnt <= b_cnt - 6'd1;
                    default: ;
                endcase

                for (int c = 0; c < 11; c++) begin
                    logic ci, cd;
                    ci = cnt_inc_cls && (inc_cls == 4'(c));
                    cd = cnt_dec_cls && (dec_cls == 4'(c));
                    case ({ci, cd})
                        2'b10:   wr_cls_cnt[c] <= wr_cls_cnt[c] + 6'd1;
                        2'b01:   wr_cls_cnt[c] <= wr_cls_cnt[c] - 6'd1;
                        default: ;
                    endcase
                end

                for (int s = 0; s < 4; s++) begin
                    logic si, sd;
                    case ({cnt_inc_cls && inc_cls == CLS_SYS && inc_slot == 2'(s),
                           cnt_dec_cls && dec_cls == CLS_SYS && dec_slot == 2'(s)})
                        2'b10: sys_wr_cnt[s] <= sys_wr_cnt[s] + 6'd1;
                        2'b01: sys_wr_cnt[s] <= sys_wr_cnt[s] - 6'd1;
                        default: ;
                    endcase
                    case ({cnt_inc_cls && inc_cls == CLS_SND && inc_slot == 2'(s),
                           cnt_dec_cls && dec_cls == CLS_SND && dec_slot == 2'(s)})
                        2'b10: snd_wr_cnt[s] <= snd_wr_cnt[s] + 6'd1;
                        2'b01: snd_wr_cnt[s] <= snd_wr_cnt[s] - 6'd1;
                        default: ;
                    endcase
                    case ({cnt_inc_cls && inc_cls == CLS_FB_DS && inc_slot == 2'(s),
                           cnt_dec_cls && dec_cls == CLS_FB_DS && dec_slot == 2'(s)})
                        2'b10: ds_wr_cnt[s] <= ds_wr_cnt[s] + 6'd1;
                        2'b01: ds_wr_cnt[s] <= ds_wr_cnt[s] - 6'd1;
                        default: ;
                    endcase
                    si = cnt_inc_cls && (inc_cls == CLS_FB_COL) && (inc_slot == 2'(s));
                    sd = cnt_dec_cls && (dec_cls == CLS_FB_COL) && (dec_slot == 2'(s));
                    case ({si, sd})
                        2'b10:   slot_wr_cnt[s] <= slot_wr_cnt[s] + 6'd1;
                        2'b01:   slot_wr_cnt[s] <= slot_wr_cnt[s] - 6'd1;
                        default: ;
                    endcase
                end
            end

            // -----------------------------------------------------------------
            // AXI4 Read Engine (independent of Write Engine)
            // -----------------------------------------------------------------
            if (sys_outstanding && (guest_rst || !memory_ready))
                sys_aborted <= 1'b1;
            if (guest_rst || !memory_ready) begin
                if (rd_client == RCL_TRI) tri_aborted <= 1'b1;
                if (depth_reserved) ds_fill_error <= 1'b1;
                if (snd_outstanding) snd_aborted <= 1'b1;
                if (held == NEXT_GEO || queued == NEXT_GEO || (rd_state == RD_AR && rd_client == RCL_R3D))
                    geo_error <= 1'b1;
                if (held == NEXT_TC || queued == NEXT_TC || rd_state == RD_TC_FILL ||
                    (rd_state == RD_AR && rd_client == RCL_TC))
                    tc_error <= 1'b1;
            end
            // A host store may race a speculative read. Drain the burst
            // but never install old data after the invalidation.
            if (geo_stale && (rd_state == RD_R3D_FILL || (rd_state == RD_AR && rd_client == RCL_R3D)))
                geo_error <= 1'b1;
            if (anticipating && (guest_rst || !memory_ready || req_tex || req_ldr))
                cancelled <= 1'b1;
            // A sound miss would win the next idle grant. Post its
            // single beat early. Like system and depth requests it
            // retains its reservation through any earlier replies.
            if (follow_slot && (stream_active || ordinary_read) && snd_rd_elig) begin
                queued      <= NEXT_SND;
                follow_lane <= {snd_byte_addr[1], snd_byte_addr[4:2]};
                snd_aborted <= 1'b0;
                axi_araddr  <= {snd_byte_addr[28:5], 5'b0};
                axi_arlen   <= 8'd0;
                axi_arvalid <= 1'b1;
            end else if (allow_system && follow_slot && sys_rd_elig) begin
                queued      <= NEXT_SYS;
                sys_aborted <= 1'b0;
                axi_araddr  <= {1'b0, sys_byte_addr[27:5], 5'b00000};
                axi_arlen   <= 8'(read_ahead);
                sys_left    <= read_ahead;
                sys_first   <= 1'b1;
                sys_safe    <= safe_now;
                axi_arvalid <= 1'b1;
            end else if (follow_slot && allow_depth && follow_depth) begin
                queued <= NEXT_DS;
                follow_lane <= {1'b0, ds_read[2:0]};
                rd_ds_addr_r <= ds_read;
                rd_fb_need_rgba_r <= 1'b0;
                ds_fill_error <= 1'b0;
                pair_depth <= follow_pair;
                axi_araddr <= {9'h018, ds_read[17:7], 9'd0};
                axi_arlen <= follow_pair ? 8'd31 : 8'd15;
                axi_arvalid <= 1'b1;
            end else if (follow_slot && allow_graphics && (follow_tc || follow_geo)) begin
                axi_arvalid <= 1'b1;
                axi_arlen   <= 8'd15;
                if (follow_tc) begin
                    queued     <= NEXT_TC;
                    tc_error   <= 1'b0;
                    axi_araddr <= {1'b0, tc_byte_addr};
                end else begin
                    queued             <= NEXT_GEO;
                    geo_error          <= 1'b0;
                    geo_valid[geo_set] <= 1'b0;
                    axi_araddr         <= {r3d_byte_addr[28:9], 9'b0};
                end
            end else if (follow_slot && allow_graphics && rd_state == RD_TC_FILL &&
                         held != NEXT_TC && tc_mem_next[14] && !tc_error && wr_cls_cnt[CLS_TEX] == 0 && !req_tex) begin
                // The tag pipeline has identified the next miss. Use
                // only the free follow-up slot behind a demand burst.
                anticipating <= 1'b1;
                cancelled <= 1'b0;
                queued       <= NEXT_TC;
                axi_araddr   <= {6'b0_0011_0, tc_mem_next[13:0], 9'd0};
                axi_arlen    <= 8'd15;
                axi_arvalid  <= 1'b1;
            end else if (!already_sent && has_follow && rd_state != RD_IDLE &&
                         (!axi_arvalid || axi_arready)) begin
                held         <= queued;
                held_beat    <= axi_araddr[28:5];
                held_lane    <= follow_lane;
                queued       <= NEXT_NONE;
                axi_arvalid  <= 1'b0;
            end else if (has_follow && axi_arready) begin
                axi_arvalid <= 1'b0;
            end
            unique case (rd_state)
                RD_IDLE: begin
                    axi_arvalid <= 1'b0;
                    if (!has_follow) axi_arlen <= 8'd0;
                    axi_rready  <= 1'b0;

                    // Drain through the last queued reply after seven
                    // handovers. Wait for a normal arbitration turn
                    // even if an urgent sample is the next grant.
                    if (has_follow) begin
                        if (!(&chain)) chain <= chain + 1'b1;
                    end else if (!snd_rd_elig) chain <= 3'd0;
                    if (has_follow) begin
                        // Promote the oldest request. A stalled address
                        // and length stay on AR until the handshake, even
                        // when they belong to the younger request.
                        held <= NEXT_NONE;
                        if (!already_sent) queued <= NEXT_NONE;
                        else axi_arvalid <= axi_arvalid && !axi_arready;
                        rd_client   <= snd_follow ? RCL_SND : sys_follow ? RCL_SYS :
                                       depth_follow ? RCL_FB_RD :
                                       first == NEXT_TC ? RCL_TC : RCL_R3D;
                        if (depth_follow) ds_replied <= 1'b0;
                        rd_fill_cnt <= 4'd0;
                        rd_beat     <= already_sent ? held_beat : axi_araddr[28:5];
                        rd_sub      <= already_sent ? held_lane : follow_lane;
                        if (!already_sent && axi_arvalid && !axi_arready) begin
                            axi_arvalid <= 1'b1;
                            rd_state    <= RD_AR;
                        end else if (depth_follow) begin
                            axi_rready  <= !updating_next;
                            rd_state    <= RD_FBDS_FILL;
                        end else if (first == NEXT_TC && anticipating) begin
                            rd_state <= RD_VERIFY;
                        end else begin
                            axi_rready  <= 1'b1;
                            rd_state    <= (sys_follow || snd_follow) ? RD_R :
                                           first == NEXT_TC ? RD_TC_FILL : RD_R3D_FILL;
                        end
                    end else if (memory_ready) begin
                        if (req_ldr && !ldr_we && (wf_cnt == 5'd0) && !wf_q_valid &&
                            (b_cnt == 6'd0) && (wr_state == WR_IDLE) && !fb_ds_pend &&
                            !ds_upd_active && !pal_clr_active && !ldr_wr_b_pend) begin
                            rd_client       <= RCL_LDR;
                            ldr_started     <= 1'b1;
                            ldr_rd_inflight <= 1'b1;
                            rd_beat         <= ldr_addr[28:5];
                            rd_sub          <= {1'b0, ldr_addr[4:2]};
                            axi_araddr      <= {ldr_addr[28:5], 5'b00000};
                            axi_arlen       <= 8'd0;
                            axi_arvalid     <= 1'b1;
                            rd_state        <= RD_AR;
                        end else if (!guest_rst && !req_ldr && !ldr_wr_inflight && !ldr_rd_inflight && (snd_rd_elig || rd_found)) begin
                            if (snd_rd_elig) begin
                                rd_client   <= RCL_SND;
                                snd_aborted <= 1'b0;
                                rd_beat     <= snd_byte_addr[28:5];
                                rd_sub      <= {snd_byte_addr[1], snd_byte_addr[4:2]};
                                axi_araddr  <= {snd_byte_addr[28:5], 5'b00000};
                                axi_arlen   <= 8'd0;
                                axi_arvalid <= 1'b1;
                                rd_state    <= RD_AR;
                            end else begin
                            rd_rr_ptr <= rd_pick + 3'd1;
                            unique case (rd_pick)
                                3'd0: begin // sys_rd
                                    rd_client <= RCL_SYS;
                                    sys_aborted <= 1'b0;
                                    rd_beat   <= {1'b0, sys_byte_addr[27:5]};
                                    axi_araddr  <= {1'b0, sys_byte_addr[27:5], 5'b00000};
                                    axi_arlen   <= 8'(read_ahead);
                                    sys_left    <= read_ahead;
                                    sys_first   <= 1'b1;
                                    sys_safe    <= safe_now;
                                    axi_arvalid <= 1'b1;
                                    rd_state    <= RD_AR;
                                end
                                3'd1: begin // geometry or upload data
                                    rd_client          <= RCL_R3D;
                                    rd_beat            <= r3d_byte_addr[28:5];
                                    rd_fill_cnt        <= 4'd0;
                                    geo_error          <= 1'b0;
                                    geo_valid[geo_set] <= 1'b0;
                                    axi_araddr         <= {r3d_byte_addr[28:9], 9'b0};
                                    axi_arlen          <= 8'd15;
                                    axi_arvalid        <= 1'b1;
                                    rd_state           <= RD_AR;
                                end
                                3'd2: begin // aligned tile, never crosses a 4 KiB boundary
                                    rd_client   <= RCL_TC;
                                    rd_fill_cnt <= 4'd0;
                                    tc_error    <= 1'b0;
                                    axi_araddr  <= {1'b0, tc_byte_addr};
                                    axi_arlen   <= 8'd15;
                                    axi_arvalid <= 1'b1;
                                    rd_state    <= RD_AR;
                                end
                                3'd3: begin // fb_rd (depth miss or colour requested)
                                    rd_client         <= RCL_FB_RD;
                                    rd_fb_addr_r      <= fb_rd_addr;
                                    rd_ds_addr_r      <= ds_read;
                                    rd_sub            <= {1'b0, ds_read[2:0]};
                                    rd_fb_need_rgba_r <= fb_rd_need_rgba;
                                    rd_state          <= RD_FBDS_TAG;
                                end
                                3'd4: begin // fb_scan
                                    rd_client      <= map_busy ? RCL_MAP : RCL_FB_SCN;
                                    rd_fb_addr_r   <= fb_scan_addr;
                                    rd_sub         <= {1'b0, fb_scan_addr[2:0]};
                                    rd_scan_slot_r <= scan_slot;
                                    rd_scan_tag_r  <= {scan_slot, fb_scan_addr[17:7]};
                                    rd_fill_cnt <= 4'd0;
                                    axi_araddr  <= {1'b0, map_busy ? map_burst_byte : fb_sc_burst_byte};
                                    axi_arlen   <= 8'd15;
                                    axi_arvalid <= 1'b1;
                                    rd_state    <= RD_AR;
                                end
                                3'd5: begin // tgv_rd
                                    rd_client <= RCL_TGV;
                                    rd_beat   <= {1'b0, tgv_byte_addr[27:5]};
                                    rd_sub    <= {1'b0, tgv_byte_addr[4:2]};
                                    axi_araddr  <= {1'b0, tgv_byte_addr[27:5], 5'b00000};
                                    axi_arlen   <= 8'd0;
                                    axi_arvalid <= 1'b1;
                                    rd_state    <= RD_AR;
                                end
                                3'd6: begin // tgp_rd (direct AXI read; hot path uses ONCHIP_TG_PAL)
                                    rd_client   <= RCL_TGP;
                                    rd_beat     <= {1'b0, tgp_byte_addr[27:5]};
                                    rd_sub      <= {1'b0, tgp_byte_addr[4:2]};
                                    axi_araddr  <= {1'b0, tgp_byte_addr[27:5], 5'b00000};
                                    axi_arlen   <= 8'd0;
                                    axi_arvalid <= 1'b1;
                                    rd_state    <= RD_AR;
                                end
                                3'd7: begin // triangle overflow, one or four aligned records
                                    rd_client   <= RCL_TRI;
                                    rd_fill_cnt <= tri_rd_four ? 4'd15 : 4'd3;
                                    tri_aborted <= 1'b0;
                                    axi_araddr  <= {1'b0, TRI_BASE, tri_rd_addr, 7'd0};
                                    axi_arlen   <= tri_rd_four ? 8'd15 : 8'd3;
                                    axi_arvalid <= 1'b1;
                                    rd_state    <= RD_AR;
                                end
                                default: ;
                            endcase
                            end
                        end else if (start_hint) begin
                            rd_client                   <= RCL_R3D;
                            rd_beat                     <= {hint_line, 4'd0};
                            rd_fill_cnt                 <= 4'd0;
                            geo_error                   <= 1'b0;
                            geo_valid[hint_line[13:9]]  <= 1'b0;
                            axi_araddr                  <= {hint_line, 9'd0};
                            axi_arlen                   <= 8'd15;
                            axi_arvalid                 <= 1'b1;
                            rd_state                    <= RD_AR;
                        end
                    end
                end

                RD_FBDS_TAG: begin
                    if (fbds_hit || ds_allocate_zero) begin
                        if (ds_allocate_zero) fbds_valid[depth_index(rd_ds_addr_r)] <= 1'b1;
                        if (rd_fb_need_rgba_r) begin
                            fbrd_depth_r   <= ds_allocate_zero ? 32'd0 : fbds_data[31:0];
                            fbrd_stencil_r <= ds_allocate_zero ? 8'd0 : fbds_data[39:32];
                            rd_state <= RD_FBC_CHK;
                        end else begin
                            held_depth <= 32'd0;
                            held_stencil <= 8'd0;
                            slow_ack <= 1'b1;
                            rd_state <= RD_IDLE;
                        end
                    end else if (!fb_ds_pend && ds_wr_cnt[rd_ds_addr_r[8:7]] == 6'd0 &&
                                 (!ds_map_valid || (!ds_map_collision && ds_written_q))) begin
                        // Fetch one 512-byte tile or a safe aligned pair.
                        rd_fill_cnt <= 4'd0;
                        axi_araddr  <= {9'h018, rd_ds_addr_r[17:7], 9'd0};
                        ds_fill_error <= guest_rst || !memory_ready;
                        pair_depth  <= pair_safe;
                        axi_arlen   <= pair_safe ? 8'd31 : 8'd15;
                        axi_arvalid <= 1'b1;
                        rd_state    <= RD_AR;
                    end
                end

                RD_AR: begin
                    if (guest_rst || !memory_ready) ds_fill_error <= 1'b1;
                    if (axi_arready) begin
                        axi_arvalid <= 1'b0;
                        axi_rready  <= rd_client != RCL_FB_RD || !updating_next;
                        if (anticipating) begin
                            axi_rready <= 1'b0;
                            rd_state <= RD_VERIFY;
                        end else if (rd_client == RCL_FB_RD) begin
                            rd_state <= RD_FBDS_FILL;
                            ds_replied <= 1'b0;
                            if (guest_rst || !memory_ready) ds_fill_error <= 1'b1;
                        end else if (rd_client == RCL_FB_SCN || rd_client == RCL_MAP) rd_state <= RD_FBS_FILL;
                        else if (rd_client == RCL_R3D)    rd_state <= RD_R3D_FILL;
                        else if (rd_client == RCL_TC)     rd_state <= RD_TC_FILL;
                        else if (rd_client == RCL_TRI)    rd_state <= RD_TRI_FILL;
                        else                              rd_state <= RD_R;
                    end
                end

                RD_R: begin
                    if (axi_rvalid) begin
                        if (axi_rresp != 2'b00 ||
                            axi_rlast != (rd_client != RCL_SYS || sys_left == 0))
                            axi_fault <= 1'b1;
                        axi_rready <= 1'b0;
                        unique case (rd_client)
                            RCL_SYS: if (sys_reply) begin
                                sys_buf_v     <= axi_rresp == 2'b00 && axi_rlast == (sys_left == 0);
                                sys_ack_q   <= 1'b1;
                            end
                            RCL_TGV: begin
                                tg_vram_rdata <= return_word;
                                tg_vram_ack   <= 1'b1;
                            end
                            RCL_TGP: begin
                                tg_pal_rdata <= return_word;
                                tg_pal_ack   <= 1'b1;
                            end
                            RCL_SND: if (!snd_aborted && !guest_rst && memory_ready) begin
                                snd_mem_rdata <= rd_sub[3] ? return_word[31:16] : return_word[15:0];
                                snd_mem_ack   <= 1'b1;
                            end
                            RCL_LDR: begin
                                ldr_rdata       <= return_word;
                                ldr_ack         <= 1'b1;
                                ldr_rd_inflight <= 1'b0;
                            end
                            default: ;
                        endcase
                        if (rd_client == RCL_SYS && !axi_rlast) begin
                            // Also drain an overlong response after flagging
                            // it. Never return the prefetched tail to the CPU.
                            axi_rready <= 1'b1;
                            sys_first <= 1'b0;
                            if (sys_left != 0) sys_left <= sys_left - 1'b1;
                            rd_beat[5 +: PF_BITS] <= rd_beat[5 +: PF_BITS] + 1'b1;
                        end else rd_state <= RD_IDLE;
                    end
                end

                RD_TRI_FILL: if (axi_rvalid && axi_rready) begin
                    if (axi_rresp != 0 || axi_rlast != (rd_fill_cnt == 0))
                        axi_fault <= 1'b1;
                    if (axi_rlast) begin
                        axi_rready <= 1'b0;
                        rd_state   <= RD_IDLE;
                    end else rd_fill_cnt <= rd_fill_cnt - 1'b1;
                end

                RD_R3D_FILL: begin
                    // Only the last clean beat makes the line visible.
                    // The held request then takes the normal read-hit path.
                    if (guest_rst || !memory_ready) geo_error <= 1'b1;
                    if (axi_rvalid) begin
                        if (axi_rresp != 2'b00 || axi_rlast != (&rd_fill_cnt)) begin
                            axi_fault <= 1'b1;
                            geo_error <= 1'b1;
                        end
                        if (geo_commit) geo_valid[rd_beat[13:9]] <= 1'b1;
                        if (axi_rlast) begin
                            axi_rready <= 1'b0;
                            rd_state   <= RD_IDLE;
                        end else begin
                            rd_fill_cnt <= rd_fill_cnt + 4'd1;
                        end
                    end
                end

                RD_VERIFY: begin
                    // AR may already be accepted. A changed or cancelled
                    // hint drains through RLAST without publishing any row.
                    if (req_tc || (&verify_limit) || tc_error || cancelled || guest_rst || !memory_ready) begin
                        if (!tc_rd_elig || tc_mem_addr != rd_beat[22:9] || cancelled ||
                            req_tex || req_ldr || guest_rst || !memory_ready)
                            tc_error <= 1'b1;
                        anticipating <= 1'b0;
                        verify_limit <= 0;
                        rd_state <= RD_TC_FILL;
                        axi_rready <= 1'b1;
                    end else verify_limit <= verify_limit + 5'd1;
                end
                RD_TC_FILL: begin
                    if (axi_rvalid) begin
                        // A bad or short burst cannot publish row 15. Drain
                        // through RLAST. A held request then restarts at row 0.
                        if (axi_rresp != 2'b00 || axi_rlast != (&rd_fill_cnt)) begin
                            axi_fault <= 1'b1;
                            tc_error  <= 1'b1;
                        end else if (!tc_error && !guest_rst && memory_ready) begin
                            tc_mem_ack   <= 1'b1;
                            tc_mem_row   <= rd_fill_cnt;
                        end
                        if (axi_rlast) begin
                            axi_rready <= 1'b0;
                            rd_state   <= RD_IDLE;
                        end else begin
                            rd_fill_cnt <= rd_fill_cnt + 4'd1;
                        end
                    end
                end

                RD_FBDS_FILL: begin
                    axi_rready <= !updating_next;
                    if (guest_rst || !memory_ready || (axi_rvalid && axi_rready && axi_rresp != 0))
                        ds_fill_error <= 1'b1;
                    if (axi_rvalid && axi_rready) begin
                        // Publish only a complete line. An early RLAST must
                        // never expose mixed old and new beats.
                        fbds_valid[depth_index(rd_ds_addr_r)] <= rd_fill_cnt == 4'd15 && (axi_rlast != pair_depth) &&
                            !ds_fill_error && axi_rresp == 0 && !guest_rst && memory_ready;
                        if (axi_rlast != (!pair_depth && rd_fill_cnt == 4'd15)) axi_fault <= 1'b1;
                        if (!ds_replied && rd_fill_cnt == rd_ds_addr_r[6:3]) begin
                            logic [39:0] dw;
                            dw             = unpack_ds(return_word);
                            fbrd_depth_r   <= dw[31:0];
                            fbrd_stencil_r <= dw[39:32];
                            if (!rd_fb_need_rgba_r && !axi_rlast && (pair_depth || rd_fill_cnt != 4'd15) &&
                                axi_rresp == 0 && !ds_fill_error && !guest_rst && memory_ready) begin
                                held_depth   <= dw[31:0];
                                held_stencil <= dw[39:32];
                                slow_ack     <= 1'b1;
                                ds_replied   <= 1'b1;
                            end
                        end
                        if (axi_rresp != 2'b00) axi_fault <= 1'b1;
                        if (pair_depth && !axi_rlast && rd_fill_cnt == 4'd15) begin
                            rd_ds_addr_r[7] <= 1'b1;
                            pair_depth <= 1'b0;
                            rd_fill_cnt <= 0;
                        end else if (axi_rlast || rd_fill_cnt == 4'd15) begin
                            axi_rready <= 1'b0;
                            if (ds_replied || ds_fill_error || guest_rst || !memory_ready ||
                                axi_rresp != 0 || !axi_rlast || pair_depth || rd_fill_cnt != 4'd15) begin
                                rd_state <= RD_IDLE;
                            end else if (!rd_fb_need_rgba_r) begin
                                {held_stencil, held_depth} <= rd_fill_cnt == rd_ds_addr_r[6:3] ?
                                    unpack_ds(return_word) : {fbrd_stencil_r, fbrd_depth_r};
                                slow_ack     <= 1'b1;
                                rd_state      <= RD_IDLE;
                            end else begin
                                rd_state <= RD_FBC_CHK;
                            end
                        end else begin
                            rd_fill_cnt <= rd_fill_cnt + 4'd1;
                        end
                    end
                end

                RD_FBC_CHK: begin
                    logic [27:0] ca;
                    ca = {6'b0001_11, work_slot, rd_fb_addr_r, 2'b00};
                    if (fbc_buf_v && (fbc_buf_tag == ca[27:5])) begin
                        col_return_lane <= ca[4:2];
                        held_depth   <= fbrd_depth_r;
                        held_stencil <= fbrd_stencil_r;
                        slow_ack     <= 1'b1;
                        rd_state      <= RD_IDLE;
                    end else if (slot_wr_cnt[work_slot] == 6'd0) begin
                        rd_beat     <= {1'b0, ca[27:5]};
                        rd_sub      <= {1'b0, ca[4:2]};
                        axi_araddr  <= {1'b0, ca[27:5], 5'b00000};
                        axi_arlen   <= 8'd0;
                        axi_arvalid <= 1'b1;
                        rd_state    <= RD_FBC_AR;
                    end
                end

                RD_FBC_AR: begin
                    if (axi_arready) begin
                        axi_arvalid <= 1'b0;
                        axi_rready  <= 1'b1;
                        rd_state    <= RD_FBC_R;
                    end
                end

                RD_FBC_R: begin
                    if (axi_rvalid) begin
                        if ((axi_rresp != 2'b00) || !axi_rlast) axi_fault <= 1'b1;
                        axi_rready    <= 1'b0;
                        fbc_buf_v     <= 1'b1;
                        fbc_buf_tag   <= rd_beat[27:5];
                        fbc_buf_data  <= axi_rdata;
                        col_return_lane <= rd_sub[2:0];
                        held_depth   <= fbrd_depth_r;
                        held_stencil <= fbrd_stencil_r;
                        slow_ack     <= 1'b1;
                        rd_state      <= RD_IDLE;
                    end
                end

                RD_FBS_FILL: begin
                    if (axi_rvalid) begin
                        if (rd_client == RCL_FB_SCN && rd_fill_cnt == rd_fb_addr_r[6:3]) begin
                            fb_scan_rgba <= return_word;
                        end
                        if (axi_rresp != 2'b00) axi_fault <= 1'b1;
                        if (axi_rlast || rd_fill_cnt == 4'd15) begin
                            if (!axi_rlast) axi_fault <= 1'b1;
                            axi_rready  <= 1'b0;
                            if (rd_client == RCL_FB_SCN) begin
                                fbs_valid   <= 1'b1;
                                fbs_tag     <= rd_scan_tag_r;
                                fb_scan_ack <= 1'b1;
                            end else if (rd_fill_cnt != 4'd15) axi_fault <= 1'b1;
                            rd_state    <= RD_IDLE;
                        end else begin
                            rd_fill_cnt <= rd_fill_cnt + 4'd1;
                        end
                    end
                end

                default: rd_state <= RD_IDLE;
            endcase
        end
    end

endmodule

// Keep the memory declaration at module scope. Quartus infers separate
// 8-bit RAMs when the byte writes are nested in the cache way generate.
// A refill or a posted write occupies the port through its ack.
module m3_sound_cache_word (
    input  logic        clk, we, re,
    input  logic [8:0]  waddr, raddr,
    input  logic [3:0]  be,
    input  logic [31:0] wdata,
    output logic [31:0] rdata
);
    (* ramstyle = "M20K, no_rw_check" *) logic [3:0][7:0] words [0:511];
    always_ff @(posedge clk) begin
        if (we)
            for (int i = 0; i < 4; ++i)
                if (be[i]) words[waddr][i] <= wdata[i*8 +: 8];
        if (re) rdata <= words[raddr];
    end
endmodule

// A 4096-deep read port is five bits wide per M20K. Keep 60 bits
// of each pair in twelve blocks and the remaining four nibbles per
// line together in a thirteenth block. Only those nibbles need a mux.
module m3_tile_pairs (
    input  logic         clk, we, re,
    input  logic [9:0]   waddr,
    input  logic [255:0] wdata,
    input  logic [11:0]  raddr,
    output logic [63:0]  rdata
);
    (* ramstyle = "M20K, no_rw_check" *) logic [3:0][59:0] pairs [0:1023];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] high [0:1023];
    wire [239:0] wpairs;
    wire [15:0] whigh;
    for (genvar n = 0; n < 4; ++n) begin : gen_split
        assign wpairs[60*n +: 60] = wdata[64*n +: 60];
        assign whigh[4*n +: 4] = wdata[64*n+60 +: 4];
    end
    logic [15:0] high_q;
    logic [59:0] pair_q;
    logic [1:0] index_q;
    always_ff @(posedge clk) begin
        if (we) begin
            pairs[waddr] <= wpairs;
            high[waddr] <= whigh;
        end
        if (re) begin
            pair_q <= pairs[raddr[11:2]][raddr[1:0]];
            high_q <= high[raddr[11:2]];
            index_q <= raddr[1:0];
        end
    end
    assign rdata = {high_q[index_q*4 +: 4], pair_q};
endmodule
