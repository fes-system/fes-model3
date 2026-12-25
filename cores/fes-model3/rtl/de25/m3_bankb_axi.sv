// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room DE25-Nano LPDDR4 Bank B 256-bit AXI4 memory bridge & arbiter.
// Serves all 9 model3_sys memory ports and the Avalon-MM host loader.
// Display output flows through m3_fvc1_capture -> HPS DDR CPU-HDMI pipeline,
// reserving 100% of LPDDR4 Bank B bandwidth for Model 3 compute & rendering.
//
// Bank B 256 MiB address map (zero-extended to 30-bit EMIF address):
//   0x0000_0000 (  8 MiB): Main RAM (sys_mem reg 0, BE64 <-> LE64 swapped)
//   0x0080_0000 (  8 MiB): Fixed CROM (sys_mem reg 1, guest R/O)
//   0x0100_0000 (128 KiB): Backup RAM (sys_mem reg 3, BE64 <-> LE64 swapped)
//   0x0140_0000 (  1 MiB): Tilegen VRAM (tg_vram, LE32)
//   0x0150_0000 (128 KiB): Tilegen Palette (tg_pal, LE32)
//   0x0180_0000 (  4 MiB): Real3D Internal FB (16 B/px packed slot)
//   0x0200_0000 (  4 MiB): Real3D cull_lo (r3d_mem reg 0, LE32)
//   0x0240_0000 (  1 MiB): Real3D cull_hi (r3d_mem reg 1, LE32)
//   0x0280_0000 (  4 MiB): Real3D poly_ram (r3d_mem reg 2, LE32)
//   0x02C0_0000 (  1 MiB): Real3D tex_fifo (r3d_mem reg 4, LE32)
//   0x0300_0000 (  8 MiB): Real3D Texture RAM (tex_wr 16b / tc_mem 128b)
//   0x0400_0000 ( 32 MiB): Real3D VROM (r3d_mem reg 3, guest R/O)
//   0x0800_0000 (128 MiB): Banked CROM (sys_mem reg 2, guest R/O)

module m3_bankb_axi (
    input  logic         clk,
    input  logic         rst,
    input  logic         guest_rst,
    input  logic         memory_ready,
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
    output logic [63:0]  sys_mem_rdata,

    // model3_sys: 32-bit LE Real3D memory
    input  logic         r3d_mem_req,
    input  logic         r3d_mem_we,
    input  logic [2:0]   r3d_mem_region,
    input  logic [22:0]  r3d_mem_addr,
    input  logic [3:0]   r3d_mem_be,
    input  logic [31:0]  r3d_mem_wdata,
    output logic         r3d_mem_ack,
    output logic [31:0]  r3d_mem_rdata,

    // model3_sys: Texture RAM write (16b) & refill read (128b)
    input  logic         tex_req,
    input  logic [21:0]  tex_addr,
    input  logic [15:0]  tex_wdata,
    input  logic [1:0]   tex_be,
    output logic         tex_ack,

    input  logic         tc_mem_req,
    input  logic [18:0]  tc_mem_addr,
    output logic         tc_mem_ack,
    output logic [127:0] tc_mem_rdata,

    // model3_sys: Real3D internal framebuffer R/W/scanout (16 B/px)
    input  logic         fb_rd_req,
    input  logic [17:0]  fb_rd_addr,
    output logic         fb_rd_ack,
    output logic [31:0]  fb_rd_rgba,
    output logic         fb_rd_mark,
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
    input  logic         fb_wr_res_we,
    input  logic [31:0]  fb_wr_res_rgba,
    output logic         fb_wr_ack,

    input  logic         fb_scan_req,
    input  logic [17:0]  fb_scan_addr,
    output logic         fb_scan_ack,
    output logic [31:0]  fb_scan_rgba,

    // model3_sys: Tilegen VRAM (1 MiB) & Palette (128 KiB)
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

    // Host Avalon-MM loader port (32-bit word or 32-byte zero-clear beat)
    input  logic         ldr_req,
    input  logic         ldr_we,
    input  logic         ldr_clear_beat,
    input  logic [27:2]  ldr_addr,
    input  logic [3:0]   ldr_be,
    input  logic [31:0]  ldr_wdata,
    output logic         ldr_started,
    output logic         ldr_ack,
    output logic [31:0]  ldr_rdata,

    // 256-bit AXI4 master interface (LPDDR4 Bank B, 256 MiB window)
    output logic [27:0]  axi_awaddr,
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

    output logic [27:0]  axi_araddr,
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
    // Helper functions: BE64 <-> LE64 byte-lane swap
    // -------------------------------------------------------------------------
    function automatic logic [63:0] swap64(input logic [63:0] v);
        swap64 = {v[7:0], v[15:8], v[23:16], v[31:24],
                  v[39:32], v[47:40], v[55:48], v[63:56]};
    endfunction

    function automatic logic [7:0] swap8(input logic [7:0] b);
        swap8 = {b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]};
    endfunction

    // -------------------------------------------------------------------------
    // Region address translation (pure bit concatenation)
    // -------------------------------------------------------------------------
    logic [27:0] sys_byte_addr;
    always_comb begin
        unique case (sys_mem_region)
            2'd0:    sys_byte_addr = {5'b0000_0, sys_mem_addr[19:0], 3'b000};
            2'd1:    sys_byte_addr = {5'b0000_1, sys_mem_addr[19:0], 3'b000};
            2'd2:    sys_byte_addr = {1'b1, sys_mem_addr[23:0], 3'b000};
            default: sys_byte_addr = {11'b0001_0000_000, sys_mem_addr[13:0], 3'b000};
        endcase
    end
    wire sys_ro = (sys_mem_region == 2'd1) || (sys_mem_region == 2'd2);

    logic [27:0] r3d_byte_addr;
    always_comb begin
        unique case (r3d_mem_region)
            3'd0:    r3d_byte_addr = {6'b0010_00, r3d_mem_addr[19:0], 2'b00};
            3'd1:    r3d_byte_addr = {8'b0010_0100, r3d_mem_addr[17:0], 2'b00};
            3'd2:    r3d_byte_addr = {6'b0010_10, r3d_mem_addr[19:0], 2'b00};
            3'd3:    r3d_byte_addr = {3'b010, r3d_mem_addr[22:0], 2'b00};
            default: r3d_byte_addr = {8'b0010_1100, r3d_mem_addr[17:0], 2'b00};
        endcase
    end
    wire r3d_ro = (r3d_mem_region == 3'd3);

    wire [27:0] tex_byte_addr   = {5'b0011_0, tex_addr, 1'b0};
    wire [27:0] tc_byte_addr    = {5'b0011_0, tc_mem_addr, 4'b0000};
    wire [27:0] fb_rd_byte_addr = {6'b0001_10, fb_rd_addr, 4'b0000};
    wire [27:0] fb_wr_byte_addr = {6'b0001_10, fb_wr_addr, 4'b0000};
    wire [27:0] fb_sc_byte_addr = {6'b0001_10, fb_scan_addr, 4'b0000};
    wire [27:0] tgv_byte_addr   = {8'b0001_0100, tg_vram_addr, 2'b00};
    wire [27:0] tgp_byte_addr   = {11'b0001_0101_000, tg_pal_addr, 2'b00};

    // -------------------------------------------------------------------------
    // 1-line (32-byte) coherent read-hit buffers
    // -------------------------------------------------------------------------
    logic         sys_buf_v, r3d_buf_v, fbs_buf_v, tgv_buf_v, tgp_buf_v;
    logic [27:5]  sys_buf_tag, r3d_buf_tag, fbs_buf_tag, tgv_buf_tag, tgp_buf_tag;
    logic [255:0] sys_buf_data, r3d_buf_data, fbs_buf_data, tgv_buf_data, tgp_buf_data;

    typedef enum logic [3:0] {
        CL_SYS     = 4'd0,
        CL_R3D     = 4'd1,
        CL_TC      = 4'd2,
        CL_TEX     = 4'd3,
        CL_FB_RD   = 4'd4,
        CL_FB_WR   = 4'd5,
        CL_FB_SCAN = 4'd6,
        CL_TGV     = 4'd7,
        CL_TGP     = 4'd8,
        CL_LDR     = 4'd9
    } client_t;

    typedef enum logic [2:0] {
        ST_IDLE  = 3'd0,
        ST_WR    = 3'd1,
        ST_WR_B  = 3'd2,
        ST_RD_AR = 3'd3,
        ST_RD_R  = 3'd4
    } state_t;

    state_t      state;
    client_t     cur_client;
    logic [3:0]  rr_ptr;
    logic        aw_done, w_done;
    logic [27:5] cur_beat;
    logic [2:0]  cur_sub;

    assign axi_idle  = (state == ST_IDLE);
    assign axi_awlen = 8'd0;
    assign axi_wlast = 1'b1;
    assign axi_arlen = 8'd0;

    // Masked request signals (prevent double-accept while registered ack=1)
    wire req_sys     = sys_mem_req && !sys_mem_ack;
    wire req_r3d     = r3d_mem_req && !r3d_mem_ack;
    wire req_tc      = tc_mem_req  && !tc_mem_ack;
    wire req_tex     = tex_req     && !tex_ack;
    wire req_fb_rd   = fb_rd_req   && !fb_rd_ack;
    wire req_fb_wr   = fb_wr_req   && !fb_wr_ack;
    wire req_fb_scan = fb_scan_req && !fb_scan_ack;
    wire req_tgv     = tg_vram_req && !tg_vram_ack;
    wire req_tgp     = tg_pal_req  && !tg_pal_ack;
    wire req_ldr     = ldr_req     && !ldr_ack && !ldr_started;

    wire [8:0] guest_reqv = {
        req_tgp, req_tgv, req_fb_scan, req_fb_wr,
        req_fb_rd, req_tex, req_tc, req_r3d, req_sys
    };

    logic       guest_found;
    logic [3:0] guest_pick;
    always_comb begin
        guest_found = 1'b0;
        guest_pick  = 4'd0;
        for (int i = 0; i < 9; i++) begin
            int idx;
            idx = int'(rr_ptr) + i;
            if (idx >= 9) idx = idx - 9;
            if (!guest_found && guest_reqv[idx]) begin
                guest_found = 1'b1;
                guest_pick  = 4'(idx);
            end
        end
    end

    function automatic logic [63:0] ext_sys64(input logic [255:0] beat, input logic [1:0] lane);
        ext_sys64 = swap64(beat[lane * 64 +: 64]);
    endfunction

    function automatic logic [31:0] ext_w32(input logic [255:0] beat, input logic [2:0] lane);
        ext_w32 = beat[lane * 32 +: 32];
    endfunction

    always_ff @(posedge clk) begin
        sys_mem_ack <= 1'b0;
        r3d_mem_ack <= 1'b0;
        tex_ack     <= 1'b0;
        tc_mem_ack  <= 1'b0;
        fb_rd_ack   <= 1'b0;
        fb_wr_ack   <= 1'b0;
        fb_scan_ack <= 1'b0;
        tg_vram_ack <= 1'b0;
        tg_pal_ack  <= 1'b0;
        ldr_started <= 1'b0;
        ldr_ack     <= 1'b0;

        if (rst) begin
            state         <= ST_IDLE;
            cur_client    <= CL_SYS;
            rr_ptr        <= 4'd0;
            aw_done       <= 1'b0;
            w_done        <= 1'b0;
            cur_beat      <= 23'd0;
            cur_sub       <= 3'd0;
            axi_fault     <= 1'b0;
            axi_awaddr    <= 28'd0;
            axi_awvalid   <= 1'b0;
            axi_wdata     <= 256'd0;
            axi_wstrb     <= 32'd0;
            axi_wvalid    <= 1'b0;
            axi_bready    <= 1'b0;
            axi_araddr    <= 28'd0;
            axi_arvalid   <= 1'b0;
            axi_rready    <= 1'b0;
            sys_mem_rdata <= 64'd0;
            r3d_mem_rdata <= 32'd0;
            tc_mem_rdata  <= 128'd0;
            fb_rd_rgba    <= 32'd0;
            fb_rd_mark    <= 1'b0;
            fb_rd_depth   <= 32'd0;
            fb_rd_stencil <= 8'd0;
            fb_scan_rgba  <= 32'd0;
            tg_vram_rdata <= 32'd0;
            tg_pal_rdata  <= 32'd0;
            ldr_rdata     <= 32'd0;
            sys_buf_v     <= 1'b0;
            r3d_buf_v     <= 1'b0;
            fbs_buf_v     <= 1'b0;
            tgv_buf_v     <= 1'b0;
            tgp_buf_v     <= 1'b0;
            sys_buf_tag   <= 23'd0;
            r3d_buf_tag   <= 23'd0;
            fbs_buf_tag   <= 23'd0;
            tgv_buf_tag   <= 23'd0;
            tgp_buf_tag   <= 23'd0;
            sys_buf_data  <= 256'd0;
            r3d_buf_data  <= 256'd0;
            fbs_buf_data  <= 256'd0;
            tgv_buf_data  <= 256'd0;
            tgp_buf_data  <= 256'd0;
        end else begin
            if (guest_rst || !memory_ready) begin
                sys_buf_v <= 1'b0;
                r3d_buf_v <= 1'b0;
                fbs_buf_v <= 1'b0;
                tgv_buf_v <= 1'b0;
                tgp_buf_v <= 1'b0;
            end

            unique case (state)
                ST_IDLE: begin
                    axi_awvalid <= 1'b0;
                    axi_wvalid  <= 1'b0;
                    axi_bready  <= 1'b0;
                    axi_arvalid <= 1'b0;
                    axi_rready  <= 1'b0;

                    if (memory_ready) begin
                        if (req_ldr) begin
                            cur_client  <= CL_LDR;
                            ldr_started <= 1'b1;
                            cur_beat    <= ldr_addr[27:5];
                            cur_sub     <= ldr_addr[4:2];
                            if (ldr_we) begin
                                sys_buf_v   <= 1'b0;
                                r3d_buf_v   <= 1'b0;
                                fbs_buf_v   <= 1'b0;
                                tgv_buf_v   <= 1'b0;
                                tgp_buf_v   <= 1'b0;
                                axi_awaddr  <= {ldr_addr[27:5], 5'b00000};
                                axi_awvalid <= 1'b1;
                                axi_wvalid  <= 1'b1;
                                axi_bready  <= 1'b1;
                                aw_done     <= 1'b0;
                                w_done      <= 1'b0;
                                if (ldr_clear_beat) begin
                                    axi_wdata <= 256'd0;
                                    axi_wstrb <= 32'hFFFF_FFFF;
                                end else begin
                                    axi_wdata <= {8{ldr_wdata}};
                                    axi_wstrb <= {28'd0, ldr_be} << {ldr_addr[4:2], 2'b00};
                                end
                                state <= ST_WR;
                            end else begin
                                axi_araddr  <= {ldr_addr[27:5], 5'b00000};
                                axi_arvalid <= 1'b1;
                                state       <= ST_RD_AR;
                            end
                        end else if (!guest_rst && guest_found) begin
                            rr_ptr     <= (guest_pick == 4'd8) ? 4'd0 : (guest_pick + 4'd1);
                            cur_client <= client_t'(guest_pick);

                            unique case (client_t'(guest_pick))
                                CL_SYS: begin
                                    cur_beat <= sys_byte_addr[27:5];
                                    cur_sub  <= {1'b0, sys_byte_addr[4:3]};
                                    if (sys_mem_we) begin
                                        if (sys_ro) begin
                                            sys_mem_ack <= 1'b1;
                                        end else begin
                                            sys_buf_v   <= 1'b0;
                                            axi_awaddr  <= {sys_byte_addr[27:5], 5'b00000};
                                            axi_awvalid <= 1'b1;
                                            axi_wdata   <= {4{swap64(sys_mem_wdata)}};
                                            axi_wstrb   <= {24'd0, swap8(sys_mem_be)} << {sys_byte_addr[4:3], 3'b000};
                                            axi_wvalid  <= 1'b1;
                                            axi_bready  <= 1'b1;
                                            aw_done     <= 1'b0;
                                            w_done      <= 1'b0;
                                            state       <= ST_WR;
                                        end
                                    end else if (sys_buf_v && (sys_buf_tag == sys_byte_addr[27:5])) begin
                                        sys_mem_rdata <= ext_sys64(sys_buf_data, sys_byte_addr[4:3]);
                                        sys_mem_ack   <= 1'b1;
                                    end else begin
                                        axi_araddr  <= {sys_byte_addr[27:5], 5'b00000};
                                        axi_arvalid <= 1'b1;
                                        state       <= ST_RD_AR;
                                    end
                                end

                                CL_R3D: begin
                                    cur_beat <= r3d_byte_addr[27:5];
                                    cur_sub  <= r3d_byte_addr[4:2];
                                    if (r3d_mem_we) begin
                                        if (r3d_ro) begin
                                            r3d_mem_ack <= 1'b1;
                                        end else begin
                                            r3d_buf_v   <= 1'b0;
                                            axi_awaddr  <= {r3d_byte_addr[27:5], 5'b00000};
                                            axi_awvalid <= 1'b1;
                                            axi_wdata   <= {8{r3d_mem_wdata}};
                                            axi_wstrb   <= {28'd0, r3d_mem_be} << {r3d_byte_addr[4:2], 2'b00};
                                            axi_wvalid  <= 1'b1;
                                            axi_bready  <= 1'b1;
                                            aw_done     <= 1'b0;
                                            w_done      <= 1'b0;
                                            state       <= ST_WR;
                                        end
                                    end else if (r3d_buf_v && (r3d_buf_tag == r3d_byte_addr[27:5])) begin
                                        r3d_mem_rdata <= ext_w32(r3d_buf_data, r3d_byte_addr[4:2]);
                                        r3d_mem_ack   <= 1'b1;
                                    end else begin
                                        axi_araddr  <= {r3d_byte_addr[27:5], 5'b00000};
                                        axi_arvalid <= 1'b1;
                                        state       <= ST_RD_AR;
                                    end
                                end

                                CL_TC: begin
                                    cur_beat    <= tc_byte_addr[27:5];
                                    cur_sub     <= {2'b00, tc_byte_addr[4]};
                                    axi_araddr  <= {tc_byte_addr[27:5], 5'b00000};
                                    axi_arvalid <= 1'b1;
                                    state       <= ST_RD_AR;
                                end

                                CL_TEX: begin
                                    axi_awaddr  <= {tex_byte_addr[27:5], 5'b00000};
                                    axi_awvalid <= 1'b1;
                                    axi_wdata   <= {16{tex_wdata}};
                                    axi_wstrb   <= {30'd0, tex_be} << {tex_byte_addr[4:1], 1'b0};
                                    axi_wvalid  <= 1'b1;
                                    axi_bready  <= 1'b1;
                                    aw_done     <= 1'b0;
                                    w_done      <= 1'b0;
                                    state       <= ST_WR;
                                end

                                CL_FB_RD: begin
                                    cur_beat    <= fb_rd_byte_addr[27:5];
                                    cur_sub     <= {2'b00, fb_rd_byte_addr[4]};
                                    axi_araddr  <= {fb_rd_byte_addr[27:5], 5'b00000};
                                    axi_arvalid <= 1'b1;
                                    state       <= ST_RD_AR;
                                end

                                CL_FB_WR: begin
                                    logic [127:0] slot_data;
                                    logic [15:0]  slot_strb;
                                    slot_data = {fb_wr_res_rgba, fb_wr_depth, 16'd0,
                                                 7'd0, fb_wr_mark, fb_wr_stencil, fb_wr_rgba};
                                    slot_strb = {{4{fb_wr_res_we}},
                                                 {4{fb_wr_ds_we}},
                                                 2'b00,
                                                 fb_wr_rgba_we,
                                                 fb_wr_ds_we,
                                                 {4{fb_wr_rgba_we}}};
                                    if (fb_wr_res_we) fbs_buf_v <= 1'b0;
                                    axi_awaddr  <= {fb_wr_byte_addr[27:5], 5'b00000};
                                    axi_awvalid <= 1'b1;
                                    axi_wdata   <= {2{slot_data}};
                                    axi_wstrb   <= fb_wr_byte_addr[4] ? {slot_strb, 16'd0} : {16'd0, slot_strb};
                                    axi_wvalid  <= 1'b1;
                                    axi_bready  <= 1'b1;
                                    aw_done     <= 1'b0;
                                    w_done      <= 1'b0;
                                    state       <= ST_WR;
                                end

                                CL_FB_SCAN: begin
                                    cur_beat <= fb_sc_byte_addr[27:5];
                                    cur_sub  <= {2'b00, fb_sc_byte_addr[4]};
                                    if (fbs_buf_v && (fbs_buf_tag == fb_sc_byte_addr[27:5])) begin
                                        fb_scan_rgba <= fb_sc_byte_addr[4] ? fbs_buf_data[255:224]
                                                                           : fbs_buf_data[127:96];
                                        fb_scan_ack  <= 1'b1;
                                    end else begin
                                        axi_araddr  <= {fb_sc_byte_addr[27:5], 5'b00000};
                                        axi_arvalid <= 1'b1;
                                        state       <= ST_RD_AR;
                                    end
                                end

                                CL_TGV: begin
                                    cur_beat <= tgv_byte_addr[27:5];
                                    cur_sub  <= tgv_byte_addr[4:2];
                                    if (tg_vram_we) begin
                                        tgv_buf_v   <= 1'b0;
                                        axi_awaddr  <= {tgv_byte_addr[27:5], 5'b00000};
                                        axi_awvalid <= 1'b1;
                                        axi_wdata   <= {8{tg_vram_wdata}};
                                        axi_wstrb   <= {28'd0, tg_vram_be} << {tgv_byte_addr[4:2], 2'b00};
                                        axi_wvalid  <= 1'b1;
                                        axi_bready  <= 1'b1;
                                        aw_done     <= 1'b0;
                                        w_done      <= 1'b0;
                                        state       <= ST_WR;
                                    end else if (tgv_buf_v && (tgv_buf_tag == tgv_byte_addr[27:5])) begin
                                        tg_vram_rdata <= ext_w32(tgv_buf_data, tgv_byte_addr[4:2]);
                                        tg_vram_ack   <= 1'b1;
                                    end else begin
                                        axi_araddr  <= {tgv_byte_addr[27:5], 5'b00000};
                                        axi_arvalid <= 1'b1;
                                        state       <= ST_RD_AR;
                                    end
                                end

                                CL_TGP: begin
                                    cur_beat <= tgp_byte_addr[27:5];
                                    cur_sub  <= tgp_byte_addr[4:2];
                                    if (tg_pal_we) begin
                                        tgp_buf_v   <= 1'b0;
                                        axi_awaddr  <= {tgp_byte_addr[27:5], 5'b00000};
                                        axi_awvalid <= 1'b1;
                                        axi_wdata   <= {8{tg_pal_wdata}};
                                        axi_wstrb   <= {28'd0, tg_pal_be} << {tgp_byte_addr[4:2], 2'b00};
                                        axi_wvalid  <= 1'b1;
                                        axi_bready  <= 1'b1;
                                        aw_done     <= 1'b0;
                                        w_done      <= 1'b0;
                                        state       <= ST_WR;
                                    end else if (tgp_buf_v && (tgp_buf_tag == tgp_byte_addr[27:5])) begin
                                        tg_pal_rdata <= ext_w32(tgp_buf_data, tgp_byte_addr[4:2]);
                                        tg_pal_ack   <= 1'b1;
                                    end else begin
                                        axi_araddr  <= {tgp_byte_addr[27:5], 5'b00000};
                                        axi_arvalid <= 1'b1;
                                        state       <= ST_RD_AR;
                                    end
                                end

                                default: ;
                            endcase
                        end
                    end
                end

                ST_WR: begin
                    logic aw_ok, w_ok;
                    aw_ok = aw_done || axi_awready;
                    w_ok  = w_done  || axi_wready;
                    if (axi_awvalid && axi_awready) begin
                        axi_awvalid <= 1'b0;
                        aw_done     <= 1'b1;
                    end
                    if (axi_wvalid && axi_wready) begin
                        axi_wvalid <= 1'b0;
                        w_done     <= 1'b1;
                    end
                    if (aw_ok && w_ok) begin
                        state <= ST_WR_B;
                    end
                end

                ST_WR_B: begin
                    if (axi_bvalid) begin
                        axi_bready <= 1'b0;
                        if (axi_bresp != 2'b00) axi_fault <= 1'b1;
                        unique case (cur_client)
                            CL_SYS:   sys_mem_ack <= 1'b1;
                            CL_R3D:   r3d_mem_ack <= 1'b1;
                            CL_TEX:   tex_ack     <= 1'b1;
                            CL_FB_WR: fb_wr_ack   <= 1'b1;
                            CL_TGV:   tg_vram_ack <= 1'b1;
                            CL_TGP:   tg_pal_ack  <= 1'b1;
                            CL_LDR:   ldr_ack     <= 1'b1;
                            default: ;
                        endcase
                        state <= ST_IDLE;
                    end
                end

                ST_RD_AR: begin
                    if (axi_arready) begin
                        axi_arvalid <= 1'b0;
                        axi_rready  <= 1'b1;
                        state       <= ST_RD_R;
                    end
                end

                ST_RD_R: begin
                    if (axi_rvalid) begin
                        if ((axi_rresp != 2'b00) || !axi_rlast) axi_fault <= 1'b1;
                        axi_rready <= 1'b0;
                        unique case (cur_client)
                            CL_SYS: begin
                                sys_buf_v     <= 1'b1;
                                sys_buf_tag   <= cur_beat;
                                sys_buf_data  <= axi_rdata;
                                sys_mem_rdata <= ext_sys64(axi_rdata, cur_sub[1:0]);
                                sys_mem_ack   <= 1'b1;
                            end
                            CL_R3D: begin
                                r3d_buf_v     <= 1'b1;
                                r3d_buf_tag   <= cur_beat;
                                r3d_buf_data  <= axi_rdata;
                                r3d_mem_rdata <= ext_w32(axi_rdata, cur_sub);
                                r3d_mem_ack   <= 1'b1;
                            end
                            CL_TC: begin
                                tc_mem_rdata <= cur_sub[0] ? axi_rdata[255:128] : axi_rdata[127:0];
                                tc_mem_ack   <= 1'b1;
                            end
                            CL_FB_RD: begin
                                logic [127:0] s;
                                s = cur_sub[0] ? axi_rdata[255:128] : axi_rdata[127:0];
                                fb_rd_rgba    <= s[31:0];
                                fb_rd_stencil <= s[39:32];
                                fb_rd_mark    <= s[40];
                                fb_rd_depth   <= s[95:64];
                                fb_rd_ack     <= 1'b1;
                            end
                            CL_FB_SCAN: begin
                                fbs_buf_v    <= 1'b1;
                                fbs_buf_tag  <= cur_beat;
                                fbs_buf_data <= axi_rdata;
                                fb_scan_rgba <= cur_sub[0] ? axi_rdata[255:224] : axi_rdata[127:96];
                                fb_scan_ack  <= 1'b1;
                            end
                            CL_TGV: begin
                                tgv_buf_v     <= 1'b1;
                                tgv_buf_tag   <= cur_beat;
                                tgv_buf_data  <= axi_rdata;
                                tg_vram_rdata <= ext_w32(axi_rdata, cur_sub);
                                tg_vram_ack   <= 1'b1;
                            end
                            CL_TGP: begin
                                tgp_buf_v    <= 1'b1;
                                tgp_buf_tag  <= cur_beat;
                                tgp_buf_data <= axi_rdata;
                                tg_pal_rdata <= ext_w32(axi_rdata, cur_sub);
                                tg_pal_ack   <= 1'b1;
                            end
                            CL_LDR: begin
                                ldr_rdata <= ext_w32(axi_rdata, cur_sub);
                                ldr_ack   <= 1'b1;
                            end
                            default: ;
                        endcase
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
