// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room DE25-Nano Model 3 Step 1.0 System Wrapper (Milestone M4a).
// Integrates:
//   - model3_sys       (PPC 603e + Real3D Step 1.0 + M3a peripherals + M3b bus/host)
//   - m3_bankb_axi     (unified 256-bit AXI4 LPDDR4 Bank B memory bridge & arbiter)
//   - m3_fvc1_capture  (FVC1 BGRX8888 raw-frame capture writer for shared CPU-HDMI)
//   - m3_de25_loader   (Avalon-MM staging, RAM clear, input/EEPROM & telemetry bridge)
//
// Display output targets FES's shared CPU-based HDMI pipeline (de25-video-tiers.md
// Option 2 + cpu-hdmi-capture-path.md): 128-bit Avalon-MM write master connects
// directly to fes_de25_hps_window_capture -> F2SDRAM -> CpuHdmiWorker -> ADV7513.

module m3_de25_system #(
    parameter int          CYCLES_PER_LINE  = 4100,
    parameter int          CYCLES_PER_SEC   = 100_000_000,
    parameter int          USART_TX_CYCLES  = 32000,
    parameter int          CLEAR_MAIN_BEATS = 262144,
    parameter int          CLEAR_GFX_BEATS  = 1179648,
    parameter int          CLEAR_SND_BEATS  = 65536,
    parameter logic [15:0] PCM_ACC_INC      = 16'd3,
    parameter logic [15:0] PCM_ACC_MOD      = 16'd6250,
    parameter logic [31:0] PVR_VAL          = 32'h0007_1202
) (
    input  logic         clk,
    input  logic         ppc_clk,
    input  logic         rst,
    input  logic         memory_ready,
    input  logic         memory_reset,

    // Avalon-MM host loader interface (JTAG-to-Avalon or HPS bridge)
    input  logic [28:0]  host_address,
    input  logic [3:0]   host_byteenable,
    input  logic         host_read,
    input  logic         host_write,
    input  logic [31:0]  host_writedata,
    output logic         host_waitrequest,
    output logic         host_readdatavalid,
    output logic [31:0]  host_readdata,

    // 256-bit AXI4 master interface to LPDDR4 Bank B (256 MiB window)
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
    output logic         axi_rready,

    // 128-bit Avalon-MM FVC1 capture write master (to fes_de25_hps_window_capture)
    output logic [27:0]  cap_avm_address,
    output logic [7:0]   cap_avm_burstcount,
    output logic         cap_avm_write,
    output logic [127:0] cap_avm_writedata,
    output logic [15:0]  cap_avm_byteenable,
    input  logic         cap_avm_waitrequest,

    // Machine-clock HDMI raster beacon from fes_de25_min_scanout
    input  logic         beacon_valid,
    input  logic [31:0]  beacon_word,

    // Optional capture-window reset (from fes_de25_hps_window_capture p0_reset)
    input  logic         cap_rst,

    // Optional managed-shell execution hold/reset (keeps loader accessible)
    input  logic         guest_hold,

    // Optional external active-low board inputs (ANDed with loader registers)
    input  logic [7:0]   ext_sys_b0,
    input  logic [7:0]   ext_sys_b1,
    input  logic [7:0]   ext_p1,
    input  logic [7:0]   ext_p2,

    // Status LEDs / top-level diagnostics & stereo 44.1 kHz audio output
    output logic         running,
    output logic         axi_fault,
    output logic [31:0]  cap_frame_count,
    output logic         cap_dropped_any,
    output logic         checkstop,
    output logic signed [15:0] audio_left,
    output logic signed [15:0] audio_right
);

    wire guest_rst = rst || memory_reset || !memory_ready || !running || guest_hold;
    wire axi_idle;

    // Monotonic 64-bit timestamp clock for FVC1 frame trailers
    logic [63:0] clocks;
    always_ff @(posedge clk) begin
        if (rst) clocks <= 64'd0;
        else     clocks <= clocks + 64'd1;
    end

    // Board I/O & EEPROM wires
    wire [7:0]  in_sys_b0, in_sys_b1, in_p1, in_p2, in_dsw;
    wire [63:0] in_adc;
    wire        cfg_step15;
    wire        cfg_step20;
    wire [7:0]  out_port_e, out_port_f;
    wire        eep_host_en, eep_host_we;
    wire [5:0]  eep_host_addr;
    wire [15:0] eep_host_wdata, eep_host_rdata;

    // model3_sys memory ports
    wire        sys_mem_req, sys_mem_we, sys_mem_ack;
    wire [1:0]  sys_mem_region;
    wire [23:0] sys_mem_addr;
    wire [7:0]  sys_mem_be;
    wire [63:0] sys_mem_wdata;
    wire [255:0] sys_mem_line;

    wire        r3d_mem_req, r3d_mem_we, r3d_mem_ack;
    wire [2:0]  r3d_mem_region;
    wire [22:0] r3d_mem_addr;
    wire [3:0]  r3d_mem_be;
    wire [63:0] r3d_mem_wdata, r3d_mem_rdata;

    wire        tex_req, tex_ack;
    wire [21:0] tex_addr;
    wire [15:0] tex_wdata;
    wire [1:0]  tex_be;

    wire                 tri_wr_req;
    wire         [14:0]  tri_wr_addr;
    wire         [255:0] tri_wr_data;
    wire                 tri_wr_grant;
    wire         [5:0]   tri_wr_pending;
    wire                 tri_rd_req;
    wire         [12:0]  tri_rd_addr;
    wire                 tri_rd_four;
    wire                 tri_rd_valid;
    wire         [255:0] tri_rd_data;
    wire                 tri_rd_last;

    wire        tc_mem_req, tc_mem_ack;
    wire [13:0] tc_mem_addr;
    wire [14:0] tc_mem_next;
    wire [3:0]   tc_mem_row;
    wire [255:0] tc_mem_rdata;

    wire        fb_rd_req, fb_rd_need_rgba, fb_rd_ack;
    wire [17:0] fb_rd_addr;
    wire [31:0] fb_rd_rgba, fb_rd_depth;
    wire [7:0]  fb_rd_stencil;

    wire        fb_clr_req, fb_clr_is_fb, fb_clr_ack;
    wire [8:0]  fb_clr_left;
    wire [8:0]  fb_clr_right;
    wire [8:0]  fb_clr_top;
    wire [8:0]  fb_clr_bottom;
    wire [31:0] fb_clr_rgba;
    wire [3:0]  tg_live_order, tg_scan_order, fb_frame_order;
    wire        fb_pending;
    wire        fb_flush;
    wire        fb_frame_start, fb_frame_done, fb_scan_sof, fb_scan_fresh;
    wire        fb_scan_ready;

    // Give each display raster one opportunity to take a new guest image.
    // Ask at line 352 if it is ready, or as soon as the layers align. At
    // line 512 request a scan even for a repeat. This deadline is 238
    // output lines before the next top of frame. model3_sys defers
    // the actual start if the guest raster is too close to blanking.
    wire open_window = beacon_valid && beacon_word[9:0] == 10'd352;
    wire last_chance = beacon_valid && beacon_word[9:0] == 10'd512;
    logic scan_pending, scanout_tick;
    always_ff @(posedge clk) begin
        if (guest_rst) begin
            scan_pending <= 1'b0;
            scanout_tick <= 1'b0;
        end else begin
            scan_pending <= (open_window || scan_pending) && !(fb_scan_ready || last_chance);
            scanout_tick <= (open_window || scan_pending) && (fb_scan_ready || last_chance);
        end
    end

    wire        fb_wr_req, fb_wr_ack, fb_wr_rgba_we, fb_wr_mark, fb_wr_ds_we;
    wire [17:0] fb_wr_addr;
    wire [31:0] fb_wr_rgba, fb_wr_depth;
    wire [7:0]  fb_wr_stencil;

    wire        fb_scan_req, fb_scan_ack;
    wire [17:0] fb_scan_addr;
    wire [31:0] fb_scan_rgba;
    wire        fb_scan_mark;

    wire        tg_snapshot_req, tg_snapshot_ack, tg_vram_scan;
    wire        tg_vram_req, tg_vram_we, tg_vram_ack;
    wire [17:0] tg_vram_addr;
    wire [3:0]  tg_vram_be;
    wire [31:0] tg_vram_wdata, tg_vram_rdata;

    wire        tg_pal_req, tg_pal_we, tg_pal_ack;
    wire [14:0] tg_pal_addr;
    wire [3:0]  tg_pal_be;
    wire [31:0] tg_pal_wdata, tg_pal_rdata;

    wire        tg_pal_snoop_we;
    wire [14:0] tg_pal_snoop_addr;
    wire [1:0]  tg_pal_snoop_be;
    wire [15:0] tg_pal_snoop_wdata;

    // Composited video & FVC1 capture wires
    wire        vid_de, vid_hsync, vid_vsync, vid_frame_done;
    wire [8:0]  vid_x, vid_y;
    wire [23:0] vid_rgb;

    wire [1:0]  cap_last_slot;
    wire [31:0] cap_last_seq, cap_dropped;
    assign cap_dropped_any = (cap_dropped != 32'd0);

    // Loader memory port wires
    wire        ldr_req, ldr_we, ldr_clear_beat, ldr_started, ldr_ack;
    wire [27:2] ldr_addr;
    wire [3:0]  ldr_be;
    wire [31:0] ldr_wdata, ldr_rdata;

    // Telemetry wires
    wire [3:0]  dbg_ic_hit, dbg_ic_miss, dbg_dc_hit, dbg_dc_miss;
    wire [3:0]  dbg_lsu_stall, dbg_fpu_stall;
    wire [3:0]  dbg_if_wait, dbg_if_lsu, dbg_if_kill;
    wire        dbg_ibus, dbg_dbus, dbg_render_busy, dbg_draw, dbg_vblank;
    wire [3:0]  dbg_retire;
    wire        dbg_ppc_int_n, dbg_r3d_busy, dbg_scsi_busy;
    wire [31:0] dbg_pc, dbg_inst, dbg_nodes_visited, dbg_nodes_culled;
    // Diagnostic-only events on completed transactions. Never feed these
    // counters into arbitration, the raster or CPU execution.
    logic [11:0] tile_events;
    wire [63:0] scan_stats;
    wire wr_vram = tg_vram_req && tg_vram_we && tg_vram_ack;
    wire wr_pat = wr_vram && tg_vram_addr < 18'h3d800;
    wire wr_pal = tg_pal_req && tg_pal_we && tg_pal_ack;
    m3_scan_stats u_scan_stats (
        .clk, .rst(rst || cap_rst), .vid_de, .vid_x, .vid_y, .vid_rgb,
        .vid_frame_done, .cap_last_seq, .scan_stats,
        .wr_pat, .wr_pal, .scan_begin(fb_scan_sof)
    );
    always_ff @(posedge clk) begin
        tile_events[ 0] <= wr_pat && tg_vram_addr[17:16]==0;
        tile_events[ 1] <= wr_pat && tg_vram_addr[17:16]==1;
        tile_events[ 2] <= wr_pat && tg_vram_addr[17:16]==2;
        tile_events[ 3] <= wr_pat && tg_vram_addr[17:16]==3;
        tile_events[ 4] <= wr_vram && !wr_pat && tg_vram_addr < 18'h3e000;
        tile_events[ 5] <= wr_vram && tg_vram_addr >= 18'h3e000;
        tile_events[ 6] <= wr_pal;
        tile_events[ 7] <= wr_vram;
        tile_events[ 8] <= wr_vram && tg_vram_wdata==0;
        tile_events[ 9] <= dbg_vblank;
        tile_events[10] <= fb_scan_sof;
        tile_events[11] <= tg_snapshot_req && tg_snapshot_ack;
    end

    wire [31:0] dbg_tris_out, dbg_px_tested, dbg_px_passed_z, dbg_px_shaded;
    wire [31:0] dbg_tc_hits, dbg_tc_misses;
    wire [7:0]  dbg_led;
    wire [31:0] dbg_srr0, dbg_srr1, dbg_dar, dbg_dsisr, dbg_lr;
    wire        midi_tx_valid, midi_tx_ready;
    wire [7:0]  midi_tx_data;
    // Model 3's mainboard 8251 TxD -> Sound Board SCSP MIDIN opto-link is one-way;
    // do not loop SCSP MOBUF back into mainboard 8251 RxD (holds IRQ 0x40 high when RxE=1).
    /* verilator lint_off UNUSEDSIGNAL */
    wire        snd_midi_out_valid;
    wire [7:0]  snd_midi_out_data;
    /* verilator lint_on UNUSEDSIGNAL */

    // Sound board memory & telemetry wires
    wire        snd_mem_req, snd_mem_we, snd_mem_ack;
    wire [1:0]  snd_mem_region, snd_mem_be;
    wire [23:1] snd_mem_addr;
    wire [15:0] snd_mem_wdata, snd_mem_rdata;
    wire signed [15:0] snd_raw_left, snd_raw_right;
    wire        snd_audio_valid;
    wire        dbg_snd_boot_valid;
    wire [31:0] dbg_snd_pc;
    wire [15:0] dbg_snd_midi_rx_cnt, dbg_snd_peak_l, dbg_snd_peak_r, dbg_snd_overruns;
    wire [7:0]  dbg_snd_irq_cnt;
    wire [6:0]  dbg_snd_active_slots;

    // Internal FVC1 Avalon-MM write wires (muxed with PCM2 in u_pcm_cap)
    wire [27:0]  fvc_avm_address;
    wire [7:0]   fvc_avm_burstcount;
    wire         fvc_avm_write;
    wire [127:0] fvc_avm_writedata;
    wire [15:0]  fvc_avm_byteenable;
    wire         fvc_avm_waitrequest;

    model3_sys #(
        .CYCLES_PER_LINE     (CYCLES_PER_LINE),
        .CYCLES_PER_SEC      (CYCLES_PER_SEC),
        .USART_TX_CYCLES     (USART_TX_CYCLES),
        .PVR_VAL             (PVR_VAL),
        .FAST_CLEAR          (1'b1),
        .EXTERNAL_SCANOUT    (1'b1),
        .ONCHIP_TG_PAL       (1'b1)
    ) u_sys (
        .clk               (clk),
        .ppc_clk           (ppc_clk),
        .rst               (guest_rst),
        .step15            (cfg_step15),
        .step20            (cfg_step20),
        .scanout_tick,
        .in_sys_b0         (in_sys_b0 & ext_sys_b0),
        .in_sys_b1         (in_sys_b1 & ext_sys_b1),
        .in_p1             (in_p1 & ext_p1),
        .in_p2             (in_p2 & ext_p2),
        .in_dsw            (in_dsw),
        .in_adc            (in_adc),
        .out_port_e        (out_port_e),
        .out_port_f        (out_port_f),
        .eep_host_en       (eep_host_en),
        .eep_host_we       (eep_host_we),
        .eep_host_addr     (eep_host_addr),
        .eep_host_wdata    (eep_host_wdata),
        .eep_host_rdata    (eep_host_rdata),
        .midi_tx_valid     (midi_tx_valid),
        .midi_tx_data      (midi_tx_data),
        .midi_tx_ready     (midi_tx_ready),
        .midi_rx_valid     (1'b0),
        .midi_rx_data      (8'h00),
        .sys_mem_req       (sys_mem_req),
        .sys_mem_we        (sys_mem_we),
        .sys_mem_region    (sys_mem_region),
        .sys_mem_addr      (sys_mem_addr),
        .sys_mem_be        (sys_mem_be),
        .sys_mem_wdata     (sys_mem_wdata),
        .sys_mem_ack       (sys_mem_ack),
        .sys_mem_line      (sys_mem_line),
        .r3d_mem_req       (r3d_mem_req),
        .r3d_mem_we        (r3d_mem_we),
        .r3d_mem_region    (r3d_mem_region),
        .r3d_mem_addr      (r3d_mem_addr),
        .r3d_mem_be        (r3d_mem_be),
        .r3d_mem_wdata     (r3d_mem_wdata),
        .r3d_mem_ack       (r3d_mem_ack),
        .r3d_mem_rdata     (r3d_mem_rdata),
        .tex_req           (tex_req),
        .tex_addr          (tex_addr),
        .tex_wdata         (tex_wdata),
        .tex_be            (tex_be),
        .tex_ack           (tex_ack),
        .tri_wr_req, .tri_wr_addr, .tri_wr_data, .tri_wr_grant, .tri_wr_pending,
        .tri_rd_req, .tri_rd_addr, .tri_rd_four, .tri_rd_valid, .tri_rd_data, .tri_rd_last,
        .tc_mem_req        (tc_mem_req),
        .tc_mem_addr       (tc_mem_addr),
        .tc_mem_next       (tc_mem_next),
        .tc_mem_ack        (tc_mem_ack),
        .tc_mem_row        (tc_mem_row),
        .tc_mem_rdata      (tc_mem_rdata),
        .fb_rd_req         (fb_rd_req),
        .fb_rd_need_rgba   (fb_rd_need_rgba),
        .fb_rd_addr        (fb_rd_addr),
        .fb_rd_ack         (fb_rd_ack),
        .fb_rd_rgba        (fb_rd_rgba),
        .fb_rd_depth       (fb_rd_depth),
        .fb_rd_stencil     (fb_rd_stencil),
        .fb_clr_req        (fb_clr_req),
        .fb_clr_is_fb      (fb_clr_is_fb),
        .fb_clr_left       (fb_clr_left),
        .fb_clr_right      (fb_clr_right),
        .fb_clr_top        (fb_clr_top),
        .fb_clr_bottom     (fb_clr_bottom),
        .fb_clr_rgba       (fb_clr_rgba),
        .fb_clr_ack        (fb_clr_ack),
        .tg_live_order, .tg_scan_order, .fb_frame_order, .fb_pending,
        .fb_flush,
        .fb_frame_start    (fb_frame_start),
        .fb_frame_done     (fb_frame_done),
        .fb_scan_sof       (fb_scan_sof),
        .fb_wr_req         (fb_wr_req),
        .fb_wr_addr        (fb_wr_addr),
        .fb_wr_rgba_we     (fb_wr_rgba_we),
        .fb_wr_rgba        (fb_wr_rgba),
        .fb_wr_mark        (fb_wr_mark),
        .fb_wr_ds_we       (fb_wr_ds_we),
        .fb_wr_depth       (fb_wr_depth),
        .fb_wr_stencil     (fb_wr_stencil),
        .fb_wr_ack         (fb_wr_ack),
        .fb_scan_req       (fb_scan_req),
        .fb_scan_addr      (fb_scan_addr),
        .fb_scan_ack       (fb_scan_ack),
        .fb_scan_rgba      (fb_scan_rgba),
        .fb_scan_mark      (fb_scan_mark),
        .tg_snapshot_req, .tg_snapshot_ack, .tg_vram_scan,
        .tg_vram_req       (tg_vram_req),
        .tg_vram_we        (tg_vram_we),
        .tg_vram_addr      (tg_vram_addr),
        .tg_vram_be        (tg_vram_be),
        .tg_vram_wdata     (tg_vram_wdata),
        .tg_vram_ack       (tg_vram_ack),
        .tg_vram_rdata     (tg_vram_rdata),
        .tg_pal_req        (tg_pal_req),
        .tg_pal_we         (tg_pal_we),
        .tg_pal_addr       (tg_pal_addr),
        .tg_pal_be         (tg_pal_be),
        .tg_pal_wdata      (tg_pal_wdata),
        .tg_pal_ack        (tg_pal_ack),
        .tg_pal_rdata      (tg_pal_rdata),
        .tg_pal_snoop_we   (tg_pal_snoop_we),
        .tg_pal_snoop_addr (tg_pal_snoop_addr),
        .tg_pal_snoop_be   (tg_pal_snoop_be),
        .tg_pal_snoop_wdata(tg_pal_snoop_wdata),
        .vid_de            (vid_de),
        .vid_x             (vid_x),
        .vid_y             (vid_y),
        .vid_rgb           (vid_rgb),
        .vid_hsync         (vid_hsync),
        .vid_vsync         (vid_vsync),
        .vid_frame_done    (vid_frame_done),
        .checkstop         (checkstop),
        .dbg_ic_hit, .dbg_ic_miss, .dbg_dc_hit, .dbg_dc_miss,
        .dbg_lsu_stall, .dbg_fpu_stall,
        .dbg_if_wait, .dbg_if_lsu, .dbg_if_kill,
        .dbg_ibus, .dbg_dbus, .dbg_render_busy, .dbg_draw, .dbg_vblank,
        .dbg_retire        (dbg_retire),
        .dbg_pc            (dbg_pc),
        .dbg_inst          (dbg_inst),
        .dbg_nodes_visited (dbg_nodes_visited),
        .dbg_nodes_culled  (dbg_nodes_culled),
        .dbg_tris_out      (dbg_tris_out),
        .dbg_px_tested     (dbg_px_tested),
        .dbg_px_passed_z   (dbg_px_passed_z),
        .dbg_px_shaded     (dbg_px_shaded),
        .dbg_tc_hits       (dbg_tc_hits),
        .dbg_tc_misses     (dbg_tc_misses),
        .dbg_ppc_int_n     (dbg_ppc_int_n),
        .dbg_r3d_busy      (dbg_r3d_busy),
        .dbg_scsi_busy     (dbg_scsi_busy),
        .dbg_led           (dbg_led),
        .dbg_srr0          (dbg_srr0),
        .dbg_srr1          (dbg_srr1),
        .dbg_dar           (dbg_dar),
        .dbg_dsisr         (dbg_dsisr),
        .dbg_lr            (dbg_lr)
    );

    m3_sound_board #(
        .CLK_HZ (CYCLES_PER_SEC)
    ) u_sound (
        .clk              (clk),
        .rst              (guest_rst),
        .midi_in_valid    (midi_tx_valid),
        .midi_in_data     (midi_tx_data),
        .midi_in_ready    (midi_tx_ready),
        .midi_out_valid   (snd_midi_out_valid),
        .midi_out_data    (snd_midi_out_data),
        .snd_mem_req      (snd_mem_req),
        .snd_mem_we       (snd_mem_we),
        .snd_mem_region   (snd_mem_region),
        .snd_mem_addr     (snd_mem_addr),
        .snd_mem_be       (snd_mem_be),
        .snd_mem_wdata    (snd_mem_wdata),
        .snd_mem_ack      (snd_mem_ack),
        .snd_mem_rdata    (snd_mem_rdata),
        .audio_left       (snd_raw_left),
        .audio_right      (snd_raw_right),
        .audio_valid      (snd_audio_valid),
        .dbg_boot_valid   (dbg_snd_boot_valid),
        .dbg_m68k_pc      (dbg_snd_pc),
        .dbg_midi_rx_cnt  (dbg_snd_midi_rx_cnt),
        .dbg_irq_cnt      (dbg_snd_irq_cnt),
        .dbg_active_slots (dbg_snd_active_slots),
        .dbg_peak_l       (dbg_snd_peak_l),
        .dbg_peak_r       (dbg_snd_peak_r),
        .dbg_overruns     (dbg_snd_overruns)
    );

    m3_audio_resampler #(
        .PERIOD_CYCLES (CYCLES_PER_SEC / 44100)
    ) u_resampler (
        .clk       (clk),
        .rst       (rst),
        .mute      (guest_rst || guest_hold),
        .in_valid  (snd_audio_valid),
        .in_left   (snd_raw_left),
        .in_right  (snd_raw_right),
        .out_left  (audio_left),
        .out_right (audio_right)
    );

    m3_bankb_axi u_bankb (
        .clk            (clk),
        .rst            (rst || memory_reset),
        .guest_rst      (guest_rst),
        .memory_ready   (memory_ready),
        .axi_fault      (axi_fault),
        .axi_idle       (axi_idle),
        .sys_mem_req    (sys_mem_req),
        .sys_mem_we     (sys_mem_we),
        .sys_mem_region (sys_mem_region),
        .sys_mem_addr   (sys_mem_addr),
        .sys_mem_be     (sys_mem_be),
        .sys_mem_wdata  (sys_mem_wdata),
        .sys_mem_ack    (sys_mem_ack),
        .sys_mem_line   (sys_mem_line),
        .r3d_mem_req    (r3d_mem_req),
        .r3d_mem_we     (r3d_mem_we),
        .r3d_mem_region (r3d_mem_region),
        .r3d_mem_addr   (r3d_mem_addr),
        .r3d_mem_be     (r3d_mem_be),
        .r3d_mem_wdata  (r3d_mem_wdata),
        .r3d_mem_ack    (r3d_mem_ack),
        .r3d_mem_rdata  (r3d_mem_rdata),
        .tex_req        (tex_req),
        .tex_addr       (tex_addr),
        .tex_wdata      (tex_wdata),
        .tex_be         (tex_be),
        .tex_ack        (tex_ack),
        .tri_wr_req, .tri_wr_addr, .tri_wr_data, .tri_wr_grant, .tri_wr_pending,
        .tri_rd_req, .tri_rd_addr, .tri_rd_four, .tri_rd_valid, .tri_rd_data, .tri_rd_last,
        .tc_mem_req     (tc_mem_req),
        .tc_mem_addr    (tc_mem_addr),
        .tc_mem_next    (tc_mem_next),
        .tc_mem_ack     (tc_mem_ack),
        .tc_mem_row     (tc_mem_row),
        .tc_mem_rdata   (tc_mem_rdata),
        .fb_rd_req         (fb_rd_req),
        .fb_rd_need_rgba   (fb_rd_need_rgba),
        .fb_rd_addr        (fb_rd_addr),
        .fb_rd_ack         (fb_rd_ack),
        .fb_rd_rgba        (fb_rd_rgba),
        .fb_rd_depth       (fb_rd_depth),
        .fb_rd_stencil     (fb_rd_stencil),
        .fb_wr_req         (fb_wr_req),
        .fb_wr_addr        (fb_wr_addr),
        .fb_wr_rgba_we     (fb_wr_rgba_we),
        .fb_wr_rgba        (fb_wr_rgba),
        .fb_wr_mark        (fb_wr_mark),
        .fb_wr_ds_we       (fb_wr_ds_we),
        .fb_wr_depth       (fb_wr_depth),
        .fb_wr_stencil     (fb_wr_stencil),
        .fb_wr_ack         (fb_wr_ack),
        .fb_clr_req        (fb_clr_req),
        .fb_clr_is_fb      (fb_clr_is_fb),
        .fb_clr_left       (fb_clr_left),
        .fb_clr_right      (fb_clr_right),
        .fb_clr_top        (fb_clr_top),
        .fb_clr_bottom     (fb_clr_bottom),
        .fb_clr_rgba       (fb_clr_rgba),
        .fb_clr_ack        (fb_clr_ack),
        .fb_frame_start    (fb_frame_start),
        .fb_frame_done     (fb_frame_done),
        .fb_scan_sof       (fb_scan_sof),
        .tg_live_order, .tg_scan_order, .fb_frame_order, .fb_pending,
        .fb_flush,
        .fb_vblank         (dbg_vblank),
        .fb_scan_ready,
        .fb_scan_fresh,
        .fb_scan_req    (fb_scan_req),
        .fb_scan_addr   (fb_scan_addr),
        .fb_scan_ack    (fb_scan_ack),
        .fb_scan_rgba   (fb_scan_rgba),
        .fb_scan_mark      (fb_scan_mark),
        .tg_snapshot_req, .tg_snapshot_ack, .tg_vram_scan,
        .tg_vram_req    (tg_vram_req),
        .tg_vram_we     (tg_vram_we),
        .tg_vram_addr   (tg_vram_addr),
        .tg_vram_be     (tg_vram_be),
        .tg_vram_wdata  (tg_vram_wdata),
        .tg_vram_ack    (tg_vram_ack),
        .tg_vram_rdata  (tg_vram_rdata),
        .tg_pal_req     (tg_pal_req),
        .tg_pal_we      (tg_pal_we),
        .tg_pal_addr    (tg_pal_addr),
        .tg_pal_be      (tg_pal_be),
        .tg_pal_wdata   (tg_pal_wdata),
        .tg_pal_ack     (tg_pal_ack),
        .tg_pal_rdata   (tg_pal_rdata),
        .tg_pal_snoop_we   (tg_pal_snoop_we),
        .tg_pal_snoop_addr (tg_pal_snoop_addr),
        .tg_pal_snoop_be   (tg_pal_snoop_be),
        .tg_pal_snoop_wdata(tg_pal_snoop_wdata),
        .snd_mem_req       (snd_mem_req),
        .snd_mem_we        (snd_mem_we),
        .snd_mem_region    (snd_mem_region),
        .snd_mem_addr      (snd_mem_addr),
        .snd_mem_be        (snd_mem_be),
        .snd_mem_wdata     (snd_mem_wdata),
        .snd_mem_ack       (snd_mem_ack),
        .snd_mem_rdata     (snd_mem_rdata),
        .ldr_req        (ldr_req),
        .ldr_we         (ldr_we),
        .ldr_clear_beat (ldr_clear_beat),
        .ldr_addr       (ldr_addr),
        .ldr_be         (ldr_be),
        .ldr_wdata      (ldr_wdata),
        .ldr_started    (ldr_started),
        .ldr_ack        (ldr_ack),
        .ldr_rdata      (ldr_rdata),
        .axi_awaddr     (axi_awaddr),
        .axi_awlen      (axi_awlen),
        .axi_awvalid    (axi_awvalid),
        .axi_awready    (axi_awready),
        .axi_wdata      (axi_wdata),
        .axi_wstrb      (axi_wstrb),
        .axi_wlast      (axi_wlast),
        .axi_wvalid     (axi_wvalid),
        .axi_wready     (axi_wready),
        .axi_bvalid     (axi_bvalid),
        .axi_bresp      (axi_bresp),
        .axi_bready     (axi_bready),
        .axi_araddr     (axi_araddr),
        .axi_arlen      (axi_arlen),
        .axi_arvalid    (axi_arvalid),
        .axi_arready    (axi_arready),
        .axi_rdata      (axi_rdata),
        .axi_rresp      (axi_rresp),
        .axi_rlast      (axi_rlast),
        .axi_rvalid     (axi_rvalid),
        .axi_rready     (axi_rready)
    );

    m3_fvc1_capture u_capture (
        .clk                (clk),
        .rst                (rst || cap_rst),
        .vid_de             (vid_de),
        .vid_x              (vid_x),
        .vid_y              (vid_y),
        .vid_rgb            (vid_rgb),
        .vid_frame_done     (vid_frame_done),
        .beacon_valid       (beacon_valid),
        .beacon_word        (beacon_word),
        .clocks             (clocks),
        .cap_avm_address    (fvc_avm_address),
        .cap_avm_burstcount (fvc_avm_burstcount),
        .cap_avm_write      (fvc_avm_write),
        .cap_avm_writedata  (fvc_avm_writedata),
        .cap_avm_byteenable (fvc_avm_byteenable),
        .cap_avm_waitrequest(fvc_avm_waitrequest),
        .cap_frame_count    (cap_frame_count),
        .cap_last_slot      (cap_last_slot),
        .cap_last_seq       (cap_last_seq),
        .cap_dropped        (cap_dropped)
    );

    fes_de25_pcm_capture #(
        .BASE_WORD      (28'h0010_0500),
        .SAMPLE_ACC_INC (PCM_ACC_INC),
        .SAMPLE_ACC_MOD (PCM_ACC_MOD)
    ) u_pcm_cap (
        .clk          (clk),
        .reset        (rst || cap_rst),
        .clocks       (clocks),
        .left_sample  (audio_left),
        .right_sample (audio_right),
        .s_address    (fvc_avm_address),
        .s_burstcount (fvc_avm_burstcount),
        .s_write      (fvc_avm_write),
        .s_writedata  (fvc_avm_writedata),
        .s_byteenable (fvc_avm_byteenable),
        .s_waitrequest(fvc_avm_waitrequest),
        .m_address    (cap_avm_address),
        .m_burstcount (cap_avm_burstcount),
        .m_write      (cap_avm_write),
        .m_writedata  (cap_avm_writedata),
        .m_byteenable (cap_avm_byteenable),
        .m_waitrequest(cap_avm_waitrequest)
    );

    m3_de25_loader #(
        .CLEAR_MAIN_BEATS (CLEAR_MAIN_BEATS),
        .CLEAR_GFX_BEATS  (CLEAR_GFX_BEATS),
        .CLEAR_SND_BEATS  (CLEAR_SND_BEATS)
    ) u_loader (
        .tile_events, .scan_stats,
        .clk               (clk),
        .rst               (rst),
        .memory_reset      (memory_reset),
        .memory_ready      (memory_ready),
        .guest_hold        (guest_hold),
        .axi_fault         (axi_fault),
        .axi_idle          (axi_idle),
        .host_address      (host_address),
        .host_byteenable   (host_byteenable),
        .host_read         (host_read),
        .host_write        (host_write),
        .host_writedata    (host_writedata),
        .host_waitrequest  (host_waitrequest),
        .host_readdatavalid(host_readdatavalid),
        .host_readdata     (host_readdata),
        .running           (running),
        .in_sys_b0         (in_sys_b0),
        .in_sys_b1         (in_sys_b1),
        .in_p1             (in_p1),
        .in_p2             (in_p2),
        .in_dsw            (in_dsw),
        .in_adc            (in_adc),
        .cfg_step15        (cfg_step15),
        .cfg_step20        (cfg_step20),
        .out_port_e        (out_port_e),
        .out_port_f        (out_port_f),
        .eep_host_en       (eep_host_en),
        .eep_host_we       (eep_host_we),
        .eep_host_addr     (eep_host_addr),
        .eep_host_wdata    (eep_host_wdata),
        .eep_host_rdata    (eep_host_rdata),
        .cap_frame_count   (cap_frame_count),
        .cap_last_slot     (cap_last_slot),
        .cap_last_seq      (cap_last_seq),
        .cap_dropped       (cap_dropped),
        .checkstop         (checkstop),
        .fb_frame_done     (fb_frame_done),
        .fb_scan_fresh,
        .beacon_valid,
        .beacon_frame      (beacon_word[31:10]),
        .dbg_ic_hit, .dbg_ic_miss, .dbg_dc_hit, .dbg_dc_miss,
        .dbg_lsu_stall, .dbg_fpu_stall,
        .dbg_if_wait, .dbg_if_lsu, .dbg_if_kill,
        .dbg_ibus, .dbg_dbus, .dbg_render_busy, .dbg_draw, .dbg_vblank,
        .dbg_retire        (dbg_retire),
        .dbg_pc            (dbg_pc),
        .dbg_inst          (dbg_inst),
        .dbg_tris_out      (dbg_tris_out),
        .dbg_px_shaded     (dbg_px_shaded),
        .dbg_tc_hits       (dbg_tc_hits),
        .dbg_tc_misses     (dbg_tc_misses),
        .dbg_ppc_int_n     (dbg_ppc_int_n),
        .dbg_r3d_busy      (dbg_r3d_busy),
        .dbg_scsi_busy     (dbg_scsi_busy),
        .dbg_led           (dbg_led),
        .dbg_srr0          (dbg_srr0),
        .dbg_srr1          (dbg_srr1),
        .dbg_dar           (dbg_dar),
        .dbg_dsisr         (dbg_dsisr),
        .dbg_lr            (dbg_lr),
        .dbg_snd_boot_valid  (dbg_snd_boot_valid),
        .dbg_snd_pc          (dbg_snd_pc),
        .dbg_snd_midi_rx_cnt (dbg_snd_midi_rx_cnt),
        .dbg_snd_irq_cnt     (dbg_snd_irq_cnt),
        .dbg_snd_active_slots(dbg_snd_active_slots),
        .dbg_snd_peak_l      (dbg_snd_peak_l),
        .dbg_snd_peak_r      (dbg_snd_peak_r),
        .dbg_snd_overruns    (dbg_snd_overruns),
        .dbg_snd_audio_l     (audio_left),
        .dbg_snd_audio_r     (audio_right),
        .ldr_req           (ldr_req),
        .ldr_we            (ldr_we),
        .ldr_clear_beat    (ldr_clear_beat),
        .ldr_addr          (ldr_addr),
        .ldr_be            (ldr_be),
        .ldr_wdata         (ldr_wdata),
        .ldr_started       (ldr_started),
        .ldr_ack           (ldr_ack),
        .ldr_rdata         (ldr_rdata)
    );

endmodule

// Observe the raw 496x384 video once per scan. This diagnostic has
// no path back to the renderer, frame slots, capture or scheduler.
// Never infer the validity of a scan solely from the counters.
// Check the frame sequence, total, capture drops and raw samples too.
module m3_scan_stats (
    input  logic        clk, rst,
    input  logic        vid_de,
    input  logic [8:0]  vid_x, vid_y,
    input  logic [23:0] vid_rgb,
    input  logic        vid_frame_done, wr_pat, wr_pal, scan_begin,
    input  logic [31:0] cap_last_seq,
    output logic [63:0] scan_stats
);
    logic [23:0] prev_px;
    logic [14:0] black, sharp, pixels;
    logic [2:0] edge_ch;
    logic black_q, valid_q;
    wire sample_px = vid_de && vid_x < 9'd496 && vid_y >= 9'd248 && vid_y < 9'd284;
    // Record accepted writes from the scan request through the final
    // observed pixel. The shorter palette interval includes pauses
    // between the first and last observed pixel, including row gaps.
    logic watch, inside_rows, pat_seen, pal_seen, row_pal;
    always_ff @(posedge clk) begin
        if (rst || scan_begin) begin
            watch <= !rst;
            inside_rows <= 1'b0;
            pat_seen <= !rst && wr_pat;
            pal_seen <= !rst && wr_pal;
            row_pal <= 1'b0;
        end else if (watch) begin
            if (sample_px) inside_rows <= 1'b1;
            if (sample_px && vid_x == 9'd495 && vid_y == 9'd283) watch <= 1'b0;
            if (wr_pat) pat_seen <= 1'b1;
            if (wr_pal) begin
                pal_seen <= 1'b1;
                if (inside_rows || sample_px) row_pal <= 1'b1;
            end
        end
    end
    for (genvar i = 0; i < 3; i++) begin : g_diff
        wire signed [8:0] diff = $signed({1'b0, vid_rgb[i*8+:8]}) -
                                 $signed({1'b0, prev_px[i*8+:8]});
        always_ff @(posedge clk)
            edge_ch[i] <= vid_x != 0 && (diff > 9'sd80 || diff < -9'sd80);
    end
    always_ff @(posedge clk) begin
        if (sample_px) prev_px <= vid_rgb;
        valid_q <= !rst && sample_px;
        black_q <= !(|{vid_rgb[23:19],vid_rgb[15:11],vid_rgb[7:3]});
        if (rst || vid_frame_done) begin
            pixels <= 0;
            sharp <= 0;
            black <= 0;
            scan_stats <= rst ? 64'd0 : {pat_seen, pal_seen, sharp, black, cap_last_seq[15:0] + 16'd1, row_pal, pixels};
        end else if (valid_q) begin
            pixels <= pixels + 1'd1;
            if (black_q) black <= black + 1'd1;
            if (|edge_ch) sharp <= sharp + 1'd1;
        end
    end
endmodule
