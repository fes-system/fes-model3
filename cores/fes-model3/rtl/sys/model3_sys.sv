// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 Mainboard System Core (Milestone M3b).
// Integrates:
//   - ppc603e       (66 MHz PowerPC 603e integer + FP64 FPU + MMU + L1$)
//   - r3d_top       (Real3D Mercury Step 1.0 renderer)
//   - m3_periph_top (Tilegen, 53C810A, MPC105, JTAG, 315-5649/93C46, RTC, USART, sys regs)
//   - m3_r3d_host   (Real3D host status/LOS/FIFO/upload/frame coordinator)
//   - m3_bus        (rotating arbiter, 64->32->8 splitter, BE<->LE bridge)

module model3_sys #(
    parameter int          CYCLES_PER_LINE = 2706,
    parameter int          CYCLES_PER_SEC  = 66_000_000,
    parameter int          USART_TX_CYCLES = 21120,
    parameter logic [31:0] PVR_VAL         = 32'h0007_1202,
    parameter logic        CI_EN               = 1'b0,
    parameter logic [31:0] CI_BASE             = 32'h0000_0000,
    parameter logic [31:0] CI_MASK             = 32'h0000_0000,
    parameter bit          FAST_CLEAR          = 1'b0,
    parameter bit          EXTERNAL_SCANOUT    = 1'b0,
    parameter bit          ONCHIP_TG_PAL       = 1'b0
) (
    input  logic        clk,
    input  logic        ppc_clk,
    input  logic        rst,
    input  logic        step15 = 1'b0,
    input  logic        step20 = 1'b0,
    input  logic        step21 = 1'b0,
    input  logic        cfg_ski = 1'b0,
    input  logic [31:0] sec_key = 32'd0,

    // One pulse per requested output frame in the machine clock domain.
    input  logic        scanout_tick,

    // Board / player active-low inputs & outputs
    input  logic [7:0]  in_sys_b0,
    input  logic [7:0]  in_sys_b1,
    input  logic [7:0]  in_p1,
    input  logic [7:0]  in_p2,
    input  logic [7:0]  in_dsw,
    input  logic [63:0] in_adc,
    output logic [7:0]  out_port_e,
    output logic [7:0]  out_port_f,

    // 93C46 host EEPROM preload/readback
    input  logic        eep_host_en,
    input  logic        eep_host_we,
    input  logic [5:0]  eep_host_addr,
    input  logic [15:0] eep_host_wdata,
    output logic [15:0] eep_host_rdata,

    // Sound-board MIDI stream
    output logic        midi_tx_valid,
    output logic [7:0]  midi_tx_data,
    input  logic        midi_tx_ready,
    input  logic        midi_rx_valid,
    input  logic [7:0]  midi_rx_data,

    // Fast 64-bit BE system memory port
    // Regions: 0=Main RAM (8 MiB), 1=Fixed CROM (8 MiB),
    //          2=Banked CROM (16x8 MiB), 3=Backup RAM (128 KiB)
    output logic        sys_mem_req,
    output logic        sys_mem_we,
    output logic [1:0]  sys_mem_region,
    output logic [23:0] sys_mem_addr,
    output logic [7:0]  sys_mem_be,
    output logic [63:0] sys_mem_wdata,
    input  logic        sys_mem_ack,
    input  logic [255:0] sys_mem_line,

    // Arbitrated 32-bit LE Real3D memory port
    // Regions: 0=cull_lo, 1=cull_hi, 2=poly_ram, 3=vrom, 4=tex_fifo
    output logic        r3d_mem_req,
    output logic        r3d_mem_we,
    output logic [2:0]  r3d_mem_region,
    output logic [23:0] r3d_mem_addr,
    output logic [3:0]  r3d_mem_be,
    output logic [63:0] r3d_mem_wdata,
    input  logic        r3d_mem_ack,
    input  logic [63:0] r3d_mem_rdata,

    // Real3D Texture RAM (8 MiB) write and 16-row, 256-bit tile refill ports
    output logic        tex_req,
    output logic [21:0] tex_addr,
    output logic [15:0] tex_wdata,
    output logic [1:0]  tex_be,
    input  logic        tex_ack,

    output logic         tri_wr_req,
    output logic [14:0]  tri_wr_addr,
    output logic [255:0] tri_wr_data,
    input  logic         tri_wr_grant,
    input  logic [5:0]   tri_wr_pending,
    output logic         tri_rd_req,
    output logic [12:0]  tri_rd_addr,
    output logic         tri_rd_four,
    input  logic         tri_rd_valid,
    input  logic [255:0] tri_rd_data,
    input  logic         tri_rd_last,

    output logic        tc_mem_req,
    output logic [13:0] tc_mem_addr,
    output logic [14:0] tc_mem_next,
    input  logic        tc_mem_ack,
    input  logic [3:0]   tc_mem_row,
    input  logic [255:0] tc_mem_rdata,

    // Real3D Framebuffer read/write ports (496x384 = 190,464 pixels)
    output logic        fb_rd_req,
    output logic        fb_rd_need_rgba,
    output logic [17:0] fb_rd_addr,
    input  logic        fb_rd_ack,
    input  logic [31:0] fb_rd_rgba,
    input  logic [31:0] fb_rd_depth,
    input  logic [7:0]  fb_rd_stencil,

    // Real3D bulk clear & frame sync ports
    output logic        fb_clr_req,
    output logic        fb_clr_is_fb,
    output logic [8:0]  fb_clr_left,
    output logic [8:0]  fb_clr_right,
    output logic [8:0]  fb_clr_top,
    output logic [8:0]  fb_clr_bottom,
    output logic [31:0] fb_clr_rgba,
    input  logic        fb_clr_ack,
    output logic [3:0]  tg_live_order,
    output logic [3:0]  fb_frame_order,
    output logic        fb_pending,
    input  logic [3:0]  tg_scan_order,
    output logic        fb_flush,
    output logic        fb_frame_start,
    output logic        fb_frame_done,
    output logic        fb_scan_sof,

    output logic        fb_wr_req,
    output logic [17:0] fb_wr_addr,
    output logic        fb_wr_rgba_we,
    output logic [31:0] fb_wr_rgba,
    output logic        fb_wr_mark,
    output logic        fb_wr_ds_we,
    output logic [31:0] fb_wr_depth,
    output logic [7:0]  fb_wr_stencil,
    input  logic        fb_wr_ack,

    // Dedicated scanout read port for raw 3D colour and transparency mark
    output logic        fb_scan_req,
    output logic [17:0] fb_scan_addr,
    input  logic        fb_scan_ack,
    input  logic [31:0] fb_scan_rgba,
    input  logic        fb_scan_mark,

    // Arbitrated Tilegen VRAM (1 MiB, 32-bit LE) & Palette RAM (128 KiB, 32-bit LE)
    output logic        tg_snapshot_req,
    input  logic        tg_snapshot_ack,
    output logic        tg_vram_scan,
    output logic        tg_vram_req,
    output logic        tg_vram_we,
    output logic [17:0] tg_vram_addr,
    output logic [3:0]  tg_vram_be,
    output logic [31:0] tg_vram_wdata,
    input  logic        tg_vram_ack,
    input  logic [31:0] tg_vram_rdata,

    output logic        tg_pal_req,
    output logic        tg_pal_we,
    output logic [14:0] tg_pal_addr,
    output logic [3:0]  tg_pal_be,
    output logic [31:0] tg_pal_wdata,
    input  logic        tg_pal_ack,
    input  logic [31:0] tg_pal_rdata,

    // Optional snoop write port to keep ONCHIP_TG_PAL coherent with loader writes/clears
    input  logic        tg_pal_snoop_we,
    input  logic [14:0] tg_pal_snoop_addr,
    input  logic [1:0]  tg_pal_snoop_be,
    input  logic [15:0] tg_pal_snoop_wdata,

    // Composited video output (496x384 RGB888)
    output logic        vid_de,
    output logic [8:0]  vid_x,
    output logic [8:0]  vid_y,
    output logic [23:0] vid_rgb,
    output logic        vid_hsync,
    output logic        vid_vsync,
    output logic        vid_frame_done,

    // Debug / telemetry
    output logic        checkstop,
    output logic [3:0]  dbg_ic_hit,
    output logic [3:0]  dbg_ic_miss,
    output logic [3:0]  dbg_dc_hit,
    output logic [3:0]  dbg_dc_miss,
    output logic [3:0]  dbg_lsu_stall,
    output logic [3:0]  dbg_fpu_stall,
    output logic [3:0]  dbg_if_wait,
    output logic [3:0]  dbg_if_lsu,
    output logic [3:0]  dbg_if_kill,
    output logic        dbg_ibus,
    output logic        dbg_dbus,
    output logic        dbg_render_busy,
    output logic        dbg_draw,
    output logic        dbg_vblank,
    output logic [3:0]  dbg_retire,
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_inst,
    output logic [31:0] dbg_nodes_visited,
    output logic [31:0] dbg_nodes_culled,
    output logic [31:0] dbg_tris_out,
    output logic [31:0] dbg_px_tested,
    output logic [31:0] dbg_px_passed_z,
    output logic [31:0] dbg_px_shaded,
    output logic [31:0] dbg_tc_hits,
    output logic [31:0] dbg_tc_misses,
    output logic        dbg_ppc_int_n,
    output logic        dbg_r3d_busy,
    output logic        dbg_scsi_busy,
    output logic [7:0]  dbg_led,
    output logic [31:0] dbg_srr0,
    output logic [31:0] dbg_srr1,
    output logic [31:0] dbg_dar,
    output logic [31:0] dbg_dsisr,
    output logic [31:0] dbg_lr
);

    // -------------------------------------------------------------------------
    // Timebase / RTC / Tilegen line tick dividers
    // -------------------------------------------------------------------------
    logic        tb_tick;
    logic        unused_power_halted;
    logic        ppc_rst, ppc_step15, ppc_step20, ppc_int_n_sync;
    wire         step20_plus = step20 || step21;
    wire         step15_plus = step15 || step20_plus;
    logic        ppc_snoop_inv_en;
    logic [6:0]  ppc_snoop_inv_set;
    logic        cpu_checkstop, cpu_dbg_retire;
    logic        cpu_dbg_ic_hit, cpu_dbg_ic_miss, cpu_dbg_dc_hit, cpu_dbg_dc_miss;
    logic        cpu_dbg_lsu_stall, cpu_dbg_fpu_stall;
    logic        cpu_dbg_if_wait, cpu_dbg_if_lsu, cpu_dbg_if_kill;
    logic [31:0] cpu_dbg_pc, cpu_dbg_inst, cpu_dbg_srr0, cpu_dbg_srr1;
    logic [31:0] cpu_dbg_dar, cpu_dbg_dsisr, cpu_dbg_lr;
    logic [26:0] rtc_div;
    logic        rtc_tick_1hz;
    logic        tg_line_tick;

    always_ff @(posedge clk) begin
        if (rst) begin
            rtc_div      <= 27'd0;
            rtc_tick_1hz <= 1'b0;
        end else if (rtc_div + 27'd1 >= 27'(CYCLES_PER_SEC)) begin
            rtc_div      <= 27'd0;
            rtc_tick_1hz <= 1'b1;
        end else begin
            rtc_div      <= rtc_div + 27'd1;
            rtc_tick_1hz <= 1'b0;
        end
    end

    m3_timing #(
        .CYCLES_PER_LINE(CYCLES_PER_LINE), .CYCLES_PER_SEC(CYCLES_PER_SEC)
    ) u_timing (
        .clk, .rst, .line_tick(tg_line_tick),
        .ppc_clk, .ppc_rst, .tb_tick
    );

    // -------------------------------------------------------------------------
    // Internal interconnects
    // -------------------------------------------------------------------------
    logic        ppc_int_n;
    logic        cpu_i_req, cpu_i_ack, cpu_i_fill;
    logic [31:2] cpu_i_addr;
    logic [31:0] cpu_i_rdata;
    logic        cpu_d_req, cpu_d_we, cpu_d_ack, cpu_d_fill;
    logic [31:3] cpu_d_addr;
    logic [7:0]  cpu_d_be;
    logic [63:0] cpu_d_wdata, cpu_d_rdata;
    logic        ppc_i_req, ppc_i_ack, ppc_i_pair_ack, ppc_i_fill;
    logic [31:2] ppc_i_addr;
    logic [31:0] ppc_i_rdata;
    logic [63:0] ppc_i_pair_data;
    logic        ppc_d_req, ppc_d_we, ppc_d_ack, ppc_d_fill;
    logic [31:3] ppc_d_addr;
    logic [7:0]  ppc_d_be;
    logic [63:0] ppc_d_wdata, ppc_d_rdata;

    logic        scsi_dma_req, scsi_dma_we, scsi_dma_ack;
    logic [31:2] scsi_dma_addr;
    logic [3:0]  scsi_dma_be;
    logic [31:0] scsi_dma_wdata, scsi_dma_rdata;
    logic        scsi_reg_req, scsi_reg_we;
    logic [6:0]  scsi_reg_addr;
    logic [7:0]  scsi_reg_wdata, scsi_reg_rdata;

    logic [3:0]  crom_bank;
    logic        block_culling, sun_clamp_en;
    logic [56:0] upd_mem_cfg;
    logic [15:0] r3d_cmd, scsi_cmd;
    logic [31:0] r3d_bar0, scsi_bar0, scsi_bar1;

    logic        pci_addr_we, pci_data_req, pci_data_we, pci_data_ack, pci_dir_we;
    logic [31:0] pci_addr_wdata, pci_data_wdata, pci_data_rdata;
    logic [3:0]  pci_data_be;
    logic [7:0]  pci_dir_addr, pci_dir_wdata;

    logic        io_reg_req, io_reg_we;
    logic [3:0]  io_reg_addr;
    logic [7:0]  io_reg_wdata, io_reg_rdata;

    logic        rtc_reg_we;
    logic [3:0]  rtc_reg_addr, rtc_reg_wdata, rtc_reg_rdata;
    logic [31:0] rtc_word_rdata;

    logic        usart_reg_req, usart_reg_we, usart_reg_addr;
    logic [7:0]  usart_reg_wdata, usart_reg_rdata;

    logic        sys_reg_req, sys_reg_we;
    logic [3:0]  sys_reg_addr;
    logic [7:0]  sys_reg_wdata, sys_reg_rdata;

    logic        tg_reg_req, tg_reg_we;
    logic [4:0]  tg_reg_addr;
    logic [31:0] tg_reg_wdata, tg_reg_rdata;
    logic        tg_draw_frame_pulse, tg_in_active, tg_vblank, tg_ping_pong_flip;
    logic [8:0]  tg_active_y;
    logic        tg_line_start, tg_line_busy, tg_line_done;
    logic [8:0]  tg_line_y;

    logic        tg_vram_rd_req, tg_vram_rd_ack;
    logic [17:0] tg_vram_rd_addr;
    logic [31:0] tg_vram_rd_rdata;
    logic        tg_vram_bus_req, tg_vram_bus_we, tg_vram_bus_ack;
    logic [17:0] tg_vram_bus_addr;
    logic [3:0]  tg_vram_bus_be;
    logic [31:0] tg_vram_bus_wdata, tg_vram_bus_rdata;

    logic        tg_pal_rd_req, tg_pal_rd_ack;
    logic [14:0] tg_pal_rd_addr;
    logic [15:0] tg_pal_rd_rdata;
    logic        tg_pal_bus_req, tg_pal_bus_we, tg_pal_bus_ack;
    logic [14:0] tg_pal_bus_addr;
    logic [3:0]  tg_pal_bus_be;
    logic [31:0] tg_pal_bus_wdata, tg_pal_bus_rdata;

    logic        comp_re;
    logic [8:0]  comp_x;
    logic [8:0]  scan_x, scan_y;
    logic [31:0] comp_r3d_rgba;
    logic [23:0] comp_rgb;

    logic        r3d_dma_reg_req, r3d_dma_reg_we;
    logic [3:0]  r3d_dma_reg_addr, r3d_dma_reg_be;
    logic [31:0] r3d_dma_reg_wdata, r3d_dma_reg_rdata;

    logic        sec_reg_req, sec_reg_we, sec_reg_ack;
    logic [3:0]  sec_reg_addr, sec_reg_be;
    logic [31:0] sec_reg_wdata, sec_reg_rdata;
    logic        sec_mem_req, sec_mem_ack;
    logic [14:0] sec_mem_addr;
    logic [15:0] sec_mem_rdata;

    logic [3:0]  r3d_stat_addr;
    logic [31:0] r3d_stat_rdata;
    logic        r3d_cmd_flush, r3d_tex_port_we, r3d_tex_port_full;
    logic [31:0] r3d_tex_port_wdata;
    logic        r3d_tex_fifo_req, r3d_tex_fifo_ack;
    logic [31:0] r3d_tex_fifo_wdata;
    logic        r3d_cfg_we;
    logic [1:0]  r3d_cfg_addr;
    logic [31:0] r3d_cfg_wdata;
    logic [31:0] cfg_pp_size, cfg_flags, cfg_pp_upd_size;

    logic        r3d_bus_req, r3d_bus_we, r3d_bus_ack;
    logic [1:0]  r3d_bus_region;
    logic [19:0] r3d_bus_addr;
    logic [3:0]  r3d_bus_be;
    logic [31:0] r3d_bus_wdata, r3d_bus_rdata;

    logic        host_fifo_req, host_fifo_we, host_fifo_ack;
    logic [2:0]  host_fifo_region;
    logic [22:0] host_fifo_addr;
    logic [3:0]  host_fifo_be;
    logic [63:0] host_fifo_wdata, host_fifo_rdata;

    logic        geom_mem_req, geom_mem_ack;
    logic [1:0]  geom_mem_region;
    logic [23:0] geom_mem_addr;
    logic [31:0] geom_mem_rdata;

    logic        txup_vrom_req, txup_vrom_ack;
    logic [23:0] txup_vrom_addr_o;
    logic [31:0] txup_vrom_rdata;

    logic        txup_start, txup_busy, txup_done, txup_src_fifo, txup_direct_en;
    logic [31:0] txup_direct_hdr;
    logic [23:0] txup_vrom_addr;
    logic        r3d_frame_start, r3d_frame_busy, r3d_frame_done;
    logic        r3d_block_culling;
    logic [31:0] los_val [0:3];

    assign dbg_ibus = ppc_i_req;
    assign dbg_dbus = ppc_d_req;
    assign dbg_render_busy = r3d_frame_busy;
    assign dbg_draw = tg_draw_frame_pulse;
    assign dbg_vblank = tg_vblank;
    assign dbg_ppc_int_n = ppc_int_n;
    assign dbg_r3d_busy  = r3d_frame_busy || txup_busy;

    // -------------------------------------------------------------------------
    // PPC 603e CPU (ppc_clk = 150 MHz) + synchronous 3:2 bridge to clk (100 MHz)
    // -------------------------------------------------------------------------
    m3_ppc_bridge u_ppc_bridge (
        .clk                (clk),
        .ppc_clk            (ppc_clk),
        .rst                (rst),
        .step15_i           (step15),
        .step20_i           (step20_plus),
        .int_n_i            (ppc_int_n),
        .snoop_inv_en_i     (scsi_dma_ack && scsi_dma_we && (scsi_dma_addr[31:23] == 9'd0)),
        .snoop_inv_set_i    (scsi_dma_addr[11:5]),
        .ppc_rst_o          (ppc_rst),
        .ppc_step15_o       (ppc_step15),
        .ppc_step20_o       (ppc_step20),
        .ppc_int_n_o        (ppc_int_n_sync),
        .ppc_snoop_inv_en_o (ppc_snoop_inv_en),
        .ppc_snoop_inv_set_o(ppc_snoop_inv_set),
        .cpu_i_req          (cpu_i_req),
        .cpu_i_fill         (cpu_i_fill),
        .cpu_i_addr         (cpu_i_addr),
        .cpu_i_ack          (cpu_i_ack),
        .cpu_i_rdata        (cpu_i_rdata),
        .cpu_d_req          (cpu_d_req),
        .cpu_d_fill         (cpu_d_fill),
        .cpu_d_we           (cpu_d_we),
        .cpu_d_addr         (cpu_d_addr),
        .cpu_d_be           (cpu_d_be),
        .cpu_d_wdata        (cpu_d_wdata),
        .cpu_d_ack          (cpu_d_ack),
        .cpu_d_rdata        (cpu_d_rdata),
        .bus_i_req          (ppc_i_req),
        .bus_i_fill         (ppc_i_fill),
        .bus_i_addr         (ppc_i_addr),
        .bus_i_ack          (ppc_i_ack),
        .bus_i_pair_ack     (ppc_i_pair_ack),
        .bus_i_pair_data    (ppc_i_pair_data),
        .bus_i_rdata        (ppc_i_rdata),
        .bus_d_req          (ppc_d_req),
        .bus_d_fill         (ppc_d_fill),
        .bus_d_we           (ppc_d_we),
        .bus_d_addr         (ppc_d_addr),
        .bus_d_be           (ppc_d_be),
        .bus_d_wdata        (ppc_d_wdata),
        .bus_d_ack          (ppc_d_ack),
        .bus_d_rdata        (ppc_d_rdata),
        .cpu_checkstop_i    (cpu_checkstop),
        .cpu_dbg_retire_i   (cpu_dbg_retire),
        .cpu_dbg_ic_hit_i   (cpu_dbg_ic_hit),
        .cpu_dbg_ic_miss_i  (cpu_dbg_ic_miss),
        .cpu_dbg_dc_hit_i   (cpu_dbg_dc_hit),
        .cpu_dbg_dc_miss_i  (cpu_dbg_dc_miss),
        .cpu_dbg_lsu_stall_i(cpu_dbg_lsu_stall),
        .cpu_dbg_fpu_stall_i(cpu_dbg_fpu_stall),
        .cpu_dbg_if_wait_i(cpu_dbg_if_wait),
        .cpu_dbg_if_lsu_i(cpu_dbg_if_lsu),
        .cpu_dbg_if_kill_i(cpu_dbg_if_kill),
        .cpu_dbg_pc_i       (cpu_dbg_pc),
        .cpu_dbg_inst_i     (cpu_dbg_inst),
        .cpu_dbg_srr0_i     (cpu_dbg_srr0),
        .cpu_dbg_srr1_i     (cpu_dbg_srr1),
        .cpu_dbg_dar_i      (cpu_dbg_dar),
        .cpu_dbg_dsisr_i    (cpu_dbg_dsisr),
        .cpu_dbg_lr_i       (cpu_dbg_lr),
        .checkstop_o        (checkstop),
        .dbg_retire_o       (dbg_retire),
        .dbg_ic_hit_o       (dbg_ic_hit),
        .dbg_ic_miss_o      (dbg_ic_miss),
        .dbg_dc_hit_o       (dbg_dc_hit),
        .dbg_dc_miss_o      (dbg_dc_miss),
        .dbg_lsu_stall_o    (dbg_lsu_stall),
        .dbg_fpu_stall_o    (dbg_fpu_stall),
        .dbg_if_wait_o    (dbg_if_wait),
        .dbg_if_lsu_o    (dbg_if_lsu),
        .dbg_if_kill_o    (dbg_if_kill),
        .dbg_pc_o           (dbg_pc),
        .dbg_inst_o         (dbg_inst),
        .dbg_srr0_o         (dbg_srr0),
        .dbg_srr1_o         (dbg_srr1),
        .dbg_dar_o          (dbg_dar),
        .dbg_dsisr_o        (dbg_dsisr),
        .dbg_lr_o           (dbg_lr)
    );

    ppc603e #(
        .PVR_VAL     (PVR_VAL),
        .CI_EN       (CI_EN),
        .CI_BASE     (CI_BASE),
        .CI_MASK     (CI_MASK),
        .COHERENT_WT (1'b1),
        // The FPU runs at 3/2 of the machine rate. Start the multiplier
        // on the input edge only when ppc_clk is at most 100 MHz.
        .FOLD_SINGLE (3 * CYCLES_PER_SEC <= 2 * 100_000_000)
    ) u_cpu (
        .clk         (ppc_clk),
        .rst         (ppc_rst),
        .int_n       (ppc_int_n_sync),
        .smi_n       (1'b1),
        .mcp_n       (1'b1),
        .sreset_n    (1'b1),
        .tb_tick     (tb_tick),
        .step15      (ppc_step15),
        .step20      (ppc_step20),
        .checkstop    (cpu_checkstop),
        .power_halted (unused_power_halted),
        .i_req       (cpu_i_req),
        .i_fill      (cpu_i_fill),
        .i_addr      (cpu_i_addr),
        .i_ack       (cpu_i_ack),
        .i_rdata     (cpu_i_rdata),
        .d_req       (cpu_d_req),
        .d_fill      (cpu_d_fill),
        .d_we        (cpu_d_we),
        .d_addr      (cpu_d_addr),
        .d_be        (cpu_d_be),
        .d_wdata     (cpu_d_wdata),
        .d_ack         (cpu_d_ack),
        .d_rdata       (cpu_d_rdata),
        .snoop_inv_en  (ppc_snoop_inv_en),
        .snoop_inv_set (ppc_snoop_inv_set),
        .dbg_retire  (cpu_dbg_retire),
        .dbg_pc      (cpu_dbg_pc),
        .dbg_inst    (cpu_dbg_inst),
        .dbg_ic_hit   (cpu_dbg_ic_hit),
        .dbg_ic_miss  (cpu_dbg_ic_miss),
        .dbg_dc_hit   (cpu_dbg_dc_hit),
        .dbg_dc_miss  (cpu_dbg_dc_miss),
        .dbg_lsu_stall(cpu_dbg_lsu_stall),
        .dbg_fpu_stall(cpu_dbg_fpu_stall),
        .dbg_if_wait(cpu_dbg_if_wait),
        .dbg_if_lsu(cpu_dbg_if_lsu),
        .dbg_if_kill(cpu_dbg_if_kill),
        .dbg_srr0    (cpu_dbg_srr0),
        .dbg_srr1    (cpu_dbg_srr1),
        .dbg_dar     (cpu_dbg_dar),
        .dbg_dsisr   (cpu_dbg_dsisr),
        .dbg_lr      (cpu_dbg_lr)
    );

    // -------------------------------------------------------------------------
    // Real3D Mercury renderer
    // -------------------------------------------------------------------------
    logic        raw_valid;
    logic [8:0]  raw_y;
    assign fb_flush       = r3d_cmd_flush;
    assign fb_frame_start = r3d_frame_start;
    assign fb_frame_done  = r3d_frame_done;

    r3d_top #(
        .FAST_CLEAR          (FAST_CLEAR)
    ) u_r3d (
        .clk               (clk),
        .rst               (rst),
        .step15            (step15_plus),
        .step20            (step20_plus),
        .txup_start        (txup_start),
        .txup_vrom_addr    (txup_vrom_addr),
        .txup_direct_en    (txup_direct_en),
        .txup_direct_hdr   (txup_direct_hdr),
        .txup_busy         (txup_busy),
        .txup_done         (txup_done),
        .scan_valid        (raw_valid),
        .scan_x            (scan_x),
        .scan_y            (raw_y),
        .scan_pixel        ({fb_scan_mark, fb_scan_rgba}),
        .scan_out_valid    (comp_re),
        .scan_rgba         (comp_r3d_rgba),
        .frame_start       (r3d_frame_start),
        .block_culling     (r3d_block_culling),
        .sun_clamp         (sun_clamp_en),
        .frame_busy        (r3d_frame_busy),
        .frame_done        (r3d_frame_done),
        .los_val           (los_val),
        .geom_mem_req      (geom_mem_req),
        .geom_mem_region   (geom_mem_region),
        .geom_mem_addr     (geom_mem_addr),
        .geom_mem_ack      (geom_mem_ack),
        .geom_mem_rdata    (geom_mem_rdata),
        .txup_vrom_req     (txup_vrom_req),
        .txup_vrom_addr_o  (txup_vrom_addr_o),
        .txup_vrom_ack     (txup_vrom_ack),
        .txup_vrom_rdata   (txup_vrom_rdata),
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
        .fb_wr_req         (fb_wr_req),
        .fb_wr_addr        (fb_wr_addr),
        .fb_wr_rgba_we     (fb_wr_rgba_we),
        .fb_wr_rgba        (fb_wr_rgba),
        .fb_wr_mark        (fb_wr_mark),
        .fb_wr_ds_we       (fb_wr_ds_we),
        .fb_wr_depth       (fb_wr_depth),
        .fb_wr_stencil     (fb_wr_stencil),
        .fb_wr_ack         (fb_wr_ack),
        .dbg_nodes_visited (dbg_nodes_visited),
        .dbg_nodes_culled  (dbg_nodes_culled),
        .dbg_tris_out      (dbg_tris_out),
        .dbg_px_tested     (dbg_px_tested),
        .dbg_px_passed_z   (dbg_px_passed_z),
        .dbg_px_shaded     (dbg_px_shaded),
        .dbg_tc_hits       (dbg_tc_hits),
        .dbg_tc_misses     (dbg_tc_misses)
    );

    // -------------------------------------------------------------------------
    // Mainboard peripherals (M3a)
    // -------------------------------------------------------------------------
    m3_periph_top #(
        .USART_TX_CYCLES(USART_TX_CYCLES),
        .STREAM_PALETTE(ONCHIP_TG_PAL),
        .LATCH_DISPLAY(EXTERNAL_SCANOUT)
    ) u_periph (
        .clk                 (clk),
        .rst                 (rst),
        .step15              (step15),
        .step20              (step20),
        .step21              (step21),
        .cfg_ski             (cfg_ski),
        .sec_key             (sec_key),
        .tg_live_order, .tg_scan_order,
        .tg_reg_req          (tg_reg_req),
        .tg_reg_we           (tg_reg_we),
        .tg_reg_addr         (tg_reg_addr),
        .tg_reg_wdata        (tg_reg_wdata),
        .tg_reg_rdata        (tg_reg_rdata),
        .tg_draw_frame_pulse (tg_draw_frame_pulse),
        .tg_line_tick        (tg_line_tick),
        .tg_active_y         (tg_active_y),
        .tg_in_active        (tg_in_active),
        .tg_vblank           (tg_vblank),
        .tg_ping_pong_flip   (tg_ping_pong_flip),
        .tg_line_start       (tg_line_start),
        .tg_line_y           (tg_line_y),
        .tg_line_busy        (tg_line_busy),
        .tg_line_done        (tg_line_done),
        .tg_vram_req         (tg_vram_rd_req),
        .tg_vram_addr        (tg_vram_rd_addr),
        .tg_vram_ack         (tg_vram_rd_ack),
        .tg_vram_rdata       (tg_vram_rd_rdata),
        .tg_pal_req          (tg_pal_rd_req),
        .tg_pal_addr         (tg_pal_rd_addr),
        .tg_pal_ack          (tg_pal_rd_ack),
        .tg_pal_rdata        (tg_pal_rd_rdata),
        .comp_re             (comp_re),
        .comp_x              (comp_x),
        .comp_page           (scan_y[0]),
        .r3d_rgba            (comp_r3d_rgba),
        .comp_rgb            (comp_rgb),
        .scsi_reg_req        (scsi_reg_req),
        .scsi_reg_we         (scsi_reg_we),
        .scsi_reg_addr       (scsi_reg_addr),
        .scsi_reg_wdata      (scsi_reg_wdata),
        .scsi_reg_rdata      (scsi_reg_rdata),
        .scsi_dma_req        (scsi_dma_req),
        .scsi_dma_we         (scsi_dma_we),
        .scsi_dma_addr       (scsi_dma_addr),
        .scsi_dma_be         (scsi_dma_be),
        .scsi_dma_wdata      (scsi_dma_wdata),
        .scsi_dma_ack        (scsi_dma_ack),
        .scsi_dma_rdata      (scsi_dma_rdata),
        .scsi_busy           (dbg_scsi_busy),
        .r3d_dma_reg_req     (r3d_dma_reg_req),
        .r3d_dma_reg_we      (r3d_dma_reg_we),
        .r3d_dma_reg_addr    (r3d_dma_reg_addr),
        .r3d_dma_reg_be      (r3d_dma_reg_be),
        .r3d_dma_reg_wdata   (r3d_dma_reg_wdata),
        .r3d_stat_rdata      (r3d_stat_rdata),
        .r3d_dma_reg_rdata   (r3d_dma_reg_rdata),
        .pci_addr_we         (pci_addr_we),
        .pci_addr_wdata      (pci_addr_wdata),
        .pci_data_req        (pci_data_req),
        .pci_data_we         (pci_data_we),
        .pci_data_be         (pci_data_be),
        .pci_data_wdata      (pci_data_wdata),
        .pci_data_ack        (pci_data_ack),
        .pci_data_rdata      (pci_data_rdata),
        .pci_dir_we          (pci_dir_we),
        .pci_dir_addr        (pci_dir_addr),
        .pci_dir_wdata       (pci_dir_wdata),
        .r3d_cmd             (r3d_cmd),
        .r3d_bar0            (r3d_bar0),
        .scsi_cmd            (scsi_cmd),
        .scsi_bar0           (scsi_bar0),
        .scsi_bar1           (scsi_bar1),
        .block_culling       (block_culling),
        .sun_clamp_en        (sun_clamp_en),
        .upd_mem_cfg         (upd_mem_cfg),
        .io_reg_req          (io_reg_req),
        .io_reg_we           (io_reg_we),
        .io_reg_addr         (io_reg_addr),
        .io_reg_wdata        (io_reg_wdata),
        .io_reg_rdata        (io_reg_rdata),
        .in_sys_b0           (in_sys_b0),
        .in_sys_b1           (in_sys_b1),
        .in_p1               (in_p1),
        .in_p2               (in_p2),
        .in_dsw              (in_dsw),
        .in_adc              (in_adc),
        .out_port_e          (out_port_e),
        .out_port_f          (out_port_f),
        .eep_host_en         (eep_host_en),
        .eep_host_we         (eep_host_we),
        .eep_host_addr       (eep_host_addr),
        .eep_host_wdata      (eep_host_wdata),
        .eep_host_rdata      (eep_host_rdata),
        .rtc_tick_1hz        (rtc_tick_1hz),
        .rtc_reg_we          (rtc_reg_we),
        .rtc_reg_addr        (rtc_reg_addr),
        .rtc_reg_wdata       (rtc_reg_wdata),
        .rtc_reg_rdata       (rtc_reg_rdata),
        .rtc_word_rdata      (rtc_word_rdata),
        .usart_reg_req       (usart_reg_req),
        .usart_reg_we        (usart_reg_we),
        .usart_reg_addr      (usart_reg_addr),
        .usart_reg_wdata     (usart_reg_wdata),
        .usart_reg_rdata     (usart_reg_rdata),
        .midi_tx_valid       (midi_tx_valid),
        .midi_tx_data        (midi_tx_data),
        .midi_tx_ready       (midi_tx_ready),
        .midi_rx_valid       (midi_rx_valid),
        .midi_rx_data        (midi_rx_data),
        .sys_reg_req         (sys_reg_req),
        .sys_reg_we          (sys_reg_we),
        .sys_reg_addr        (sys_reg_addr),
        .sys_reg_wdata       (sys_reg_wdata),
        .sys_reg_rdata       (sys_reg_rdata),
        .crom_bank           (crom_bank),
        .ppc_int_n           (ppc_int_n),
        .dbg_led             (dbg_led),
        .sec_reg_req         (sec_reg_req),
        .sec_reg_we          (sec_reg_we),
        .sec_reg_addr        (sec_reg_addr),
        .sec_reg_be          (sec_reg_be),
        .sec_reg_wdata       (sec_reg_wdata),
        .sec_reg_ack         (sec_reg_ack),
        .sec_reg_rdata       (sec_reg_rdata),
        .sec_mem_req         (sec_mem_req),
        .sec_mem_addr        (sec_mem_addr),
        .sec_mem_ack         (sec_mem_ack),
        .sec_mem_rdata       (sec_mem_rdata)
    );

    // Track VBlank entry rising edge inside Tilegen (start of raster_line 409, one scanline
    // after active line 383, so pp_line == 383 flips ping_pong at line 383 before VBlank).
    logic tg_vbl_prev, tg_vbl_pulse;
    wire  tg_vbl_now = tg_vblank;
    assign tg_vbl_pulse = tg_vbl_now && !tg_vbl_prev;

    always_ff @(posedge clk) begin
        if (rst) tg_vbl_prev <= 1'b1;
        else     tg_vbl_prev <= tg_vbl_now;
    end

    // -------------------------------------------------------------------------
    // Real3D Host coordinator
    // -------------------------------------------------------------------------
    m3_r3d_host u_r3d_host (
        .clk                 (clk),
        .rst                 (rst),
        .step15              (step15_plus),
        .stat_addr           (r3d_stat_addr),
        .stat_rdata          (r3d_stat_rdata),
        .cmd_flush_pulse     (r3d_cmd_flush),
        .tex_port_we         (r3d_tex_port_we),
        .tex_port_wdata      (r3d_tex_port_wdata),
        .tex_port_full       (r3d_tex_port_full),
        .tex_fifo_req        (r3d_tex_fifo_req),
        .tex_fifo_wdata      (r3d_tex_fifo_wdata),
        .tex_fifo_ack        (r3d_tex_fifo_ack),
        .cfg_we              (r3d_cfg_we),
        .cfg_addr            (r3d_cfg_addr),
        .cfg_wdata           (r3d_cfg_wdata),
        .upd_bus_req         (r3d_bus_req),
        .upd_bus_we          (r3d_bus_we),
        .upd_bus_region      (r3d_bus_region),
        .upd_bus_addr        (r3d_bus_addr),
        .upd_bus_be          (r3d_bus_be),
        .upd_bus_wdata       (r3d_bus_wdata),
        .upd_bus_ack         (r3d_bus_ack),
        .upd_bus_rdata       (r3d_bus_rdata),
        .fifo_mem_req        (host_fifo_req),
        .fifo_mem_we         (host_fifo_we),
        .fifo_mem_region     (host_fifo_region),
        .fifo_mem_addr       (host_fifo_addr),
        .fifo_mem_be         (host_fifo_be),
        .fifo_mem_wdata      (host_fifo_wdata),
        .fifo_mem_ack        (host_fifo_ack),
        .fifo_mem_rdata      (host_fifo_rdata),
        .tg_ping_pong_flip   (tg_ping_pong_flip),
        .tg_draw_frame_pulse (tg_draw_frame_pulse),
        .tg_vbl              (tg_vbl_pulse),
        .block_culling       (block_culling),
        .txup_start          (txup_start),
        .txup_vrom_addr      (txup_vrom_addr),
        .txup_src_fifo       (txup_src_fifo),
        .txup_direct_en      (txup_direct_en),
        .txup_direct_hdr     (txup_direct_hdr),
        .txup_busy           (txup_busy),
        .txup_done           (txup_done),
        .r3d_frame_start     (r3d_frame_start),
        .r3d_block_culling   (r3d_block_culling),
        .tg_live_order, .fb_frame_order, .fb_pending,
        .r3d_frame_busy      (r3d_frame_busy),
        .los_val             (los_val),
        .cfg_pp_size         (cfg_pp_size),
        .cfg_flags           (cfg_flags),
        .cfg_pp_upd_size     (cfg_pp_upd_size)
    );

    // -------------------------------------------------------------------------
    // System Bus Fabric
    // -------------------------------------------------------------------------
    m3_bus u_bus (
        .clk                (clk),
        .rst                (rst),
        .step20             (step20_plus),
        .d_req              (ppc_d_req),
        .d_fill             (ppc_d_fill),
        .d_we               (ppc_d_we),
        .d_addr             (ppc_d_addr),
        .d_be               (ppc_d_be),
        .d_wdata            (ppc_d_wdata),
        .d_ack              (ppc_d_ack),
        .d_rdata            (ppc_d_rdata),
        .i_req              (ppc_i_req),
        .i_fill             (ppc_i_fill),
        .i_addr             (ppc_i_addr),
        .i_ack              (ppc_i_ack),
        .i_pair_ack         (ppc_i_pair_ack),
        .i_pair_data        (ppc_i_pair_data),
        .i_rdata            (ppc_i_rdata),
        .scsi_dma_req       (scsi_dma_req),
        .scsi_dma_we        (scsi_dma_we),
        .scsi_dma_addr      (scsi_dma_addr),
        .scsi_dma_be        (scsi_dma_be),
        .scsi_dma_wdata     (scsi_dma_wdata),
        .scsi_dma_ack       (scsi_dma_ack),
        .scsi_dma_rdata     (scsi_dma_rdata),
        .crom_bank          (crom_bank),
        .sys_mem_req        (sys_mem_req),
        .sys_mem_we         (sys_mem_we),
        .sys_mem_region     (sys_mem_region),
        .sys_mem_addr       (sys_mem_addr),
        .sys_mem_be         (sys_mem_be),
        .sys_mem_wdata      (sys_mem_wdata),
        .sys_mem_ack        (sys_mem_ack),
        .sys_mem_line       (sys_mem_line),
        .r3d_bus_req        (r3d_bus_req),
        .r3d_bus_we         (r3d_bus_we),
        .r3d_bus_region     (r3d_bus_region),
        .r3d_bus_addr       (r3d_bus_addr),
        .r3d_bus_be         (r3d_bus_be),
        .r3d_bus_wdata      (r3d_bus_wdata),
        .r3d_bus_ack        (r3d_bus_ack),
        .r3d_bus_rdata      (r3d_bus_rdata),
        .r3d_stat_addr      (r3d_stat_addr),
        .r3d_stat_rdata     (r3d_stat_rdata),
        .r3d_cmd_flush      (r3d_cmd_flush),
        .r3d_tex_port_we    (r3d_tex_port_we),
        .r3d_tex_port_wdata (r3d_tex_port_wdata),
        .r3d_tex_port_full  (r3d_tex_port_full),
        .r3d_tex_fifo_req   (r3d_tex_fifo_req),
        .r3d_tex_fifo_wdata (r3d_tex_fifo_wdata),
        .r3d_tex_fifo_ack   (r3d_tex_fifo_ack),
        .r3d_cfg_we         (r3d_cfg_we),
        .r3d_cfg_addr       (r3d_cfg_addr),
        .r3d_cfg_wdata      (r3d_cfg_wdata),
        .tg_vram_bus_req    (tg_vram_bus_req),
        .tg_vram_bus_we     (tg_vram_bus_we),
        .tg_vram_bus_addr   (tg_vram_bus_addr),
        .tg_vram_bus_be     (tg_vram_bus_be),
        .tg_vram_bus_wdata  (tg_vram_bus_wdata),
        .tg_vram_bus_ack    (tg_vram_bus_ack),
        .tg_vram_bus_rdata  (tg_vram_bus_rdata),
        .tg_pal_bus_req     (tg_pal_bus_req),
        .tg_pal_bus_we      (tg_pal_bus_we),
        .tg_pal_bus_addr    (tg_pal_bus_addr),
        .tg_pal_bus_be      (tg_pal_bus_be),
        .tg_pal_bus_wdata   (tg_pal_bus_wdata),
        .tg_pal_bus_ack     (tg_pal_bus_ack),
        .tg_pal_bus_rdata   (tg_pal_bus_rdata),
        .tg_reg_req         (tg_reg_req),
        .tg_reg_we          (tg_reg_we),
        .tg_reg_addr        (tg_reg_addr),
        .tg_reg_wdata       (tg_reg_wdata),
        .tg_reg_rdata       (tg_reg_rdata),
        .scsi_reg_req       (scsi_reg_req),
        .scsi_reg_we        (scsi_reg_we),
        .scsi_reg_addr      (scsi_reg_addr),
        .scsi_reg_wdata     (scsi_reg_wdata),
        .scsi_reg_rdata     (scsi_reg_rdata),
        .r3d_dma_reg_req    (r3d_dma_reg_req),
        .r3d_dma_reg_we     (r3d_dma_reg_we),
        .r3d_dma_reg_addr   (r3d_dma_reg_addr),
        .r3d_dma_reg_be     (r3d_dma_reg_be),
        .r3d_dma_reg_wdata  (r3d_dma_reg_wdata),
        .r3d_dma_reg_rdata  (r3d_dma_reg_rdata),
        .pci_addr_we        (pci_addr_we),
        .pci_addr_wdata     (pci_addr_wdata),
        .pci_data_req       (pci_data_req),
        .pci_data_we        (pci_data_we),
        .pci_data_be        (pci_data_be),
        .pci_data_wdata     (pci_data_wdata),
        .pci_data_ack       (pci_data_ack),
        .pci_data_rdata     (pci_data_rdata),
        .pci_dir_we         (pci_dir_we),
        .pci_dir_addr       (pci_dir_addr),
        .pci_dir_wdata      (pci_dir_wdata),
        .io_reg_req         (io_reg_req),
        .io_reg_we          (io_reg_we),
        .io_reg_addr        (io_reg_addr),
        .io_reg_wdata       (io_reg_wdata),
        .io_reg_rdata       (io_reg_rdata),
        .rtc_reg_we         (rtc_reg_we),
        .rtc_reg_addr       (rtc_reg_addr),
        .rtc_reg_wdata      (rtc_reg_wdata),
        .rtc_word_rdata     (rtc_word_rdata),
        .usart_reg_req      (usart_reg_req),
        .usart_reg_we       (usart_reg_we),
        .usart_reg_addr     (usart_reg_addr),
        .usart_reg_wdata    (usart_reg_wdata),
        .usart_reg_rdata    (usart_reg_rdata),
        .sys_reg_req        (sys_reg_req),
        .sys_reg_we         (sys_reg_we),
        .sys_reg_addr       (sys_reg_addr),
        .sys_reg_wdata      (sys_reg_wdata),
        .sys_reg_rdata      (sys_reg_rdata),
        .sec_reg_req        (sec_reg_req),
        .sec_reg_we         (sec_reg_we),
        .sec_reg_addr       (sec_reg_addr),
        .sec_reg_be         (sec_reg_be),
        .sec_reg_wdata      (sec_reg_wdata),
        .sec_reg_ack        (sec_reg_ack),
        .sec_reg_rdata      (sec_reg_rdata),
        .sec_mem_req        (sec_mem_req),
        .sec_mem_addr       (sec_mem_addr),
        .sec_mem_ack        (sec_mem_ack),
        .sec_mem_rdata      (sec_mem_rdata)
    );

    // -------------------------------------------------------------------------
    // Arbiters: r3d_mem (3 clients: 1=host_fifo, 2=geom, 3=txup), tg_vram (2 clients), tg_pal (2 clients)
    // -------------------------------------------------------------------------
    logic       rm_busy;
    logic [1:0] rm_owner; // 1=host_fifo, 2=geom, 3=txup
    logic [1:0] rm_rr;

    // Each master holds its entire payload until acknowledgement.
    // Grant on the first cycle, lock the winner across a stall, and
    // rotate from the last successful transfer, even on a cache hit.
    logic [1:0] rm_sel;
    wire [3:0] rm_requests = {txup_vrom_req, geom_mem_req, host_fifo_req, 1'b0};
    always_comb begin
        rm_sel = rm_owner;
        if (!rm_busy) begin
            for (int k = 3; k >= 0; k--) begin
                if (rm_requests[rm_rr + 2'(k)]) rm_sel = rm_rr + 2'(k);
            end
        end
    end
    assign r3d_mem_req   = !rst && (|rm_requests);
    assign r3d_mem_we    = r3d_mem_req && (rm_sel == 2'd1) && host_fifo_we;
    assign r3d_mem_be    = (rm_sel == 2'd1) ? host_fifo_be : 4'hF;
    assign r3d_mem_wdata = host_fifo_wdata;
    always_comb begin
        case (rm_sel)
            2'd1: begin
                r3d_mem_region = host_fifo_region;
                r3d_mem_addr   = {1'b0, host_fifo_addr};
            end
            2'd2: begin
                r3d_mem_region = {1'b0, geom_mem_region};
                r3d_mem_addr   = geom_mem_addr;
            end
            default: begin
                r3d_mem_region = txup_src_fifo ? 3'd4 :
                                 (txup_direct_en && txup_vrom_addr_o < 24'h10_0000) ? 3'd2 :
                                 3'd3;
                r3d_mem_addr   = (txup_direct_en && txup_vrom_addr_o < 24'h10_0000) ?
                                 {4'd0, txup_vrom_addr_o[19:0]} : txup_vrom_addr_o;
            end
        endcase
    end
    assign host_fifo_ack   = r3d_mem_req && rm_sel == 2'd1 && r3d_mem_ack;
    assign geom_mem_ack    = r3d_mem_req && rm_sel == 2'd2 && r3d_mem_ack;
    assign txup_vrom_ack   = r3d_mem_req && rm_sel == 2'd3 && r3d_mem_ack;
    assign host_fifo_rdata = r3d_mem_rdata;
    assign geom_mem_rdata  = r3d_mem_rdata[31:0];
    assign txup_vrom_rdata = r3d_mem_rdata[31:0];

    always_ff @(posedge clk) begin
        if (rst) begin
            rm_busy  <= 1'b0;
            rm_owner <= 2'd1;
            rm_rr    <= 2'd1;
        end else if (r3d_mem_req) begin
            rm_busy  <= !r3d_mem_ack;
            rm_owner <= rm_sel;
            if (r3d_mem_ack) rm_rr <= rm_sel + 2'd1;
        end
    end

    // Both clients hold each request through acknowledgement. Grant
    // directly on the first cycle, lock the winner while stalled, and
    // allow a new grant immediately after either client completes.
    logic tv_busy, tv_owner, tv_rr;
    // A pending pattern write must yield before arbitration. A transfer
    // which already owns the bus completes normally, even if a scan
    // started while it was waiting for its acknowledgement.
    wire wait_for_scan;
    wire tv_render = tg_vram_rd_req && !tg_snapshot_req;
    wire tv_bus = tv_busy ? tv_owner :
                  tg_vram_bus_req && !wait_for_scan && (!tv_render || tv_rr);
    assign tg_vram_scan = !tv_bus;
    assign tg_vram_req       = !rst && (tv_bus ? tg_vram_bus_req : tv_render);
    assign tg_vram_we        = tv_bus && tg_vram_bus_we;
    assign tg_vram_addr      = tv_bus ? tg_vram_bus_addr : tg_vram_rd_addr;
    assign tg_vram_be        = tv_bus ? tg_vram_bus_be : 4'hF;
    assign tg_vram_wdata     = tg_vram_bus_wdata;
    assign tg_vram_rd_ack    = tg_vram_req && !tv_bus && tg_vram_ack;
    assign tg_vram_bus_ack   = tg_vram_req &&  tv_bus && tg_vram_ack;
    assign tg_vram_rd_rdata  = tg_vram_rdata;
    assign tg_vram_bus_rdata = tg_vram_rdata;

    always_ff @(posedge clk) begin
        if (rst) begin
            tv_busy  <= 1'b0;
            tv_owner <= 1'b0;
            tv_rr    <= 1'b0;
        end else if (tg_vram_req) begin
            tv_busy  <= !tg_vram_ack;
            tv_owner <= tv_bus;
            tv_rr    <= !tv_bus;
        end
    end

    // Tilegen Palette: either on-chip 32Kx16 M20K shadow (0 DDR reads for
    // scanline rendering) or external shared arbiter (when ONCHIP_TG_PAL=0).
    generate
        if (ONCHIP_TG_PAL) begin : g_onchip_pal
            logic [7:0] pal_lo_q, pal_hi_q;
            logic       pal_rd_ack_r;
            wire        pal_wr_fire   = tg_pal_bus_req && tg_pal_bus_we && tg_pal_ack;
            wire        pal_rd_en     = tg_pal_rd_req;
            wire        pal_ram_we_lo = tg_pal_snoop_we ? tg_pal_snoop_be[0] : (pal_wr_fire && tg_pal_bus_be[0]);
            wire        pal_ram_we_hi = tg_pal_snoop_we ? tg_pal_snoop_be[1] : (pal_wr_fire && tg_pal_bus_be[1]);
            wire [14:0] pal_ram_waddr = tg_pal_snoop_we ? tg_pal_snoop_addr  : tg_pal_bus_addr;
            wire [15:0] pal_ram_wdata = tg_pal_snoop_we ? tg_pal_snoop_wdata : tg_pal_bus_wdata[15:0];

            m3_sdpram #(.WIDTH(8), .DEPTH(32768)) u_tg_pal_lo (
                .clk   (clk),
                .we    (pal_ram_we_lo),
                .waddr (pal_ram_waddr),
                .wdata (pal_ram_wdata[7:0]),
                .re    (pal_rd_en),
                .raddr (tg_pal_rd_addr),
                .rdata (pal_lo_q)
            );
            m3_sdpram #(.WIDTH(8), .DEPTH(32768)) u_tg_pal_hi (
                .clk   (clk),
                .we    (pal_ram_we_hi),
                .waddr (pal_ram_waddr),
                .wdata (pal_ram_wdata[15:8]),
                .re    (pal_rd_en),
                .raddr (tg_pal_rd_addr),
                .rdata (pal_hi_q)
            );

            always_ff @(posedge clk) begin
                if (rst) pal_rd_ack_r <= 1'b0;
                else     pal_rd_ack_r <= pal_rd_en;
            end

            assign tg_pal_rd_ack    = pal_rd_ack_r;
            assign tg_pal_rd_rdata  = {pal_hi_q, pal_lo_q};
            assign tg_pal_req       = tg_pal_bus_req;
            assign tg_pal_we        = tg_pal_bus_we;
            assign tg_pal_addr      = tg_pal_bus_addr;
            assign tg_pal_be        = tg_pal_bus_be;
            assign tg_pal_wdata     = tg_pal_bus_wdata;
            assign tg_pal_bus_ack   = tg_pal_ack;
            assign tg_pal_bus_rdata = tg_pal_rdata;
        end else begin : g_ext_pal
            logic tp_busy, tp_owner, tp_rr;
            assign tg_pal_rd_ack    = tp_busy && !tp_owner && tg_pal_ack;
            assign tg_pal_bus_ack   = tp_busy &&  tp_owner && tg_pal_ack;
            assign tg_pal_rd_rdata  = tg_pal_rdata[15:0];
            assign tg_pal_bus_rdata = tg_pal_rdata;

            always_ff @(posedge clk) begin
                if (rst) begin
                    tp_busy      <= 1'b0;
                    tp_owner     <= 1'b0;
                    tp_rr        <= 1'b0;
                    tg_pal_req   <= 1'b0;
                    tg_pal_we    <= 1'b0;
                    tg_pal_addr  <= 15'd0;
                    tg_pal_be    <= 4'd0;
                    tg_pal_wdata <= 32'd0;
                end else if (tp_busy) begin
                    if (tg_pal_ack) begin
                        tp_busy    <= 1'b0;
                        tg_pal_req <= 1'b0;
                        tg_pal_we  <= 1'b0;
                    end
                end else if (tg_pal_rd_req || tg_pal_bus_req) begin
                    logic pick_bus;
                    pick_bus = tg_pal_bus_req && (!tg_pal_rd_req || tp_rr);
                    tp_busy  <= 1'b1;
                    tp_owner <= pick_bus;
                    tp_rr    <= ~pick_bus;
                    tg_pal_req   <= 1'b1;
                    tg_pal_we    <= pick_bus ? tg_pal_bus_we    : 1'b0;
                    tg_pal_addr  <= pick_bus ? tg_pal_bus_addr  : tg_pal_rd_addr;
                    tg_pal_be    <= pick_bus ? tg_pal_bus_be    : 4'hF;
                    tg_pal_wdata <= pick_bus ? tg_pal_bus_wdata : 32'd0;
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Render row N+1 while the compositor scans row N. Each engine has
    // exclusive use of its page until both have finished, including the
    // registered compositor drain. Hold early line_done pulses until consumed.
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        VID_IDLE       = 2'd0,
        VID_WAIT_TG    = 2'd1,
        VID_SCAN_ROW   = 2'd2,
        VID_FLUSH_PIPE = 2'd3
    } vid_state_t;

    vid_state_t  vid_state;
    logic        tg_in_active_prev;
    logic        vid_frame_pend;
    logic        row_ready;
    logic [17:0] row_base;
    logic        comp_re_d1, comp_re_d2;
    logic [8:0]  comp_x_d1, comp_x_d2;
    logic [8:0]  scan_y_d1, scan_y_d2;

    // Feed the first 3D row while drawing Tilegen row zero. Thereafter
    // input row N+1 produces compositor row N. Column 496 and row 384
    // flush the right and bottom edges without accessing external memory.
    logic prime_row;
    assign raw_y = prime_row ? 9'd0 : scan_y + 9'd1;
    assign raw_valid = vid_state == VID_SCAN_ROW &&
                       (fb_scan_ack || scan_x == 9'd496 || raw_y == 9'd384);
    // The guest raster owns IRQ and draw timing. An external display
    // can scan completed buffers independently, always between frames.
    wire frame_trig = EXTERNAL_SCANOUT ? scanout_tick :
                      (tg_in_active && !tg_in_active_prev);

    assign vid_de         = comp_re_d2;
    assign vid_x          = comp_x_d2;
    assign vid_y          = scan_y_d2;
    assign vid_rgb        = comp_rgb;
    assign vid_hsync      = (vid_state == VID_WAIT_TG) && (row_ready || tg_line_done);
    assign vid_vsync      = (vid_state == VID_IDLE);
    assign vid_frame_done = comp_re_d2 && (comp_x_d2 == 9'd495) && (scan_y_d2 == 9'd383);
    // Sample a single guest raster. A request close to blank waits
    // through the register and name table writes in vertical blank.
    m3_scan_request u_scan_request (
        .clk, .rst, .independent(EXTERNAL_SCANOUT), .frame_trig,
        .scan_start(fb_scan_sof), .pending(vid_frame_pend)
    );
    wire wait_for_draw;
    m3_tile_update u_tile_update (
        .clk, .rst, .active(tg_in_active), .blank_start(tg_vbl_pulse),
        .draw(tg_draw_frame_pulse),
        .write_req(tg_vram_bus_req && tg_vram_bus_we),
        .scan_start(EXTERNAL_SCANOUT && fb_scan_sof), .scan_done(vid_frame_done),
        .scan_pending(EXTERNAL_SCANOUT && (vid_frame_pend || frame_trig)),
        .addr(tg_vram_bus_addr), .wait_for_draw, .wait_for_scan
    );
    wire capture_window = !EXTERNAL_SCANOUT ||
                          (tg_in_active && tg_active_y < 9'd376 && !wait_for_draw);
    assign fb_scan_sof = vid_state == VID_IDLE && (vid_frame_pend || frame_trig) &&
                         !tg_line_busy && capture_window;
    always_ff @(posedge clk) begin
        if (rst || !EXTERNAL_SCANOUT) tg_snapshot_req <= 1'b0;
        else if (fb_scan_sof)         tg_snapshot_req <= 1'b1;
        else if (tg_snapshot_ack)     tg_snapshot_req <= 1'b0;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            vid_state         <= VID_IDLE;
            tg_in_active_prev <= 1'b0;
            row_ready         <= 1'b0;
            prime_row         <= 1'b0;
            tg_line_start     <= 1'b0;
            tg_line_y         <= 9'd0;
            scan_x            <= 9'd0;
            scan_y            <= 9'd0;
            row_base          <= 18'd0;
            fb_scan_req       <= 1'b0;
            fb_scan_addr      <= 18'd0;

            comp_x            <= 9'd0;

            comp_re_d1        <= 1'b0;
            comp_re_d2        <= 1'b0;
            comp_x_d1         <= 9'd0;
            comp_x_d2         <= 9'd0;
            scan_y_d1         <= 9'd0;
            scan_y_d2         <= 9'd0;
        end else begin
            tg_line_start     <= 1'b0;

            tg_in_active_prev <= tg_in_active;

            if (tg_line_done) row_ready <= 1'b1;

            // 2-cycle pipeline matching m3_tilegen M20K + compositor latency
            if (comp_re) comp_x <= comp_x == 9'd495 ? 9'd0 : comp_x + 9'd1;
            comp_re_d1 <= comp_re;
            comp_re_d2 <= comp_re_d1;
            comp_x_d1  <= comp_x;
            comp_x_d2  <= comp_x_d1;
            scan_y_d1  <= scan_y;
            scan_y_d2  <= scan_y_d1;

            unique case (vid_state)
                VID_IDLE: begin
                    fb_scan_req <= 1'b0;
                    if (fb_scan_sof) begin
                        scan_y         <= 9'd0;
                        // OpenGL bottom-up, so the first row starts at 383 * 496.
                        prime_row     <= 1'b1;
                        scan_x        <= 9'd0;
                        fb_scan_req   <= 1'b1;
                        fb_scan_addr  <= 18'd189968;
                        row_base       <= 18'd189968; // 383 * 496
                        tg_line_start  <= 1'b1;
                        tg_line_y      <= 9'd0;
                        vid_state      <= VID_SCAN_ROW;
                    end
                end

                VID_WAIT_TG: begin
                    if (row_ready || tg_line_done) begin
                        row_ready <= 1'b0;
                        if (scan_y != 9'd383) begin
                            tg_line_start <= 1'b1;
                            tg_line_y     <= scan_y + 9'd1;
                        end
                        scan_x       <= 9'd0;
                        fb_scan_req  <= scan_y != 9'd383;
                        fb_scan_addr <= row_base;
                        vid_state    <= VID_SCAN_ROW;
                    end
                end

                VID_SCAN_ROW: begin
                    if (raw_valid) begin
                        if (scan_x == 9'd496) begin
                            if (prime_row) begin
                                prime_row <= 1'b0;
                                row_base  <= row_base - 18'd496;
                                vid_state <= VID_WAIT_TG;
                            end else begin
                                vid_state <= VID_FLUSH_PIPE;
                            end
                        end else begin
                            scan_x <= scan_x + 9'd1;
                            if (scan_x == 9'd495) fb_scan_req <= 1'b0;
                            else fb_scan_addr <= row_base + {9'd0, scan_x + 9'd1};
                        end
                    end
                end

                VID_FLUSH_PIPE: begin
                    // The resolver and the compositor both have latency.
                    if (comp_re_d2 && comp_x_d2 == 9'd495) begin
                        if (scan_y == 9'd383) begin
                            vid_state <= VID_IDLE;
                        end else begin
                            scan_y        <= scan_y + 9'd1;
                            if (scan_y != 9'd382) row_base <= row_base - 18'd496;
                            vid_state     <= VID_WAIT_TG;
                        end
                    end
                end

                default: vid_state <= VID_IDLE;
            endcase
        end
    end

endmodule

// A pattern upload can delay a pending scan into the next display
// interval. Count both requests, even if a new one arrives on the
// clock we start the first scan. Coalesce further requests. Each
// scan chooses a surface at the time of service, never in advance.
module m3_scan_request (
    input  logic clk, rst,
    input  logic independent, frame_trig, scan_start,
    output logic pending
);
    logic extra;
    always_ff @(posedge clk) begin
        if (rst) begin
            pending <= 1'b0;
            extra   <= 1'b0;
        end else if (scan_start) begin
            pending <= independent && (extra || (pending && frame_trig));
            extra   <= extra && frame_trig;
        end else if (frame_trig) begin
            pending <= 1'b1;
            extra   <= independent && pending;
        end
    end
endmodule

// The scan copies the map, but the pattern data stays live. Do not start
// another scan partway through an active-field pattern upload. The next
// draw can publish a consistent image. Allow a missing draw to defer at
// most the rest of this field and the next. Map and palette writes and
// tile-only software that never requests a draw do not arm the wait.
module m3_tile_update (
    input  logic clk, rst,
    input  logic active, blank_start, draw,
    input  logic write_req,
    input  logic [17:0] addr,
    input  logic scan_start, scan_done, scan_pending,
    output logic wait_for_draw, wait_for_scan
);
    logic drew, held;
    wire pattern_write = write_req && addr < 18'h3D800;
    wire uploading = active && drew && pattern_write;
    // Finish an older scan with its original pattern data. Once a new
    // transfer is pending, the first upload wins over another scan.
    logic scanning;
    always_ff @(posedge clk) begin
        if (rst || scan_done) scanning <= 1'b0;
        else if (scan_start) scanning <= 1'b1;
    end
    // A guest may draw during every blank and then upload throughout
    // every active interval. After two blanks with the same pending
    // scan, give it the next window, including the first store edge.
    logic [1:0] blanks;
    always_ff @(posedge clk) begin
        if (rst || scan_start || !scan_pending) blanks <= 2'b00;
        else if (blank_start) blanks <= {blanks[0], 1'b1};
    end
    wire overdue = blanks[1];
    wire changing = held || uploading;
    // A scan can stall across several blanks. Once it defers a
    // pattern store, keep the store out of arbitration for the
    // rest of that scan even if the upload window reopens.
    logic deferred;
    wire protect = (scanning || (overdue && active)) && (held || (active && drew));
    assign wait_for_scan = pattern_write && (deferred || protect);
    always_ff @(posedge clk) begin
        deferred <= !rst && !scan_done && (scanning || scan_start) && wait_for_scan;
    end
    assign wait_for_draw = changing && !overdue;
    always_ff @(posedge clk) begin
        if (rst || draw) begin
            drew <= !rst;
            held <= 1'b0;
        end else if (blank_start) begin
            held <= drew && changing;
            drew <= 1'b0;
        end else if (uploading) begin
            held <= 1'b1;
        end
    end
endmodule

// Tilegen and the PowerPC timers both measure elapsed time. The beam
// stays in the machine domain even when the CPU stalls or sleeps.
module m3_timing #(
    parameter int CYCLES_PER_LINE = 4100,
    parameter int CYCLES_PER_SEC  = 100_000_000
) (
    input  logic clk, rst,
    output logic line_tick,
    input  logic ppc_clk, ppc_rst,
    output logic tb_tick
);
    localparam int LINE_BITS = CYCLES_PER_LINE > 1 ? $clog2(CYCLES_PER_LINE) : 1;
    logic [LINE_BITS-1:0] line_div;
    always_ff @(posedge clk) begin
        if (rst) begin
            line_div  <= '0;
            line_tick <= 1'b0;
        end else begin
            line_tick <= line_div == LINE_BITS'(CYCLES_PER_LINE - 1);
            line_div  <= line_div == LINE_BITS'(CYCLES_PER_LINE - 1) ? '0 : line_div + 1'd1;
        end
    end

    m3_ppc_timebase #(.CYCLES_PER_SEC(CYCLES_PER_SEC)) u_timebase (
        .clk(ppc_clk), .rst(ppc_rst), .tb_tick
    );
endmodule

module m3_ppc_timebase #(
    parameter int CYCLES_PER_SEC = 100_000_000
) (
    input  logic clk, rst,
    output logic tb_tick
);
    // The guest timebase and DEC run at one quarter of the 66 MHz
    // bus in both steppings. The FPGA CPU clock is 3/2 of the machine
    // clock, so the tick ratio is 11,000,000 / CYCLES_PER_SEC (11/100
    // on DE25). Reduce the fraction at elaboration for whole-MHz clocks.
    // Keep fractional time across scanlines, stalls, and power saving.
    localparam int TB_UNIT = (CYCLES_PER_SEC % 1_000_000 == 0) ? 1_000_000 : 1;
    localparam int TB_STEP = 11_000_000 / TB_UNIT;
    localparam int TB_MOD  = CYCLES_PER_SEC / TB_UNIT;
    localparam int TB_BITS = $clog2(TB_MOD);
    logic [TB_BITS-1:0] tb_phase;
    wire [TB_BITS:0] tb_sum = {1'b0, tb_phase} + (TB_BITS+1)'(TB_STEP);
    always_ff @(posedge clk) begin
        if (rst) begin
            tb_phase <= '0;
            tb_tick  <= 1'b0;
        end else if (tb_sum >= (TB_BITS+1)'(TB_MOD)) begin
            tb_phase <= TB_BITS'(tb_sum - (TB_BITS+1)'(TB_MOD));
            tb_tick  <= 1'b1;
        end else begin
            tb_phase <= TB_BITS'(tb_sum);
            tb_tick  <= 1'b0;
        end
    end
endmodule
