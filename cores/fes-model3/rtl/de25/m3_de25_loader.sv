// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room DE25-Nano Avalon-MM host loader, RAM clearer, input/EEPROM & telemetry bridge.
//
// 29-bit word-aligned byte address map (host_address[28:0], 32-bit words):
//   host_address[28] == 0: 256 MiB LPDDR4 Bank B memory aperture
//                          (R/W when !running && !clear_active; R/O when running)
//   host_address[28] == 1: Control/status/telemetry register page
//     0x00 (R)  : ID           = 32'h4D334C31 ("M3L1")
//     0x04 (R)  : STATUS       = {24'd0, cap_dropped_any, dbg_scsi_busy,
//                                 dbg_r3d_busy, ~dbg_ppc_int_n, checkstop, axi_fault,
//                                 running, memory_ready}
//     0x08 (W)  : CMD          = "RUN!" (0x52554E21), "STOP" (0x53544F50), "CLR!" (0x434C5221)
//     0x0C (R)  : CLEAR_STATUS = {24'h4D3343, 6'b0, clear_status} (0=idle,1=busy,2=done,3=fail)
//     0x10 (R)  : CAP_INFO     = {cap_frame_count[15:0], 13'd0, (cap_frame_count != 0), cap_last_slot[1:0]}
//     0x14 (R)  : CAP_SEQ      = cap_last_seq
//     0x18 (R)  : DBG_PC
//     0x1C (R)  : DBG_INST
//     0x20 (R)  : DBG_RETIRE_CNT
//     0x24 (R)  : DBG_PX_SHADED
//     0x28 (R)  : DBG_TRIS_OUT
//     0x2C (R)  : DBG_TC_HITS
//     0x30 (R)  : DBG_TC_MISSES
//     0x34 (RW) : INPUT_SYS_P1 = {in_dsw, in_p2, in_p1, in_sys_b0} (reset 0xFFFF_FFFF)
//     0x38 (RW) : INPUT_SYS_B1 = {24'd0, in_sys_b1} (reset 0x0000_00FF)
//     0x3C (R)  : OUT_PORTS    = {16'd0, out_port_f, out_port_e}
//     0x40 (RW) : EEP_CTRL     = W: pulse eep_host_en (we=[31], addr=[5:0]); R: last ctrl/data
//                                (operates when running == 1, outside guest reset)
//     0x44 (RW) : EEP_DATA     = [15:0] write data / captured readback data
//     0x48 (R)  : CAP_DROPPED  = cap_dropped
//     0x4C (R)  : DBG_LED      = {24'd0, dbg_led}
//     0x50 (R)  : DBG_SRR0
//     0x54 (R)  : DBG_SRR1
//     0x58 (R)  : DBG_DAR
//     0x5C (R)  : DBG_DSISR
//     0x60 (R)  : DBG_LR
//     0x64 (R)  : DBG_SND_PC
//     0x68 (R)  : DBG_SND_STAT   = {midi_rx_cnt[15:0], irq_cnt[7:0], active_slots[6:0], boot_valid}
//     0x6C (R)  : DBG_SND_AUDIO  = {peak_l[15:0], peak_r[15:0]}
//     0x70 (R)  : DBG_SND_SAMPLE = {audio_left[15:0], audio_right[15:0]}
//     0x74 (R)  : {new 3D scanouts, completed Real3D frames}, modulo 65536
//     0x78 (R)  : Last raster beacon frame (22 bits, independent of the guest)
//     0x7C (R)  : {Tilegen draw requests, VBlank entries}, modulo 65536
//     0x80..8C  : PPC instruction hits/misses, data hits/misses
//     0x90..98  : I/D bus request clocks, Real3D frame-busy clocks
//     0x9C (RW) : INPUT_ADC_LO = in_adc[31:0]  (ch3..ch0, reset 0x8080_8080)
//     0xA0 (RW) : INPUT_ADC_HI = in_adc[63:32] (ch7..ch4, reset 0x8080_8080)
//     0xA4 (R)  : DBG_SND_OVERRUNS = {16'd0, dbg_snd_overruns}
//     0xA8 (RW) : CFG              = {30'd0, step20, step15} (writable while !running, reset 0)
//     0xE0 (R)  : LSU_WAIT     = clocks stalled in EX for memory operations
//     0xE4 (R)  : FPU_WAIT     = clocks stalled in EX or ID waiting for FP
//     0xE8 (R)  : IF_WAIT      = unanswered fetch with decode free
//     0xEC (R)  : IF_LSU       = unanswered fetch during LSU_WAIT
//     0xF0 (R)  : IF_KILL      = refill demand responses discarded on redirect

module m3_de25_loader #(
    parameter int CLEAR_MAIN_BEATS = 262144,  // 8 MiB @ 32 B/beat (0x0000_0000..0x007F_FFFF)
    parameter int CLEAR_GFX_BEATS  = 1179648, // 36 MiB @ 32 B/beat (0x0140_0000..0x037F_FFFF)
    parameter int CLEAR_SND_BEATS  = 65536    // 2 MiB @ 32 B/beat (0x0600_0000..0x061F_FFFF)
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        memory_reset,
    input  logic        memory_ready,
    input  logic        guest_hold,
    input  logic        axi_fault,
    input  logic        axi_idle,

    // Avalon-MM slave (32-bit, byte-addressed)
    input  logic [28:0] host_address,
    input  logic [3:0]  host_byteenable,
    input  logic        host_read,
    input  logic        host_write,
    input  logic [31:0] host_writedata,
    output logic        host_waitrequest,
    output logic        host_readdatavalid,
    output logic [31:0] host_readdata,

    // Guest control & inputs
    output logic        running,
    output logic [7:0]  in_sys_b0,
    output logic [7:0]  in_sys_b1,
    output logic [7:0]  in_p1,
    output logic [7:0]  in_p2,
    output logic [7:0]  in_dsw,
    output logic [63:0] in_adc,
    output logic        cfg_step15,
    output logic        cfg_step20,
    input  logic [7:0]  out_port_e,
    input  logic [7:0]  out_port_f,

    // 93C46 EEPROM host preload/readback
    output logic        eep_host_en,
    output logic        eep_host_we,
    output logic [5:0]  eep_host_addr,
    output logic [15:0] eep_host_wdata,
    input  logic [15:0] eep_host_rdata,

    // Status & FVC1 capture telemetry
    input  logic [31:0] cap_frame_count,
    input  logic [1:0]  cap_last_slot,
    input  logic [31:0] cap_last_seq,
    input  logic [31:0] cap_dropped,
    input  logic        checkstop,
    input  logic        beacon_valid,
    input  logic [21:0] beacon_frame,
    input  logic [3:0]  dbg_ic_hit,
    input  logic [3:0]  dbg_ic_miss,
    input  logic [3:0]  dbg_dc_hit,
    input  logic [3:0]  dbg_dc_miss,
    input  logic        dbg_ibus,
    input  logic        dbg_dbus,
    input  logic [3:0]  dbg_lsu_stall,
    input  logic [3:0]  dbg_fpu_stall,
    input  logic [3:0]  dbg_if_wait,
    input  logic [3:0]  dbg_if_lsu,
    input  logic [3:0]  dbg_if_kill,
    input  logic        dbg_render_busy,
    input  logic        dbg_submit, fb_flush, fb_frame_start, fb_scan_ready,
    input  logic [1:0]  dbg_buffered,
    input  logic        dbg_draw,
    input  logic        dbg_vblank,
    input  logic [3:0]  dbg_retire,
    input  logic        fb_frame_done,
    input  logic        fb_scan_fresh,
    input  logic [31:0] dbg_pc,
    input  logic [31:0] dbg_inst,
    input  logic [31:0] dbg_tris_out,
    input  logic [31:0] dbg_px_shaded,
    input  logic [31:0] dbg_tc_hits,
    input  logic [31:0] dbg_tc_misses,
    input  logic        dbg_ppc_int_n,
    input  logic        dbg_r3d_busy,
    input  logic        dbg_scsi_busy,
    input  logic [7:0]  dbg_led,
    input  logic [31:0] dbg_srr0,
    input  logic [31:0] dbg_srr1,
    input  logic [31:0] dbg_dar,
    input  logic [31:0] dbg_dsisr,
    input  logic [31:0] dbg_lr,

    // Sound board telemetry
    input  logic        dbg_snd_boot_valid,
    input  logic [31:0] dbg_snd_pc,
    input  logic [15:0] dbg_snd_midi_rx_cnt,
    input  logic [7:0]  dbg_snd_irq_cnt,
    input  logic [6:0]  dbg_snd_active_slots,
    input  logic [15:0] dbg_snd_peak_l,
    input  logic [15:0] dbg_snd_peak_r,
    input  logic [15:0] dbg_snd_overruns,
    input  logic signed [15:0] dbg_snd_audio_l,
    input  logic signed [15:0] dbg_snd_audio_r,

    // To m3_bankb_axi ldr_* port
    output logic        ldr_req,
    output logic        ldr_we,
    output logic        ldr_clear_beat,
    output logic [27:2] ldr_addr,
    output logic [3:0]  ldr_be,
    output logic [31:0] ldr_wdata,
    input  logic        ldr_started,
    input  logic        ldr_ack,
    input  logic [31:0] ldr_rdata
);

    localparam logic [31:0] LOADER_ID = 32'h4D33_4C31; // "M3L1"
    localparam logic [31:0] CMD_RUN   = 32'h5255_4E21; // "RUN!"
    localparam logic [31:0] CMD_STOP  = 32'h5354_4F50; // "STOP"
    localparam logic [31:0] CMD_CLR   = 32'h434C_5221; // "CLR!"

    localparam logic [22:0] MAIN_BASE_BEAT = 23'h00_0000;
    localparam logic [22:0] GFX_BASE_BEAT  = 23'h0A_0000;
    localparam logic [22:0] SND_BASE_BEAT  = 23'h30_0000;

    typedef enum logic [1:0] {
        TR_IDLE     = 2'd0,
        TR_TRANSFER = 2'd1,
        TR_DRAIN    = 2'd2
    } transfer_t;

    typedef enum logic [1:0] {
        CLR_IDLE   = 2'd0,
        CLR_BUSY   = 2'd1,
        CLR_DONE   = 2'd2,
        CLR_FAILED = 2'd3
    } clear_t;

    transfer_t   transfer;
    clear_t      clear_status;
    logic [1:0]  clear_phase; // 0=main, 1=gfx, 2=snd
    logic [20:0] clear_idx;

    logic [31:0] retire_cnt;
    logic [31:0] eep_ctrl_reg;
    logic [15:0] eep_wdata_reg;
    logic [15:0] eep_rdata_reg;
    logic        eep_cap_pend;
    logic        cfg_step15_reg;
    logic        cfg_step20_reg;

    assign cfg_step15 = cfg_step15_reg;
    assign cfg_step20 = cfg_step20_reg;

    wire is_reg     = host_address[28];
    wire [7:0] roff = host_address[7:0];
    wire is_mem     = !host_address[28] && (host_address[1:0] == 2'b00);
    wire host_req   = host_read || host_write;

    wire clear_active   = (clear_status == CLR_BUSY);
    wire mem_allowed    = is_mem && (host_read || (host_write && !running));
    wire mem_blocked_wr = is_mem && host_write && running;

    wire cmd_write  = host_write && is_reg && (roff == 8'h08) && (host_byteenable == 4'hF);
    wire launch_cmd = cmd_write && (host_writedata == CMD_RUN);
    wire stop_cmd   = cmd_write && (host_writedata == CMD_STOP);
    wire clear_cmd  = cmd_write && (host_writedata == CMD_CLR);

    wire clear_last_main = (clear_phase == 2'd0) && (clear_idx == 21'(CLEAR_MAIN_BEATS - 1));
    wire clear_last_gfx  = (clear_phase == 2'd1) && (clear_idx == 21'(CLEAR_GFX_BEATS - 1));
    wire clear_last_snd  = (clear_phase == 2'd2) && (clear_idx == 21'(CLEAR_SND_BEATS - 1));
    wire [22:0] clear_beat_addr = (clear_phase == 2'd2) ? (SND_BASE_BEAT + {2'd0, clear_idx}) :
                                  (clear_phase == 2'd1) ? (GFX_BASE_BEAT + {2'd0, clear_idx}) :
                                                          (MAIN_BASE_BEAT + {2'd0, clear_idx});

    assign ldr_req        = !rst && !memory_reset && memory_ready && (transfer == TR_IDLE) &&
                            (clear_active ? !axi_fault : mem_allowed);
    assign ldr_we         = clear_active ? 1'b1 : host_write;
    assign ldr_clear_beat = clear_active;
    assign ldr_addr       = clear_active ? {clear_beat_addr, 3'b000} : host_address[27:2];
    assign ldr_be         = clear_active ? 4'hF : host_byteenable;
    assign ldr_wdata      = clear_active ? 32'd0 : host_writedata;

    wire launch_eligible = launch_cmd && !running && !memory_reset && memory_ready &&
                           !guest_hold && !axi_fault && (clear_status != CLR_FAILED);
    wire clear_eligible  = clear_cmd && !running && !memory_reset && memory_ready && !axi_fault;

    assign host_waitrequest = rst || (clear_active ? mem_allowed :
                              ((transfer != TR_IDLE) && !(transfer == TR_TRANSFER && ldr_ack && memory_ready)) ||
                              ((transfer == TR_IDLE) && (mem_allowed || ((launch_eligible || clear_eligible) && !axi_idle))));

    always_ff @(posedge clk) begin
        if (rst || memory_reset) begin
            transfer <= TR_IDLE;
        end else begin
            unique case (transfer)
                TR_IDLE: begin
                    if (ldr_started) transfer <= TR_TRANSFER;
                end
                TR_TRANSFER: begin
                    if (ldr_ack) begin
                        transfer <= TR_IDLE;
                    end else if ((!clear_active && !host_req) || !memory_ready || (clear_active && axi_fault)) begin
                        transfer <= TR_DRAIN;
                    end
                end
                TR_DRAIN: begin
                    if (ldr_ack) transfer <= TR_IDLE;
                end
                default: transfer <= TR_IDLE;
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            clear_status <= CLR_IDLE;
            clear_phase  <= 2'd0;
            clear_idx    <= 21'd0;
        end else if (!running && (clear_active || clear_status == CLR_DONE) &&
                     (memory_reset || !memory_ready || axi_fault)) begin
            clear_status <= CLR_FAILED;
        end else if (clear_active) begin
            if ((transfer == TR_TRANSFER) && ldr_ack) begin
                if (clear_last_main) begin
                    if (CLEAR_GFX_BEATS > 0) begin
                        clear_phase <= 2'd1;
                        clear_idx   <= 21'd0;
                    end else if (CLEAR_SND_BEATS > 0) begin
                        clear_phase <= 2'd2;
                        clear_idx   <= 21'd0;
                    end else begin
                        clear_status <= CLR_DONE;
                    end
                end else if (clear_last_gfx) begin
                    if (CLEAR_SND_BEATS > 0) begin
                        clear_phase <= 2'd2;
                        clear_idx   <= 21'd0;
                    end else begin
                        clear_status <= CLR_DONE;
                    end
                end else if (clear_last_snd) begin
                    clear_status <= CLR_DONE;
                end else begin
                    clear_idx <= clear_idx + 21'd1;
                end
            end
        end else if (clear_cmd && !running && !host_waitrequest && !memory_reset &&
                     memory_ready && !axi_fault && axi_idle && (transfer == TR_IDLE)) begin
            clear_status <= CLR_BUSY;
            clear_phase  <= (CLEAR_MAIN_BEATS > 0) ? 2'd0 :
                            (CLEAR_GFX_BEATS  > 0) ? 2'd1 : 2'd2;
            clear_idx    <= 21'd0;
        end
    end

    // The scanout beacon is already synchronized into machine_clk.
    // The output raster keeps running through guest resets.
    logic [21:0] raster_frame;
    always_ff @(posedge clk) begin
        if (rst) raster_frame <= 22'd0;
        else if (beacon_valid) raster_frame <= beacon_frame;
    end

    // The guest counters share the reset boundary of RENDER and FRESH.
    // Count bus request clocks including the cycle of acknowledgement.
    logic [31:0] ic_hit_count, ic_miss_count, dc_hit_count, dc_miss_count;
    logic [31:0] ibus_count, dbus_count, render_busy_count;
    logic [31:0] lsu_wait_count, fpu_wait_count;
    logic [31:0] if_wait_count, if_lsu_count, if_kill_count;
    logic [15:0] draws, vblanks;
    logic was_blank;
    wire clear_perf = rst || !running || guest_hold || memory_reset || !memory_ready ||
                      (stop_cmd && !host_waitrequest);
    always_ff @(posedge clk) begin
        was_blank <= clear_perf || dbg_vblank;
        if (clear_perf) begin
            draws <= 16'd0;
            vblanks <= 16'd0;
            ic_hit_count      <= 32'd0;
            ic_miss_count     <= 32'd0;
            dc_hit_count      <= 32'd0;
            dc_miss_count     <= 32'd0;
            ibus_count        <= 32'd0;
            dbus_count        <= 32'd0;
            render_busy_count <= 32'd0;
            lsu_wait_count    <= 32'd0;
            fpu_wait_count    <= 32'd0;
            if_wait_count    <= 32'd0;
            if_lsu_count    <= 32'd0;
            if_kill_count    <= 32'd0;
        end else begin
            if (dbg_draw) draws <= draws + 16'd1;
            if (dbg_vblank && !was_blank) vblanks <= vblanks + 16'd1;
            ic_hit_count      <= ic_hit_count   + {28'd0, dbg_ic_hit};
            ic_miss_count     <= ic_miss_count  + {28'd0, dbg_ic_miss};
            dc_hit_count      <= dc_hit_count   + {28'd0, dbg_dc_hit};
            dc_miss_count     <= dc_miss_count  + {28'd0, dbg_dc_miss};
            if (dbg_ibus)        ibus_count <= ibus_count + 32'd1;
            if (dbg_dbus)        dbus_count <= dbus_count + 32'd1;
            lsu_wait_count    <= lsu_wait_count + {28'd0, dbg_lsu_stall};
            fpu_wait_count    <= fpu_wait_count + {28'd0, dbg_fpu_stall};
            if_wait_count    <= if_wait_count + {28'd0, dbg_if_wait};
            if_lsu_count    <= if_lsu_count + {28'd0, dbg_if_lsu};
            if_kill_count    <= if_kill_count + {28'd0, dbg_if_kill};
            if (dbg_render_busy) render_busy_count <= render_busy_count + 32'd1;
        end
    end

    // The slot owner knows whether this scan consumes a completion.
    // Repeats and superseded frames do not increment the scan count.
    // Neither counter implies an FVC1 or HDMI delivery.
    logic [15:0] rendered, scanned;
    always_ff @(posedge clk) begin
        if (clear_perf) begin
            rendered <= 16'd0;
            scanned  <= 16'd0;
        end else begin
            if (fb_frame_done) rendered <= rendered + 16'd1;
            if (fb_scan_fresh) scanned <= scanned + 16'd1;
        end
    end

    // Diagnostic snapshots, all clocked on the 100 MHz side. Commands
    // and draws may arrive in either order. The host can replace an
    // unstarted submission. Save the selected pair at frame start.
    logic [31:0] timer_q, command_at, draw_at, submit_at, paired_command, paired_draw;
    // Record a replacement only if the previous pair was still
    // pending. A coincident start consumes that pair before the new one.
    logic timestamp_pending;
    logic [15:0] replacements, submissions, starts;
    logic [31:0] replaced_command, last_replaced_command, start_job, start_command, start_draw, start_submit;
    logic [31:0] started_at, completed_at, scanned_at, scan_ids;
    logic [31:0] eligible_at, taken_eligible, blank_at;
    logic was_ready;
    wire new_ready = !was_ready && fb_scan_ready;
    always_ff @(posedge clk) begin
        if (clear_perf) begin
            timer_q      <= '0;
            timestamp_pending <= 1'b0;
            replacements      <= '0;
            replaced_command  <= '0;
            submissions  <= '0;
            starts       <= '0;
            start_job    <= '0;
            scan_ids     <= '0;
            was_ready    <= 1'b0;
        end else begin
            timer_q <= timer_q + 32'd1;
            if (dbg_vblank && !was_blank) blank_at <= timer_q;
            if (fb_flush) command_at <= timer_q;
            if (dbg_submit || fb_frame_start) timestamp_pending <= dbg_submit;
            if (dbg_draw) draw_at <= timer_q;
            if (dbg_submit) begin
                submissions <= submissions + 16'd1;
                submit_at <= timer_q;
                paired_command <= fb_flush ? timer_q : command_at;
                paired_draw <= dbg_draw ? timer_q : draw_at;
                if (timestamp_pending && !fb_frame_start) begin
                    replacements <= replacements + 16'd1;
                    replaced_command <= paired_command;
                end
            end
            if (fb_frame_start) begin
                starts <= starts + 16'd1;
                start_job <= {starts + 16'd1, submissions};
                last_replaced_command <= replaced_command;
                start_command <= paired_command;
                start_draw <= paired_draw;
                start_submit <= submit_at;
                started_at <= timer_q;
            end
            if (fb_frame_done) completed_at <= timer_q;
            was_ready <= fb_scan_ready && !fb_scan_fresh;
            if (new_ready) eligible_at <= timer_q;
            if (fb_scan_fresh) begin
                scanned_at <= timer_q;
                taken_eligible <= new_ready ? timer_q : eligible_at;
                // The queue always keeps the latest N completions.
                // With none buffered, a simultaneous finish is the head.
                scan_ids <= {scanned + 16'd1, rendered - 16'(dbg_buffered) + 16'd1};
            end
        end
    end

    assign eep_host_addr  = eep_ctrl_reg[5:0];
    assign eep_host_we    = eep_ctrl_reg[31];
    assign eep_host_wdata = eep_wdata_reg;

    always_ff @(posedge clk) begin
        eep_host_en  <= 1'b0;
        eep_cap_pend <= eep_host_en && !eep_host_we;

        if (rst) begin
            running            <= 1'b0;
            host_readdatavalid <= 1'b0;
            host_readdata      <= 32'd0;
            retire_cnt         <= 32'd0;
            in_sys_b0          <= 8'hFF;
            in_sys_b1          <= 8'hFF;
            in_p1              <= 8'hFF;
            in_p2              <= 8'hFF;
            in_dsw             <= 8'hFF;
            in_adc             <= 64'h8080_8080_8080_8080;
            cfg_step15_reg     <= 1'b0;
            cfg_step20_reg     <= 1'b0;
            eep_ctrl_reg       <= 32'd0;
            eep_wdata_reg      <= 16'd0;
            eep_rdata_reg      <= 16'd0;
            eep_cap_pend       <= 1'b0;
        end else begin
            if (eep_cap_pend) eep_rdata_reg <= eep_host_rdata;

            if (!running) begin
                retire_cnt <= 32'd0;
            end else if (dbg_retire != 4'd0) begin
                retire_cnt <= retire_cnt + {28'd0, dbg_retire};
            end

            if (memory_reset || !memory_ready || guest_hold || (stop_cmd && !host_waitrequest)) begin
                running <= 1'b0;
            end else if (launch_cmd && !host_waitrequest && !axi_fault && !guest_hold &&
                         !clear_active && (clear_status != CLR_FAILED)) begin
                running <= 1'b1;
            end

            if (host_write && !host_waitrequest && is_reg) begin
                unique case (roff)
                    8'h34: begin
                        if (host_byteenable[0]) in_sys_b0 <= host_writedata[7:0];
                        if (host_byteenable[1]) in_p1     <= host_writedata[15:8];
                        if (host_byteenable[2]) in_p2     <= host_writedata[23:16];
                        if (host_byteenable[3]) in_dsw    <= host_writedata[31:24];
                    end
                    8'h38: begin
                        if (host_byteenable[0]) in_sys_b1 <= host_writedata[7:0];
                    end
                    8'h40: begin
                        eep_ctrl_reg <= host_writedata;
                        eep_host_en  <= 1'b1;
                    end
                    8'h44: begin
                        if (host_byteenable[0]) eep_wdata_reg[7:0]  <= host_writedata[7:0];
                        if (host_byteenable[1]) eep_wdata_reg[15:8] <= host_writedata[15:8];
                    end
                    8'h9C: begin
                        if (host_byteenable[0]) in_adc[7:0]   <= host_writedata[7:0];
                        if (host_byteenable[1]) in_adc[15:8]  <= host_writedata[15:8];
                        if (host_byteenable[2]) in_adc[23:16] <= host_writedata[23:16];
                        if (host_byteenable[3]) in_adc[31:24] <= host_writedata[31:24];
                    end
                    8'hA0: begin
                        if (host_byteenable[0]) in_adc[39:32] <= host_writedata[7:0];
                        if (host_byteenable[1]) in_adc[47:40] <= host_writedata[15:8];
                        if (host_byteenable[2]) in_adc[55:48] <= host_writedata[23:16];
                        if (host_byteenable[3]) in_adc[63:56] <= host_writedata[31:24];
                    end
                    8'hA8: begin
                        if (!running && host_byteenable[0]) begin
                            cfg_step15_reg <= host_writedata[0];
                            cfg_step20_reg <= host_writedata[1];
                        end
                    end
                    default: ;
                endcase
            end

            host_readdatavalid <= host_read && !host_waitrequest;
            if (host_read && !host_waitrequest) begin
                if (is_reg) begin
                    unique case (roff)
                        8'h00: host_readdata <= LOADER_ID;
                        8'h04: host_readdata <= {24'd0, (cap_dropped != 32'd0), dbg_scsi_busy,
                                                 dbg_r3d_busy, ~dbg_ppc_int_n, checkstop,
                                                 axi_fault, running, memory_ready};
                        8'h0C: host_readdata <= {24'h4D3343, 6'd0, clear_status};
                        8'h10: host_readdata <= {cap_frame_count[15:0], 13'd0,
                                                 (cap_frame_count != 32'd0), cap_last_slot};
                        8'h14: host_readdata <= cap_last_seq;
                        8'h18: host_readdata <= dbg_pc;
                        8'h1C: host_readdata <= dbg_inst;
                        8'h20: host_readdata <= retire_cnt;
                        8'h24: host_readdata <= dbg_px_shaded;
                        8'h28: host_readdata <= dbg_tris_out;
                        8'h2C: host_readdata <= dbg_tc_hits;
                        8'h30: host_readdata <= dbg_tc_misses;
                        8'h34: host_readdata <= {in_dsw, in_p2, in_p1, in_sys_b0};
                        8'h38: host_readdata <= {24'd0, in_sys_b1};
                        8'h3C: host_readdata <= {16'd0, out_port_f, out_port_e};
                        8'h40: host_readdata <= {eep_ctrl_reg[31:16], eep_rdata_reg};
                        8'h44: host_readdata <= {16'd0, eep_rdata_reg};
                        8'h48: host_readdata <= cap_dropped;
                        8'h4C: host_readdata <= {24'd0, dbg_led};
                        8'h50: host_readdata <= dbg_srr0;
                        8'h54: host_readdata <= dbg_srr1;
                        8'h58: host_readdata <= dbg_dar;
                        8'h5C: host_readdata <= dbg_dsisr;
                        8'h60: host_readdata <= dbg_lr;
                        8'h64: host_readdata <= dbg_snd_pc;
                        8'h68: host_readdata <= {dbg_snd_midi_rx_cnt, dbg_snd_irq_cnt,
                                                 dbg_snd_active_slots, dbg_snd_boot_valid};
                        8'h6C: host_readdata <= {dbg_snd_peak_l, dbg_snd_peak_r};
                        8'h70: host_readdata <= {dbg_snd_audio_l, dbg_snd_audio_r};
                        8'h74: host_readdata <= {scanned, rendered};
                        8'h78: host_readdata <= {10'd0, raster_frame};
                        8'h7C: host_readdata <= {draws, vblanks};
                        8'h80: host_readdata <= ic_hit_count;
                        8'h84: host_readdata <= ic_miss_count;
                        8'h88: host_readdata <= dc_hit_count;
                        8'h8C: host_readdata <= dc_miss_count;
                        8'h90: host_readdata <= ibus_count;
                        8'h94: host_readdata <= dbus_count;
                        8'h98: host_readdata <= render_busy_count;
                        8'h9C: host_readdata <= in_adc[31:0];
                        8'hA0: host_readdata <= in_adc[63:32];
                        8'hA4: host_readdata <= {16'd0, dbg_snd_overruns};
                        8'hA8: host_readdata <= {30'd0, cfg_step20_reg, cfg_step15_reg};
                        8'hDC: host_readdata <= 32'h44564E4A;
                        8'hAC: host_readdata <= start_job;
                        8'hB0: host_readdata <= start_command;
                        8'hB4: host_readdata <= start_draw;
                        8'hB8: host_readdata <= start_submit;
                        8'hBC: host_readdata <= started_at;
                        8'hC0: host_readdata <= {scanned, rendered};
                        8'hC4: host_readdata <= completed_at;
                        8'hC8: host_readdata <= scanned_at;
                        8'hCC: host_readdata <= scan_ids;
                        8'hD0: host_readdata <= taken_eligible;
                        8'hD4: host_readdata <= blank_at;
                        8'hD8: host_readdata <= {draws, vblanks};
                        8'hF4: host_readdata <= last_replaced_command;
                        8'hF8: host_readdata <= {replacements, submissions};
                        8'hFC: host_readdata <= timer_q;
                        8'hE0: host_readdata <= lsu_wait_count;
                        8'hE4: host_readdata <= fpu_wait_count;
                        8'hE8: host_readdata <= if_wait_count;
                        8'hEC: host_readdata <= if_lsu_count;
                        8'hF0: host_readdata <= if_kill_count;
                        default: host_readdata <= 32'h0000_0000;
                    endcase
                end else if (mem_blocked_wr) begin
                    host_readdata <= 32'd0;
                end else begin
                    host_readdata <= ((transfer == TR_TRANSFER) && !axi_fault) ? ldr_rdata : 32'hFFFF_FFFF;
                end
            end
        end
    end

endmodule
