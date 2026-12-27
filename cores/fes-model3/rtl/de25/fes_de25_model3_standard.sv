// SPDX-License-Identifier: GPL-3.0-or-later
// Standard FES DE25-Nano Option 2 shell wrapper for Sega Model 3 Step 1.0.
// Connects FES's shared CPU-HDMI stack (fes_de25_min_scanout,
// fes_de25_min_session_display, fes_de25_hps_window_capture,
// fes_de25_hps_window_control, fes_computer_mailbox_core) to the external
// m3_de25_system sidecar via the exported m3_sidecar conduit.
module fes_de25_model3_standard #(
    parameter [127:0] BUILD_ID = 128'd0
) (
    input  wire        clk_sys,
    input  wire        machine_clk,
    input  wire        pixel_clk,
    input  wire        reset_n,
    input  wire        scanout_reset_n,
    input  wire        pixel_reset_n,
    input  wire        machine_reset_n,
    input  wire        video_ready,
    input  wire        stream_ready,
    input  wire        clock_fault,

    // fes.computer mailbox CSR (pb_cpu_0 0x10300, clk_sys)
    input  wire [4:0]  computer_address,
    input  wire        computer_read,
    input  wire        computer_write,
    input  wire [3:0]  computer_byteenable,
    input  wire [31:0] computer_writedata,
    output wire [31:0] computer_readdata,
    output wire        computer_readdatavalid,
    output wire        computer_writeresponsevalid,
    output wire        computer_waitrequest,
    output wire [1:0]  computer_response,

    // fes.fabric.de25-scanout CSR (clk_sys)
    input  wire [6:0]  scanout_address,
    input  wire        scanout_read,
    input  wire        scanout_write,
    input  wire [3:0]  scanout_byteenable,
    input  wire [31:0] scanout_writedata,
    output wire [31:0] scanout_readdata,
    output wire        scanout_readdatavalid,
    output wire        scanout_writeresponsevalid,
    output wire        scanout_waitrequest,
    output wire [1:0]  scanout_response,

    // 128-bit scanout DDR read master (clk_sys)
    output wire [31:0] avm_address,
    output wire [6:0]  avm_burstcount,
    output wire        avm_read,
    output wire [15:0] avm_byteenable,
    input  wire        avm_waitrequest,
    input  wire [127:0] avm_readdata,
    input  wire        avm_readdatavalid,
    input  wire [1:0]  avm_response,

    // fes.fabric.de25-hps-window CSR (pb_cpu_0 0x10400, clk_sys)
    input  wire [5:0]  window_address,
    input  wire        window_read,
    input  wire        window_write,
    input  wire [3:0]  window_byteenable,
    input  wire [31:0] window_writedata,
    output wire [31:0] window_readdata,
    output wire        window_readdatavalid,
    output wire        window_writeresponsevalid,
    output wire        window_waitrequest,
    output wire [1:0]  window_response,

    // fes.fabric.de25-model3-loader CSR (pb_cpu_0 0x10440, clk_sys)
    input  wire [5:0]  loader_address,
    input  wire        loader_read,
    input  wire        loader_write,
    input  wire [3:0]  loader_byteenable,
    input  wire [31:0] loader_writedata,
    output wire [31:0] loader_readdata,
    output wire        loader_readdatavalid,
    output wire        loader_writeresponsevalid,
    output wire        loader_waitrequest,
    output wire [1:0]  loader_response,

    // Single write-only capture window master (machine_clk, 128-bit F2SDRAM)
    output wire [31:0] win_address,
    output wire [7:0]  win_burstcount,
    output wire        win_read,
    output wire        win_write,
    output wire [127:0] win_writedata,
    output wire [15:0] win_byteenable,
    input  wire        win_waitrequest,
    input  wire [127:0] win_readdata,
    input  wire        win_readdatavalid,
    input  wire        win_writeresponsevalid,
    input  wire [1:0]  win_response,

    // HDMI output (pixel_clk)
    output wire [27:0] video,
    output wire [23:0] video_rgb,
    output wire        video_de,
    output wire        video_hs,
    output wire        video_vs,

    // Audio serializer feed (muted in M4b; real sound arrives in M5)
    output wire signed [15:0] audio_sample,
    output wire        exec_reset,

    // Exported conduit to m3_de25_system in golden_top.v (machine_clk)
    output wire         m3_cap_rst,
    input  wire [27:0]  m3_cap_address,
    input  wire [7:0]   m3_cap_burstcount,
    input  wire         m3_cap_write,
    input  wire [127:0] m3_cap_writedata,
    input  wire [15:0]  m3_cap_byteenable,
    output wire         m3_cap_waitrequest,
    output wire         m3_beacon_valid,
    output wire [31:0]  m3_beacon_word,
    output wire         m3_exec_hold,
    output wire         m3_grant_valid,
    output wire [7:0]   m3_ext_sys_b0,
    output wire [7:0]   m3_ext_sys_b1,
    output wire [7:0]   m3_ext_p1,
    output wire [7:0]   m3_ext_p2,

    // Loader Avalon-MM master exported to m3_hps_loader_bridge (machine_clk)
    output wire [5:0]   m3_ldr_address,
    output wire         m3_ldr_read,
    output wire         m3_ldr_write,
    output wire [3:0]   m3_ldr_byteenable,
    output wire [31:0]  m3_ldr_writedata,
    input  wire [31:0]  m3_ldr_readdata,
    input  wire         m3_ldr_readdatavalid,
    input  wire         m3_ldr_writeresponsevalid,
    input  wire [1:0]   m3_ldr_response,
    input  wire         m3_ldr_waitrequest,

    // Diagnostic observations (terminated in Qsys)
    output wire        ui_active,
    output wire        display_faulted,
    output wire        display_quiesced
);
    wire [31:0] gpo, gpi, machine_gpo, machine_gpi;
    wire transport_ready, transport_fault;

    (* preserve, dont_merge *) reg transport_ready_source = 1'b0;
    always @(posedge clk_sys) transport_ready_source <= transport_ready;
    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] transport_ready_sync = 2'b00;
    always @(posedge machine_clk) transport_ready_sync <= {transport_ready_sync[0], transport_ready_source};

    (* preserve, dont_merge *) reg display_clock_fault = 1'b0;
    always @(posedge clk_sys)
        if (clock_fault || transport_fault) display_clock_fault <= 1'b1;

    reg video_initialized = 1'b0;
    (* preserve, dont_merge *) reg video_ready_source = 1'b0;
    always @(posedge pixel_clk) begin
        if (!pixel_reset_n) video_initialized <= 1'b0;
        else if (video_ready) video_initialized <= 1'b1;
        video_ready_source <= pixel_reset_n && stream_ready && (video_initialized || video_ready);
    end

    assign {video_vs, video_hs, video_de, video_rgb} = video[26:0];

    fes_de25_computer_transport transport (
        .clk(clk_sys), .reset_n(reset_n), .video_ready(video_ready_source),
        .address(computer_address), .read(computer_read), .write(computer_write),
        .byteenable(computer_byteenable), .writedata(computer_writedata),
        .readdata(computer_readdata), .readdatavalid(computer_readdatavalid),
        .writeresponsevalid(computer_writeresponsevalid), .response(computer_response),
        .waitrequest(computer_waitrequest), .gpo(gpo), .gpi(gpi),
        .transport_ready(transport_ready), .faulted(transport_fault)
    );

    fes_gp_crossing gp_crossing (
        .transport_clk(clk_sys), .machine_clk(machine_clk), .gpo(gpo), .gpi(gpi),
        .machine_gpo(machine_gpo), .machine_gpi(machine_gpi)
    );

    wire grant_valid, fault_clear, fault_no_grant, fault_outside, window_idle;
    wire [31:0] grant_base;
    wire [2:0] fault_port;
    wire p0_reset, p0_drained;
    wire mailbox_exec_reset;
    wire [1:0] restart_held;

    fes_de25_window_reset_hold #(.COPIES(2)) reset_hold (
        .clk(machine_clk), .machine_reset_n(machine_reset_n),
        .grant_valid(grant_valid), .execution_held(mailbox_exec_reset),
        .ports_held(p0_drained), .held(restart_held)
    );
    wire window_hold = mailbox_exec_reset || restart_held[0];
    wire core_exec_hold = mailbox_exec_reset || restart_held[1] || !transport_ready_sync[1];

    assign m3_cap_rst     = p0_reset;
    assign m3_exec_hold   = core_exec_hold;
    assign m3_grant_valid = grant_valid;
    assign exec_reset     = core_exec_hold;
    assign audio_sample   = 16'sd0;

    wire display_request, response_valid, response_error;
    wire [6:0] display_opcode;
    wire [7:0] display_index;
    wire [15:0] display_argument, response_data;
    wire [15:0] controller_buttons;
    wire [143:0] keyboard_rows;

    assign m3_ext_sys_b0 = 8'hFF;
    assign m3_ext_sys_b1 = 8'hFF;
    assign m3_ext_p1     = ~controller_buttons[7:0];
    assign m3_ext_p2     = ~controller_buttons[15:8];

    // Pixel-clock HDMI raster progress (VSYNC + every 16 active lines) -> beacon
    wire hdmi_vsync_toggle, hdmi_line16_toggle;
    (* preserve, noprune, async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] hdmi_vsync_sync = 2'b00;
    (* preserve, noprune, async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] hdmi_line16_sync = 2'b00;
    reg hdmi_vsync_seen = 1'b0, hdmi_line16_seen = 1'b0;
    reg [21:0] beacon_frame = 22'd0;
    reg [9:0]  beacon_v = 10'd0;
    reg        beacon_valid = 1'b0;
    assign m3_beacon_valid = beacon_valid;
    assign m3_beacon_word  = {beacon_frame, beacon_v};
    always @(posedge machine_clk) begin
        hdmi_vsync_sync <= {hdmi_vsync_sync[0], hdmi_vsync_toggle};
        hdmi_line16_sync <= {hdmi_line16_sync[0], hdmi_line16_toggle};
        hdmi_vsync_seen <= hdmi_vsync_sync[1];
        hdmi_line16_seen <= hdmi_line16_sync[1];
        beacon_valid <= 1'b0;
        if (hdmi_vsync_sync[1] != hdmi_vsync_seen) begin
            beacon_v <= 10'd725;
            beacon_frame <= beacon_frame + 22'd1;
            beacon_valid <= 1'b1;
        end else if (hdmi_line16_sync[1] != hdmi_line16_seen) begin
            beacon_v <= (beacon_v >= 10'd720) ? 10'd0 : (beacon_v + 10'd16);
            beacon_valid <= 1'b1;
        end
    end

    // Explicit CPU-HDMI control (MENU_CONTROL index=1: arg=0/1/3/5/7)
    localparam [6:0]  MENU_CONTROL_OPCODE = 7'h14;
    localparam [7:0]  MENU_CONTROL_CPU_HDMI_INDEX = 8'd1;
    localparam [15:0] MENU_CONTROL_QUIESCE_ARG = 16'd0;
    localparam [15:0] MENU_ERROR_INVALID_ARGUMENT = 16'h0003;
    localparam [15:0] MENU_ERROR_INVALID_STATE = 16'h0004;
    wire cpu_hdmi_ctrl_req = display_request &&
        display_opcode == MENU_CONTROL_OPCODE &&
        display_index == MENU_CONTROL_CPU_HDMI_INDEX;
    (* preserve, noprune, dont_merge *) reg cpu_hdmi_owns_scanout = 1'b0;
    (* preserve, noprune, dont_merge *) reg cpu_hdmi_crop_960 = 1'b0;
    reg cpu_hdmi_resp_valid = 1'b0, cpu_hdmi_resp_error = 1'b0;
    reg [15:0] cpu_hdmi_resp_data = 16'd0;
    always @(posedge machine_clk or negedge machine_reset_n) begin
        if (!machine_reset_n) begin
            cpu_hdmi_owns_scanout <= 1'b0;
            cpu_hdmi_crop_960 <= 1'b0;
            cpu_hdmi_resp_valid <= 1'b0;
            cpu_hdmi_resp_error <= 1'b0;
            cpu_hdmi_resp_data <= 16'd0;
        end else begin
            if (display_quiesced ||
                (display_request && display_opcode == MENU_CONTROL_OPCODE &&
                 display_index == 8'd0 && display_argument == MENU_CONTROL_QUIESCE_ARG)) begin
                cpu_hdmi_owns_scanout <= 1'b0;
                cpu_hdmi_crop_960 <= 1'b0;
            end
            if (!display_request) begin
                cpu_hdmi_resp_valid <= 1'b0;
            end else if (cpu_hdmi_ctrl_req && !cpu_hdmi_resp_valid) begin
                cpu_hdmi_resp_valid <= 1'b1;
                if (display_argument == 16'd0) begin
                    cpu_hdmi_owns_scanout <= 1'b0;
                    cpu_hdmi_crop_960 <= 1'b0;
                    cpu_hdmi_resp_error <= 1'b0;
                    cpu_hdmi_resp_data <= 16'd0;
                end else if (display_argument == 16'd1 || display_argument == 16'd3 ||
                             display_argument == 16'd5 || display_argument == 16'd7) begin
                    if (display_quiesced) begin
                        cpu_hdmi_resp_error <= 1'b1;
                        cpu_hdmi_resp_data <= MENU_ERROR_INVALID_STATE;
                    end else begin
                        cpu_hdmi_owns_scanout <= 1'b1;
                        cpu_hdmi_crop_960 <= display_argument[1];
                        cpu_hdmi_resp_error <= 1'b0;
                        cpu_hdmi_resp_data <= display_argument;
                    end
                end else begin
                    cpu_hdmi_resp_error <= 1'b1;
                    cpu_hdmi_resp_data <= MENU_ERROR_INVALID_ARGUMENT;
                end
            end
        end
    end

    wire display_forward_request = display_request && !cpu_hdmi_ctrl_req;
    wire display_mux_response_valid = cpu_hdmi_ctrl_req ? cpu_hdmi_resp_valid : response_valid;
    wire display_mux_response_error = cpu_hdmi_ctrl_req ? cpu_hdmi_resp_error : response_error;
    wire [15:0] display_mux_response_data = cpu_hdmi_ctrl_req ? cpu_hdmi_resp_data : response_data;

    (* preserve, noprune, async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] cpu_hdmi_owns_sync = 2'b00;
    (* preserve, noprune, async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] cpu_hdmi_crop_sync = 2'b00;
    (* preserve, noprune *) reg crop_960_sys = 1'b0;
    always @(posedge clk_sys) begin
        cpu_hdmi_owns_sync <= {cpu_hdmi_owns_sync[0], cpu_hdmi_owns_scanout};
        cpu_hdmi_crop_sync <= {cpu_hdmi_crop_sync[0], cpu_hdmi_crop_960};
        if (!scanout_reset_n) crop_960_sys <= 1'b0;
        else crop_960_sys <= cpu_hdmi_crop_sync[1] && cpu_hdmi_owns_sync[1];
    end

    /* verilator lint_off PINCONNECTEMPTY */
    fes_computer_mailbox_core #(
        .ENABLE_KEYBOARD(1),
        .ENABLE_PORTS(1),
        .ENABLE_AUDIO(1),
        .ENABLE_SESSION_DISPLAY(1),
        .ENABLE_HPS_DDR_WINDOW(1)
    ) gp_mailbox (
        .clk(machine_clk),
        .gpo(machine_gpo),
        .build_id(BUILD_ID),
        .gpi(machine_gpi),
        .exec_reset(mailbox_exec_reset),
        .keyboard_rows(keyboard_rows),
        .controller_buttons(controller_buttons),
        .mouse_valid(), .mouse_dx(), .mouse_dy(), .mouse_buttons(), .mouse_ready(1'b0),
        .media_write_addr(), .media_write_data(), .media_write_enable(), .media_write_unit(),
        .media_write_ready(1'b0), .media_write_busy(1'b0),
        .media_changed(1'b0), .media_reset(1'b0), .media_frozen(),
        .media_read_req(), .media_read_addr(),
        .media_read_ready(1'b0), .media_read_data(8'd0),
        .save_ready(1'b0), .save_busy(1'b0), .save_size(15'd0),
        .unit0_state(), .unit0_size(), .unit1_state(), .unit1_size(),
        .display_request(display_request),
        .display_opcode(display_opcode),
        .display_index(display_index),
        .display_argument(display_argument),
        .display_response_valid(display_mux_response_valid),
        .display_response_error(display_mux_response_error),
        .display_response_data(display_mux_response_data),
        .display_quiesced(display_quiesced),
        .storage_request(), .storage_opcode(), .storage_index(), .storage_argument(),
        .storage_response_valid(1'b0), .storage_response_error(1'b0), .storage_response_data(16'd0),
        .execution_accepted()
    );
    /* verilator lint_on PINCONNECTEMPTY */

    fes_de25_hps_window_capture window (
        .reset_n(machine_reset_n),
        .hold(window_hold),
        .grant_valid(grant_valid),
        .grant_base(grant_base),
        .fault_clear(fault_clear),
        .fault_port(fault_port),
        .fault_no_grant(fault_no_grant),
        .fault_outside(fault_outside),
        .p0_clk(machine_clk),
        .p0_reset(p0_reset),
        .p0_drained(p0_drained),
        .p0_address(m3_cap_address),
        .p0_burstcount(m3_cap_burstcount),
        .p0_waitrequest(m3_cap_waitrequest),
        .p0_write(m3_cap_write),
        .p0_writedata(m3_cap_writedata),
        .p0_byteenable(m3_cap_byteenable),
        .win_address(win_address),
        .win_burstcount(win_burstcount),
        .win_read(win_read),
        .win_write(win_write),
        .win_writedata(win_writedata),
        .win_byteenable(win_byteenable),
        .win_waitrequest(win_waitrequest),
        .win_writeresponsevalid(win_writeresponsevalid),
        .window_idle(window_idle)
    );

    wire unused = ^{keyboard_rows, win_response, win_readdatavalid, win_readdata};

    fes_de25_hps_window_control window_control (
        .clk_sys(clk_sys), .reset_n(reset_n),
        .address(window_address), .read(window_read), .write(window_write),
        .byteenable(window_byteenable), .writedata(window_writedata),
        .readdata(window_readdata), .readdatavalid(window_readdatavalid),
        .writeresponsevalid(window_writeresponsevalid), .response(window_response),
        .waitrequest(window_waitrequest),
        .machine_clk(machine_clk), .machine_reset_n(machine_reset_n),
        .grant_valid(grant_valid), .grant_base(grant_base), .fault_clear(fault_clear),
        .machine_drained(window_idle && p0_drained), .machine_held(window_hold),
        .fault_port(fault_port), .fault_no_grant(fault_no_grant), .fault_outside(fault_outside)
    );

    // 2-FF toggle CDC bridge for the 64-byte m3_hps_loader_bridge slave
    // (clk_sys -> machine_clk). Replaces Qsys mm_ccb to eliminate extra async
    // reset synchronizer chains under RDC-50003.
    (* preserve, dont_merge *) reg        ldr_busy = 1'b0;
    (* preserve, dont_merge *) reg        ldr_req_toggle = 1'b0;
    (* preserve, dont_merge *) reg        ldr_req_wr = 1'b0;
    (* preserve, dont_merge *) reg [5:0]  ldr_req_addr = 6'd0;
    (* preserve, dont_merge *) reg [3:0]  ldr_req_be = 4'd0;
    (* preserve, dont_merge *) reg [31:0] ldr_req_wdata = 32'd0;
    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] ldr_ack_sync = 2'b00;
    (* preserve, dont_merge *) reg [31:0] ldr_resp_rdata_sys = 32'd0;
    (* preserve, dont_merge *) reg [1:0]  ldr_resp_code_sys = 2'b00;
    reg        ldr_readdatavalid_r = 1'b0;
    reg        ldr_writeresponsevalid_r = 1'b0;

    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] ldr_req_sync = 2'b00;
    reg        ldr_req_seen = 1'b0;
    reg [1:0]  ldr_m_state = 2'd0; // 0=IDLE, 1=ISSUE, 2=WAIT_RESP
    (* preserve, dont_merge *) reg        ldr_m_wr = 1'b0;
    (* preserve, dont_merge *) reg [5:0]  ldr_m_addr = 6'd0;
    (* preserve, dont_merge *) reg [3:0]  ldr_m_be = 4'd0;
    (* preserve, dont_merge *) reg [31:0] ldr_m_wdata = 32'd0;
    (* preserve, dont_merge *) reg [31:0] ldr_resp_rdata = 32'd0;
    (* preserve, dont_merge *) reg [1:0]  ldr_resp_code = 2'b00;
    (* preserve, dont_merge *) reg        ldr_ack_toggle = 1'b0;

    assign loader_waitrequest        = !reset_n || ldr_busy;
    assign loader_readdata           = ldr_resp_rdata_sys;
    assign loader_response           = ldr_resp_code_sys;
    assign loader_readdatavalid      = ldr_readdatavalid_r;
    assign loader_writeresponsevalid = ldr_writeresponsevalid_r;

    assign m3_ldr_address    = ldr_m_addr;
    assign m3_ldr_byteenable = ldr_m_be;
    assign m3_ldr_writedata  = ldr_m_wdata;
    assign m3_ldr_read       = (ldr_m_state == 2'd1) && !ldr_m_wr;
    assign m3_ldr_write      = (ldr_m_state == 2'd1) &&  ldr_m_wr;

    always @(posedge clk_sys) begin
        ldr_readdatavalid_r      <= 1'b0;
        ldr_writeresponsevalid_r <= 1'b0;
        ldr_ack_sync             <= {ldr_ack_sync[0], ldr_ack_toggle};
        if (!reset_n) begin
            ldr_busy          <= 1'b0;
            ldr_req_toggle    <= 1'b0;
            ldr_req_wr        <= 1'b0;
            ldr_req_addr      <= 6'd0;
            ldr_req_be        <= 4'd0;
            ldr_req_wdata     <= 32'd0;
            ldr_resp_rdata_sys <= 32'd0;
            ldr_resp_code_sys  <= 2'b00;
        end else if (!ldr_busy) begin
            if (loader_read || loader_write) begin
                ldr_busy       <= 1'b1;
                ldr_req_wr     <= loader_write;
                ldr_req_addr   <= loader_address;
                ldr_req_be     <= loader_byteenable;
                ldr_req_wdata  <= loader_writedata;
                ldr_req_toggle <= ~ldr_req_toggle;
            end
        end else if (ldr_ack_sync[1] == ldr_req_toggle) begin
            ldr_resp_rdata_sys <= ldr_resp_rdata;
            ldr_resp_code_sys  <= ldr_resp_code;
            if (ldr_req_wr) ldr_writeresponsevalid_r <= 1'b1;
            else            ldr_readdatavalid_r      <= 1'b1;
            ldr_busy <= 1'b0;
        end
    end

    always @(posedge machine_clk) begin
        ldr_req_sync <= {ldr_req_sync[0], ldr_req_toggle};
        if (!machine_reset_n) begin
            ldr_req_seen   <= 1'b0;
            ldr_m_state    <= 2'd0;
            ldr_m_wr       <= 1'b0;
            ldr_m_addr     <= 6'd0;
            ldr_m_be       <= 4'd0;
            ldr_m_wdata    <= 32'd0;
            ldr_resp_rdata <= 32'd0;
            ldr_resp_code  <= 2'b00;
            ldr_ack_toggle <= 1'b0;
        end else begin
            case (ldr_m_state)
                2'd0: begin
                    if (ldr_req_sync[1] != ldr_req_seen) begin
                        ldr_m_wr    <= ldr_req_wr;
                        ldr_m_addr  <= ldr_req_addr;
                        ldr_m_be    <= ldr_req_be;
                        ldr_m_wdata <= ldr_req_wdata;
                        ldr_m_state <= 2'd1;
                    end
                end
                2'd1: begin
                    if (!m3_ldr_waitrequest) begin
                        if ((ldr_m_wr && m3_ldr_writeresponsevalid) ||
                            (!ldr_m_wr && m3_ldr_readdatavalid)) begin
                            ldr_resp_rdata <= m3_ldr_readdata;
                            ldr_resp_code  <= m3_ldr_response;
                            ldr_req_seen   <= ldr_req_sync[1];
                            ldr_ack_toggle <= ldr_req_sync[1];
                            ldr_m_state    <= 2'd0;
                        end else begin
                            ldr_m_state <= 2'd2;
                        end
                    end
                end
                2'd2: begin
                    if ((ldr_m_wr && m3_ldr_writeresponsevalid) ||
                        (!ldr_m_wr && m3_ldr_readdatavalid)) begin
                        ldr_resp_rdata <= m3_ldr_readdata;
                        ldr_resp_code  <= m3_ldr_response;
                        ldr_req_seen   <= ldr_req_sync[1];
                        ldr_ack_toggle <= ldr_req_sync[1];
                        ldr_m_state    <= 2'd0;
                    end
                end
                default: ldr_m_state <= 2'd0;
            endcase
        end
    end

    fes_de25_min_session_display #(
        .BUILD_ID(BUILD_ID),
        .PICTURE_LEFT(16'd160),
        .PICTURE_TOP(16'd0),
        .PICTURE_WIDTH(16'd960),
        .PICTURE_HEIGHT(16'd720),
        .COMPLETE_FRAME_ACK(1'b0)
    ) display (
        .machine_clk(machine_clk), .clk_sys(clk_sys), .reset_n(scanout_reset_n),
        .pixel_clk(pixel_clk), .pixel_reset_n(pixel_reset_n), .exec_reset(mailbox_exec_reset),
        .clock_fault(display_clock_fault), .display_ready(video_ready), .stream_ready(stream_ready),
        .crop_960(crop_960_sys), .request(display_forward_request), .opcode(display_opcode),
        .index(display_index), .argument(display_argument), .response_valid(response_valid),
        .response_error(response_error), .response_data(response_data), .quiesced_sys(display_quiesced),
        .video(video), .video_rgb(video_rgb), .video_de(video_de), .video_hs(video_hs), .video_vs(video_vs),
        .hdmi_vsync_toggle(hdmi_vsync_toggle), .hdmi_line16_toggle(hdmi_line16_toggle),
        .ui_active(ui_active), .locked(), .faulted(display_faulted),
        .address(scanout_address), .read(scanout_read), .write(scanout_write),
        .byteenable(scanout_byteenable), .writedata(scanout_writedata),
        .readdata(scanout_readdata), .readdatavalid(scanout_readdatavalid),
        .writeresponsevalid(scanout_writeresponsevalid), .response(scanout_response),
        .waitrequest(scanout_waitrequest),
        .avm_address(avm_address), .avm_burstcount(avm_burstcount), .avm_read(avm_read),
        .avm_byteenable(avm_byteenable), .avm_waitrequest(avm_waitrequest),
        .avm_readdata(avm_readdata), .avm_readdatavalid(avm_readdatavalid),
        .avm_response(avm_response)
    );
endmodule
