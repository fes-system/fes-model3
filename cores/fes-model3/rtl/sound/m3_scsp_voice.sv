// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Time-Multiplexed 64-Slot Dual-SCSP Voice & Mixer Engine.
//   Slots  0..31 = Master SCSP (chip 0)
//   Slots 32..63 = Slave SCSP  (chip 1)
// All slot registers, voice state, monitor RAM, FM ring buffers, and attenuation
// LUT use M20K RAMs via m3_scsp_sdpram (zero FF-exploded arrays, zero Warning 14496).
// The mixer reads two register words per clock. Once a field's last
// use has passed its latch can take the same field of the next slot.
// Empty EFREG channels (EFSDL == 0) skip wet mix multiplies (64 cyc idle).
// MVOL uses a 46-bit signed product before >>> 14 and saturation clamp.

module m3_scsp_voice
    import m3_scsp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // Sample trigger (44.1 kHz pulse)
    input  logic        sample_tick,
    input  logic [31:0] sample_cnt,

    // Common control parameters from m3_scsp_timers
    input  logic [3:0]  mvol [0:1],
    input  logic        dac18b [0:1],
    input  logic [1:0]  dsp_rbl [0:1],
    input  logic [6:0]  dsp_rbp [0:1],

    // CPU register access port (0x000..0x3FF slots, 0x600..0x67F sound stack)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic        reg_chip,
    input  logic        reg_is_ring,   // 0=slot regs 0x000..0x3FF, 1=ringbuf 0x600..0x67F
    input  logic [9:1]  reg_addr,      // slot: {slot[4:0], word[3:0]}, ring: {3'b0, idx[5:0]}
    input  logic [1:0]  reg_be,
    input  logic [15:0] reg_wdata,
    output logic        reg_ready,
    output logic [15:0] reg_rdata,

    // Slot monitor read port (0x408 MSLC)
    input  logic        mon_chip,
    input  logic [4:0]  mon_slot,
    output logic [10:0] mon_data,

    // DSP interface (m3_scsp_dsp)
    output logic        dsp_start,
    output logic        dsp_chip,
    output logic [1:0]  dsp_rbl_out,
    output logic [6:0]  dsp_rbp_out,
    input  logic        dsp_busy,
    input  logic        dsp_done,
    output logic        mixs_we,
    output logic        mixs_chip,
    output logic [3:0]  mixs_sel,
    output logic signed [19:0] mixs_add,
    output logic        ef_chip,
    output logic [3:0]  ef_sel,
    input  logic [15:0] ef_val,

    // Sound memory read port (16-bit word, chip 0=ram1, 1=ram2)
    output logic        mem_req,
    output logic        mem_chip,
    output logic [19:1] mem_addr,
    input  logic        mem_ack,
    input  logic [15:0] mem_rdata,

    // Stereo 16-bit PCM output (held across sample period)
    output logic signed [15:0] audio_left,
    output logic signed [15:0] audio_right,
    output logic        audio_valid,

    // Telemetry
    output logic [6:0]  dbg_active_slots,
    output logic [15:0] dbg_peak_l,
    output logic [15:0] dbg_peak_r,
    output logic [15:0] dbg_overruns
);

    `include "m3_scsp_att_lut.svh"

    // -------------------------------------------------------------------------
    // FSM states & core latches
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_INIT       = 5'd0,
        ST_IDLE       = 5'd1,
        ST_CPU_RD     = 5'd2,
        ST_CPU_WR     = 5'd3,
        ST_KEX_RD     = 5'd4,
        ST_KEX_EVAL   = 5'd5,
        ST_SL_LD      = 5'd6,
        ST_SL_EG_LFO  = 5'd7,
        ST_SL_FM_RD   = 5'd8,
        ST_SL_MEM1    = 5'd9,
        ST_SL_MEM2    = 5'd10,
        ST_SL_INTERP  = 5'd11,
        ST_SL_ATT_EG  = 5'd12,
        ST_SL_STACK   = 5'd13,
        ST_SL_MIXS    = 5'd14,
        ST_SL_DIR_L   = 5'd15,
        ST_SL_DIR_R   = 5'd16,
        ST_SL_STORE   = 5'd17,
        ST_DSP0_WAIT  = 5'd18,
        ST_DSP1_WAIT  = 5'd19,
        ST_EF_RD      = 5'd20,
        ST_EF_L       = 5'd21,
        ST_EF_R       = 5'd22,
        ST_MVOL_0     = 5'd23,
        ST_MVOL_1     = 5'd24,
        ST_OUTPUT     = 5'd25
    } state_t;

    state_t      state;
    logic [31:0] cur_sc;
    logic [31:0] cur_scxc;
    logic [6:0]  init_idx; // 0..127 (clears ringbuf 0..127 and slots 0..63)

    // CPU request latch
    logic        cpu_chip_l, cpu_is_ring_l, cpu_we_l;
    logic [9:1]  cpu_addr_l;
    logic [1:0]  cpu_be_l;
    logic [15:0] cpu_wdata_l;
    logic [15:0] cpu_rdata_q;
    logic        cpu_ready_q;
    assign reg_ready = cpu_ready_q;
    assign reg_rdata = cpu_rdata_q;

    // KEYONEX scan state
    logic        kex_chip;
    logic [4:0]  kex_slot;
    logic [1:0]  kex_word;
    logic [15:0] kex_r0, kex_r4, kex_r5, kex_r8;
    logic [39:0] kex_misc;

    // Active slot working registers
    logic [5:0]  cur_slot;
    logic        cur_chip;
    logic        prefetched;
    logic [2:0]  ld_idx; // 0..5, issue first pair during the preceding STORE
    logic [15:0] sr [0:11];
    logic [31:0] cur_addr_r, nxt_addr_r;
    logic        active_r, back_r;
    logic [1:0]  eg_state_r;
    logic [9:0]  eg_att_r;
    logic [7:0]  lfo_cnt_r;
    logic [15:0] lfo_tcnt_r;
    logic signed [15:0] plfo_r;
    logic [9:0]  alfo_r;
    logic [15:0] noise_r;
    logic [19:0] mem_baddr1, mem_baddr2;
    logic signed [15:0] pcm_p1, pcm_p2;
    logic signed [15:0] smp_raw_r;
    logic signed [15:0] smp_eg_r;
    logic signed [15:0] stack_val_r;
    logic        att_wait;

    // EFREG loop & mix accumulators
    logic        ef_loop_chip;
    logic [3:0]  ef_loop_idx;
    logic [15:0] ef_sr11;
    logic signed [15:0] ef_val_lat;
    // Per chip and channel, 32 slots and 16 effect returns each add
    // (signed 16-bit sample * unsigned 13-bit gain) >>> 10. Magnitude
    // is bounded by 48 * 2^18 < 2^24, including all negative samples.
    logic signed [24:0] out_l [0:1];
    logic signed [24:0] out_r [0:1];
    logic signed [15:0] final_l [0:1];
    logic signed [15:0] final_r [0:1];
    logic [6:0]  active_cnt;

    // Memory latency can vary by more than one sample period. Give
    // each mix 64 ticks (1.45 ms) to reach the output. An accepted tick
    // requests one mix and, after priming, plays the result from 64 ticks
    // ago. Pending mixes include the one in progress. Once primed, the
    // number of ready samples is QUEUE_DEPTH - pending.
    localparam int QUEUE_BITS = 6;
    localparam int QUEUE_DEPTH = 1 << QUEUE_BITS;
    logic [QUEUE_BITS-1:0] play_index, mix_index;
    logic [QUEUE_BITS:0] pending;
    logic primed;

    wire mix_done = state == ST_OUTPUT;
    wire queue_empty = pending == (QUEUE_BITS+1)'(QUEUE_DEPTH);
    wire accept_tick = sample_tick && (!queue_empty || mix_done);
    // sample_cnt includes a tick arriving on this edge. The pending
    // count still describes the previous edge. When a deadline is
    // missed, skip that tick and resume with the remaining backlog.
    wire [31:0] oldest_tick = sample_cnt - 32'(pending) + 32'(!accept_tick);

    wire signed [15:0] mix_l = scsp_clamp16(
        $signed({{16{final_l[0][15]}}, final_l[0]}) + $signed({{16{final_l[1][15]}}, final_l[1]}));
    wire signed [15:0] mix_r = scsp_clamp16(
        $signed({{16{final_r[0][15]}}, final_r[0]}) + $signed({{16{final_r[1][15]}}, final_r[1]}));

    (* ramstyle = "M20K, no_rw_check" *) logic [31:0] results [0:QUEUE_DEPTH-1];
    always_ff @(posedge clk) begin
        if (mix_done) results[mix_index] <= {mix_l, mix_r};
    end

    // Per-chip FM delay pipeline (5 slots) & noise LFSR
    logic signed [15:0] delaybuf   [0:1][0:SCSP_FM_DELAY-1];
    logic               delayvalid [0:1][0:SCSP_FM_DELAY-1];
    logic [2:0]         delayptr   [0:1];
    logic [5:0]         bufptr     [0:1];
    logic [16:0]        lfsr       [0:1];

    // -------------------------------------------------------------------------
    // M20K RAM instances (single write port + single read port each)
    // -------------------------------------------------------------------------
    // Dual even/odd slot register banks (512 x 16-bit each -> 2 words/cycle!)
    logic        sreg_e_we, sreg_o_we;
    logic [8:0]  sreg_waddr, sreg_e_raddr, sreg_o_raddr;
    logic [15:0] sreg_wdata, sreg_e_q, sreg_o_q;
    m3_scsp_sdpram #(.ADDR_W(9), .DATA_W(16)) u_sreg_e (.clk(clk), .we(sreg_e_we), .waddr(sreg_waddr), .wdata(sreg_wdata), .raddr(sreg_e_raddr), .rdata(sreg_e_q));
    m3_scsp_sdpram #(.ADDR_W(9), .DATA_W(16)) u_sreg_o (.clk(clk), .we(sreg_o_we), .waddr(sreg_waddr), .wdata(sreg_wdata), .raddr(sreg_o_raddr), .rdata(sreg_o_q));

    // Per-slot runtime state (64 entries)
    logic        st_we;
    logic [5:0]  st_waddr, st_raddr;
    logic [31:0] st_cur_wd, st_cur_q, st_nxt_wd, st_nxt_q;
    logic [39:0] st_misc_wd, st_misc_q;
    m3_scsp_sdpram #(.ADDR_W(6), .DATA_W(32)) u_st_cur  (.clk(clk), .we(st_we), .waddr(st_waddr), .wdata(st_cur_wd),  .raddr(st_raddr), .rdata(st_cur_q));
    m3_scsp_sdpram #(.ADDR_W(6), .DATA_W(32)) u_st_nxt  (.clk(clk), .we(st_we), .waddr(st_waddr), .wdata(st_nxt_wd),  .raddr(st_raddr), .rdata(st_nxt_q));
    m3_scsp_sdpram #(.ADDR_W(6), .DATA_W(40)) u_st_misc (.clk(clk), .we(st_we), .waddr(st_waddr), .wdata(st_misc_wd), .raddr(st_raddr), .rdata(st_misc_q));

    // Slot monitor shadow (64 x 11-bit)
    logic        mon_we;
    logic [5:0]  mon_waddr;
    logic [10:0] mon_wd;
    m3_scsp_sdpram #(.ADDR_W(6), .DATA_W(11), .RAM_STYLE("MLAB, no_rw_check")) u_mon (.clk(clk), .we(mon_we), .waddr(mon_waddr), .wdata(mon_wd), .raddr({mon_chip, mon_slot}), .rdata(mon_data));

    // Twin mirror FM ring buffers (128 x 16-bit each -> simultaneous MDXSL & MDYSL read!)
    logic        ring_we;
    logic [6:0]  ring_waddr, ring_x_raddr, ring_y_raddr;
    logic [15:0] ring_wd, ring_x_q, ring_y_q;
    m3_scsp_sdpram #(.ADDR_W(7), .DATA_W(16)) u_ring_x (.clk(clk), .we(ring_we), .waddr(ring_waddr), .wdata(ring_wd), .raddr(ring_x_raddr), .rdata(ring_x_q));
    m3_scsp_sdpram #(.ADDR_W(7), .DATA_W(16)) u_ring_y (.clk(clk), .we(ring_we), .waddr(ring_waddr), .wdata(ring_wd), .raddr(ring_y_raddr), .rdata(ring_y_q));

    // 1024x13-bit Q12 attenuation ROM (0 -> 4096, 1023 -> 0)
    (* romstyle = "M20K" *) logic [12:0] att_rom [0:1023];
    initial begin
        for (int i = 0; i < 1024; i++)
            att_rom[i] = scsp_att_rom_init(10'(i));
    end
    logic [9:0]  att_raddr;
    logic [12:0] att_rq;
    always_ff @(posedge clk) att_rq <= att_rom[att_raddr];

    // Slot register field decoders (from latched sr[0..11])
    wire        s_keyonb = sr[0][11];
    wire [1:0]  s_sbctl  = sr[0][10:9];
    wire [1:0]  s_ssctl  = sr[0][8:7];
    wire [1:0]  s_lpctl  = sr[0][6:5];
    wire        s_pcm8b  = sr[0][4];
    wire [19:0] s_sa     = {sr[0][3:0], sr[1]};
    wire [15:0] s_lsa    = sr[2];
    wire [15:0] s_lea    = sr[3];
    wire [4:0]  s_d2r    = sr[4][15:11];
    wire [4:0]  s_d1r    = sr[4][10:6];
    wire        s_eghold = sr[4][5];
    wire [4:0]  s_ar     = sr[4][4:0];
    wire        s_lpslnk = sr[5][14];
    wire [3:0]  s_krs    = sr[5][13:10];
    wire [4:0]  s_dl     = sr[5][9:5];
    wire [4:0]  s_rr     = sr[5][4:0];
    wire        s_stwinh = sr[6][9];
    wire        s_sdir   = sr[6][8];
    wire [7:0]  s_tl     = sr[6][7:0];
    wire [3:0]  s_mdl    = sr[7][15:12];
    wire [5:0]  s_mdxsl  = sr[7][11:6];
    wire [5:0]  s_mdysl  = sr[7][5:0];
    wire [3:0]  s_oct    = sr[8][14:11];
    wire [9:0]  s_fns    = sr[8][9:0];
    wire        s_lfore  = sr[9][15];
    wire [4:0]  s_lfof   = sr[9][14:10];
    wire [1:0]  s_plfows = sr[9][9:8];
    wire [2:0]  s_plfos  = sr[9][7:5];
    wire [1:0]  s_alfows = sr[9][4:3];
    wire [2:0]  s_alfos  = sr[9][2:0];
    wire [3:0]  s_isel   = sr[10][6:3];
    wire [2:0]  s_imxl   = sr[10][2:0];
    wire [2:0]  s_disdl  = sr[11][15:13];
    wire [4:0]  s_dipan  = sr[11][12:8];
    wire [2:0]  s_efsdl  = ef_sr11[7:5];
    wire [4:0]  s_efpan  = ef_sr11[4:0];

    wire [15:0] sb_xor   = {s_sbctl[1], {15{s_sbctl[0]}}};
    wire [9:0]  eg_lvl_c = (eg_state_r == EG_ATTACK && s_eghold) ? 10'd0 : eg_att_r;
    wire [7:0]  tl_eff_c = s_sdir ? 8'd0 : s_tl;

    // Helpers
    function automatic logic [4:0] calc_ks(input logic [3:0] krs, input logic [3:0] oct);
        int signed s;
        if (krs == 4'hF) begin
            calc_ks = 5'd0;
        end else begin
            s = int'(krs) + (int'(4'(oct ^ 4'd8)) - 8);
            if (s < 0)       calc_ks = 5'd0;
            else if (s > 15) calc_ks = 5'd15;
            else             calc_ks = 5'(s);
        end
    endfunction

    function automatic logic [9:0] pan_att(input logic [4:0] pan, input logic is_left);
        logic [3:0] mag;
        logic       atten_side;
        mag        = pan[3:0];
        atten_side = is_left ? !pan[4] : pan[4];
        if (!atten_side)       pan_att = 10'd0;
        else if (mag == 4'hF)  pan_att = 10'h3FF;
        else                   pan_att = {1'b0, mag, 5'd0};
    endfunction

    function automatic logic [9:0] sdl_att(input logic [2:0] sdl);
        if (sdl == 3'd0) sdl_att = 10'h3FF;
        else             sdl_att = {1'b0, (3'd7 - sdl), 6'd0};
    endfunction

    function automatic logic signed [15:0] decode_pcm(
        input logic [15:0] rdata,
        input logic        is8b,
        input logic        odd_byte,
        input logic [15:0] xval
    );
        logic [15:0] raw;
        if (is8b) raw = {odd_byte ? rdata[7:0] : rdata[15:8], 8'h00};
        else      raw = rdata;
        decode_pcm = $signed(raw ^ xval);
    endfunction

    // Current and interpolation neighbour share the loop arithmetic.
    // The final envelope clock adjusts the current address. The stack
    // clock adjusts the original neighbour using the updated direction.
    // SR0 is prefetched between these clocks, so hold the loop mode.
    logic [1:0]  loop_mode;
    wire [31:0] loop_addr = state == ST_SL_STACK ? nxt_addr_r : cur_addr_r;
    wire [17:0] loop_first = {2'd0, s_lsa};
    wire [17:0] loop_end = {2'd0, s_lea};
    wire past_start = loop_addr[31:14] >= loop_first;
    wire past_end = loop_addr[31:14] >= loop_end;
    wire before_start = !past_start || loop_addr[31];
    logic [17:0] loop_offset;
    logic reflect, loop_back, loop_active;
    always_comb begin
        loop_offset = 18'd0;
        reflect     = 1'b0;
        loop_back   = back_r;
        loop_active = active_r;
        unique case (loop_mode)
            2'd0: if (past_start && past_end) loop_active = 1'b0;
            2'd1: if (past_end) loop_offset = loop_first - loop_end;
            2'd2: begin
                if (past_start && !back_r) begin
                    loop_offset = loop_end + loop_first;
                    reflect = 1'b1;
                    loop_back = 1'b1;
                end else if (before_start && back_r) begin
                    loop_offset = loop_end - loop_first;
                end
            end
            default: begin
                if (past_end) begin
                    loop_offset = loop_end << 1;
                    reflect = 1'b1;
                    loop_back = 1'b1;
                end else if (before_start && back_r) begin
                    loop_offset = loop_first << 1;
                    reflect = 1'b1;
                    loop_back = 1'b0;
                end
            end
        endcase
    end
    // Translate or reflect the full Q18.14 value, including any borrow
    // from the fraction on a direction change. Arithmetic wraps at 32 bits.
    wire [31:0] loop_result = {loop_offset, 14'd0} + (loop_addr ^ {32{reflect}}) + 32'(reflect);

    // Hoisted temporaries
    logic [2:0]         sreg_pair_ld;
    logic [15:0]        cpu_sreg_old;
    logic [15:0]        cpu_sreg_merged;
    logic [15:0]        cpu_ring_merged;
    logic [2:0]         oldest_p_c;
    logic [2:0]         next_dp_c;
    logic [31:0]        step_c;
    logic [10:0]        fns_plfo_c;
    logic signed [16:0] fm_sum_c;
    logic signed [31:0] fm_shf_c;
    logic signed [31:0] interp_num_c;
    logic signed [24:0] att_lhs, channel_l, channel_r, channel_sum;
    logic signed [38:0] att_product, mvol_product_r;
    logic signed [31:0] att_mul_c;
    wire effect = state == ST_EF_L || state == ST_EF_R;
    wire master = state == ST_MVOL_0 || state == ST_MVOL_1;
    wire channel_chip = master ? state == ST_MVOL_1 : effect ? ef_loop_chip : cur_chip;
    wire channel_right = state == ST_SL_DIR_R || state == ST_EF_R;
    logic signed [15:0] mvol_clamp_l_c;
    logic signed [15:0] mvol_clamp_r_c;

    always_comb begin
        // Fetch sr[6..7] first (ld_idx==0) so inactive slots can fast-skip
        // directly to ST_SL_STORE with s_stwinh (sr[6][9]) already loaded.
        unique case (ld_idx)
            3'd0:    sreg_pair_ld = 3'd3; // sr[6], sr[7]
            3'd1:    sreg_pair_ld = prefetched ? 3'd5 : 3'd0;
            3'd2:    sreg_pair_ld = 3'd1; // sr[2], sr[3]
            3'd3:    sreg_pair_ld = 3'd2; // sr[4], sr[5]
            3'd4:    sreg_pair_ld = 3'd4; // sr[8], sr[9]
            default: sreg_pair_ld = 3'd5; // sr[10], sr[11]
        endcase
        cpu_sreg_old    = cpu_addr_l[1] ? sreg_o_q : sreg_e_q;
        cpu_sreg_merged = {cpu_be_l[1] ? cpu_wdata_l[15:8] : cpu_sreg_old[15:8],
                           cpu_be_l[0] ? cpu_wdata_l[7:0]  : cpu_sreg_old[7:0]};
        cpu_ring_merged = {cpu_be_l[1] ? cpu_wdata_l[15:8] : ring_x_q[15:8],
                           cpu_be_l[0] ? cpu_wdata_l[7:0]  : ring_x_q[7:0]};
        oldest_p_c      = (delayptr[cur_chip] == 3'd4) ? 3'd0 : (delayptr[cur_chip] + 3'd1);
        next_dp_c       = oldest_p_c;

        fns_plfo_c   = 11'({1'b0, 1'b1, s_fns}) + plfo_r[10:0];
        step_c       = ({21'd0, fns_plfo_c} << (s_oct ^ 4'd8)) >> 4;
        fm_sum_c     = $signed({ring_x_q[15], ring_x_q}) + $signed({ring_y_q[15], ring_y_q});
        fm_shf_c     = $signed({{16{fm_sum_c[16]}}, fm_sum_c[16:1]}) <<< 10;
        interp_num_c = 32'($signed(pcm_p1) * $signed({1'b0, 15'd16384 - {1'b0, cur_addr_r[13:0]}})
                         + $signed(pcm_p2) * $signed({2'b00, cur_addr_r[13:0]}));

        // A slot or effect contributes to one channel per clock. Both
        // channels still sample the same master gain on the same edge.
        // The left master product reuses the idle attenuation multiplier.
        channel_l = out_l[channel_chip];
        channel_r = out_r[channel_chip];
        if (master) att_lhs = channel_l;
        else if (effect) att_lhs = 25'(ef_val_lat);
        else if (state == ST_SL_ATT_EG) att_lhs = 25'(smp_raw_r);
        else att_lhs = 25'(smp_eg_r);
        att_product = att_lhs * $signed({1'b0, att_rq});
        att_mul_c = att_product[31:0];
        channel_sum = (channel_right ? channel_r : channel_l) + $signed(att_product[34:10]);

        mvol_product_r = channel_r * $signed({1'b0, att_rq});
        mvol_clamp_l_c = scsp_clamp16(32'($signed(att_product[38:14])));
        mvol_clamp_r_c = scsp_clamp16(32'($signed(mvol_product_r[38:14])));
    end

    // Fetch the next slot a pair at a time. Latch each pair on or
    // after its last use for the current slot. The first slot and any
    // slot after a skipped one use the ordinary load sequence.
    wire [5:0] next_slot = cur_slot + 6'd1;

    // Read address muxes (1 read port per M20K)
    always_comb begin
        sreg_e_raddr = {cur_slot, sreg_pair_ld};
        sreg_o_raddr = {cur_slot, sreg_pair_ld};
        st_raddr     = cur_slot;
        ring_x_raddr = {cur_chip, 6'(bufptr[cur_chip] + s_mdxsl)};
        ring_y_raddr = {cur_chip, 6'(bufptr[cur_chip] + s_mdysl)};

        if (state == ST_IDLE && reg_req && !cpu_ready_q) begin
            sreg_e_raddr = {reg_chip, reg_addr[9:2]};
            sreg_o_raddr = {reg_chip, reg_addr[9:2]};
            ring_x_raddr = {reg_chip, reg_addr[6:1]};
        end else if (state == ST_KEX_RD) begin
            st_raddr = {kex_chip, kex_slot};
            case (kex_word)
                2'd0:    begin sreg_e_raddr = {kex_chip, kex_slot, 3'd0}; sreg_o_raddr = {kex_chip, kex_slot, 3'd0}; end
                2'd1:    begin sreg_e_raddr = {kex_chip, kex_slot, 3'd2}; sreg_o_raddr = {kex_chip, kex_slot, 3'd2}; end
                default: begin sreg_e_raddr = {kex_chip, kex_slot, 3'd4}; sreg_o_raddr = {kex_chip, kex_slot, 3'd4}; end
            endcase
        end else if (state == ST_SL_FM_RD || state == ST_SL_MEM1 || state == ST_SL_MEM2) begin
            sreg_e_raddr = {next_slot, 3'd4}; // pitch and LFO for INTERP
            sreg_o_raddr = sreg_e_raddr;
        end else if (state == ST_SL_INTERP || state == ST_SL_ATT_EG) begin
            // Repeat pair 0 if attenuation takes two cycles.
            sreg_e_raddr = {next_slot, 2'd0, state == ST_SL_ATT_EG && att_wait};
            sreg_o_raddr = sreg_e_raddr;
        end else if (state == ST_SL_STACK || state == ST_SL_MIXS ||
                     state == ST_SL_DIR_L || state == ST_SL_DIR_R) begin
            // With or without effects and direct output, pair 2 is
            // ready at STORE, the last use of the current EGHOLD.
            st_raddr     = next_slot;
            sreg_e_raddr = {next_slot, 3'd2};
            sreg_o_raddr = sreg_e_raddr;
        end else if (state == ST_SL_STORE) begin
            // The state RAM write still targets cur_slot. Begin the next
            // slot's state and STWINH reads on the independent read ports.
            st_raddr     = next_slot;
            sreg_e_raddr = {st_raddr, 3'd3};
            sreg_o_raddr = {st_raddr, 3'd3};
        end else if (state == ST_EF_RD) begin
            sreg_o_raddr = {ef_loop_chip, 1'b0, ef_loop_idx, 3'd5}; // word 11
        end
    end

    // Write port muxes (1 write port per M20K — eliminates Warning 14496)
    logic [4:0] kex_ks_c;
    logic [9:0] kex_start_att_c;
    always_comb begin
        kex_ks_c        = calc_ks(kex_r5[13:10], kex_r8[14:11]);
        kex_start_att_c = (({1'b0, kex_r4[4:0]} + {1'b0, kex_ks_c}) >= 6'd32) ? 10'd0 : 10'h280;

        sreg_e_we  = 1'b0;
        sreg_o_we  = 1'b0;
        sreg_waddr = {cpu_chip_l, cpu_addr_l[9:2]};
        sreg_wdata = ((cpu_addr_l[4:1] == 4'd0) && cpu_be_l[1] && cpu_wdata_l[12])
                     ? (cpu_sreg_merged & 16'hEFFF) : cpu_sreg_merged;
        if (state == ST_CPU_WR && !cpu_is_ring_l) begin
            if (cpu_addr_l[1]) sreg_o_we = 1'b1;
            else               sreg_e_we = 1'b1;
        end

        st_we      = 1'b0;
        st_waddr   = cur_slot;
        st_cur_wd  = cur_addr_r;
        st_nxt_wd  = nxt_addr_r;
        st_misc_wd = {active_r, back_r, eg_state_r, eg_att_r, lfo_cnt_r, lfo_tcnt_r, 2'd0};
        if (state == ST_INIT && !init_idx[6]) begin
            st_we      = 1'b1;
            st_waddr   = init_idx[5:0];
            st_cur_wd  = 32'd0;
            st_nxt_wd  = 32'd0;
            st_misc_wd = {1'b0, 1'b0, EG_RELEASE, 10'h3FF, 8'd0, 16'd1, 2'd0};
        end else if (state == ST_KEX_EVAL) begin
            st_waddr = {kex_chip, kex_slot};
            if (kex_r0[11]) begin
                if (kex_misc[37:36] == EG_RELEASE) begin
                    st_we      = 1'b1;
                    st_cur_wd  = 32'd0;
                    st_nxt_wd  = 32'h0000_4000;
                    st_misc_wd = {1'b1, 1'b0, EG_ATTACK, kex_start_att_c, kex_misc[25:0]};
                end
            end else begin
                st_we      = 1'b1;
                st_cur_wd  = st_cur_q;
                st_nxt_wd  = st_nxt_q;
                st_misc_wd = {kex_misc[39:38], EG_RELEASE, kex_misc[35:0]};
            end
        end else if (state == ST_SL_STORE) begin
            st_we = 1'b1;
        end

        mon_we    = 1'b0;
        mon_waddr = cur_slot;
        mon_wd    = {cur_addr_r[29:26], eg_state_r, eg_lvl_c[9:5]};
        if (state == ST_INIT && !init_idx[6]) begin
            mon_we    = 1'b1;
            mon_waddr = init_idx[5:0];
            mon_wd    = {4'd0, EG_RELEASE, 5'h1F};
        end else if (state == ST_SL_STORE) begin
            mon_we = 1'b1;
        end

        ring_we    = 1'b0;
        ring_waddr = init_idx;
        ring_wd    = 16'd0;
        if (state == ST_INIT) begin
            ring_we    = 1'b1;
            ring_waddr = init_idx;
            ring_wd    = 16'd0;
        end else if (state == ST_CPU_WR && cpu_is_ring_l) begin
            ring_we    = 1'b1;
            ring_waddr = {cpu_chip_l, cpu_addr_l[6:1]};
            ring_wd    = cpu_ring_merged;
        end else if (state == ST_SL_STORE && delayvalid[cur_chip][oldest_p_c]) begin
            ring_we    = 1'b1;
            ring_waddr = {cur_chip, 6'(bufptr[cur_chip] + 6'd60)};
            ring_wd    = delaybuf[cur_chip][oldest_p_c];
        end
    end

    // Feed the synchronous LUT one operation ahead. Once EG is valid
    // the same multiplier consumes one gain per clock, including when
    // the slot bypasses MIXS. EF word 11 arrives on the second RD cycle.
    wire [9:0] direct_att = scsp_add_att({tl_eff_c, 2'b00}, sdl_att(s_disdl));
    wire [9:0] direct_l_att = scsp_add_att(direct_att, pan_att(s_dipan, 1'b1));
    always_comb begin
        att_raddr = 10'd0;
        unique case (state)
            ST_SL_ATT_EG: att_raddr = att_wait ? {tl_eff_c, 2'b00} : scsp_add_att(eg_lvl_c, alfo_r);
            ST_SL_STACK:  att_raddr = s_imxl == 3'd0 ? direct_l_att :
                                      scsp_add_att({tl_eff_c, 2'b00}, sdl_att(s_imxl));
            ST_SL_MIXS:   att_raddr = direct_l_att;
            ST_SL_DIR_L:  att_raddr = scsp_add_att(direct_att, pan_att(s_dipan, 1'b0));
            ST_EF_RD:     att_raddr = scsp_add_att(sdl_att(sreg_o_q[7:5]), pan_att(sreg_o_q[4:0], 1'b1));
            ST_EF_L:      att_raddr = scsp_add_att(sdl_att(s_efsdl), pan_att(s_efpan, 1'b0));
            ST_MVOL_0:    att_raddr = (mvol[0] == 4'd0) ? 10'h3FF : {1'b0, (4'd15 - mvol[0]), 5'd0};
            ST_MVOL_1:    att_raddr = (mvol[1] == 4'd0) ? 10'h3FF : {1'b0, (4'd15 - mvol[1]), 5'd0};
            default:      att_raddr = 10'd0;
        endcase
    end

    assign ef_chip     = ef_loop_chip;
    assign ef_sel      = ef_loop_idx;
    assign dsp_rbl_out = dsp_rbl[dsp_chip];
    assign dsp_rbp_out = dsp_rbp[dsp_chip];

    // Main sequential FSM
    always_ff @(posedge clk) begin
        dsp_start   <= 1'b0;
        mixs_we     <= 1'b0;
        audio_valid <= 1'b0;
        cpu_ready_q <= 1'b0;

        if (rst) begin
            state            <= ST_INIT;
            init_idx         <= 7'd0;
            pending          <= '0;
            primed           <= 1'b0;
            prefetched       <= 1'b0;
            play_index       <= '0;
            mix_index        <= '0;
            cur_sc           <= 32'd0;
            cur_scxc         <= 32'd0;
            cur_slot         <= 6'd0;
            cur_chip         <= 1'b0;
            ld_idx           <= 3'd0;
            active_r         <= 1'b0;
            back_r           <= 1'b0;
            eg_state_r       <= EG_RELEASE;
            eg_att_r         <= 10'h3FF;
            lfo_cnt_r        <= 8'd0;
            lfo_tcnt_r       <= 16'd1;
            cur_addr_r       <= 32'd0;
            nxt_addr_r       <= 32'd0;
            plfo_r           <= 16'sd0;
            alfo_r           <= 10'd0;
            noise_r          <= 16'd0;
            mem_baddr1       <= 20'd0;
            mem_baddr2       <= 20'd0;
            pcm_p1           <= 16'sd0;
            pcm_p2           <= 16'sd0;
            smp_raw_r        <= 16'sd0;
            smp_eg_r         <= 16'sd0;
            stack_val_r      <= 16'sd0;
            att_wait         <= 1'b0;
            mem_req          <= 1'b0;
            mem_chip         <= 1'b0;
            mem_addr         <= 19'd0;
            dsp_chip         <= 1'b0;
            mixs_chip        <= 1'b0;
            mixs_sel         <= 4'd0;
            mixs_add         <= 20'sd0;
            ef_loop_chip     <= 1'b0;
            ef_loop_idx      <= 4'd0;
            ef_sr11          <= 16'd0;
            ef_val_lat       <= 16'sd0;
            audio_left       <= 16'sd0;
            audio_right      <= 16'sd0;
            dbg_active_slots <= 7'd0;
            dbg_peak_l       <= 16'd0;
            dbg_peak_r       <= 16'd0;
            dbg_overruns     <= 16'd0;
            active_cnt       <= 7'd0;
            cpu_chip_l       <= 1'b0;
            cpu_is_ring_l    <= 1'b0;
            cpu_we_l         <= 1'b0;
            cpu_addr_l       <= 9'd0;
            cpu_be_l         <= 2'b00;
            cpu_wdata_l      <= 16'd0;
            cpu_rdata_q      <= 16'd0;
            kex_chip         <= 1'b0;
            kex_slot         <= 5'd0;
            kex_word         <= 2'd0;
            kex_r0           <= 16'd0;
            kex_r4           <= 16'd0;
            kex_r5           <= 16'd0;
            kex_r8           <= 16'd0;
            kex_misc         <= 40'd0;
            for (int c = 0; c < 2; c++) begin
                out_l[c]    <= 25'sd0;
                out_r[c]    <= 25'sd0;
                final_l[c]  <= 16'sd0;
                final_r[c]  <= 16'sd0;
                delayptr[c] <= 3'd0;
                bufptr[c]   <= 6'd0;
                lfsr[c]     <= 17'd1;
                for (int d = 0; d < SCSP_FM_DELAY; d++) begin
                    delaybuf[c][d]   <= 16'sd0;
                    delayvalid[c][d] <= 1'b0;
                end
            end
            for (int w = 0; w < 12; w++) sr[w] <= 16'd0;
        end else begin
            case ({accept_tick, mix_done})
                2'b10: pending <= pending + 1'b1;
                2'b01: pending <= pending - 1'b1;
                default: ;
            endcase
            if (mix_done) mix_index <= mix_index + 1'b1;
            if (accept_tick) begin
                play_index <= play_index + 1'b1;
                if (&play_index) primed <= 1'b1;
                if (primed) begin
                    // If the last possible completion is on the play
                    // edge, don't depend on RAM read-during-write mode.
                    {audio_left, audio_right} <= queue_empty ? {mix_l, mix_r} : results[play_index];
                    audio_valid <= 1'b1;
                end
            end else if (sample_tick && dbg_overruns != 16'hFFFF) begin
                // Hold the last pair without claiming a fresh sample.
                dbg_overruns <= dbg_overruns + 16'd1;
            end

            unique case (state)
                ST_INIT: begin
                    if (init_idx == 7'd127) state <= ST_IDLE;
                    else                    init_idx <= init_idx + 7'd1;
                end

                ST_IDLE: begin
                    mem_req <= 1'b0;
                    if (reg_req && !cpu_ready_q) begin
                        cpu_chip_l    <= reg_chip;
                        cpu_is_ring_l <= reg_is_ring;
                        cpu_we_l      <= reg_we;
                        cpu_addr_l    <= reg_addr;
                        cpu_be_l      <= reg_be;
                        cpu_wdata_l   <= reg_wdata;
                        state         <= reg_we ? ST_CPU_WR : ST_CPU_RD;
                    end else if (pending != 0) begin
                        // Keep the envelope clock fixed while both chips
                        // process this sample, even if a later tick arrives.
                        cur_sc      <= oldest_tick;
                        out_l[0]    <= 25'sd0;
                        out_r[0]    <= 25'sd0;
                        out_l[1]    <= 25'sd0;
                        out_r[1]    <= 25'sd0;
                        active_cnt  <= 7'd0;
                        cur_slot    <= 6'd0;
                        cur_chip    <= 1'b0;
                        prefetched  <= 1'b0;
                        ld_idx      <= 3'd0;
                        state       <= ST_SL_LD;
                    end
                end

                ST_CPU_RD: begin
                    cpu_rdata_q <= cpu_is_ring_l ? ring_x_q : cpu_sreg_old;
                    cpu_ready_q <= 1'b1;
                    state       <= ST_IDLE;
                end

                ST_CPU_WR: begin
                    if (!cpu_is_ring_l && (cpu_addr_l[4:1] == 4'd0) && cpu_be_l[1] && cpu_wdata_l[12]) begin
                        // KEYONEX self-clears and runs a 32-slot scan
                        kex_chip <= cpu_chip_l;
                        kex_slot <= 5'd0;
                        kex_word <= 2'd0;
                        state    <= ST_KEX_RD;
                    end else begin
                        cpu_ready_q <= 1'b1;
                        state       <= ST_IDLE;
                    end
                end

                ST_KEX_RD: begin
                    if (kex_word == 2'd0) begin
                        kex_word <= 2'd1;
                    end else if (kex_word == 2'd1) begin
                        kex_r0   <= sreg_e_q;
                        kex_misc <= st_misc_q;
                        kex_word <= 2'd2;
                    end else if (kex_word == 2'd2) begin
                        kex_r4   <= sreg_e_q;
                        kex_r5   <= sreg_o_q;
                        kex_word <= 2'd3;
                    end else begin
                        kex_r8 <= sreg_e_q;
                        state  <= ST_KEX_EVAL;
                    end
                end

                ST_KEX_EVAL: begin
                    if (kex_slot == 5'd31) begin
                        cpu_ready_q <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        kex_slot <= kex_slot + 5'd1;
                        kex_word <= 2'd0;
                        state    <= ST_KEX_RD;
                    end
                end

                ST_SL_LD: begin
                    prefetched <= 1'b0;
                    cur_scxc <= (cur_sc ^ (cur_sc - 32'd1)) & (cur_sc ^ 32'd1);
                    // Pipelined dual-bank load: sr[6..7] arrives at ld_idx==1 alongside
                    // st_misc_q, letting inactive slots skip straight to ST_SL_STORE.
                    unique case (ld_idx)
                        3'd1: begin sr[6]  <= sreg_e_q; sr[7]  <= sreg_o_q; end
                        3'd2: begin sr[0]  <= sreg_e_q; sr[1]  <= sreg_o_q; end
                        3'd3: begin sr[2]  <= sreg_e_q; sr[3]  <= sreg_o_q; end
                        3'd4: begin sr[4]  <= sreg_e_q; sr[5]  <= sreg_o_q; end
                        3'd5: begin sr[8]  <= sreg_e_q; sr[9]  <= sreg_o_q; end
                        default: ;
                    endcase
                    if (ld_idx == 3'd1 && !st_misc_q[39]) begin
                        cur_addr_r     <= st_cur_q;
                        nxt_addr_r     <= st_nxt_q;
                        active_r       <= 1'b0;
                        back_r         <= st_misc_q[38];
                        eg_state_r     <= st_misc_q[37:36];
                        eg_att_r       <= st_misc_q[35:26];
                        lfo_cnt_r      <= st_misc_q[25:18];
                        lfo_tcnt_r     <= st_misc_q[17:2];
                        lfsr[cur_chip] <= scsp_lfsr_next(lfsr[cur_chip]);
                        stack_val_r    <= 16'sd0;
                        state          <= ST_SL_STORE;
                    end else if (prefetched || ld_idx == 3'd5) begin
                        cur_addr_r <= st_cur_q;
                        nxt_addr_r <= st_nxt_q;
                        active_r   <= st_misc_q[39];
                        back_r     <= st_misc_q[38];
                        eg_state_r <= st_misc_q[37:36];
                        eg_att_r   <= st_misc_q[35:26];
                        lfo_cnt_r  <= st_misc_q[25:18];
                        lfo_tcnt_r <= st_misc_q[17:2];
                        state      <= ST_SL_EG_LFO;
                    end else begin
                        ld_idx <= ld_idx + 3'd1;
                    end
                end

                ST_SL_EG_LFO: begin
                    logic        act_n;
                    logic [1:0]  egs_n;
                    logic [9:0]  ega_n;
                    logic [4:0]  rate_ns, ks, rate;
                    logic [5:0]  rate_sum;
                    logic [4:0]  rate_min18, rate_wbt, ermaxo;
                    logic        shf_adj, eg_clk;
                    logic [2:0]  srac;
                    logic signed [11:0] inc_b, inc_s;
                    logic signed [12:0] new_lvl;
                    logic [7:0]  lcnt_n;
                    logic [15:0] ltcnt_n;
                    logic [16:0] lfsr_n;

                    // MIXS and direct gains are only used after the envelope.
                    sr[10] <= sreg_e_q;
                    sr[11] <= sreg_o_q;

                    act_n = (eg_att_r >= 10'h3C0) ? 1'b0 : active_r;

                    unique case (eg_state_r)
                        EG_ATTACK: rate_ns = s_ar;
                        EG_DECAY1: rate_ns = s_d1r;
                        EG_DECAY2: rate_ns = s_d2r;
                        default:   rate_ns = s_rr;
                    endcase
                    ks         = calc_ks(s_krs, s_oct);
                    rate_sum   = {1'b0, rate_ns} + {1'b0, ks};
                    rate       = (rate_sum > 6'd31) ? 5'd31 : rate_sum[4:0];
                    rate_min18 = (rate > 5'd24) ? 5'd24 : rate;
                    rate_wbt   = (5'd24 - rate_min18) >> 1;
                    shf_adj    = (rate < 5'd24) && rate[0];
                    eg_clk     = ((((cur_scxc | (shf_adj ? (cur_scxc >> 1) : 32'd0)) >> (rate_wbt + {4'd0, shf_adj})) & 32'd1) != 32'd0)
                                 && (rate_ns != 5'd0)
                                 && !(eg_state_r == EG_ATTACK && rate_sum >= 6'd32);
                    ermaxo     = (rate < 5'd24) ? 5'd24 : ((rate > 5'd30) ? 5'd30 : rate);
                    srac       = 3'((6'd32 - {1'b0, ermaxo}) >> 1) + ((ermaxo[0] && ((cur_sc >> (rate_wbt + 5'd1)) & 32'd1) != 0) ? 3'd1 : 3'd0);
                    inc_b      = (eg_state_r == EG_ATTACK) ? ~{2'b00, eg_att_r} : 12'sd16;
                    inc_s      = inc_b >>> srac;
                    new_lvl    = $signed({3'b000, eg_att_r}) + $signed({inc_s[11], inc_s});
                    ega_n      = eg_clk ? (new_lvl < 13'sd0 ? 10'd0 : (new_lvl > 13'sd1023 ? 10'h3FF : new_lvl[9:0])) : eg_att_r;
                    egs_n      = eg_state_r;
                    if (eg_state_r == EG_DECAY1 && (eg_att_r[9:5] == s_dl))
                        egs_n = EG_DECAY2;
                    else if (eg_state_r == EG_ATTACK && !s_lpslnk && eg_att_r == 10'd0)
                        egs_n = EG_DECAY1;

                    plfo_r  <= scsp_plfo(lfo_cnt_r, s_plfows, s_plfos, s_fns, lfsr[cur_chip]);
                    noise_r <= {lfsr[cur_chip][7:0], 8'h00};
                    if (lfo_tcnt_r <= 16'd1) begin
                        lcnt_n  = lfo_cnt_r + 8'd1;
                        ltcnt_n = scsp_lfo_period(s_lfof);
                    end else begin
                        lcnt_n  = lfo_cnt_r;
                        ltcnt_n = lfo_tcnt_r - 16'd1;
                    end
                    if (s_lfore) lcnt_n = 8'd0;
                    lfsr_n         = scsp_lfsr_next(lfsr[cur_chip]);
                    lfsr[cur_chip] <= lfsr_n;
                    alfo_r         <= scsp_alfo(lcnt_n, s_alfows, s_alfos, lfsr_n);

                    active_r    <= act_n;
                    eg_state_r  <= egs_n;
                    eg_att_r    <= ega_n;
                    lfo_cnt_r   <= lcnt_n;
                    lfo_tcnt_r  <= ltcnt_n;
                    stack_val_r <= 16'sd0;

                    if (act_n) begin
                        active_cnt <= active_cnt + 7'd1;
                        state      <= ST_SL_FM_RD; // ring_x_q/ring_y_q already valid!
                    end else begin
                        state      <= ST_SL_STORE;
                    end
                end

                ST_SL_FM_RD: begin
                    logic signed [10:0] fms;
                    logic [19:0] start_b, b1, b2;
                    if (s_mdl >= 4'd5) begin
                        logic signed [31:0] s2;
                        s2  = fm_shf_c >>> (5'd25 - {1'b0, s_mdl});
                        fms = $signed(s2[10:0]);
                    end else begin
                        fms = 11'sd0;
                    end
                    start_b = s_pcm8b ? s_sa : {s_sa[19:1], 1'b0};
                    if (s_pcm8b) begin
                        b1 = start_b + {2'b00, cur_addr_r[31:14]} + {{9{fms[10]}}, fms};
                        b2 = start_b + {2'b00, nxt_addr_r[31:14]} + {{9{fms[10]}}, fms};
                    end else begin
                        b1 = start_b + {1'b0, cur_addr_r[31:14], 1'b0} + {{8{fms[10]}}, fms, 1'b0};
                        b2 = start_b + {1'b0, nxt_addr_r[31:14], 1'b0} + {{8{fms[10]}}, fms, 1'b0};
                        b1[0] = 1'b0;
                        b2[0] = 1'b0;
                    end
                    mem_baddr1 <= b1;
                    mem_baddr2 <= b2;
                    if (s_ssctl == 2'd0) begin
                        mem_req  <= 1'b1;
                        mem_chip <= cur_chip;
                        mem_addr <= b1[19:1];
                        state    <= ST_SL_MEM1;
                    end else if (s_ssctl == 2'd1) begin
                        smp_raw_r <= $signed(noise_r ^ sb_xor);
                        state     <= ST_SL_INTERP;
                    end else begin
                        smp_raw_r <= $signed(sb_xor);
                        state     <= ST_SL_INTERP;
                    end
                end

                ST_SL_MEM1: begin
                    if (mem_ack) begin
                        pcm_p1 <= decode_pcm(mem_rdata, s_pcm8b, mem_baddr1[0], sb_xor);
                        // At an integer position the neighbour has zero weight.
                        if (cur_addr_r[13:0] == 0 || mem_baddr1[19:1] == mem_baddr2[19:1]) begin
                            mem_req <= 1'b0;
                            pcm_p2  <= decode_pcm(mem_rdata, s_pcm8b, mem_baddr2[0], sb_xor);
                            state   <= ST_SL_INTERP;
                        end else begin
                            mem_req  <= 1'b1;
                            mem_chip <= cur_chip;
                            mem_addr <= mem_baddr2[19:1];
                            state    <= ST_SL_MEM2;
                        end
                    end
                end

                ST_SL_MEM2: begin
                    if (mem_ack) begin
                        mem_req <= 1'b0;
                        pcm_p2  <= decode_pcm(mem_rdata, s_pcm8b, mem_baddr2[0], sb_xor);
                        state   <= ST_SL_INTERP;
                    end
                end

                ST_SL_INTERP: begin
                    logic [31:0] ca;
                    sr[8] <= sreg_e_q;
                    sr[9] <= sreg_o_q;
                    if (s_ssctl == 2'd0)
                        smp_raw_r <= $signed(interp_num_c[29:14]);
                    ca  = back_r ? (cur_addr_r - step_c) : (cur_addr_r + step_c);
                    if (ca[31:14] >= {2'b00, s_lsa} && !back_r && s_lpslnk && eg_state_r == EG_ATTACK)
                        eg_state_r <= EG_DECAY1;
                    cur_addr_r <= ca;
                    nxt_addr_r <= ca + 32'h0000_4000;
                    loop_mode  <= s_lpctl;
                    // SDIR bypasses EG. Issue the stack gain immediately.
                    att_wait   <= s_sdir;
                    state      <= ST_SL_ATT_EG;
                end

                ST_SL_ATT_EG: begin
                    if (!att_wait) begin
                        att_wait <= 1'b1;
                    end else begin
                        att_wait <= 1'b0;
                        cur_addr_r <= loop_result;
                        back_r     <= loop_back;
                        active_r   <= loop_active;
                        sr[0] <= sreg_e_q;
                        sr[1] <= sreg_o_q;
                        smp_eg_r <= s_sdir ? smp_raw_r : $signed(att_mul_c[27:12]);
                        state    <= ST_SL_STACK;
                    end
                end

                ST_SL_STACK: begin
                    nxt_addr_r <= loop_result;
                    back_r     <= loop_back;
                    active_r   <= loop_active;
                    sr[2] <= sreg_e_q;
                    sr[3] <= sreg_o_q;
                    prefetched <= 1'b1;
                    stack_val_r <= scsp_clamp16(att_mul_c >>> 12);
                    state       <= (s_imxl != 3'd0) ? ST_SL_MIXS :
                                   (s_disdl != 3'd0) ? ST_SL_DIR_L : ST_SL_STORE;
                end

                ST_SL_MIXS: begin
                    if (s_imxl != 3'd0) begin
                        mixs_we   <= 1'b1;
                        mixs_chip <= cur_chip;
                        mixs_sel  <= s_isel;
                        mixs_add  <= att_mul_c[27:8];
                    end
                    state <= (s_disdl != 3'd0) ? ST_SL_DIR_L : ST_SL_STORE;
                end

                ST_SL_DIR_L: begin
                    if (s_disdl != 3'd0)
                        out_l[cur_chip] <= channel_sum;
                    state <= ST_SL_DIR_R;
                end

                ST_SL_DIR_R: begin
                    if (s_disdl != 3'd0)
                        out_r[cur_chip] <= channel_sum;
                    state <= ST_SL_STORE;
                end

                ST_SL_STORE: begin
                    // A skipped slot does not load its envelope. Preserve
                    // the monitor's held EGHOLD until the next active slot.
                    if (prefetched && st_misc_q[39] && cur_slot != 6'd63) begin
                        sr[4] <= sreg_e_q;
                        sr[5] <= sreg_o_q;
                    end
                    // st_* / mon / ringbuf writes handled by single-port write muxes
                    delaybuf[cur_chip][delayptr[cur_chip]]   <= stack_val_r;
                    delayvalid[cur_chip][delayptr[cur_chip]] <= !s_stwinh;
                    delayptr[cur_chip] <= next_dp_c;
                    bufptr[cur_chip]   <= bufptr[cur_chip] + 6'd1;

                    if (cur_slot == 6'd63) begin
                        dsp_start <= 1'b1;
                        dsp_chip  <= 1'b0;
                        state     <= ST_DSP0_WAIT;
                    end else begin
                        cur_slot <= next_slot;
                        cur_chip <= (cur_slot == 6'd31) ? 1'b1 : cur_chip;
                        ld_idx   <= 3'd1;
                        state    <= ST_SL_LD;
                    end
                end

                ST_DSP0_WAIT: begin
                    if (dsp_done) begin
                        dsp_start <= 1'b1;
                        dsp_chip  <= 1'b1;
                        state     <= ST_DSP1_WAIT;
                    end
                end

                ST_DSP1_WAIT: begin
                    if (dsp_done) begin
                        ef_loop_chip <= 1'b0;
                        ef_loop_idx  <= 4'd0;
                        att_wait     <= 1'b0;
                        state        <= ST_EF_RD;
                    end
                end

                ST_EF_RD: begin
                    if (!att_wait) begin
                        att_wait <= 1'b1;
                    end else begin
                        att_wait <= 1'b0;
                        if (sreg_o_q[7:5] == 3'd0) begin
                            // Skip empty EFREG channel
                            if (ef_loop_idx == 4'd15) begin
                                if (ef_loop_chip == 1'b0) begin
                                    ef_loop_chip <= 1'b1;
                                    ef_loop_idx  <= 4'd0;
                                end else begin
                                    state <= ST_MVOL_0;
                                end
                            end else begin
                                ef_loop_idx <= ef_loop_idx + 4'd1;
                            end
                        end else begin
                            ef_sr11    <= sreg_o_q;
                            ef_val_lat <= $signed(ef_val);
                            state      <= ST_EF_L;
                        end
                    end
                end

                ST_EF_L: begin
                    out_l[ef_loop_chip] <= channel_sum;
                    state <= ST_EF_R;
                end

                ST_EF_R: begin
                    out_r[ef_loop_chip] <= channel_sum;
                    if (ef_loop_idx == 4'd15) begin
                        if (ef_loop_chip == 1'b0) begin
                            ef_loop_chip <= 1'b1;
                            ef_loop_idx  <= 4'd0;
                            state        <= ST_EF_RD;
                        end else begin
                            state <= ST_MVOL_0;
                        end
                    end else begin
                        ef_loop_idx <= ef_loop_idx + 4'd1;
                        state       <= ST_EF_RD;
                    end
                end

                ST_MVOL_0: begin
                    if (!att_wait) begin
                        att_wait <= 1'b1;
                    end else begin
                        att_wait   <= 1'b0;
                        final_l[0] <= mvol_clamp_l_c;
                        final_r[0] <= mvol_clamp_r_c;
                        state      <= ST_MVOL_1;
                    end
                end

                ST_MVOL_1: begin
                    if (!att_wait) begin
                        att_wait <= 1'b1;
                    end else begin
                        att_wait   <= 1'b0;
                        final_l[1] <= mvol_clamp_l_c;
                        final_r[1] <= mvol_clamp_r_c;
                        state      <= ST_OUTPUT;
                    end
                end

                ST_OUTPUT: begin
                    logic [15:0] abs_l, abs_r;
                    dbg_active_slots <= active_cnt;

                    abs_l = mix_l[15] ? (~mix_l + 16'd1) : mix_l;
                    abs_r = mix_r[15] ? (~mix_r + 16'd1) : mix_r;
                    if (abs_l > dbg_peak_l) dbg_peak_l <= abs_l;
                    if (abs_r > dbg_peak_r) dbg_peak_r <= abs_r;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
