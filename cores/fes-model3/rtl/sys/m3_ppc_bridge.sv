// SPDX-License-Identifier: GPL-3.0-or-later
// Synchronous 3:2 clock-domain bridge between PPC 603e (ppc_clk = 150 MHz)
// and Model 3 system fabric (clk = 100 MHz), derived from one IOPLL VCO
// (1500 MHz: outclk_0 = 100 MHz, outclk_2 = 150 MHz, 0 ps phase shift).
//
// Super-period is 20.000 ns (2 clk edges M0=0, M1=10; 3 ppc_clk edges
// P0=0, P1=6.667, P2=13.333). Every cross-domain signal leaves a dedicated
// launch FF directly into an unconditional capture FF (0 LUTs, 0 ENA, 0 SCLR
// across the 3.333 ns non-coincident edge pair) with NO false paths.
//
// Streaming back-to-back 100 MHz I-cache (8-beat) and D-cache (4-beat) fills
// pass 1-for-1 without dropping or duplicating beats. PPC telemetry events
// cross as 4-bit wrap-around counters and emit exact per-cycle deltas in clk.

module m3_ppc_bridge (
    input  logic        clk,      // 100 MHz system/bus domain
    input  logic        ppc_clk,  // 150 MHz PPC domain
    input  logic        rst,      // synchronous to clk

    // System-domain control & interrupts (clk)
    input  logic        step15_i,
    input  logic        int_n_i,
    input  logic        next_vbl_i,
    input  logic        snoop_inv_en_i,
    input  logic [6:0]  snoop_inv_set_i,

    // PPC-domain synchronized control & interrupts (ppc_clk)
    output logic        ppc_rst_o,
    output logic        ppc_step15_o,
    output logic        ppc_int_n_o,
    output logic        ppc_next_vbl_o,
    output logic        ppc_snoop_inv_en_o,
    output logic [6:0]  ppc_snoop_inv_set_o,

    // PPC-domain CPU ports (ppc_clk)
    input  logic        cpu_i_req,
    input  logic        cpu_i_fill,
    input  logic [31:2] cpu_i_addr,
    output logic        cpu_i_ack,
    output logic [31:0] cpu_i_rdata,

    input  logic        cpu_d_req,
    input  logic        cpu_d_fill,
    input  logic        cpu_d_we,
    input  logic [31:3] cpu_d_addr,
    input  logic [7:0]  cpu_d_be,
    input  logic [63:0] cpu_d_wdata,
    output logic        cpu_d_ack,
    output logic [63:0] cpu_d_rdata,

    // System-domain bus ports (clk)
    output logic        bus_i_req,
    output logic        bus_i_fill,
    output logic [31:2] bus_i_addr,
    input  logic        bus_i_ack,
    input  logic [31:0] bus_i_rdata,

    output logic        bus_d_req,
    output logic        bus_d_fill,
    output logic        bus_d_we,
    output logic [31:3] bus_d_addr,
    output logic [7:0]  bus_d_be,
    output logic [63:0] bus_d_wdata,
    input  logic        bus_d_ack,
    input  logic [63:0] bus_d_rdata,

    // Pacer line_tick (ppc_clk -> clk)
    input  logic        ppc_line_tick_i,
    output logic        line_tick_o,

    // CPU debug & telemetry (ppc_clk -> clk)
    input  logic        cpu_checkstop_i,
    input  logic        cpu_dbg_retire_i,
    input  logic        cpu_dbg_ic_hit_i,
    input  logic        cpu_dbg_ic_miss_i,
    input  logic        cpu_dbg_dc_hit_i,
    input  logic        cpu_dbg_dc_miss_i,
    input  logic        cpu_dbg_lsu_stall_i,
    input  logic        cpu_dbg_fpu_stall_i,
    input  logic        cpu_dbg_if_wait_i,
    input  logic        cpu_dbg_if_lsu_i,
    input  logic        cpu_dbg_if_kill_i,
    input  logic        cpu_dbg_victim2_i,
    input  logic        cpu_dbg_victim8_i,
    input  logic        cpu_dbg_d_fill_i,
    input  logic        cpu_dbg_d_bread_i,
    input  logic        cpu_dbg_d_bwrite_i,
    input  logic        cpu_dbg_d_wt_i,
    input  logic [31:0] cpu_dbg_pc_i,
    input  logic [31:0] cpu_dbg_inst_i,
    input  logic [31:0] cpu_dbg_srr0_i,
    input  logic [31:0] cpu_dbg_srr1_i,
    input  logic [31:0] cpu_dbg_dar_i,
    input  logic [31:0] cpu_dbg_dsisr_i,
    input  logic [31:0] cpu_dbg_lr_i,

    output logic        checkstop_o,
    output logic [3:0]  dbg_retire_o,
    output logic [3:0]  dbg_ic_hit_o,
    output logic [3:0]  dbg_ic_miss_o,
    output logic [3:0]  dbg_dc_hit_o,
    output logic [3:0]  dbg_dc_miss_o,
    output logic [3:0]  dbg_lsu_stall_o,
    output logic [3:0]  dbg_fpu_stall_o,
    output logic [3:0]  dbg_if_wait_o,
    output logic [3:0]  dbg_if_lsu_o,
    output logic [3:0]  dbg_if_kill_o,
    output logic [3:0]  dbg_victim2_o,
    output logic [3:0]  dbg_victim8_o,
    output logic [3:0]  dbg_d_fill_o,
    output logic [3:0]  dbg_d_bread_o,
    output logic [3:0]  dbg_d_bwrite_o,
    output logic [3:0]  dbg_d_wt_o,
    output logic [31:0] dbg_pc_o,
    output logic [31:0] dbg_inst_o,
    output logic [31:0] dbg_srr0_o,
    output logic [31:0] dbg_srr1_o,
    output logic [31:0] dbg_dar_o,
    output logic [31:0] dbg_dsisr_o,
    output logic [31:0] dbg_lr_o
);

    // -------------------------------------------------------------------------
    // Self-aligning 3:2 phase tracker (zero reset-phase dependency)
    //   M0 (0 ns) toggles m_phase_tog_ff 0->1 -> P1 (6.67 ns) sees 1
    //   M1 (10 ns) toggles m_phase_tog_ff 1->0 -> P2 (13.33 ns) sees 0
    //   P0' (20 ns, coincident with M0') also sees 0
    // Therefore (p_phase_cap_ff == p_phase_prev) is 1 exclusively in ph_p0
    // (interval [0, 6.67 ns)), ph_p1 in [6.67, 13.33 ns), ph_p2 in [13.33, 20 ns).
    // -------------------------------------------------------------------------
    (* preserve *) logic m_phase_tog_ff;
    always_ff @(posedge clk) begin
        m_phase_tog_ff <= ~m_phase_tog_ff;
    end

    (* preserve *) logic p_phase_cap_ff;
    logic p_phase_prev;
    logic ph_p1;
    always_ff @(posedge ppc_clk) begin
        p_phase_cap_ff <= m_phase_tog_ff;
        p_phase_prev   <= p_phase_cap_ff;
        ph_p1          <= (p_phase_cap_ff == p_phase_prev);
    end
    wire ph_p0 = (p_phase_cap_ff == p_phase_prev);

    // -------------------------------------------------------------------------
    // clk (100 MHz) -> ppc_clk (150 MHz) pure FF-to-FF crossings
    // -------------------------------------------------------------------------
    (* preserve *) logic        m_rst_ff;
    (* preserve *) logic        m_step15_ff;
    (* preserve *) logic        m_int_n_ff;
    (* preserve *) logic        m_next_vbl_ff;
    (* preserve *) logic        m_snoop_en_ff;
    (* preserve *) logic [6:0]  m_snoop_set_ff;
    (* preserve *) logic        m_i_ack_ff;
    (* preserve *) logic [31:0] m_i_rdata_ff;
    (* preserve *) logic        m_d_ack_ff;
    (* preserve *) logic [63:0] m_d_rdata_ff;

    (* preserve *) logic        p_rst_cap_ff;
    (* preserve *) logic        p_step15_cap_ff;
    (* preserve *) logic        p_int_n_cap_ff;
    (* preserve *) logic        p_next_vbl_cap_ff;
    (* preserve *) logic        p_snoop_en_cap_ff;
    (* preserve *) logic [6:0]  p_snoop_set_cap_ff;
    (* preserve *) logic        p_i_ack_cap_ff;
    (* preserve *) logic [31:0] p_i_rdata_cap_ff;
    (* preserve *) logic        p_d_ack_cap_ff;
    (* preserve *) logic [63:0] p_d_rdata_cap_ff;

    // Unconditional 0-LUT capture FFs in ppc_clk
    always_ff @(posedge ppc_clk) begin
        p_rst_cap_ff       <= m_rst_ff;
        p_step15_cap_ff    <= m_step15_ff;
        p_int_n_cap_ff     <= m_int_n_ff;
        p_next_vbl_cap_ff  <= m_next_vbl_ff;
        p_snoop_en_cap_ff  <= m_snoop_en_ff;
        p_snoop_set_cap_ff <= m_snoop_set_ff;
        p_i_ack_cap_ff     <= m_i_ack_ff;
        p_i_rdata_cap_ff   <= m_i_rdata_ff;
        p_d_ack_cap_ff     <= m_d_ack_ff;
        p_d_rdata_cap_ff   <= m_d_rdata_ff;

        // Second-stage level sync (intra-domain ppc_clk)
        ppc_rst_o      <= p_rst_cap_ff;
        ppc_step15_o   <= p_step15_cap_ff;
        ppc_int_n_o    <= p_int_n_cap_ff;
        ppc_next_vbl_o <= p_next_vbl_cap_ff;
    end

    // Deduplicate M1's double capture (valid in ph_p2 and duplicated in ph_p0'):
    //   M0 -> captured at P1 -> presented during ph_p1 (!ph_p0 == 1)
    //   M1 -> captured at P2 -> presented during ph_p2 (!ph_p0 == 1)
    //   M1 dup -> captured at P0' -> suppressed during ph_p0 (!ph_p0 == 0)
    assign ppc_snoop_inv_en_o  = !ppc_rst_o && p_snoop_en_cap_ff && !ph_p0;
    assign ppc_snoop_inv_set_o = p_snoop_set_cap_ff;

    // -------------------------------------------------------------------------
    // ppc_clk (150 MHz) -> clk (100 MHz) I & D request toggle handshakes
    // Launch FFs only update when !ph_p0 (P2=13.33ns and P0'=20.00ns -> 2 slots
    // per 20 ns super-period, >= 6.67 ns setup into clk!).
    // -------------------------------------------------------------------------
    logic        p_i_busy;
    logic [2:0]  p_i_beats_rem;
    (* preserve *) logic        p_i_req_tog_ff;
    (* preserve *) logic [30:0] p_i_pay_ff; // {fill, addr[31:2]}

    logic        p_d_busy;
    logic [1:0]  p_d_beats_rem;
    (* preserve *) logic        p_d_req_tog_ff;
    (* preserve *) logic [102:0] p_d_pay_ff; // {fill, we, addr[31:3], be[7:0], wdata[63:0]}

    assign cpu_i_ack   = p_i_busy && p_i_ack_cap_ff && !ph_p0;
    assign cpu_i_rdata = p_i_rdata_cap_ff;
    assign cpu_d_ack   = p_d_busy && p_d_ack_cap_ff && !ph_p0;
    assign cpu_d_rdata = p_d_rdata_cap_ff;

    // Line-tick pending flag + toggle crossing (1 pulse every ~6150 ppc_clk cycles)
    logic        p_line_pend;
    (* preserve *) logic p_line_tog_ff;

    // Free-running 4-bit event counters for telemetry pulses (exact delta)
    logic [3:0]  p_ev_ret_cnt, p_ev_ich_cnt, p_ev_icm_cnt, p_ev_dch_cnt;
    logic [3:0]  p_ev_dcm_cnt, p_ev_lsu_cnt, p_ev_fpu_cnt;
    logic [3:0] p_ev_if_wait_cnt, p_ev_if_lsu_cnt, p_ev_if_kill_cnt;
    logic [3:0] p_ev_victim2_cnt, p_ev_victim8_cnt, p_ev_d_fill_cnt;
    logic [3:0] p_ev_d_bread_cnt, p_ev_d_bwrite_cnt, p_ev_d_wt_cnt;
    (* preserve *) logic [3:0] p_ev_ret_ff, p_ev_ich_ff, p_ev_icm_ff, p_ev_dch_ff;
    (* preserve *) logic [3:0] p_ev_dcm_ff, p_ev_lsu_ff, p_ev_fpu_ff;
    (* preserve *) logic [3:0] p_ev_if_wait_ff, p_ev_if_lsu_ff, p_ev_if_kill_ff;
    (* preserve *) logic [3:0] p_ev_victim2_ff, p_ev_victim8_ff, p_ev_d_fill_ff;
    (* preserve *) logic [3:0] p_ev_d_bread_ff, p_ev_d_bwrite_ff, p_ev_d_wt_ff;

    (* preserve *) logic        p_checkstop_ff;
    (* preserve *) logic [31:0] p_dbg_pc_ff, p_dbg_inst_ff, p_dbg_srr0_ff, p_dbg_srr1_ff;
    (* preserve *) logic [31:0] p_dbg_dar_ff, p_dbg_dsisr_ff, p_dbg_lr_ff;

    always_ff @(posedge ppc_clk) begin
        if (ppc_rst_o) begin
            p_i_busy       <= 1'b0;
            p_i_beats_rem  <= 3'd0;
            p_i_req_tog_ff <= 1'b0;
            p_i_pay_ff     <= 31'd0;

            p_d_busy       <= 1'b0;
            p_d_beats_rem  <= 2'd0;
            p_d_req_tog_ff <= 1'b0;
            p_d_pay_ff     <= 103'd0;

            p_line_pend    <= 1'b0;
            p_line_tog_ff  <= 1'b0;

            p_ev_ret_cnt   <= 4'd0;
            p_ev_ich_cnt   <= 4'd0;
            p_ev_icm_cnt   <= 4'd0;
            p_ev_dch_cnt   <= 4'd0;
            p_ev_dcm_cnt   <= 4'd0;
            p_ev_lsu_cnt   <= 4'd0;
            p_ev_fpu_cnt   <= 4'd0;
            p_ev_if_wait_cnt   <= 4'd0;
            p_ev_if_lsu_cnt   <= 4'd0;
            p_ev_if_kill_cnt   <= 4'd0;
            p_ev_victim2_cnt   <= 4'd0;
            p_ev_victim8_cnt   <= 4'd0;
            p_ev_d_fill_cnt   <= 4'd0;
            p_ev_d_bread_cnt   <= 4'd0;
            p_ev_d_bwrite_cnt   <= 4'd0;
            p_ev_d_wt_cnt   <= 4'd0;
            p_ev_ret_ff    <= 4'd0;
            p_ev_ich_ff    <= 4'd0;
            p_ev_icm_ff    <= 4'd0;
            p_ev_dch_ff    <= 4'd0;
            p_ev_dcm_ff    <= 4'd0;
            p_ev_lsu_ff    <= 4'd0;
            p_ev_fpu_ff    <= 4'd0;
            p_ev_if_wait_ff    <= 4'd0;
            p_ev_if_lsu_ff    <= 4'd0;
            p_ev_if_kill_ff    <= 4'd0;
            p_ev_victim2_ff    <= 4'd0;
            p_ev_victim8_ff    <= 4'd0;
            p_ev_d_fill_ff    <= 4'd0;
            p_ev_d_bread_ff    <= 4'd0;
            p_ev_d_bwrite_ff    <= 4'd0;
            p_ev_d_wt_ff    <= 4'd0;

            p_checkstop_ff <= 1'b0;
            p_dbg_pc_ff    <= 32'd0;
            p_dbg_inst_ff  <= 32'd0;
            p_dbg_srr0_ff  <= 32'd0;
            p_dbg_srr1_ff  <= 32'd0;
            p_dbg_dar_ff   <= 32'd0;
            p_dbg_dsisr_ff <= 32'd0;
            p_dbg_lr_ff    <= 32'd0;
        end else begin
            // I-channel transaction lifecycle
            if (cpu_i_ack) begin
                if (p_i_beats_rem == 3'd0) p_i_busy <= 1'b0;
                else                       p_i_beats_rem <= p_i_beats_rem - 3'd1;
            end else if (!p_i_busy && cpu_i_req && !ph_p0) begin
                p_i_busy       <= 1'b1;
                p_i_beats_rem  <= cpu_i_fill ? 3'd7 : 3'd0;
                p_i_pay_ff     <= {cpu_i_fill, cpu_i_addr};
                p_i_req_tog_ff <= ~p_i_req_tog_ff;
            end

            // D-channel transaction lifecycle
            if (cpu_d_ack) begin
                if (p_d_beats_rem == 2'd0) p_d_busy <= 1'b0;
                else                       p_d_beats_rem <= p_d_beats_rem - 2'd1;
            end else if (!p_d_busy && cpu_d_req && !ph_p0) begin
                p_d_busy       <= 1'b1;
                p_d_beats_rem  <= (cpu_d_fill && !cpu_d_we) ? 2'd3 : 2'd0;
                p_d_pay_ff     <= {cpu_d_fill, cpu_d_we, cpu_d_addr, cpu_d_be, cpu_d_wdata};
                p_d_req_tog_ff <= ~p_d_req_tog_ff;
            end

            // Line tick toggle
            if (ppc_line_tick_i) begin
                if (!ph_p0) begin
                    p_line_tog_ff <= ~p_line_tog_ff;
                    p_line_pend   <= 1'b0;
                end else begin
                    p_line_pend   <= 1'b1;
                end
            end else if (p_line_pend && !ph_p0) begin
                p_line_tog_ff <= ~p_line_tog_ff;
                p_line_pend   <= 1'b0;
            end

            // Accumulate 150 MHz telemetry events, snapshot on !ph_p0
            if (cpu_dbg_retire_i)    p_ev_ret_cnt <= p_ev_ret_cnt + 4'd1;
            if (cpu_dbg_ic_hit_i)    p_ev_ich_cnt <= p_ev_ich_cnt + 4'd1;
            if (cpu_dbg_ic_miss_i)   p_ev_icm_cnt <= p_ev_icm_cnt + 4'd1;
            if (cpu_dbg_dc_hit_i)    p_ev_dch_cnt <= p_ev_dch_cnt + 4'd1;
            if (cpu_dbg_dc_miss_i)   p_ev_dcm_cnt <= p_ev_dcm_cnt + 4'd1;
            if (cpu_dbg_lsu_stall_i) p_ev_lsu_cnt <= p_ev_lsu_cnt + 4'd1;
            if (cpu_dbg_fpu_stall_i) p_ev_fpu_cnt <= p_ev_fpu_cnt + 4'd1;
            if (cpu_dbg_if_wait_i) p_ev_if_wait_cnt <= p_ev_if_wait_cnt + 4'd1;
            if (cpu_dbg_if_lsu_i) p_ev_if_lsu_cnt <= p_ev_if_lsu_cnt + 4'd1;
            if (cpu_dbg_if_kill_i) p_ev_if_kill_cnt <= p_ev_if_kill_cnt + 4'd1;
            if (cpu_dbg_victim2_i) p_ev_victim2_cnt <= p_ev_victim2_cnt + 4'd1;
            if (cpu_dbg_victim8_i) p_ev_victim8_cnt <= p_ev_victim8_cnt + 4'd1;
            if (cpu_dbg_d_fill_i) p_ev_d_fill_cnt <= p_ev_d_fill_cnt + 4'd1;
            if (cpu_dbg_d_bread_i) p_ev_d_bread_cnt <= p_ev_d_bread_cnt + 4'd1;
            if (cpu_dbg_d_bwrite_i) p_ev_d_bwrite_cnt <= p_ev_d_bwrite_cnt + 4'd1;
            if (cpu_dbg_d_wt_i) p_ev_d_wt_cnt <= p_ev_d_wt_cnt + 4'd1;

            if (!ph_p0) begin
                p_ev_ret_ff    <= p_ev_ret_cnt + {3'd0, cpu_dbg_retire_i};
                p_ev_ich_ff    <= p_ev_ich_cnt + {3'd0, cpu_dbg_ic_hit_i};
                p_ev_icm_ff    <= p_ev_icm_cnt + {3'd0, cpu_dbg_ic_miss_i};
                p_ev_dch_ff    <= p_ev_dch_cnt + {3'd0, cpu_dbg_dc_hit_i};
                p_ev_dcm_ff    <= p_ev_dcm_cnt + {3'd0, cpu_dbg_dc_miss_i};
                p_ev_lsu_ff    <= p_ev_lsu_cnt + {3'd0, cpu_dbg_lsu_stall_i};
                p_ev_fpu_ff    <= p_ev_fpu_cnt + {3'd0, cpu_dbg_fpu_stall_i};
                p_ev_if_wait_ff    <= p_ev_if_wait_cnt + {3'd0, cpu_dbg_if_wait_i};
                p_ev_if_lsu_ff    <= p_ev_if_lsu_cnt + {3'd0, cpu_dbg_if_lsu_i};
                p_ev_if_kill_ff    <= p_ev_if_kill_cnt + {3'd0, cpu_dbg_if_kill_i};
                p_ev_victim2_ff    <= p_ev_victim2_cnt + {3'd0, cpu_dbg_victim2_i};
                p_ev_victim8_ff    <= p_ev_victim8_cnt + {3'd0, cpu_dbg_victim8_i};
                p_ev_d_fill_ff    <= p_ev_d_fill_cnt + {3'd0, cpu_dbg_d_fill_i};
                p_ev_d_bread_ff    <= p_ev_d_bread_cnt + {3'd0, cpu_dbg_d_bread_i};
                p_ev_d_bwrite_ff    <= p_ev_d_bwrite_cnt + {3'd0, cpu_dbg_d_bwrite_i};
                p_ev_d_wt_ff    <= p_ev_d_wt_cnt + {3'd0, cpu_dbg_d_wt_i};
                p_checkstop_ff <= cpu_checkstop_i;
                p_dbg_pc_ff    <= cpu_dbg_pc_i;
                p_dbg_inst_ff  <= cpu_dbg_inst_i;
                p_dbg_srr0_ff  <= cpu_dbg_srr0_i;
                p_dbg_srr1_ff  <= cpu_dbg_srr1_i;
                p_dbg_dar_ff   <= cpu_dbg_dar_i;
                p_dbg_dsisr_ff <= cpu_dbg_dsisr_i;
                p_dbg_lr_ff    <= cpu_dbg_lr_i;
            end
        end
    end

    // -------------------------------------------------------------------------
    // clk (100 MHz) unconditional 0-LUT capture FFs & bus-side state machines
    // -------------------------------------------------------------------------
    (* preserve *) logic        m_i_req_tog_cap;
    (* preserve *) logic [30:0] m_i_pay_cap;
    (* preserve *) logic        m_d_req_tog_cap;
    (* preserve *) logic [102:0] m_d_pay_cap;
    (* preserve *) logic        m_line_tog_cap;
    (* preserve *) logic [3:0]  m_ev_ret_cap, m_ev_ich_cap, m_ev_icm_cap, m_ev_dch_cap;
    (* preserve *) logic [3:0]  m_ev_dcm_cap, m_ev_lsu_cap, m_ev_fpu_cap;
    (* preserve *) logic [3:0] m_ev_if_wait_cap, m_ev_if_lsu_cap, m_ev_if_kill_cap;
    (* preserve *) logic [3:0] m_ev_victim2_cap, m_ev_victim8_cap, m_ev_d_fill_cap;
    (* preserve *) logic [3:0] m_ev_d_bread_cap, m_ev_d_bwrite_cap, m_ev_d_wt_cap;
    (* preserve *) logic        m_checkstop_cap;
    (* preserve *) logic [31:0] m_dbg_pc_cap, m_dbg_inst_cap, m_dbg_srr0_cap, m_dbg_srr1_cap;
    (* preserve *) logic [31:0] m_dbg_dar_cap, m_dbg_dsisr_cap, m_dbg_lr_cap;

    always_ff @(posedge clk) begin
        // Outgoing clk -> ppc_clk launch FFs
        m_rst_ff       <= rst;
        m_step15_ff    <= step15_i;
        m_int_n_ff     <= int_n_i;
        m_next_vbl_ff  <= next_vbl_i;
        m_snoop_en_ff  <= snoop_inv_en_i;
        m_snoop_set_ff <= snoop_inv_set_i;

        // Incoming ppc_clk -> clk unconditional 0-LUT capture FFs
        m_i_req_tog_cap <= p_i_req_tog_ff;
        m_i_pay_cap     <= p_i_pay_ff;
        m_d_req_tog_cap <= p_d_req_tog_ff;
        m_d_pay_cap     <= p_d_pay_ff;
        m_line_tog_cap  <= p_line_tog_ff;
        m_ev_ret_cap    <= p_ev_ret_ff;
        m_ev_ich_cap    <= p_ev_ich_ff;
        m_ev_icm_cap    <= p_ev_icm_ff;
        m_ev_dch_cap    <= p_ev_dch_ff;
        m_ev_dcm_cap    <= p_ev_dcm_ff;
        m_ev_lsu_cap    <= p_ev_lsu_ff;
        m_ev_fpu_cap    <= p_ev_fpu_ff;
        m_ev_if_wait_cap    <= p_ev_if_wait_ff;
        m_ev_if_lsu_cap    <= p_ev_if_lsu_ff;
        m_ev_if_kill_cap    <= p_ev_if_kill_ff;
        m_ev_victim2_cap    <= p_ev_victim2_ff;
        m_ev_victim8_cap    <= p_ev_victim8_ff;
        m_ev_d_fill_cap    <= p_ev_d_fill_ff;
        m_ev_d_bread_cap    <= p_ev_d_bread_ff;
        m_ev_d_bwrite_cap    <= p_ev_d_bwrite_ff;
        m_ev_d_wt_cap    <= p_ev_d_wt_ff;
        m_checkstop_cap <= p_checkstop_ff;
        m_dbg_pc_cap    <= p_dbg_pc_ff;
        m_dbg_inst_cap  <= p_dbg_inst_ff;
        m_dbg_srr0_cap  <= p_dbg_srr0_ff;
        m_dbg_srr1_cap  <= p_dbg_srr1_ff;
        m_dbg_dar_cap   <= p_dbg_dar_ff;
        m_dbg_dsisr_cap <= p_dbg_dsisr_ff;
        m_dbg_lr_cap    <= p_dbg_lr_ff;
    end

    logic        m_i_done_tog, m_i_active;
    logic [2:0]  m_i_beats_rem;
    logic        m_d_done_tog, m_d_active;
    logic [1:0]  m_d_beats_rem;
    logic        m_line_tog_prev;

    logic [3:0]  m_ev_ret_seen, m_ev_ich_seen, m_ev_icm_seen, m_ev_dch_seen;
    logic [3:0]  m_ev_dcm_seen, m_ev_lsu_seen, m_ev_fpu_seen;
    logic [3:0] m_ev_if_wait_seen, m_ev_if_lsu_seen, m_ev_if_kill_seen;
    logic [3:0] m_ev_victim2_seen, m_ev_victim8_seen, m_ev_d_fill_seen;
    logic [3:0] m_ev_d_bread_seen, m_ev_d_bwrite_seen, m_ev_d_wt_seen;

    wire i_new = (m_i_req_tog_cap != m_i_done_tog);
    wire d_new = (m_d_req_tog_cap != m_d_done_tog);

    assign bus_i_req = !rst && i_new;
    assign {bus_i_fill, bus_i_addr} = m_i_pay_cap;

    assign bus_d_req = !rst && d_new;
    assign {bus_d_fill, bus_d_we, bus_d_addr, bus_d_be, bus_d_wdata} = m_d_pay_cap;

    assign line_tick_o   = !rst && (m_line_tog_cap != m_line_tog_prev);
    assign checkstop_o   = m_checkstop_cap;
    assign dbg_pc_o      = m_dbg_pc_cap;
    assign dbg_inst_o    = m_dbg_inst_cap;
    assign dbg_srr0_o    = m_dbg_srr0_cap;
    assign dbg_srr1_o    = m_dbg_srr1_cap;
    assign dbg_dar_o     = m_dbg_dar_cap;
    assign dbg_dsisr_o   = m_dbg_dsisr_cap;
    assign dbg_lr_o      = m_dbg_lr_cap;

    // Exact 4-bit per-cycle deltas in clk domain (0..2 events per 100 MHz cycle)
    assign dbg_retire_o    = rst ? 4'd0 : (m_ev_ret_cap - m_ev_ret_seen);
    assign dbg_ic_hit_o    = rst ? 4'd0 : (m_ev_ich_cap - m_ev_ich_seen);
    assign dbg_ic_miss_o   = rst ? 4'd0 : (m_ev_icm_cap - m_ev_icm_seen);
    assign dbg_dc_hit_o    = rst ? 4'd0 : (m_ev_dch_cap - m_ev_dch_seen);
    assign dbg_dc_miss_o   = rst ? 4'd0 : (m_ev_dcm_cap - m_ev_dcm_seen);
    assign dbg_lsu_stall_o = rst ? 4'd0 : (m_ev_lsu_cap - m_ev_lsu_seen);
    assign dbg_fpu_stall_o = rst ? 4'd0 : (m_ev_fpu_cap - m_ev_fpu_seen);
    assign dbg_if_wait_o = rst ? 4'd0 : (m_ev_if_wait_cap - m_ev_if_wait_seen);
    assign dbg_if_lsu_o = rst ? 4'd0 : (m_ev_if_lsu_cap - m_ev_if_lsu_seen);
    assign dbg_if_kill_o = rst ? 4'd0 : (m_ev_if_kill_cap - m_ev_if_kill_seen);
    assign dbg_victim2_o = rst ? 4'd0 : (m_ev_victim2_cap - m_ev_victim2_seen);
    assign dbg_victim8_o = rst ? 4'd0 : (m_ev_victim8_cap - m_ev_victim8_seen);
    assign dbg_d_fill_o = rst ? 4'd0 : (m_ev_d_fill_cap - m_ev_d_fill_seen);
    assign dbg_d_bread_o = rst ? 4'd0 : (m_ev_d_bread_cap - m_ev_d_bread_seen);
    assign dbg_d_bwrite_o = rst ? 4'd0 : (m_ev_d_bwrite_cap - m_ev_d_bwrite_seen);
    assign dbg_d_wt_o = rst ? 4'd0 : (m_ev_d_wt_cap - m_ev_d_wt_seen);

    always_ff @(posedge clk) begin
        if (rst) begin
            m_i_done_tog    <= m_i_req_tog_cap;
            m_i_active      <= 1'b0;
            m_i_beats_rem   <= 3'd0;
            m_i_ack_ff      <= 1'b0;
            m_i_rdata_ff    <= 32'd0;

            m_d_done_tog    <= m_d_req_tog_cap;
            m_d_active      <= 1'b0;
            m_d_beats_rem   <= 2'd0;
            m_d_ack_ff      <= 1'b0;
            m_d_rdata_ff    <= 64'd0;

            m_line_tog_prev <= m_line_tog_cap;
            m_ev_ret_seen   <= m_ev_ret_cap;
            m_ev_ich_seen   <= m_ev_ich_cap;
            m_ev_icm_seen   <= m_ev_icm_cap;
            m_ev_dch_seen   <= m_ev_dch_cap;
            m_ev_dcm_seen   <= m_ev_dcm_cap;
            m_ev_lsu_seen   <= m_ev_lsu_cap;
            m_ev_fpu_seen   <= m_ev_fpu_cap;
            m_ev_if_wait_seen   <= m_ev_if_wait_cap;
            m_ev_if_lsu_seen   <= m_ev_if_lsu_cap;
            m_ev_if_kill_seen   <= m_ev_if_kill_cap;
            m_ev_victim2_seen   <= m_ev_victim2_cap;
            m_ev_victim8_seen   <= m_ev_victim8_cap;
            m_ev_d_fill_seen   <= m_ev_d_fill_cap;
            m_ev_d_bread_seen   <= m_ev_d_bread_cap;
            m_ev_d_bwrite_seen   <= m_ev_d_bwrite_cap;
            m_ev_d_wt_seen   <= m_ev_d_wt_cap;
        end else begin
            m_i_ack_ff      <= 1'b0;
            m_d_ack_ff      <= 1'b0;
            m_line_tog_prev <= m_line_tog_cap;

            // I-channel bus responder
            if (bus_i_req && bus_i_ack) begin
                logic [2:0] rem_now;
                rem_now      = m_i_active ? m_i_beats_rem : (m_i_pay_cap[30] ? 3'd7 : 3'd0);
                m_i_ack_ff   <= 1'b1;
                m_i_rdata_ff <= bus_i_rdata;
                if (rem_now == 3'd0) begin
                    m_i_active   <= 1'b0;
                    m_i_done_tog <= m_i_req_tog_cap;
                end else begin
                    m_i_active    <= 1'b1;
                    m_i_beats_rem <= rem_now - 3'd1;
                end
            end

            // D-channel bus responder
            if (bus_d_req && bus_d_ack) begin
                logic [1:0] rem_now;
                rem_now      = m_d_active ? m_d_beats_rem : ((m_d_pay_cap[102] && !m_d_pay_cap[101]) ? 2'd3 : 2'd0);
                m_d_ack_ff   <= 1'b1;
                m_d_rdata_ff <= bus_d_rdata;
                if (rem_now == 2'd0) begin
                    m_d_active   <= 1'b0;
                    m_d_done_tog <= m_d_req_tog_cap;
                end else begin
                    m_d_active    <= 1'b1;
                    m_d_beats_rem <= rem_now - 2'd1;
                end
            end

            // Consume full captured 4-bit counter deltas each clk cycle
            m_ev_ret_seen <= m_ev_ret_cap;
            m_ev_ich_seen <= m_ev_ich_cap;
            m_ev_icm_seen <= m_ev_icm_cap;
            m_ev_dch_seen <= m_ev_dch_cap;
            m_ev_dcm_seen <= m_ev_dcm_cap;
            m_ev_lsu_seen <= m_ev_lsu_cap;
            m_ev_fpu_seen <= m_ev_fpu_cap;
            m_ev_if_wait_seen <= m_ev_if_wait_cap;
            m_ev_if_lsu_seen <= m_ev_if_lsu_cap;
            m_ev_if_kill_seen <= m_ev_if_kill_cap;
            m_ev_victim2_seen <= m_ev_victim2_cap;
            m_ev_victim8_seen <= m_ev_victim8_cap;
            m_ev_d_fill_seen <= m_ev_d_fill_cap;
            m_ev_d_bread_seen <= m_ev_d_bread_cap;
            m_ev_d_bwrite_seen <= m_ev_d_bwrite_cap;
            m_ev_d_wt_seen <= m_ev_d_wt_cap;
        end
    end

endmodule
