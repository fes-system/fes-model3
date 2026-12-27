// SPDX-License-Identifier: GPL-3.0-or-later
// PowerPC 603e MMU helpers:
//   - ppc603e_bat_match: combinational 4-entry BAT array lookup
//   - ppc603e_tlb:       64-entry (32 sets x 2 ways) software-loaded TLB
//                        backed by two ppc603e_sdpram (WIDTH=64, DEPTH=32)
//   - ppc603e_hash:      primary/secondary PTEG hash address helper
//
// TLB valid and LRU FFs are reset to 0 for deterministic simulation. Real
// MPC603e hardware leaves TLB valid bits undefined across reset and requires
// software to clear all 32 sets with tlbie before enabling translation.

package ppc603e_mmu_pkg;

    // Pack TLB entry into 64 bits:
    //   [63:62] 0
    //   [61:38] VSID (24)
    //   [37:32] API = EA[27:22] (6)
    //   [31:27] PIH = EA[21:17] (5)
    //   [26:7]  RPN (20)
    //   [6]     C
    //   [5:2]   WIMG (4)
    //   [1:0]   PP (2)
    function automatic logic [63:0] tlb_pack(
        input logic [23:0] vsid,
        input logic [5:0]  api,
        input logic [4:0]  pih,
        input logic [19:0] rpn,
        input logic        c_bit,
        input logic [3:0]  wimg,
        input logic [1:0]  pp
    );
        tlb_pack = {2'b00, vsid, api, pih, rpn, c_bit, wimg, pp};
    endfunction

    function automatic logic tlb_entry_match(
        input logic        valid,
        input logic [63:0] ent,
        input logic [23:0] vsid,
        input logic [5:0]  api,
        input logic [4:0]  pih
    );
        tlb_entry_match = valid && (ent[61:27] == {vsid, api, pih});
    endfunction

    // PTE protection check (MPC603EUM Table 5-9):
    //   KEY=0: 00/01/10 = RW, 11 = RO
    //   KEY=1: 00 = none, 01 = RO, 10 = RW, 11 = RO
    function automatic logic pte_can_read(input logic key, input logic [1:0] pp);
        pte_can_read = (!key) || (pp != 2'b00);
    endfunction

    function automatic logic pte_can_write(input logic key, input logic [1:0] pp);
        pte_can_write = (!key) ? (pp != 2'b11) : (pp == 2'b10);
    endfunction

    // MPC603EUM §5.5.2.1.3 HASH1/HASH2 (Table 5-12)
    function automatic logic [31:0] mmu_hash(
        input logic [31:0] sdr1,
        input logic [23:0] vsid,
        input logic [31:0] ea,
        input logic        secondary
    );
        logic [18:0] h;
        h = vsid[18:0] ^ {3'b000, ea[27:12]};
        if (secondary) h = ~h;
        mmu_hash = {sdr1[31:25], sdr1[24:16] | (h[18:10] & sdr1[8:0]), h[9:0], 6'b000000};
    endfunction

    function automatic logic [31:0] mmu_cmp(input logic [23:0] vsid, input logic [31:0] ea);
        mmu_cmp = {1'b1, vsid, 1'b0, ea[27:22]};
    endfunction

endpackage

module ppc603e_bat_match (
    input  logic [31:0] ea,
    input  logic        pr,
    input  logic [3:0][31:0] bat_u,
    input  logic [3:0][31:0] bat_l,
    output logic        hit,
    output logic [31:0] pa,
    output logic [3:0]  wimg,
    output logic [1:0]  pp
);

    logic [3:0]        m;
    logic [3:0][31:0]  entry_pa;

    always_comb begin
        for (int i = 0; i < 4; i++) begin
            logic [14:0] bepi, brpn;
            logic [10:0] bl;
            logic        vs, vp, v_ok;
            bepi        = bat_u[i][31:17];
            bl          = bat_u[i][12:2];
            vs          = bat_u[i][1];
            vp          = bat_u[i][0];
            brpn        = bat_l[i][31:17];
            v_ok        = (vs && !pr) || (vp && pr);
            m[i]        = v_ok && (ea[31:28] == bepi[14:11]) &&
                          (((ea[27:17] ^ bepi[10:0]) & ~bl) == 11'd0);
            entry_pa[i] = {brpn[14:11], brpn[10:0] | (ea[27:17] & bl), ea[16:0]};
        end

        hit  = 1'b0;
        pa   = ea;
        wimg = 4'b0011;
        pp   = 2'b00;
        if (m[0]) begin
            hit  = 1'b1;
            pa   = entry_pa[0];
            wimg = bat_l[0][6:3];
            pp   = bat_l[0][1:0];
        end else if (m[1]) begin
            hit  = 1'b1;
            pa   = entry_pa[1];
            wimg = bat_l[1][6:3];
            pp   = bat_l[1][1:0];
        end else if (m[2]) begin
            hit  = 1'b1;
            pa   = entry_pa[2];
            wimg = bat_l[2][6:3];
            pp   = bat_l[2][1:0];
        end else if (m[3]) begin
            hit  = 1'b1;
            pa   = entry_pa[3];
            wimg = bat_l[3][6:3];
            pp   = bat_l[3][1:0];
        end
    end

endmodule

module ppc603e_tlb (
    input  logic        clk,
    input  logic        rst,

    // Read request (registered RAM read: outputs valid next cycle)
    input  logic [4:0]  raddr,
    output logic [63:0] rdata_w0,
    output logic [63:0] rdata_w1,
    output logic        v0_q,
    output logic        v1_q,
    output logic        lru_q,

    // LRU update on hit (uses raddr_q latched on the read cycle)
    input  logic        hit_upd,
    input  logic        hit_way,

    // Invalidate both ways at inv_set (tlbie)
    input  logic        inv_en,
    input  logic [4:0]  inv_set,

    // Write selected way at wr_set (tlbld / tlbli)
    input  logic        wr_en,
    input  logic        wr_way,
    input  logic [4:0]  wr_set,
    input  logic [63:0] wr_data
);

    logic [31:0] valid0, valid1, lru;
    logic [4:0]  raddr_q;

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_way0 (
        .clk   (clk),
        .we    (wr_en && !wr_way),
        .waddr (wr_set),
        .wdata (wr_data),
        .re    (1'b1),
        .raddr (raddr),
        .rdata (rdata_w0)
    );

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_way1 (
        .clk   (clk),
        .we    (wr_en && wr_way),
        .waddr (wr_set),
        .wdata (wr_data),
        .re    (1'b1),
        .raddr (raddr),
        .rdata (rdata_w1)
    );

    always_ff @(posedge clk) begin
        if (rst) begin
            valid0  <= 32'd0;
            valid1  <= 32'd0;
            lru     <= 32'd0;
            raddr_q <= 5'd0;
            v0_q    <= 1'b0;
            v1_q    <= 1'b0;
            lru_q   <= 1'b0;
        end else begin
            raddr_q <= raddr;
            v0_q    <= valid0[raddr];
            v1_q    <= valid1[raddr];
            lru_q   <= lru[raddr];

            if (hit_upd)
                lru[raddr_q] <= ~hit_way;

            if (inv_en) begin
                valid0[inv_set] <= 1'b0;
                valid1[inv_set] <= 1'b0;
            end

            if (wr_en) begin
                if (!wr_way) valid0[wr_set] <= 1'b1;
                else         valid1[wr_set] <= 1'b1;
                lru[wr_set] <= ~wr_way;
            end
        end
    end

endmodule
