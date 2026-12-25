// SPDX-License-Identifier: GPL-3.0-or-later
// Targeted unit test for m3_fvc1_capture EOF backpressure handling.
// Verifies that overlapping frames arriving while ST_WRITE_ONE is stalled on
// EOF trailer writes (write_kind == 1 at +0x1FFFD, write_kind == 2 at +0x1FFFC)
// are dropped cleanly without corrupting the in-flight frame's trailer,
// timestamp, sequence number, slot rotation, or cap_dropped counter.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "Vm3_fvc1_capture.h"
#include "verilated.h"

namespace {

constexpr uint32_t kCaptureBase = 0x000A0000u;
constexpr uint32_t kSlotWords   = 0x00020000u;
constexpr uint32_t kNumSlots    = 3u;
constexpr uint32_t kWinWords    = kSlotWords * kNumSlots;
constexpr uint32_t kWidth       = 496u;
constexpr uint32_t kHeight      = 384u;
constexpr uint32_t kStrideWords = 200u;
constexpr uint32_t kFvc1Magic   = 0x31435646u;

struct Word128 {
    uint32_t w[4] = {0, 0, 0, 0};
};

struct TestBench {
    Vm3_fvc1_capture top;
    std::vector<Word128> mem;
    uint32_t slot_writes[kNumSlots] = {0, 0, 0};

    bool     in_burst = false;
    uint32_t burst_addr = 0;
    uint32_t burst_rem = 0;
    bool     waitreq = false;

    uint64_t cyc = 0;
    uint64_t clocks_val = 0;
    int      checks = 0;
    int      failures = 0;

    TestBench() : mem(kWinWords) {
        top.clk = 0;
        top.rst = 1;
        top.vid_de = 0;
        top.vid_x = 0;
        top.vid_y = 0;
        top.vid_rgb = 0;
        top.vid_frame_done = 0;
        top.beacon_valid = 0;
        top.beacon_word = 0;
        top.clocks = 0;
        top.cap_avm_waitrequest = 0;
        top.eval();
    }

    void check(const char* name, bool ok, uint64_t got, uint64_t exp) {
        checks++;
        if (ok) {
            std::printf("  %-34s PASS (got=0x%llX)\n", name, (unsigned long long)got);
        } else {
            std::printf("  %-34s FAIL (got=0x%llX exp=0x%llX)\n",
                        name, (unsigned long long)got, (unsigned long long)exp);
            failures++;
        }
    }

    void apply_write(uint32_t addr, uint32_t be, const uint32_t data[4]) {
        if (addr < kCaptureBase || addr >= kCaptureBase + kWinWords) {
            std::printf("  [FAIL] out-of-range write addr=0x%08X\n", addr);
            failures++;
            return;
        }
        uint32_t off = addr - kCaptureBase;
        uint32_t slot = off / kSlotWords;
        if (slot < kNumSlots) {
            slot_writes[slot]++;
        }
        for (int b = 0; b < 16; ++b) {
            if (be & (1u << b)) {
                int wi = b / 4;
                int shift = (b % 4) * 8;
                mem[off].w[wi] = (mem[off].w[wi] & ~(0xFFu << shift)) |
                                 (data[wi] & (0xFFu << shift));
            }
        }
    }

    void step(bool force_wait = false) {
        top.clocks = clocks_val;
        top.cap_avm_waitrequest = force_wait ? 1 : 0;
        top.clk = 0;
        top.eval();

        // Capture Avalon-MM write accepted on this rising edge
        bool do_write = top.cap_avm_write && !top.cap_avm_waitrequest;
        uint32_t waddr = top.cap_avm_address;
        uint32_t wbc   = top.cap_avm_burstcount;
        uint32_t wbe   = top.cap_avm_byteenable;
        uint32_t wdata[4];
        wdata[0] = top.cap_avm_writedata[0];
        wdata[1] = top.cap_avm_writedata[1];
        wdata[2] = top.cap_avm_writedata[2];
        wdata[3] = top.cap_avm_writedata[3];

        top.clk = 1;
        top.eval();

        if (do_write) {
            if (!in_burst) {
                if (wbc == 0 || wbc > 64) {
                    std::printf("  [FAIL] invalid burstcount=%u at addr=0x%08X\n", wbc, waddr);
                    failures++;
                }
                burst_addr = waddr;
                burst_rem = wbc;
                in_burst = true;
            }
            apply_write(burst_addr, wbe, wdata);
            burst_addr++;
            burst_rem--;
            if (burst_rem == 0) in_burst = false;
        }
        cyc++;
    }

    void reset_dut() {
        top.rst = 1;
        for (int i = 0; i < 8; ++i) step(false);
        top.rst = 0;
        // Wait for ST_INIT to clear all 3 slot trailers (9 writes)
        for (int i = 0; i < 64; ++i) step(false);
        std::memset(slot_writes, 0, sizeof(slot_writes));
    }

    // Drive one full 496x384 frame with optional stall trigger.
    // stall_on_addr: if non-zero, once a write to that word address is asserted,
    //                waitrequest is held high until release_after_frame_done.
    void drive_frame(uint64_t sof_stamp, uint32_t rgb_seed, bool hold_wait = false) {
        clocks_val = sof_stamp;
        for (uint32_t y = 0; y < kHeight; ++y) {
            for (uint32_t x = 0; x < kWidth; ++x) {
                top.vid_de = 1;
                top.vid_x = x;
                top.vid_y = y;
                top.vid_rgb = rgb_seed ^ ((y << 8) | x);
                top.vid_frame_done = (y == kHeight - 1 && x == kWidth - 1) ? 1 : 0;
                step(hold_wait);
            }
            top.vid_de = 0;
            top.vid_frame_done = 0;
            for (int h = 0; h < 24; ++h) step(hold_wait);
        }
    }

    bool wait_until_write_addr(uint32_t target_addr, int max_cyc, bool hold_after) {
        for (int i = 0; i < max_cyc; ++i) {
            top.clocks = clocks_val;
            top.cap_avm_waitrequest = 0;
            top.clk = 0;
            top.eval();
            if (top.cap_avm_write && top.cap_avm_address == target_addr) {
                if (hold_after) {
                    // Do NOT accept this write; keep waitrequest=1
                    return true;
                }
            }
            // Normal accept step
            bool do_write = top.cap_avm_write;
            uint32_t waddr = top.cap_avm_address;
            uint32_t wbc   = top.cap_avm_burstcount;
            uint32_t wbe   = top.cap_avm_byteenable;
            uint32_t wdata[4] = {
                top.cap_avm_writedata[0],
                top.cap_avm_writedata[1],
                top.cap_avm_writedata[2],
                top.cap_avm_writedata[3],
            };
            top.clk = 1;
            top.eval();
            if (do_write) {
                if (!in_burst) {
                    burst_addr = waddr;
                    burst_rem = wbc;
                    in_burst = true;
                }
                apply_write(burst_addr, wbe, wdata);
                burst_addr++;
                burst_rem--;
                if (burst_rem == 0) in_burst = false;
            }
            cyc++;
        }
        return false;
    }

    void drain(int cycles) {
        top.vid_de = 0;
        top.vid_frame_done = 0;
        for (int i = 0; i < cycles; ++i) step(false);
    }

    uint64_t read_stamp(uint32_t slot) const {
        const Word128& t = mem[slot * kSlotWords + 0x1FFFCu];
        return (uint64_t(t.w[3]) << 32) | uint64_t(t.w[2]);
    }

    uint32_t read_magic(uint32_t slot) const {
        return mem[slot * kSlotWords + 0x1FFFDu].w[0];
    }

    uint32_t read_seq_1FFFD(uint32_t slot) const {
        return mem[slot * kSlotWords + 0x1FFFDu].w[2];
    }

    uint32_t read_seq_1FFFC(uint32_t slot) const {
        return mem[slot * kSlotWords + 0x1FFFCu].w[0];
    }

    uint32_t read_dims_1FFFC(uint32_t slot) const {
        return mem[slot * kSlotWords + 0x1FFFCu].w[1];
    }

    uint32_t read_flags_1FFFD(uint32_t slot) const {
        return mem[slot * kSlotWords + 0x1FFFDu].w[3];
    }
};

}  // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    TestBench tb;
    tb.reset_dut();

    // -------------------------------------------------------------------------
    // Case 1: Stall during write_kind == 1 (+0x1FFFD EOF write) across Frame 2
    // -------------------------------------------------------------------------
    const uint64_t kStamp1 = 0x1111222233334444ULL;
    const uint64_t kStamp2 = 0x9999AAAABBBBCCCCULL;
    const uint64_t kStamp3 = 0x123456789ABCDEF0ULL;
    const uint64_t kStamp4 = 0xDEADBEEFCAFEBABEULL;
    const uint64_t kStamp5 = 0x0F1E2D3C4B5A6978ULL;

    // Drive Frame 1 with waitrequest=0
    tb.drive_frame(kStamp1, 0x00112233u, false);

    // Wait until write_kind == 1 begins writing Slot 0 trailer +0x1FFFD, then stall
    const uint32_t s0_1fffd = kCaptureBase + 0x1FFFDu;
    bool hit_wk1 = tb.wait_until_write_addr(s0_1fffd, 10000, true);
    tb.check("hit_wk1_slot0_1FFFD", hit_wk1, hit_wk1 ? 1 : 0, 1);

    // Snapshot slot 1 write count right before overlapping Frame 2
    uint32_t s1_writes_before_f2 = tb.slot_writes[1];

    // Hold waitrequest=1 across ALL of Frame 2 (SOF, all pixels, vid_frame_done)
    tb.drive_frame(kStamp2, 0x00FF00FFu, true);

    // Release waitrequest=0 so Frame 1 finishes its +0x1FFFD and +0x1FFFC EOF writes
    tb.drain(256);

    const uint32_t exp_dims = (kHeight << 16) | kWidth;
    const uint32_t exp_flags = (3u << 30) | (kHeight << 20) | (kWidth << 10) | kHeight;
    tb.check("f1_slot0_magic", tb.read_magic(0) == kFvc1Magic, tb.read_magic(0), kFvc1Magic);
    tb.check("f1_slot0_seq_1FFFD", tb.read_seq_1FFFD(0) == 1u, tb.read_seq_1FFFD(0), 1u);
    tb.check("f1_slot0_flags_1FFFD", tb.read_flags_1FFFD(0) == exp_flags, tb.read_flags_1FFFD(0), exp_flags);
    tb.check("f1_slot0_seq_1FFFC", tb.read_seq_1FFFC(0) == 1u, tb.read_seq_1FFFC(0), 1u);
    tb.check("f1_slot0_dims_1FFFC", tb.read_dims_1FFFC(0) == exp_dims, tb.read_dims_1FFFC(0), exp_dims);
    tb.check("f1_slot0_stamp_preserved", tb.read_stamp(0) == kStamp1, tb.read_stamp(0), kStamp1);
    tb.check("f2_no_slot1_writes", tb.slot_writes[1] == s1_writes_before_f2,
             tb.slot_writes[1], s1_writes_before_f2);
    tb.check("f2_cap_frame_count_1", tb.top.cap_frame_count == 1u, tb.top.cap_frame_count, 1u);
    tb.check("f2_cap_last_slot_0", tb.top.cap_last_slot == 0u, tb.top.cap_last_slot, 0u);
    tb.check("f2_cap_last_seq_1", tb.top.cap_last_seq == 1u, tb.top.cap_last_seq, 1u);
    tb.check("f2_cap_dropped_1", tb.top.cap_dropped == 1u, tb.top.cap_dropped, 1u);

    // -------------------------------------------------------------------------
    // Case 2: Frame 3 commits cleanly to slot 1, seq 2; stall during write_kind == 2
    //         (+0x1FFFC write) while Frame 4 runs, verify Frame 4 is dropped
    // -------------------------------------------------------------------------
    tb.drive_frame(kStamp3, 0x00445566u, false);

    const uint32_t s1_1fffc = kCaptureBase + kSlotWords + 0x1FFFCu;
    bool hit_wk2 = tb.wait_until_write_addr(s1_1fffc, 10000, true);
    tb.check("hit_wk2_slot1_1FFFC", hit_wk2, hit_wk2 ? 1 : 0, 1);

    uint32_t s2_writes_before_f4 = tb.slot_writes[2];

    // Hold waitrequest=1 across ALL of Frame 4
    tb.drive_frame(kStamp4, 0x00AA55AAu, true);

    // Release waitrequest=0 so Frame 3 finishes its +0x1FFFC write
    tb.drain(256);

    tb.check("f3_slot1_magic", tb.read_magic(1) == kFvc1Magic, tb.read_magic(1), kFvc1Magic);
    tb.check("f3_slot1_seq_1FFFD", tb.read_seq_1FFFD(1) == 2u, tb.read_seq_1FFFD(1), 2u);
    tb.check("f3_slot1_seq_1FFFC", tb.read_seq_1FFFC(1) == 2u, tb.read_seq_1FFFC(1), 2u);
    tb.check("f3_slot1_stamp_preserved", tb.read_stamp(1) == kStamp3, tb.read_stamp(1), kStamp3);
    tb.check("f4_no_slot2_writes", tb.slot_writes[2] == s2_writes_before_f4,
             tb.slot_writes[2], s2_writes_before_f4);
    tb.check("f4_cap_frame_count_2", tb.top.cap_frame_count == 2u, tb.top.cap_frame_count, 2u);
    tb.check("f4_cap_last_slot_1", tb.top.cap_last_slot == 1u, tb.top.cap_last_slot, 1u);
    tb.check("f4_cap_last_seq_2", tb.top.cap_last_seq == 2u, tb.top.cap_last_seq, 2u);
    tb.check("f4_cap_dropped_2", tb.top.cap_dropped == 2u, tb.top.cap_dropped, 2u);

    // -------------------------------------------------------------------------
    // Case 3: Frame 5 commits cleanly to slot 2, seq 3 with no extra drops
    // -------------------------------------------------------------------------
    tb.drive_frame(kStamp5, 0x00778899u, false);
    tb.drain(2000);

    tb.check("f5_slot2_magic", tb.read_magic(2) == kFvc1Magic, tb.read_magic(2), kFvc1Magic);
    tb.check("f5_slot2_seq_1FFFC", tb.read_seq_1FFFC(2) == 3u, tb.read_seq_1FFFC(2), 3u);
    tb.check("f5_slot2_stamp_preserved", tb.read_stamp(2) == kStamp5, tb.read_stamp(2), kStamp5);
    tb.check("f5_cap_frame_count_3", tb.top.cap_frame_count == 3u, tb.top.cap_frame_count, 3u);
    tb.check("f5_cap_last_slot_2", tb.top.cap_last_slot == 2u, tb.top.cap_last_slot, 2u);
    tb.check("f5_cap_last_seq_3", tb.top.cap_last_seq == 3u, tb.top.cap_last_seq, 3u);
    tb.check("f5_cap_dropped_still_2", tb.top.cap_dropped == 2u, tb.top.cap_dropped, 2u);

    // Sanity check stride/pixel beat from Frame 5 row 0 word 0
    uint32_t expected_px0 = (0x00778899u ^ 0u) & 0x00FFFFFFu;
    uint32_t got_px0 = tb.mem[2u * kSlotWords].w[0];
    tb.check("f5_slot2_row0_px0", got_px0 == expected_px0, got_px0, expected_px0);

    // -------------------------------------------------------------------------
    // Case 4: Cancelled SOF under beacon backpressure must NOT overwrite pixels
    //         in previously committed slot 0 (wrapped back to slot 0 after F5).
    // -------------------------------------------------------------------------
    const uint32_t s0_row0_px0_before = tb.mem[0].w[0];
    const uint32_t s0_row1_px0_before = tb.mem[kStrideWords].w[0];
    const uint32_t s0_magic_before    = tb.read_magic(0);
    const uint32_t s0_seq_before      = tb.read_seq_1FFFD(0);
    const uint64_t s0_stamp_before    = tb.read_stamp(0);
    const uint32_t s0_writes_before   = tb.slot_writes[0];

    // Queue a beacon and stall ST_WRITE_ONE on its write (+0x1FFFE)
    tb.top.beacon_valid = 1;
    tb.top.beacon_word = 0x00010203u;
    tb.step(false);
    tb.top.beacon_valid = 0;

    const uint32_t s0_1fffe = kCaptureBase + 0x1FFFEu;
    bool hit_beacon = tb.wait_until_write_addr(s0_1fffe, 100, true);
    tb.check("f6_hit_beacon_1FFFE", hit_beacon, hit_beacon ? 1 : 0, 1);

    // Hold waitrequest=1 across rows 0, 1, 2 of Frame 6 so rows 0 & 1 enqueue
    // while row 2 hits bank_in_use and cancels sof_pending.
    tb.clocks_val = 0xAAAA555511112222ULL;
    for (uint32_t y = 0; y < kHeight; ++y) {
        bool stall_line = (y < 3u);
        for (uint32_t x = 0; x < kWidth; ++x) {
            tb.top.vid_de = 1;
            tb.top.vid_x = x;
            tb.top.vid_y = y;
            tb.top.vid_rgb = 0x0055AA55u ^ ((y << 8) | x);
            tb.top.vid_frame_done = (y == kHeight - 1 && x == kWidth - 1) ? 1 : 0;
            tb.step(stall_line);
        }
        tb.top.vid_de = 0;
        tb.top.vid_frame_done = 0;
        for (int h = 0; h < 24; ++h) tb.step(stall_line);
    }
    tb.drain(256);

    tb.check("f6_s0_row0_unchanged", tb.mem[0].w[0] == s0_row0_px0_before,
             tb.mem[0].w[0], s0_row0_px0_before);
    tb.check("f6_s0_row1_unchanged", tb.mem[kStrideWords].w[0] == s0_row1_px0_before,
             tb.mem[kStrideWords].w[0], s0_row1_px0_before);
    tb.check("f6_s0_magic_unchanged", tb.read_magic(0) == s0_magic_before,
             tb.read_magic(0), s0_magic_before);
    tb.check("f6_s0_seq_unchanged", tb.read_seq_1FFFD(0) == s0_seq_before,
             tb.read_seq_1FFFD(0), s0_seq_before);
    tb.check("f6_s0_stamp_unchanged", tb.read_stamp(0) == s0_stamp_before,
             tb.read_stamp(0), s0_stamp_before);
    // Only the single beacon write (+0x1FFFE) may have touched slot 0
    tb.check("f6_s0_only_beacon_write", tb.slot_writes[0] == s0_writes_before + 1u,
             tb.slot_writes[0], s0_writes_before + 1u);
    tb.check("f6_cap_frame_count_still_3", tb.top.cap_frame_count == 3u,
             tb.top.cap_frame_count, 3u);
    tb.check("f6_cap_dropped_3", tb.top.cap_dropped == 3u,
             tb.top.cap_dropped, 3u);

    // Frame 7 commits cleanly into slot 0 after cancelled Frame 6
    const uint64_t kStamp7 = 0x2468ACE013579BDFULL;
    tb.drive_frame(kStamp7, 0x0013579Bu, false);
    tb.drain(2000);

    tb.check("f7_slot0_magic", tb.read_magic(0) == kFvc1Magic, tb.read_magic(0), kFvc1Magic);
    tb.check("f7_slot0_stamp", tb.read_stamp(0) == kStamp7, tb.read_stamp(0), kStamp7);
    tb.check("f7_cap_frame_count_4", tb.top.cap_frame_count == 4u, tb.top.cap_frame_count, 4u);
    tb.check("f7_cap_last_slot_0", tb.top.cap_last_slot == 0u, tb.top.cap_last_slot, 0u);
    tb.check("f7_cap_dropped_still_3", tb.top.cap_dropped == 3u, tb.top.cap_dropped, 3u);

    if (tb.failures == 0) {
        std::printf("PASS: m3_fvc1_capture EOF backpressure (cyc=%llu, %d/%d checks, 0 failures)\n",
                    (unsigned long long)tb.cyc, tb.checks, tb.checks);
        return 0;
    }
    std::printf("FAIL: m3_fvc1_capture EOF backpressure (%d failures)\n", tb.failures);
    return 1;
}
