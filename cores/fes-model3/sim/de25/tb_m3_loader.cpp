// SPDX-License-Identifier: GPL-3.0-or-later
// Targeted unit test for m3_de25_loader CLR! / RUN! axi_idle backpressure.
// Verifies that after STOP, CLR! is stalled while guest AXI traffic is still
// outstanding (axi_idle == 0), proceeds to CLR_BUSY -> CLR_DONE once axi_idle
// asserts, and releases without deadlock if axi_fault asserts.

#include <cstdint>
#include <cstdio>

#include "Vm3_de25_loader.h"
#include "verilated.h"

namespace {

constexpr uint32_t kRegBase      = (1u << 28);
constexpr uint32_t kRegCmd       = kRegBase + 0x08u;
constexpr uint32_t kRegClrStatus = kRegBase + 0x0Cu;
constexpr uint32_t kCmdRun       = 0x52554E21u;
constexpr uint32_t kCmdStop      = 0x53544F50u;
constexpr uint32_t kCmdClr       = 0x434C5221u;

struct LoaderTB {
    Vm3_de25_loader top;
    int checks = 0;
    int failures = 0;
    uint32_t clear_beats = 0;
    bool req_inflight = false;

    LoaderTB() {
        top.clk = 0;
        top.rst = 1;
        top.memory_reset = 0;
        top.memory_ready = 1;
        top.guest_hold = 0;
        top.axi_fault = 0;
        top.axi_idle = 1;
        top.host_address = 0;
        top.host_byteenable = 0xFu;
        top.host_read = 0;
        top.host_write = 0;
        top.host_writedata = 0;
        top.out_port_e = 0;
        top.out_port_f = 0;
        top.eep_host_rdata = 0;
        top.cap_frame_count = 0;
        top.cap_last_slot = 0;
        top.cap_last_seq = 0;
        top.cap_dropped = 0;
        top.checkstop = 0;
        top.beacon_valid = top.beacon_frame = 0;
        top.dbg_ic_hit = top.dbg_ic_miss = top.dbg_dc_hit = top.dbg_dc_miss = 0;
        top.dbg_lsu_stall = top.dbg_fpu_stall = 0;
        top.dbg_if_wait = top.dbg_if_lsu = top.dbg_if_kill = 0;
        top.dbg_ibus = top.dbg_dbus = top.dbg_render_busy = 0;
        top.dbg_submit = top.fb_flush = top.fb_frame_start = 0;
        top.dbg_buffered = top.fb_scan_ready = 0;
        top.dbg_draw = top.dbg_vblank = 0;
        top.dbg_retire = 0;
        top.fb_frame_done = 0;
        top.fb_scan_fresh = 0;
        top.dbg_pc = 0;
        top.dbg_inst = 0;
        top.dbg_tris_out = 0;
        top.dbg_px_shaded = 0;
        top.dbg_tc_hits = 0;
        top.dbg_tc_misses = 0;
        top.dbg_ppc_int_n = 1;
        top.dbg_r3d_busy = 0;
        top.dbg_scsi_busy = 0;
        top.dbg_snd_boot_valid = 0;
        top.dbg_snd_pc = 0;
        top.dbg_snd_midi_rx_cnt = 0;
        top.dbg_snd_irq_cnt = 0;
        top.dbg_snd_active_slots = 0;
        top.dbg_snd_peak_l = 0;
        top.dbg_snd_peak_r = 0;
        top.dbg_snd_overruns = 0;
        top.dbg_snd_audio_l = 0;
        top.dbg_snd_audio_r = 0;
        top.ldr_started = 0;
        top.ldr_ack = 0;
        top.ldr_rdata = 0;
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

    void tick() {
        top.clk = 0;
        top.eval();

        // Simple 1-cycle ldr_* slave responder
        bool do_start = top.ldr_req && !req_inflight;
        bool do_ack   = req_inflight;
        top.ldr_started = do_start ? 1 : 0;
        top.ldr_ack     = do_ack ? 1 : 0;
        if (do_start && top.ldr_clear_beat) {
            clear_beats++;
        }

        top.clk = 1;
        top.eval();

        if (do_start) req_inflight = true;
        if (do_ack)   req_inflight = false;
    }

    void reset_dut() {
        top.rst = 1;
        for (int i = 0; i < 4; ++i) tick();
        top.rst = 0;
        tick();
    }

    void write_reg(uint32_t addr, uint32_t val, uint8_t be = 0xFu) {
        top.host_address = addr;
        top.host_byteenable = be;
        top.host_read = 0;
        top.host_write = 1;
        top.host_writedata = val;
        for (int i = 0; i < 32; ++i) {
            top.clk = 0;
            top.eval();
            bool accepted = !top.host_waitrequest;
            top.ldr_started = (top.ldr_req && !req_inflight) ? 1 : 0;
            top.ldr_ack     = req_inflight ? 1 : 0;
            top.clk = 1;
            top.eval();
            if (top.ldr_started) req_inflight = true;
            if (top.ldr_ack)     req_inflight = false;
            if (accepted) break;
        }
        top.host_write = 0;
    }

    uint32_t read_reg(uint32_t addr) {
        top.host_address = addr;
        top.host_byteenable = 0xFu;
        top.host_read = 1;
        top.host_write = 0;
        uint32_t val = 0;
        for (int i = 0; i < 32; ++i) {
            top.clk = 0;
            top.eval();
            bool accepted = !top.host_waitrequest;
            top.clk = 1;
            top.eval();
            if (top.host_readdatavalid) val = top.host_readdata;
            if (accepted) {
                top.host_read = 0;
                break;
            }
        }
        top.clk = 0;
        top.eval();
        if (top.host_readdatavalid) val = top.host_readdata;
        top.clk = 1;
        top.eval();
        return val;
    }
};

}  // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    LoaderTB tb;
    tb.reset_dut();

    // Start guest, then STOP with axi_idle=0 (outstanding guest AXI traffic)
    tb.top.axi_idle = 1;
    tb.write_reg(kRegCmd, kCmdRun);
    tb.check("running_after_run", tb.top.running == 1, tb.top.running, 1);

    // Two completions followed by a fresh scan, a repeat and a simultaneous flip.
    tb.top.fb_frame_done = 1;
    tb.tick(); tb.tick();
    tb.top.fb_frame_done = 0;
    tb.top.fb_scan_fresh = 1;
    tb.tick();
    tb.top.fb_scan_fresh = 0;
    tb.tick();
    tb.top.fb_frame_done = tb.top.fb_scan_fresh = 1;
    tb.tick();
    tb.top.fb_frame_done = tb.top.fb_scan_fresh = 0;
    tb.tick();
    uint32_t counts = tb.read_reg(kRegBase + 0x74);
    tb.check("fresh_vs_rendered", counts == 0x20003, counts, 0x20003);

    // VBlank is a level, draw requests are pulses, and the beacon
    // remains live across STOP. Use distinct counts to catch a port swap.
    tb.top.beacon_valid = 1;
    tb.top.beacon_frame = 0x3ffffe;
    for (unsigned i = 0; i < 7; ++i) {
        tb.top.dbg_vblank = i == 1 || i == 2 || i == 5;
        tb.top.dbg_draw = i % 2;
        tb.top.dbg_ic_hit = i < 1;
        tb.top.dbg_ic_miss = i < 2;
        tb.top.dbg_dc_hit = i < 3;
        tb.top.dbg_dc_miss = i < 4;
        tb.top.dbg_ibus = i < 5;
        tb.top.dbg_dbus = i < 6;
        tb.top.dbg_render_busy = i < 7;
        tb.top.dbg_lsu_stall = i < 3;
        tb.top.dbg_fpu_stall = i == 5;
        tb.top.dbg_if_wait = i == 3 || i == 4 ? 2 : 0;
        tb.top.dbg_if_lsu = i < 2;
        tb.top.dbg_if_kill = i == 3;
        tb.tick();
        tb.top.beacon_valid = 0;
        tb.top.beacon_frame = 1;
    }
    tb.top.dbg_render_busy = 0;
    auto lsu = tb.read_reg(kRegBase + 0xE0);
    auto fpu = tb.read_reg(kRegBase + 0xE4);
    tb.check("lsu_stall", lsu == 3, lsu, 3);
    tb.check("fpu_stall", fpu == 1, fpu, 1);

    // Sustained 150 MHz stall delta preservation: 48 clk cycles x delta=2 = 96 events
    for (unsigned i = 0; i < 48; ++i) {
        tb.top.dbg_lsu_stall = 2;
        tb.top.dbg_fpu_stall = 2;
        tb.top.dbg_if_lsu = 2;
        tb.tick();
    }
    tb.top.dbg_if_lsu = 0;
    tb.top.dbg_lsu_stall = 0;
    tb.top.dbg_fpu_stall = 0;
    auto lsu_delta = tb.read_reg(kRegBase + 0xE0);
    auto fpu_delta = tb.read_reg(kRegBase + 0xE4);
    tb.check("lsu_stall_delta_96", lsu_delta == 99, lsu_delta, 99);
    tb.check("fpu_stall_delta_96", fpu_delta == 97, fpu_delta, 97);
    auto wait = tb.read_reg(kRegBase + 0xE8);
    auto overlap = tb.read_reg(kRegBase + 0xEC);
    auto killed = tb.read_reg(kRegBase + 0xF0);
    tb.check("if_wait", wait == 4, wait, 4);
    tb.check("if_lsu", overlap == 98, overlap, 98);
    tb.check("if_kill", killed == 1, killed, 1);
    uint32_t raster = tb.read_reg(kRegBase + 0x78);
    tb.check("beacon_hold", raster == 0x3ffffe, raster, 0x3ffffe);
    uint32_t events = tb.read_reg(kRegBase + 0x7C);
    tb.check("draw_vblank", events == 0x30002, events, 0x30002);
    // Two pairs coalesce. A third arrives on the first start.
    auto sample = [&](unsigned reg) { return tb.read_reg(kRegBase + reg); };
    tb.top.dbg_submit = tb.top.fb_flush = tb.top.dbg_draw = 1;
    tb.tick();
    tb.top.dbg_submit = tb.top.fb_flush = tb.top.dbg_draw = 0;
    tb.tick();
    tb.top.fb_flush = 1;
    tb.tick();
    tb.top.fb_flush = 0;
    tb.tick();
    tb.top.dbg_draw = tb.top.dbg_submit = 1;
    tb.tick();
    tb.top.dbg_draw = tb.top.dbg_submit = 0;
    tb.tick();
    tb.top.fb_frame_start = tb.top.fb_flush = tb.top.dbg_draw = tb.top.dbg_submit = 1;
    tb.tick();
    tb.top.fb_frame_start = tb.top.fb_flush = tb.top.dbg_draw = tb.top.dbg_submit = 0;
    const auto first = sample(0xac), prior = sample(0xf4);
    tb.check("start_selected", first == 0x10002, first, 0x10002);
    const auto lost = sample(0xf8);
    tb.check("one_replaced", lost == 0x10003, lost, 0x10003);
    const auto cmd = sample(0xb0), draw = sample(0xb4), submit = sample(0xb8), start = sample(0xbc);
    tb.check("stamp_cmd", start - cmd == 4, start - cmd, 4);
    tb.check("stamp_draw", start - draw == 2, start - draw, 2);
    tb.check("stamp_submit", start - submit == 2, start - submit, 2);
    tb.check("replaced_timestamp", start - prior == 6, start - prior, 6);
    // The start above consumes pair two while pair three is submitted.
    // Taking pair three without a new submission must leave the count intact.
    tb.top.fb_frame_start = 1;
    tb.tick();
    tb.top.fb_frame_start = 0;
    const auto second = sample(0xac);
    tb.check("consecutive_start", second == 0x20003, second, 0x20003);
    tb.check("same_drop", sample(0xf4) == prior, sample(0xf4), prior);
    tb.top.dbg_submit = tb.top.fb_flush = tb.top.dbg_draw = 1;
    tb.tick();
    tb.top.dbg_submit = tb.top.fb_flush = tb.top.dbg_draw = 0;
    const auto waiting = sample(0xf8);
    tb.check("after_idle", waiting == 0x10004, waiting, 0x10004);
    tb.top.fb_scan_ready = 1;
    tb.top.dbg_buffered = 2;
    tb.tick();
    tb.tick();
    tb.top.fb_scan_fresh = 1;
    tb.tick();
    tb.top.fb_scan_fresh = 0;
    const auto pop = sample(0xcc), ready = sample(0xd0), scan = sample(0xc8);
    tb.check("queued_pop", pop == 0x30002, pop, 0x30002);
    tb.check("eligible", scan - ready == 2, scan - ready, 2);
    tb.top.fb_scan_ready = 0;
    tb.top.dbg_buffered = 0;
    tb.tick();
    tb.top.fb_frame_done = tb.top.fb_scan_fresh = tb.top.fb_scan_ready = 1;
    tb.tick();
    tb.top.fb_frame_done = tb.top.fb_scan_fresh = tb.top.fb_scan_ready = 0;
    const auto now = sample(0xcc), instant = sample(0xd0), complete = sample(0xc4);
    tb.check("immediate", now == 0x40004, now, 0x40004);
    tb.check("completion", instant == complete, instant, complete);
    const auto id = sample(0xdc);
    tb.check("signature", id == 0x44564E4Au, id, 0x44564E4Au);
    for (unsigned i = 0; i < 7; ++i) {
        uint32_t n = tb.read_reg(kRegBase + 0x80 + 4*i);
        tb.check("performance_event", n == i + 1, n, i + 1);
    }

    tb.top.axi_idle = 0;
    tb.write_reg(kRegCmd, kCmdStop);
    tb.check("stopped_with_axi_busy", tb.top.running == 0, tb.top.running, 0);

    counts = tb.read_reg(kRegBase + 0x74);
    tb.check("stop_clears_frames", counts == 0, counts, 0);

    for (unsigned offset = 0x7C; offset <= 0x98; offset += 4) {
        uint32_t n = tb.read_reg(kRegBase + offset);
        tb.check("stop_clears_events", n == 0, n, 0);
    }
    for (unsigned offset = 0xE0; offset <= 0xF0; offset += 4) {
        uint32_t n = tb.read_reg(kRegBase + offset);
        tb.check("stop_clears_stalls", n == 0, n, 0);
    }
    raster = tb.read_reg(kRegBase + 0x78);
    tb.check("beacon_survives_stop", raster == 0x3ffffe, raster, 0x3ffffe);

    // Issue CLR! while axi_idle == 0: host_waitrequest MUST stay 1 for 10 cycles
    tb.top.host_address = kRegCmd;
    tb.top.host_byteenable = 0xFu;
    tb.top.host_read = 0;
    tb.top.host_write = 1;
    tb.top.host_writedata = kCmdClr;

    int stalled_cycles = 0;
    for (int i = 0; i < 10; ++i) {
        tb.top.clk = 0;
        tb.top.eval();
        if (tb.top.host_waitrequest) stalled_cycles++;
        tb.top.clk = 1;
        tb.top.eval();
    }
    tb.check("clr_stalled_while_axi_busy", stalled_cycles == 10, stalled_cycles, 10);

    // Release axi_idle=1: CLR! MUST accept immediately and transition to CLR_BUSY
    tb.top.axi_idle = 1;
    tb.top.clk = 0;
    tb.top.eval();
    bool clr_accepted = !tb.top.host_waitrequest;
    tb.top.clk = 1;
    tb.top.eval();
    tb.top.host_write = 0;
    tb.check("clr_accepted_when_axi_idle", clr_accepted, clr_accepted ? 1 : 0, 1);

    uint32_t st_busy = tb.read_reg(kRegClrStatus);
    tb.check("clr_status_busy", st_busy == 0x4D334301u, st_busy, 0x4D334301u);

    // Drain clear FSM (CLEAR_MAIN_BEATS=8, CLEAR_GFX_BEATS=8)
    for (int i = 0; i < 100; ++i) {
        tb.tick();
        if (!tb.top.ldr_req && !tb.req_inflight && i > 40) break;
    }
    uint32_t st_done = tb.read_reg(kRegClrStatus);
    tb.check("clr_status_done", st_done == 0x4D334302u, st_done, 0x4D334302u);
    tb.check("clr_beats_exact_24", tb.clear_beats == 24u, tb.clear_beats, 24u);

    // Verify guest_hold clears running, blocks RUN!, keeps loader accessible, and does not auto-resume
    tb.write_reg(kRegCmd, kCmdRun);
    tb.check("running_before_guest_hold", tb.top.running == 1, tb.top.running, 1);
    tb.top.guest_hold = 1;
    tb.tick();
    tb.check("guest_hold_clears_running", tb.top.running == 0, tb.top.running, 0);
    tb.write_reg(kRegCmd, kCmdRun);
    tb.check("run_blocked_during_guest_hold", tb.top.running == 0, tb.top.running, 0);
    uint32_t id_during_hold = tb.read_reg(kRegBase + 0x00u);
    tb.check("loader_accessible_in_guest_hold", id_during_hold == 0x4D334C31u, id_during_hold, 0x4D334C31u);
    tb.top.guest_hold = 0;
    tb.tick();
    tb.check("no_auto_resume_after_guest_hold", tb.top.running == 0, tb.top.running, 0);

    // Verify axi_fault releases host_waitrequest on CLR! and RUN! without deadlock
    tb.top.axi_idle = 0;
    tb.top.axi_fault = 1;
    tb.top.host_address = kRegCmd;
    tb.top.host_byteenable = 0xFu;
    tb.top.host_write = 1;
    tb.top.host_writedata = kCmdClr;
    tb.top.clk = 0;
    tb.top.eval();
    bool clr_unblocked_fault = !tb.top.host_waitrequest;
    tb.top.clk = 1;
    tb.top.eval();
    tb.check("clr_no_deadlock_on_axi_fault", clr_unblocked_fault, clr_unblocked_fault ? 1 : 0, 1);

    tb.top.host_writedata = kCmdRun;
    tb.top.clk = 0;
    tb.top.eval();
    bool run_unblocked_fault = !tb.top.host_waitrequest;
    tb.top.clk = 1;
    tb.top.eval();
    tb.top.host_write = 0;
    tb.check("run_no_deadlock_on_axi_fault", run_unblocked_fault, run_unblocked_fault ? 1 : 0, 1);

    // Verify INPUT_ADC_LO (0x9C) and INPUT_ADC_HI (0xA0) reset, full write, and byte-enabled writes
    uint32_t adc_lo = tb.read_reg(kRegBase + 0x9Cu);
    uint32_t adc_hi = tb.read_reg(kRegBase + 0xA0u);
    tb.check("adc_lo_reset", adc_lo == 0x80808080u, adc_lo, 0x80808080u);
    tb.check("adc_hi_reset", adc_hi == 0x80808080u, adc_hi, 0x80808080u);
    tb.write_reg(kRegBase + 0x9Cu, 0x33221100u);
    tb.write_reg(kRegBase + 0xA0u, 0x77665544u);
    tb.write_reg(kRegBase + 0x9Cu, 0x0000AA00u, 0x2u);
    tb.write_reg(kRegBase + 0xA0u, 0xBB000000u, 0x8u);
    adc_lo = tb.read_reg(kRegBase + 0x9Cu);
    adc_hi = tb.read_reg(kRegBase + 0xA0u);
    tb.check("adc_lo_write_be", adc_lo == 0x3322AA00u, adc_lo, 0x3322AA00u);
    tb.check("adc_hi_write_be", adc_hi == 0xBB665544u, adc_hi, 0xBB665544u);
    tb.check("adc_out_port", tb.top.in_adc == 0xBB6655443322AA00ULL, tb.top.in_adc, 0xBB6655443322AA00ULL);

    // Verify DBG_SND_OVERRUNS (0xA4) readback
    uint32_t ov0 = tb.read_reg(kRegBase + 0xA4u);
    tb.check("snd_overruns_reset", ov0 == 0u, ov0, 0u);
    tb.top.dbg_snd_overruns = 0x1234u;
    uint32_t ov1 = tb.read_reg(kRegBase + 0xA4u);
    tb.check("snd_overruns_read", ov1 == 0x1234u, ov1, 0x1234u);

    // Verify CFG (0xA8) resets to 0, latches step15 (bit 0) and step20 (bit 1) while !running,
    // ignores writes while running.
    uint32_t cfg0 = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_reset", cfg0 == 0u && tb.top.cfg_step15 == 0 && tb.top.cfg_step20 == 0, cfg0, 0u);
    tb.write_reg(kRegBase + 0xA8u, 0xFFFF0001u);
    uint32_t cfg1 = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_step15_write", cfg1 == 1u && tb.top.cfg_step15 == 1 && tb.top.cfg_step20 == 0, cfg1, 1u);
    // Byte enable mask excluding lane 0 leaves step15 unchanged
    tb.write_reg(kRegBase + 0xA8u, 0x00000000u, 0xEu);
    uint32_t cfg2 = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_step15_be_preserve", cfg2 == 1u && tb.top.cfg_step15 == 1, cfg2, 1u);
    // Step 2.0 write (bit 1 = 0x02)
    tb.write_reg(kRegBase + 0xA8u, 0x00000002u);
    uint32_t cfg20 = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_step20_write", cfg20 == 2u && tb.top.cfg_step15 == 0 && tb.top.cfg_step20 == 1, cfg20, 2u);
    // Running guard: reset clear_status via a clean rst pulse, re-set step15, RUN!, verify writes ignored
    tb.top.rst = 1; tb.tick(); tb.tick(); tb.top.rst = 0; tb.tick();
    tb.write_reg(kRegBase + 0xA8u, 0x00000001u);
    tb.top.memory_reset = 0;
    tb.top.memory_ready = 1;
    tb.top.guest_hold = 0;
    tb.top.axi_fault = 0;
    tb.top.axi_idle = 1;
    tb.write_reg(kRegBase + 0x08u, 0x52554E21u); // CMD_RUN
    tb.write_reg(kRegBase + 0xA8u, 0x00000002u);
    uint32_t cfg3 = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_step15_locked_while_running", tb.top.running == 1 && cfg3 == 1u && tb.top.cfg_step15 == 1 && tb.top.cfg_step20 == 0, cfg3, 1u);
    tb.write_reg(kRegBase + 0x08u, 0x53544F50u); // CMD_STOP
    tb.write_reg(kRegBase + 0xA8u, 0x00000002u);
    uint32_t cfg20b = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_step20_after_stop", tb.top.running == 0 && cfg20b == 2u && tb.top.cfg_step15 == 0 && tb.top.cfg_step20 == 1, cfg20b, 2u);
    tb.write_reg(kRegBase + 0xA8u, 0x00000000u);
    uint32_t cfg4 = tb.read_reg(kRegBase + 0xA8u);
    tb.check("cfg_step15_clear_after_stop", tb.top.running == 0 && cfg4 == 0u && tb.top.cfg_step15 == 0 && tb.top.cfg_step20 == 0, cfg4, 0u);

    if (tb.failures == 0) {
        std::printf("PASS: m3_de25_loader axi_idle backpressure (%d/%d checks, 0 failures)\n",
                    tb.checks, tb.checks);
        return 0;
    }
    std::printf("FAIL: m3_de25_loader axi_idle backpressure (%d failures)\n", tb.failures);
    return 1;
}
