// SPDX-License-Identifier: GPL-3.0-or-later
// Unit test for m3_hps_loader_bridge (64-byte HPS LWH2F cursor bridge).

#include "Vm3_hps_loader_bridge.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <map>

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_hps_loader_bridge top;
    std::map<uint32_t, uint32_t> mem;
    int checks = 0, failures = 0;

    auto check = [&](const char* name, bool ok, uint64_t got, uint64_t exp) {
        checks++;
        if (ok) {
            std::printf("  %-34s PASS (got=0x%llX)\n", name, (unsigned long long)got);
        } else {
            std::printf("  %-34s FAIL (got=0x%llX exp=0x%llX)\n",
                        name, (unsigned long long)got, (unsigned long long)exp);
            failures++;
        }
    };

    // Fake host slave with configurable stall cycles and 2-cycle read latency
    int host_stall = 0;
    bool rd_pend = false;
    int rd_delay = 0;
    uint32_t rd_val = 0;

    auto tick = [&]() {
        top.clk = 0;
        top.eval();
        bool busy_host = (host_stall > 0);
        if (host_stall > 0) host_stall--;
        top.host_waitrequest = busy_host ? 1 : 0;
        top.host_readdatavalid = 0;
        if (rd_pend) {
            if (rd_delay == 0) {
                top.host_readdatavalid = 1;
                top.host_readdata = rd_val;
                rd_pend = false;
            } else {
                rd_delay--;
            }
        }
        bool do_hw = top.host_write && !top.host_waitrequest;
        bool do_hr = top.host_read && !top.host_waitrequest;
        uint32_t ha = top.host_address;
        uint32_t hd = top.host_writedata;

        top.clk = 1;
        top.eval();

        if (do_hw) mem[ha] = hd;
        if (do_hr) {
            rd_pend = true;
            rd_delay = 1;
            auto it = mem.find(ha);
            rd_val = (it == mem.end()) ? 0xDEADBEEFu : it->second;
        }
    };

    auto avs_write = [&](uint32_t off, uint32_t val) {
        top.avs_address = off;
        top.avs_byteenable = 0xFu;
        top.avs_read = 0;
        top.avs_write = 1;
        top.avs_writedata = val;
        bool accepted = false;
        for (int i = 0; i < 32; ++i) {
            top.clk = 0;
            top.eval();
            top.host_waitrequest = (host_stall > 0) ? 1 : 0;
            if (host_stall > 0) host_stall--;
            top.host_readdatavalid = 0;
            top.eval();
            bool do_acc = !top.avs_waitrequest;
            bool do_hw = top.host_write && !top.host_waitrequest;
            uint32_t ha = top.host_address, hd = top.host_writedata;
            top.clk = 1;
            top.eval();
            if (do_hw) mem[ha] = hd;
            if (do_acc) {
                top.avs_write = 0;
                accepted = true;
            }
            if (top.avs_writeresponsevalid) break;
        }
        top.avs_write = 0;
        return accepted;
    };

    auto avs_read = [&](uint32_t off) {
        top.avs_address = off;
        top.avs_byteenable = 0xFu;
        top.avs_read = 1;
        top.avs_write = 0;
        uint32_t out = 0xBAD0BAD0u;
        for (int i = 0; i < 32; ++i) {
            top.clk = 0;
            top.eval();
            top.host_waitrequest = (host_stall > 0) ? 1 : 0;
            if (host_stall > 0) host_stall--;
            top.host_readdatavalid = 0;
            if (rd_pend) {
                if (rd_delay == 0) {
                    top.host_readdatavalid = 1;
                    top.host_readdata = rd_val;
                    rd_pend = false;
                } else {
                    rd_delay--;
                }
            }
            top.eval();
            bool do_acc = !top.avs_waitrequest;
            bool do_hr = top.host_read && !top.host_waitrequest;
            uint32_t ha = top.host_address;
            top.clk = 1;
            top.eval();
            if (do_hr) {
                rd_pend = true;
                rd_delay = 1;
                auto it = mem.find(ha);
                rd_val = (it == mem.end()) ? 0xDEADBEEFu : it->second;
            }
            if (do_acc) top.avs_read = 0;
            if (top.avs_readdatavalid) {
                out = top.avs_readdata;
                break;
            }
        }
        top.avs_read = 0;
        return out;
    };

    top.rst = 1;
    top.avs_address = 0;
    top.avs_read = 0;
    top.avs_write = 0;
    top.avs_byteenable = 0xF;
    top.avs_writedata = 0;
    top.exec_hold = 0;
    top.grant_valid_mon = 1;
    top.memory_ready_mon = 1;
    top.running_mon = 0;
    top.host_waitrequest = 0;
    top.host_readdatavalid = 0;
    top.host_readdata = 0;
    for (int i = 0; i < 4; ++i) tick();
    top.rst = 0;
    tick();

    check("id_M3H1", avs_read(0x00) == 0x4D334831u, avs_read(0x00), 0x4D334831u);
    uint32_t st = avs_read(0x10);
    check("status_bits", st == 0x00000006u, st, 0x00000006u);

    // Burst write 3 words with Bank B auto-increment and host stalls
    avs_write(0x04, 0x00800000u);
    host_stall = 3; avs_write(0x08, 0x11223344u);
    host_stall = 2; avs_write(0x08, 0x55667788u);
    host_stall = 1; avs_write(0x08, 0x99AABBCCu);
    check("cursor_after_3_writes", avs_read(0x04) == 0x0080000Cu, avs_read(0x04), 0x0080000Cu);

    // Burst read back with auto-increment
    avs_write(0x04, 0x00800000u);
    check("burst_rd_0", avs_read(0x08) == 0x11223344u, mem[0x00800000u], 0x11223344u);
    check("burst_rd_1", avs_read(0x08) == 0x55667788u, mem[0x00800004u], 0x55667788u);
    check("burst_rd_2", avs_read(0x08) == 0x99AABBCCu, mem[0x00800008u], 0x99AABBCCu);

    // Register space (bit 28 = 1): DATA and DATA_NOINC must NOT auto-increment
    const uint32_t reg_addr = (1u << 28) | 0x08u;
    avs_write(0x04, reg_addr);
    avs_write(0x08, 0x52554E21u);
    check("reg_no_auto_inc", avs_read(0x04) == reg_addr, avs_read(0x04), reg_addr);
    check("reg_data_noinc_rd", avs_read(0x0C) == 0x52554E21u, mem[reg_addr], 0x52554E21u);
    check("reg_still_same_addr", avs_read(0x04) == reg_addr, avs_read(0x04), reg_addr);

    if (failures == 0) {
        std::printf("PASS: m3_hps_loader_bridge (%d/%d checks, 0 failures)\n", checks, checks);
        return 0;
    }
    std::printf("FAIL: m3_hps_loader_bridge (%d failures)\n", failures);
    return 1;
}
