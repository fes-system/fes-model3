// SPDX-License-Identifier: GPL-3.0-or-later
// Static AArch64 HPS loader & telemetry tool for the DE25-Nano Model 3 Option 2
// core (m3_hps_loader_bridge at LWH2F 0x2001_0440).
//
// Subcommands:
//   probe                        Read M3H1 + M3L1 IDs, status, and telemetry
//   clear                        Issue STOP + CLR! and wait for CLR_DONE
//   run                          Issue CMD = RUN!
//   stop                         Issue CMD = STOP
//   load <hex_off> <file>        Stream binary file into Bank B via DATA auto-inc
//   read32 <hex_addr>            Read one 32-bit word from Bank B or M3L1 regs
//   write32 <hex_addr> <hex_val> Write one 32-bit word to Bank B or M3L1 regs
//   diag                         Load synthetic 2D+3D Model 3 bring-up ROM and RUN!
//   watch <seconds>              Poll telemetry every 250 ms

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <map>
#include <string>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

constexpr off_t    kLwh2fPage    = 0x20010000;
constexpr size_t   kPageSize     = 0x1000;
constexpr size_t   kBridgeOffset = 0x0440; // pb_cpu_0 0x10440

// m3_hps_loader_bridge registers (byte offset)
constexpr size_t kBrId         = 0x00; // "M3H1" (0x4D334831)
constexpr size_t kBrAddr       = 0x04;
constexpr size_t kBrData       = 0x08;
constexpr size_t kBrDataNoInc  = 0x0C;
constexpr size_t kBrStatus     = 0x10;

// m3_de25_loader register page (bit 28 = 1)
constexpr uint32_t kRegBase     = (1u << 28);
constexpr uint32_t kRegId       = kRegBase + 0x00; // "M3L1" (0x4D334C31)
constexpr uint32_t kRegStatus   = kRegBase + 0x04;
constexpr uint32_t kRegCmd      = kRegBase + 0x08;
constexpr uint32_t kRegClrStat  = kRegBase + 0x0C;
constexpr uint32_t kRegCapInfo  = kRegBase + 0x10;
constexpr uint32_t kRegCapSeq   = kRegBase + 0x14;
constexpr uint32_t kRegDbgPc    = kRegBase + 0x18;
constexpr uint32_t kRegDbgInst  = kRegBase + 0x1C;
constexpr uint32_t kRegRetire   = kRegBase + 0x20;
constexpr uint32_t kRegPxShaded = kRegBase + 0x24;
constexpr uint32_t kRegTrisOut  = kRegBase + 0x28;
constexpr uint32_t kRegTcHits    = kRegBase + 0x2C;
constexpr uint32_t kRegTcMisses  = kRegBase + 0x30;
constexpr uint32_t kRegInputSysP1 = kRegBase + 0x34;
constexpr uint32_t kRegInputSysB1 = kRegBase + 0x38;
constexpr uint32_t kRegCapDrop   = kRegBase + 0x48;
constexpr uint32_t kRegDbgLed    = kRegBase + 0x4C;
constexpr uint32_t kRegDbgSrr0   = kRegBase + 0x50;
constexpr uint32_t kRegDbgSrr1   = kRegBase + 0x54;
constexpr uint32_t kRegDbgDar    = kRegBase + 0x58;
constexpr uint32_t kRegDbgDsisr  = kRegBase + 0x5C;
constexpr uint32_t kRegDbgLr     = kRegBase + 0x60;
constexpr uint32_t kRegSndPc     = kRegBase + 0x64;
constexpr uint32_t kRegSndStat   = kRegBase + 0x68;
constexpr uint32_t kRegSndAudio  = kRegBase + 0x6C;
constexpr uint32_t kRegSndSample = kRegBase + 0x70;

constexpr uint32_t kRegFrames   = kRegBase + 0x74;
constexpr uint32_t kRegVSync    = kRegBase + 0x78;
constexpr uint32_t kRegTilegen  = kRegBase + 0x7C;
constexpr uint32_t kRegIcHit    = kRegBase + 0x80;
constexpr uint32_t kRegIcMiss   = kRegBase + 0x84;
constexpr uint32_t kRegDcHit    = kRegBase + 0x88;
constexpr uint32_t kRegDcMiss   = kRegBase + 0x8C;
constexpr uint32_t kRegIBus     = kRegBase + 0x90;
constexpr uint32_t kRegDBus     = kRegBase + 0x94;
constexpr uint32_t kRegR3dClock = kRegBase + 0x98;
constexpr uint32_t kRegLsuStall = kRegBase + 0xE0;
constexpr uint32_t kRegFpuStall = kRegBase + 0xE4;
constexpr uint32_t kRegIfWait   = kRegBase + 0xE8;
constexpr uint32_t kRegIfLsu    = kRegBase + 0xEC;
constexpr uint32_t kRegIfKill   = kRegBase + 0xF0;

constexpr uint32_t kCmdRun      = 0x52554E21u; // "RUN!"
constexpr uint32_t kCmdStop     = 0x53544F50u; // "STOP"
constexpr uint32_t kCmdClr      = 0x434C5221u; // "CLR!"
constexpr uint32_t kClrDone     = 0x4D334302u;
constexpr uint32_t kClrFailed   = 0x4D334303u;

constexpr uint32_t kMainRamBase = 0x00000000u;
constexpr uint32_t kFixedCrom   = 0x00800000u;
constexpr uint32_t kVromBase    = 0x04000000u;
constexpr uint32_t kBankedBase  = 0x08000000u;
constexpr int      kScreenW     = 496;
constexpr int      kScreenH     = 384;

struct M3Bridge {
    int fd = -1;
    volatile uint32_t* regs = nullptr;

    ~M3Bridge() {
        if (regs && regs != MAP_FAILED) munmap((void*)const_cast<uint32_t*>(regs), kPageSize);
        if (fd >= 0) close(fd);
    }

    bool open_dev() {
        fd = open("/dev/mem", O_RDWR | O_SYNC);
        if (fd < 0) {
            std::perror("open /dev/mem");
            return false;
        }
        void* p = mmap(nullptr, kPageSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, kLwh2fPage);
        if (p == MAP_FAILED) {
            std::perror("mmap");
            return false;
        }
        regs = reinterpret_cast<volatile uint32_t*>(reinterpret_cast<uint8_t*>(p) + kBridgeOffset);
        return true;
    }

    inline uint32_t br_rd(size_t off) {
        __sync_synchronize();
        uint32_t v = regs[off / 4];
        __sync_synchronize();
        return v;
    }

    inline void br_wr(size_t off, uint32_t v) {
        __sync_synchronize();
        regs[off / 4] = v;
        __sync_synchronize();
    }

    uint32_t read32(uint32_t addr) {
        br_wr(kBrAddr, addr);
        return br_rd(kBrDataNoInc);
    }

    void write32(uint32_t addr, uint32_t val) {
        br_wr(kBrAddr, addr);
        br_wr(kBrDataNoInc, val);
    }

    void stage_be32(uint32_t base, uint32_t off, uint32_t v) {
        uint32_t le = ((v & 0xFFu) << 24) | ((v & 0xFF00u) << 8) | ((v >> 8) & 0xFF00u) | (v >> 24);
        write32(base + off, le);
    }
};

void print_perf(M3Bridge& b) {
    const uint32_t vsync = b.read32(kRegVSync);
    const uint32_t tg = b.read32(kRegTilegen);
    const uint32_t ic_hit = b.read32(kRegIcHit);
    const uint32_t ic_miss = b.read32(kRegIcMiss);
    const uint32_t dc_hit = b.read32(kRegDcHit);
    const uint32_t dc_miss = b.read32(kRegDcMiss);
    const uint32_t ibus = b.read32(kRegIBus);
    const uint32_t dbus = b.read32(kRegDBus);
    const uint32_t r3d = b.read32(kRegR3dClock);
    const uint32_t lsu = b.read32(kRegLsuStall);
    const uint32_t fpu = b.read32(kRegFpuStall);
    const uint32_t if_wait = b.read32(kRegIfWait);
    const uint32_t if_lsu = b.read32(kRegIfLsu);
    const uint32_t if_kill = b.read32(kRegIfKill);
    std::printf("VSYNC=%u VBL=%u DRAW=%u IC_HIT=%u IC_MISS=%u DC_HIT=%u DC_MISS=%u "
                "IBUS=%u DBUS=%u R3D_CLK=%u LSU_WAIT=%u FPU_WAIT=%u "
                "IF_WAIT=%u IF_LSU=%u IF_KILL=%u\n",
                vsync, tg & 0xFFFFu, tg >> 16, ic_hit, ic_miss, dc_hit, dc_miss, ibus, dbus, r3d, lsu, fpu,
                if_wait, if_lsu, if_kill);
}

void print_probe(M3Bridge& b) {
    uint32_t hid = b.br_rd(kBrId);
    uint32_t hst = b.br_rd(kBrStatus);
    uint32_t lid = b.read32(kRegId);
    uint32_t lst = b.read32(kRegStatus);
    uint32_t cst = b.read32(kRegClrStat);
    uint32_t cin = b.read32(kRegCapInfo);
    uint32_t csq = b.read32(kRegCapSeq);
    uint32_t cdr = b.read32(kRegCapDrop);
    uint32_t pc  = b.read32(kRegDbgPc);
    uint32_t ins = b.read32(kRegDbgInst);
    uint32_t ret = b.read32(kRegRetire);
    uint32_t tri = b.read32(kRegTrisOut);
    uint32_t px  = b.read32(kRegPxShaded);
    uint32_t counts = b.read32(kRegFrames);
    uint32_t tch = b.read32(kRegTcHits);
    uint32_t tcm = b.read32(kRegTcMisses);
    uint32_t led = b.read32(kRegDbgLed);
    uint32_t sr0 = b.read32(kRegDbgSrr0);
    uint32_t sr1 = b.read32(kRegDbgSrr1);
    uint32_t dar = b.read32(kRegDbgDar);
    uint32_t dsi = b.read32(kRegDbgDsisr);
    uint32_t lr  = b.read32(kRegDbgLr);
    uint32_t spc = b.read32(kRegSndPc);
    uint32_t sst = b.read32(kRegSndStat);
    uint32_t sau = b.read32(kRegSndAudio);
    uint32_t ssp = b.read32(kRegSndSample);
    print_perf(b);
    std::printf(
        "M3H1=0x%08X BR_STATUS=0x%08X (run=%u mem_rdy=%u grant=%u busy=%u hold=%u)\n"
        "M3L1=0x%08X STATUS=0x%08X (mem_rdy=%u run=%u axi_fault=%u checkstop=%u int=%u r3d=%u scsi=%u drop_any=%u)\n"
        "CLEAR_STATUS=0x%08X CAP_INFO=0x%08X (frames=%u slot=%u) CAP_SEQ=%u CAP_DROPPED=%u\n"
        "PC=0x%08X INST=0x%08X RETIRE=%u TRIS=%u PX=%u TC_HIT=%u TC_MISS=%u RENDER=%u FRESH=%u\n"
        "EXC LED=0x%02X SRR0=0x%08X SRR1=0x%08X DAR=0x%08X DSISR=0x%08X LR=0x%08X\n"
        "SND boot=%u PC=0x%08X MIDI_RX=%u IRQ=%u SLOTS=%u PEAK_L=%u PEAK_R=%u SAMPLE=(%d,%d)\n",
        hid, hst, hst & 1, (hst >> 1) & 1, (hst >> 2) & 1, (hst >> 3) & 1, (hst >> 4) & 1,
        lid, lst, lst & 1, (lst >> 1) & 1, (lst >> 2) & 1, (lst >> 3) & 1,
        (lst >> 4) & 1, (lst >> 5) & 1, (lst >> 6) & 1, (lst >> 7) & 1,
        cst, cin, (cin >> 16) & 0xFFFFu, cin & 3u, csq, cdr,
        pc, ins, ret, tri, px, tch, tcm, counts & 0xFFFFu, counts >> 16,
        led & 0xFFu, sr0, sr1, dar, dsi, lr,
        sst & 1u, spc, (sst >> 16) & 0xFFFFu, (sst >> 8) & 0xFFu, (sst >> 1) & 0x7Fu,
        (sau >> 16) & 0xFFFFu, sau & 0xFFFFu,
        int(int16_t(ssp >> 16)), int(int16_t(ssp & 0xFFFFu)));
}

int cmd_clear(M3Bridge& b) {
    b.write32(kRegCmd, kCmdStop);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    b.write32(kRegCmd, kCmdClr);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while (std::chrono::steady_clock::now() < deadline) {
        uint32_t cs = b.read32(kRegClrStat);
        if (cs == kClrDone) {
            std::printf("CLR_DONE (0x%08X)\n", cs);
            return 0;
        }
        if (cs == kClrFailed) {
            std::printf("CLR_FAILED (0x%08X)\n", cs);
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::printf("CLR_TIMEOUT (last=0x%08X)\n", b.read32(kRegClrStat));
    return 1;
}

int cmd_load(M3Bridge& b, uint32_t base_off, const char* path) {
    FILE* f = std::fopen(path, "rb");
    if (!f) {
        std::perror(path);
        return 1;
    }
    std::fseek(f, 0, SEEK_END);
    long sz = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (sz <= 0 || (sz % 4) != 0) {
        std::fprintf(stderr, "invalid size %ld (must be >0 and multiple of 4)\n", sz);
        std::fclose(f);
        return 1;
    }
    std::vector<uint32_t> buf(static_cast<size_t>(sz) / 4);
    if (std::fread(buf.data(), 4, buf.size(), f) != buf.size()) {
        std::perror("fread");
        std::fclose(f);
        return 1;
    }
    std::fclose(f);

    auto t0 = std::chrono::steady_clock::now();
    b.br_wr(kBrAddr, base_off);
    volatile uint32_t* data_reg = &b.regs[kBrData / 4];
    for (size_t i = 0; i < buf.size(); ++i) {
        *data_reg = buf[i];
    }
    __sync_synchronize();
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    double mbs = (double(sz) / (1024.0 * 1024.0)) / (ms / 1000.0);

    uint32_t first_rb = b.read32(base_off);
    uint32_t last_rb = b.read32(base_off + uint32_t(sz - 4));
    bool ok = (first_rb == buf.front() && last_rb == buf.back());
    std::printf("LOAD 0x%08X %s (%ld bytes) in %.1f ms (%.2f MB/s) rb=[0x%08X..0x%08X] %s\n",
                base_off, path, sz, ms, mbs, first_rb, last_rb, ok ? "OK" : "MISMATCH");
    return ok ? 0 : 1;
}

// Minimal PPC 603e assembler for synthetic 2D+3D Model 3 bring-up ROM
struct Asm {
    std::vector<uint32_t> words;
    std::map<std::string, uint32_t> labels;
    struct Fixup { uint32_t idx; std::string lbl; bool cond; uint32_t bo, bi; };
    std::vector<Fixup> fixups;
    uint32_t base_pc;

    explicit Asm(uint32_t base = 0) : base_pc(base) {}
    uint32_t pc() const { return base_pc + uint32_t(words.size() * 4); }
    void emit(uint32_t insn) { words.push_back(insn); }
    void label(const std::string& n) { labels[n] = pc(); }
    void addi(int rt, int ra, int16_t si) { emit((14u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void addis(int rt, int ra, int16_t si) { emit((15u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void ori(int ra, int rs, uint16_t ui) { emit((24u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void andi_(int ra, int rs, uint16_t ui) { emit((28u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void li(int rt, int16_t v) { addi(rt, 0, v); }
    void lis(int rt, uint16_t hi) { addis(rt, 0, int16_t(hi)); }
    void li32(int rt, uint32_t v) { lis(rt, uint16_t(v >> 16)); if (v & 0xFFFFu) ori(rt, rt, uint16_t(v & 0xFFFFu)); }
    void lwz(int rt, int16_t d, int ra) { emit((32u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stw(int rs, int16_t d, int ra) { emit((36u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void lbz(int rt, int16_t d, int ra) { emit((34u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stb(int rs, int16_t d, int ra) { emit((38u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void cmpwi(int bf, int ra, int16_t si) { emit((11u << 26) | (uint32_t(bf) << 23) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void or_(int ra, int rs, int rb) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (444u << 1)); }
    void srwi(int ra, int rs, int n) { emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t((32 - n) & 31) << 11) | (uint32_t(n) << 6) | (31u << 1)); }
    void rlwinm(int ra, int rs, int sh, int mb, int me) { emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(sh) << 11) | (uint32_t(mb) << 6) | (uint32_t(me) << 1)); }
    void mfmsr(int rt) { emit((31u << 26) | (uint32_t(rt) << 21) | (83u << 1)); }
    void mtmsr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (146u << 1)); }
    void mfcr(int rt)  { emit((31u << 26) | (uint32_t(rt) << 21) | (19u << 1)); }
    void mtcrf(uint8_t crm, int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(crm) << 12) | (144u << 1)); }
    void mtctr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (9u << 16) | (467u << 1)); }
    void rfi() { emit((19u << 26) | (50u << 1)); }
    void sync() { emit((31u << 26) | (598u << 1)); }
    void eieio() { emit((31u << 26) | (854u << 1)); }
    void b(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, 0, 0}); emit(0); }
    void beq(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, true, 12, 2}); emit(0); }
    void bdnz(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, true, 16, 0}); emit(0); }
    void resolve() {
        for (auto& fx : fixups) {
            uint32_t src = base_pc + fx.idx * 4;
            int32_t rel = int32_t(labels.at(fx.lbl) - src);
            if (!fx.cond) words[fx.idx] = (18u << 26) | (uint32_t(rel) & 0x03FFFFFCu);
            else words[fx.idx] = (16u << 26) | (fx.bo << 21) | (fx.bi << 16) | (uint32_t(rel) & 0xFFFCu);
        }
    }
};

static uint32_t f2b(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static uint16_t f32_to_pf16(float f) {
    if (f <= 0.0f) return 0x8000u;
    uint32_t b = f2b(f);
    int e = std::clamp(int((b >> 23) & 0xFFu) - 127, -32, 31);
    uint32_t pe = (e >= 0) ? uint32_t(e) : uint32_t(e + 64);
    return uint16_t((pe << 10) | ((b >> 13) & 0x3FFu));
}
static uint32_t pack_vcoord_n(float v, int8_t n) { return uint32_t(int32_t(std::lround(v * 128.0f)) << 8) | uint8_t(n); }
static uint32_t pack_fnorm(float f) { return uint32_t(int32_t(std::lround(std::clamp(f, -1.0f, 1.0f) * 4194304.0f)) << 8); }

int cmd_diag(M3Bridge& b) {
    if (cmd_clear(b) != 0) return 1;

    b.stage_be32(kBankedBase, 0x00000000u, 0xBA000000u);
    b.stage_be32(kBankedBase, 0x00800000u, 0xBA01C0DEu);

    // 32x32 16-bit solid green texture at VROM word address 0x1000
    {
        uint32_t off = kVromBase + 0x1000u * 4u;
        uint32_t hdr = (1u << 21) | (1u << 22) | (1u << 23) | (1u << 24);
        b.write32(off + 0, 514u * 8u);
        b.write32(off + 4, hdr);
        for (int i = 0; i < 512; ++i) b.write32(off + 8 + uint32_t(i * 4), 0x83E083E0u);
    }

    // Real3D viewport + cull node + base matrix + red triangle in Main RAM
    std::vector<uint32_t> vp(0x26, 0);
    vp[0x01] = 0x01000000u; vp[0x02] = 0x00000100u; vp[0x03] = f2b(1.0f);
    vp[0x04] = f2b(1.0f); vp[0x07] = f2b(1.0f);
    vp[0x08] = f2b(0.5f); vp[0x09] = f2b(1.0f / (2.0f * 0.7741935f));
    vp[0x0A] = f2b(0.5f); vp[0x0B] = f2b(0.5f);
    float s = 0.70710678f;
    vp[0x0C] = f2b(s); vp[0x0D] = f2b(-s); vp[0x0E] = f2b(s); vp[0x0F] = f2b(s);
    vp[0x10] = f2b(s); vp[0x11] = f2b(s);  vp[0x12] = f2b(s); vp[0x13] = f2b(-s);
    vp[0x14] = uint32_t(kScreenW * 4) | (uint32_t(kScreenH * 4) << 16);
    vp[0x16] = 0x1000; vp[0x17] = 0x2000;
    vp[0x1C] = uint32_t(248 * 16) | (uint32_t(192 * 16) << 16);
    vp[0x21] = f2b(1e-6f); vp[0x24] = (0x40u << 8); vp[0x25] = (0xFFu << 16);
    for (size_t i = 0; i < vp.size(); ++i) b.write32(kMainRamBase + 0x2000u + uint32_t(i * 4), vp[i]);

    uint32_t cn[8] = {};
    cn[0] = 2u | 0x10u; cn[1] = 0x7Fu << 12; cn[5] = 0x01000100u; cn[6] = 0x01000000u;
    cn[7] = uint32_t(f32_to_pf16(100.0f)) | (uint32_t(f32_to_pf16(100.0f)) << 16);
    for (int i = 0; i < 8; ++i) b.write32(kMainRamBase + 0x2200u + uint32_t(i * 4), cn[i]);

    float id_mat[12] = { 0,0,0, 0,0,-1, 1,0,0, 0,-1,0 };
    for (int i = 0; i < 12; ++i) b.write32(kMainRamBase + 0x2600u + uint32_t(i * 4), f2b(id_mat[i]));

    uint32_t poly[19] = {};
    poly[0] = (32u << 26);
    poly[1] = pack_fnorm(0.0f) | 0x40u | 0x10u | 0x04u | 0x02u;
    poly[2] = pack_fnorm(0.0f); poly[3] = pack_fnorm(1.0f);
    poly[4] = (240u << 24) | (16u << 16) | (16u << 8);
    poly[5] = 0x1000u << 8;
    poly[6] = 0x00800000u | 0x00010000u | (16u << 11);
    poly[7] = pack_vcoord_n(-2.5f, 0); poly[8] = pack_vcoord_n(-2.0f, 0); poly[9]  = pack_vcoord_n(-4.0f, 127);
    poly[11] = pack_vcoord_n( 2.5f, 0); poly[12] = pack_vcoord_n(-2.0f, 0); poly[13] = pack_vcoord_n(-4.0f, 127);
    poly[15] = pack_vcoord_n( 0.0f, 0); poly[16] = pack_vcoord_n( 2.0f, 0); poly[17] = pack_vcoord_n(-4.0f, 127);
    for (int i = 0; i < 19; ++i) b.write32(kMainRamBase + 0x2400u + uint32_t(i * 4), poly[i]);

    // NCR 53C810A SCRIPTS program at Main RAM 0x3000
    uint32_t sp = 0x3000u;
    auto s_emit = [&](uint32_t w) { b.write32(kMainRamBase + sp, w); sp += 4; };
    s_emit(0xC0000000u | uint32_t(vp.size() * 4)); s_emit(0x00002000u); s_emit(0x8E000000u);
    s_emit(0xC0000020u); s_emit(0x00002200u); s_emit(0x8C000400u);
    s_emit(0xC0000030u); s_emit(0x00002600u); s_emit(0x8C004000u);
    s_emit(0xC0000000u | (19u * 4u)); s_emit(0x00002400u); s_emit(0x98000400u);
    s_emit(0x98080000u); s_emit(0xD00DCAFEu);

    // ISR at 0xFFF0_0500
    Asm isr(0xFFF00500u);
    isr.li32(3, 0xF00C0100u);
    isr.stw(4, 0, 3); isr.stw(5, 4, 3); isr.stw(6, 8, 3);
    isr.mfcr(4); isr.stw(4, 12, 3);
    isr.li32(4, 0xC0000000u);
    isr.lbz(5, 0x14, 4); isr.andi_(5, 5, 0x01); isr.beq("chk_vbl");
    isr.lbz(5, 0x0C, 4);
    isr.lwz(6, 0x10 - 0x100, 3); isr.addi(6, 6, 1); isr.stw(6, 0x10 - 0x100, 3);
    isr.stw(5, 0x14 - 0x100, 3);
    isr.label("chk_vbl");
    isr.li32(4, 0xF0100000u);
    isr.lbz(5, 0x18, 4); isr.andi_(5, 5, 0x02); isr.beq("isr_done");
    isr.li(5, 0x02); isr.stb(5, 0x18, 4);
    isr.lwz(6, 0x18 - 0x100, 3); isr.addi(6, 6, 1); isr.stw(6, 0x18 - 0x100, 3);
    isr.label("isr_done");
    isr.lwz(4, 12, 3); isr.mtcrf(0xFF, 4);
    isr.lwz(4, 0, 3); isr.lwz(5, 4, 3); isr.lwz(6, 8, 3);
    isr.rfi();
    isr.resolve();
    for (size_t i = 0; i < isr.words.size(); ++i) b.stage_be32(kFixedCrom, 0x700500u + uint32_t(i * 4), isr.words[i]);

    // Reset vector trampoline at 0xFFF0_0100 -> 0xFFF0_1000
    b.stage_be32(kFixedCrom, 0x700100u, (18u << 26) | ((0xFFF01000u - 0xFFF00100u) & 0x03FFFFFCu));

    // Main bring-up program at 0xFFF0_1000 (2D BG blue + 3D red tri + 2D FG magenta)
    Asm p(0xFFF01000u);
    p.li32(31, 0xF00C0000u);
    p.li(3, 0);
    for (int off = 0; off < 0x40; off += 4) p.stw(3, int16_t(off), 31);
    p.li32(13, 0xF0100000u);
    p.li32(18, 0xF1000000u);
    p.li32(19, 0xF1100000u);
    p.li32(20, 0xF1180000u);
    // Program pp_line=260 immediately so reset pp_line=0 does not fire early on Bank B latency
    p.li32(3, 0x04010000u); p.stw(3, 0x08, 20);
    p.li32(3, 0x00800000u); p.stw(3, 0, 19);
    p.li32(3, 0x00400000u); p.stw(3, 4, 19);
    p.li32(3, 0x1F7C0000u); p.stw(3, 8, 19);
    p.li32(3, 0x11111111u); for (int i = 0; i < 8; ++i) p.stw(3, int16_t(0x20 + i * 4), 18);
    p.li32(3, 0x22222222u); for (int i = 0; i < 8; ++i) p.stw(3, int16_t(0x40 + i * 4), 18);
    p.li32(21, 0xF10F7000u); p.li32(3, 0xFFFFFFFFu); p.li(4, 384); p.mtctr(4);
    p.label("mask_loop"); p.stw(3, 0, 21); p.addi(21, 21, 4); p.bdnz("mask_loop");
    p.li32(21, 0xF10FC000u); p.li32(3, 0x00800080u); p.li(4, 32 * 48); p.mtctr(4);
    p.label("nt2_loop"); p.stw(3, 0, 21); p.addi(21, 21, 4); p.bdnz("nt2_loop");
    p.li32(21, 0xF10F8000u); p.li32(3, 0x01000100u);
    for (int row = 20; row < 24; ++row)
        for (int pair = 10; pair < 12; ++pair)
            p.stw(3, int16_t(row * 128 + pair * 4), 21);
    p.li32(3, 0x00510000u); p.stw(3, 0x20, 20);
    p.li32(3, 0x00000080u); p.stw(3, 0x60, 20); p.stw(3, 0x68, 20);
    p.mfmsr(3); p.ori(3, 3, 0x8000u); p.mtmsr(3); p.sync();
    p.li32(22, 0xC0000000u);
    p.li(3, 0x04); p.stb(3, 0x39, 22);
    p.li(3, 0x00); p.stb(3, 0x2C, 22);
    p.li(3, 0x30); p.stb(3, 0x2D, 22);
    p.li(3, 0x00); p.stb(3, 0x2E, 22);
    p.li(3, 0x00); p.stb(3, 0x2F, 22);
    p.label("wait_scsi"); p.lwz(4, 0x10, 31); p.cmpwi(0, 4, 0); p.beq("wait_scsi");
    // Upload green texture via VROM port (0x9000_0000)
    p.li32(23, 0x90000000u); p.li32(3, 0x00100000u); p.stw(3, 0, 23);
    // Upload yellow texture via CPU FIFO (0x9400_0000) to match tb_m3_de25.cpp
    p.li32(24, 0x94000000u);
    p.li32(3, 0x10100000u); p.stw(3, 0, 24);
    uint32_t y_hdr = 1u | (1u << 21) | (1u << 22) | (1u << 23) | (1u << 24);
    uint32_t y_hdr_be = ((y_hdr & 0xFFu) << 24) | ((y_hdr & 0xFF00u) << 8) | ((y_hdr >> 8) & 0xFF00u) | (y_hdr >> 24);
    p.li32(3, y_hdr_be); p.stw(3, 0, 24);
    p.li32(3, 0xE0FFE0FFu); p.li(4, 512); p.mtctr(4);
    p.label("fifo_loop"); p.stw(3, 0, 24); p.bdnz("fifo_loop");
    // Sync to VBL (clears pp_flipped with ~275 lines before pp_line=260), then draw_frame + flush
    p.li(3, 0x02); p.stb(3, 0x14, 13);
    p.label("wait_vbl0"); p.lwz(4, 0x18, 31); p.cmpwi(0, 4, 0); p.beq("wait_vbl0");
    p.li(3, 0); p.stw(3, 0x18, 31);
    p.li32(3, 0x01000000u); p.stw(3, 0x0C, 20);
    p.li32(25, 0x88000000u); p.stw(3, 0, 25);
    p.label("wait_vbl"); p.lwz(4, 0x18, 31); p.cmpwi(0, 4, 0); p.beq("wait_vbl");
    p.li32(26, 0x84000000u);
    p.label("wait_r3d"); p.lwz(4, 0, 26); p.andi_(5, 4, 0x8000u); p.beq("wait_r3d");
    p.label("wait_los"); p.lwz(4, 0x14, 26); p.cmpwi(0, 4, 0); p.beq("wait_los");
    p.stw(4, 0x3C, 31);
    p.li32(3, 0xCAFEBABEu); p.stw(3, 0x00, 31);
    p.label("halt"); p.b("halt");
    p.resolve();
    for (size_t i = 0; i < p.words.size(); ++i) b.stage_be32(kFixedCrom, 0x701000u + uint32_t(i * 4), p.words[i]);

    // Release guest execution and poll sentinel up to 3000ms
    b.write32(kRegCmd, kCmdRun);
    uint32_t sent = 0;
    for (int i = 0; i < 30; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        sent = b.read32(0x01000000u);
        if (sent == 0xBEBAFECAu || sent == 0xCAFEBABEu) break;
    }
    // Wait long enough for at least 2 post-render FVC1 frames to commit
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    print_probe(b);
    sent = b.read32(0x01000000u);
    std::printf("SENTINEL=0x%08X (exp 0xBEBAFECA LE or 0xCAFEBABE BE)\n", sent);
    std::printf("DIAG_BRAM scsi_cnt=0x%08X dstat=0x%08X vbl_cnt=0x%08X los0=0x%08X\n",
                b.read32(0x01000010u), b.read32(0x01000014u),
                b.read32(0x01000018u), b.read32(0x0100003Cu));
    std::printf("DIAG_R3D  vp=[0x%08X 0x%08X 0x%08X] cn0=0x%08X mat0=0x%08X poly=[0x%08X 0x%08X] vrom=[0x%08X 0x%08X]\n",
                b.read32(0x02400000u), b.read32(0x02400004u), b.read32(0x02400008u),
                b.read32(0x02000400u), b.read32(0x02004000u),
                b.read32(0x02800400u), b.read32(0x02800404u),
                b.read32(0x04004000u), b.read32(0x04004004u));
    uint32_t cin = b.read32(kRegCapInfo);
    uint32_t lst = b.read32(kRegStatus);
    bool ok = (((cin >> 16) & 0xFFFFu) > 0) && ((lst & 0x0Cu) == 0);
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <probe|clear|run|stop|diag|watch <s>|input <sys_p1_hex> [sys_b1_hex]|pulse <button> [ms]|read32 <addr>|write32 <addr> <val>|load <off> <file>>\n", argv[0]);
        return 2;
    }
    M3Bridge b;
    if (!b.open_dev()) return 1;
    std::string cmd = argv[1];
    if (cmd == "probe") {
        print_probe(b);
        return 0;
    } else if (cmd == "clear") {
        return cmd_clear(b);
    } else if (cmd == "run") {
        b.write32(kRegCmd, kCmdRun);
        std::printf("CMD=RUN!\n");
        return 0;
    } else if (cmd == "stop") {
        b.write32(kRegCmd, kCmdStop);
        std::printf("CMD=STOP\n");
        return 0;
    } else if (cmd == "read32" && argc == 3) {
        uint32_t addr = uint32_t(std::strtoul(argv[2], nullptr, 0));
        std::printf("0x%08X = 0x%08X\n", addr, b.read32(addr));
        return 0;
    } else if (cmd == "write32" && argc == 4) {
        uint32_t addr = uint32_t(std::strtoul(argv[2], nullptr, 0));
        uint32_t val  = uint32_t(std::strtoul(argv[3], nullptr, 0));
        b.write32(addr, val);
        std::printf("WR 0x%08X = 0x%08X\n", addr, val);
        return 0;
    } else if (cmd == "load" && argc == 4) {
        uint32_t off = uint32_t(std::strtoul(argv[2], nullptr, 0));
        return cmd_load(b, off, argv[3]);
    } else if (cmd == "diag") {
        return cmd_diag(b);
    } else if (cmd == "input" && (argc == 3 || argc == 4)) {
        uint32_t sys_p1 = uint32_t(std::strtoul(argv[2], nullptr, 0));
        b.write32(kRegInputSysP1, sys_p1);
        if (argc == 4) {
            uint32_t sys_b1 = uint32_t(std::strtoul(argv[3], nullptr, 0));
            b.write32(kRegInputSysB1, sys_b1);
            std::printf("INPUT sys_p1=0x%08X sys_b1=0x%08X\n", sys_p1, sys_b1);
        } else {
            std::printf("INPUT sys_p1=0x%08X\n", sys_p1);
        }
        return 0;
    } else if (cmd == "pulse" && (argc == 3 || argc == 4)) {
        std::string btn = argv[2];
        int ms = (argc == 4) ? std::atoi(argv[3]) : 250;
        if (ms < 1) ms = 1;
        static const std::map<std::string, int> kBtnBits = {
            {"coin1", 0}, {"coin2", 1}, {"test", 2}, {"service", 3},
            {"start1", 4}, {"start2", 5},
            {"p1_p", 8}, {"p1_k", 9}, {"p1_g", 10}, {"p1_e", 11},
            {"p1_d", 12}, {"p1_u", 13}, {"p1_r", 14}, {"p1_l", 15},
        };
        auto it = kBtnBits.find(btn);
        if (it == kBtnBits.end()) {
            std::fprintf(stderr, "unknown button: %s\n", btn.c_str());
            return 2;
        }
        uint32_t mask = ~(1u << uint32_t(it->second));
        b.write32(kRegInputSysP1, mask);
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        b.write32(kRegInputSysP1, 0xFFFFFFFFu);
        std::printf("PULSE %s %dms OK\n", btn.c_str(), ms);
        return 0;
    } else if (cmd == "watch" && argc == 3) {
        int secs = std::atoi(argv[2]);
        auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < secs * 4; ++i) {
            const auto dt = std::chrono::steady_clock::now() - start;
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(dt).count();
            uint32_t counts = b.read32(kRegFrames);
            uint32_t hits = b.read32(kRegTcHits);
            uint32_t misses = b.read32(kRegTcMisses);
            uint32_t pc  = b.read32(kRegDbgPc);
            uint32_t ins = b.read32(kRegDbgInst);
            uint32_t ret = b.read32(kRegRetire);
            uint32_t tri = b.read32(kRegTrisOut);
            uint32_t px  = b.read32(kRegPxShaded);
            uint32_t cin = b.read32(kRegCapInfo);
            uint32_t csq = b.read32(kRegCapSeq);
            uint32_t cdr = b.read32(kRegCapDrop);
            uint32_t lst = b.read32(kRegStatus);
            uint32_t sst = b.read32(kRegSndStat);
            uint32_t sau = b.read32(kRegSndAudio);
            std::printf("t=%4lldms PC=0x%08X INST=0x%08X RET=%u TRI=%u PX=%u FRM=%u SEQ=%u DRP=%u ST=0x%02X SND(b=%u m=%u q=%u sl=%u pk=%u/%u) RENDER=%u FRESH=%u TC_HIT=%u TC_MISS=%u ",
                        static_cast<long long>(ms), pc, ins, ret, tri, px, (cin >> 16) & 0xFFFFu, csq, cdr, lst & 0xFFu,
                        sst & 1u, (sst >> 16) & 0xFFFFu, (sst >> 8) & 0xFFu, (sst >> 1) & 0x7Fu,
                        (sau >> 16) & 0xFFFFu, sau & 0xFFFFu,
                        counts & 0xFFFFu, counts >> 16, hits, misses);
            print_perf(b);
            std::fflush(stdout);
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
        return 0;
    }
    std::fprintf(stderr, "unknown or malformed command: %s\n", cmd.c_str());
    return 2;
}
