// SPDX-License-Identifier: GPL-3.0-or-later
// Runner for the synthetic Real3D golden reference scenes.
#include "scenes.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    std::string dump_dir;
    for (int i = 1; i < argc; i++) {
        if (std::strcmp(argv[i], "--dump-dir") == 0 && i + 1 < argc) {
            dump_dir = argv[++i];
        }
    }

    r3d_ref::RefRenderer renderer;
    auto scenes = r3d_ref::get_all_scenes();
    int failed = 0;

    std::printf("Real3D golden reference (%zu scenes, %dx%d @ 57.52 Hz)\n",
                scenes.size(), r3d_ref::SCREEN_W, r3d_ref::SCREEN_H);

    for (const auto& sc : scenes) {
        renderer.reset_memory();
        renderer.step15 = sc.step15;
        sc.build(renderer);
        renderer.capture_clipped_tris = sc.name == "flat_tri";
        renderer.render_frame(sc.sun_clamp, sc.block_culling);

        std::string msg;
        bool ok = sc.check(renderer, msg);
        uint32_t csum = renderer.resolved_checksum();
        const auto& s = renderer.stats;
        double mb_s = double(s.bytes_geom_read + s.bytes_tex_read + s.bytes_fb_read + s.bytes_fb_write) * 57.52416 / 1e6;

        std::printf("  %-14s %s  crc=0x%08x  vp=%llu nod=%llu/%llu tri=%llu px=%llu/%llu  bw=%.1f MB/s",
                    sc.name.c_str(), ok ? "PASS" : "FAIL", csum,
                    (unsigned long long)s.viewports,
                    (unsigned long long)s.nodes_visited,
                    (unsigned long long)s.nodes_culled,
                    (unsigned long long)s.tris_submitted,
                    (unsigned long long)s.pixels_tested,
                    (unsigned long long)s.pixels_shaded,
                    mb_s);
        if (!ok) {
            std::printf("  (%s)", msg.c_str());
            failed++;
        }
        std::printf("\n");

        if (!dump_dir.empty()) {
            renderer.write_ppm(dump_dir + "/" + sc.name + ".ppm", true);
        }

        // A Mercury clear can follow a visible frame without a memory reset.
        if (renderer.capture_clipped_tris) {
            if (renderer.captured_tris.empty()) {
                std::fprintf(stderr, "FAIL: missing flat triangle before blocked frame\n");
                return 1;
            }
            renderer.render_frame(sc.sun_clamp, true);
            if (!renderer.captured_tris.empty()) {
                std::fprintf(stderr, "FAIL: blocked frame retained %zu triangles\n",
                             renderer.captured_tris.size());
                return 1;
            }
        }
    }

    if (failed) {
        std::printf("FAIL: %d/%zu scenes failed\n", failed, scenes.size());
        return 1;
    }
    std::printf("PASS: all %zu/%zu Real3D reference scenes passed\n", scenes.size(), scenes.size());
    return 0;
}
