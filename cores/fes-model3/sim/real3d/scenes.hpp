// SPDX-License-Identifier: GPL-3.0-or-later
// Synthetic Real3D test scenes (original data, no ROM content).
#pragma once

#include "r3d_ref.hpp"

#include <string>
#include <vector>

namespace r3d_ref {

struct SceneDesc {
    std::string name;
    bool sun_clamp = false;
    bool block_culling = false;
    void (*build)(RefRenderer& r);
    bool (*check)(const RefRenderer& r, std::string& msg);
    bool step15 = false;
};

std::vector<SceneDesc> get_all_scenes();

} // namespace r3d_ref
