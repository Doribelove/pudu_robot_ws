#pragma once

#include "adaptive_brush.hpp"
#include <string>

namespace w8g {

// The path is sampled in world coordinates at the rear axle. Each station of
// primary_weights describes the primary objective, even when a backup is used.
struct Result {
    cover::Path path;
    std::string reason;
    std::string choice;
    bool margin_check_triggered = false;
    double backup_fraction = 0.;
    std::vector<cover::search::BrushSection> primary_weights;
};

// Prepare an in-memory scene with cover::prepare, or use cover::load_scene.
// Supply the mask registered to this same scene. Each call is independent.
Result plan(const cover::Scene& scene, const cover::history::BrushGrid& mask);
}
