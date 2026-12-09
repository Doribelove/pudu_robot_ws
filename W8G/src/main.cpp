#include "w8g.hpp"
#include <cmath>
#include <iostream>
#include <nlohmann/json.hpp>

using nlohmann::json;

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: w8g scene.json mask.json\n";
        return 2;
    }
    try {
        const auto scene = cover::load_scene(argv[1]);
        const auto mask = cover::history::load_brush_grid(scene, argv[2]);
        const auto result = w8g::plan(scene, mask);
        auto path = json::array();
        for (const auto& p : result.path) {
            path.push_back({p.x, p.y, p.theta, p.s});
        }
        auto profile = json::array();
        for (std::size_t i = 0; i < result.primary_weights.size(); ++i) {
            const auto& b = result.primary_weights[i];
            const double s = scene.stations[i];
            profile.push_back({
                {"s_m", s}, {"cover_pressure", b.cover_pressure},
                {"obstacle_pressure", b.obstacle_pressure}, {"w_turn", b.turning_weight},
                {"w_brush", b.brush_weight}, {"w_smooth", b.smooth_weight},
                {"w_lateral_total", 3. * (1. + 1.5 * std::exp(-s / 2.)) * b.position_weight}
            });
        }
        json output = {
            {"ok", !result.path.empty()}, {"reason", result.reason}, {"choice", result.choice},
            {"path", std::move(path)}, {"primary_weights", std::move(profile)},
            {"clearance_guard_triggered", result.margin_check_triggered},
            {"guard_w7s_fraction", result.backup_fraction}
        };
        std::cout << output.dump() << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
}
