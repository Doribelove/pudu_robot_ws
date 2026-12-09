#include "w8g.hpp"
#include "straight_priority.hpp"
#include <utility>

namespace w8g {
namespace {
cover::search::TurnWeights primary_weights() {
    cover::search::TurnWeights w{12., 12.};
    w.straight_radius = .06;
    w.transition_radius = .16;
    w.strict = true;
    w.adaptive = true;
    w.recover_strict = true;
    w.smooth = .50;
    w.recover_fixed_brush = true;
    w.schedule.enabled = true;
    w.schedule.brush_gain = 1.6;
    w.schedule.heading_gain = 8.;
    w.trace_weights = true;
    w.feasible_polish = true;
    w.lateral_gain = 3.;
    return w;
}

std::string failure_reason(const cover::SolveResult& seed) {
    if (seed.success) return "no_route_within_curvature_and_bounds";
    const auto& trial = seed.diagnostic;
    if (!trial.scored) return "no_candidate";
    if (!trial.metrics.geometry_valid) return "invalid_projection";
    if (!trial.metrics.node_safe) return "node_collision";
    if (trial.checked && !trial.swept.safe) return "sweep_failure";
    return "no_certified_route";
}
}

Result plan(const cover::Scene& scene, const cover::history::BrushGrid& mask) {
    Result result;
    const auto start = cover::certify(scene, {scene.start, scene.start});
    if (!start.safe && !start.unresolved && start.min_gap < 0.) {
        result.reason = "fixed_start_collision";
        return result;
    }

    const cover::SolveOptions options;
    const auto seed = cover::solve(scene, options);
    const auto* initial = seed.success ? &seed.best : nullptr;
    const cover::search::Representation representation(scene, options);
    const auto weights = primary_weights();
    const auto deadline = std::chrono::steady_clock::time_point::max();

    auto route = cover::search::straight_priority(scene, representation, initial, weights, deadline, &mask);
    cover::search::prefer_clearance_margin(scene, representation, initial, weights, deadline,
                                           &mask, .002, route);
    result.primary_weights = std::move(route.profile);
    result.margin_check_triggered = route.guard_triggered;
    result.backup_fraction = route.guard_mix;
    if (!route.best.checked) {
        result.reason = failure_reason(seed);
        return result;
    }

    result.path = std::move(route.best.published_path);
    result.reason = "ok";
    result.choice = route.recovery ? route.recovery :
                    (route.used_fallback ? "certified_fallback" : "straight_priority");
    return result;
}
}
