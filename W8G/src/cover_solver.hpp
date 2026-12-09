#pragma once
#include "cover_cost.hpp"
#include <chrono>
#include <cstdint>
#include <string>

namespace cover {
struct SolveOptions {
    std::string method = "contour", representation = "kappa";
    int population = 64, generations = 40, coefficients = 12;
    std::uint32_t seed = 7;
    double budget_ms = 0., sigma_kappa = .25;
};
struct Candidate {
    Path path, published_path;
    Evaluation metrics{};
    Sweep swept{};
    bool scored = false, checked = false;
};
struct SolveResult {
    Candidate initial, best, diagnostic;
    // Winner of the most recent fully sampled generation, with node scores.
    Candidate last_generation;
    bool used_corridor_seeds=false; int seed_proposals=0, fit_evaluations=0;
    bool success = false, deadline_hit = false;
    int evaluations = 0, completed_generations = 0, sweep_checks = 0;
    double elapsed_ms = 0.;
};
SolveResult solve(const Scene&, const SolveOptions&,
                  std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now());
}
