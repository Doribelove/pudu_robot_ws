#pragma once

#include "cover_representation.hpp"
#include "adaptive_brush.hpp"

namespace cover::history { class BrushGrid; }
namespace cover::search {
struct TurnWeights {
    double near,far;
    double straight_radius=0.,transition_radius=0.;
    bool strict=false;
    bool adaptive=false;
    bool recover_strict=false;
    double smooth=.08;
    bool recover_fixed_brush=false;
    BrushSchedule schedule{};
    bool trace_weights=false;
    bool feasible_polish=false;
    double lateral_gain=1.;
};
struct StraightPriorityResult {
    Candidate best;
    double cost=0.;
    int feasible_updates=0;
    int polish_updates=0;
    bool guard_triggered=false;
    double guard_mix=0.;
    bool used_fallback=false;
    const char* recovery=nullptr;
    std::vector<BrushSection> profile;
    double max_bend_rad=0.,max_risk=0.,minimum_turn_weight=12.;
};

// All inputs belong to this frame. The optional grid contains recorded swept floor.
StraightPriorityResult straight_priority(const Scene&,const Representation&,const Candidate* fallback,
                                         TurnWeights,std::chrono::steady_clock::time_point deadline,
                                         const history::BrushGrid* coverage=nullptr);

void prefer_clearance_margin(const Scene&,const Representation&,const Candidate* fallback,
                             TurnWeights,std::chrono::steady_clock::time_point,
                             const history::BrushGrid*,double margin,StraightPriorityResult&);
}
