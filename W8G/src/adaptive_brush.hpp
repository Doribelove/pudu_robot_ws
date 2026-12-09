#pragma once

#include "history_coverage.hpp"

namespace cover::search {
// A section of the current reference brush swath, in its local lateral coordinate.
struct BrushSection {
    bool has_target=false;
    double lower=0.,upper=0.,bend_rad=0.,risk=0.;
    double turning_weight=12.,brush_weight=0.;
    double fresh_fraction=0.,shortfall_m=0.,obstacle_risk=0.;
    double cover_pressure=0.,obstacle_pressure=0.,smooth_weight=.50,position_weight=1.;
    double tangent_x=1.,tangent_y=0.,tangent_confidence=0.,target_persistence=1.;
};

struct BrushSchedule {
    bool enabled=false,fixed=false;
    double brush_gain=1.,smooth_gain=1.,heading_gain=0.;
};

Ref reference_at(const Scene&,double station);
BrushSection brush_section(const Scene&,const history::BrushGrid&,const Ref&,bool check_shortcut=false);
void schedule_sections(const std::vector<double>& stations,std::vector<BrushSection>& sections,const BrushSchedule&);
}
