#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace cover {

struct Point { double x=0, y=0; };
struct State { double x=0, y=0, theta=0, kappa=0, s=0; };
using Path = std::vector<State>;
struct Ref {
    double s=0, x=0, y=0, theta=0, lower=0, upper=0;
    int side=1, branch=0;
};
struct Circle { double x=0, y=0, r=0; };
struct Box { double x0=0, x1=0, y0=0, y1=0; };
struct SegNode {
    Box box;
    int begin=0, end=0, left=-1, right=-1;
};
struct Segment { Point p, q; Box box; std::size_t original=0; };
struct BranchIndex {
    std::vector<Segment> segments;
    std::vector<SegNode> tree;
};
struct Grid {
    int rows=0, cols=0;
    double origin_x=0, origin_y=0, resolution=0;
    std::vector<float> esdf;
    std::vector<uint8_t> occupancy;
    // Consecutive occupied cells in each row, [begin,end) in column indices.
    std::vector<std::vector<std::pair<int,int>>> row_runs;
};
struct Scene {
    State start;
    std::vector<double> stations, anchors, seed_kappa;
    std::vector<Ref> ref;
    std::vector<std::vector<Point>> branches;
    std::vector<BranchIndex> index;
    std::vector<Circle> circles;
    Grid field;
    double kappa_max=1/.35, brush_forward=.267, brush_lateral=.20;
};

struct Evaluation {
    bool geometry_valid=false,node_safe=false;
    double total=0,task=0,min_gap=0,min_post_gap=0,brush_mean=0,brush_max=0;
    double bound_max=0,kappa_peak=0,rear_shortfall=0,smooth_rms=0;
    double projection_residual=0,order_violation=0;
    // Normalized, unweighted components, always in the following order.
    // collision, curvature excess, rear clearance, brush, bounds, curvature rate.
    std::array<double,6> component{};
};
inline constexpr std::array<double,6> weights{{1000.,500.,10.,1.,100.,.1}};
inline constexpr std::array<const char*,6> cost_terms{{
    "collision", "curvature_excess", "rear_clearance", "brush_distance", "corridor_bounds", "curvature_rate"
}};

struct Sweep {
    bool safe=false;
    double min_gap=0;       // Conservative lower bound for each certified interval.
    std::size_t samples=0;
    bool unresolved=false; // Resolving an exact tangency can reach subdivision limit.
};
struct Projection {
    double s=0, lateral=0, residual=0;
    Ref reference;
    double signed_longitudinal=0;
};
struct Detail {
    double s=0,sigma=0,lateral=0,lower=0,upper=0;
    Point brush, target;
    double brush_error=0,min_circle_gap=0,rear_distance=0;
    int branch=0;
    double signed_longitudinal=0;
};

void prepare(Scene& scene);
Scene load_scene(const std::filesystem::path& source);
Projection project(const Scene&, Point p, double anchor);
// Optional circle gaps follow path-node order, then the scene's body-circle order.
Evaluation evaluate(const Scene&, const Path&, std::vector<Detail>* details=nullptr,
                    std::vector<double>* circle_gaps=nullptr);
Sweep certify(const Scene&, const Path&);
Sweep certify(const Scene&, const Path&, double extra_radius_m);
double distance_field(const Grid&, Point, bool* inside=nullptr);
// Distance to the union of occupied cell rectangles (and the map exterior), capped in metres.
double occupied_distance(const Grid&, Point, double cap);

} // namespace cover
