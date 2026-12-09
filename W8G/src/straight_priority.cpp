#include "straight_priority.hpp"
#include "adaptive_brush.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

namespace cover::search {
namespace {
using Clock=std::chrono::steady_clock;

struct Guide {
    double x,y,c,s,lo,hi,weight;
    BrushSection brush{};
};

std::vector<Guide> current_guide(const Scene& sc,const history::BrushGrid* grid,const BrushSchedule& schedule) {
    std::vector<BrushSection> sections;
    std::vector<Guide> out;
    for(size_t i=0;i<sc.stations.size();++i) {
        const auto a=reference_at(sc,sc.anchors[i]);
        const double before=i?sc.stations[i]-sc.stations[i-1]:0.;
        const double after=i+1<sc.stations.size()?sc.stations[i+1]-sc.stations[i]:0.;
        out.push_back({a.x,a.y,std::cos(a.theta),std::sin(a.theta),a.lower,a.upper,
                       std::sqrt(.5*(before+after)/sc.stations.back())});
        if(grid)sections.push_back(brush_section(sc,*grid,a,schedule.enabled));
    }
    if(schedule.enabled && grid)schedule_sections(sc.stations,sections,schedule);
    for(size_t i=0;i<sections.size();++i)out[i].brush=sections[i];
    return out;
}

bool inside_dense_corridor(const Scene& sc,const Path& path) {
    size_t end=1;
    for(const auto& q:path) {
        while(end+1<sc.stations.size() && sc.stations[end]<q.s)++end;
        const double t=(q.s-sc.stations[end-1])/(sc.stations[end]-sc.stations[end-1]);
        const double anchor=sc.anchors[end-1]+t*(sc.anchors[end]-sc.anchors[end-1]);
        const auto m=project(sc,{q.x,q.y},anchor);
        if(m.lateral<m.reference.lower-1.e-7 || m.lateral>m.reference.upper+1.e-7)return false;
    }
    return true;
}


struct LocalLimit {
    size_t node;
    // First-order change in consumption of the available clearance.
    double dx=0.,dy=0.,dyaw=0.,dk=0.,room=0.;
};

std::vector<LocalLimit> nearby_limits(const Scene& scene,const Path& path) {
    std::vector<LocalLimit> out;
    for(size_t i=1;i<path.size();++i) {
        const auto& q=path[i];
        const auto projection=project(scene,{q.x,q.y},scene.anchors[i]);
        const auto& ref=projection.reference;
        const double nx=-std::sin(ref.theta),ny=std::cos(ref.theta);
        for(double side:{-1.,1.}) {
            const double room=side<0.?projection.lateral-ref.lower:ref.upper-projection.lateral;
            if(room<.15)out.push_back({i,side*nx,side*ny,0.,0.,room});
            const double kr=scene.kappa_max-side*q.kappa;
            if(kr<.6)out.push_back({i,0.,0.,0.,side,kr});
        }
        const double c=std::cos(q.theta),s=std::sin(q.theta);
        for(const auto& circle:scene.circles) {
            const double ux=c*circle.x-s*circle.y,uy=s*circle.x+c*circle.y;
            const Point p{q.x+ux,q.y+uy};
            const double esdf=distance_field(scene.field,p);
            if(esdf-circle.r>=.20)continue;
            const auto distance=[&](Point v) {
                const double d=distance_field(scene.field,v);
                return d;
            };
            const double room=distance(p)-circle.r;
            if(room>=.14)continue;
            constexpr double h=.001;
            const double gx=(distance({p.x+h,p.y})-distance({p.x-h,p.y}))/(2.*h);
            const double gy=(distance({p.x,p.y+h})-distance({p.x,p.y-h}))/(2.*h);
            out.push_back({i,-gx,-gy,gx*uy-gy*ux,0.,room});
        }
    }
    return out;
}

// Project the Gauss-Newton step onto the linearized corridor, curvature and
// three-circle clearance half-spaces in the metric of the normal equations.
Vector constrained_step(const Eigen::LDLT<Matrix>& factor,const Vector& gradient,
                        const Matrix& a,const std::vector<LocalLimit>& limits) {
    Vector step=factor.solve(-gradient);
    if(limits.empty())return step;
    const Matrix normal=factor.solve(a.transpose());
    const Vector diagonal=a.cwiseProduct(normal.transpose()).rowwise().sum();
    Vector multipliers=Vector::Zero(a.rows());
    for(int pass=0;pass<12;++pass) {
        double largest=0.;
        for(Eigen::Index i=0;i<a.rows();++i) {
            if(diagonal[i]<1.e-12)continue;
            const double gap=.90*std::max(0.,limits[i].room);
            const double violation=a.row(i).dot(step)-gap;
            const double delta=std::max(-multipliers[i],violation/diagonal[i]);
            if(delta==0.)continue;
            step-=delta*normal.col(i);
            multipliers[i]+=delta;
            largest=std::max(largest,violation);
        }
        if(largest<1.e-6)break;
    }
    return step;
}

class StraightObjective {
public:
    StraightObjective(const Scene& sc,TurnWeights weights,const history::BrushGrid* grid)
        :sc_(sc),guide_(current_guide(sc,grid,weights.schedule)),turn_(weights),half_brush_(grid ? .5*grid->width() : 0.) {}

    void describe(StraightPriorityResult& result) const {
        for(const auto& g:guide_) {
            if(turn_.trace_weights)result.profile.push_back(g.brush);
            result.max_bend_rad=std::max(result.max_bend_rad,g.brush.bend_rad);
            result.max_risk=std::max(result.max_risk,g.brush.risk);
            result.minimum_turn_weight=std::min(result.minimum_turn_weight,g.brush.turning_weight);
        }
    }

    Vector residual(const Path& p) const {
        Vector r(p.size()*(8+(half_brush_>0.?2:0)+(turn_.schedule.heading_gain>0.?2:0)+sc_.circles.size()));
        Eigen::Index k=0;
        for(size_t i=0;i<p.size();++i) {
            const auto& q=p[i];const auto& g=guide_[i];
            const double dx=q.x-g.x,dy=q.y-g.y;
            const double cross=-g.s*dx+g.c*dy, along=g.c*dx+g.s*dy;
            const double w=g.weight;
            // Squaring this residual gives w² * turn * (hypot(kappa, eps)-eps).
            // It approximates total unsigned turning, including constant-radius turns.
            constexpr double eps=.025;
            const double t=std::clamp((q.s-1.5)/2.5,0.,1.);
            const double turn=turn_.adaptive?g.brush.turning_weight:
                turn_.near+(turn_.far-turn_.near)*t*t*(3.-2.*t);
            r[k++]=w*std::sqrt(turn)*q.kappa/std::sqrt(std::hypot(q.kappa,eps)+eps);
            const double front=1.+1.5*std::exp(-q.s/2.);
            const double lateral_gain=turn_.lateral_gain;
            r[k++]=w*std::sqrt(front*g.brush.position_weight*lateral_gain)*cross/.32;
            r[k++]=w*along/.50;
            const double s=std::sin(q.theta),c=std::cos(q.theta);
            r[k++]=w*.65*(g.c*s-g.s*c);
            if(turn_.schedule.heading_gain>0.) {
                // The long reference chord is stable across re-sampling of a nearly identical
                // polyline. Its confidence decays when the chord folds back onto itself.
                const double near=.25+.75*std::exp(-q.s*q.s/9.);
                const double scale=w*std::sqrt(turn_.schedule.heading_gain*near*g.brush.tangent_confidence);
                r[k++]=scale*(c-g.brush.tangent_x);
                r[k++]=scale*(s-g.brush.tangent_y);
            }
            r[k++]=w*48.*(std::min(0.,cross-g.lo)+std::max(0.,cross-g.hi));
            r[k++]=w*40.*std::max(0.,std::abs(along)-.28);
            r[k++]=w*25.*std::max(0.,std::abs(q.kappa)-sc_.kappa_max);
            const double ds=i?q.s-p[i-1].s:0.;
            const double smooth=turn_.schedule.enabled ? g.brush.smooth_weight : turn_.smooth;
            r[k++]=i?std::sqrt(smooth/(ds*p.back().s))*(q.kappa-p[i-1].kappa):0.;
            for(const auto& circle:sc_.circles) {
                Point center{q.x+c*circle.x-s*circle.y,q.y+s*circle.x+c*circle.y};
                double gap=distance_field(sc_.field,center)-circle.r;
                r[k++]=w*65.*std::max(0.,.045-gap);
            }
            if(half_brush_>0.) {
                const auto& b=g.brush;
                const double center=cross+sc_.brush_forward*(s*g.c-c*g.s);
                const double width=half_brush_*std::abs(g.c*c+g.s*s);
                const double margin=.5*sc_.field.resolution;
                const double weight=turn_.adaptive ? b.brush_weight : (b.has_target ? .35 : 0.);
                const double scale=w*std::sqrt(weight)/.10;
                r[k++]=scale*std::max(0.,center-width-b.lower-margin);
                r[k++]=scale*std::max(0.,b.upper-center-width-margin);
            }
        }
        return r;
    }

private:
    const Scene& sc_;
    std::vector<Guide> guide_;
    TurnWeights turn_;
    double half_brush_;
};
}

StraightPriorityResult straight_priority(const Scene& sc,const Representation& rep,const Candidate* fallback,
                                         TurnWeights weights,Clock::time_point deadline,
                                         const history::BrushGrid* coverage) {
    StraightObjective objective(sc,weights,coverage);
    StraightPriorityResult result;
    if(coverage)objective.describe(result);
    result.cost=std::numeric_limits<double>::infinity();
    const double allowed_bound=weights.strict?1.e-7:std::max(.001,fallback?fallback->metrics.bound_max:0.)+1.e-8;
    const double allowed_peak=(weights.strict?sc.kappa_max:std::max(sc.kappa_max,fallback?fallback->metrics.kappa_peak:0.))+1.e-8;
    if(fallback && (!weights.strict || (fallback->metrics.bound_max<=allowed_bound &&
       fallback->metrics.kappa_peak<=allowed_peak && inside_dense_corridor(sc,fallback->published_path)))) {
        result.best=*fallback;
        result.cost=objective.residual(fallback->path).squaredNorm();
        result.used_fallback=true;
    }
    auto publish_if_safe=[&](const Vector& x,const Path& coarse,double cost) {
        auto e=evaluate(sc,coarse);
        if(!e.geometry_valid || !e.node_safe || e.bound_max>allowed_bound || e.kappa_peak>allowed_peak)return false;
        auto dense=rep.decode(x,true);
        if(weights.strict && !inside_dense_corridor(sc,dense))return false;
        auto sweep=certify(sc,dense);
        if(!sweep.safe)return false;
        result.best={coarse,std::move(dense),e,sweep,true,true};
        result.cost=cost;
        result.used_fallback=false;
        ++result.feasible_updates;
        return true;
    };
    auto consider=[&](const Vector& x,const Path& coarse,double cost) {
        if(cost<result.cost-1.e-10)publish_if_safe(x,coarse,cost);
    };

    // A straight seed, the recorded reference, and the same-frame six-cost route
    // can reach different sides of an obstacle. They all use the same objective.
    std::vector<Vector> seeds={Vector::Zero(rep.seed().size()),rep.seed()};
    if(fallback)seeds.push_back(rep.curvature_parameters(fallback->path));
    for(Vector x:seeds) {
        if(Clock::now()>=deadline)break;
        auto path=rep.decode(x);Vector r=objective.residual(path);
        double merit=r.squaredNorm(),damping=.04;
        consider(x,path,merit);
        for(int it=0;it<14 && Clock::now()<deadline;++it) {
            Matrix jac(r.size(),x.size());
            for(int j=0;j<x.size();++j) {
                Vector v=x;v[j]+=.0002;
                jac.col(j)=(objective.residual(rep.decode(v))-r)/.0002;
            }
            Matrix h=jac.transpose()*jac;
            h.diagonal().array()+=damping;
            Vector step=h.ldlt().solve(-jac.transpose()*r);
            if(!step.allFinite() || step.norm()<1.e-5)break;
            step*=std::min(1.,1.3/std::max(1.e-9,step.lpNorm<Eigen::Infinity>()));
            bool accepted=false;
            for(double fraction:{1.,.5,.25,.125}) {
                Vector v=x+fraction*step;
                auto next=rep.decode(v);
                Vector res=objective.residual(next);
                double score=res.squaredNorm();
                consider(v,next,score);
                if(score>=merit-1.e-8)continue;
                x=std::move(v);r=std::move(res);merit=score;
                accepted=true;break;
            }
            damping=accepted?std::max(.002,damping*.6):damping*8.;
            if(damping>100.)break;
        }
        if(result.best.checked && merit<result.cost-1.e-8) {
            // Approach a constraint boundary continuously from the certified
            // candidate instead of jumping all the way back to a different shape.
            const Vector old=rep.curvature_parameters(result.best.path);
            for(double f:{.9,.75,.60,.45,.30,.15,.06}) {
                Vector v=old+f*(x-old);auto trial=rep.decode(v);
                consider(v,trial,objective.residual(trial).squaredNorm());
            }
        }
    }

    if(weights.feasible_polish && result.best.checked && Clock::now()<deadline) {
        Vector x=rep.curvature_parameters(result.best.path);
        double damping=.035;
        for(int it=0;it<8 && Clock::now()<deadline;++it) {
            const Path& path=result.best.path;
            const Vector r=objective.residual(path);
            const auto limits=nearby_limits(sc,path);
            Matrix jac(r.size(),x.size()),a(limits.size(),x.size());
            constexpr double h=.0002;
            for(Eigen::Index j=0;j<x.size();++j) {
                Vector v=x;v[j]+=h;
                const auto displaced=rep.decode(v);
                jac.col(j)=(objective.residual(displaced)-r)/h;
                for(size_t k=0;k<limits.size();++k) {
                    const auto& g=limits[k];
                    const auto &p=path[g.node], &q=displaced[g.node];
                    a(k,j)=(g.dx*(q.x-p.x)+g.dy*(q.y-p.y)+g.dyaw*(q.theta-p.theta)+g.dk*(q.kappa-p.kappa))/h;
                }
            }
            Matrix normal=jac.transpose()*jac;
            normal.diagonal().array()+=damping;
            Vector step=constrained_step(normal.ldlt(),jac.transpose()*r,a,limits);
            if(!step.allFinite() || step.norm()<1.e-5)break;
            step*=std::min(1.,.65/std::max(1.e-9,step.lpNorm<Eigen::Infinity>()));
            bool improved=false;
            for(double f:{1.,.5,.25,.125,.0625,.03125}) {
                const Vector trial=x+f*step;
                const auto path_trial=rep.decode(trial);
                const double cost=objective.residual(path_trial).squaredNorm();
                if(cost<result.cost-1.e-8 && publish_if_safe(trial,path_trial,cost)) {
                    x=trial;
                    ++result.polish_updates;
                    improved=true;
                    break;
                }
            }
            if(!improved && damping>=1.)break;
            damping=improved ? std::max(.005,damping*.7) : damping*8.;
        }
    }
    if(result.best.checked && weights.transition_radius>weights.straight_radius && Clock::now()<deadline) {
        const Vector zero=Vector::Zero(rep.seed().size());
        const auto line=rep.decode(zero);
        double deviation=0.;
        for(size_t i=0;i<line.size();++i) {
            const auto& q=result.best.path[i];
            const double heading=std::abs(std::remainder(q.theta-line[i].theta,2.*std::acos(-1.)));
            deviation=std::max({deviation,std::hypot(q.x-line[i].x,q.y-line[i].y),.5*heading});
        }
        if(deviation<weights.transition_radius) {
            const double t=std::clamp((weights.transition_radius-deviation)/
                                  (weights.transition_radius-weights.straight_radius),0.,1.);
            const double target=t*t*(3.-2.*t);
            const auto original=rep.curvature_parameters(result.best.path);
            // Reduce curvature continuously as the current route approaches the straight line.
            // Test the same physical checks even for a perfectly straight proposal.
            for(double step:{1.,.75,.5,.25,.125}) {
                const double fraction=step*target;
                const Vector x=(1.-fraction)*original;
                const auto trial=fraction==1.?line:rep.decode(x);
                // W6's snap may not override the optimized brush fit and bend preference.
                const double cost=objective.residual(trial).squaredNorm();
                if(coverage && cost>result.cost+1.e-9)continue;
                if(publish_if_safe(x,trial,cost))break;
            }
        }
    }
    // A different objective can converge to a valid geometry in the same frame.
    // Apply the strict publication gate even to a route from the original W5.
    if(weights.recover_strict && !result.best.checked && Clock::now()<deadline) {
        const auto initial=project(sc,{sc.start.x,sc.start.y},sc.anchors.front());
        if(initial.lateral<initial.reference.lower-allowed_bound ||
           initial.lateral>initial.reference.upper+allowed_bound)return result;
        auto recover=[&](TurnWeights backup,const history::BrushGrid* grid,const char* name) {
            if(Clock::now()>=deadline)return false;
            auto other=straight_priority(sc,rep,fallback,backup,deadline,grid);
            const auto& candidate=other.best;
            if(!candidate.checked || candidate.metrics.bound_max>allowed_bound ||
               candidate.metrics.kappa_peak>allowed_peak || !inside_dense_corridor(sc,candidate.published_path))return false;
            result.best=std::move(other.best);
            result.cost=objective.residual(result.best.path).squaredNorm();
            result.used_fallback=true;
            result.recovery=name;
            return true;
        };
        if(weights.schedule.enabled) {
            // R2 remains a strictly certified same-frame fallback for the adaptive law.
            auto baseline=weights;
            baseline.schedule={};
            baseline.feasible_polish=false;
            baseline.lateral_gain=1.;
            baseline.trace_weights=false;
            recover(baseline,coverage,"same_frame_r2_recovery");
            return result;
        }
        TurnWeights backup{12.,12.,.06,.16};
        if(weights.smooth!=.08) {
            auto light=weights; light.smooth=.08; light.recover_strict=false;
            if(recover(light,coverage,"same_frame_adaptive_recovery"))return result;
        }
        backup.strict=true;
        if(recover(backup,nullptr,"same_frame_strict_w5"))return result;
        backup.strict=false;
        if(recover(backup,nullptr,"same_frame_rechecked_w5"))return result;
        if(weights.recover_fixed_brush) {
            auto fixed=weights;
            fixed.adaptive=false;
            fixed.recover_strict=false;
            if(recover(fixed,coverage,"same_frame_fixed_brush"))return result;
            fixed.smooth=.08;
            recover(fixed,coverage,"same_frame_fixed_brush_light");
        }
    }
    return result;
}

void prefer_clearance_margin(const Scene& sc,const Representation& rep,const Candidate* fallback,
                             TurnWeights weights,Clock::time_point deadline,const history::BrushGrid* coverage,
                             double margin,StraightPriorityResult& result) {
    auto clearance_ok=[&](const Candidate& candidate) {
        if(candidate.metrics.min_gap<margin)return false;
        for(const auto& q:candidate.published_path) {
            const double c=std::cos(q.theta),s=std::sin(q.theta);
            for(const auto& circle:sc.circles) {
                const Point p{q.x+c*circle.x-s*circle.y,q.y+s*circle.x+c*circle.y};
                if(distance_field(sc.field,p)-circle.r<margin)return false;
            }
        }
        return certify(sc,candidate.published_path,margin).safe;
    };
    if(result.best.checked && clearance_ok(result.best))return;
    result.guard_triggered=true;
    if(Clock::now()>=deadline)return;
    auto secondary_weights=weights;
    secondary_weights.feasible_polish=false;
    secondary_weights.lateral_gain=1.;
    secondary_weights.trace_weights=false;
    auto secondary=straight_priority(sc,rep,fallback,secondary_weights,deadline,coverage);
    if(!secondary.best.checked)return;
    Candidate chosen=std::move(secondary.best);
    double selected_fraction=1.;
    if(result.best.checked) {
        const Vector current=rep.curvature_parameters(result.best.path);
        const Vector delta=rep.curvature_parameters(chosen.path)-current;
        auto trial=[&](double fraction) {
            const Vector x=current+fraction*delta;
            auto path=rep.decode(x);
            const auto e=evaluate(sc,path);
            if(!e.geometry_valid || !e.node_safe || e.kappa_peak>sc.kappa_max+1.e-8 ||
               e.bound_max>1.e-7 || e.min_gap<margin)return false;
            auto dense=rep.decode(x,true);
            if(!inside_dense_corridor(sc,dense))return false;
            Candidate candidate{std::move(path),std::move(dense),e,{},true,true};
            if(!clearance_ok(candidate))return false;
            candidate.swept=certify(sc,candidate.published_path);
            if(!candidate.swept.safe)return false;
            chosen=std::move(candidate);selected_fraction=fraction;return true;
        };
        // Keep the smallest verified departure from the primary solution.
        // The segment can be nonconvex: every accepted point is checked independently.
        double lo=0.;
        for(double f:{.0625,.125,.25,.50,.75,1.}) {
            if(Clock::now()>=deadline)break;
            const bool ok=f==1. ? clearance_ok(chosen) : trial(f);
            if(ok) {
                double hi=f;
                for(int refine=0;refine<4 && Clock::now()<deadline;++refine) {
                    const double mid=.5*(lo+hi);
                    if(trial(mid))hi=mid;
                    else lo=mid;
                }
                break;
            }
            lo=f;
        }
    }
    result.best=std::move(chosen);
    result.guard_mix=selected_fraction;
    result.recovery=selected_fraction==1. ? "clearance_guard_same_frame_w7s" : "clearance_guard_blended";
    result.used_fallback=selected_fraction==1.;
    result.cost=StraightObjective(sc,weights,coverage).residual(result.best.path).squaredNorm();
}
}
