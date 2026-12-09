#include "adaptive_brush.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace cover::search {
Ref reference_at(const Scene& sc,double station) {
    const auto& v=sc.ref;
    const auto it=std::upper_bound(v.begin(),v.end(),station,[](double s,const Ref& r){return s<r.s;});
    const auto j=std::clamp<std::ptrdiff_t>(it-v.begin(),1,v.size()-1);
    const auto& a=v[j-1]; const auto& b=v[j];
    const double f=std::clamp((station-a.s)/(b.s-a.s),0.,1.);
    return {station,a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),
            a.theta+f*std::remainder(b.theta-a.theta,2.*std::acos(-1.)),
            a.lower+f*(b.lower-a.lower),a.upper+f*(b.upper-a.upper),
            f==1.?b.side:a.side,f==1.?b.branch:a.branch};
}

BrushSection brush_section(const Scene& sc,const history::BrushGrid& grid,const Ref& ref,bool check_shortcut) {
    BrushSection out;
    const double half=grid.width()/2.,c=std::cos(ref.theta),s=std::sin(ref.theta);
    const Point center{ref.x+sc.brush_forward*c,ref.y+sc.brush_forward*s};
    const int steps=std::max(1,int(std::ceil(grid.width()/(.5*sc.field.resolution))));
    for(int i=0;i<=steps;++i) {
        const double offset=-half+grid.width()*i/steps;
        const int cell=grid.index({center.x-s*offset,center.y+c*offset});
        if(!grid.in_work(cell) || grid.old(cell))continue;
        if(!out.has_target)out.lower=offset;
        out.upper=offset;
        out.has_target=true;
        out.fresh_fraction+=1./(steps+1.);
    }
    const double start=sc.ref.front().s,end=sc.ref.back().s;
    const double h=std::min(.75,(end-start)/2.);
    const double mid=std::clamp(ref.s,start+h,std::max(start+h,end-h));
    const auto a=reference_at(sc,mid-h),b=reference_at(sc,mid),d=reference_at(sc,mid+h);
    const double ux=b.x-a.x,uy=b.y-a.y,vx=d.x-b.x,vy=d.y-b.y;
    out.bend_rad=std::atan2(std::abs(ux*vy-uy*vx),ux*vx+uy*vy);

    // Replace just this 1.5 m piece of reference with its chord and project
    // the physical brush bar onto the original cross-section. No previous frame is used.
    const double chord=std::hypot(d.x-a.x,d.y-a.y);
    if(check_shortcut && chord>1.e-6) {
        const double f=std::clamp((ref.s-a.s)/(2.*h),0.,1.);
        const double cx=(d.x-a.x)/chord,cy=(d.y-a.y)/chord;
        out.tangent_x=cx;out.tangent_y=cy;
        out.tangent_confidence=std::pow(std::clamp(chord/(2.*h),0.,1.),2);
        const Point rear{a.x+f*(d.x-a.x),a.y+f*(d.y-a.y)};
        double clearance=std::numeric_limits<double>::infinity();
        for(const auto& circle:sc.circles) {
            const Point pc{rear.x+cx*circle.x-cy*circle.y,rear.y+cy*circle.x+cx*circle.y};
            clearance=std::min(clearance,distance_field(sc.field,pc)-circle.r);
        }
        const double z=std::clamp((.12-clearance)/.12,0.,1.);
        out.obstacle_risk=z*z*(3.-2.*z);
    }
    if(out.has_target) {
        double shortfall=grid.width();
        if(chord>1.e-6) {
            const double f=std::clamp((ref.s-a.s)/(2.*h),0.,1.);
            const double cx=(d.x-a.x)/chord,cy=(d.y-a.y)/chord;
            const double x=a.x+f*(d.x-a.x)+sc.brush_forward*cx;
            const double y=a.y+f*(d.y-a.y)+sc.brush_forward*cy;
            const double lateral=-s*(x-center.x)+c*(y-center.y);
            const double extent=half*std::abs(c*cx+s*cy);
            shortfall=std::max({0.,lateral-extent-out.lower,out.upper-lateral-extent});
        }
        out.shortfall_m=shortfall;
        const double z=std::clamp((shortfall-.5*sc.field.resolution)/.15,0.,1.);
        out.risk=z*z*(3.-2.*z);
        out.brush_weight=.35+.90*out.risk;
    }
    const double beta=out.bend_rad/(std::acos(-1.)/6.);
    out.turning_weight=4.5+7.5*(1.-out.risk)/(1.+beta*beta);
    return out;
}

// Smooth only explanatory signals, never the required physical brush cross-section.
// Arc-length quadrature keeps the profile stable if the final station is shortened.
void schedule_sections(const std::vector<double>& stations,std::vector<BrushSection>& sections,
                       const BrushSchedule& law) {
    std::vector<double> masses(stations.size());
    for(size_t j=0;j<stations.size();++j) {
        masses[j]=.5*(stations[std::min(j+1,stations.size()-1)]-stations[j?j-1:0]);
    }
    for(size_t i=0;i<sections.size();++i) {
        double mass=0.,cover=0.,obstacle=0.,active=0.;
        constexpr double radius=.40;
        const auto first=std::lower_bound(stations.begin(),stations.end(),stations[i]-radius);
        for(size_t j=size_t(first-stations.begin());j<stations.size() && stations[j]<stations[i]+radius;++j) {
            const auto& b=sections[j];
            const double w=masses[j]*(1.-std::abs(stations[j]-stations[i])/radius);
            const double beta=b.bend_rad/(std::acos(-1.)/6.);
            const double bend=beta*beta/(1.+beta*beta);
            cover+=w*(b.risk+(1.-b.risk)*bend*b.fresh_fraction);
            obstacle+=w*b.obstacle_risk;
            if(b.has_target)active+=w;
            mass+=w;
        }
        auto& b=sections[i];
        b.target_persistence=std::clamp(active/mass,0.,1.);
        b.cover_pressure=std::clamp(cover/mass,0.,1.);
        b.obstacle_pressure=std::clamp(obstacle/mass,0.,1.);
        const double c=law.fixed ? .5 : b.cover_pressure;
        const double demand=law.fixed ? .5 : 1.-(1.-c)*(1.-b.obstacle_pressure);
        b.turning_weight=12.-10.*demand;
        b.brush_weight=b.has_target ? law.brush_gain*(.55+1.75*c) : 0.;
        if(law.heading_gain>0. && !law.fixed)b.brush_weight*=.4+.6*b.target_persistence;
        b.smooth_weight=law.smooth_gain*(2.5-1.5*demand);
        b.position_weight=1.+demand;
    }
}
}
