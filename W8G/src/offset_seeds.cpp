#include "cover_representation.hpp"
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
namespace cover::search {
struct Sample {double x,y,heading,curvature;};
std::vector<Vector> Representation::offset_seeds(bool short_recovery) const {
    const auto& sc=scene_;
    auto continuous=[&](double s){
        auto pos=std::upper_bound(sc.ref.begin(),sc.ref.end(),s,[](double v,const Ref& p){return v<p.s;});
        int j=std::clamp(int(pos-sc.ref.begin())-1,0,int(sc.ref.size())-2);
        const auto& a=sc.ref[j];const auto& b=sc.ref[j+1];double u=std::clamp((s-a.s)/(b.s-a.s),0.,1.);
        int l=std::max(0,j-2),r=std::min(int(sc.ref.size())-1,j+3);
        double rotation=std::remainder(sc.ref[r].theta-sc.ref[l].theta,2*M_PI)/(sc.ref[r].s-sc.ref[l].s);
        return Sample{a.x+u*(b.x-a.x),a.y+u*(b.y-a.y),a.theta+u*std::remainder(b.theta-a.theta,2*M_PI),std::clamp(rotation,-1.8,1.8)};
    };
    auto qr=basis_.colPivHouseholderQr();
    std::vector<Vector> guesses;
    const std::vector<double> offsets=short_recovery?std::vector<double>{-.20,.20,0.}:std::vector<double>{-.40,-.20,0.,.22,.43,.65};
    const std::vector<double> lookaheads=short_recovery?std::vector<double>{.42}:std::vector<double>{.42,.68,1.05};
    const std::vector<double> bends=short_recovery?std::vector<double>{0.}:std::vector<double>{0.,.5};
    for(double offset:offsets){
        for(double look:lookaheads)for(double bend:bends){
            Vector nodes(sc.stations.size());
            auto state=sc.start;double station=sc.anchors.front();
            for(size_t i=0;i<sc.stations.size();++i){
                const double h=i+1<sc.stations.size()?sc.stations[i+1]-sc.stations[i]:0.;
                if(i){
                    double nearest=1e20,next=station;
                    for(int k=0;k<=8;++k){
                        double test=std::min(station+.045*k,sc.ref.back().s);auto t=continuous(test);
                        double dist=std::hypot(t.x-state.x,t.y-state.y);
                        if(dist<nearest){nearest=dist;next=test;}
                    }
                    station=next;
                }
                auto target=continuous(station+look);
                double side=offset-bend*target.curvature;
                double dx=target.x-std::sin(target.heading)*side-state.x;
                double dy=target.y+std::cos(target.heading)*side-state.y;
                double k=2.*(-std::sin(state.theta)*dx+std::cos(state.theta)*dy)/std::max(.04,dx*dx+dy*dy);
                k=std::clamp(k,-sc.kappa_max,sc.kappa_max);nodes[i]=k;
                state.x+=h*std::cos(state.theta+.5*h*k);state.y+=h*std::sin(state.theta+.5*h*k);state.theta+=h*k;
            }
            guesses.push_back(qr.solve(nodes));
        }
    }
    return guesses;
}
}
