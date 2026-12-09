#include "cover_representation.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace cover::search {
namespace {
Vector residuals(const Scene& sc,const Path& path,double clearance,double brush_scale,
                 std::vector<Detail>& info,std::vector<double>& circle_gaps){
    const int n=static_cast<int>(sc.stations.size());
    const bool restoration=brush_scale<0.;
    const double task_scale=restoration?.002:1.;
    brush_scale=std::abs(brush_scale);
    Vector out(n*(9+sc.circles.size()));int k=0;
    evaluate(sc,path,&info,&circle_gaps);
    if(info.size()!=sc.stations.size()){out.setConstant(1e6);return out;}
    const double length=path.back().s;
    double previous=0.;
    for(int i=0;i<n;++i){
        const auto& d=info[i];const auto& p=path[i];
        const double ds=i?p.s-path[i-1].s:0.;
        const double scale=std::sqrt((ds+(i+1<n?path[i+1].s-p.s:0.))/(2*length));
        for(std::size_t j=0;j<sc.circles.size();++j){
            const double gap=circle_gaps[i*sc.circles.size()+j];
            out[k++]=scale*std::sqrt(1000./sc.circles.size())*std::max(0.,clearance-gap)/.05;
        }
        out[k++]=scale*(restoration?600.:180.)*d.signed_longitudinal;
        const double step=d.sigma-previous;
        out[k++]=i?scale*(restoration?600.:150.)*(std::min(0.,step-(restoration?.00025:0.))+std::max(0.,step-3*ds-.05+(restoration?.00025:0.))):0.;
        previous=d.sigma;
        out[k++]=task_scale*scale*std::sqrt(500.)*std::copysign(std::max(0.,std::abs(p.kappa)-sc.kappa_max),p.kappa)/.2;
        out[k++]=task_scale*scale*std::sqrt(10.)*std::max(0.,.5-d.rear_distance)/.1;
        const double brush_weight=task_scale*scale*brush_scale;
        out[k++]=brush_weight*(d.brush.x-d.target.x)/.05;
        out[k++]=brush_weight*(d.brush.y-d.target.y)/.05;
        out[k++]=task_scale*scale*10.*std::min(0.,d.lateral-d.lower)/.05;
        out[k++]=task_scale*scale*10.*std::max(0.,d.lateral-d.upper)/.05;
        out[k++]=i?task_scale*std::sqrt(.1/(ds*length))*(p.kappa-path[i-1].kappa):0.;

    }
    return out;
}
}
Vector local_fit(const Scene& scene,const Representation& rep,Vector x,double margin,double brush_scale,
                 int iterations,std::chrono::steady_clock::time_point stop,int& evaluations){
    std::vector<Detail> details;
    std::vector<double> circle_gaps;
    auto query=[&](const Vector& p){
        ++evaluations;
        return residuals(scene,rep.decode(p),margin,brush_scale,details,circle_gaps);
    };
    Vector r=query(x);double norm=r.squaredNorm(),damping=.02;
    for(int t=0;t<iterations;++t){
        if(std::chrono::steady_clock::now()>=stop)break;
        Matrix jac(r.size(),x.size());
        for(int j=0;j<x.size();++j){
            Vector y=x;y[j]+=.001;
            jac.col(j)=(query(y)-r)/.001;
        }
        Matrix h=jac.transpose()*jac;
        h.diagonal()+=damping*h.diagonal().cwiseMax(1.);
        Vector delta=h.ldlt().solve(-jac.transpose()*r);
        if(!delta.allFinite()||delta.norm()<1e-6)break;
        delta*=std::min(1.,1.4/std::max(.00001,delta.lpNorm<Eigen::Infinity>()));
        Vector next=query(x+delta);double trial=next.squaredNorm();
        if(trial<norm){norm=trial;x+=delta;r=std::move(next);damping=std::max(.0001,damping*.45);}
        else damping=std::min(1.e7,damping*4.);
    }
    return x;
}
}
