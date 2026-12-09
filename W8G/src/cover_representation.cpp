#include "cover_representation.hpp"
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cover::search {
namespace {
struct BasisRow {
    Vector b, d, dd;
};
struct BSpline {
    int count, degree;
    std::vector<double> knots;
    explicit BSpline(int n) : count(n), degree(std::min(3,n-1)), knots(n+degree+1,1.) {
        std::fill_n(knots.begin(),degree+1,0.);
        for (int j=1;j<n-degree;++j) knots[degree+j]=double(j)/(n-degree);
    }
    BasisRow at(double fraction) const {
        // One-sided derivatives at both clamped endpoints.
        const double u=std::clamp(fraction,0.,std::nextafter(1.,0.));
        const int width=static_cast<int>(knots.size())-1;
        BasisRow row{Vector::Zero(width),Vector::Zero(width),Vector::Zero(width)};
        for (int i=0;i<width;++i) if (knots[i]<=u && u<knots[i+1]) row.b[i]=1.;
        for (int d=1;d<=degree;++d) {
            for (int j=0;j<width-d;++j) {
                const double left=knots[j+d]-knots[j],right=knots[j+d+1]-knots[j+1];
                const double inv_l=left>0.?1./left:0., inv_r=right>0.?1./right:0.;
                row.dd[j]=d*(inv_l*row.d[j]-inv_r*row.d[j+1]);
                row.d[j]=d*(inv_l*row.b[j]-inv_r*row.b[j+1]);
                row.b[j]=(u-knots[j])*inv_l*row.b[j]+(knots[j+d+1]-u)*inv_r*row.b[j+1];
            }
        }
        row.b.conservativeResize(count);
        row.d.conservativeResize(count);
        row.dd.conservativeResize(count);
        if (fraction>=1.) { row.b.setZero(); row.b[count-1]=1.; }
        return row;
    }
};

State advance(State p,double rate,double step) {
    const double t1=p.theta, t2=t1+.5*step*p.kappa;
    const double t3=t1+.5*step*(p.kappa+.5*step*rate);
    const double t4=t1+step*(p.kappa+.5*step*rate);
    p.x+=step*(std::cos(t1)+2.*std::cos(t2)+2.*std::cos(t3)+std::cos(t4))/6.;
    p.y+=step*(std::sin(t1)+2.*std::sin(t2)+2.*std::sin(t3)+std::sin(t4))/6.;
    p.theta=t4; p.kappa+=step*rate; p.s+=step;
    return p;
}

Path rollout(const Scene& sc,const Vector& kappa,Path* dense=nullptr) {
    Path path;
    path.reserve(sc.stations.size());
    State p=sc.start;
    p.s=0.;p.kappa=kappa[0];path.push_back(p);
    if (dense) dense->push_back(p);
    for (size_t i=1;i<sc.stations.size();++i) {
        const double h=sc.stations[i]-sc.stations[i-1];
        const int sub=std::max(1,static_cast<int>(std::ceil(h/.025)));
        const double rate=(kappa[i]-kappa[i-1])/h;
        for (int j=0;j<sub;++j) {
            p=advance(p,rate,h/sub);
            if (dense) dense->push_back(p);
        }
        p.s=sc.stations[i]; p.kappa=kappa[i]; path.push_back(p);
        if (dense) dense->back()=p;
    }
    return path;
}
}

Representation::Representation(const Scene& sc,const SolveOptions& options)
    : scene_(sc) {
    if (options.representation!="kappa") throw std::invalid_argument("unknown representation");
    const auto n=sc.stations.size();
    if (options.coefficients<2 || n<2 || sc.seed_kappa.size()!=n ||
        sc.stations[0]!=0. || !(sc.stations.back()>0.) || sc.stations.back()>5.+1e-8)
        throw std::invalid_argument("invalid curvature seed or arc grid");
    const int dim=std::min<int>(options.coefficients,n);
    const BSpline spline(dim);
    const double length=sc.stations.back();
    basis_.resize(n,dim);
    for (size_t j=0;j<n;++j) {
        if (!std::isfinite(sc.seed_kappa[j]) || !std::isfinite(sc.stations[j]) ||
            (j && sc.stations[j]<=sc.stations[j-1])) throw std::invalid_argument("invalid stations or curvature");
        basis_.row(j)=spline.at(sc.stations[j]/length).b.transpose();
    }
    mean_=basis_.colPivHouseholderQr().solve(Eigen::Map<const Vector>(sc.seed_kappa.data(),n));
    const Vector initial_k=basis_*mean_;
    initial_=rollout(sc,initial_k);
}

Vector Representation::curvature_parameters(const Path& path) const {
    if (path.size()!=scene_.stations.size())
        throw std::invalid_argument("curvature refit needs the original station grid");
    Vector curvature(path.size());
    for (size_t i=0;i<path.size();++i) {
        if(std::abs(path[i].s-scene_.stations[i])>1e-8)
            throw std::invalid_argument("curvature refit station mismatch");
        curvature[int(i)]=path[i].kappa;
    }
    return basis_.colPivHouseholderQr().solve(curvature);
}

Path Representation::decode(const Vector& params,bool dense) const {
    if (params.size()!=mean_.size() || !params.allFinite()) return {};
    if (!dense) return rollout(scene_,basis_*params);
    Path sampled;
    rollout(scene_,basis_*params,&sampled);
    return sampled;
}
}
