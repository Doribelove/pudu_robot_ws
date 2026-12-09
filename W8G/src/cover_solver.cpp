#include "cover_representation.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <tuple>

namespace cover {
namespace {
using Clock=std::chrono::steady_clock;
using search::Matrix;
using search::Vector;

struct Rank {
    int group;
    double v1,v2,v3;
    bool operator<(const Rank& other) const {
        return std::tie(group,v1,v2,v3)<std::tie(other.group,other.v1,other.v2,other.v3);
    }
};
Rank rank(const Evaluation& r,bool scored) {
    if (!scored || !std::isfinite(r.total) || !std::isfinite(r.min_gap) || !std::isfinite(r.task) ||
        !std::isfinite(r.projection_residual) || !std::isfinite(r.order_violation)) return {3,0.,0.,0.};
    if (!r.geometry_valid) return {2,r.projection_residual+r.order_violation,r.total,0.};
    if (!r.node_safe) return {1,std::max(0.,-r.min_post_gap),r.component[0],r.total};
    return {0,r.total,0.,0.};
}

struct Trial {
    Vector params;
    Rank rank;
};

class Cma {
public:
    Cma(int dimension,int population,double scale) : n(dimension),sigma(scale),
        weights(population/2),pc(Vector::Zero(n)),ps(pc),C(Matrix::Identity(n,n)),factor(C),inverse_root(C) {
        for (int i=0;i<weights.size();++i) weights[i]=std::log(weights.size()+.5)-std::log(i+1.);
        weights/=weights.sum(); effective=1./weights.squaredNorm();
        cc=(4.+effective/n)/(n+4.+2.*effective/n);
        cs=(effective+2.)/(n+effective+5.);
        c1=2./(std::pow(n+1.3,2)+effective);
        cmu=std::min(1.-c1,2.*(effective-2.+1./effective)/(std::pow(n+2.,2)+effective));
        damping=1.+2.*std::max(0.,std::sqrt((effective-1.)/(n+1.))-1.)+cs;
        norm=std::sqrt(n)*(1.-1./(4.*n)+1./(21.*n*n));
    }
    Vector sample(const Vector& mean,const Vector& noise) const {return mean+sigma*(factor*noise);}
    void update(Vector& mean,const std::vector<Trial>& samples,int generation) {
        if (samples[weights.size()-1].rank.group==3) return;
        Vector displacement=Vector::Zero(n);
        Matrix rank_mu=Matrix::Zero(n,n);
        for (int i=0;i<weights.size();++i) {
            const Vector direction=(samples[i].params-mean)/sigma;
            displacement.noalias()+=weights[i]*direction;
            rank_mu.noalias()+=weights[i]*(direction*direction.transpose());
        }
        mean+=sigma*displacement;
        ps=(1.-cs)*ps+std::sqrt(cs*(2.-cs)*effective)*inverse_root*displacement;
        const bool step_ok=ps.norm()/(std::sqrt(1.-std::pow(1.-cs,2.*generation))*norm)<1.4+2./(n+1.);
        pc=(1.-cc)*pc+double(step_ok)*std::sqrt(cc*(2.-cc)*effective)*displacement;
        Matrix next=(1.-c1-cmu)*C+c1*(pc*pc.transpose()+double(!step_ok)*cc*(2.-cc)*C)+cmu*rank_mu;
        sigma*=std::exp(cs/damping*(ps.norm()/norm-1.));
        Eigen::SelfAdjointEigenSolver<Matrix> eigen((next+next.transpose())*.5);
        if (eigen.info()!=Eigen::Success || !std::isfinite(sigma) || !(sigma>0.))
            throw std::runtime_error("invalid CMA distribution");
        Vector values=eigen.eigenvalues().cwiseMax(std::max(1e-30,eigen.eigenvalues().maxCoeff()*1e-14));
        factor=eigen.eigenvectors()*values.cwiseSqrt().asDiagonal();
        C=factor*factor.transpose();
        inverse_root=eigen.eigenvectors()*values.cwiseSqrt().cwiseInverse().asDiagonal()*eigen.eigenvectors().transpose();
    }
private:
    int n; double sigma,effective,cc,cs,c1,cmu,damping,norm;
    Vector weights,pc,ps;
    Matrix C,factor,inverse_root;
};

double ms_since(Clock::time_point start) {
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}
}

SolveResult solve(const Scene& scene, const SolveOptions& opts, Clock::time_point started) {
    if (opts.method != "contour" || opts.representation != "kappa")
        throw std::invalid_argument("W8G uses the contour initializer with curvature coefficients");
    if (opts.population < 4 || opts.population > 8192 || opts.generations < 0 ||
        opts.generations > 10000 || opts.coefficients < 2 || !std::isfinite(opts.budget_ms) ||
        opts.budget_ms < 0. || !std::isfinite(opts.sigma_kappa) || opts.sigma_kappa <= 0.)
        throw std::invalid_argument("invalid contour search options");
    SolveResult out;
    search::Representation representation(scene,opts);
    Vector seed=representation.seed(),mean=seed;
    const int n=mean.size();
    const double sigma=opts.sigma_kappa;
    const bool limited=opts.budget_ms>0.;
    std::mt19937_64 random(opts.seed);
    std::normal_distribution<double> gaussian;
    auto evaluate_params=[&](const Vector& x) {
        Candidate c; ++out.evaluations;
        c.path=representation.decode(x);
        if (!c.path.empty()) {
            c.metrics=evaluate(scene,c.path);c.scored=true;
        }
        return c;
    };
    auto check=[&](Candidate& c,const Vector& params) {
        ++out.sweep_checks;c.checked=true;
        auto dense=representation.decode(params,true);
        c.swept=certify(scene,dense);
        if (c.swept.safe) c.published_path=std::move(dense);
        return c.swept.safe;
    };

    Vector best_params=seed;
    out.initial=evaluate_params(seed);
    Rank diagnostic=rank(out.initial.metrics,out.initial.scored);
    const auto seed_check_start=Clock::now();
    if (diagnostic.group==0 && check(out.initial,seed)) {
        out.best=out.initial;out.success=true;
    }
    const double reserve=std::min(opts.budget_ms*.40,std::max(2.,ms_since(seed_check_start)*2.+1.));
    out.diagnostic=out.initial;
    const double search_budget=std::min(76.,opts.budget_ms-reserve);
    auto search_full=[&] {return limited && ms_since(started)>=search_budget;};
    struct Finalist { Vector params; Candidate cand; };
    std::vector<Finalist> finalists;
    Candidate deterministic;
    const auto time_limit=limited
        ? started+std::chrono::microseconds(static_cast<long>(1000.*std::max(1.,search_budget)))
        : Clock::time_point::max();
    {
        const Vector candidate=search::local_fit(scene,representation,seed,.012,1.,23,time_limit,out.fit_evaluations);
        Candidate c=evaluate_params(candidate);Rank ord=rank(c.metrics,c.scored);
        if(ord<diagnostic){mean=candidate;diagnostic=ord;out.diagnostic=c;}
        if(ord.group==0&&check(c,candidate)&&(!out.success||c.metrics.total<out.best.metrics.total)){
            best_params=candidate;deterministic=c;out.best=std::move(c);out.success=true;
        }
    }
    const bool good_seed=out.success && deterministic.scored && deterministic.metrics.total<=1.0;
    if (opts.generations>0 && !good_seed) {
        Cma cma(n,opts.population,sigma);
        int cma_age=0;
        for(int g=0;g<std::max(1,opts.generations-12);++g) {
            if(g==4 && !out.success && finalists.empty() && !search_full()){
                out.used_corridor_seeds=true;
                // Try both sides of the current reference before spending the
                // remaining budget on random search. The same options apply in every frame.
                for(const Vector& init:representation.offset_seeds(true)){
                    if(search_full())break;
                    ++out.seed_proposals;
                    Vector x=search::local_fit(scene,representation,init,.016,.3,25,time_limit,out.fit_evaluations);
                    Candidate c=evaluate_params(x);
                    if(rank(c.metrics,c.scored).group!=0 && !search_full()){
                        x=search::local_fit(scene,representation,x,.009,-1.,40,time_limit,out.fit_evaluations);
                        c=evaluate_params(x);
                    }
                    const Rank order=rank(c.metrics,c.scored);
                    if(order<diagnostic){out.diagnostic=c;diagnostic=order;mean=x;}
                    if(order.group==0 && check(c,x)){
                        best_params=x;mean=x;out.best=std::move(c);out.success=true;
                        cma=Cma(n,opts.population,sigma);cma_age=0;
                        break;
                    }
                }
            }
            Candidate generation_best;Rank generation_rank{4,0.,0.,0.};
            std::vector<Trial> sample; sample.reserve(opts.population);
            for(int j=0;j<opts.population;++j) {
                if (search_full()) {out.deadline_hit=true;break;}
                Vector eps(n);
                for (int k=0;k<n;++k) eps[k]=gaussian(random);
                Vector x=cma.sample(mean,eps);
                Candidate c=evaluate_params(x);
                const Rank order=rank(c.metrics,c.scored);
                sample.push_back({x,order});
                if (order<generation_rank) {generation_rank=order; generation_best=c;}
                if (order<diagnostic) {out.diagnostic=c;diagnostic=order;}
                if (order.group==0 && (!out.success || c.metrics.total<out.best.metrics.total))
                    finalists.push_back({std::move(x),std::move(c)});
            }
            if (sample.size()!=size_t(opts.population)) break;
            ++out.completed_generations;
            out.last_generation=std::move(generation_best);
            std::stable_sort(sample.begin(),sample.end(),[](const Trial& a,const Trial& b){return a.rank<b.rank;});
            if (sample.front().rank.group==3) continue;
            cma.update(mean,sample,++cma_age);
        }
    }
    std::stable_sort(finalists.begin(),finalists.end(),[](const Finalist& a,const Finalist& b) {
        return a.cand.metrics.total<b.cand.metrics.total;
    });
    for (auto& f:finalists) {
        if (limited && ms_since(started)>=opts.budget_ms) {out.deadline_hit=true;break;}
        if (check(f.cand,f.params)) {best_params=f.params;out.best=std::move(f.cand);out.success=true;break;}
        const Rank rejected=rank(f.cand.metrics,f.cand.scored);
        if (!out.success && !out.diagnostic.checked && !(diagnostic<rejected) && !(rejected<diagnostic))
            out.diagnostic=f.cand;
    }
    // Spend the saved sampling rounds refining the current frame's safe answer.
    if(out.success && !search_full()){
        Vector x=search::local_fit(scene,representation,best_params,.006,1.,8,time_limit,out.fit_evaluations);
        auto c=evaluate_params(x);
        if(c.scored && c.metrics.geometry_valid && c.metrics.node_safe && c.metrics.total<out.best.metrics.total && check(c,x)){
            best_params=x;out.best=std::move(c);
        }
    }
    if(deterministic.scored && deterministic.checked && deterministic.swept.safe && out.success &&
       deterministic.metrics.total <= out.best.metrics.total*1.04+.1 &&
       deterministic.metrics.brush_mean<=out.best.metrics.brush_mean+.012)
        out.best=std::move(deterministic);
    out.elapsed_ms=ms_since(started);
    if (limited && out.elapsed_ms>opts.budget_ms) out.deadline_hit=true;
    return out;
}
}
