#pragma once
#include "cover_solver.hpp"
#include <Eigen/Core>
#include <vector>

namespace cover::search {
using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;

class Representation {
public:
    Representation(const Scene& scene, const SolveOptions& options);
    std::vector<Vector> offset_seeds(bool short_recovery=false) const;
    Path decode(const Vector& parameters, bool dense=false) const;
    Vector curvature_parameters(const Path& path) const;
    const Vector& seed() const { return mean_; }
    const Path& initial_path() const { return initial_; }
    const Matrix& curvature_basis() const { return basis_; }
private:
    const Scene& scene_;
    Vector mean_;
    Matrix basis_;
    Path initial_;
};
Vector local_fit(const Scene&,const Representation&,Vector,double margin,double brush_scale,int iterations,
                 std::chrono::steady_clock::time_point deadline,int& evaluations);
}
