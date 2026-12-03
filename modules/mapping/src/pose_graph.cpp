#include "rdk/mapping/pose_graph.hpp"

#include <cmath>

#include <Eigen/Sparse>

namespace rdk::mapping {
namespace {

Eigen::Vector3d residual(const Pose2& a, const Pose2& b, const PoseEdge& e) {
  const Pose2 error = e.relative.inverse() * (a.inverse() * b);
  return Eigen::Vector3d(error.x / e.sigma.x(), error.y / e.sigma.y(), error.theta / e.sigma.z());
}

Pose2 nudge(const Pose2& p, int axis, double h) {
  Pose2 q = p;
  if (axis == 0) q.x += h;
  if (axis == 1) q.y += h;
  if (axis == 2) q.theta = wrap_angle(q.theta + h);
  return q;
}

}  // namespace

double optimize_pose_graph(std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges, int iterations) {
  const int n = static_cast<int>(poses.size());
  if (n < 2 || edges.empty()) return 0;
  const int size = 3 * (n - 1);
  double cost = 0;
  for (int it = 0; it < iterations; ++it) {
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(edges.size() * 36 + size);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(size);
    cost = 0;
    for (const auto& e : edges) {
      const Eigen::Vector3d r = residual(poses[e.from], poses[e.to], e);
      double weight = 1;
      if (e.robust) {
        const double norm = r.norm();
        constexpr double kHuber = 2.0;
        if (norm > kHuber) weight = kHuber / norm;
      }
      cost += weight * r.squaredNorm();
      Eigen::Matrix3d ja, jb;
      constexpr double h = 1e-6;
      for (int k = 0; k < 3; ++k) {
        ja.col(k) = (residual(nudge(poses[e.from], k, h), poses[e.to], e) - r) / h;
        jb.col(k) = (residual(poses[e.from], nudge(poses[e.to], k, h), e) - r) / h;
      }
      const int index[2] = {3 * (e.from - 1), 3 * (e.to - 1)};
      const Eigen::Matrix3d* jac[2] = {&ja, &jb};
      for (int u = 0; u < 2; ++u) {
        if (index[u] < 0) continue;
        b.segment<3>(index[u]) -= weight * jac[u]->transpose() * r;
        for (int v = 0; v < 2; ++v) {
          if (index[v] < 0) continue;
          const Eigen::Matrix3d block = weight * jac[u]->transpose() * (*jac[v]);
          for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) triplets.emplace_back(index[u] + row, index[v] + col, block(row, col));
          }
        }
      }
    }
    for (int k = 0; k < size; ++k) triplets.emplace_back(k, k, 1e-6);
    Eigen::SparseMatrix<double> a(size, size);
    a.setFromTriplets(triplets.begin(), triplets.end());
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(a);
    if (solver.info() != Eigen::Success) break;
    const Eigen::VectorXd dx = solver.solve(b);
    if (!dx.allFinite()) break;
    for (int i = 1; i < n; ++i) {
      poses[i].x += dx(3 * (i - 1));
      poses[i].y += dx(3 * (i - 1) + 1);
      poses[i].theta = wrap_angle(poses[i].theta + dx(3 * (i - 1) + 2));
    }
    if (dx.lpNorm<Eigen::Infinity>() < 1e-5) break;
  }
  return cost;
}

}  // namespace rdk::mapping
