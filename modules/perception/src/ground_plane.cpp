#include "rdk/perception/ground_plane.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

namespace rdk::perception {

GroundPlane fit_ground(const std::vector<GroundSample>& samples, const DetectorConfig& config) {
  GroundPlane prior;
  if (static_cast<int>(samples.size()) < config.ground_min_inliers) return prior;

  Eigen::Vector3d x(0, 0, 0);  // a, b, c
  int inliers = 0;
  double rms = 0;
  double spread_x = 0, spread_y = 0;
  constexpr int kIterations = 5;
  for (int it = 0; it < kIterations; ++it) {
    // 门限从先验的宽门限逐步收紧到 1/3
    const double shrink = 1.0 - (2.0 / 3.0) * static_cast<double>(it) / (kIterations - 1);
    Eigen::Matrix3d ata = Eigen::Matrix3d::Zero();
    Eigen::Vector3d atb = Eigen::Vector3d::Zero();
    inliers = 0;
    double sum_w = 0, sum_r2 = 0;
    Eigen::Vector2d mean = Eigen::Vector2d::Zero(), mean2 = Eigen::Vector2d::Zero();
    for (const auto& s : samples) {
      const double px = s.p.x(), py = s.p.y(), pz = s.p.z();
      const double r = pz - (x.x() * px + x.y() * py + x.z());
      const double gate = s.gate * shrink;
      if (std::abs(r) >= gate) continue;
      const double u = r / gate;
      const double w = (1 - u * u) * (1 - u * u);  // Tukey
      const Eigen::Vector3d row(px, py, 1.0);
      ata += w * row * row.transpose();
      atb += w * row * pz;
      ++inliers;
      sum_w += w;
      sum_r2 += w * r * r;
      mean += w * Eigen::Vector2d(px, py);
      mean2 += w * Eigen::Vector2d(px * px, py * py);
    }
    if (inliers < config.ground_min_inliers || sum_w <= 0) return prior;
    mean /= sum_w;
    mean2 /= sum_w;
    spread_x = std::sqrt(std::max(0.0, mean2.x() - mean.x() * mean.x()));
    spread_y = std::sqrt(std::max(0.0, mean2.y() - mean.y() * mean.y()));
    rms = std::sqrt(sum_r2 / sum_w);
    // 点挤在一条线上时斜率定不下来
    if (spread_x < 0.10 || spread_y < 0.10) return prior;
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(ata);
    if (ldlt.info() != Eigen::Success) return prior;
    x = ldlt.solve(atb);
    if (!x.allFinite()) return prior;
  }

  GroundPlane plane;
  plane.a = x.x();
  plane.b = x.y();
  plane.c = x.z();
  plane.inliers = inliers;
  plane.rms = rms;
  plane.tilt = std::atan(std::hypot(plane.a, plane.b));
  plane.offset = plane.c;
  if (plane.tilt > config.ground_max_tilt || std::abs(plane.offset) > config.ground_max_offset) {
    GroundPlane rejected = prior;
    rejected.mismatch = true;
    rejected.inliers = inliers;
    rejected.rms = rms;
    rejected.tilt = plane.tilt;
    rejected.offset = plane.offset;
    return rejected;
  }
  plane.fitted = true;
  return plane;
}

}  // namespace rdk::perception
