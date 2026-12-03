#include "rdk/scan/odometry.hpp"

#include <cmath>

namespace rdk::scan {

std::optional<Twist2> ScanOdometry::update(const ScanPoints& scan, double heading_change) {
  auto rebase = [&] {
    std::vector<Eigen::Vector2d> points;
    points.reserve(scan.hits.size());
    for (const auto& p : scan.hits) points.push_back(p.cast<double>());
    reference_ = LikelihoodField::from_points(points, 0.04, 0.07);
    relative_ = {};
  };
  const double dt = last_stamp_ >= 0 ? scan.stamp - last_stamp_ : -1;
  last_stamp_ = scan.stamp;
  if (reference_.empty() || dt <= 0 || dt > 1.0) {
    rebase();
    velocity_ = {};
    return std::nullopt;
  }
  const Pose2 guess = relative_ * Pose2{velocity_.v * dt, 0, heading_change != 0 ? heading_change : velocity_.w * dt};
  MatchOptions o;
  o.window_xy = 0.12;
  o.window_theta = 0.12;
  o.prior_sigma = Eigen::Vector3d(0.08, 0.02, 0.05);  // 差速车横向走不了
  const MatchResult m = match_scan(reference_, scan.hits, guess, o);
  if (!m.valid() || m.inlier < 0.4) {
    rebase();
    return std::nullopt;
  }
  const Pose2 step = relative_.inverse() * m.pose;
  velocity_ = {step.x / dt, step.theta / dt};
  relative_ = m.pose;
  if (std::hypot(relative_.x, relative_.y) > 0.15 || std::abs(relative_.theta) > 0.2) rebase();
  return velocity_;
}

}  // namespace rdk::scan
