#include "rdk/scan/points.hpp"

#include <algorithm>
#include <cmath>

namespace rdk::scan {

ScanPoints scan_to_points(const LaserScan& scan, const Mount& mount, double max_range, double self_radius) {
  ScanPoints out;
  out.stamp = scan.stamp;
  const Eigen::Isometry3d t = mount.transform();
  out.origin = Eigen::Vector2f(static_cast<float>(t.translation().x()), static_cast<float>(t.translation().y()));
  const double limit = std::min(max_range, scan.range_max > 0 ? scan.range_max : max_range);
  out.hits.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    const double a = scan.angle_min + i * scan.angle_increment;
    const bool miss = !(r > 0) || r > limit || r < scan.range_min;
    // 读数为 0 在多数雷达上是 "没测到", 不能当成这条射线是空的
    if (miss && !(r > limit)) continue;
    const double use = miss ? limit : r;
    const Eigen::Vector3d p = t * Eigen::Vector3d(use * std::cos(a), use * std::sin(a), 0);
    const Eigen::Vector2f q(static_cast<float>(p.x()), static_cast<float>(p.y()));
    if (miss) {
      out.free_ends.push_back(q);
    } else if (q.norm() >= self_radius) {
      out.hits.push_back(q);
    }
  }
  return out;
}

}  // namespace rdk::scan
