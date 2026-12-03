#include "rdk/mapping/localizer.hpp"

#include <algorithm>
#include <cmath>

#include "rdk/common/log.hpp"
#include "rdk/mapping/scan_types.hpp"

namespace rdk::mapping {
namespace {

LikelihoodField field_of_map(const OccupancyMap& map, double sigma) {
  const auto& g = map.grid();
  std::vector<Eigen::Vector2d> points;
  for (int j = 0; j < g.height; ++j) {
    for (int i = 0; i < g.width; ++i) {
      if (OccupancyMap::occupied(g.at(i, j))) points.emplace_back(g.center_x(i), g.center_y(j));
    }
  }
  return LikelihoodField::from_points(points, g.resolution, sigma);
}

class MapLocalizer : public ILocalization {
 public:
  MapLocalizer(OccupancyMap map, const LocalizerConfig& config)
      : config_(config), map_(std::move(map)), field_(field_of_map(map_, config.sigma)) {}

  Pose2 update(const ScanPoints& scan, const Pose2& odom) override {
    const Pose2 predicted = correction_ * odom;
    MatchOptions o;
    const bool lost = misses_ >= config_.lost_after;
    o.window_xy = lost ? 1.0 : config_.window_xy;
    o.window_theta = lost ? 0.6 : config_.window_theta;
    o.prior_sigma = lost ? Eigen::Vector3d(1.0, 1.0, 0.5) : Eigen::Vector3d(0.10, 0.10, 0.05);
    const MatchResult m = match_scan(field_, scan.hits, predicted, o);
    score_ = m.inlier;
    // 丢了以后重新找到要更严格
    if (m.valid() && m.inlier >= (lost ? config_.min_inlier + 0.15 : config_.min_inlier)) {
      correction_ = m.pose * odom.inverse();
      if (lost) {
        ++jumps_;
        RDK_INFO("localization", "重新定位成功, 内点 %.0f%%", m.inlier * 100);
      }
      misses_ = 0;
      return m.pose;
    }
    ++misses_;
    return predicted;
  }
  Pose2 map_from_odom() const override { return correction_; }
  const OccupancyMap& map() const override { return map_; }
  std::uint64_t map_version() const override { return 1; }
  PoseStatus status() const override { return {misses_ < config_.lost_after, score_, 0, 0, jumps_}; }
  void reset_pose(const Pose2& map_pose, const Pose2& odom) override {
    correction_ = map_pose * odom.inverse();
    misses_ = 0;
    ++jumps_;
  }

 private:
  LocalizerConfig config_;
  OccupancyMap map_;
  LikelihoodField field_;
  Pose2 correction_;
  int misses_ = 0, jumps_ = 0;
  double score_ = 0;
};

}  // namespace

LocalizerConfig load_localizer_config(const Section& s) {
  LocalizerConfig c;
  c.sigma = s.num("sigma", c.sigma);
  c.window_xy = s.num("window_xy", c.window_xy);
  c.window_theta = s.num("window_theta", c.window_theta);
  c.min_inlier = s.num("min_inlier", c.min_inlier);
  c.lost_after = s.integer("lost_after", c.lost_after);
  return c;
}

std::unique_ptr<ILocalization> make_map_localizer(OccupancyMap map, const LocalizerConfig& config) {
  return std::make_unique<MapLocalizer>(std::move(map), config);
}

}  // namespace rdk::mapping
