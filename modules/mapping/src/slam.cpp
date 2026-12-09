#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "rdk/common/log.hpp"
#include "rdk/mapping/localizer.hpp"
#include "rdk/mapping/pose_graph.hpp"
#include "rdk/mapping/scan_types.hpp"

namespace rdk::mapping {
namespace {

struct Keyframe {
  ScanPoints scan;
  double travelled = 0;  ///< 到这一帧为止走过的路程
};

class Slam : public ILocalization {
 public:
  explicit Slam(const SlamConfig& config) : config_(config), map_(config.resolution), rebuilt_(config.resolution) {}

  Pose2 update(const ScanPoints& scan, const Pose2& odom) override {
    continue_rebuild();
    if (poses_.empty()) {
      if (scan.hits.empty()) return correction_ * odom;
      add_keyframe(scan, correction_ * odom, 0);
      return poses_.back();
    }
    const Pose2 predicted = correction_ * odom;
    MatchOptions o;
    o.window_xy = config_.window_xy;
    o.window_theta = config_.window_theta;
    o.prior_sigma = Eigen::Vector3d(0.08, 0.08, 0.04);
    const MatchResult m = match_scan(submap_, scan.hits, predicted, o);
    score_ = m.inlier;
    const bool matched = m.valid() && m.inlier >= config_.min_inlier;
    if (matched) misses_ = 0;
    else if (misses_ < config_.lost_after) ++misses_;
    const Pose2 pose = matched ? m.pose : predicted;
    correction_ = pose * odom.inverse();

    const Pose2& last = poses_.back();
    const double moved = last.distance(pose);
    const bool turned = std::abs(wrap_angle(pose.theta - last.theta)) > config_.keyframe_angle;
    if (matched && (moved > config_.keyframe_distance || turned)) {
      add_keyframe(scan, pose, moved);
      if (close_loop()) correction_ = poses_.back() * odom.inverse();
      return poses_.back();
    }
    return pose;
  }

  Pose2 map_from_odom() const override { return correction_; }
  const OccupancyMap& map() const override { return map_; }
  std::uint64_t map_version() const override { return version_; }
  PoseStatus status() const override {
    return {!poses_.empty() && misses_ < config_.lost_after, score_, static_cast<int>(poses_.size()), loops_, jumps_};
  }
  void reset_pose(const Pose2& map_pose, const Pose2& odom) override {
    correction_ = map_pose * odom.inverse();
    ++jumps_;
  }

 private:
  void add_keyframe(const ScanPoints& scan, const Pose2& pose, double moved) {
    const double travelled = frames_.empty() ? 0 : frames_.back().travelled + moved;
    frames_.push_back({scan, travelled});
    poses_.push_back(pose);
    const int n = static_cast<int>(poses_.size());
    if (n > 1) {
      edges_.push_back({n - 2, n - 1, poses_[n - 2].inverse() * poses_[n - 1], Eigen::Vector3d(0.02, 0.02, 0.01), false});
    }
    map_.integrate(pose, scan);  // 重建中的新图在追到这一帧时自己会补上
    submap_ = field_of(std::max(0, n - config_.submap_keyframes), n);
    ++version_;
  }

  LikelihoodField field_of(int begin, int end) const {
    std::vector<Eigen::Vector2d> points;
    for (int i = begin; i < end; ++i) {
      for (const auto& p : frames_[i].scan.hits) points.push_back(poses_[i] * p.cast<double>());
    }
    return LikelihoodField::from_points(points, config_.resolution, config_.sigma);
  }

  bool close_loop() {
    const int last = static_cast<int>(poses_.size()) - 1;
    if (last < config_.loop_min_gap || last - last_loop_ < 10) return false;
    int candidate = -1;
    double best = 0;
    for (int j = 0; j <= last - config_.loop_min_gap; ++j) {
      const double travelled = frames_[last].travelled - frames_[j].travelled;
      const double radius = std::min(config_.loop_max_radius, config_.loop_radius + config_.loop_drift * travelled);
      const double d = poses_[j].distance(poses_[last]);
      if (d < radius && (candidate < 0 || d < best)) {
        candidate = j;
        best = d;
      }
    }
    if (candidate < 0) return false;
    const LikelihoodField old = field_of(std::max(0, candidate - 8), std::min(last - config_.loop_min_gap / 2, candidate + 9));
    MatchOptions o;
    o.window_xy = config_.loop_window_xy;
    o.window_theta = config_.loop_window_theta;
    o.prior_sigma = Eigen::Vector3d(1.0, 1.0, 0.4);
    const MatchResult m = match_scan(old, frames_[last].scan.hits, poses_[last], o);
    if (!m.valid() || m.inlier < config_.loop_min_inlier || m.degeneracy < config_.loop_min_degeneracy) return false;

    edges_.push_back({candidate, last, poses_[candidate].inverse() * m.pose, Eigen::Vector3d(0.04, 0.04, 0.02), true});
    const Pose2 before = poses_[last];
    optimize_pose_graph(poses_, edges_);
    last_loop_ = last;
    ++loops_;
    ++jumps_;
    RDK_INFO("slam", "闭环: 关键帧 %d <-> %d, 内点 %.0f%%, 当前位姿修正 %.3f m %.1f 度", candidate, last,
             m.inlier * 100, before.distance(poses_[last]), rad2deg(wrap_angle(poses_[last].theta - before.theta)));
    // 整图重建摊到后面的几帧里做 (关键帧多了一次做完会卡住控制周期); 匹配用的子图立刻重建
    rebuilt_.clear();
    rebuild_at_ = 0;
    rebuilding_ = true;
    submap_ = field_of(std::max(0, last + 1 - config_.submap_keyframes), last + 1);
    ++version_;
    return true;
  }

  void continue_rebuild() {
    if (!rebuilding_) return;
    for (int n = 0; n < config_.rebuild_per_update && rebuild_at_ < poses_.size(); ++n, ++rebuild_at_) {
      rebuilt_.integrate(poses_[rebuild_at_], frames_[rebuild_at_].scan);
    }
    if (rebuild_at_ >= poses_.size()) {
      // 两张图各自复用建图时的命中掩码。
      std::swap(map_.mutable_grid(), rebuilt_.mutable_grid());
      rebuilt_.clear();
      rebuilding_ = false;
      ++version_;
    }
  }

  SlamConfig config_;
  OccupancyMap map_, rebuilt_;
  std::size_t rebuild_at_ = 0;
  bool rebuilding_ = false;
  std::vector<Keyframe> frames_;
  std::vector<Pose2> poses_;
  std::vector<PoseEdge> edges_;
  LikelihoodField submap_;
  Pose2 correction_;
  std::uint64_t version_ = 0;
  int misses_ = 0;
  double score_ = 0;
  int loops_ = 0, jumps_ = 0, last_loop_ = -1000;
};

}  // namespace

SlamConfig load_slam_config(const Section& s) {
  SlamConfig c;
  c.resolution = s.num("resolution", c.resolution);
  c.sigma = s.num("sigma", c.sigma);
  c.keyframe_distance = s.num("keyframe_distance", c.keyframe_distance);
  c.keyframe_angle = s.num("keyframe_angle", c.keyframe_angle);
  c.submap_keyframes = s.integer("submap_keyframes", c.submap_keyframes);
  c.window_xy = s.num("window_xy", c.window_xy);
  c.window_theta = s.num("window_theta", c.window_theta);
  c.min_inlier = s.num("min_inlier", c.min_inlier);
  c.lost_after = s.integer("lost_after", c.lost_after);
  c.loop_min_gap = s.integer("loop_min_gap", c.loop_min_gap);
  c.loop_radius = s.num("loop_radius", c.loop_radius);
  c.loop_drift = s.num("loop_drift", c.loop_drift);
  c.loop_max_radius = s.num("loop_max_radius", c.loop_max_radius);
  c.loop_window_xy = s.num("loop_window_xy", c.loop_window_xy);
  c.loop_window_theta = s.num("loop_window_theta", c.loop_window_theta);
  c.loop_min_inlier = s.num("loop_min_inlier", c.loop_min_inlier);
  c.loop_min_degeneracy = s.num("loop_min_degeneracy", c.loop_min_degeneracy);
  c.rebuild_per_update = s.integer("rebuild_per_update", c.rebuild_per_update);
  return c;
}

std::unique_ptr<ILocalization> make_slam(const SlamConfig& config) { return std::make_unique<Slam>(config); }

}  // namespace rdk::mapping
