#include "rdk/control/controller.hpp"

#include <algorithm>
#include <cmath>

namespace rdk::control {
namespace {

class PurePursuit : public ILocalController {
 public:
  explicit PurePursuit(const PursuitConfig& config) : config_(config) {}

  void reset() override {
    last_ = {};
    rotating_ = false;
  }

  ControlOutput follow(const Pose2& pose, const planning::Path& path, const planning::Costmap& map,
                       double dt) override {
    ControlOutput out;
    if (!path.ok()) return out;
    // 路径上离车最近的点, 往后找前视点
    std::size_t closest = 0;
    double best = 1e18;
    for (std::size_t i = 0; i < path.points.size(); ++i) {
      const double d = (path.points[i] - Eigen::Vector2d(pose.x, pose.y)).norm();
      if (d < best) {
        best = d;
        closest = i;
      }
    }
    const double lookahead =
        std::clamp(std::abs(last_.v) * config_.lookahead_time, config_.lookahead_min, config_.lookahead_max);
    Eigen::Vector2d target = path.points.back();
    for (std::size_t i = closest; i < path.points.size(); ++i) {
      if ((path.points[i] - Eigen::Vector2d(pose.x, pose.y)).norm() >= lookahead) {
        target = path.points[i];
        break;
      }
    }
    const Eigen::Vector2d local = pose.inverse() * target;
    const double angle = std::atan2(local.y(), local.x());
    const double to_goal = (path.goal - Eigen::Vector2d(pose.x, pose.y)).norm();

    Twist2 want;
    // 原地转带回差, 不在门限上来回跳
    if (std::abs(angle) > config_.rotate_angle) rotating_ = true;
    if (std::abs(angle) < config_.rotate_angle / 3) rotating_ = false;
    if (rotating_) {
      want.w = std::clamp(2.0 * angle, -config_.w_max, config_.w_max);
    } else {
      const double d2 = std::max(local.squaredNorm(), 0.01);
      const double curvature = 2 * local.y() / d2;
      double v = config_.v_max;
      const double radius = std::abs(curvature) > 1e-6 ? 1 / std::abs(curvature) : 1e9;
      v *= std::min(1.0, radius / config_.slow_radius);
      const std::uint8_t c = map.cost(pose.x, pose.y);
      if (c != planning::kUnknown) v *= 1.0 - 0.5 * std::min<double>(c, 252) / 252.0;
      v *= std::min(1.0, to_goal / config_.approach);
      v = std::max(v, config_.v_min);
      want.v = v;
      want.w = std::clamp(v * curvature, -config_.w_max, config_.w_max);
    }
    Twist2 cmd;
    cmd.v = last_.v + std::clamp(want.v - last_.v, -2 * config_.accel_v * dt, config_.accel_v * dt);
    cmd.w = last_.w + std::clamp(want.w - last_.w, -config_.accel_w * dt, config_.accel_w * dt);

    if (cmd.v > 0.01 && will_collide(pose, want, map, std::min(config_.horizon, to_goal / std::max(want.v, 0.05)))) {
      out.blocked = true;
      cmd.v = 0;
    }
    last_ = cmd;
    out.command = cmd;
    return out;
  }

 private:
  bool will_collide(const Pose2& pose, const Twist2& t, const planning::Costmap& map, double horizon) const {
    const std::uint8_t here = map.cost(pose.x, pose.y);
    const bool inside = here == planning::kInscribed || here == planning::kLethal;
    Pose2 p = pose;
    for (double time = 0; time < horizon; time += 0.1) {
      p = p * Pose2{t.v * 0.1, 0, t.w * 0.1};
      const std::uint8_t c = map.cost(p.x, p.y);
      if (c == planning::kLethal) return true;
      // 已经在膨胀区里时只允许往外走
      if (c == planning::kInscribed && !inside) return true;
    }
    return false;
  }

  PursuitConfig config_;
  Twist2 last_;
  bool rotating_ = false;
};

}  // namespace

PursuitConfig load_pursuit_config(const Section& s) {
  PursuitConfig c;
  c.v_max = s.num("v_max", c.v_max);
  c.v_min = s.num("v_min", c.v_min);
  c.w_max = s.num("w_max", c.w_max);
  c.lookahead_min = s.num("lookahead_min", c.lookahead_min);
  c.lookahead_max = s.num("lookahead_max", c.lookahead_max);
  c.lookahead_time = s.num("lookahead_time", c.lookahead_time);
  c.rotate_angle = s.num("rotate_angle", c.rotate_angle);
  c.accel_v = s.num("accel_v", c.accel_v);
  c.accel_w = s.num("accel_w", c.accel_w);
  c.horizon = s.num("horizon", c.horizon);
  c.slow_radius = s.num("slow_radius", c.slow_radius);
  c.approach = s.num("approach", c.approach);
  return c;
}

std::unique_ptr<ILocalController> make_pure_pursuit(const PursuitConfig& config) {
  return std::make_unique<PurePursuit>(config);
}

}  // namespace rdk::control
