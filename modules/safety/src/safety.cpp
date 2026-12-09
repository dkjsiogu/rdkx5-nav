#include "rdk/safety/safety.hpp"

#include <algorithm>
#include <cmath>

namespace rdk::safety {

SafetyConfig load_safety_config(const Section& s) {
  SafetyConfig c;
  c.v_max = s.num("v_max", c.v_max);
  c.w_max = s.num("w_max", c.w_max);
  c.robot_radius = s.num("robot_radius", c.robot_radius);
  c.margin = s.num("margin", c.margin);
  c.horizon = s.num("horizon", c.horizon);
  c.stop_time = s.num("stop_time", c.stop_time);
  return c;
}

SafetyResult limit_velocity(const SafetyConfig& config, const Twist2& wanted,
                            const std::vector<Eigen::Vector2f>& obstacles) {
  if (!wanted.finite()) return {{}, -1, true};
  // 超限时 v 和 w 按同一比例缩, 走的还是同一条弧线
  double cap = 1.0;
  if (std::abs(wanted.v) > config.v_max) cap = config.v_max / std::abs(wanted.v);
  if (std::abs(wanted.w) * cap > config.w_max) cap = config.w_max / std::abs(wanted.w);
  const Twist2 limited{wanted.v * cap, wanted.w * cap};
  SafetyResult out;
  out.command = limited;
  if (std::abs(limited.v) < 1e-3) return out;  // 圆形车原地转不会撞上东西
  const double reach = config.robot_radius + config.margin + std::abs(limited.v) * config.horizon;
  std::vector<Eigen::Vector2d> near;
  for (const auto& p : obstacles) {
    if (p.norm() < reach) near.push_back(p.cast<double>());
  }
  const double radius = config.robot_radius + config.margin;
  constexpr double kStep = 0.05;
  Pose2 pose;
  for (double t = kStep; t <= config.horizon + 1e-9; t += kStep) {
    pose = pose * Pose2{limited.v * kStep, 0, limited.w * kStep};
    for (const auto& p : near) {
      const double d = std::hypot(p.x() - pose.x, p.y() - pose.y);
      // 已经贴着的点只有在越走越近时才算
      if (d < radius && d < p.norm() - 1e-4) {
        out.time_to_collision = t;
        const double scale = t <= config.stop_time ? 0.0 : (t - config.stop_time) / (config.horizon - config.stop_time);
        out.command.v *= scale;
        if (scale <= 0) out.command.v = 0;
        else out.command.w *= scale;  // 减速时保持同一条弧线
        return out;
      }
    }
  }
  return out;
}

}  // namespace rdk::safety
