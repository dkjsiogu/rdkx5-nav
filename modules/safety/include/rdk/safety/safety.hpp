#pragma once

// 速度链最后一道: 先按车的限速封顶, 再只看车身坐标系里的原始障碍点, 按预计碰撞时间减速/停车。
// 和导航模块互相独立: 换哪种导航都在; 它规划错了、地图错位了, 这里仍然拦得住。

#include <string>
#include <vector>

#include <Eigen/Core>

#include "rdk/common/config.hpp"
#include "rdk/common/types.hpp"

namespace rdk::safety {

struct SafetyConfig {
  double v_max = 1.0;      ///< m/s, 不管导航模块给多少都不超过
  double w_max = 2.0;      ///< rad/s
  double robot_radius = 0.18;
  double margin = 0.01;
  double horizon = 1.0;    ///< s, 往前看这么久
  double stop_time = 0.4;  ///< s, 预计碰撞时间小于它直接停
};
SafetyConfig load_safety_config(const Section& section);

struct SafetyResult {
  Twist2 command;
  double time_to_collision = -1;  ///< < 0 = 视野内不会碰
  bool invalid_command = false;
};

SafetyResult limit_velocity(const SafetyConfig& config, const Twist2& wanted,
                            const std::vector<Eigen::Vector2f>& obstacles_in_base);

}  // namespace rdk::safety
