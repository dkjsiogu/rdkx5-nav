#pragma once

// 局部控制: 跟踪全局路径。换算法 (DWA、MPC……) 实现 ILocalController 即可。

#include <memory>

#include "rdk/planning/planner.hpp"

namespace rdk::control {

struct ControlOutput {
  Twist2 command;
  bool blocked = false;  ///< 前方按当前走法会碰, 需要重规划
};

class ILocalController {
 public:
  virtual ~ILocalController() = default;
  virtual void reset() = 0;
  virtual ControlOutput follow(const Pose2& pose, const planning::Path& path, const planning::Costmap& map,
                               double dt) = 0;
};

struct PursuitConfig {
  double v_max = 0.30;
  double v_min = 0.05;
  double w_max = 1.0;
  double lookahead_min = 0.30;
  double lookahead_max = 0.60;
  double lookahead_time = 1.5;
  double rotate_angle = 0.7;     ///< rad, 偏差大于它先原地转
  double accel_v = 0.6;
  double accel_w = 2.0;
  double horizon = 1.2;          ///< s, 前向碰撞检查时长
  double slow_radius = 0.8;      ///< m, 转弯半径小于它按比例减速
  double approach = 0.5;         ///< m, 离终点这么近开始减速
};
PursuitConfig load_pursuit_config(const Section& section);

std::unique_ptr<ILocalController> make_pure_pursuit(const PursuitConfig& config);

}  // namespace rdk::control
