#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "rdk/planning/costmap.hpp"

namespace rdk::planning {

struct Path {
  std::vector<Eigen::Vector2d> points;  ///< 地图系, 间距约一格
  Eigen::Vector2d goal{0, 0};           ///< 实际规划到的终点 (目标被占时是附近可达点)
  std::string error;                    ///< 空 = 成功
  bool ok() const { return !points.empty(); }
};

/// 全局规划接口: 换算法 (Hybrid A*、状态格……) 实现它即可
class IGlobalPlanner {
 public:
  virtual ~IGlobalPlanner() = default;
  virtual Path plan(const Costmap& map, const Pose2& start, const Eigen::Vector2d& goal) const = 0;
};

struct PlannerConfig {
  double goal_tolerance = 0.30;  ///< 目标本身不可达时最多挪这么远
  double cost_weight = 3.0;      ///< 靠近障碍的代价权重
  double unknown_factor = 2.0;   ///< 穿未知区域的代价倍数
};
PlannerConfig load_planner_config(const Section& section);

/// 8 邻域 A* + 视线拉直 + 平滑
std::unique_ptr<IGlobalPlanner> make_astar(const PlannerConfig& config);

}  // namespace rdk::planning
