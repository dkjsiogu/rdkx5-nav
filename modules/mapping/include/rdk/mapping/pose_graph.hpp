#pragma once

#include <vector>

#include <Eigen/Core>

#include "rdk/common/types.hpp"

namespace rdk::mapping {

struct PoseEdge {
  int from = 0, to = 0;
  Pose2 relative;          ///< from^-1 * to 的测量值
  Eigen::Vector3d sigma;   ///< x, y, theta
  bool robust = false;     ///< 闭环边用 Huber, 错的闭环不会把图拉坏
};

/// SE2 位姿图高斯牛顿, 第 0 个节点固定。返回迭代后的总代价
double optimize_pose_graph(std::vector<Pose2>& poses, const std::vector<PoseEdge>& edges, int iterations = 15);

}  // namespace rdk::mapping
