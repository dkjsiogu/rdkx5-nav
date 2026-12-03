#pragma once

#include <vector>

#include <Eigen/Core>

#include "rdk/common/types.hpp"

namespace rdk::scan {

/// 一帧雷达换到 base 系的平面点
struct ScanPoints {
  std::vector<Eigen::Vector2f> hits;       ///< 打到东西的点
  std::vector<Eigen::Vector2f> free_ends;  ///< 超出量程的射线终点 (只用来清空地)
  Eigen::Vector2f origin = Eigen::Vector2f::Zero();  ///< 雷达在 base 系的位置
  double stamp = 0;
};

/// max_range: 超过它的读数当 "没打到"。self_radius: 离 base 原点更近的点当车身丢掉
ScanPoints scan_to_points(const LaserScan& scan, const Mount& mount, double max_range, double self_radius = 0.0);

}  // namespace rdk::scan
