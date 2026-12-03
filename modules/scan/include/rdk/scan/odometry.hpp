#pragma once

// 激光里程计: 底盘没有编码器时的速度来源。当前帧对 "参考帧" 匹配, 走远了换参考帧。

#include <optional>

#include "rdk/scan/matcher.hpp"
#include "rdk/scan/points.hpp"

namespace rdk::scan {

class ScanOdometry {
 public:
  /// heading_change: 从上一帧到这一帧陀螺积分出的转角 (有 IMU 时给, 帮助搜索)
  /// 返回这一段的平均速度; 第一帧或匹配不可信时返回空
  std::optional<Twist2> update(const ScanPoints& scan, double heading_change = 0);

 private:
  LikelihoodField reference_;
  Pose2 relative_;       ///< 当前帧相对参考帧
  Twist2 velocity_;
  double last_stamp_ = -1;
};

}  // namespace rdk::scan
