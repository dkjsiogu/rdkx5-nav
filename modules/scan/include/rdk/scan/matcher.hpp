#pragma once

// 扫描匹配: 把一帧点云对到一张 "似然场" 上。
// 先在里程计预测周围做粗到细的穷举搜索 (不怕初值差一点), 再用高斯牛顿在插值场上求亚格精度
// (同时带里程计先验, 长走廊这类退化方向就不会乱跑)。

#include <vector>

#include <Eigen/Core>

#include "rdk/common/grid.hpp"
#include "rdk/common/types.hpp"

namespace rdk::scan {

/// 每格的值 = exp(-d^2 / 2 sigma^2), d 是到最近占据点的距离
class LikelihoodField {
 public:
  LikelihoodField() = default;
  /// 由地图系里的一堆点建场
  static LikelihoodField from_points(const std::vector<Eigen::Vector2d>& points, double resolution, double sigma);

  bool empty() const { return value_.empty(); }
  double sigma() const { return sigma_; }
  /// 双线性插值; 场外为 0
  double value(double x, double y, Eigen::Vector2d* gradient = nullptr) const;

 private:
  Grid<float> value_;
  double sigma_ = 0.1;
};

struct MatchResult {
  Pose2 pose;
  double score = 0;    ///< 点的平均似然 0..1
  double inlier = 0;   ///< 离占据点 2 sigma 以内的点的比例
  double degeneracy = 0;  ///< 平移方向信息量的 最小/最大 特征值; 接近 0 = 沿某个方向分不出来 (长直墙)
  bool valid() const { return score > 0; }
};

struct MatchOptions {
  double window_xy = 0.15;     ///< m, 搜索半宽
  double window_theta = 0.10;  ///< rad
  Eigen::Vector3d prior_sigma{0.10, 0.10, 0.05};  ///< 里程计预测的可信度
  int max_points = 180;
};

MatchResult match_scan(const LikelihoodField& field, const std::vector<Eigen::Vector2f>& points, const Pose2& guess,
                       const MatchOptions& options);

}  // namespace rdk::scan
