#pragma once

#include <vector>

#include <Eigen/Core>

#include "rdk/perception/detector_config.hpp"

namespace rdk::perception {

/// base 坐标系里的地面: z = a * x + b * y + c。URDF 外参准确时 a = b = c = 0。
struct GroundPlane {
  double a = 0, b = 0, c = 0;
  bool fitted = false;    ///< 用这一帧的点修正过
  bool mismatch = false;  ///< 地面看得清, 但和 URDF 外参差得超过允许范围 (相机被碰歪 / URDF 没填对)
  int inliers = 0;
  double rms = 0;       ///< m, 内点残差
  double tilt = 0;      ///< rad, 拟合平面和 URDF 水平面的夹角
  double offset = 0;    ///< m, 原点处高度差
  double height(double x, double y) const { return a * x + b * y + c; }
};

/// 候选点 (base 系) 和它们各自的先验高度门限
struct GroundSample {
  Eigen::Vector3f p;
  float gate;  ///< m, |z| 在这个范围里才可能是地面
};

/// 以 URDF 外参给的水平地面为起点做稳健最小二乘 (Tukey 权重迭代)。
/// 拟合失败 (地面看得太少) 返回先验; 拟合出来的平面超出允许范围时返回先验并置 mismatch。
GroundPlane fit_ground(const std::vector<GroundSample>& samples, const DetectorConfig& config);

}  // namespace rdk::perception
