#pragma once

// 测试用的合成场景: 平地 + 轴对齐长方体, 逐像素求交得到深度, 加结构光那样的噪声和最近测距。

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "rdk_low_obstacle/types.hpp"

namespace synthetic {

struct Box {
  double x0, x1, y0, y1, z0, z1;  ///< 里程计系
};

struct Rig {
  rdk_low_obstacle::CameraModel camera{320, 240, 286.3, 286.2, 159.5, 119.5};
  double height = 0.28;                     ///< m
  double pitch = 20.0 * M_PI / 180.0;       ///< 向下
  double forward = 0.08;                    ///< 相机在 base 前方
  double min_range = 0.6, max_range = 8.0;  ///< 传感器
  double sigma_z0 = 0.001, sigma_z2 = 0.0025;
  /// 光学系 (x 右, y 下, z 前) -> base
  Eigen::Isometry3d base_from_camera(double extra_pitch = 0) const {
    Eigen::Matrix3d r;
    r.col(0) = Eigen::Vector3d(0, -1, 0);
    const double p = pitch + extra_pitch;
    r.col(2) = Eigen::Vector3d(std::cos(p), 0, -std::sin(p));
    r.col(1) = r.col(2).cross(r.col(0));
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.linear() = r;
    t.translation() = Eigen::Vector3d(forward, 0, height);
    return t;
  }
};

inline Eigen::Isometry3d pose(double x, double y, double yaw) {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(x, y, 0);
  t.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return t;
}

/// actual_extra_pitch: 相机实际比 URDF 里多低头这么多 (rad)
inline rdk_low_obstacle::DepthFrame render(const Rig& rig, const Eigen::Isometry3d& odom_from_base,
                                           const std::vector<Box>& boxes, unsigned seed, double actual_extra_pitch = 0,
                                           bool floor_has_depth = true) {
  rdk_low_obstacle::DepthFrame f;
  f.camera = rig.camera;
  f.depth.assign(static_cast<std::size_t>(rig.camera.width) * rig.camera.height, 0.f);
  std::mt19937 rng(seed);
  std::normal_distribution<double> gauss(0, 1);
  const Eigen::Isometry3d w = odom_from_base * rig.base_from_camera(actual_extra_pitch);
  const Eigen::Vector3d o = w.translation();
  for (int v = 0; v < rig.camera.height; ++v) {
    for (int u = 0; u < rig.camera.width; ++u) {
      const Eigen::Vector3d d =
          w.linear() * Eigen::Vector3d((u - rig.camera.cx) / rig.camera.fx, (v - rig.camera.cy) / rig.camera.fy, 1.0);
      double best = std::numeric_limits<double>::infinity();
      if (d.z() < -1e-9 && floor_has_depth) best = -o.z() / d.z();
      for (const auto& b : boxes) {
        const double lo[3] = {b.x0, b.y0, b.z0}, hi[3] = {b.x1, b.y1, b.z1};
        double t0 = 0, t1 = std::numeric_limits<double>::infinity();
        for (int a = 0; a < 3; ++a) {
          const double inv = 1.0 / (std::abs(d[a]) < 1e-12 ? 1e-12 : d[a]);
          double ta = (lo[a] - o[a]) * inv, tb = (hi[a] - o[a]) * inv;
          if (ta > tb) std::swap(ta, tb);
          t0 = std::max(t0, ta);
          t1 = std::min(t1, tb);
        }
        if (t0 <= t1 && t0 > 0) best = std::min(best, t0);
      }
      if (!std::isfinite(best)) continue;
      const double z = best;  // 光线方向的光学 z 分量是 1, 所以参数就是深度
      if (z < rig.min_range || z > rig.max_range) continue;
      const double noisy = z + gauss(rng) * (rig.sigma_z0 + rig.sigma_z2 * z * z);
      f.depth[static_cast<std::size_t>(v) * rig.camera.width + u] = static_cast<float>(noisy);
    }
  }
  return f;
}

}  // namespace synthetic
