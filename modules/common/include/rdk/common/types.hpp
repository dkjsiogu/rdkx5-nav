#pragma once

// 全工程共用的数据类型。只有数据, 没有硬件和中间件概念。
// 坐标约定: x 向前, y 向左, z 向上; 角度弧度, 逆时针为正。
//   base  = 机器人中心在地面上的投影 (z = 0 就是地面)
//   odom  = 里程计系, 连续不跳, 会慢慢漂
//   map   = 地图系, 由建图/定位修正
// 时间: 秒, 同一个单调时钟 (实机是 steady_clock, 仿真是仿真时间)。

#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Geometry>

namespace rdk {

inline double wrap_angle(double a) { return std::remainder(a, 2 * M_PI); }
inline double deg2rad(double d) { return d * M_PI / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / M_PI; }

/// 平面位姿 / 刚体变换
struct Pose2 {
  double x = 0, y = 0, theta = 0;

  /// 先做 o 再做 this (和矩阵乘法一致): map_from_base = map_from_odom * odom_from_base
  Pose2 operator*(const Pose2& o) const {
    const double c = std::cos(theta), s = std::sin(theta);
    return {x + c * o.x - s * o.y, y + s * o.x + c * o.y, wrap_angle(theta + o.theta)};
  }
  Eigen::Vector2d operator*(const Eigen::Vector2d& p) const {
    const double c = std::cos(theta), s = std::sin(theta);
    return {x + c * p.x() - s * p.y(), y + s * p.x() + c * p.y()};
  }
  Pose2 inverse() const {
    const double c = std::cos(theta), s = std::sin(theta);
    return {-c * x - s * y, s * x - c * y, wrap_angle(-theta)};
  }
  double distance(const Pose2& o) const { return std::hypot(x - o.x, y - o.y); }
  Eigen::Isometry3d to3d() const {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.linear() = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    t.translation() = Eigen::Vector3d(x, y, 0);
    return t;
  }
};

/// 差速底盘的速度: v 前向 (m/s), w 偏航角速度 (rad/s)
struct Twist2 {
  double v = 0, w = 0;
  bool finite() const { return std::isfinite(v) && std::isfinite(w); }
};

/// 传感器在车上的安装位姿 (相对 base)。顺序: 先偏航, 再俯仰 (正 = 低头), 再横滚。
struct Mount {
  double x = 0, y = 0, z = 0;
  double roll = 0, pitch = 0, yaw = 0;
  Eigen::Isometry3d transform() const {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
    t.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                  Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                     .toRotationMatrix();
    t.translation() = Eigen::Vector3d(x, y, z);
    return t;
  }
};

/// base_from_光学系。link 是相机机身 (x 向前), 光学系是 x 右、y 下、z 前
inline Eigen::Isometry3d optical_from_mount(const Mount& link) {
  Eigen::Matrix3d r;
  r.col(0) = Eigen::Vector3d(0, -1, 0);
  r.col(1) = Eigen::Vector3d(0, 0, -1);
  r.col(2) = Eigen::Vector3d(1, 0, 0);
  Eigen::Isometry3d t = link.transform();
  t.linear() = t.linear() * r;
  return t;
}

struct LaserScan {
  double stamp = 0;
  double angle_min = 0;        ///< rad, 第一束
  double angle_increment = 0;  ///< rad
  double range_min = 0, range_max = 0;
  std::vector<float> ranges;   ///< m; <= 0 或超出范围 = 没打到
};

/// 针孔内参 (无畸变)
struct CameraModel {
  int width = 0;
  int height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  bool valid() const {
    return width > 0 && height > 0 && fx > 0 && fy > 0 &&
           std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) && std::isfinite(cy);
  }
};

/// 深度图, 单位米, 按行存放; <= 0 = 测不到
struct DepthImage {
  double stamp = 0;
  CameraModel camera;
  std::vector<float> depth;
  float at(int u, int v) const { return depth[static_cast<std::size_t>(v) * camera.width + u]; }
};

struct ImuSample {
  double stamp = 0;
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();   ///< rad/s, IMU 自身坐标系
  Eigen::Vector3d accel = Eigen::Vector3d::Zero();  ///< m/s^2, 含重力
};

/// 底盘编码器给的速度 (没有编码器的底盘就不发)
struct WheelOdometry {
  double stamp = 0;
  Twist2 twist;
};

}  // namespace rdk
