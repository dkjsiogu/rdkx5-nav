#pragma once

#include <cmath>
#include <vector>

#include <Eigen/Geometry>

namespace rdk_low_obstacle {

/// 针孔内参 (深度图, 无畸变; Astra 的深度图出厂已经校正)
struct CameraModel {
  int width = 0;
  int height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  bool valid() const { return width > 0 && height > 0 && fx > 0 && fy > 0; }
};

/// 一帧深度图, 单位米, 按行存放; <= 0 或 NaN 表示测不到
struct DepthFrame {
  CameraModel camera;
  std::vector<float> depth;
  float at(int u, int v) const { return depth[static_cast<std::size_t>(v) * camera.width + u]; }
};

/// 误差预算。障碍物门限全部从这里推出来, 不另外手调。
///   深度误差   sigma_z(z) = sigma_z0 + sigma_z2 * z^2     (结构光/双目: 误差按距离平方长大)
///   高度误差   sigma_h^2  = (dh/dz * sigma_z)^2 + sigma_height^2 + (水平距离 * sigma_angle)^2
/// 实机要用 tools/depth_noise_calib.py 在地面上量出 sigma_z0 / sigma_z2 / sigma_angle。
struct NoiseModel {
  double sigma_z0 = 0.001;             ///< m
  double sigma_z2 = 0.003;             ///< m / m^2, Astra 系列标称 1 m 处 +-3 mm
  double sigma_height = 0.003;         ///< m, 相机安装高度 / 车身起伏
  double sigma_angle = 0.005;          ///< rad, 地面平面拟合成功后剩下的俯仰/横滚误差 (~0.3 度)
  double sigma_angle_unfitted = 0.017; ///< rad, 只能用 URDF 里的安装角时 (~1 度)
  double k = 3.0;                      ///< 置信倍数: 超过 k * sigma 才下结论
  double sigma_z(double z) const { return sigma_z0 + sigma_z2 * z * z; }
};

struct Config {
  NoiseModel noise;

  // 传感器
  double min_range = 0.60;  ///< m, 深度相机最近测距 (Astra Pro 0.6 m), 更近的地方是盲区
  double max_range = 3.50;  ///< m, 超过它的深度不用

  // 车
  double passable_height = 0.015;  ///< m, 车能直接压过去的高度, 低于它不算障碍
  double min_target_height = 0.03; ///< m, 承诺能发现的最小障碍高度
  double min_target_width = 0.03;  ///< m, 承诺能发现的最小障碍宽度
  double robot_height = 0.45;      ///< m, 高于它的东西车能从下面过去
  double self_radius = 0.20;       ///< m, base 原点这个半径以内的点当成车身自己
  bool detect_drops = true;        ///< 台阶向下 / 坑
  double drop_height = 0.04;       ///< m, 比地面低超过它算坑

  // 处理
  int sample_columns = 160;          ///< 每行大约取这么多个像素 (640 宽 -> 步长 4, 320 宽 -> 步长 2), 行方向同步长
  double resolution = 0.05;          ///< m, 记忆栅格
  double window_radius = 5.0;        ///< m, 只记机器人周围这么远
  double min_support_fraction = 0.3; ///< 一格里的障碍像素 >= 最小目标应有像素数的这个比例才算看到
  int min_support_cap = 8;           ///< 上面算出来的像素数封顶

  // 记忆 (对数几率)
  double log_hit = 0.9;
  double log_miss = -0.6;
  double log_max = 3.5;
  double occupied_threshold = 1.2;  ///< 默认两帧确认
  double forget_after = 60.0;       ///< s, 这么久没再看到、且离车够远的格子忘掉
  double keep_radius = 1.2;         ///< m, 车周围这个半径以内永远不按时间遗忘 (盲区就在这里面)
  double timing_sigma = 0.02;       ///< s, 图像时间戳和里程计对不齐的量; 转得快时不做清除

  // 地面平面拟合
  bool ground_fit = true;
  double ground_fit_max_range = 2.5;   ///< m
  double ground_max_tilt = 0.052;      ///< rad (3 度), 拟合平面和 URDF 差得更多 = 外参有问题
  double ground_max_offset = 0.025;    ///< m
  int ground_min_inliers = 400;
};

}  // namespace rdk_low_obstacle
