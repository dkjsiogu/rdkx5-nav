#pragma once

// 里程计融合: 扩展卡尔曼滤波, 状态 [x, y, yaw, v, w] (odom 系)。
// 观测: 底盘编码器速度 / 激光里程计速度 / 陀螺 z 轴角速度。陀螺零偏在车静止时估计。
// 同时保存最近几秒的位姿历史, 供别的模块按传感器时间戳查位姿 (代替 ROS 的 TF)。

#include <deque>
#include <optional>

#include <Eigen/Core>

#include "rdk/common/config.hpp"
#include "rdk/common/types.hpp"

namespace rdk::estimation {

struct FilterConfig {
  double wheel_sigma_v = 0.03;  ///< m/s
  double wheel_sigma_w = 0.10;  ///< rad/s
  double laser_sigma_v = 0.05;
  double laser_sigma_w = 0.10;
  double gyro_sigma = 0.01;     ///< rad/s
  double accel_v = 1.0;         ///< 过程噪声: 速度每秒能变多少 (1 sigma)
  double accel_w = 3.0;
  double still_speed = 0.005;   ///< 编码器低于它算停着
  double still_gyro = 0.05;     ///< 角速度偏离当前零偏超过它不算停着
  double bias_time = 5.0;       ///< 零偏滑动平均时间常数 s
  double history = 3.0;         ///< 保存多少秒位姿
};
FilterConfig load_filter_config(const Section& section);

class OdometryFilter {
 public:
  explicit OdometryFilter(const FilterConfig& config = {}, const Mount& imu_mount = {});

  void add_wheel(const WheelOdometry& m);
  void add_laser_velocity(double stamp, const Twist2& velocity);
  void add_imu(const ImuSample& m);
  /// 没有任何观测时也要把时间推进到 stamp
  void predict_to(double stamp);

  bool initialized() const { return initialized_; }
  double stamp() const { return stamp_; }
  Pose2 pose() const { return {x_(0), x_(1), x_(2)}; }
  Twist2 twist() const { return {x_(3), x_(4)}; }
  /// 指定时刻的位姿: 历史里插值; 比最新的晚就按当前速度外推 (最多 0.2 s)。太老返回空
  std::optional<Pose2> pose_at(double stamp) const;
  double gyro_bias() const { return bias_; }
  double bias_samples_seconds() const { return bias_time_; }

 private:
  void update_velocity(double v, double w, double sigma_v, double sigma_w);
  void update_yaw_rate(double w, double sigma);
  void remember();

  FilterConfig config_;
  Eigen::Matrix3d imu_rotation_;
  bool initialized_ = false;
  double stamp_ = 0;
  Eigen::Matrix<double, 5, 1> x_;
  Eigen::Matrix<double, 5, 5> p_;

  double bias_ = 0, bias_time_ = 0, last_imu_ = -1;
  double speed_still_until_ = -1;  ///< 编码器/激光说停着, 有效到这个时刻
  bool have_speed_ = false;

  struct Entry {
    double stamp;
    Pose2 pose;
  };
  std::deque<Entry> history_;
};

}  // namespace rdk::estimation
