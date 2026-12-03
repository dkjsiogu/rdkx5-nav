#include "rdk/estimation/odometry_filter.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>

namespace rdk::estimation {

FilterConfig load_filter_config(const Section& s) {
  FilterConfig c;
  c.wheel_sigma_v = s.num("wheel_sigma_v", c.wheel_sigma_v);
  c.wheel_sigma_w = s.num("wheel_sigma_w", c.wheel_sigma_w);
  c.laser_sigma_v = s.num("laser_sigma_v", c.laser_sigma_v);
  c.laser_sigma_w = s.num("laser_sigma_w", c.laser_sigma_w);
  c.gyro_sigma = s.num("gyro_sigma", c.gyro_sigma);
  c.accel_v = s.num("accel_v", c.accel_v);
  c.accel_w = s.num("accel_w", c.accel_w);
  c.still_speed = s.num("still_speed", c.still_speed);
  c.still_gyro = s.num("still_gyro", c.still_gyro);
  c.bias_time = s.num("bias_time", c.bias_time);
  c.history = s.num("history", c.history);
  return c;
}

OdometryFilter::OdometryFilter(const FilterConfig& config, const Mount& imu_mount)
    : config_(config), imu_rotation_(imu_mount.transform().linear()) {
  x_.setZero();
  p_.setZero();
  p_(3, 3) = p_(4, 4) = 0.1;
}

void OdometryFilter::predict_to(double stamp) {
  if (!initialized_) {
    initialized_ = true;
    stamp_ = stamp;
    remember();
    return;
  }
  const double dt = stamp - stamp_;
  if (dt <= 0) return;
  // 长时间没数据时分步, 避免线性化误差
  const int steps = std::max(1, static_cast<int>(std::ceil(std::min(dt, 1.0) / 0.02)));
  const double h = std::min(dt, 1.0) / steps;
  for (int i = 0; i < steps; ++i) {
    const double th = x_(2), v = x_(3), w = x_(4);
    const double mid = th + 0.5 * w * h;
    x_(0) += v * std::cos(mid) * h;
    x_(1) += v * std::sin(mid) * h;
    x_(2) = wrap_angle(th + w * h);
    Eigen::Matrix<double, 5, 5> f = Eigen::Matrix<double, 5, 5>::Identity();
    f(0, 2) = -v * std::sin(mid) * h;
    f(0, 3) = std::cos(mid) * h;
    f(1, 2) = v * std::cos(mid) * h;
    f(1, 3) = std::sin(mid) * h;
    f(2, 4) = h;
    p_ = f * p_ * f.transpose();
    p_(0, 0) += 1e-6 * h;
    p_(1, 1) += 1e-6 * h;
    p_(2, 2) += 1e-6 * h;
    p_(3, 3) += std::pow(config_.accel_v, 2) * h;
    p_(4, 4) += std::pow(config_.accel_w, 2) * h;
  }
  stamp_ = stamp;
  remember();
}

void OdometryFilter::update_velocity(double v, double w, double sigma_v, double sigma_w) {
  Eigen::Matrix<double, 2, 5> hm = Eigen::Matrix<double, 2, 5>::Zero();
  hm(0, 3) = 1;
  hm(1, 4) = 1;
  Eigen::Matrix2d r = Eigen::Matrix2d::Zero();
  r(0, 0) = sigma_v * sigma_v;
  r(1, 1) = sigma_w * sigma_w;
  const Eigen::Vector2d residual(v - x_(3), w - x_(4));
  const Eigen::Matrix2d s = hm * p_ * hm.transpose() + r;
  const Eigen::Matrix<double, 5, 2> k = p_ * hm.transpose() * s.inverse();
  x_ += k * residual;
  p_ = (Eigen::Matrix<double, 5, 5>::Identity() - k * hm) * p_;
  x_(2) = wrap_angle(x_(2));
}

void OdometryFilter::update_yaw_rate(double w, double sigma) {
  Eigen::Matrix<double, 1, 5> hm = Eigen::Matrix<double, 1, 5>::Zero();
  hm(4) = 1;
  const double s = p_(4, 4) + sigma * sigma;
  const Eigen::Matrix<double, 5, 1> k = p_.col(4) / s;
  x_ += k * (w - x_(4));
  p_ = (Eigen::Matrix<double, 5, 5>::Identity() - k * hm) * p_;
  x_(2) = wrap_angle(x_(2));
}

void OdometryFilter::add_wheel(const WheelOdometry& m) {
  predict_to(m.stamp);
  update_velocity(m.twist.v, m.twist.w, config_.wheel_sigma_v, config_.wheel_sigma_w);
  have_speed_ = true;
  if (std::abs(m.twist.v) < config_.still_speed && std::abs(m.twist.w) < config_.still_speed) {
    speed_still_until_ = m.stamp + 0.5;
  } else {
    speed_still_until_ = -1;
  }
  remember();
}

void OdometryFilter::add_laser_velocity(double stamp, const Twist2& velocity) {
  predict_to(stamp);
  update_velocity(velocity.v, velocity.w, config_.laser_sigma_v, config_.laser_sigma_w);
  have_speed_ = true;
  // 激光里程计噪声比编码器大, 门限放宽
  if (std::abs(velocity.v) < 4 * config_.still_speed && std::abs(velocity.w) < 4 * config_.still_speed) {
    speed_still_until_ = stamp + 0.5;
  } else {
    speed_still_until_ = -1;
  }
  remember();
}

void OdometryFilter::add_imu(const ImuSample& m) {
  predict_to(m.stamp);
  const double w = (imu_rotation_ * m.gyro).z();
  const double dt = last_imu_ >= 0 ? std::clamp(m.stamp - last_imu_, 0.0, 0.1) : 0.0;
  last_imu_ = m.stamp;
  // 有速度来源且它说停着, 角速度也接近当前零偏时才学习: 手推车身不会污染零偏
  const bool still = have_speed_ && m.stamp < speed_still_until_ && std::abs(w - bias_) < config_.still_gyro;
  if (still && dt > 0) {
    bias_time_ += dt;
    const double alpha = std::min(1.0, dt / std::min(config_.bias_time, std::max(dt, bias_time_)));
    bias_ += alpha * (w - bias_);
  }
  update_yaw_rate(w - bias_, config_.gyro_sigma);
  remember();
}

void OdometryFilter::remember() {
  if (!history_.empty() && history_.back().stamp >= stamp_) {
    history_.back().pose = pose();  // 同一时刻的观测更新
  } else {
    history_.push_back({stamp_, pose()});
  }
  while (!history_.empty() && history_.front().stamp < stamp_ - config_.history) history_.pop_front();
}

std::optional<Pose2> OdometryFilter::pose_at(double stamp) const {
  if (!initialized_ || history_.empty()) return std::nullopt;
  if (stamp >= stamp_) {
    const double dt = stamp - stamp_;
    if (dt > 0.2) return std::nullopt;
    const Twist2 t = twist();
    return pose() * Pose2{t.v * dt, 0, t.w * dt};
  }
  if (stamp < history_.front().stamp - 0.05) return std::nullopt;
  const auto upper = std::lower_bound(history_.begin(), history_.end(), stamp,
                                      [](const Entry& e, double s) { return e.stamp < s; });
  if (upper == history_.begin()) return upper->pose;
  if (upper == history_.end()) return pose();
  const auto lower = upper - 1;
  const double span = upper->stamp - lower->stamp;
  const double a = span > 1e-9 ? (stamp - lower->stamp) / span : 0;
  return Pose2{lower->pose.x + a * (upper->pose.x - lower->pose.x), lower->pose.y + a * (upper->pose.y - lower->pose.y),
               wrap_angle(lower->pose.theta + a * wrap_angle(upper->pose.theta - lower->pose.theta))};
}

}  // namespace rdk::estimation
