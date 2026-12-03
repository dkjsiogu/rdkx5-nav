// 九轴/六轴 IMU 进 EKF 之前的整理:
//   * 车静止时 (里程计速度为零且角速度很稳) 估计陀螺零偏, 之后减掉。robot_localization 不估零偏
//   * 驱动没填协方差时填一个
//   * 磁力计给的航向在室内 (电机、钢筋) 不可信, 这里把 orientation 标成无效, EKF 只用角速度
//
// 订阅 ~imu_topic (sensor_msgs/Imu), ~odom_topic (nav_msgs/Odometry, 可以没有)
// 发布 ~output_topic

#include <cmath>
#include <optional>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

class ImuConditioner : public rclcpp::Node {
 public:
  ImuConditioner() : Node("imu_conditioner") {
    still_speed_ = declare_parameter<double>("still_speed", 0.005);
    still_gyro_ = declare_parameter<double>("still_gyro", 0.05);
    bias_time_ = declare_parameter<double>("bias_time_constant", 5.0);
    gyro_variance_ = declare_parameter<double>("gyro_variance", 0.0004);
    accel_variance_ = declare_parameter<double>("accel_variance", 0.04);
    keep_orientation_ = declare_parameter<bool>("keep_orientation", false);
    require_odom_ = declare_parameter<bool>("require_odom_for_bias", true);
    const auto in = declare_parameter<std::string>("imu_topic", "/imu/data_raw");
    const auto out = declare_parameter<std::string>("output_topic", "/imu/data");
    const auto odom = declare_parameter<std::string>("odom_topic", "/wheel/odom");
    pub_ = create_publisher<sensor_msgs::msg::Imu>(out, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::Imu>(
        in, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_imu(*m); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom, 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto& t = m->twist.twist;
          odom_still_ = std::hypot(t.linear.x, t.linear.y) < still_speed_ && std::abs(t.angular.z) < still_speed_;
          odom_stamp_ = now();
        });
  }

 private:
  void on_imu(const sensor_msgs::msg::Imu& in) {
    auto out = in;
    const double w[3] = {in.angular_velocity.x, in.angular_velocity.y, in.angular_velocity.z};
    const double t = rclcpp::Time(in.header.stamp).seconds();
    const double dt = last_ ? std::min(0.1, std::max(0.0, t - *last_)) : 0.0;
    last_ = t;
    bool still = true;
    if (require_odom_) still = odom_stamp_ && (now() - *odom_stamp_).seconds() < 0.5 && odom_still_;
    // 里程计说停着、角速度也接近当前零偏时才学习, 手推车身不会污染零偏
    for (int i = 0; i < 3; ++i) still = still && std::abs(w[i] - bias_[i]) < still_gyro_;
    if (still && dt > 0) {
      samples_time_ += dt;
      // 刚开始用滑动平均快速收敛, 之后用时间常数
      const double alpha = std::min(1.0, dt / std::min(bias_time_, std::max(dt, samples_time_)));
      for (int i = 0; i < 3; ++i) bias_[i] += alpha * (w[i] - bias_[i]);
    }
    out.angular_velocity.x -= bias_[0];
    out.angular_velocity.y -= bias_[1];
    out.angular_velocity.z -= bias_[2];
    if (out.angular_velocity_covariance[0] <= 0) {
      out.angular_velocity_covariance = {gyro_variance_, 0, 0, 0, gyro_variance_, 0, 0, 0, gyro_variance_};
    }
    if (out.linear_acceleration_covariance[0] <= 0) {
      out.linear_acceleration_covariance = {accel_variance_, 0, 0, 0, accel_variance_, 0, 0, 0, accel_variance_};
    }
    if (!keep_orientation_) out.orientation_covariance[0] = -1;
    pub_->publish(out);
    RCLCPP_INFO_ONCE(get_logger(), "IMU 转发开始 (frame_id: %s)", in.header.frame_id.c_str());
    if (samples_time_ > bias_time_) {
      RCLCPP_INFO_ONCE(get_logger(), "陀螺零偏: [%.5f, %.5f, %.5f] rad/s", bias_[0], bias_[1], bias_[2]);
    }
  }

  double still_speed_, still_gyro_, bias_time_, gyro_variance_, accel_variance_;
  bool keep_orientation_ = false, require_odom_ = true;
  double bias_[3] = {0, 0, 0};
  double samples_time_ = 0;
  bool odom_still_ = false;
  std::optional<double> last_;
  std::optional<rclcpp::Time> odom_stamp_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuConditioner>());
  rclcpp::shutdown();
  return 0;
}
