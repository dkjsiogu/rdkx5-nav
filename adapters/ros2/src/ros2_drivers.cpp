// ROS2 驱动: 把 ROS2 话题包装成 rdk::hal 的四种设备。整个工程里只有 adapters/ros2 依赖 ROS。
// 公司样机上现成的 ROS2 传感器驱动 (雷达 / 相机 / IMU / 底盘) 不用改, 应用层也不用改。
//
// 配置:
//   [lidar]   driver = ros2, topic = /scan
//   [depth]   driver = ros2, topic = /camera/depth/image_raw, info_topic = /camera/depth/camera_info
//   [imu]     driver = ros2, topic = /imu/data_raw
//   [chassis] driver = ros2, odom_topic = /wheel/odom, cmd_topic = /cmd_vel, odometry = true
// 安装位置仍然读配置里的 mount (不读 TF): 深度图按光学系, mount 填相机机身。

#include "ros2_drivers.hpp"

#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "bridge.hpp"
#include "rdk/common/log.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::ros2 {
namespace {

class Topic {
 protected:
  Topic() : bridge_(Bridge::shared()) {}
  hal::Status state(const std::string& topic) const {
    if (!started_) return {hal::Health::Stopped, ""};
    if (hal::steady_now() - last_.load() < 1.0) return {hal::Health::Ok, ""};
    return {hal::Health::Starting, "等待话题 " + topic};
  }
  std::shared_ptr<Bridge> bridge_;
  std::atomic<bool> started_{false};
  std::atomic<double> last_{-1e9};
};

class Lidar : public hal::ILidar, private Topic {
 public:
  explicit Lidar(std::string topic) : topic_(std::move(topic)) {}
  ~Lidar() override { stop(); }
  std::string description() const override { return "ROS2 话题 " + topic_; }
  hal::Status status() const override { return state(topic_); }
  bool start(hal::Sink<LaserScan> sink) override {
    sub_ = bridge_->node->create_subscription<sensor_msgs::msg::LaserScan>(
        topic_, rclcpp::SensorDataQoS(), [this, sink](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
          LaserScan s;
          s.stamp = bridge_->to_local(m->header.stamp) + 0.5 * m->scan_time;
          s.angle_min = m->angle_min;
          s.angle_increment = m->angle_increment;
          s.range_min = m->range_min;
          s.range_max = m->range_max;
          s.ranges = m->ranges;
          for (float& r : s.ranges) {
            if (!std::isfinite(r)) r = r > 0 ? static_cast<float>(s.range_max * 2) : 0.f;  // inf = 超量程
          }
          last_ = hal::steady_now();
          sink(std::move(s));
        });
    started_ = true;
    return true;
  }
  void stop() override {
    sub_.reset();
    started_ = false;
  }

 private:
  std::string topic_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

class Depth : public hal::IDepthCamera, private Topic {
 public:
  Depth(std::string topic, std::string info) : topic_(std::move(topic)), info_topic_(std::move(info)) {}
  ~Depth() override { stop(); }
  std::string description() const override { return "ROS2 话题 " + topic_; }
  hal::Status status() const override { return state(topic_); }
  bool start(hal::Sink<DepthImage> sink) override {
    info_sub_ = bridge_->node->create_subscription<sensor_msgs::msg::CameraInfo>(
        info_topic_, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { info_ = m; });
    sub_ = bridge_->node->create_subscription<sensor_msgs::msg::Image>(
        topic_, rclcpp::SensorDataQoS().keep_last(1), [this, sink](sensor_msgs::msg::Image::ConstSharedPtr m) {
          namespace enc = sensor_msgs::image_encodings;
          const bool mm = m->encoding == enc::TYPE_16UC1 || m->encoding == enc::MONO16;
          const bool metres = m->encoding == enc::TYPE_32FC1;
          const std::size_t pixel = mm ? 2 : 4;
          if (!info_ || (!mm && !metres) || m->step < m->width * pixel ||
              m->data.size() < static_cast<std::size_t>(m->step) * m->height || info_->k[0] <= 0) {
            RCLCPP_WARN_THROTTLE(bridge_->node->get_logger(), *bridge_->node->get_clock(), 2000,
                                 "深度图缺内参或编码不支持: %s", m->encoding.c_str());
            return;
          }
          DepthImage d;
          d.stamp = bridge_->to_local(m->header.stamp);
          const double sx = info_->width ? static_cast<double>(m->width) / info_->width : 1.0;
          const double sy = info_->height ? static_cast<double>(m->height) / info_->height : 1.0;
          d.camera = {static_cast<int>(m->width), static_cast<int>(m->height), info_->k[0] * sx, info_->k[4] * sy,
                      info_->k[2] * sx, info_->k[5] * sy};
          d.depth.resize(static_cast<std::size_t>(m->width) * m->height);
          for (std::size_t v = 0; v < m->height; ++v) {
            const std::uint8_t* row = m->data.data() + v * m->step;
            float* out = d.depth.data() + v * m->width;
            for (std::size_t u = 0; u < m->width; ++u) {
              if (mm) {
                std::uint16_t raw;
                std::memcpy(&raw, row + 2 * u, 2);
                out[u] = raw * 0.001f;
              } else {
                float raw;
                std::memcpy(&raw, row + 4 * u, 4);
                out[u] = std::isfinite(raw) ? raw : 0.f;
              }
            }
          }
          last_ = hal::steady_now();
          sink(std::move(d));
        });
    started_ = true;
    return true;
  }
  void stop() override {
    sub_.reset();
    info_sub_.reset();
    started_ = false;
  }

 private:
  std::string topic_, info_topic_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

class Imu : public hal::IImu, private Topic {
 public:
  explicit Imu(std::string topic) : topic_(std::move(topic)) {}
  ~Imu() override { stop(); }
  std::string description() const override { return "ROS2 话题 " + topic_; }
  hal::Status status() const override { return state(topic_); }
  bool start(hal::Sink<ImuSample> sink) override {
    sub_ = bridge_->node->create_subscription<sensor_msgs::msg::Imu>(
        topic_, rclcpp::SensorDataQoS().keep_last(50), [this, sink](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          ImuSample s;
          s.stamp = bridge_->to_local(m->header.stamp);
          s.gyro = {m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z};
          s.accel = {m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z};
          last_ = hal::steady_now();
          sink(std::move(s));
        });
    started_ = true;
    return true;
  }
  void stop() override {
    sub_.reset();
    started_ = false;
  }

 private:
  std::string topic_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};

class Chassis : public hal::IChassis, private Topic {
 public:
  Chassis(std::string odom, std::string cmd, bool has) : odom_(std::move(odom)), cmd_(std::move(cmd)), has_(has) {
    pub_ = bridge_->node->create_publisher<geometry_msgs::msg::Twist>(cmd_, 10);
  }
  ~Chassis() override { stop(); }
  std::string description() const override { return "ROS2 底盘 " + odom_ + " -> " + cmd_; }
  hal::Status status() const override {
    if (!has_) return {started_ ? hal::Health::Ok : hal::Health::Stopped, ""};
    return state(odom_);
  }
  bool has_odometry() const override { return has_; }
  bool start(hal::Sink<WheelOdometry> sink) override {
    if (has_) {
      sub_ = bridge_->node->create_subscription<nav_msgs::msg::Odometry>(
          odom_, rclcpp::SensorDataQoS().keep_last(20), [this, sink](nav_msgs::msg::Odometry::ConstSharedPtr m) {
            last_ = hal::steady_now();
            sink({bridge_->to_local(m->header.stamp), {m->twist.twist.linear.x, m->twist.twist.angular.z}});
          });
    }
    started_ = true;
    return true;
  }
  void command(const Twist2& t) override {
    geometry_msgs::msg::Twist m;
    m.linear.x = t.v;
    m.angular.z = t.w;
    pub_->publish(m);
  }
  void stop() override {
    if (started_) command({});
    sub_.reset();
    started_ = false;
  }

 private:
  std::string odom_, cmd_;
  bool has_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

}  // namespace

void register_drivers() {
  hal::Registry<hal::ILidar>::instance().add("ros2", [](const Section& s, const Config&) -> std::unique_ptr<hal::ILidar> {
    return std::make_unique<Lidar>(s.str("topic", "/scan"));
  });
  hal::Registry<hal::IDepthCamera>::instance().add(
      "ros2", [](const Section& s, const Config&) -> std::unique_ptr<hal::IDepthCamera> {
        return std::make_unique<Depth>(s.str("topic", "/camera/depth/image_raw"),
                                       s.str("info_topic", "/camera/depth/camera_info"));
      });
  hal::Registry<hal::IImu>::instance().add("ros2", [](const Section& s, const Config&) -> std::unique_ptr<hal::IImu> {
    return std::make_unique<Imu>(s.str("topic", "/imu/data_raw"));
  });
  hal::Registry<hal::IChassis>::instance().add(
      "ros2", [](const Section& s, const Config&) -> std::unique_ptr<hal::IChassis> {
        return std::make_unique<Chassis>(s.str("odom_topic", "/wheel/odom"), s.str("cmd_topic", "/cmd_vel"),
                                         s.flag("odometry", true));
      });
}

}  // namespace rdk::ros2
