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
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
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
#include "rdk/common/callback_gate.hpp"
#include "rdk/common/log.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::ros2 {
namespace {

/// 一路订阅的状态。没数据时说清楚是哪一种: 没人发 / 类型不对 / 收到了但用不了
class Topic {
 protected:
  Topic(std::string topic, const char* type) : bridge_(Bridge::shared()), topic_(std::move(topic)), type_(type) {}
  hal::Status state() const {
    if (!started_) return {hal::Health::Stopped, ""};
    const double now = hal::steady_now();
    if (now - last_.load() >= 1.0) return {hal::Health::Starting, why_silent(now)};
    const double skew = skew_.load();
    if (skew > -0.1 && skew < 1.0) return {hal::Health::Ok, ""};
    char text[96];
    std::snprintf(text, sizeof(text), "消息时间戳和系统时间差 %.1f s, 已按收到时刻处理", skew);
    return {hal::Health::Ok, text};
  }
  /// 收到一帧可用的数据; 返回换到 rdk 时钟的时间戳
  double accept(const builtin_interfaces::msg::Time& stamp) {
    skew_ = bridge_->age(stamp);
    last_ = hal::steady_now();
    return bridge_->to_local(stamp);
  }
  void reject(const std::string& why) {
    std::lock_guard<std::mutex> lock(mutex_);
    problem_ = why;
    problem_time_ = hal::steady_now();
  }
  std::shared_ptr<CallbackGate> begin_callbacks() {
    callbacks_ = std::make_shared<CallbackGate>();
    last_ = -1e9;
    return callbacks_;
  }
  template <typename Message, typename Callback>
  auto guarded(Callback callback) const {
    return [gate = callbacks_, callback = std::move(callback)](typename Message::ConstSharedPtr message) {
      gate->run([&] { callback(std::move(message)); });
    };
  }
  template <typename Cleanup>
  void end_callbacks(Cleanup cleanup) {
    const auto gate = callbacks_;
    if (!gate) return;
    gate->close([this, cleanup = std::move(cleanup)] {
      cleanup();
      started_ = false;
    });
  }
  std::shared_ptr<Bridge> bridge_;
  std::string topic_;
  std::atomic<bool> started_{false};

 private:
  std::string why_silent(double now) const {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!problem_.empty() && now - problem_time_ < 2.0) return "收到了 " + topic_ + " 但用不了: " + problem_;
    }
    const auto publishers = bridge_->node->get_publishers_info_by_topic(topic_);
    if (publishers.empty()) return "没有节点在发 " + topic_ + " (用 ros2 topic list 看实际话题名)";
    for (const auto& p : publishers) {
      if (p.topic_type() == type_) return topic_ + " 有发布者, 但没有数据过来";
    }
    return topic_ + " 的类型是 " + publishers.front().topic_type() + ", 要 " + type_;
  }
  const char* type_;
  std::shared_ptr<CallbackGate> callbacks_;
  std::atomic<double> last_{-1e9}, skew_{0};
  mutable std::mutex mutex_;
  std::string problem_;
  double problem_time_ = 0;
};

class Lidar : public hal::ILidar, private Topic {
 public:
  explicit Lidar(std::string topic) : Topic(std::move(topic), "sensor_msgs/msg/LaserScan") {}
  ~Lidar() override { stop(); }
  std::string description() const override { return "ROS2 话题 " + topic_; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<LaserScan> sink) override {
    begin_callbacks();
    using Msg = sensor_msgs::msg::LaserScan;
    sub_ = bridge_->node->create_subscription<Msg>(
        topic_, rclcpp::SensorDataQoS(), guarded<Msg>([this, sink = std::move(sink)](Msg::ConstSharedPtr m) {
          LaserScan s;
          s.stamp = accept(m->header.stamp) + 0.5 * m->scan_time;
          s.angle_min = m->angle_min;
          s.angle_increment = m->angle_increment;
          s.range_min = m->range_min;
          s.range_max = m->range_max;
          s.ranges = m->ranges;
          for (float& r : s.ranges) {
            if (!std::isfinite(r)) r = r > 0 ? static_cast<float>(s.range_max * 2) : 0.f;  // inf = 超量程
          }
          sink(std::move(s));
        }));
    started_ = true;
    return true;
  }
  void stop() override {
    end_callbacks([this] { sub_.reset(); });
  }

 private:
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

class Depth : public hal::IDepthCamera, private Topic {
 public:
  Depth(std::string topic, std::string info)
      : Topic(std::move(topic), "sensor_msgs/msg/Image"), info_topic_(std::move(info)) {}
  ~Depth() override { stop(); }
  std::string description() const override { return "ROS2 话题 " + topic_; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<DepthImage> sink) override {
    begin_callbacks();
    using Info = sensor_msgs::msg::CameraInfo;
    using Msg = sensor_msgs::msg::Image;
    info_sub_ = bridge_->node->create_subscription<Info>(
        info_topic_, rclcpp::SensorDataQoS(),
        guarded<Info>([this](Info::ConstSharedPtr m) { info_ = m; }));
    sub_ = bridge_->node->create_subscription<Msg>(
        topic_, rclcpp::SensorDataQoS().keep_last(1),
        guarded<Msg>([this, sink = std::move(sink)](Msg::ConstSharedPtr m) {
          namespace enc = sensor_msgs::image_encodings;
          const bool mm = m->encoding == enc::TYPE_16UC1 || m->encoding == enc::MONO16;
          const bool metres = m->encoding == enc::TYPE_32FC1;
          const std::size_t pixel = mm ? 2 : 4;
          if (!mm && !metres) return reject("编码是 " + m->encoding + ", 深度图要 16UC1 或 32FC1");
          if (!info_) return reject("没收到相机内参 " + info_topic_);
          if (info_->k[0] <= 0) return reject("相机内参是空的 " + info_topic_);
          if (m->step < m->width * pixel || m->data.size() < static_cast<std::size_t>(m->step) * m->height) {
            return reject("数据长度和宽高对不上");
          }
          DepthImage d;
          d.stamp = accept(m->header.stamp);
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
          sink(std::move(d));
        }));
    started_ = true;
    return true;
  }
  void stop() override {
    end_callbacks([this] {
      sub_.reset();
      info_sub_.reset();
      info_.reset();
    });
  }

 private:
  std::string info_topic_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

class Imu : public hal::IImu, private Topic {
 public:
  explicit Imu(std::string topic) : Topic(std::move(topic), "sensor_msgs/msg/Imu") {}
  ~Imu() override { stop(); }
  std::string description() const override { return "ROS2 话题 " + topic_; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<ImuSample> sink) override {
    begin_callbacks();
    using Msg = sensor_msgs::msg::Imu;
    sub_ = bridge_->node->create_subscription<Msg>(
        topic_, rclcpp::SensorDataQoS().keep_last(50),
        guarded<Msg>([this, sink = std::move(sink)](Msg::ConstSharedPtr m) {
          ImuSample s;
          s.gyro = {m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z};
          s.accel = {m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z};
          if (!s.gyro.allFinite() || !s.accel.allFinite()) return;
          s.stamp = accept(m->header.stamp);
          sink(std::move(s));
        }));
    started_ = true;
    return true;
  }
  void stop() override {
    end_callbacks([this] { sub_.reset(); });
  }

 private:
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
};

class Chassis : public hal::IChassis, private Topic {
 public:
  Chassis(std::string odom, std::string cmd, bool has)
      : Topic(std::move(odom), "nav_msgs/msg/Odometry"), cmd_(std::move(cmd)), has_(has) {
    pub_ = bridge_->node->create_publisher<geometry_msgs::msg::Twist>(cmd_, 10);
  }
  ~Chassis() override { stop(); }
  std::string description() const override {
    return "ROS2 底盘: 指令发 " + cmd_ + (has_ ? ", 里程计收 " + topic_ : std::string(", 无里程计"));
  }
  hal::Status status() const override {
    hal::Status s = has_ ? state() : hal::Status{started_ ? hal::Health::Ok : hal::Health::Stopped, ""};
    if (s.health == hal::Health::Ok && s.detail.empty() && pub_->get_subscription_count() == 0) {
      s.detail = "没有节点订阅 " + cmd_ + " (指令发出去没人收)";
    }
    return s;
  }
  bool has_odometry() const override { return has_; }
  bool start(hal::Sink<WheelOdometry> sink) override {
    begin_callbacks()->run([&] {
      if (has_) {
        using Msg = nav_msgs::msg::Odometry;
        sub_ = bridge_->node->create_subscription<Msg>(
            topic_, rclcpp::SensorDataQoS().keep_last(20),
            guarded<Msg>([this, sink = std::move(sink)](Msg::ConstSharedPtr m) {
              const Twist2 twist{m->twist.twist.linear.x, m->twist.twist.angular.z};
              if (!twist.finite()) return;
              sink({accept(m->header.stamp), twist});
            }));
      }
      started_ = true;
    });
    return true;
  }
  void command(const Twist2& t) override {
    commanded_ = true;
    geometry_msgs::msg::Twist m;
    m.linear.x = t.v;
    m.angular.z = t.w;
    pub_->publish(m);
  }
  void stop() override {
    end_callbacks([this] {
      if (started_ && commanded_) command({});  // 只听不发的时候别往公用的指令话题里插话
      sub_.reset();
      commanded_ = false;
    });
  }

 private:
  std::string cmd_;
  bool has_;
  std::atomic<bool> commanded_{false};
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
