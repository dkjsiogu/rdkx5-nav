#pragma once

// 进程里唯一的 ROS 节点, 自己的线程里 spin。ros2 驱动和 nav2 导航模块共用。
// 框架内部一律用 rdk 的单调时钟; 和 ROS 时间的换算只在这里做。

#include <memory>
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "rdk/hal/clock.hpp"

namespace rdk::ros2 {

class Bridge {
 public:
  Bridge() : node(std::make_shared<rclcpp::Node>("rdk_bridge")) {
    executor_.add_node(node);
    thread_ = std::thread([this] { executor_.spin(); });
  }
  ~Bridge() {
    executor_.cancel();
    if (thread_.joinable()) thread_.join();
  }
  static std::shared_ptr<Bridge> shared() {
    static std::mutex mutex;
    static std::weak_ptr<Bridge> existing;
    std::lock_guard<std::mutex> lock(mutex);
    auto b = existing.lock();
    if (!b) existing = b = std::make_shared<Bridge>();
    return b;
  }
  /// 消息时间戳比现在早多少秒
  double age(const builtin_interfaces::msg::Time& stamp) {
    return (node->now() - rclcpp::Time(stamp, node->get_clock()->get_clock_type())).seconds();
  }
  /// ROS 时间戳换到 rdk 时钟: 保留消息的延迟; 时间戳明显不对时按收到时刻算
  double to_local(const builtin_interfaces::msg::Time& stamp) {
    const double a = age(stamp);
    return hal::steady_now() - ((a > 0 && a < 1.0) ? a : 0.0);
  }
  /// rdk 时钟换到 ROS 时间戳
  rclcpp::Time to_ros(double local) {
    return node->now() - rclcpp::Duration::from_seconds(hal::steady_now() - local);
  }

  rclcpp::Node::SharedPtr node;

 private:
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

}  // namespace rdk::ros2
