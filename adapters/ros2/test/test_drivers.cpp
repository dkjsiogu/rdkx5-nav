#include <atomic>
#include <chrono>
#include <future>
#include <limits>
#include <thread>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "bridge.hpp"
#include "rdk/hal/registry.hpp"
#include "ros2_drivers.hpp"
#include "testing.hpp"

namespace {

using namespace std::chrono_literals;
using rdk::ros2::Bridge;

template <typename Predicate>
bool wait_until(Predicate ready, std::chrono::milliseconds timeout = 2s) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!ready()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

TEST(Ros2Drivers, InvalidImuAndWheelSamplesDoNotKeepTheDriversHealthy) {
  auto bridge = Bridge::shared();
  auto imu_pub = bridge->node->create_publisher<sensor_msgs::msg::Imu>("/test/imu", rclcpp::SensorDataQoS());
  auto wheel_pub = bridge->node->create_publisher<nav_msgs::msg::Odometry>("/test/wheel", rclcpp::SensorDataQoS());
  const auto config = rdk::Config::parse(
      "[imu]\ndriver=ros2\ntopic=/test/imu\n[chassis]\ndriver=ros2\nodom_topic=/test/wheel\n");
  std::atomic<int> imus{0}, wheels{0};
  auto devices = rdk::hal::create_devices(config);
  ASSERT_TRUE(devices.imu->start([&](rdk::ImuSample&&) { ++imus; }));
  ASSERT_TRUE(devices.chassis->start([&](rdk::WheelOdometry&&) { ++wheels; }));
  ASSERT_TRUE(wait_until([&] { return imu_pub->get_subscription_count() && wheel_pub->get_subscription_count(); }));

  sensor_msgs::msg::Imu imu;
  nav_msgs::msg::Odometry wheel;
  auto send = [&] {
    imu.header.stamp = wheel.header.stamp = bridge->node->now();
    imu_pub->publish(imu);
    wheel_pub->publish(wheel);
  };
  send();
  ASSERT_TRUE(wait_until([&] { return imus == 1 && wheels == 1; }));
  EXPECT_TRUE(devices.imu->status().health == rdk::hal::Health::Ok);
  EXPECT_TRUE(devices.chassis->status().health == rdk::hal::Health::Ok);
  const auto nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
  const auto until = std::chrono::steady_clock::now() + 1200ms;
  while (std::chrono::steady_clock::now() < until) {
    imu.angular_velocity.x = nan;
    wheel.twist.twist.linear.x = inf;
    send();
    imu.angular_velocity.x = wheel.twist.twist.linear.x = 0;
    imu.linear_acceleration.y = inf;
    wheel.twist.twist.angular.z = nan;
    send();
    imu.linear_acceleration.y = wheel.twist.twist.angular.z = 0;
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(imus.load(), 1);
  EXPECT_EQ(wheels.load(), 1);
  EXPECT_TRUE(devices.imu->status().health == rdk::hal::Health::Starting);
  EXPECT_TRUE(devices.chassis->status().health == rdk::hal::Health::Starting);
  send();
  EXPECT_TRUE(wait_until([&] { return imus == 2 && wheels == 2; }));
}

TEST(Ros2Drivers, DestructionWaitsForInFlightCallbackAndDropsQueuedSamples) {
  auto bridge = Bridge::shared();
  auto pub = bridge->node->create_publisher<sensor_msgs::msg::Imu>("/test/stop", rclcpp::SensorDataQoS());
  const auto config = rdk::Config::parse("[imu]\ndriver=ros2\ntopic=/test/stop\n");
  std::atomic<int> calls{0};
  std::promise<void> entered, release, stopping;
  auto finish = release.get_future();
  auto devices = rdk::hal::create_devices(config);
  ASSERT_TRUE(devices.imu->start([&](rdk::ImuSample&&) {
    if (++calls == 1) {
      entered.set_value();
      finish.wait();
    }
  }));
  ASSERT_TRUE(wait_until([&] { return pub->get_subscription_count() > 0; }));
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = bridge->node->now();
  pub->publish(imu);
  const auto arrived = entered.get_future().wait_for(2s);
  pub->publish(imu);
  auto stop = std::async(std::launch::async, [&] {
    stopping.set_value();
    devices.imu.reset();
  });
  stopping.get_future().wait();
  EXPECT_TRUE(arrived == std::future_status::ready);
  EXPECT_TRUE(stop.wait_for(25ms) == std::future_status::timeout);
  release.set_value();
  stop.get();
  EXPECT_TRUE(wait_until([&] { return pub->get_subscription_count() == 0; }));
  EXPECT_EQ(calls.load(), 1);
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rdk::ros2::register_drivers();
  const int result = testing::run_all();
  rclcpp::shutdown();
  return result;
}
