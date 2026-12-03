// 和 apps/check 是同一个工具, 多登记了 driver = ros2。
//   ros2 run rdk_ros2_bridge rdk_check_ros2 -c <配置.ini> [设备...]
//   ros2 run rdk_ros2_bridge rdk_check_ros2 lidar=ros2 lidar.topic=/scan

#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "app.hpp"
#include "rdk/drivers/register_all.hpp"
#include "ros2_drivers.hpp"

int main(int argc, char** argv) {
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  std::vector<char*> plain;
  for (const auto& a : args) plain.push_back(const_cast<char*>(a.c_str()));
  rdk::drivers::register_all();
  rdk::ros2::register_drivers();
  const int code = rdk::app::run_check(static_cast<int>(plain.size()), plain.data());
  rclcpp::shutdown();
  return code;
}
