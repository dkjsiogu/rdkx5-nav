// 和 apps/robot 是同一个主程序, 只是多登记了 driver = ros2 和 module = nav2。
//   ros2 run rdk_ros2_bridge rdk_robot_ros2 -c <配置.ini> [...]

#include <rclcpp/rclcpp.hpp>

#include "app.hpp"
#include "rdk/drivers/register_all.hpp"
#include "rdk/nav_builtin/builtin.hpp"
#include "ros2_drivers.hpp"
#ifdef RDK_WITH_NAV2
#include "nav2_navigation.hpp"
#endif

int main(int argc, char** argv) {
  // ROS 自己的参数 (--ros-args ...) 先摘掉; 信号由主程序处理
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  std::vector<char*> plain;
  for (const auto& a : args) plain.push_back(const_cast<char*>(a.c_str()));
  rdk::drivers::register_all();
  rdk::nav_builtin::register_navigation();
  rdk::ros2::register_drivers();
#ifdef RDK_WITH_NAV2
  rdk::ros2::register_nav2_navigation();
#endif
  const int code = rdk::app::run_robot(static_cast<int>(plain.size()), plain.data());
  rclcpp::shutdown();
  return code;
}
