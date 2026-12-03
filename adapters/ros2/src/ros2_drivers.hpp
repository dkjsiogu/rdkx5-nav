#pragma once

namespace rdk::ros2 {

/// 登记 driver = ros2 (四种设备)。要先 rclcpp::init
void register_drivers();

}  // namespace rdk::ros2
