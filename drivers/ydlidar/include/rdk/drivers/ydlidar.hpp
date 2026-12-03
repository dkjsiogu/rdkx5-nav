#pragma once

// YDLIDAR (T-mini Plus 等), 直接用官方 YDLidar-SDK, 不经 ROS。
// 默认参数取自官方 ydlidar_ros2_driver humble 分支 params/Tmini.yaml; T-mini Plus SH 要 lidar_type = 0,
// intensity_bit = 16。
//
// 配置: [lidar] driver = ydlidar, port = /dev/rdk_lidar

#include "rdk/hal/registry.hpp"

namespace rdk::drivers::ydlidar {

void register_drivers();

}  // namespace rdk::drivers::ydlidar
