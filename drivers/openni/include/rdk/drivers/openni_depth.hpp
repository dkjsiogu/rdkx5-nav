#pragma once

// 奥比中光 Astra / Astra Pro 深度, 直接用奥比中光带的 OpenNI2 (liborbbec 驱动), 不经 ROS。
// 内参优先用设备出厂参数, 读不到就按标称视场角算; 实机要用 sensor_check 核对。
//
// 配置: [depth] driver = openni, width = 640, height = 480, fps = 30

#include "rdk/hal/registry.hpp"

namespace rdk::drivers::openni_depth {

void register_drivers();

}  // namespace rdk::drivers::openni_depth
