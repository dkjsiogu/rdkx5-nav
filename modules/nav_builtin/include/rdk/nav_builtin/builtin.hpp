#pragma once

// 自带导航模块 (纯 C++, 不用 ROS): 把 mapping / planning / control / navigation 拼成一个 nav::INavigation。
// 依赖少、能确定性仿真; 成熟度不如 Nav2 + slam_toolbox, 实机默认用 nav2 模块。

namespace rdk::nav_builtin {

/// 登记 [navigation] module = builtin
void register_navigation();

}  // namespace rdk::nav_builtin
