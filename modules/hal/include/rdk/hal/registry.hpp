#pragma once

// 驱动注册表和 "按配置造一套设备"。驱动库提供 register_xxx(), 应用程序调用 (drivers/register_all)。

#include <algorithm>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rdk/common/config.hpp"
#include "rdk/common/registry.hpp"
#include "rdk/hal/chassis.hpp"
#include "rdk/hal/sensors.hpp"

namespace rdk::hal {

template <typename Interface>
using Registry = ::rdk::Registry<Interface>;

/// 一台车的全套设备。除底盘外都可以空着 (driver = none)
struct Devices {
  std::unique_ptr<ILidar> lidar;
  std::unique_ptr<IDepthCamera> depth;
  /// 可选的补充深度 (例如单目深度对齐后只填结构光测不到的像素): 只用来加障碍, 不清除
  std::unique_ptr<IDepthCamera> depth_aux;
  std::unique_ptr<IImu> imu;
  std::unique_ptr<IChassis> chassis;
};

namespace detail {
template <typename Interface>
std::unique_ptr<Interface> create_from(const Config& config, const std::string& section) {
  const std::string name = config.section(section).str("driver", "none");
  if (name == "none" || name.empty()) return nullptr;
  return Registry<Interface>::instance().create(name, config.section(section), config);
}
}  // namespace detail

/// 按 [lidar] [depth] [depth_aux] [imu] [chassis] 小节造设备
inline Devices create_devices(const Config& config) {
  Devices d;
  d.lidar = detail::create_from<ILidar>(config, "lidar");
  d.depth = detail::create_from<IDepthCamera>(config, "depth");
  d.depth_aux = detail::create_from<IDepthCamera>(config, "depth_aux");
  d.imu = detail::create_from<IImu>(config, "imu");
  d.chassis = detail::create_from<IChassis>(config, "chassis");
  return d;
}

/// 读安装位姿: mount = x y z roll pitch yaw (米, 度)
inline Mount read_mount(const Config& config, const std::string& section) {
  const auto v = config.section(section).list("mount", {0, 0, 0, 0, 0, 0});
  if (v.size() != 6) throw ConfigError("[" + section + "] mount 要 6 个数: x y z roll pitch yaw (米, 度)");
  return {v[0], v[1], v[2], deg2rad(v[3]), deg2rad(v[4]), deg2rad(v[5])};
}

}  // namespace rdk::hal
