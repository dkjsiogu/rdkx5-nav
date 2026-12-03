#pragma once

// 硬件抽象层: 应用层只认这里的接口, 不知道背后是什么芯片、什么协议、什么中间件。
// 新增一种传感器 = 实现对应接口 + 在驱动注册表里起个名字, 应用层一行不改。
//
// 约定 (所有驱动都要遵守, apps/sensor_check 会检查):
//   * start() 之后在驱动自己的线程里回调 sink; sink 很快返回, 驱动不用考虑上层处理速度
//   * 时间戳填 rdk 的单调时钟 (见 clock.hpp), 取传感器采样时刻, 不是收完的时刻
//   * 断线自己重连; 状态通过 status() 报告, 不抛异常到上层线程
//   * stop() 之后不再回调

#include <string>

namespace rdk::hal {

enum class Health {
  Stopped,
  Starting,  ///< 在找设备 / 在重连
  Ok,
  Failed,    ///< 放弃了, 需要人处理
};

struct Status {
  Health health = Health::Stopped;
  std::string detail;
};

class IDevice {
 public:
  IDevice() = default;
  IDevice(const IDevice&) = delete;
  IDevice& operator=(const IDevice&) = delete;
  virtual ~IDevice() = default;

  /// 驱动名和型号, 例如 "ydlidar T-mini Plus"
  virtual std::string description() const = 0;
  virtual Status status() const = 0;
  virtual void stop() = 0;
};

}  // namespace rdk::hal
