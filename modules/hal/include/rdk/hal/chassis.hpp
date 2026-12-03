#pragma once

#include "rdk/hal/sensors.hpp"

namespace rdk::hal {

/// 底盘 (差速)。有编码器就在 start 的 sink 里发速度; 没有就返回 has_odometry() = false,
/// 上层改用激光里程计
class IChassis : public IDevice {
 public:
  virtual bool start(Sink<WheelOdometry> sink) = 0;
  virtual bool has_odometry() const = 0;
  /// 速度指令。上层按固定频率 (>= 10 Hz) 重复发;
  /// 底盘端超过 0.3 s 收不到新指令必须自己停车 (上位机死机时的最后一道保护)
  virtual void command(const Twist2& velocity) = 0;
};

}  // namespace rdk::hal
