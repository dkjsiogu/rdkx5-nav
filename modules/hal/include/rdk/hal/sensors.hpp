#pragma once

#include <functional>

#include "rdk/common/types.hpp"
#include "rdk/hal/device.hpp"

namespace rdk::hal {

template <typename T>
using Sink = std::function<void(T&&)>;

/// 2D 激光雷达
class ILidar : public IDevice {
 public:
  /// 扫描角度在雷达自身坐标系 (0 = 前, 逆时针为正)。倒装之类由安装位姿描述, 不在驱动里翻转两次
  virtual bool start(Sink<LaserScan> sink) = 0;
};

/// 深度相机
class IDepthCamera : public IDevice {
 public:
  /// 深度图按光学系 (x 右, y 下, z 前), 单位米, 内参填在每一帧里
  virtual bool start(Sink<DepthImage> sink) = 0;
};

/// IMU (六轴 / 九轴)。只要求角速度和加速度; 磁力计航向室内不可信, 接口里不要
class IImu : public IDevice {
 public:
  virtual bool start(Sink<ImuSample> sink) = 0;
};

}  // namespace rdk::hal
