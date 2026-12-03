#pragma once

// 维特智能 (WitMotion) 九轴, 标准串口协议。公司的九轴型号还没确认, 这是国内最常见的一种, 当示例。
// 帧 11 字节: 0x55 类型 8 字节数据 校验和(前 10 字节之和低 8 位)。
//   0x51 加速度  int16/32768 * 16 g        0x52 角速度  int16/32768 * 2000 度/s
// 模块出厂常是 9600 波特、10 Hz 输出, 必须先改到 115200 和 >= 100 Hz。
//
// 配置: [imu] driver = witmotion, port = /dev/rdk_imu, baud = 115200

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "rdk/common/types.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::drivers::witmotion {

/// 协议解析 (和串口分开, 方便测试)。凑齐一对加速度+角速度就给出一个样本 (时间戳由调用者填)
class Parser {
 public:
  std::vector<ImuSample> feed(const std::uint8_t* data, std::size_t size);
  std::size_t bad_frames() const { return bad_; }

 private:
  std::vector<std::uint8_t> buffer_;
  std::optional<Eigen::Vector3d> accel_;
  std::size_t bad_ = 0;
};

void register_drivers();

}  // namespace rdk::drivers::witmotion
