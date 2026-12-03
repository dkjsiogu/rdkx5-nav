#pragma once

// 底盘串口模板: 公司底盘协议还不知道, 这里定义一个最简单的文本协议 (见 docs/底盘串口协议.md),
// 底盘固件照着实现即可直接用; 协议不同就照这个文件另写一个驱动, 其它代码不用动。
//
//   上位机 -> 底盘   "V <v m/s> <w rad/s>\n"      每个控制周期一次 (约 20 Hz)
//   底盘 -> 上位机   "O <v m/s> <w rad/s>\n"      >= 30 Hz, 编码器算出的实际速度
//                    "E <说明>\n"                  底盘故障
//   底盘超过 0.3 s 收不到 V 必须自己停车。
//
// 配置: [chassis] driver = serial_text, port = /dev/rdk_base, baud = 115200, odometry = true

#include <optional>
#include <string>

#include "rdk/common/types.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::drivers::serial_chassis {

struct Line {
  std::optional<Twist2> odometry;
  std::optional<std::string> error;
};
/// 解析底盘发来的一行; 不认识的行两项都空
Line parse_line(const std::string& line);
std::string format_command(const Twist2& velocity);

void register_drivers();

}  // namespace rdk::drivers::serial_chassis
