#pragma once

// 录包和回放: 实机上录下原始传感器数据, 带回电脑用同一套应用层重放 (只看感知和建图, 速度指令无效)。
//
// 配置: [lidar] driver = replay, file = run.rdklog   (depth / imu / chassis 同理)

#include <cstdio>
#include <memory>
#include <mutex>
#include <string>

#include "rdk/common/types.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::drivers::replay {

class LogWriter {
 public:
  /// 打不开返回 nullptr。depth_period: 深度图最快多久存一帧 (全存太大)
  static std::unique_ptr<LogWriter> open(const std::string& path, double depth_period = 0.1);
  ~LogWriter();
  void write(const LaserScan& m);
  void write(const DepthImage& m);
  void write(const ImuSample& m);
  void write(const WheelOdometry& m);

 private:
  LogWriter(std::FILE* file, double depth_period) : file_(file), depth_period_(depth_period) {}
  void record(std::uint8_t type, double stamp, const std::string& payload);
  std::FILE* file_;
  std::mutex mutex_;
  double depth_period_, last_depth_ = -1e18;
};

class LogReader {
 public:
  struct Record {
    int type = 0;  ///< 1 雷达 2 深度 3 IMU 4 里程计
    double stamp = 0;
    LaserScan scan;
    DepthImage depth;
    ImuSample imu;
    WheelOdometry wheel;
  };
  static std::unique_ptr<LogReader> open(const std::string& path);
  ~LogReader();
  /// 读下一条; 到头或损坏返回 false
  bool next(Record& out);

 private:
  explicit LogReader(std::FILE* file) : file_(file) {}
  std::FILE* file_;
};

void register_drivers();

}  // namespace rdk::drivers::replay
