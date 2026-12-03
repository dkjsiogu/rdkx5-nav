#pragma once

// 点亮驱动用的检查: 单独起一个驱动, 看它源源不断给出来的数据合不合接口约定。
// 只依赖硬件接口, 和运行时、导航无关。判断函数是纯函数, 好测。

#include <memory>
#include <string>
#include <vector>

#include "rdk/common/config.hpp"
#include "rdk/common/types.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::diag {

enum class Level { Ok, Warn, Fail, Wait };

struct Item {
  Level level;
  std::string text;
};

/// 最近一小段时间里数据到达的节奏。时间都是 rdk 单调时钟
struct Timing {
  int total = 0;          ///< 开始以来收到的帧数
  double rate = 0;        ///< Hz
  double silence = 0;     ///< 距最后一帧多久 s
  double max_gap = 0;     ///< s
  double latency = 0;     ///< 到达时刻 - 数据里的时间戳, s
  int backwards = 0;      ///< 时间戳倒退次数
};

std::vector<Item> check_timing(const Timing& timing, double min_rate);
std::vector<Item> check_scan(const LaserScan& scan);
std::vector<Item> check_depth(const DepthImage& image);
/// samples 假定车是静止放平的。mount: IMU 安装位姿, 没填就传默认值
std::vector<Item> check_imu(const std::vector<ImuSample>& samples, const Mount& mount);
std::vector<Item> check_odometry(const std::vector<WheelOdometry>& samples);

/// 一行当前读数, 给人对着实物看
std::string describe_scan(const LaserScan& scan, const Mount& mount);
std::string describe_depth(const DepthImage& image);
std::string describe_imu(const ImuSample& sample);
std::string describe_odometry(const WheelOdometry& sample);

struct Report {
  std::vector<Item> items;
  std::string preview;
  double rate = 0;
  Level level() const;  ///< 最差的一项
};

/// 一个单独运行的驱动
class Probe {
 public:
  virtual ~Probe() = default;
  virtual const std::string& section() const = 0;  ///< lidar / depth / ...
  virtual std::string driver() const = 0;
  virtual std::string description() const = 0;
  /// 现在的结论。刚启动、还没数据时是 Wait, 超过几秒还没有就是 Fail (原因取驱动自己的状态)
  virtual Report report(double now) = 0;
  /// 两次 report 之间多调几次: 记下驱动自己报过的原因。重连中的驱动状态在好和坏之间来回跳, 只看一眼会漏掉
  virtual void poll(double) {}
  virtual void stop() = 0;
  virtual hal::IChassis* chassis() { return nullptr; }
  /// 底盘: since 之后收到的里程计
  virtual std::vector<WheelOdometry> odometry_since(double) { return {}; }
};

/// 按配置小节造驱动并启动。section: lidar depth depth_aux imu chassis。
/// 小节里 min_rate 可以改最低频率要求。配置有问题抛 ConfigError
std::unique_ptr<Probe> open_probe(const Config& config, const std::string& section);

}  // namespace rdk::diag
