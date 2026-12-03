#pragma once

// 导航模块接口。建图、定位、规划、控制整个当成一个可替换的模块:
// 模块内部用什么是它自己的事 (自带实现是纯 C++; nav2 实现内部是 ROS2 + slam_toolbox + Nav2),
// 框架其余部分只通过这里的 C++ 类型和它打交道, 看不到 ROS。
//
// 框架给它: 雷达扫描、里程计、雷达看不见的障碍、目标。
// 它给框架: 想要的速度、map <- odom、导航状态、给监控页看的代价地图和路径。
// 速度在发给底盘之前还要过框架自己的安全层。

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "rdk/common/grid.hpp"
#include "rdk/common/registry.hpp"
#include "rdk/common/types.hpp"

namespace rdk::nav {

// 代价地图格值
constexpr std::uint8_t kLethal = 254;     ///< 障碍本身
constexpr std::uint8_t kInscribed = 253;  ///< 车中心放这里一定碰
constexpr std::uint8_t kUnknown = 255;    ///< 没观测过

enum class State { Idle, Planning, Following, Aligning, Recovering, Succeeded, Failed };

inline const char* name(State state) {
  switch (state) {
    case State::Idle: return "空闲";
    case State::Planning: return "规划中";
    case State::Following: return "跟踪路径";
    case State::Aligning: return "对准朝向";
    case State::Recovering: return "脱困";
    case State::Succeeded: return "到达";
    case State::Failed: return "失败";
  }
  return "?";
}

struct Status {
  State state = State::Idle;
  std::string detail;
  double distance_to_goal = 0;
  int recoveries = 0;
  bool active() const {
    return state == State::Planning || state == State::Following || state == State::Aligning ||
           state == State::Recovering;
  }
};

struct Localization {
  bool tracking = false;  ///< 当前定位可信
  double score = 0;
  int keyframes = 0;
  int loops = 0;
  int jumps = 0;          ///< 地图系跳变次数 (闭环、重定位); 框架记在地图系里的东西跟着搬
};

/// 给监控页看的
struct View {
  std::shared_ptr<const Grid<std::uint8_t>> costmap;
  std::vector<Eigen::Vector2d> path;
};

class INavigation {
 public:
  INavigation() = default;
  INavigation(const INavigation&) = delete;
  INavigation& operator=(const INavigation&) = delete;
  virtual ~INavigation() = default;

  virtual std::string description() const = 0;
  virtual bool start() = 0;
  virtual void stop() = 0;
  /// 空 = 可以工作; 非空 = 现在不能用的原因 (例如外部导航栈还没起来), 框架据此停车
  virtual std::string not_ready(double now) const = 0;

  // ---- 框架 -> 导航
  /// odom: 扫描采样时刻的里程计位姿
  virtual void on_scan(const LaserScan& scan, const Mount& mount, const Pose2& odom) = 0;
  /// 每个控制周期一次
  virtual void on_odometry(double now, const Pose2& odom, const Twist2& velocity) = 0;
  /// 雷达看不见的障碍 (低矮、悬空、坑): 地图系格子中心。每次给全量, 替换上一次
  virtual void set_obstacles(double now, const std::vector<Eigen::Vector2d>& points, double cell_size) = 0;
  virtual void set_goal(const Pose2& goal, bool use_heading) = 0;
  virtual void cancel() = 0;
  /// 人工给定当前位姿
  virtual void set_pose(const Pose2& map_pose, const Pose2& odom) = 0;
  /// 清掉临时障碍记忆
  virtual void forget() = 0;
  virtual bool save_map(const std::string& prefix) = 0;

  // ---- 导航 -> 框架
  /// 导航进行中时返回想要的速度
  virtual Twist2 update(double now) = 0;
  virtual Pose2 map_from_odom() const = 0;
  virtual Status status() const = 0;
  virtual Localization localization() const = 0;
  virtual std::optional<Pose2> goal() const = 0;
  virtual View view() const = 0;
};

/// 按 [navigation] module = <名字> 造导航模块 (默认 builtin)。
/// 名字没登记时抛 ConfigError, 里面列出本程序有哪些
inline std::unique_ptr<INavigation> create_navigation(const Config& config) {
  const Section s = config.section("navigation");
  return Registry<INavigation>::instance().create(s.str("module", "builtin"), s, config);
}

}  // namespace rdk::nav
