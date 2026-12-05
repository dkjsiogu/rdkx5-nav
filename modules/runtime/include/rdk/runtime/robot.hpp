#pragma once

// 运行时: 唯一同时认识 "硬件接口"、"导航模块接口" 和框架自己算法的地方。
// 传感器换实现、导航换实现 (自带的或 Nav2)、换成仿真或回放, 这里都不用改。
//
// 用法: Robot robot(config, devices, nav::create_navigation(config)); robot.start(); 然后按控制频率调用 step(now)。
// 实机 now = hal::steady_now(); 仿真 / 测试 now = 仿真时间 (可以比实时快, 结果确定)。

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rdk/common/config.hpp"
#include "rdk/common/queue.hpp"
#include "rdk/estimation/odometry_filter.hpp"
#include "rdk/hal/registry.hpp"
#include "rdk/nav/navigation.hpp"
#include "rdk/perception/detector.hpp"
#include "rdk/runtime/explorer.hpp"
#include "rdk/safety/safety.hpp"
#include "rdk/scan/odometry.hpp"
#include "rdk/scan/points.hpp"

namespace rdk::runtime {

struct RobotConfig {
  std::string mode = "slam";       ///< slam = 在线建图; localization = 在已有地图上定位 (地图由导航模块读)
  std::vector<double> initial_pose{0, 0, 0};  ///< x y 朝向(度), localization 模式开机位姿
  bool low_obstacle = true;        ///< 用深度相机处理雷达扫描面以下的障碍
  double control_rate = 20;
  double obstacle_rate = 10;       ///< 低矮障碍多久交给导航模块一次
  double lidar_max_range = 10;
  double lidar_self_radius = 0.12;
  double depth_time_offset = 0;    ///< 深度图时间戳修正 s
  double lidar_timeout = 0.5;      ///< 超过这么久没数据就停车
  double depth_timeout = 0.5;
  double odometry_timeout = 0.3;
};
RobotConfig load_robot_config(const Config& config);

struct Snapshot {
  double stamp = 0;
  Pose2 pose;                ///< 地图系
  Pose2 odom;
  Twist2 velocity, command;
  nav::Status nav;
  std::optional<Pose2> goal;
  std::string waiting;       ///< 非空 = 因为它停车 (传感器没数据、导航模块没就绪等)
  std::vector<std::pair<std::string, hal::Status>> devices;
  std::shared_ptr<const Grid<std::uint8_t>> costmap;  ///< 来自导航模块, 值见 rdk/nav/navigation.hpp
  std::vector<Eigen::Vector2d> path, scan, low_obstacles;  ///< 地图系
  std::vector<float> low_freshness;                        ///< 与 low_obstacles 对应, 0..1 淡出权重
  std::shared_ptr<const perception::DepthPreview> depth_preview;
  nav::Localization localization;
  perception::GroundPlane ground;
  ExploreStatus explore;
  double time_to_collision = -1;
  double step_ms = 0;
};

/// 录包、调试用: 看到每一帧原始输入
class IInputObserver {
 public:
  virtual ~IInputObserver() = default;
  virtual void on_scan(const LaserScan&) {}
  virtual void on_depth(const DepthImage&) {}
  virtual void on_imu(const ImuSample&) {}
  virtual void on_wheel(const WheelOdometry&) {}
};

class Robot {
 public:
  Robot(const Config& config, hal::Devices devices, std::unique_ptr<nav::INavigation> navigation);
  ~Robot();

  /// 启动设备。任何一个起不来返回 false (原因在日志和设备状态里)
  bool start();
  void stop();
  void step(double now);
  const RobotConfig& config() const { return config_; }
  void set_observer(IInputObserver* observer) { observer_ = observer; }

  // 以下可以从任何线程调用, 下一次 step 生效
  void set_goal(const Pose2& map_pose, bool use_heading = false);
  void cancel_goal();
  void set_pose(const Pose2& map_pose);
  void clear_obstacle_memory();
  void request_map_save(const std::string& prefix);
  void set_auto_mode(AutoMode mode);

  std::shared_ptr<const Snapshot> snapshot() const;

 private:
  struct Command {
    enum Kind { Goal, Cancel, SetPose, ClearMemory, SaveMap, Auto } kind;
    Pose2 pose;
    bool heading = false;
    std::string text;
    AutoMode auto_mode = AutoMode::Off;
  };
  void post(Command command);
  void run_commands(double now);
  void feed_odometry(std::vector<ImuSample> imu, std::vector<WheelOdometry> wheel);
  void handle_scan(const LaserScan& scan);
  void handle_depth(const DepthImage& depth, bool auxiliary);
  std::string health(double now) const;
  void send_obstacles(double now);
  std::vector<Eigen::Vector2f> obstacles_in_base() const;
  void publish(double now, const Pose2& pose, const Twist2& command, const std::string& waiting, double ttc,
               double step_ms, nav::View view);

  RobotConfig config_;
  hal::Devices devices_;
  std::unique_ptr<nav::INavigation> navigation_;
  Mount lidar_mount_, depth_mount_, aux_mount_;
  Eigen::Matrix3d imu_rotation_;
  safety::SafetyConfig safety_;
  estimation::OdometryFilter filter_;
  scan::ScanOdometry scan_odometry_;
  std::unique_ptr<perception::Detector> detector_;
  Explorer explorer_;

  BoundedQueue<LaserScan> scans_{4};
  BoundedQueue<DepthImage> depths_{2}, aux_depths_{2};
  BoundedQueue<ImuSample> imu_{1000};
  BoundedQueue<WheelOdometry> wheel_{500};
  IInputObserver* observer_ = nullptr;

  mutable std::mutex command_mutex_;
  std::vector<Command> commands_;

  scan::ScanPoints last_scan_;
  Pose2 last_scan_odom_;
  bool have_scan_ = false, initial_pose_pending_ = false;
  double last_lidar_ = -1e9, last_depth_ = -1e9, last_imu_ = -1e9, last_wheel_ = -1e9;
  double gyro_heading_ = 0, gyro_stamp_ = -1, scan_heading_ = 0;
  double last_obstacles_ = -1e9;
  perception::FrameStats last_depth_stats_;
  std::shared_ptr<const perception::DepthPreview> last_depth_preview_;
  Pose2 map_from_odom_;
  int jumps_ = 0;
  void follow_map_jumps();

  mutable std::mutex snapshot_mutex_;
  std::shared_ptr<const Snapshot> snapshot_;
};

}  // namespace rdk::runtime
