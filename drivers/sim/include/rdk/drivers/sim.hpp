#pragma once

// 仿真驱动: 一个合成世界 + 实现 rdk::hal 接口的四个虚拟设备。应用层看不出和实机的区别。
//
// 世界在配置里: [world] room/start/goal, [box.<名字>] pos/size/height/z0/yaw。
// 传感器安装位置读 [lidar] [depth] [imu] 的 mount, 和实机同一份配置。
// 两种时间: 虚拟时间 (advance 手动推进, 测试用, 确定且快) 和实时 (自带线程)。
//
// 故意带的毛病: 深度 0.6 m 以内测不到、噪声按 z^2 长大、缺点; 相机实际安装角和配置差一点、随加速点头;
// 里程计比例误差和噪声; 陀螺零偏。不模拟: 打滑、阳光和黑色/镜面上的深度失效、时间戳偏差、雷达打玻璃。

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>

#include "rdk/common/callback_gate.hpp"
#include "rdk/common/config.hpp"
#include "rdk/hal/registry.hpp"

namespace rdk::drivers::sim {

struct Box {
  std::string name;
  double x = 0, y = 0, sx = 0, sy = 0, h = 0, z0 = 0, yaw = 0;
  /// 点到底面轮廓的水平距离, 里面为 0
  double distance(double px, double py) const;
};

class World : public std::enable_shared_from_this<World> {
 public:
  explicit World(const Config& config, double start_time = 100.0);
  ~World();

  const std::vector<Box>& boxes() const { return boxes_; }
  Pose2 start_pose() const { return start_; }
  Pose2 goal() const { return goal_; }
  /// 依次要走的目标: [world] waypoints, 没写就是单个 goal
  const std::vector<Pose2>& waypoints() const { return waypoints_; }

  double time() const;
  Pose2 truth() const;
  double truth_speed() const;
  std::vector<std::string> collisions() const;
  double robot_radius() const { return radius_; }

  /// 虚拟时间: 推进 dt 并发出到期的传感器数据
  void advance(double dt);
  /// 实时: 后台线程按墙钟推进
  void run_realtime();
  void shutdown();

  void command(const Twist2& velocity);
  /// 故障注入: 让深度相机不再出图
  void fail_depth() { depth_failed_ = true; }
  void blank_depth() { depth_blank_ = true; }

  void set_lidar_sink(hal::Sink<LaserScan> sink);
  void set_depth_sink(hal::Sink<DepthImage> sink);
  void set_imu_sink(hal::Sink<ImuSample> sink);
  void set_wheel_sink(hal::Sink<WheelOdometry> sink);
  void stop_chassis(std::function<void()> on_stopped);
  bool has_odometry() const { return has_odometry_; }

  /// 每个进程一个实时世界 (配置驱动注册表用)
  static std::shared_ptr<World> shared(const Config& config);

 private:
  template <typename T>
  struct Delivery {
    explicit Delivery(hal::Sink<T> callback) : sink(std::move(callback)) {}
    void send(T&& sample) { gate.run([&] { sink(std::move(sample)); }); }
    CallbackGate gate;
    hal::Sink<T> sink;
  };
  template <typename T>
  void replace_sink(std::shared_ptr<Delivery<T>>& slot, hal::Sink<T> sink);

  void integrate(double dt);
  LaserScan render_scan();
  DepthImage render_depth();
  const Box* collision(double x, double y) const;
  double raycast(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction, bool floor) const;
  double gauss() { return normal_(rng_); }

  std::vector<Box> boxes_;
  Pose2 start_, goal_;
  std::vector<Pose2> waypoints_;
  Mount lidar_mount_, depth_mount_, imu_mount_;
  double radius_, robot_height_, clearance_;
  bool has_odometry_;
  double pitch_error_, pitch_per_accel_, depth_sigma0_, depth_sigma2_, depth_dropout_;
  double odom_scale_, gyro_bias_, lidar_noise_;
  int depth_width_, depth_height_, beams_;
  double lidar_period_, depth_period_, imu_period_ = 0.01, wheel_period_ = 0.02;

  mutable std::mutex mutex_;
  double time_;
  Pose2 pose_;
  Twist2 velocity_, command_;
  double command_time_ = -1e9, accel_ = 0;
  double next_lidar_, next_depth_, next_imu_, next_wheel_;
  std::vector<std::string> collisions_;
  std::string touching_;
  std::mt19937 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::atomic<bool> depth_failed_{false}, depth_blank_{false};

  std::shared_ptr<Delivery<LaserScan>> lidar_sink_;
  std::shared_ptr<Delivery<DepthImage>> depth_sink_;
  std::shared_ptr<Delivery<ImuSample>> imu_sink_;
  std::shared_ptr<Delivery<WheelOdometry>> wheel_sink_;

  std::thread thread_;
  std::atomic<bool> running_{false};
};

/// 同一个世界上的四个设备
hal::Devices make_devices(const std::shared_ptr<World>& world, bool realtime);

/// 注册 driver = sim
void register_drivers();

}  // namespace rdk::drivers::sim
