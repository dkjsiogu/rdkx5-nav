#include "rdk/runtime/robot.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "rdk/common/log.hpp"

namespace rdk::runtime {
namespace {

Mount mount_if(const Config& config, const std::string& section) { return hal::read_mount(config, section); }

template <typename Inputs, typename Sample>
auto enqueue(const std::shared_ptr<Inputs>& inputs, BoundedQueue<Sample> Inputs::* queue) {
  return [generation = std::weak_ptr<Inputs>(inputs), queue](Sample&& sample) {
    if (const auto inputs = generation.lock()) (inputs.get()->*queue).push(std::move(sample));
  };
}

}  // namespace

RobotConfig load_robot_config(const Config& config) {
  RobotConfig c;
  const Section s = config.section("robot");
  c.mode = s.str("mode", c.mode);
  c.initial_pose = s.list("initial_pose", c.initial_pose);
  if (c.initial_pose.size() != 3) throw ConfigError("[robot] initial_pose 要 3 个数: x y 朝向(度)");
  c.low_obstacle = s.flag("low_obstacle", c.low_obstacle);
  c.control_rate = s.num("control_rate", c.control_rate);
  c.obstacle_rate = s.num("obstacle_rate", c.obstacle_rate);
  c.lidar_max_range = s.num("lidar_max_range", c.lidar_max_range);
  c.lidar_self_radius = s.num("lidar_self_radius", c.lidar_self_radius);
  c.depth_time_offset = s.num("depth_time_offset", c.depth_time_offset);
  c.lidar_timeout = s.num("lidar_timeout", c.lidar_timeout);
  c.depth_timeout = s.num("depth_timeout", c.depth_timeout);
  c.depth_min_valid_fraction = s.num("depth_min_valid_fraction", c.depth_min_valid_fraction);
  c.odometry_timeout = s.num("odometry_timeout", c.odometry_timeout);
  return c;
}

Robot::Robot(const Config& config, hal::Devices devices, std::unique_ptr<nav::INavigation> navigation)
    : config_(load_robot_config(config)),
      devices_(std::move(devices)),
      navigation_(std::move(navigation)),
      lidar_mount_(mount_if(config, "lidar")),
      depth_mount_(mount_if(config, "depth")),
      aux_mount_(config.section("depth_aux").has("mount") ? mount_if(config, "depth_aux") : depth_mount_),
      imu_rotation_(mount_if(config, "imu").transform().linear()),
      safety_(safety::load_safety_config(config.section("safety"))),
      filter_(estimation::load_filter_config(config.section("estimation")), mount_if(config, "imu")) {
  if (!devices_.lidar) throw ConfigError("没有配置雷达 ([lidar] driver)");
  if (!devices_.chassis) throw ConfigError("没有配置底盘 ([chassis] driver); 只想看数据用 rdk_check");
  if (!navigation_) throw ConfigError("没有导航模块");
  if (config_.low_obstacle) {
    if (!devices_.depth) throw ConfigError("low_obstacle = true 但没有配置深度相机 ([depth] driver)");
    detector_ = std::make_unique<perception::Detector>(
        perception::load_detector_config(config.section("perception")));
  }
  initial_pose_pending_ = config_.mode == "localization";
  snapshot_ = std::make_shared<Snapshot>();
}

Robot::~Robot() { stop(); }

bool Robot::start() {
  if (inputs_) return false;
  inputs_ = std::make_shared<Inputs>();
  last_depth_received_ = last_valid_depth_ = -1e9;
  bool ok = navigation_->start();
  RDK_INFO("robot", "导航模块: %s", navigation_->description().c_str());
  auto report = [&ok](const char* what, bool started, hal::IDevice& device) {
    if (started) {
      RDK_INFO("robot", "%s: %s", what, device.description().c_str());
    } else {
      RDK_ERROR("robot", "%s 启动失败: %s", what, device.status().detail.c_str());
      ok = false;
    }
  };
  if (devices_.imu) {
    report("IMU", devices_.imu->start(enqueue(inputs_, &Inputs::imu)), *devices_.imu);
  }
  report("底盘", devices_.chassis->start(enqueue(inputs_, &Inputs::wheel)),
         *devices_.chassis);
  report("雷达", devices_.lidar->start(enqueue(inputs_, &Inputs::scans)), *devices_.lidar);
  if (devices_.depth) {
    report("深度相机", devices_.depth->start(enqueue(inputs_, &Inputs::depths)), *devices_.depth);
  }
  if (devices_.depth_aux) {
    report("补充深度", devices_.depth_aux->start(enqueue(inputs_, &Inputs::aux_depths)),
           *devices_.depth_aux);
  }
  if (!devices_.chassis->has_odometry()) RDK_WARN("robot", "底盘没有里程计: 用激光里程计");
  return ok;
}

void Robot::stop() {
  if (!inputs_) return;
  if (stepping_) {
    stop_requested_ = true;
    return;
  }
  stop_requested_ = false;
  inputs_.reset();
  devices_.chassis->command({});
  navigation_->stop();
  if (devices_.lidar) devices_.lidar->stop();
  if (devices_.depth) devices_.depth->stop();
  if (devices_.depth_aux) devices_.depth_aux->stop();
  if (devices_.imu) devices_.imu->stop();
  if (devices_.chassis) devices_.chassis->stop();
}

void Robot::post(Command command) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  commands_.push_back(std::move(command));
}
void Robot::set_goal(const Pose2& pose, bool use_heading) { post({Command::Goal, pose, use_heading, ""}); }
void Robot::cancel_goal() { post({Command::Cancel, {}, false, ""}); }
void Robot::set_pose(const Pose2& pose) { post({Command::SetPose, pose, false, ""}); }
void Robot::clear_obstacle_memory() { post({Command::ClearMemory, {}, false, ""}); }
void Robot::request_map_save(const std::string& prefix) { post({Command::SaveMap, {}, false, prefix}); }

void Robot::run_commands(double) {
  std::vector<Command> pending;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    pending.swap(commands_);
  }
  for (const auto& c : pending) {
    switch (c.kind) {
      case Command::Goal:
        RDK_INFO("robot", "目标 (%.2f, %.2f)", c.pose.x, c.pose.y);
        navigation_->set_goal(c.pose, c.heading);
        break;
      case Command::Cancel:
        navigation_->cancel();
        break;
      case Command::SetPose:
        navigation_->set_pose(c.pose, filter_.pose());
        follow_map_jumps();
        break;
      case Command::ClearMemory:
        if (detector_) detector_->clear();
        navigation_->forget();
        break;
      case Command::SaveMap:
        if (navigation_->save_map(c.text)) {
          RDK_INFO("robot", "地图已保存: %s.yaml", c.text.c_str());
        } else {
          RDK_ERROR("robot", "地图保存失败: %s", c.text.c_str());
        }
        break;
    }
  }
}

void Robot::feed_odometry(std::vector<ImuSample> imu, std::vector<WheelOdometry> wheel) {
  std::size_t a = 0, b = 0;
  while (a < imu.size() || b < wheel.size()) {
    const bool take_imu = b >= wheel.size() || (a < imu.size() && imu[a].stamp <= wheel[b].stamp);
    if (take_imu) {
      const ImuSample& m = imu[a++];
      if (observer_) observer_->on_imu(m);
      if (gyro_stamp_ >= 0 && m.stamp > gyro_stamp_ && m.stamp - gyro_stamp_ < 0.1) {
        gyro_heading_ += ((imu_rotation_ * m.gyro).z() - filter_.gyro_bias()) * (m.stamp - gyro_stamp_);
      }
      gyro_stamp_ = m.stamp;
      filter_.add_imu(m);
      last_imu_ = std::max(last_imu_, m.stamp);
    } else {
      const WheelOdometry& m = wheel[b++];
      if (observer_) observer_->on_wheel(m);
      filter_.add_wheel(m);
      last_wheel_ = std::max(last_wheel_, m.stamp);
    }
  }
}

void Robot::handle_scan(const LaserScan& scan) {
  if (observer_) observer_->on_scan(scan);
  const scan::ScanPoints points =
      scan::scan_to_points(scan, lidar_mount_, config_.lidar_max_range, config_.lidar_self_radius);
  last_lidar_ = std::max(last_lidar_, scan.stamp);
  if (!devices_.chassis->has_odometry()) {
    const double turned = gyro_heading_ - scan_heading_;
    scan_heading_ = gyro_heading_;
    if (const auto velocity = scan_odometry_.update(points, devices_.imu ? turned : 0)) {
      filter_.add_laser_velocity(scan.stamp, *velocity);
    }
  }
  if (!filter_.initialized()) filter_.predict_to(scan.stamp);
  const auto odom = filter_.pose_at(scan.stamp);
  if (!odom) return;
  if (initial_pose_pending_) {
    navigation_->set_pose({config_.initial_pose[0], config_.initial_pose[1], deg2rad(config_.initial_pose[2])}, *odom);
    initial_pose_pending_ = false;
  }
  navigation_->on_scan(scan, lidar_mount_, *odom);
  follow_map_jumps();
  last_scan_ = points;
  last_scan_odom_ = *odom;
  have_scan_ = true;
}

void Robot::follow_map_jumps() {
  const Pose2 now = navigation_->map_from_odom();
  const int jumps = navigation_->localization().jumps;
  if (jumps != jumps_ && detector_) detector_->move_memory(now * map_from_odom_.inverse());
  jumps_ = jumps;
  map_from_odom_ = now;
}

void Robot::handle_depth(const DepthImage& depth, bool auxiliary, double now) {
  if (!auxiliary) {
    if (observer_) observer_->on_depth(depth);
    last_depth_received_ = now;
  }
  if (!detector_) return;
  const double stamp = depth.stamp + config_.depth_time_offset;
  if (!std::isfinite(stamp)) return;
  const auto odom = filter_.pose_at(stamp);
  if (!odom) return;
  perception::FrameInput input;
  input.depth = &depth;
  input.base_from_camera = optical_from_mount(auxiliary ? aux_mount_ : depth_mount_);
  input.mark_only = auxiliary;
  // 记忆放在地图系: 用深度帧那一刻的定位结果, 之后累积的里程计漂移不会再套到它上面
  input.world_from_base = (navigation_->map_from_odom() * *odom).to3d();
  input.stamp = stamp;
  input.yaw_rate = filter_.twist().w;
  const double min_fraction = auxiliary ? 0 : config_.depth_min_valid_fraction;
  const auto stats = detector_->process(input, min_fraction);
  if (!auxiliary) {
    last_depth_stats_ = stats;
    if (stats.valid_pixels > 0 && stats.valid_pixels >= min_fraction * stats.sampled_pixels) {
      last_valid_depth_ = std::max(last_valid_depth_, depth.stamp);
    }
  }
}

std::string Robot::health(double now) const {
  if (!filter_.initialized()) return "等待里程计数据";
  if (now - last_lidar_ > config_.lidar_timeout) return "雷达没有数据";
  if (detector_ && now - last_valid_depth_ > config_.depth_timeout) {
    return now - last_depth_received_ > config_.depth_timeout ? "深度相机没有数据" : "深度相机没有有效数据";
  }
  if (devices_.imu && now - last_imu_ > config_.odometry_timeout) return "IMU 没有数据";
  if (devices_.chassis->has_odometry() && now - last_wheel_ > config_.odometry_timeout) return "底盘里程计没有数据";
  const auto chassis = devices_.chassis->status();
  if (chassis.health == hal::Health::Failed) return "底盘故障: " + chassis.detail;
  return navigation_->not_ready(now);
}

void Robot::send_obstacles(double now) {
  if (!detector_ || now - last_obstacles_ < 1.0 / config_.obstacle_rate - 1e-6) return;
  last_obstacles_ = now;
  std::vector<Eigen::Vector2d> points;
  for (const auto& c : detector_->occupied()) points.emplace_back(c.x, c.y);
  navigation_->set_obstacles(now, points, detector_->config().resolution);
}

std::vector<Eigen::Vector2f> Robot::obstacles_in_base() const {
  std::vector<Eigen::Vector2f> out;
  const Pose2 base_from_odom = filter_.pose().inverse();
  if (have_scan_) {
    const Pose2 now_from_then = base_from_odom * last_scan_odom_;
    for (const auto& p : last_scan_.hits) out.push_back((now_from_then * p.cast<double>()).cast<float>());
  }
  if (detector_) {
    const Pose2 base_from_map = (navigation_->map_from_odom() * filter_.pose()).inverse();
    for (const auto& c : detector_->occupied()) {
      const Eigen::Vector2d p = base_from_map * Eigen::Vector2d(c.x, c.y);
      if (p.norm() < 2.0) out.push_back(p.cast<float>());
    }
  }
  return out;
}

void Robot::step(double now) {
  if (!inputs_ || stepping_) return;
  stepping_ = true;
  auto finish = [this] {
    stepping_ = false;
    if (stop_requested_) stop();
  };
  try {
    step_once(now);
  } catch (...) {
    finish();
    throw;
  }
  finish();
}

void Robot::step_once(double now) {
  const auto started = std::chrono::steady_clock::now();
  run_commands(now);
  feed_odometry(inputs_->imu.drain(), inputs_->wheel.drain());
  auto scans = inputs_->scans.drain();
  if (!devices_.chassis->has_odometry()) {
    for (const auto& s : scans) handle_scan(s);  // 激光里程计要用每一帧
  } else if (!scans.empty()) {
    handle_scan(scans.back());
  }
  const auto depths = inputs_->depths.drain();
  if (!depths.empty()) handle_depth(depths.back(), false, now);
  const auto aux = inputs_->aux_depths.drain();
  if (!aux.empty()) handle_depth(aux.back(), true, now);
  if (filter_.initialized() && now > filter_.stamp()) filter_.predict_to(now);

  if (filter_.initialized()) {
    send_obstacles(now);
    navigation_->on_odometry(now, filter_.pose(), filter_.twist());
    follow_map_jumps();
  }
  const Pose2 pose = navigation_->map_from_odom() * filter_.pose();
  std::string waiting = health(now);
  Twist2 command;
  double ttc = -1;
  if (!stop_requested_ && waiting.empty() && have_scan_) {
    // 导航模块给的速度一律再过框架自己的安全层, 用哪种导航模块都一样
    const auto safe = safety::limit_velocity(safety_, navigation_->update(now), obstacles_in_base());
    command = safe.command;
    ttc = safe.time_to_collision;
    if (safe.invalid_command) waiting = "导航速度无效";
  }
  if (!stop_requested_) devices_.chassis->command(command);
  auto snapshot = make_snapshot(now, pose, command, waiting, ttc);
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  snapshot->step_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  snapshot_ = std::move(snapshot);
}

std::shared_ptr<Snapshot> Robot::make_snapshot(double now, const Pose2& pose, const Twist2& command,
                                               const std::string& waiting, double ttc) {
  auto s = std::make_shared<Snapshot>();
  s->stamp = now;
  s->pose = pose;
  s->odom = filter_.pose();
  s->velocity = filter_.twist();
  s->command = command;
  s->nav = navigation_->status();
  s->goal = navigation_->goal();
  s->waiting = waiting;
  if (devices_.lidar) s->devices.emplace_back("lidar", devices_.lidar->status());
  if (devices_.depth) s->devices.emplace_back("depth", devices_.depth->status());
  if (devices_.imu) s->devices.emplace_back("imu", devices_.imu->status());
  const auto chassis = devices_.chassis->status();
  s->devices.emplace_back("chassis", chassis);
  if (chassis.health == hal::Health::Failed) {
    s->waiting = "底盘故障: " + chassis.detail;
    s->command = {};
  }
  nav::View view = navigation_->view();
  s->costmap = std::move(view.costmap);
  s->path = std::move(view.path);
  if (have_scan_) {
    const Pose2 at = navigation_->map_from_odom() * last_scan_odom_;
    for (const auto& p : last_scan_.hits) s->scan.push_back(at * p.cast<double>());
  }
  if (detector_) {
    for (const auto& c : detector_->occupied()) s->low_obstacles.emplace_back(c.x, c.y);
  }
  s->localization = navigation_->localization();
  s->ground = last_depth_stats_.ground;
  s->time_to_collision = ttc;
  return s;
}

std::shared_ptr<const Snapshot> Robot::snapshot() const {
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  return snapshot_;
}

}  // namespace rdk::runtime
