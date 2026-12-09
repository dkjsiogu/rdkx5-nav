#include "rdk/drivers/sim.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "rdk/common/log.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::drivers::sim {

double Box::distance(double px, double py) const {
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double lx = c * (px - x) + s * (py - y), ly = -s * (px - x) + c * (py - y);
  return std::hypot(std::max(std::abs(lx) - sx / 2, 0.0), std::max(std::abs(ly) - sy / 2, 0.0));
}

World::World(const Config& config, double start_time) : time_(start_time) {
  const Section w = config.section("world");
  const auto start = w.list("start", {0, 0, 0}), goal = w.list("goal", {3, 0, 0});
  start_ = {start.at(0), start.at(1), deg2rad(start.size() > 2 ? start[2] : 0)};
  goal_ = {goal.at(0), goal.at(1), deg2rad(goal.size() > 2 ? goal[2] : 0)};
  const auto points = w.list("waypoints");
  if (points.size() % 2) throw ConfigError("[world] waypoints 要成对: x y x y ...");
  for (std::size_t i = 0; i + 1 < points.size(); i += 2) waypoints_.push_back({points[i], points[i + 1], 0});
  if (waypoints_.empty()) waypoints_.push_back(goal_);
  goal_ = waypoints_.back();
  for (const auto& name : config.sections("box.")) {
    const Section s = config.section(name);
    const auto pos = s.list("pos"), size = s.list("size");
    if (pos.size() != 2 || size.size() != 2) throw ConfigError("[" + name + "] 要有 pos = x y 和 size = sx sy");
    boxes_.push_back({name.substr(4), pos[0], pos[1], size[0], size[1], s.num("height", 0.5), s.num("z0", 0),
                      deg2rad(s.num("yaw", 0))});
  }
  const auto room = w.list("room");
  if (!room.empty()) {
    if (room.size() != 5) throw ConfigError("[world] room = x0 x1 y0 y1 高");
    const double x0 = room[0], x1 = room[1], y0 = room[2], y1 = room[3], h = room[4], t = 0.05;
    const double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, wx = x1 - x0, wy = y1 - y0;
    boxes_.push_back({"wall_s", cx, y0 - t / 2, wx + 2 * t, t, h, 0, 0});
    boxes_.push_back({"wall_n", cx, y1 + t / 2, wx + 2 * t, t, h, 0, 0});
    boxes_.push_back({"wall_w", x0 - t / 2, cy, t, wy, h, 0, 0});
    boxes_.push_back({"wall_e", x1 + t / 2, cy, t, wy, h, 0, 0});
  }
  lidar_mount_ = hal::read_mount(config, "lidar");
  depth_mount_ = hal::read_mount(config, "depth");
  imu_mount_ = hal::read_mount(config, "imu");
  const Section s = config.section("sim");
  radius_ = s.num("robot_radius", 0.18);
  robot_height_ = s.num("robot_height", 0.40);
  clearance_ = s.num("ground_clearance", 0.012);
  has_odometry_ = s.flag("wheel_odometry", true);
  pitch_error_ = deg2rad(s.num("camera_pitch_error_deg", 0.6));
  pitch_per_accel_ = deg2rad(s.num("pitch_deg_per_mps2", 0.8));
  depth_sigma0_ = s.num("depth_sigma0", 0.001);
  depth_sigma2_ = s.num("depth_sigma2", 0.0025);
  depth_dropout_ = s.num("depth_dropout", 0.01);
  odom_scale_ = s.num("odom_scale_error", 0.02);
  gyro_bias_ = s.num("gyro_bias", 0.008);
  lidar_noise_ = s.num("lidar_noise", 0.01);
  depth_width_ = s.integer("depth_width", 320);
  depth_height_ = s.integer("depth_height", 240);
  beams_ = s.integer("lidar_beams", 400);
  lidar_period_ = 1.0 / s.num("lidar_rate", 10);
  depth_period_ = 1.0 / s.num("depth_rate", 10);
  rng_.seed(static_cast<unsigned>(s.integer("seed", 1)));
  pose_ = start_;
  next_lidar_ = next_depth_ = next_imu_ = next_wheel_ = time_;
}

World::~World() { shutdown(); }

double World::time() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return time_;
}
Pose2 World::truth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return pose_;
}
double World::truth_speed() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return velocity_.v;
}
std::vector<std::string> World::collisions() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return collisions_;
}

void World::command(const Twist2& velocity) {
  std::lock_guard<std::mutex> lock(mutex_);
  command_ = velocity;
  command_time_ = time_;
}

template <typename T>
void World::replace_sink(std::shared_ptr<Delivery<T>>& slot, hal::Sink<T> sink) {
  auto next = sink ? std::make_shared<Delivery<T>>(std::move(sink)) : nullptr;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    slot.swap(next);
  }
  if (next) next->gate.close();
}

void World::set_lidar_sink(hal::Sink<LaserScan> sink) {
  replace_sink(lidar_sink_, std::move(sink));
}
void World::set_depth_sink(hal::Sink<DepthImage> sink) {
  replace_sink(depth_sink_, std::move(sink));
}
void World::set_imu_sink(hal::Sink<ImuSample> sink) {
  replace_sink(imu_sink_, std::move(sink));
}
void World::set_wheel_sink(hal::Sink<WheelOdometry> sink) {
  replace_sink(wheel_sink_, std::move(sink));
}

void World::stop_chassis(std::function<void()> on_stopped) {
  std::shared_ptr<Delivery<WheelOdometry>> wheel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    wheel = wheel_sink_;
  }
  auto stop = [this, expected = wheel.get(), on_stopped = std::move(on_stopped)] {
    std::lock_guard<std::mutex> lock(mutex_);
    if (wheel_sink_.get() == expected) {
      wheel_sink_.reset();
      command_ = {};
      command_time_ = time_;
    }
    on_stopped();
  };
  if (wheel) {
    wheel->gate.close(std::move(stop));
  } else {
    stop();
  }
}

const Box* World::collision(double x, double y) const {
  for (const auto& b : boxes_) {
    if (b.z0 >= robot_height_ || b.z0 + b.h <= clearance_) continue;
    if (b.distance(x, y) < radius_) return &b;
  }
  return nullptr;
}

void World::integrate(double dt) {
  Twist2 want = command_;
  if (time_ - command_time_ > 0.3) want = {};  // 底盘看门狗
  const double dv = std::clamp(want.v - velocity_.v, -0.8 * dt, 0.8 * dt);
  accel_ += std::min(1.0, dt / 0.1) * (dv / dt - accel_);
  velocity_.v += dv;
  velocity_.w += std::clamp(want.w - velocity_.w, -2.5 * dt, 2.5 * dt);
  Pose2 next = pose_ * Pose2{velocity_.v * dt, 0, velocity_.w * dt};
  if (const Box* hit = collision(next.x, next.y)) {
    if (touching_ != hit->name) {
      collisions_.push_back(hit->name);
      touching_ = hit->name;
      RDK_ERROR("sim", "碰撞: %s", hit->name.c_str());
    }
    velocity_.v = 0;
    pose_.theta = next.theta;
  } else {
    if (velocity_.v != 0) touching_.clear();
    pose_ = next;
  }
}

double World::raycast(const Eigen::Vector3d& o, const Eigen::Vector3d& d, bool floor) const {
  double best = std::numeric_limits<double>::infinity();
  if (floor && d.z() < -1e-9) best = -o.z() / d.z();
  for (const auto& b : boxes_) {
    const double c = std::cos(b.yaw), s = std::sin(b.yaw);
    const double ox = o.x() - b.x, oy = o.y() - b.y;
    const double lo[3] = {c * ox + s * oy, -s * ox + c * oy, o.z()};
    const double ld[3] = {c * d.x() + s * d.y(), -s * d.x() + c * d.y(), d.z()};
    const double mins[3] = {-b.sx / 2, -b.sy / 2, b.z0}, maxs[3] = {b.sx / 2, b.sy / 2, b.z0 + b.h};
    double t0 = 0, t1 = best;
    for (int a = 0; a < 3 && t0 <= t1; ++a) {
      const double inv = 1.0 / (std::abs(ld[a]) < 1e-12 ? 1e-12 : ld[a]);
      double ta = (mins[a] - lo[a]) * inv, tb = (maxs[a] - lo[a]) * inv;
      if (ta > tb) std::swap(ta, tb);
      t0 = std::max(t0, ta);
      t1 = std::min(t1, tb);
    }
    if (t0 <= t1 && t0 > 0) best = std::min(best, t0);
  }
  return best;
}

LaserScan World::render_scan() {
  const Eigen::Isometry3d t = pose_.to3d() * lidar_mount_.transform();
  LaserScan scan;
  scan.stamp = time_;
  scan.angle_min = -M_PI;
  scan.angle_increment = 2 * M_PI / beams_;
  scan.range_min = 0.05;
  scan.range_max = 12.0;
  scan.ranges.resize(beams_);
  for (int i = 0; i < beams_; ++i) {
    const double a = scan.angle_min + i * scan.angle_increment;
    const Eigen::Vector3d d = t.linear() * Eigen::Vector3d(std::cos(a), std::sin(a), 0);
    double r = raycast(t.translation(), d, false) + gauss() * lidar_noise_;
    scan.ranges[i] = std::isfinite(r) && r >= scan.range_min && r <= scan.range_max ? static_cast<float>(r) : 0.f;
  }
  return scan;
}

DepthImage World::render_depth() {
  DepthImage image;
  image.stamp = time_;
  CameraModel& k = image.camera;
  k.width = depth_width_;
  k.height = depth_height_;
  k.fx = depth_width_ / 2.0 / std::tan(deg2rad(58.4) / 2);  // Astra Pro 深度视场
  k.fy = depth_height_ / 2.0 / std::tan(deg2rad(45.5) / 2);
  k.cx = (depth_width_ - 1) / 2.0;
  k.cy = (depth_height_ - 1) / 2.0;
  // 实际安装角和配置差一点, 加上随加速度的点头 (绕相机位置, 正 = 低头)
  Mount real = depth_mount_;
  real.pitch += pitch_error_ - pitch_per_accel_ * accel_;
  const Eigen::Isometry3d t = pose_.to3d() * optical_from_mount(real);
  image.depth.assign(static_cast<std::size_t>(k.width) * k.height, 0.f);
  if (depth_blank_) return image;
  std::uniform_real_distribution<double> uniform(0, 1);
  for (int v = 0; v < k.height; ++v) {
    for (int u = 0; u < k.width; ++u) {
      const Eigen::Vector3d d = t.linear() * Eigen::Vector3d((u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0);
      const double z = raycast(t.translation(), d, true);  // 光学系 z 分量为 1, 参数就是深度
      if (!std::isfinite(z) || z < 0.6 || z > 8.0 || uniform(rng_) < depth_dropout_) continue;
      const double noisy = z + gauss() * (depth_sigma0_ + depth_sigma2_ * z * z);
      image.depth[static_cast<std::size_t>(v) * k.width + u] = static_cast<float>(std::round(noisy * 1000) / 1000);
    }
  }
  return image;
}

void World::advance(double dt) {
  constexpr double kStep = 0.005;
  const int steps = std::max(1, static_cast<int>(std::ceil(dt / kStep - 1e-9)));
  const double h = dt / steps;
  for (int n = 0; n < steps; ++n) {
    LaserScan scan;
    DepthImage depth;
    ImuSample imu;
    WheelOdometry wheel;
    std::shared_ptr<Delivery<LaserScan>> lidar_sink;
    std::shared_ptr<Delivery<DepthImage>> depth_sink;
    std::shared_ptr<Delivery<ImuSample>> imu_sink;
    std::shared_ptr<Delivery<WheelOdometry>> wheel_sink;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      integrate(h);
      time_ += h;
      if (imu_sink_ && time_ >= next_imu_) {
        next_imu_ += imu_period_;
        const Eigen::Matrix3d to_imu = imu_mount_.transform().linear().transpose();
        imu.stamp = time_;
        imu.gyro = to_imu * Eigen::Vector3d(0.004 * gauss(), 0.004 * gauss(), velocity_.w + gyro_bias_ + 0.004 * gauss());
        imu.accel = to_imu * Eigen::Vector3d(accel_ + 0.05 * gauss(), velocity_.v * velocity_.w, 9.81 + 0.05 * gauss());
        imu_sink = imu_sink_;
      }
      if (wheel_sink_ && has_odometry_ && time_ >= next_wheel_) {
        next_wheel_ += wheel_period_;
        wheel.stamp = time_;
        wheel.twist.v = velocity_.v * (1 + odom_scale_) + (velocity_.v != 0 ? 0.003 * gauss() : 0);
        wheel.twist.w = velocity_.w * (1 + odom_scale_) + (velocity_.w != 0 ? 0.01 * gauss() : 0);
        wheel_sink = wheel_sink_;
      }
      if (lidar_sink_ && time_ >= next_lidar_) {
        next_lidar_ += lidar_period_;
        scan = render_scan();
        lidar_sink = lidar_sink_;
      }
      if (depth_sink_ && time_ >= next_depth_) {
        next_depth_ += depth_period_;
        if (!depth_failed_) {
          depth = render_depth();
          depth_sink = depth_sink_;
        }
      }
    }
    if (imu_sink) imu_sink->send(std::move(imu));
    if (wheel_sink) wheel_sink->send(std::move(wheel));
    if (lidar_sink) lidar_sink->send(std::move(scan));
    if (depth_sink) depth_sink->send(std::move(depth));
  }
}

void World::run_realtime() {
  if (running_.exchange(true)) return;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double offset = hal::steady_now() - time_;
    time_ += offset;
    next_lidar_ += offset;
    next_depth_ += offset;
    next_imu_ += offset;
    next_wheel_ += offset;
    command_time_ += offset;
  }
  thread_ = std::thread([this] {
    while (running_) {
      const double behind = hal::steady_now() - time();
      if (behind > 0.005) advance(std::min(behind, 0.05));
      else std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
}

void World::shutdown() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
}

std::shared_ptr<World> World::shared(const Config& config) {
  static std::mutex mutex;
  static std::weak_ptr<World> existing;
  std::lock_guard<std::mutex> lock(mutex);
  auto world = existing.lock();
  if (!world) {
    world = std::make_shared<World>(config);
    existing = world;
  }
  return world;
}

}  // namespace rdk::drivers::sim
