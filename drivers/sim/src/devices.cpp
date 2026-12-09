#include "rdk/drivers/sim.hpp"

namespace rdk::drivers::sim {
namespace {

class SimDevice {
 protected:
  SimDevice(std::shared_ptr<World> world, bool realtime) : world_(std::move(world)), realtime_(realtime) {}
  void begin() {
    started_ = true;
    if (realtime_) world_->run_realtime();
  }
  hal::Status state() const { return {started_ ? hal::Health::Ok : hal::Health::Stopped, ""}; }
  std::shared_ptr<World> world_;
  bool realtime_;
  std::atomic<bool> started_{false};
};

class Lidar : public hal::ILidar, private SimDevice {
 public:
  Lidar(std::shared_ptr<World> w, bool realtime) : SimDevice(std::move(w), realtime) {}
  ~Lidar() override { stop(); }
  std::string description() const override { return "仿真雷达"; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<LaserScan> sink) override {
    world_->set_lidar_sink(std::move(sink));
    begin();
    return true;
  }
  void stop() override {
    if (!started_) return;
    world_->set_lidar_sink(nullptr);
    started_ = false;
  }
};

class Depth : public hal::IDepthCamera, private SimDevice {
 public:
  Depth(std::shared_ptr<World> w, bool realtime) : SimDevice(std::move(w), realtime) {}
  ~Depth() override { stop(); }
  std::string description() const override { return "仿真深度相机"; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<DepthImage> sink) override {
    world_->set_depth_sink(std::move(sink));
    begin();
    return true;
  }
  void stop() override {
    if (!started_) return;
    world_->set_depth_sink(nullptr);
    started_ = false;
  }
};

class Imu : public hal::IImu, private SimDevice {
 public:
  Imu(std::shared_ptr<World> w, bool realtime) : SimDevice(std::move(w), realtime) {}
  ~Imu() override { stop(); }
  std::string description() const override { return "仿真 IMU"; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<ImuSample> sink) override {
    world_->set_imu_sink(std::move(sink));
    begin();
    return true;
  }
  void stop() override {
    if (!started_) return;
    world_->set_imu_sink(nullptr);
    started_ = false;
  }
};

class Chassis : public hal::IChassis, private SimDevice {
 public:
  Chassis(std::shared_ptr<World> w, bool realtime) : SimDevice(std::move(w), realtime) {}
  ~Chassis() override { stop(); }
  std::string description() const override { return "仿真差速底盘"; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<WheelOdometry> sink) override {
    begin();
    world_->set_wheel_sink(std::move(sink));
    return true;
  }
  bool has_odometry() const override { return world_->has_odometry(); }
  void command(const Twist2& velocity) override { world_->command(velocity); }
  void stop() override {
    if (!started_) return;
    world_->stop_chassis([this] { started_ = false; });
  }
};

}  // namespace

hal::Devices make_devices(const std::shared_ptr<World>& world, bool realtime) {
  hal::Devices d;
  d.lidar = std::make_unique<Lidar>(world, realtime);
  d.depth = std::make_unique<Depth>(world, realtime);
  d.imu = std::make_unique<Imu>(world, realtime);
  d.chassis = std::make_unique<Chassis>(world, realtime);
  return d;
}

void register_drivers() {
  hal::Registry<hal::ILidar>::instance().add("sim", [](const Section&, const Config& c) -> std::unique_ptr<hal::ILidar> {
    return std::make_unique<Lidar>(World::shared(c), true);
  });
  hal::Registry<hal::IDepthCamera>::instance().add(
      "sim", [](const Section&, const Config& c) -> std::unique_ptr<hal::IDepthCamera> {
        return std::make_unique<Depth>(World::shared(c), true);
      });
  hal::Registry<hal::IImu>::instance().add("sim", [](const Section&, const Config& c) -> std::unique_ptr<hal::IImu> {
    return std::make_unique<Imu>(World::shared(c), true);
  });
  hal::Registry<hal::IChassis>::instance().add(
      "sim", [](const Section&, const Config& c) -> std::unique_ptr<hal::IChassis> {
        return std::make_unique<Chassis>(World::shared(c), true);
      });
}

}  // namespace rdk::drivers::sim
