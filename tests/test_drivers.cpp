// 驱动层和监控页: 协议解析、录包回放、HTTP 写操作的保护。

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "rdk/drivers/replay.hpp"
#include "rdk/drivers/serial.hpp"
#include "rdk/drivers/serial_chassis.hpp"
#include "rdk/drivers/sim.hpp"
#include "rdk/drivers/witmotion.hpp"
#include "rdk/nav_builtin/builtin.hpp"
#include "rdk/runtime/robot.hpp"
#include "rdk/telemetry/dashboard.hpp"
#include "testing.hpp"

namespace {

using namespace std::chrono_literals;

class PseudoTerminal {
 public:
  PseudoTerminal() : fd(posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC)) {
    if (fd >= 0 && grantpt(fd) == 0 && unlockpt(fd) == 0) {
      if (const char* name = ptsname(fd)) slave = name;
    }
  }
  ~PseudoTerminal() { if (fd >= 0) close(fd); }

  std::string drain() const {
    std::string data;
    char buffer[8192];
    for (ssize_t n; (n = read(fd, buffer, sizeof(buffer))) > 0;) data.append(buffer, n);
    return data;
  }

  int fd;
  std::string slave;
};

template <typename Predicate>
bool wait_until(Predicate ready, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!ready()) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

template <typename Interface, typename Sample>
class ManualSensor : public Interface {
 public:
  explicit ManualSensor(rdk::hal::Sink<Sample>& sink) : sink_(sink) {}
  std::string description() const override { return "manual sensor"; }
  rdk::hal::Status status() const override { return {rdk::hal::Health::Ok, ""}; }
  bool start(rdk::hal::Sink<Sample> sink) override {
    sink_ = std::move(sink);
    return true;
  }
  void stop() override {}

 private:
  rdk::hal::Sink<Sample>& sink_;
};

struct ManualChassis : rdk::hal::IChassis {
  std::string description() const override { return "manual chassis"; }
  rdk::hal::Status status() const override { return {rdk::hal::Health::Ok, ""}; }
  bool has_odometry() const override { return true; }
  bool start(rdk::hal::Sink<rdk::WheelOdometry> sink) override {
    wheel = std::move(sink);
    stopped = false;
    return true;
  }
  void stop() override { stopped = true; }
  void command(const rdk::Twist2& cmd) override { commands.push_back(cmd); }
  rdk::hal::Sink<rdk::WheelOdometry> wheel;
  std::vector<rdk::Twist2> commands;
  bool stopped = false;
};

struct FixedNavigation : rdk::nav::INavigation {
  explicit FixedNavigation(const ManualChassis& chassis) : chassis(chassis) {}
  std::string description() const override { return "fixed navigation"; }
  bool start() override { return true; }
  void stop() override {
    zero_before_stop = !chassis.commands.empty() && chassis.commands.back().v == 0 &&
                       chassis.commands.back().w == 0 && !chassis.stopped;
  }
  std::string not_ready(double) const override { return ""; }
  void on_scan(const rdk::LaserScan&, const rdk::Mount&, const rdk::Pose2&) override {}
  void on_odometry(double, const rdk::Pose2&, const rdk::Twist2&) override {}
  void set_obstacles(double, const std::vector<Eigen::Vector2d>&, double) override {}
  void set_goal(const rdk::Pose2&, bool) override {}
  void cancel() override {}
  void set_pose(const rdk::Pose2&, const rdk::Pose2&) override {}
  void forget() override {}
  bool save_map(const std::string&) override { return false; }
  rdk::Twist2 update(double) override { return wanted; }
  rdk::Pose2 map_from_odom() const override { return {}; }
  rdk::nav::Status status() const override { return {}; }
  rdk::nav::Localization localization() const override { return {}; }
  std::optional<rdk::Pose2> goal() const override { return {}; }
  rdk::nav::View view() const override { std::this_thread::sleep_for(view_delay); return {}; }
  const ManualChassis& chassis;
  rdk::Twist2 wanted{0.2, 0.1};
  std::chrono::milliseconds view_delay{0};
  bool zero_before_stop = false;
};

rdk::LaserScan clear_scan(double stamp) {
  rdk::LaserScan scan;
  scan.stamp = stamp;
  scan.angle_min = -1;
  scan.angle_increment = 0.02;
  scan.range_min = 0.05;
  scan.range_max = 5;
  scan.ranges.assign(100, 4);
  return scan;
}

std::vector<std::uint8_t> frame(std::uint8_t type, int a, int b, int c) {
  std::vector<std::uint8_t> f{0x55, type};
  for (int v : {a, b, c, 0}) {
    f.push_back(static_cast<std::uint8_t>(v & 0xff));
    f.push_back(static_cast<std::uint8_t>((v >> 8) & 0xff));
  }
  std::uint8_t sum = 0;
  for (auto byte : f) sum = static_cast<std::uint8_t>(sum + byte);
  f.push_back(sum);
  return f;
}

}  // namespace

TEST(Witmotion, ParsesAcrossChunksAndSkipsGarbage) {
  std::vector<std::uint8_t> stream{0x00, 0x55, 0x13};
  for (const auto& f : {frame(0x51, 0, 0, 2048), frame(0x52, 0, 0, -16384), frame(0x51, 0, 0, 2048)}) {
    stream.insert(stream.end(), f.begin(), f.end());
  }
  auto bad = frame(0x52, 1, 1, 1);
  bad.back() ^= 0x5a;
  stream.insert(stream.end(), bad.begin(), bad.end());
  const auto good = frame(0x52, 16384, 0, 0);
  stream.insert(stream.end(), good.begin(), good.end());
  rdk::drivers::witmotion::Parser p;
  std::vector<rdk::ImuSample> out;
  for (std::size_t i = 0; i < stream.size(); i += 5) {
    const auto part = p.feed(stream.data() + i, std::min<std::size_t>(5, stream.size() - i));
    out.insert(out.end(), part.begin(), part.end());
  }
  ASSERT_TRUE(out.size() == 2);
  EXPECT_NEAR(out[0].accel.z(), 9.80665, 1e-3);
  EXPECT_NEAR(out[0].gyro.z(), -rdk::deg2rad(1000), 1e-3);
  EXPECT_NEAR(out[1].gyro.x(), rdk::deg2rad(1000), 1e-3);
  EXPECT_GE(p.bad_frames(), 1u);
}

TEST(SerialChassis, Protocol) {
  namespace sc = rdk::drivers::serial_chassis;
  const auto line = sc::parse_line("O 0.25 -0.5\r");
  ASSERT_TRUE(line.odometry.has_value());
  EXPECT_NEAR(line.odometry->v, 0.25, 1e-9);
  EXPECT_NEAR(line.odometry->w, -0.5, 1e-9);
  EXPECT_TRUE(sc::parse_line("E motor over current").error.has_value());
  EXPECT_FALSE(sc::parse_line("O nan 1").odometry.has_value());
  EXPECT_FALSE(sc::parse_line("hello").odometry.has_value());
  EXPECT_EQ(sc::format_command({0.1, -0.2}), std::string("V 0.100 -0.200\n"));
}

TEST(SerialPort, PartialProgressDoesNotExtendWriteDeadline) {
  PseudoTerminal pty;
  rdk::drivers::SerialPort serial;
  ASSERT_TRUE(!pty.slave.empty() && serial.open(pty.slave, 115200).empty());
  const std::string data(1024 * 1024, 'x');
  const auto started = std::chrono::steady_clock::now();
  auto write = std::async(std::launch::async, [&] {
    const bool success = serial.write(data.data(), data.size());
    return std::make_pair(success, std::chrono::steady_clock::now() - started);
  });
  std::size_t received = 0;
  char chunk[8192];
  while (std::chrono::steady_clock::now() - started < 250ms &&
         write.wait_for(8ms) != std::future_status::ready) {
    const ssize_t n = read(pty.fd, chunk, sizeof(chunk));
    if (n > 0) received += static_cast<std::size_t>(n);
  }
  const auto [success, elapsed] = write.get();
  EXPECT_FALSE(success);
  EXPECT_GT(received, 0u);
  EXPECT_GE(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count(), 40);
  EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count(), 170);
}

TEST(SerialChassis, WriteFailureLatchesUntilAStopIsSentOnReopen) {
  PseudoTerminal pty;
  ASSERT_TRUE(!pty.slave.empty());
  auto config = rdk::Config::parse("[chassis]\ndriver=serial_text\nodometry=false\nport=" + pty.slave + "\n");
  rdk::drivers::serial_chassis::register_drivers();
  auto devices = rdk::hal::create_devices(config);
  auto& chassis = *devices.chassis;
  ASSERT_TRUE(chassis.start([](rdk::WheelOdometry&&) {}));
  ASSERT_TRUE(wait_until([&] { return chassis.status().health == rdk::hal::Health::Ok; }, 1s));
  chassis.command({0.1, 0});
  std::string wire;
  ASSERT_TRUE(wait_until([&] { wire += pty.drain(); return wire.find("V 0.100 0.000\n") != std::string::npos; }, 1s));
  const int slave = open(pty.slave.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  ASSERT_TRUE(slave >= 0);
  const int paused = tcflow(slave, TCOOFF);
  chassis.command({0.25, 0});
  const auto failed = chassis.status();
  const int resumed = tcflow(slave, TCOON);
  close(slave);
  chassis.command({0.35, 0.1});
  EXPECT_EQ(paused, 0);
  EXPECT_EQ(resumed, 0);
  EXPECT_TRUE(failed.health == rdk::hal::Health::Failed);
  EXPECT_EQ(failed.detail, std::string("串口写入失败"));
  ASSERT_TRUE(wait_until([&] {
    wire += pty.drain();
    return chassis.status().health == rdk::hal::Health::Ok && wire.find("V 0.000 0.000\n") != std::string::npos;
  }, 4s));
  EXPECT_TRUE(wire.find("V 0.350") == std::string::npos);
  chassis.command({0.45, 0});
  EXPECT_TRUE(wait_until([&] { wire += pty.drain(); return wire.find("V 0.450 0.000\n") != std::string::npos; }, 1s));
}

TEST(SerialChassis, ReadDisconnectSendsZeroBeforeRestoringMotion) {
  PseudoTerminal original, replacement;
  ASSERT_TRUE(!original.slave.empty() && !replacement.slave.empty());
  char directory[] = "/tmp/rdk_chassis_XXXXXX";
  ASSERT_TRUE(mkdtemp(directory) != nullptr);
  struct PortLink {
    std::string directory;
    std::string path = directory + "/port";
    ~PortLink() {
      unlink(path.c_str());
      rmdir(directory.c_str());
    }
  } port{directory};
  ASSERT_TRUE(symlink(original.slave.c_str(), port.path.c_str()) == 0);
  rdk::drivers::serial_chassis::register_drivers();
  const auto config = rdk::Config::parse("[chassis]\ndriver=serial_text\nodometry=false\nport=" + port.path + "\n");
  auto devices = rdk::hal::create_devices(config);
  auto& chassis = *devices.chassis;
  ASSERT_TRUE(chassis.start([](rdk::WheelOdometry&&) {}));
  ASSERT_TRUE(wait_until([&] { return chassis.status().health == rdk::hal::Health::Ok; }, 1s));

  close(original.fd);
  original.fd = -1;
  ASSERT_TRUE(wait_until([&] { return chassis.status().health == rdk::hal::Health::Failed; }, 1s));
  EXPECT_EQ(chassis.status().detail, std::string("串口读取失败"));
  chassis.command({0.35, 0.1});
  ASSERT_TRUE(unlink(port.path.c_str()) == 0);
  ASSERT_TRUE(symlink(replacement.slave.c_str(), port.path.c_str()) == 0);
  ASSERT_TRUE(wait_until([&] { return chassis.status().health == rdk::hal::Health::Ok; }, 5s));

  chassis.command({0.45, 0});
  std::string wire;
  const std::string zero = rdk::drivers::serial_chassis::format_command({});
  const std::string motion = rdk::drivers::serial_chassis::format_command({0.45, 0});
  ASSERT_TRUE(wait_until([&] { wire += replacement.drain(); return wire.find(motion) != std::string::npos; }, 1s));
  EXPECT_EQ(wire, zero + zero + motion);
}

TEST(Replay, RoundTrip) {
  namespace rp = rdk::drivers::replay;
  const std::string path = "/tmp/rdk_test.rdklog";
  {
    auto w = rp::LogWriter::open(path);
    ASSERT_TRUE(w != nullptr);
    rdk::LaserScan s;
    s.stamp = 1.5;
    s.ranges = {1.f, 2.f, 3.f};
    w->write(s);
    rdk::DepthImage d;
    d.stamp = 1.6;
    d.camera = {2, 1, 100, 100, 1, 0.5};
    d.depth = {0.f, 1.234f};
    w->write(d);
    w->write(rdk::WheelOdometry{1.7, {0.3, 0.1}});
  }
  auto r = rp::LogReader::open(path);
  ASSERT_TRUE(r != nullptr);
  rp::LogReader::Record rec;
  ASSERT_TRUE(r->next(rec));
  EXPECT_EQ(rec.scan.ranges.size(), 3u);
  ASSERT_TRUE(r->next(rec));
  EXPECT_NEAR(rec.depth.depth[1], 1.234, 1e-3);
  ASSERT_TRUE(r->next(rec));
  EXPECT_NEAR(rec.wheel.twist.v, 0.3, 1e-9);
  EXPECT_FALSE(r->next(rec));
  std::remove(path.c_str());
}

TEST(Sim, StopAndDestructionWaitForInFlightFrames) {
  const auto config = rdk::Config::parse("");
  for (int i = 0; i < 6; ++i) {
    auto world = std::make_shared<rdk::drivers::sim::World>(config);
    auto devices = rdk::drivers::sim::make_devices(world, false);
    std::promise<void> entered, release, stopping;
    auto finish = release.get_future();
    ASSERT_TRUE(devices.lidar->start([&](rdk::LaserScan&&) {
      entered.set_value();
      finish.wait();
    }));
    auto advance = std::async(std::launch::async, [&] { world->advance(0.005); });
    const auto arrived = entered.get_future().wait_for(1s);
    auto stop = std::async(std::launch::async, [&] {
      stopping.set_value();
      if (i % 2 == 0) {
        devices.lidar->stop();
        devices.lidar->stop();
      }
      devices.lidar.reset();
    });
    stopping.get_future().wait();
    EXPECT_TRUE(arrived == std::future_status::ready);
    EXPECT_TRUE(stop.wait_for(25ms) == std::future_status::timeout);
    release.set_value();
    stop.get();
    advance.get();
    world->advance(0.2);
  }
}

TEST(Sim, ChassisSendsFinalZeroAfterInFlightWheelCallback) {
  auto world = std::make_shared<rdk::drivers::sim::World>(rdk::Config::parse(""));
  auto devices = rdk::drivers::sim::make_devices(world, false);
  std::promise<void> entered, release, stopping;
  auto finish = release.get_future();
  ASSERT_TRUE(devices.chassis->start([&](rdk::WheelOdometry&&) {
    entered.set_value();
    finish.wait();
    devices.chassis->command({0.5, 0});
  }));
  auto advance = std::async(std::launch::async, [&] { world->advance(0.005); });
  const auto arrived = entered.get_future().wait_for(1s);
  auto stop = std::async(std::launch::async, [&] {
    stopping.set_value();
    devices.chassis->stop();
  });
  stopping.get_future().wait();
  EXPECT_TRUE(arrived == std::future_status::ready);
  EXPECT_TRUE(stop.wait_for(25ms) == std::future_status::timeout);
  release.set_value();
  stop.get();
  advance.get();
  world->advance(0.05);
  EXPECT_EQ(world->truth_speed(), 0.0);
}

TEST(Sim, WheelCallbackCanStopItsOwnChassis) {
  auto world = std::make_shared<rdk::drivers::sim::World>(rdk::Config::parse(""));
  auto devices = rdk::drivers::sim::make_devices(world, false);
  int calls = 0;
  ASSERT_TRUE(devices.chassis->start([&](rdk::WheelOdometry&&) {
    ++calls;
    devices.chassis->stop();
    devices.chassis->command({0.5, 0});
  }));
  world->advance(0.05);
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(world->truth_speed(), 0.0);
  EXPECT_TRUE(devices.chassis->status().health == rdk::hal::Health::Stopped);
}

TEST(Sim, DestructionClosesTheGateForAnAlreadyProducedFrame) {
  const auto config = rdk::Config::parse("");
  auto world = std::make_shared<rdk::drivers::sim::World>(config);
  auto devices = rdk::drivers::sim::make_devices(world, false);
  std::promise<void> entered, release;
  auto finish = release.get_future();
  int delivered = 0;
  ASSERT_TRUE(devices.imu->start([&](rdk::ImuSample&&) {
    entered.set_value();
    finish.wait();
  }));
  ASSERT_TRUE(devices.depth->start([&](rdk::DepthImage&&) { ++delivered; }));
  auto advance = std::async(std::launch::async, [&] { world->advance(0.005); });
  const auto arrived = entered.get_future().wait_for(1s);
  devices.depth.reset();
  release.set_value();
  advance.get();
  EXPECT_TRUE(arrived == std::future_status::ready);
  EXPECT_EQ(delivered, 0);
}

TEST(Runtime, OnlyAlignedPrimaryDepthWithEnoughCoverageRefreshesWatchdog) {
  const auto config = rdk::Config::parse("[robot]\ndepth_timeout=0.125\ndepth_min_valid_fraction=0.10\n");
  using namespace rdk;
  hal::Sink<LaserScan> lidar;
  hal::Sink<DepthImage> depth, aux;
  hal::Devices devices;
  devices.lidar = std::make_unique<ManualSensor<hal::ILidar, LaserScan>>(lidar);
  devices.depth = std::make_unique<ManualSensor<hal::IDepthCamera, DepthImage>>(depth);
  devices.depth_aux = std::make_unique<ManualSensor<hal::IDepthCamera, DepthImage>>(aux);
  auto chassis = std::make_unique<ManualChassis>();
  auto* base = chassis.get();
  devices.chassis = std::move(chassis);
  auto navigation = std::make_unique<FixedNavigation>(*base);
  auto* nav = navigation.get();
  auto robot = std::make_unique<runtime::Robot>(config, std::move(devices), std::move(navigation));
  ASSERT_TRUE(robot->start());

  auto image = [](double stamp, float metres) {
    return DepthImage{stamp, {10, 10, 20, 20, 5, 5}, std::vector<float>(100, metres)};
  };
  auto tick = [&](double now, DepthImage sample) {
    base->wheel({now, {}});
    lidar(clear_scan(now));
    depth(std::move(sample));
    aux(image(now, 2.f));
    robot->step(now);
  };
  tick(100, image(100, 2.f));
  ASSERT_TRUE(base->commands.back().v > 0);
  tick(100.0625, image(100.0625, 0));
  EXPECT_GT(base->commands.back().v, 0.0);
  tick(100.1875, image(100.1875, 0));
  auto stopped = [&] {
    EXPECT_EQ(base->commands.back().v, 0.0);
    EXPECT_EQ(base->commands.back().w, 0.0);
    EXPECT_EQ(robot->snapshot()->waiting, std::string("深度相机没有有效数据"));
  };
  stopped();
  auto sparse = image(100.25, 0);
  sparse.depth.front() = 2.f;
  tick(100.25, std::move(sparse));
  stopped();
  auto malformed = image(100.3125, 2.f);
  malformed.depth.pop_back();
  tick(100.3125, std::move(malformed));
  stopped();
  tick(100.375, image(101, 2.f));
  stopped();
  auto invalid_intrinsic = image(100.4375, 2.f);
  invalid_intrinsic.camera.cx = std::numeric_limits<double>::infinity();
  tick(100.4375, std::move(invalid_intrinsic));
  stopped();
  tick(100.5, image(100.5, 2.f));
  EXPECT_GT(base->commands.back().v, 0.0);

  nav->wanted.w = std::numeric_limits<double>::infinity();
  nav->view_delay = 20ms;
  tick(100.5625, image(100.5625, 2.f));
  EXPECT_EQ(base->commands.back().w, 0.0);
  EXPECT_EQ(robot->snapshot()->waiting, std::string("导航速度无效"));
  EXPECT_GE(robot->snapshot()->step_ms, 20.0);
  nav->wanted.w = 0.1;
  tick(100.625, image(100.625, 2.f));
  ASSERT_TRUE(base->commands.back().v > 0);
  robot->stop();
  EXPECT_TRUE(nav->zero_before_stop);
  EXPECT_TRUE(base->stopped);
  const auto count = base->commands.size();
  robot->step(101);
  robot->stop();
  EXPECT_EQ(base->commands.size(), count);
  robot.reset();
  // The test drivers deliberately retain their old sinks even after destruction.
  lidar(clear_scan(101));
  depth(image(101, 2.f));
  aux(image(101, 2.f));
}

TEST(Runtime, ObserverStopWaitsForStepBoundaryAndRetiresOldSinks) {
  using namespace rdk;
  const auto config = Config::parse("[robot]\nlow_obstacle=false\n");
  hal::Sink<LaserScan> lidar;
  hal::Devices devices;
  devices.lidar = std::make_unique<ManualSensor<hal::ILidar, LaserScan>>(lidar);
  auto chassis = std::make_unique<ManualChassis>();
  auto* base = chassis.get();
  auto navigation = std::make_unique<FixedNavigation>(*base);
  auto* nav = navigation.get();
  devices.chassis = std::move(chassis);
  runtime::Robot robot(config, std::move(devices), std::move(navigation));

  struct Observer : runtime::IInputObserver {
    Observer(runtime::Robot& robot, const ManualChassis& chassis) : robot(robot), chassis(chassis) {}
    void on_scan(const LaserScan&) override {
      if (++scans != 1) return;
      robot.stop();
      stop_deferred = !chassis.stopped && chassis.commands.empty();
    }
    runtime::Robot& robot;
    const ManualChassis& chassis;
    int scans = 0;
    bool stop_deferred = false;
  } observer(robot, *base);
  robot.set_observer(&observer);
  ASSERT_TRUE(robot.start());
  const auto old_lidar = lidar;
  lidar(clear_scan(100));
  base->wheel({100, {}});
  robot.step(100);
  EXPECT_TRUE(observer.stop_deferred);
  EXPECT_TRUE(base->stopped);
  EXPECT_TRUE(nav->zero_before_stop);
  EXPECT_EQ(base->commands.size(), 1u);
  EXPECT_EQ(robot.snapshot()->command.v, 0.0);

  ASSERT_TRUE(robot.start());
  old_lidar(clear_scan(101));
  robot.step(101);
  EXPECT_EQ(observer.scans, 1);
  lidar(clear_scan(101.05));
  base->wheel({101.05, {}});
  robot.step(101.05);
  EXPECT_EQ(observer.scans, 2);
  EXPECT_GT(base->commands.back().v, 0.0);
}

TEST(Builtin, StopsOnLostScanMatchingAndReplansOnRecovery) {
  const auto config = rdk::Config::parse("[navigator]\nreplan_period=100\n[slam]\nlost_after=3\n");
  rdk::nav_builtin::register_navigation();
  auto navigation = rdk::nav::create_navigation(config);
  ASSERT_TRUE(navigation->start());
  auto feed = [&](double now, bool good) {
    auto scan = clear_scan(now);
    if (!good) scan.ranges.assign(scan.ranges.size(), 0);
    navigation->on_scan(scan, {}, {});
    navigation->on_odometry(now, {}, {});
    return navigation->update(now);
  };
  navigation->set_goal({2, 0, 0}, false);
  EXPECT_GT(feed(100, true).v, 0.0);
  ASSERT_TRUE(!navigation->view().path.empty());
  EXPECT_GT(feed(100.2, false).v, 0.0);
  EXPECT_GT(feed(100.4, false).v, 0.0);
  const auto stopped = feed(100.6, false);
  EXPECT_EQ(stopped.v, 0.0);
  EXPECT_EQ(stopped.w, 0.0);
  EXPECT_FALSE(navigation->not_ready(100.6).empty());
  EXPECT_FALSE(navigation->localization().tracking);
  EXPECT_TRUE(navigation->view().path.empty());
  EXPECT_TRUE(navigation->goal().has_value());
  EXPECT_GT(feed(100.65, true).v, 0.0);
  EXPECT_TRUE(navigation->not_ready(100.65).empty());
  EXPECT_TRUE(navigation->localization().tracking);
  EXPECT_TRUE(navigation->view().path.size() >= 2);
}

TEST(Builtin, ReusesIdenticalCostmapAndInvalidatesContentAndGeometry) {
  const auto config = rdk::Config::parse("[robot]\nscan_persistence=1\n[costmap]\nwindow=6\n");
  rdk::nav_builtin::register_navigation();
  auto navigation = rdk::nav::create_navigation(config);
  ASSERT_TRUE(navigation->start());
  navigation->on_scan(clear_scan(100), {}, {});
  navigation->on_odometry(100, {}, {});
  const auto initial = navigation->view().costmap;
  ASSERT_TRUE(initial != nullptr);
  navigation->on_odometry(100.2, {}, {});
  EXPECT_TRUE(navigation->view().costmap == initial);
  const auto initial_data = initial->data;
  navigation->set_obstacles(100.4, {{1.01, 0.01}}, 0.1);
  navigation->on_odometry(100.4, {}, {});
  const auto dynamic = navigation->view().costmap;
  ASSERT_TRUE(dynamic != initial);
  EXPECT_EQ(dynamic->at(dynamic->col(1.02), dynamic->row(0.02)), rdk::nav::kLethal);
  navigation->set_obstacles(100.6, {{1.01, 0.01}}, 0.1);
  navigation->on_odometry(100.6, {}, {});
  EXPECT_TRUE(navigation->view().costmap == dynamic);
  navigation->set_obstacles(100.8, {}, 0.1);
  navigation->on_odometry(100.8, {}, {});
  const auto cleared = navigation->view().costmap;
  EXPECT_TRUE(cleared->data == initial_data);
  EXPECT_TRUE(initial->data == initial_data);
  navigation->on_odometry(101, {0.3, 0, 0}, {});
  const auto shifted = navigation->view().costmap;
  EXPECT_TRUE(shifted != cleared);
  EXPECT_GT(shifted->origin_x, cleared->origin_x);
  navigation->on_odometry(101.5, {0.3, 0, 0}, {});
  EXPECT_TRUE(navigation->view().costmap != shifted);
}

TEST(Builtin, StaticMapVersionInvalidatesAnUnchangedWindow) {
  const auto config = rdk::Config::parse(
      "[slam]\nkeyframe_distance=0.001\n[costmap]\nresolution=10\nwindow=20\n");
  rdk::nav_builtin::register_navigation();
  auto navigation = rdk::nav::create_navigation(config);
  ASSERT_TRUE(navigation->start());
  const rdk::Pose2 first{5, 5, 0}, moved{5.02, 5, 0};
  navigation->on_scan(clear_scan(100), {}, first);
  navigation->on_odometry(100, first, {});
  const auto initial = navigation->view().costmap;
  ASSERT_TRUE(initial != nullptr);
  ASSERT_TRUE(navigation->localization().keyframes == 1);
  navigation->on_scan(clear_scan(100.2), {}, moved);
  navigation->on_odometry(100.2, moved, {});
  const auto updated = navigation->view().costmap;
  EXPECT_EQ(navigation->localization().keyframes, 2);
  EXPECT_EQ(updated->origin_x, initial->origin_x);
  EXPECT_EQ(updated->origin_y, initial->origin_y);
  EXPECT_EQ(updated->width, initial->width);
  EXPECT_EQ(updated->height, initial->height);
  EXPECT_TRUE(updated != initial);
}

TEST(Dashboard, WritesNeedHeaderAndLocalHost) {
  const rdk::Config config = rdk::Config::parse(
      "[robot]\nlow_obstacle = false\n[lidar]\ndriver = sim\n[chassis]\ndriver = sim\n");
  auto world = std::make_shared<rdk::drivers::sim::World>(config);
  auto devices = rdk::drivers::sim::make_devices(world, false);
  devices.depth.reset();
  rdk::nav_builtin::register_navigation();
  rdk::runtime::Robot robot(config, std::move(devices), rdk::nav::create_navigation(config));
  ASSERT_TRUE(robot.start());
  rdk::telemetry::Dashboard dash(robot, {});
  auto status = [&](const std::string& request) { return dash.handle(request).substr(9, 3); };
  EXPECT_EQ(status("POST /goal?x=1&y=0 HTTP/1.1\r\nHost: 127.0.0.1:8080\r\n\r\n"), std::string("403"));
  EXPECT_EQ(status("POST /goal?x=1&y=0 HTTP/1.1\r\nHost: evil.example\r\nX-RDK: 1\r\n\r\n"), std::string("403"));
  EXPECT_EQ(status("POST /goal?x=abc HTTP/1.1\r\nHost: localhost\r\nX-RDK: 1\r\n\r\n"), std::string("400"));
  EXPECT_EQ(status("POST /goal?x=1&y=0 HTTP/1.1\r\nHost: localhost\r\nX-RDK: 1\r\n\r\n"), std::string("200"));
  for (int i = 0; i < 100; ++i) {
    world->advance(0.05);
    robot.step(world->time());
  }
  EXPECT_TRUE(robot.snapshot()->goal.has_value());
  EXPECT_TRUE(dash.handle("GET /state HTTP/1.1\r\nHost: localhost\r\n\r\n").find("\"pose\"") != std::string::npos);
}

RDK_TEST_MAIN()
