// 驱动层和监控页: 协议解析、录包回放、HTTP 写操作的保护。

#include <cstdio>
#include <string>
#include <vector>

#include "rdk/drivers/replay.hpp"
#include "rdk/drivers/serial_chassis.hpp"
#include "rdk/drivers/sim.hpp"
#include "rdk/drivers/witmotion.hpp"
#include "rdk/nav_builtin/builtin.hpp"
#include "rdk/runtime/robot.hpp"
#include "rdk/telemetry/dashboard.hpp"
#include "testing.hpp"

namespace {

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
  EXPECT_EQ(status("POST /explore HTTP/1.1\r\nHost: localhost\r\nX-RDK: 1\r\n\r\n"), std::string("200"));
  world->advance(0.05);
  robot.step(world->time());
  EXPECT_TRUE(robot.snapshot()->explore.mode == rdk::runtime::AutoMode::Explore);
  EXPECT_EQ(status("POST /patrol HTTP/1.1\r\nHost: localhost\r\nX-RDK: 1\r\n\r\n"), std::string("200"));
  world->advance(0.05);
  robot.step(world->time());
  EXPECT_TRUE(robot.snapshot()->explore.mode == rdk::runtime::AutoMode::Patrol);
  // 手动下目标自动覆盖退出自动模式
  EXPECT_EQ(status("POST /goal?x=1&y=0 HTTP/1.1\r\nHost: localhost\r\nX-RDK: 1\r\n\r\n"), std::string("200"));
  world->advance(0.05);
  robot.step(world->time());
  EXPECT_TRUE(robot.snapshot()->explore.mode == rdk::runtime::AutoMode::Off);
}

RDK_TEST_MAIN()
