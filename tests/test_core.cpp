// 公共层、接口层、里程计滤波。

#include <algorithm>
#include <cmath>
#include <random>
#include <string>

#include "rdk/common/config.hpp"
#include "rdk/common/grid.hpp"
#include "rdk/common/types.hpp"
#include "rdk/estimation/odometry_filter.hpp"
#include "rdk/hal/registry.hpp"
#include "testing.hpp"

using rdk::Config;
using rdk::Pose2;

TEST(Config, ParsesSectionsListsAndOverrides) {
  Config c = Config::parse("# 注释\n[lidar]\ndriver = sim   # 行尾注释\nmount = 1 2 3 0 0 90\n[robot]\nflag = false\n");
  EXPECT_EQ(c.section("lidar").str("driver"), std::string("sim"));
  EXPECT_EQ(c.section("lidar").list("mount").size(), 6u);
  EXPECT_FALSE(c.section("robot").flag("flag", true));
  EXPECT_NEAR(c.section("robot").num("missing", 2.5), 2.5, 1e-12);
  c.override_value("lidar.driver=replay");
  EXPECT_EQ(c.section("lidar").str("driver"), std::string("replay"));
  const auto mount = rdk::hal::read_mount(c, "lidar");
  EXPECT_NEAR(mount.yaw, M_PI / 2, 1e-12);
}

TEST(Config, ReportsMistakes) {
  bool threw = false;
  try {
    Config::parse("[a]\nx = abc\n").section("a").num("x", 0);
  } catch (const rdk::ConfigError&) {
    threw = true;
  }
  EXPECT_TRUE(threw);
  Config c = Config::parse("[a]\nused = 1\ntypo = 2\n");
  c.section("a").num("used", 0);
  EXPECT_EQ(c.unused().size(), 1u);
}

TEST(Registry, UnknownDriverNamesAlternatives) {
  rdk::hal::Registry<rdk::hal::ILidar>::instance().add(
      "fake", [](const rdk::Section&, const Config&) -> std::unique_ptr<rdk::hal::ILidar> { return nullptr; });
  std::string message;
  try {
    rdk::hal::create_devices(Config::parse("[lidar]\ndriver = nope\n"));
  } catch (const rdk::ConfigError& e) {
    message = e.what();
  }
  EXPECT_TRUE(message.find("fake") != std::string::npos);
  const auto empty = rdk::hal::create_devices(Config::parse("[lidar]\ndriver = none\n"));
  EXPECT_TRUE(!empty.lidar && !empty.chassis);
}

TEST(Grid, DistanceFieldMatchesBruteForce) {
  std::mt19937 rng(3);
  std::uniform_int_distribution<int> pick(0, 29);
  std::vector<std::pair<int, int>> seeds;
  for (int k = 0; k < 8; ++k) seeds.emplace_back(pick(rng), pick(rng) % 20);
  const auto field = rdk::distance_field(0.1, 0, 0, 30, 20, [&](int i, int j) {
    return std::find(seeds.begin(), seeds.end(), std::make_pair(i, j)) != seeds.end();
  });
  double worst = 0;
  for (int j = 0; j < 20; ++j) {
    for (int i = 0; i < 30; ++i) {
      double best = 1e9;
      for (const auto& s : seeds) best = std::min(best, 0.1 * std::hypot(i - s.first, j - s.second));
      worst = std::max(worst, std::abs(best - field.at(i, j)));
    }
  }
  EXPECT_LT(worst, 1e-5);
}

TEST(Grid, GrowsWithoutLosingContent) {
  rdk::Grid<float> g(0.05, 0, 0, 0, 0);
  g.cover(0, 0, 1, 1, 0.f);
  g.at(g.col(0.52), g.row(0.77)) = 5.f;
  g.cover(-3, -4, 6, 7, 0.f);
  EXPECT_NEAR(g.at(g.col(0.52), g.row(0.77)), 5.f, 1e-9);
}

TEST(Estimation, IntegratesWheelsAndGyro) {
  rdk::estimation::OdometryFilter f;
  for (int i = 0; i <= 500; ++i) {
    const double t = 0.01 * i;
    rdk::ImuSample imu;
    imu.stamp = t;
    imu.gyro.z() = 0.4;
    f.add_imu(imu);
    f.add_wheel({t, {0.3, 0.4}});
  }
  // 圆弧: 半径 0.75 m, 转过 2 rad
  EXPECT_NEAR(f.pose().theta, 2.0, 0.05);
  EXPECT_NEAR(f.pose().x, 0.75 * std::sin(2.0), 0.03);
  EXPECT_NEAR(f.pose().y, 0.75 * (1 - std::cos(2.0)), 0.03);
  const auto past = f.pose_at(4.0);
  ASSERT_TRUE(past.has_value());
  EXPECT_NEAR(past->theta, 1.6, 0.05);
  EXPECT_FALSE(f.pose_at(10.0).has_value());
}

TEST(Estimation, LearnsGyroBiasWhileStill) {
  rdk::estimation::OdometryFilter f;
  for (int i = 0; i < 1500; ++i) {
    const double t = 0.01 * i;
    f.add_wheel({t, {0, 0}});
    rdk::ImuSample imu;
    imu.stamp = t + 0.001;
    imu.gyro.z() = 0.012;
    f.add_imu(imu);
  }
  EXPECT_NEAR(f.gyro_bias(), 0.012, 0.001);
  EXPECT_LT(std::abs(f.pose().theta), 0.03);
}

TEST(Types, PoseComposeInverse) {
  const Pose2 a{1, 2, 0.7}, b{-0.5, 0.3, -2.0};
  const Pose2 c = a.inverse() * (a * b);
  EXPECT_NEAR(c.x, b.x, 1e-12);
  EXPECT_NEAR(c.y, b.y, 1e-12);
  EXPECT_NEAR(c.theta, b.theta, 1e-12);
  // 相机 mount: 低头 20 度, 光轴应指向前下方
  rdk::Mount m{0, 0, 0.3, 0, rdk::deg2rad(20), 0};
  const Eigen::Vector3d axis = rdk::optical_from_mount(m).linear() * Eigen::Vector3d(0, 0, 1);
  EXPECT_GT(axis.x(), 0.9);
  EXPECT_LT(axis.z(), -0.3);
}

RDK_TEST_MAIN()
