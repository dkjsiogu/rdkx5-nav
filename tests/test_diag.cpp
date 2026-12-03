// 驱动点亮检查: 好数据过, 接错的典型数据 (单位、时间戳、断流) 报得出来。

#include <string>
#include <vector>

#include "rdk/diag/check.hpp"
#include "testing.hpp"

namespace {

using rdk::diag::Item;
using rdk::diag::Level;

/// 最差的一项, 空列表算 Wait
Level worst(const std::vector<Item>& items) { return rdk::diag::Report{items, "", 0}.level(); }

bool says(const std::vector<Item>& items, Level level, const std::string& part) {
  for (const auto& i : items) {
    if (i.level == level && i.text.find(part) != std::string::npos) return true;
  }
  return false;
}

rdk::LaserScan scan() {
  rdk::LaserScan s;
  s.angle_min = -M_PI;
  s.angle_increment = 2 * M_PI / 360;
  s.range_min = 0.05;
  s.range_max = 12;
  s.ranges.assign(360, 2.f);
  return s;
}

rdk::DepthImage depth() {
  rdk::DepthImage d;
  d.camera = {320, 240, 286, 286, 159.5, 119.5};
  d.depth.assign(320 * 240, 1.5f);
  return d;
}

std::vector<rdk::ImuSample> imu(const Eigen::Vector3d& accel, const Eigen::Vector3d& gyro) {
  std::vector<rdk::ImuSample> out(100);
  for (std::size_t i = 0; i < out.size(); ++i) {
    out[i].accel = accel + Eigen::Vector3d(1e-4 * (i % 3), 0, 0);
    out[i].gyro = gyro;
  }
  return out;
}

}  // namespace

TEST(Timing, GoodStallAndClock) {
  rdk::diag::Timing t;
  t.total = 100;
  t.rate = 10;
  t.silence = 0.05;
  t.max_gap = 0.11;
  t.latency = 0.01;
  EXPECT_TRUE(worst(rdk::diag::check_timing(t, 5)) == Level::Ok);
  EXPECT_TRUE(says(rdk::diag::check_timing(t, 20), Level::Fail, "频率"));
  auto stalled = t;
  stalled.silence = 2;
  EXPECT_TRUE(says(rdk::diag::check_timing(stalled, 5), Level::Fail, "断流"));
  auto epoch = t;
  epoch.latency = -1.7e9;  // 用了墙上时间当时间戳
  EXPECT_TRUE(says(rdk::diag::check_timing(epoch, 5), Level::Fail, "时基"));
  auto back = t;
  back.backwards = 3;
  EXPECT_TRUE(says(rdk::diag::check_timing(back, 5), Level::Fail, "倒退"));
}

TEST(Scan, FormatMistakes) {
  EXPECT_TRUE(worst(rdk::diag::check_scan(scan())) == Level::Ok);
  auto mm = scan();
  mm.ranges.assign(360, 2000.f);
  EXPECT_TRUE(says(rdk::diag::check_scan(mm), Level::Fail, "毫米"));
  auto degrees = scan();
  degrees.angle_increment = 1.0;
  EXPECT_TRUE(says(rdk::diag::check_scan(degrees), Level::Fail, "弧度"));
  auto empty = scan();
  empty.ranges.assign(360, 0.f);
  EXPECT_TRUE(says(rdk::diag::check_scan(empty), Level::Fail, "有效读数 0%"));
}

TEST(Depth, FormatMistakes) {
  EXPECT_TRUE(worst(rdk::diag::check_depth(depth())) == Level::Ok);
  auto mm = depth();
  mm.depth.assign(mm.depth.size(), 1500.f);
  EXPECT_TRUE(says(rdk::diag::check_depth(mm), Level::Fail, "毫米"));
  auto no_intrinsics = depth();
  no_intrinsics.camera.fx = 0;
  EXPECT_TRUE(says(rdk::diag::check_depth(no_intrinsics), Level::Fail, "内参无效"));
  auto short_data = depth();
  short_data.depth.resize(100);
  EXPECT_TRUE(says(rdk::diag::check_depth(short_data), Level::Fail, "尺寸对不上"));
}

TEST(Imu, UnitsAndMount) {
  const rdk::Mount level;
  EXPECT_TRUE(worst(rdk::diag::check_imu(imu({0, 0, 9.81}, {0, 0, 0.005}), level)) == Level::Ok);
  EXPECT_TRUE(says(rdk::diag::check_imu(imu({0, 0, 1.0}, {0, 0, 0}), level), Level::Fail, "单位像是 g"));
  EXPECT_TRUE(says(rdk::diag::check_imu(imu({0, 9.81, 0}, {0, 0, 0}), level), Level::Warn, "重力不朝上"));
  EXPECT_TRUE(says(rdk::diag::check_imu(imu({0, 0, 9.81}, {0, 0, 2.0}), level), Level::Warn, "度/s"));
  const std::vector<rdk::ImuSample> frozen(100, imu({0, 0, 9.81}, {0, 0, 0}).front());
  EXPECT_TRUE(says(rdk::diag::check_imu(frozen, level), Level::Warn, "不变化"));
}

TEST(Odometry, StaticAndRunaway) {
  std::vector<rdk::WheelOdometry> still(50);
  EXPECT_TRUE(worst(rdk::diag::check_odometry(still)) == Level::Ok);
  auto ticks = still;
  ticks.back().twist.v = 250;  // 编码器计数没换算
  EXPECT_TRUE(worst(rdk::diag::check_odometry(ticks)) == Level::Fail);
}

RDK_TEST_MAIN()
