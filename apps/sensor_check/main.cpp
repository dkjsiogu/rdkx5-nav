// 驱动自检: 接上传感器就跑它, 不用起整套软件。检查帧率、数据是否合理、安装参数是否对得上。
//
//   rdk_sensor_check -c config/robot.ini [--seconds 8]     车停在平地不动
//
// 退出码 0 = 配置了的设备全部通过

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rdk/drivers/register_all.hpp"
#include "rdk/hal/clock.hpp"
#include "rdk/hal/registry.hpp"

namespace {

struct Stream {
  std::mutex mutex;
  int count = 0;
  double first = 0, last = 0, max_gap = 0, max_age = 0;
  void tick(double stamp) {
    const double now = rdk::hal::steady_now();
    if (count == 0) first = now;
    else max_gap = std::max(max_gap, now - last);
    last = now;
    max_age = std::max(max_age, now - stamp);
    ++count;
  }
  double rate() const { return count > 1 && last > first ? (count - 1) / (last - first) : 0; }
};

int g_failures = 0;
void check(bool ok, const char* what) {
  std::printf("    [%s] %s\n", ok ? "通过" : "不过", what);
  g_failures += !ok;
}

double median(std::vector<float>& v) {
  if (v.empty()) return 0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

void report(const char* name, const rdk::hal::IDevice& device, Stream& s, double min_rate) {
  std::printf("%s: %s\n", name, device.description().c_str());
  const auto status = device.status();
  std::printf("    帧数 %d, %.1f Hz, 最长间隔 %.0f ms, 最大延迟 %.0f ms %s\n", s.count, s.rate(), s.max_gap * 1000,
              s.max_age * 1000, status.detail.c_str());
  char text[64];
  std::snprintf(text, sizeof(text), "帧率 >= %.0f Hz", min_rate);
  check(s.rate() >= min_rate, text);
  if (s.count > 1) check(s.max_gap < 0.5 && s.max_age < 0.5 && s.max_age > -0.05, "不断流, 时间戳用单调时钟");
}

}  // namespace

int main(int argc, char** argv) {
  rdk::drivers::register_all();
  std::string path;
  double seconds = 8;
  std::vector<std::string> overrides;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if ((a == "-c" || a == "--config") && i + 1 < argc) path = argv[++i];
    else if (a == "--seconds" && i + 1 < argc) seconds = std::stod(argv[++i]);
    else if (a == "--set" && i + 1 < argc) overrides.push_back(argv[++i]);
  }
  if (path.empty()) {
    std::fprintf(stderr, "用法: rdk_sensor_check -c <配置.ini> [--seconds 8]\n");
    return 1;
  }
  try {
    rdk::Config config = rdk::Config::load(path);
    for (const auto& o : overrides) config.override_value(o);
    auto d = rdk::hal::create_devices(config);

    Stream lidar, depth, imu, wheel;
    rdk::LaserScan scan;
    rdk::DepthImage image;
    Eigen::Vector3d gyro_sum = Eigen::Vector3d::Zero(), gyro_square = Eigen::Vector3d::Zero(),
                    accel_sum = Eigen::Vector3d::Zero();
    double speed = 0;
    if (d.lidar) d.lidar->start([&](rdk::LaserScan&& m) {
      std::lock_guard<std::mutex> lock(lidar.mutex);
      lidar.tick(m.stamp);
      scan = std::move(m);
    });
    if (d.depth) d.depth->start([&](rdk::DepthImage&& m) {
      std::lock_guard<std::mutex> lock(depth.mutex);
      depth.tick(m.stamp);
      image = std::move(m);
    });
    if (d.imu) d.imu->start([&](rdk::ImuSample&& m) {
      std::lock_guard<std::mutex> lock(imu.mutex);
      imu.tick(m.stamp);
      gyro_sum += m.gyro;
      gyro_square += m.gyro.cwiseProduct(m.gyro);
      accel_sum += m.accel;
    });
    if (d.chassis) d.chassis->start([&](rdk::WheelOdometry&& m) {
      std::lock_guard<std::mutex> lock(wheel.mutex);
      wheel.tick(m.stamp);
      speed = std::max(speed, std::abs(m.twist.v) + std::abs(m.twist.w));
    });

    const double end = rdk::hal::steady_now() + seconds;
    while (rdk::hal::steady_now() < end) {
      if (d.chassis) d.chassis->command({});
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (d.lidar) d.lidar->stop();
    if (d.depth) d.depth->stop();
    if (d.imu) d.imu->stop();
    if (d.chassis) d.chassis->stop();

    if (d.lidar) {
      report("雷达", *d.lidar, lidar, 5);
      if (lidar.count) {
        std::vector<float> ranges;
        for (float r : scan.ranges) {
          if (r > 0 && r >= scan.range_min && r <= scan.range_max) ranges.push_back(r);
        }
        const double valid = scan.ranges.empty() ? 0 : static_cast<double>(ranges.size()) / scan.ranges.size();
        std::printf("    %zu 束, 角度 %.0f..%.0f 度, 有效 %.0f%%, 中位距离 %.2f m\n", scan.ranges.size(),
                    rdk::rad2deg(scan.angle_min),
                    rdk::rad2deg(scan.angle_min + scan.angle_increment * (scan.ranges.size() - 1)), valid * 100,
                    median(ranges));
        check(valid > 0.3, "有效读数超过 30% (室内)");
        // 前方扇区单独报出来, 方便确认朝向: 把手挡在车正前方, 这个数应该变小
        std::vector<float> front;
        for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
          const double a = rdk::wrap_angle(scan.angle_min + i * scan.angle_increment +
                                           rdk::hal::read_mount(config, "lidar").yaw);
          if (std::abs(a) < rdk::deg2rad(10) && scan.ranges[i] > 0) front.push_back(scan.ranges[i]);
        }
        std::printf("    车正前方 ±10 度中位距离 %.2f m (挡一下确认方向)\n", median(front));
      }
    }
    if (d.depth) {
      report("深度相机", *d.depth, depth, 8);
      if (depth.count) {
        std::vector<float> values;
        for (float z : image.depth) {
          if (z > 0) values.push_back(z);
        }
        const double valid = image.depth.empty() ? 0 : static_cast<double>(values.size()) / image.depth.size();
        std::printf("    %dx%d fx %.1f fy %.1f cx %.1f cy %.1f, 有效 %.0f%%, 中位深度 %.2f m\n", image.camera.width,
                    image.camera.height, image.camera.fx, image.camera.fy, image.camera.cx, image.camera.cy,
                    valid * 100, median(values));
        check(valid > 0.3, "有效深度超过 30%");
        check(image.camera.valid(), "内参有效");
      }
    }
    if (d.imu) {
      report("IMU", *d.imu, imu, 50);
      if (imu.count > 10) {
        const Eigen::Vector3d g = gyro_sum / imu.count;
        const Eigen::Vector3d noise = (gyro_square / imu.count - g.cwiseProduct(g)).cwiseMax(0).cwiseSqrt();
        const Eigen::Vector3d a = rdk::hal::read_mount(config, "imu").transform().linear() * (accel_sum / imu.count);
        std::printf("    陀螺均值 [%.4f %.4f %.4f] 噪声 [%.4f %.4f %.4f] rad/s\n", g.x(), g.y(), g.z(), noise.x(),
                    noise.y(), noise.z());
        std::printf("    按安装参数换到车体系的重力 [%.2f %.2f %.2f] m/s^2\n", a.x(), a.y(), a.z());
        check(std::abs(a.norm() - 9.81) < 0.5, "重力大小 9.8 (单位和量程对)");
        check(a.z() > 9.0, "重力朝上 (安装朝向填对了, 车在平地)");
        check(g.norm() < 0.05, "静止时陀螺零偏 < 3 度/s");
      }
    }
    if (d.chassis) {
      if (d.chassis->has_odometry()) {
        report("底盘", *d.chassis, wheel, 20);
        if (wheel.count) check(speed < 0.02, "停车时里程计速度为零");
      } else {
        std::printf("底盘: %s (没有里程计, 将使用激光里程计)\n", d.chassis->description().c_str());
      }
    }
    std::printf("%s: %d 项不过\n", g_failures ? "自检不通过" : "自检通过", g_failures);
    return g_failures ? 2 : 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "错误: %s\n", e.what());
    return 1;
  }
}
