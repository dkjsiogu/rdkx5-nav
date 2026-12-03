// 深度相机标定: 车停在平整地面, 前方 0.6~3 m 空着。量出低矮障碍物算法要的误差预算和相机安装角偏差。
//
//   rdk_depth_calib -c config/robot.ini [--frames 60]
//
// 门限从量出来的误差推, 不手调 (和 jetson-vision 用棋盘格标侧视外参是同一个思路)。
// 地面不平、反光、阳光直射时结果不可用 (看打印的残差)。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>

#include "rdk/drivers/register_all.hpp"
#include "rdk/hal/clock.hpp"
#include "rdk/hal/registry.hpp"

namespace {

double median(std::vector<double> v) {
  if (v.empty()) return 0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

}  // namespace

int main(int argc, char** argv) {
  rdk::drivers::register_all();
  std::string path;
  int want = 60;
  std::vector<std::string> overrides;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if ((a == "-c" || a == "--config") && i + 1 < argc) path = argv[++i];
    else if (a == "--frames" && i + 1 < argc) want = std::max(10, std::stoi(argv[++i]));
    else if (a == "--set" && i + 1 < argc) overrides.push_back(argv[++i]);
  }
  if (path.empty()) {
    std::fprintf(stderr, "用法: rdk_depth_calib -c <配置.ini> [--frames 60]\n");
    return 1;
  }
  try {
    rdk::Config config = rdk::Config::load(path);
    for (const auto& o : overrides) config.override_value(o);
    const std::string driver = config.section("depth").str("driver", "none");
    if (driver == "none") throw rdk::ConfigError("[depth] 没有配置驱动");
    auto camera = rdk::hal::Registry<rdk::hal::IDepthCamera>::instance().create(driver, config.section("depth"), config);

    std::mutex mutex;
    std::vector<rdk::DepthImage> frames;
    camera->start([&](rdk::DepthImage&& m) {
      std::lock_guard<std::mutex> lock(mutex);
      if (static_cast<int>(frames.size()) < want) frames.push_back(std::move(m));
    });
    const double deadline = rdk::hal::steady_now() + 30;
    for (;;) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      std::lock_guard<std::mutex> lock(mutex);
      if (static_cast<int>(frames.size()) >= want || rdk::hal::steady_now() > deadline) break;
    }
    camera->stop();
    if (frames.size() < 10) {
      std::fprintf(stderr, "只收到 %zu 帧: %s\n", frames.size(), camera->status().detail.c_str());
      return 1;
    }

    const rdk::CameraModel k = frames[0].camera;
    const Eigen::Isometry3d base = rdk::optical_from_mount(rdk::hal::read_mount(config, "depth"));
    struct Pixel {
      Eigen::Vector3d p, dir;
      double mean, deviation;
    };
    std::vector<Pixel> pixels;
    for (int v = 0; v < k.height; ++v) {
      for (int u = 0; u < k.width; ++u) {
        double sum = 0, square = 0;
        bool all = true;
        for (const auto& f : frames) {
          const double z = f.at(u, v);
          if (!(z > 0)) {
            all = false;
            break;
          }
          sum += z;
          square += z * z;
        }
        if (!all) continue;
        const double n = static_cast<double>(frames.size());
        const double mean = sum / n;
        if (mean > 3.4) continue;
        const Eigen::Vector3d dir = base.linear() * Eigen::Vector3d((u - k.cx) / k.fx, (v - k.cy) / k.fy, 1);
        const Eigen::Vector3d p = base.translation() + dir * mean;
        if (std::abs(p.z()) > 0.08) continue;
        pixels.push_back({p, dir, mean, std::sqrt(std::max(0.0, (square - sum * mean) / (n - 1)))});
      }
    }
    if (pixels.size() < 500) throw std::runtime_error("看到的地面点太少, 检查相机角度和安装参数");

    // 地面平面 z = a x + b y + c, Tukey 迭代
    Eigen::Vector3d coef = Eigen::Vector3d::Zero();
    for (const double gate : {0.08, 0.05, 0.03, 0.02, 0.015, 0.015}) {
      Eigen::Matrix3d ata = Eigen::Matrix3d::Zero();
      Eigen::Vector3d atb = Eigen::Vector3d::Zero();
      for (const auto& q : pixels) {
        const double r = q.p.z() - coef.dot(Eigen::Vector3d(q.p.x(), q.p.y(), 1));
        if (std::abs(r) >= gate) continue;
        const double w = std::pow(1 - std::pow(r / gate, 2), 2);
        const Eigen::Vector3d row(q.p.x(), q.p.y(), 1);
        ata += w * row * row.transpose();
        atb += w * row * q.p.z();
      }
      coef = ata.ldlt().solve(atb);
    }

    // 高度残差换回深度误差, 按距离分箱: 时间噪声和固定图样噪声取大的
    struct Row {
      double z, temporal, fixed;
      int count;
    };
    std::vector<Row> rows;
    std::vector<double> residuals;
    for (double lo = 0.6; lo < 3.4; lo += 0.2) {
      std::vector<double> temporal, fixed, z;
      for (const auto& q : pixels) {
        const double r = q.p.z() - coef.dot(Eigen::Vector3d(q.p.x(), q.p.y(), 1));
        const double dhdz = q.dir.z() - coef.x() * q.dir.x() - coef.y() * q.dir.y();
        if (std::abs(r) > 0.015 || q.mean < lo || q.mean >= lo + 0.2 || std::abs(dhdz) < 0.05) continue;
        temporal.push_back(q.deviation);
        fixed.push_back(std::abs(r / dhdz));
        z.push_back(q.mean);
        residuals.push_back(r);
      }
      if (temporal.size() < 200) continue;
      rows.push_back({median(z), median(temporal), 1.4826 * median(fixed), static_cast<int>(temporal.size())});
    }
    if (rows.size() < 3) throw std::runtime_error("距离覆盖不够 (少于 3 段), 让相机看到更长一段地面");
    Eigen::Matrix2d ata = Eigen::Matrix2d::Zero();
    Eigen::Vector2d atb = Eigen::Vector2d::Zero();
    double top = 0, bottom = 0;
    for (const auto& r : rows) {
      const double s = std::max(r.temporal, r.fixed);
      const Eigen::Vector2d row(1, r.z * r.z);
      ata += r.count * row * row.transpose();
      atb += r.count * row * s;
      top += r.count * r.z * r.z * s;
      bottom += r.count * std::pow(r.z, 4);
    }
    Eigen::Vector2d noise = ata.ldlt().solve(atb);
    if (noise.x() < 0) noise = {0, top / bottom};
    double rms = 0;
    for (double r : residuals) rms += r * r;
    rms = std::sqrt(rms / std::max<std::size_t>(1, residuals.size()));

    std::printf("帧数 %zu, 地面点 %zu, 残差 rms %.1f mm\n", frames.size(), pixels.size(), rms * 1000);
    std::printf("距离 m | 时间噪声 mm | 固定图样 mm | 点数\n");
    for (const auto& r : rows) std::printf("  %4.2f | %7.2f | %7.2f | %d\n", r.z, r.temporal * 1000, r.fixed * 1000, r.count);
    const rdk::Mount mount = rdk::hal::read_mount(config, "depth");
    const double pitch = rdk::rad2deg(std::atan(coef.x())), roll = rdk::rad2deg(-std::atan(coef.y()));
    std::printf("\n写进配置:\n[perception]\nnoise.sigma_z0 = %.5f\nnoise.sigma_z2 = %.5f\n[depth]\n", noise.x(), noise.y());
    std::printf("mount = %.3f %.3f %.3f %.2f %.2f %.2f\n", mount.x, mount.y, mount.z - coef.z(),
                rdk::rad2deg(mount.roll) + roll, rdk::rad2deg(mount.pitch) + pitch, rdk::rad2deg(mount.yaw));
    std::printf("(俯仰修正 %+.2f 度, 横滚 %+.2f 度, 高度 %+.1f mm)\n", pitch, roll, -coef.z() * 1000);
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "错误: %s\n", e.what());
    return 1;
  }
}
