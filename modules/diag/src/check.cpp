#include "rdk/diag/check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <utility>

#include "rdk/hal/clock.hpp"

namespace rdk::diag {
namespace {

constexpr double kWindow = 3.0;    ///< s, 节奏和数值都看最近这么久
constexpr double kPatience = 4.0;  ///< s, 启动后这么久还没有数据就算失败
constexpr double kMemory = 5.0;    ///< s, 没数据时, 驱动这么久之内报过的原因仍然算数

__attribute__((format(printf, 1, 2))) std::string text(const char* format, ...) {
  char buffer[256];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  return buffer;
}

double median(std::vector<float>& v) {
  if (v.empty()) return 0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

std::string distance(std::vector<float>& v) { return v.empty() ? "--" : text("%.2f", median(v)); }

}  // namespace

std::vector<Item> check_timing(const Timing& t, double min_rate) {
  if (t.total < 2) return {{Level::Wait, "刚开始收数据"}};
  std::vector<Item> out;
  const double stall = std::max(0.5, 3.0 / min_rate);
  if (t.silence > stall) {
    out.push_back({Level::Fail, text("断流: %.1f s 没有新数据", t.silence)});
  } else {
    out.push_back({t.rate >= min_rate ? Level::Ok : Level::Fail, text("频率 %.1f Hz (要 >= %.0f)", t.rate, min_rate)});
    if (t.max_gap > stall) out.push_back({Level::Warn, text("中间停顿过 %.0f ms", t.max_gap * 1000)});
  }
  if (std::abs(t.latency) > 5) {
    out.push_back({Level::Fail, text("时间戳和单调时钟差 %.0f s (驱动要用 hal::steady_now() 的时基)", t.latency)});
  } else if (t.latency > 0.5 || t.latency < -0.05) {
    out.push_back({Level::Warn, text("时间戳延迟 %.0f ms", t.latency * 1000)});
  } else {
    out.push_back({Level::Ok, text("时间戳正常, 延迟 %.0f ms", t.latency * 1000)});
  }
  if (t.backwards > 0) out.push_back({Level::Fail, text("时间戳倒退 %d 次", t.backwards)});
  return out;
}

std::vector<Item> check_scan(const LaserScan& s) {
  const int n = static_cast<int>(s.ranges.size());
  if (n < 30) return {{Level::Fail, text("一帧只有 %d 束", n)}};
  if (!std::isfinite(s.angle_min) || !std::isfinite(s.angle_increment) || s.angle_increment == 0) {
    return {{Level::Fail, "angle_min / angle_increment 不对"}};
  }
  std::vector<Item> out;
  const double span = std::abs(s.angle_increment) * n;
  if (span > 2 * M_PI * 1.05) {
    out.push_back({Level::Fail, text("%d 束的角度加起来超过一圈 (角度单位要用弧度)", n)});
  } else {
    out.push_back({span < M_PI / 2 ? Level::Warn : Level::Ok, text("%d 束, 覆盖 %.0f 度", n, rad2deg(span))});
  }
  if (!(s.range_min >= 0 && s.range_max > s.range_min)) {
    out.push_back({Level::Fail, text("量程字段不对: %.2f .. %.2f", s.range_min, s.range_max)});
  }
  int nan = 0, valid = 0;
  std::vector<float> positive;
  for (const float r : s.ranges) {
    if (std::isnan(r)) {
      ++nan;
    } else if (r > 0 && std::isfinite(r)) {
      positive.push_back(r);
      valid += r >= s.range_min && r <= s.range_max;
    }
  }
  if (nan > 0) out.push_back({Level::Fail, text("有 %d 个 NaN (约定: 没打到填 0)", nan)});
  const double middle = median(positive);
  if (middle > 100) {
    out.push_back({Level::Fail, text("距离中位数 %.0f: 单位像是毫米, 要米", middle)});
  } else {
    const double share = static_cast<double>(valid) / n;
    out.push_back({share < 0.1 ? Level::Fail : share < 0.5 ? Level::Warn : Level::Ok,
                   text("有效读数 %.0f%%", share * 100)});
  }
  return out;
}

std::vector<Item> check_depth(const DepthImage& image) {
  const CameraModel& c = image.camera;
  if (c.width <= 0 || c.height <= 0 || image.depth.size() != static_cast<std::size_t>(c.width) * c.height) {
    return {{Level::Fail, text("图像尺寸对不上: %dx%d, 数据 %zu 个", c.width, c.height, image.depth.size())}};
  }
  std::vector<Item> out;
  if (!c.valid()) {
    out.push_back({Level::Fail, text("%dx%d, 内参无效 (fx %.1f fy %.1f)", c.width, c.height, c.fx, c.fy)});
  } else {
    const double fov = rad2deg(2 * std::atan(c.width / 2.0 / c.fx));
    const bool odd = fov < 30 || fov > 130 || std::abs(c.cx - c.width / 2.0) > 0.2 * c.width ||
                     std::abs(c.cy - c.height / 2.0) > 0.2 * c.height;
    out.push_back({odd ? Level::Warn : Level::Ok, text("%dx%d, fx %.0f cx %.0f cy %.0f, 水平视场 %.0f 度%s", c.width,
                                                       c.height, c.fx, c.cx, c.cy, fov, odd ? " (内参可疑)" : "")});
  }
  int nan = 0, total = 0;
  std::vector<float> positive;
  for (std::size_t i = 0; i < image.depth.size(); i += 3) {
    const float z = image.depth[i];
    ++total;
    if (std::isnan(z)) ++nan;
    else if (z > 0 && std::isfinite(z)) positive.push_back(z);
  }
  if (nan > 0) out.push_back({Level::Fail, "深度里有 NaN (约定: 测不到填 0)"});
  const double share = total ? static_cast<double>(positive.size()) / total : 0;
  const double middle = median(positive);
  if (middle > 100) {
    out.push_back({Level::Fail, text("深度中位数 %.0f: 单位像是毫米, 要米", middle)});
  } else {
    out.push_back({share < 0.1 ? Level::Fail : share < 0.3 ? Level::Warn : Level::Ok,
                   text("有效深度 %.0f%%", share * 100)});
  }
  return out;
}

std::vector<Item> check_imu(const std::vector<ImuSample>& samples, const Mount& mount) {
  if (samples.empty()) return {};
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero(), accel = Eigen::Vector3d::Zero();
  bool frozen = true;
  for (const auto& s : samples) {
    if (!s.gyro.allFinite() || !s.accel.allFinite()) return {{Level::Fail, "数据里有 NaN / inf"}};
    gyro += s.gyro;
    accel += s.accel;
    frozen = frozen && s.gyro == samples.front().gyro && s.accel == samples.front().accel;
  }
  gyro /= static_cast<double>(samples.size());
  accel /= static_cast<double>(samples.size());
  std::vector<Item> out;
  const double g = accel.norm();
  if (g > 0.8 && g < 1.2) {
    out.push_back({Level::Fail, text("加速度模长 %.2f: 单位像是 g, 要 m/s^2", g)});
  } else if (g < 8.8 || g > 10.8) {
    out.push_back({Level::Fail, text("加速度模长 %.2f m/s^2, 静止时应约 9.8", g)});
  } else {
    const Eigen::Vector3d up = mount.transform().linear() * accel;
    if (up.z() > 0.9 * g) {
      out.push_back({Level::Ok, text("重力 %.2f m/s^2, 朝上", g)});
    } else {
      out.push_back({Level::Warn, text("换到车体系后重力不朝上 [%.1f %.1f %.1f]: mount 角度不对, 或没放平", up.x(),
                                       up.y(), up.z())});
    }
  }
  const double w = gyro.norm();
  if (w > 0.5) {
    out.push_back({Level::Warn, text("角速度均值 %.2f rad/s: 车在动, 或单位其实是 度/s", w)});
  } else {
    out.push_back({w > 0.05 ? Level::Warn : Level::Ok,
                   text("静止零偏 %.2f 度/s%s", rad2deg(w), w > 0.05 ? " (偏大, 或车在动)" : "")});
  }
  if (frozen && samples.size() >= 50) out.push_back({Level::Warn, "数值完全不变化 (传感器卡住?)"});
  return out;
}

std::vector<Item> check_odometry(const std::vector<WheelOdometry>& samples) {
  if (samples.empty()) return {};
  double v = 0, w = 0, v_max = 0, w_max = 0;
  for (const auto& s : samples) {
    if (!std::isfinite(s.twist.v) || !std::isfinite(s.twist.w)) return {{Level::Fail, "里程计里有 NaN / inf"}};
    v += std::abs(s.twist.v);
    w += std::abs(s.twist.w);
    v_max = std::max(v_max, std::abs(s.twist.v));
    w_max = std::max(w_max, std::abs(s.twist.w));
  }
  if (v_max > 3 || w_max > 10) return {{Level::Fail, text("数值过大 v %.1f w %.1f (单位要 m/s, rad/s)", v_max, w_max)}};
  if (v / samples.size() < 0.02 && w / samples.size() < 0.05) return {{Level::Ok, "静止时读数为 0"}};
  return {{Level::Warn, "读数不为 0 (手推时: 向前 v 应为正, 向左转 w 应为正)"}};
}

std::string describe_scan(const LaserScan& s, const Mount& mount) {
  std::vector<float> front, left, back, right;
  const Eigen::Matrix3d r = mount.transform().linear();
  for (std::size_t i = 0; i < s.ranges.size(); ++i) {
    const float range = s.ranges[i];
    if (!(range > 0) || range < s.range_min || range > s.range_max) continue;
    const double a = s.angle_min + i * s.angle_increment;
    const Eigen::Vector3d d = r * Eigen::Vector3d(std::cos(a), std::sin(a), 0);
    const double bearing = rad2deg(std::atan2(d.y(), d.x()));  // 车体系, 左为正
    if (std::abs(bearing) < 15) front.push_back(range);
    else if (std::abs(bearing - 90) < 15) left.push_back(range);
    else if (std::abs(bearing + 90) < 15) right.push_back(range);
    else if (std::abs(bearing) > 165) back.push_back(range);
  }
  return "前 " + distance(front) + "  左 " + distance(left) + "  后 " + distance(back) + "  右 " + distance(right) +
         " m (挡一边看哪个数变)";
}

std::string describe_depth(const DepthImage& image) {
  const int w = image.camera.width, h = image.camera.height;
  if (w <= 0 || h <= 0 || image.depth.size() != static_cast<std::size_t>(w) * h) return "";
  std::vector<float> centre;
  for (int v = h * 2 / 5; v < h * 3 / 5; ++v) {
    for (int u = w * 2 / 5; u < w * 3 / 5; ++u) {
      const float z = image.at(u, v);
      if (z > 0 && std::isfinite(z)) centre.push_back(z);
    }
  }
  return "画面中央 " + distance(centre) + " m";
}

std::string describe_imu(const ImuSample& s) {
  return text("陀螺 [%+.3f %+.3f %+.3f] rad/s  加速度 [%+.2f %+.2f %+.2f] m/s^2", s.gyro.x(), s.gyro.y(), s.gyro.z(),
              s.accel.x(), s.accel.y(), s.accel.z());
}

std::string describe_odometry(const WheelOdometry& s) { return text("v %+.3f m/s  w %+.3f rad/s", s.twist.v, s.twist.w); }

Level Report::level() const {
  auto has = [this](Level l) {
    return std::any_of(items.begin(), items.end(), [l](const Item& i) { return i.level == l; });
  };
  if (has(Level::Fail)) return Level::Fail;
  if (items.empty() || has(Level::Wait)) return Level::Wait;
  return has(Level::Warn) ? Level::Warn : Level::Ok;
}

namespace {

template <typename Interface, typename Sample>
class StreamProbe : public Probe {
 public:
  using Samples = std::deque<std::pair<double, Sample>>;  ///< (到达时刻, 数据)
  using Inspect = std::function<void(const Samples&, Report&)>;

  StreamProbe(std::string section, std::string driver, std::unique_ptr<Interface> device, double min_rate, bool latest,
              Inspect inspect)
      : section_(std::move(section)),
        driver_(std::move(driver)),
        device_(std::move(device)),
        min_rate_(min_rate),
        latest_only_(latest),
        inspect_(std::move(inspect)) {
    started_ = hal::steady_now();
    ok_ = device_->start([this](Sample&& s) { add(std::move(s)); });
  }
  ~StreamProbe() override { stop(); }

  const std::string& section() const override { return section_; }
  std::string driver() const override { return driver_; }
  std::string description() const override { return device_->description(); }
  void stop() override { device_->stop(); }

  hal::IChassis* chassis() override {
    if constexpr (std::is_same_v<Interface, hal::IChassis>) return device_.get();
    else return nullptr;
  }
  std::vector<WheelOdometry> odometry_since(double since) override {
    std::vector<WheelOdometry> out;
    if constexpr (std::is_same_v<Sample, WheelOdometry>) {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& [at, s] : samples_) {
        if (at >= since) out.push_back(s);
      }
    }
    return out;
  }

  void poll(double now) override { observe(device_->status(), now); }

  Report report(double now) override {
    const hal::Status status = device_->status();
    observe(status, now);
    Report out;
    if (!ok_) {
      out.items.push_back({Level::Fail, "启动失败: " + status.detail});
      return out;
    }
    if (status.health == hal::Health::Failed) out.items.push_back({Level::Fail, "驱动报告故障: " + status.detail});
    if constexpr (std::is_same_v<Interface, hal::IChassis>) {
      if (!device_->has_odometry()) {
        if (status.health == hal::Health::Starting) {
          out.items.push_back({now - started_ < kPatience ? Level::Wait : Level::Fail, status.detail});
        } else {
          out.items.push_back({Level::Ok, "没有里程计 (运行时改用激光里程计); 指令通路用 --drive 检查"});
          if (!status.detail.empty()) out.items.push_back({Level::Warn, status.detail});
        }
        return out;
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (total_ == 0) {
      const std::string detail = status.detail.empty() ? recent_problem(now) : status.detail;
      const std::string why = detail.empty() ? "" : ": " + detail;
      if (now - started_ < kPatience) out.items.push_back({Level::Wait, "等数据" + why});
      else out.items.push_back({Level::Fail, text("%.0f s 没有任何数据", now - started_) + why});
      return out;
    }
    if (status.health == hal::Health::Starting) {
      out.items.push_back({Level::Fail, "驱动在重连: " + status.detail});
    } else if (status.health == hal::Health::Ok && !status.detail.empty()) {
      out.items.push_back({Level::Warn, status.detail});
    }
    trim(now);
    const Timing timing = this->timing(now);
    out.rate = timing.silence > 1.0 ? 0 : timing.rate;
    for (auto& i : check_timing(timing, min_rate_)) out.items.push_back(std::move(i));
    if (status.health == hal::Health::Ok && timing.silence > 1.0 && !recent_problem(now).empty()) {
      out.items.push_back({Level::Fail, "驱动刚报告过: " + recent_problem(now)});
    }
    if (!samples_.empty()) inspect_(samples_, out);
    return out;
  }

 private:
  void observe(const hal::Status& status, double now) {
    if (status.health == hal::Health::Ok || status.detail.empty()) return;
    problem_ = status.detail;
    problem_at_ = now;
  }
  std::string recent_problem(double now) const { return now - problem_at_ < kMemory ? problem_ : std::string(); }
  struct Arrival {
    double at, stamp;
  };
  void add(Sample&& sample) {
    const double now = hal::steady_now();
    std::lock_guard<std::mutex> lock(mutex_);
    ++total_;
    arrivals_.push_back({now, sample.stamp});
    if (latest_only_) samples_.clear();  // 图像和扫描只留最新一帧
    samples_.emplace_back(now, std::move(sample));
    trim(now);
  }
  void trim(double now) {
    while (arrivals_.size() > 1 && arrivals_.front().at < now - kWindow) arrivals_.pop_front();
    while (samples_.size() > 1 && samples_.front().first < now - kWindow) samples_.pop_front();
  }
  Timing timing(double now) const {
    Timing t;
    t.total = total_;
    t.silence = now - arrivals_.back().at;
    const double span = arrivals_.back().at - arrivals_.front().at;
    if (span > 0) t.rate = (arrivals_.size() - 1) / span;
    for (std::size_t i = 0; i < arrivals_.size(); ++i) {
      t.latency += arrivals_[i].at - arrivals_[i].stamp;
      if (i == 0) continue;
      t.max_gap = std::max(t.max_gap, arrivals_[i].at - arrivals_[i - 1].at);
      t.backwards += arrivals_[i].stamp < arrivals_[i - 1].stamp - 1e-6;
    }
    t.latency /= static_cast<double>(arrivals_.size());
    return t;
  }

  std::string section_, driver_;
  std::unique_ptr<Interface> device_;
  double min_rate_;
  bool latest_only_;
  Inspect inspect_;
  double started_ = 0;
  bool ok_ = false;
  std::mutex mutex_;
  std::deque<Arrival> arrivals_;
  Samples samples_;
  int total_ = 0;
  std::string problem_;
  double problem_at_ = -1e9;
};

template <typename Interface, typename Sample>
std::unique_ptr<Probe> make(const Config& config, const std::string& section, double min_rate, bool latest,
                            typename StreamProbe<Interface, Sample>::Inspect inspect) {
  const Section s = config.section(section);
  const std::string driver = s.str("driver", "none");
  if (driver == "none" || driver.empty()) {
    throw ConfigError("[" + section + "] 没有配置 driver (命令行里可以直接写 " + section + "=<驱动名>)");
  }
  auto device = hal::Registry<Interface>::instance().create(driver, s, config);
  return std::make_unique<StreamProbe<Interface, Sample>>(section, driver, std::move(device),
                                                          s.num("min_rate", min_rate), latest, std::move(inspect));
}

template <typename Samples>
auto values(const Samples& samples) {
  std::vector<typename Samples::value_type::second_type> out;
  for (const auto& [at, s] : samples) out.push_back(s);
  return out;
}

}  // namespace

std::unique_ptr<Probe> open_probe(const Config& config, const std::string& section) {
  const auto mount = [&] { return hal::read_mount(config, section); };
  if (section == "lidar") {
    return make<hal::ILidar, LaserScan>(config, section, 5, true, [m = mount()](const auto& s, Report& r) {
      for (auto& i : check_scan(s.back().second)) r.items.push_back(std::move(i));
      r.preview = describe_scan(s.back().second, m);
    });
  }
  if (section == "depth" || section == "depth_aux") {
    return make<hal::IDepthCamera, DepthImage>(config, section, section == "depth" ? 8 : 1, true,
                                               [](const auto& s, Report& r) {
                                                 for (auto& i : check_depth(s.back().second)) {
                                                   r.items.push_back(std::move(i));
                                                 }
                                                 r.preview = describe_depth(s.back().second);
                                               });
  }
  if (section == "imu") {
    return make<hal::IImu, ImuSample>(config, section, 50, false, [m = mount()](const auto& s, Report& r) {
      for (auto& i : check_imu(values(s), m)) r.items.push_back(std::move(i));
      r.preview = describe_imu(s.back().second);
    });
  }
  if (section == "chassis") {
    return make<hal::IChassis, WheelOdometry>(config, section, 20, false, [](const auto& s, Report& r) {
      for (auto& i : check_odometry(values(s))) r.items.push_back(std::move(i));
      r.preview = describe_odometry(s.back().second);
    });
  }
  throw ConfigError("不认识的设备: " + section + " (可以是 lidar depth depth_aux imu chassis)");
}

}  // namespace rdk::diag
