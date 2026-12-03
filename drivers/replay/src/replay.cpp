#include "rdk/drivers/replay.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <map>
#include <thread>

#include "rdk/common/log.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::drivers::replay {
namespace {

constexpr char kMagic[8] = {'R', 'D', 'K', 'L', 'O', 'G', '1', '\n'};

template <typename T>
void put(std::string& out, const T& v) {
  out.append(reinterpret_cast<const char*>(&v), sizeof(T));
}
template <typename T>
bool get(const std::string& in, std::size_t& at, T& v) {
  if (at + sizeof(T) > in.size()) return false;
  std::memcpy(&v, in.data() + at, sizeof(T));
  at += sizeof(T);
  return true;
}

}  // namespace

std::unique_ptr<LogWriter> LogWriter::open(const std::string& path, double depth_period) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return nullptr;
  std::fwrite(kMagic, 1, sizeof(kMagic), f);
  return std::unique_ptr<LogWriter>(new LogWriter(f, depth_period));
}

LogWriter::~LogWriter() { std::fclose(file_); }

void LogWriter::record(std::uint8_t type, double stamp, const std::string& payload) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::string head;
  put(head, type);
  put(head, stamp);
  put(head, static_cast<std::uint32_t>(payload.size()));
  std::fwrite(head.data(), 1, head.size(), file_);
  std::fwrite(payload.data(), 1, payload.size(), file_);
  std::fflush(file_);  // 掉电时尽量少丢
}

void LogWriter::write(const LaserScan& m) {
  std::string p;
  put(p, m.angle_min);
  put(p, m.angle_increment);
  put(p, m.range_min);
  put(p, m.range_max);
  put(p, static_cast<std::uint32_t>(m.ranges.size()));
  p.append(reinterpret_cast<const char*>(m.ranges.data()), m.ranges.size() * sizeof(float));
  record(1, m.stamp, p);
}

void LogWriter::write(const DepthImage& m) {
  if (m.stamp - last_depth_ < depth_period_ - 1e-3) return;
  last_depth_ = m.stamp;
  std::string p;
  put(p, static_cast<std::int32_t>(m.camera.width));
  put(p, static_cast<std::int32_t>(m.camera.height));
  put(p, m.camera.fx);
  put(p, m.camera.fy);
  put(p, m.camera.cx);
  put(p, m.camera.cy);
  for (const float d : m.depth) put(p, static_cast<std::uint16_t>(d > 0 && d < 65 ? d * 1000 + 0.5f : 0));
  record(2, m.stamp, p);
}

void LogWriter::write(const ImuSample& m) {
  std::string p;
  for (int i = 0; i < 3; ++i) put(p, m.gyro[i]);
  for (int i = 0; i < 3; ++i) put(p, m.accel[i]);
  record(3, m.stamp, p);
}

void LogWriter::write(const WheelOdometry& m) {
  std::string p;
  put(p, m.twist.v);
  put(p, m.twist.w);
  record(4, m.stamp, p);
}

std::unique_ptr<LogReader> LogReader::open(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return nullptr;
  char magic[8];
  if (std::fread(magic, 1, 8, f) != 8 || std::memcmp(magic, kMagic, 8) != 0) {
    std::fclose(f);
    return nullptr;
  }
  return std::unique_ptr<LogReader>(new LogReader(f));
}

LogReader::~LogReader() { std::fclose(file_); }

bool LogReader::next(Record& out) {
  std::uint8_t type = 0;
  double stamp = 0;
  std::uint32_t size = 0;
  if (std::fread(&type, 1, 1, file_) != 1 || std::fread(&stamp, sizeof(stamp), 1, file_) != 1 ||
      std::fread(&size, sizeof(size), 1, file_) != 1 || size > 64u * 1024 * 1024) {
    return false;
  }
  std::string p(size, 0);
  if (std::fread(p.data(), 1, size, file_) != size) return false;
  out = {};
  out.type = type;
  out.stamp = stamp;
  std::size_t at = 0;
  if (type == 1) {
    std::uint32_t n = 0;
    auto& s = out.scan;
    s.stamp = stamp;
    if (!get(p, at, s.angle_min) || !get(p, at, s.angle_increment) || !get(p, at, s.range_min) ||
        !get(p, at, s.range_max) || !get(p, at, n) || at + n * sizeof(float) != p.size()) {
      return false;
    }
    s.ranges.resize(n);
    std::memcpy(s.ranges.data(), p.data() + at, n * sizeof(float));
  } else if (type == 2) {
    std::int32_t w = 0, h = 0;
    auto& d = out.depth;
    d.stamp = stamp;
    if (!get(p, at, w) || !get(p, at, h) || !get(p, at, d.camera.fx) || !get(p, at, d.camera.fy) ||
        !get(p, at, d.camera.cx) || !get(p, at, d.camera.cy) || w <= 0 || h <= 0 ||
        at + static_cast<std::size_t>(w) * h * 2 != p.size()) {
      return false;
    }
    d.camera.width = w;
    d.camera.height = h;
    d.depth.resize(static_cast<std::size_t>(w) * h);
    for (auto& value : d.depth) {
      std::uint16_t mm = 0;
      get(p, at, mm);
      value = mm * 0.001f;
    }
  } else if (type == 3) {
    out.imu.stamp = stamp;
    for (int i = 0; i < 3; ++i) get(p, at, out.imu.gyro[i]);
    for (int i = 0; i < 3; ++i) get(p, at, out.imu.accel[i]);
  } else if (type == 4) {
    out.wheel.stamp = stamp;
    get(p, at, out.wheel.twist.v);
    get(p, at, out.wheel.twist.w);
  }
  return true;
}

namespace {

/// 一个文件一个播放器, 四个设备共用, 按录制时的间隔实时播放
class Player {
 public:
  explicit Player(std::string path) : path_(std::move(path)) {}
  ~Player() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
  }
  bool has(int type) {
    auto reader = LogReader::open(path_);
    if (!reader) return false;
    LogReader::Record r;
    for (int i = 0; i < 2000 && reader->next(r); ++i) {
      if (r.type == type) return true;
    }
    return false;
  }
  void start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_.exchange(true)) return;
    thread_ = std::thread([this] { run(); });
  }
  std::mutex mutex_;
  hal::Sink<LaserScan> scan_;
  hal::Sink<DepthImage> depth_;
  hal::Sink<ImuSample> imu_;
  hal::Sink<WheelOdometry> wheel_;
  std::atomic<bool> done_{false};
  const std::string path_;

  static std::shared_ptr<Player> shared(const std::string& path) {
    static std::mutex mutex;
    static std::map<std::string, std::weak_ptr<Player>> players;
    std::lock_guard<std::mutex> lock(mutex);
    auto p = players[path].lock();
    if (!p) players[path] = p = std::make_shared<Player>(path);
    return p;
  }

 private:
  void run() {
    auto reader = LogReader::open(path_);
    if (!reader) {
      RDK_ERROR("replay", "打不开录包: %s", path_.c_str());
      done_ = true;
      return;
    }
    // 给其它设备一点时间挂上回调
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    LogReader::Record r;
    double offset = 0;
    bool first = true;
    while (running_ && reader->next(r)) {
      if (first) {
        offset = hal::steady_now() - r.stamp;
        first = false;
      }
      while (running_ && hal::steady_now() < r.stamp + offset) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      std::lock_guard<std::mutex> lock(mutex_);
      if (r.type == 1 && scan_) {
        r.scan.stamp += offset;
        scan_(std::move(r.scan));
      } else if (r.type == 2 && depth_) {
        r.depth.stamp += offset;
        depth_(std::move(r.depth));
      } else if (r.type == 3 && imu_) {
        r.imu.stamp += offset;
        imu_(std::move(r.imu));
      } else if (r.type == 4 && wheel_) {
        r.wheel.stamp += offset;
        wheel_(std::move(r.wheel));
      }
    }
    done_ = true;
    RDK_INFO("replay", "录包放完了");
  }

  std::atomic<bool> running_{false};
  std::thread thread_;
};

template <typename Interface, typename T, hal::Sink<T> Player::*slot, int kType>
class Device : public Interface {
 public:
  explicit Device(std::shared_ptr<Player> player) : player_(std::move(player)) {}
  ~Device() override { stop(); }
  std::string description() const override { return "回放 " + player_->path_; }
  hal::Status status() const override {
    if (!started_) return {hal::Health::Stopped, ""};
    return player_->done_ ? hal::Status{hal::Health::Failed, "录包放完了"} : hal::Status{hal::Health::Ok, ""};
  }
  bool start(hal::Sink<T> sink) override {
    if (!player_->has(kType) && kType != 4) return false;
    {
      std::lock_guard<std::mutex> lock(player_->mutex_);
      (*player_).*slot = std::move(sink);
    }
    started_ = true;
    player_->start();
    return true;
  }
  void stop() override {
    if (!started_) return;
    std::lock_guard<std::mutex> lock(player_->mutex_);
    (*player_).*slot = nullptr;
    started_ = false;
  }

 protected:
  std::shared_ptr<Player> player_;
  bool started_ = false;
};

class Chassis : public Device<hal::IChassis, WheelOdometry, &Player::wheel_, 4> {
 public:
  using Device::Device;
  bool has_odometry() const override { return player_->has(4); }
  void command(const Twist2&) override {}
};

template <typename Interface, typename Impl>
void add(const char* name) {
  hal::Registry<Interface>::instance().add(name, [](const Section& s, const Config&) -> std::unique_ptr<Interface> {
    if (!s.has("file")) throw ConfigError("[" + s.name() + "] 回放要给 file = <录包>");
    return std::make_unique<Impl>(Player::shared(s.str("file")));
  });
}

}  // namespace

void register_drivers() {
  add<hal::ILidar, Device<hal::ILidar, LaserScan, &Player::scan_, 1>>("replay");
  add<hal::IDepthCamera, Device<hal::IDepthCamera, DepthImage, &Player::depth_, 2>>("replay");
  add<hal::IImu, Device<hal::IImu, ImuSample, &Player::imu_, 3>>("replay");
  add<hal::IChassis, Chassis>("replay");
}

}  // namespace rdk::drivers::replay
