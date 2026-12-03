#include "rdk/drivers/ydlidar.hpp"

#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include <CYdLidar.h>

#include "rdk/drivers/threaded.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::drivers::ydlidar {
namespace {

struct Settings {
  std::string port;
  int baud, lidar_type, sample_rate, intensity_bit;
  bool intensity, single_channel, reversion, inverted;
  float frequency, range_min, range_max;
};

class Lidar : public hal::ILidar, private DeviceThread {
 public:
  explicit Lidar(Settings s) : s_(std::move(s)) {}
  ~Lidar() override { halt(); }
  std::string description() const override { return "YDLIDAR @ " + s_.port; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<LaserScan> sink) override {
    sink_ = std::move(sink);
    launch("lidar");
    return true;
  }
  void stop() override { halt(); }

 private:
  std::string open_device() override {
    // SDK 打不开串口只会报 "Unknown error", 先自己看一眼能不能打开
    if (access(s_.port.c_str(), R_OK | W_OK) != 0) return "打不开 " + s_.port + ": " + std::strerror(errno);
    laser_ = std::make_unique<CYdLidar>();
    auto str = [this](int key, const std::string& v) { laser_->setlidaropt(key, v.c_str(), static_cast<int>(v.size())); };
    auto num = [this](int key, int v) { laser_->setlidaropt(key, &v, sizeof(int)); };
    auto flag = [this](int key, bool v) { laser_->setlidaropt(key, &v, sizeof(bool)); };
    auto real = [this](int key, float v) { laser_->setlidaropt(key, &v, sizeof(float)); };
    str(LidarPropSerialPort, s_.port);
    str(LidarPropIgnoreArray, "");
    num(LidarPropSerialBaudrate, s_.baud);
    num(LidarPropLidarType, s_.lidar_type);
    num(LidarPropDeviceType, YDLIDAR_TYPE_SERIAL);
    num(LidarPropSampleRate, s_.sample_rate);
    num(LidarPropAbnormalCheckCount, 4);
    num(LidarPropIntenstiyBit, s_.intensity_bit);
    flag(LidarPropFixedResolution, true);
    flag(LidarPropReversion, s_.reversion);
    flag(LidarPropInverted, s_.inverted);
    flag(LidarPropAutoReconnect, false);  // 重连由本驱动的线程做
    flag(LidarPropSingleChannel, s_.single_channel);
    flag(LidarPropIntenstiy, s_.intensity);
    flag(LidarPropSupportMotorDtrCtrl, false);
    real(LidarPropMaxAngle, 180.f);
    real(LidarPropMinAngle, -180.f);
    real(LidarPropMaxRange, s_.range_max);
    real(LidarPropMinRange, s_.range_min);
    real(LidarPropScanFrequency, s_.frequency);
    if (!laser_->initialize()) {
      return std::string("初始化失败 (波特率 / 型号参数不对, 或雷达没供电?): ") + laser_->DescribeError();
    }
    if (!laser_->turnOn()) return std::string("启动扫描失败: ") + laser_->DescribeError();
    failures_ = 0;
    return "";
  }

  std::string pump() override {
    ::LaserScan raw;  // SDK 的类型
    if (!laser_->doProcessSimple(raw)) {
      return ++failures_ >= 5 ? std::string("连续读不到扫描: ") + laser_->DescribeError() : "";
    }
    failures_ = 0;
    rdk::LaserScan out;
    const double increment = raw.config.angle_increment;
    if (!(increment > 0) || !(raw.config.max_angle > raw.config.min_angle)) return "";
    const int n = static_cast<int>(std::lround((raw.config.max_angle - raw.config.min_angle) / increment)) + 1;
    if (n < 10 || n > 20000) return "";
    out.angle_min = raw.config.min_angle;
    out.angle_increment = increment;
    out.range_min = s_.range_min;
    out.range_max = s_.range_max;
    out.ranges.assign(n, 0.f);
    for (const auto& p : raw.points) {
      const int i = static_cast<int>(std::lround((p.angle - raw.config.min_angle) / increment));
      if (i >= 0 && i < n && p.range >= s_.range_min) out.ranges[i] = p.range;
    }
    // SDK 的时间戳是系统时间 (第一束), 换到单调时钟并取扫描中点
    const double system = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    double age = system - raw.stamp * 1e-9;
    if (!(age >= 0 && age < 1.0)) age = raw.config.scan_time;
    out.stamp = hal::steady_now() - age + 0.5 * raw.config.scan_time;
    sink_(std::move(out));
    return "";
  }

  void close_device() override {
    if (laser_) {
      laser_->turnOff();
      laser_->disconnecting();
    }
    laser_.reset();
  }

  Settings s_;
  std::unique_ptr<CYdLidar> laser_;
  hal::Sink<rdk::LaserScan> sink_;
  int failures_ = 0;
};

}  // namespace

void register_drivers() {
  hal::Registry<hal::ILidar>::instance().add(
      "ydlidar", [](const Section& s, const Config&) -> std::unique_ptr<hal::ILidar> {
        ::ydlidar::os_init();
        Settings c;
        c.port = s.str("port", "/dev/rdk_lidar");
        c.baud = s.integer("baud", 230400);
        c.lidar_type = s.integer("lidar_type", TYPE_TRIANGLE);
        c.sample_rate = s.integer("sample_rate", 4);
        c.intensity_bit = s.integer("intensity_bit", 8);
        c.intensity = s.flag("intensity", true);
        c.single_channel = s.flag("single_channel", false);
        c.reversion = s.flag("reversion", true);
        c.inverted = s.flag("inverted", true);
        c.frequency = static_cast<float>(s.num("frequency", 10));
        c.range_min = static_cast<float>(s.num("range_min", 0.05));
        c.range_max = static_cast<float>(s.num("range_max", 12));
        return std::make_unique<Lidar>(c);
      });
}

}  // namespace rdk::drivers::ydlidar
