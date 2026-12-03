#include "rdk/drivers/witmotion.hpp"

#include "rdk/drivers/serial.hpp"
#include "rdk/drivers/threaded.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::drivers::witmotion {

std::vector<ImuSample> Parser::feed(const std::uint8_t* data, std::size_t size) {
  buffer_.insert(buffer_.end(), data, data + size);
  std::vector<ImuSample> out;
  std::size_t at = 0;
  while (buffer_.size() - at >= 11) {
    if (buffer_[at] != 0x55) {
      ++at;
      continue;
    }
    std::uint8_t sum = 0;
    for (int i = 0; i < 10; ++i) sum = static_cast<std::uint8_t>(sum + buffer_[at + i]);
    if (sum != buffer_[at + 10]) {
      ++bad_;
      ++at;  // 从下一个字节重新对帧
      continue;
    }
    auto axis = [&](int k) {
      return static_cast<std::int16_t>(buffer_[at + 2 + 2 * k] | (buffer_[at + 3 + 2 * k] << 8)) / 32768.0;
    };
    const std::uint8_t type = buffer_[at + 1];
    const Eigen::Vector3d v(axis(0), axis(1), axis(2));
    if (type == 0x51) {
      accel_ = v * 16 * 9.80665;
    } else if (type == 0x52 && accel_) {
      ImuSample s;
      s.accel = *accel_;
      s.gyro = v * deg2rad(2000);
      out.push_back(s);
    }
    at += 11;
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(at));
  return out;
}

namespace {

class Imu : public hal::IImu, private DeviceThread {
 public:
  Imu(std::string port, int baud) : port_(std::move(port)), baud_(baud) {}
  ~Imu() override { halt(); }
  std::string description() const override { return "WitMotion 九轴 @ " + port_; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<ImuSample> sink) override {
    sink_ = std::move(sink);
    launch("imu");
    return true;
  }
  void stop() override { halt(); }

 private:
  std::string open_device() override {
    parser_ = Parser();
    last_ = hal::steady_now();
    return serial_.open(port_, baud_);
  }
  std::string pump() override {
    std::uint8_t buffer[512];
    const int n = serial_.read(buffer, sizeof(buffer), 100);
    if (n < 0) return "串口读取失败";
    const double now = hal::steady_now();
    for (auto& s : parser_.feed(buffer, static_cast<std::size_t>(n))) {
      s.stamp = now;
      last_ = now;
      sink_(std::move(s));
    }
    if (now - last_ > 2.0) return "2 s 没有解析出数据 (波特率或输出内容不对?)";
    return "";
  }
  void close_device() override { serial_.close(); }

  std::string port_;
  int baud_;
  SerialPort serial_;
  Parser parser_;
  hal::Sink<ImuSample> sink_;
  double last_ = 0;
};

}  // namespace

void register_drivers() {
  hal::Registry<hal::IImu>::instance().add("witmotion",
                                           [](const Section& s, const Config&) -> std::unique_ptr<hal::IImu> {
                                             return std::make_unique<Imu>(s.str("port", "/dev/rdk_imu"),
                                                                          s.integer("baud", 115200));
                                           });
}

}  // namespace rdk::drivers::witmotion
