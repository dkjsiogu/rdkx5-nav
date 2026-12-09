#include "rdk/drivers/serial_chassis.hpp"

#include <cmath>
#include <cstdio>
#include <mutex>
#include <sstream>

#include "rdk/drivers/serial.hpp"
#include "rdk/drivers/threaded.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::drivers::serial_chassis {

Line parse_line(const std::string& line) {
  Line out;
  std::istringstream in(line);
  std::string tag;
  in >> tag;
  if (tag == "O") {
    Twist2 t;
    if (in >> t.v >> t.w && std::isfinite(t.v) && std::isfinite(t.w)) out.odometry = t;
  } else if (tag == "E") {
    std::string rest;
    std::getline(in, rest);
    out.error = rest.empty() ? "故障" : rest.substr(1);
  }
  return out;
}

std::string format_command(const Twist2& t) {
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "V %.3f %.3f\n", t.v, t.w);
  return buffer;
}

namespace {

constexpr char kWriteError[] = "串口写入失败";

class Chassis : public hal::IChassis, private DeviceThread {
 public:
  Chassis(std::string port, int baud, bool odometry) : port_(std::move(port)), baud_(baud), odometry_(odometry) {}
  ~Chassis() override { stop(); }
  std::string description() const override { return "串口文本协议底盘 @ " + port_; }
  hal::Status status() const override {
    if (const char* fault = link_fault_) return {hal::Health::Failed, fault};
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      if (!fault_.empty()) return {hal::Health::Failed, fault_};
    }
    return state();
  }
  bool has_odometry() const override { return odometry_; }
  bool start(hal::Sink<WheelOdometry> sink) override {
    sink_ = std::move(sink);
    launch("chassis");
    return true;
  }
  void command(const Twist2& velocity) override {
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (!serial_.is_open() || link_fault_) return;
    const std::string line = format_command(velocity);
    if (!serial_.write(line.data(), line.size())) latch_fault(kWriteError);
  }
  void stop() override {
    command({});
    halt();
  }

 private:
  const char* latch_fault(const char* reason) {
    const char* previous = nullptr;
    link_fault_.compare_exchange_strong(previous, reason);
    return previous ? previous : reason;
  }

  std::string open_device() override {
    std::lock_guard<std::mutex> lock(write_mutex_);
    pending_.clear();
    last_ = hal::steady_now();
    const std::string error = serial_.open(port_, baud_);
    if (!error.empty() || !link_fault_) return error;
    // The first stop may meet an unfinished line at the receiver. Follow it with a complete stop.
    // A bare newline could complete a pending motion command.
    const std::string zero = format_command({});
    const std::string stop = zero + zero;
    if (!serial_.write(stop.data(), stop.size())) {
      serial_.close();
      return kWriteError;
    }
    link_fault_ = nullptr;
    return "";
  }
  std::string pump() override {
    char buffer[256];
    const int n = serial_.read(buffer, sizeof(buffer), 100);
    if (n < 0) return latch_fault("串口读取失败");
    if (const char* fault = link_fault_) return fault;
    pending_.append(buffer, static_cast<std::size_t>(n));
    std::size_t end;
    const double now = hal::steady_now();
    while ((end = pending_.find('\n')) != std::string::npos) {
      const Line line = parse_line(pending_.substr(0, end));
      pending_.erase(0, end + 1);
      if (line.odometry) {
        last_ = now;
        sink_({now, *line.odometry});
      }
      if (line.error) {
        std::lock_guard<std::mutex> lock(error_mutex_);
        fault_ = *line.error;
      }
    }
    if (pending_.size() > 4096) pending_.clear();
    if (odometry_ && now - last_ > 2.0) return latch_fault("2 s 没有收到里程计行");
    return "";
  }
  void close_device() override {
    std::lock_guard<std::mutex> lock(write_mutex_);
    serial_.close();
  }

  std::string port_;
  int baud_;
  bool odometry_;
  SerialPort serial_;
  std::atomic<const char*> link_fault_{nullptr};
  std::mutex write_mutex_;
  mutable std::mutex error_mutex_;
  std::string fault_, pending_;
  hal::Sink<WheelOdometry> sink_;
  double last_ = 0;
};

}  // namespace

void register_drivers() {
  hal::Registry<hal::IChassis>::instance().add(
      "serial_text", [](const Section& s, const Config&) -> std::unique_ptr<hal::IChassis> {
        return std::make_unique<Chassis>(s.str("port", "/dev/rdk_base"), s.integer("baud", 115200),
                                         s.flag("odometry", true));
      });
}

}  // namespace rdk::drivers::serial_chassis
