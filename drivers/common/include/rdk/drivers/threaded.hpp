#pragma once

// 实机驱动的公共骨架: 一个线程, 打开设备 -> 读到出错 -> 关掉 -> 过一会儿重连, 状态随时可查。

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "rdk/common/log.hpp"
#include "rdk/hal/device.hpp"

namespace rdk::drivers {

class DeviceThread {
 public:
  DeviceThread() = default;
  DeviceThread(const DeviceThread&) = delete;
  virtual ~DeviceThread() = default;  // 子类析构里必须先调 halt()

  hal::Status state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
  }

 protected:
  /// 打开设备; 失败返回原因, 成功返回空
  virtual std::string open_device() = 0;
  /// 读一次并回调; 返回非空表示设备出错, 需要重连
  virtual std::string pump() = 0;
  virtual void close_device() = 0;

  void launch(const std::string& name) {
    name_ = name;
    stop_ = false;
    set(hal::Health::Starting, "");
    thread_ = std::thread([this] { loop(); });
  }
  void halt() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable()) thread_.join();
    set(hal::Health::Stopped, "");
  }
  bool stopping() const { return stop_; }

 private:
  void set(hal::Health health, const std::string& detail) {
    std::lock_guard<std::mutex> lock(mutex_);
    status_ = {health, detail};
  }
  void loop() {
    std::string last;
    while (!stop_) {
      std::string error = open_device();
      if (error.empty()) {
        set(hal::Health::Ok, "");
        RDK_INFO(name_.c_str(), "设备已打开");
        last.clear();
        while (!stop_ && (error = pump()).empty()) {
        }
        close_device();
      }
      if (stop_) break;
      set(hal::Health::Starting, error);
      if (error != last) RDK_WARN(name_.c_str(), "%s; 2 s 后重试", error.c_str());
      last = error;
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, std::chrono::seconds(2), [this] { return stop_.load(); });
    }
  }

  std::string name_;
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  hal::Status status_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace rdk::drivers
