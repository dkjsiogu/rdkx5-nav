#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <utility>

namespace rdk {

// Keep the gate alive in queued callbacks. Close before destroying the callback target.
class CallbackGate {
 public:
  template <typename F>
  void run(F&& callback) {
    if (closed_) return;
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (closed_ || running_) return;
    running_ = true;
    try {
      callback();
    } catch (...) {
      finish();
      throw;
    }
    finish();
  }

  // A reentrant close leaves cleanup to the end of the current callback.
  void close(std::function<void()> on_close = {}) {
    closed_ = true;
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (finished_) return;
    if (on_close) on_close_ = std::move(on_close);
    if (!running_) finish();
  }

 private:
  void finish() {
    running_ = false;
    if (!on_close_) return;
    finished_ = true;
    auto on_close = std::exchange(on_close_, {});
    on_close();
  }

  std::atomic<bool> closed_{false};
  std::recursive_mutex mutex_;
  bool running_ = false, finished_ = false;
  std::function<void()> on_close_;
};

}  // namespace rdk
