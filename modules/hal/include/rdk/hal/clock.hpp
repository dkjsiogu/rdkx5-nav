#pragma once

#include <chrono>

namespace rdk::hal {

/// 实机用的时钟: steady_clock 的秒数。仿真和回放驱动用它们自己推进的时间。
inline double steady_now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace rdk::hal
