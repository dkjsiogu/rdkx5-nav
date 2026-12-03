#pragma once

namespace rdk::app {

/// rdk_check 主体。驱动要先登记好 (本机版和 ROS2 版共用这份)
int run_check(int argc, char** argv);

}  // namespace rdk::app
