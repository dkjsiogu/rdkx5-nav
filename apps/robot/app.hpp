#pragma once

namespace rdk::app {

/// 解析命令行、读配置、接设备、跑到收到信号为止。调用前先把要用的驱动登记好
int run_robot(int argc, char** argv);

}  // namespace rdk::app
