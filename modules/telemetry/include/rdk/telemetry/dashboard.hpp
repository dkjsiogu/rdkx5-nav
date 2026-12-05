#pragma once

// 浏览器监控页 (代替 rviz): 看地图、位姿、雷达、低矮障碍、路径和各传感器状态, 点地图下目标。
//
// 默认只监听 127.0.0.1; 从电脑上看用 ssh -L 8080:127.0.0.1:8080 转发。它能让车动, 监听到局域网上
// 等于局域网里任何人都能开车。写操作要求自定义请求头并核对 Host, 挡住别的网页偷偷发请求。

#include <atomic>
#include <string>
#include <thread>

#include "rdk/runtime/robot.hpp"

namespace rdk::telemetry {

struct DashboardConfig {
  std::string bind = "127.0.0.1";
  int port = 8080;                 ///< 0 = 不开
  std::string map_prefix = "map";  ///< "保存地图" 按钮写到哪
};
DashboardConfig load_dashboard_config(const Section& section);

class Dashboard {
 public:
  Dashboard(runtime::Robot& robot, DashboardConfig config) : robot_(robot), config_(std::move(config)) {}
  ~Dashboard() { stop(); }
  bool start();
  void stop();

  /// 处理一个请求, 返回完整的 HTTP 响应 (和网络分开, 方便测试)
  std::string handle(const std::string& request);

 private:
  void serve();
  std::string state_json() const;
  std::string grid_binary() const;
  std::string depth_binary() const;

  runtime::Robot& robot_;
  DashboardConfig config_;
  int listener_ = -1;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

}  // namespace rdk::telemetry
