// 主程序主体: 按配置接上驱动, 跑应用层。驱动由调用者登记 (本机版和 ROS2 适配版共用这份)。
//
//   rdk_robot -c config/robot.ini [--set section.key=value]...
//     [--goal x y]        启动后走到这个地图坐标
//     [--record 文件]     录下所有原始传感器数据 (带回电脑用 driver = replay 重放)
//     [--duration 秒]     跑这么久后退出
//     [--list-drivers]

#include "app.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rdk/common/log.hpp"
#include "rdk/drivers/replay.hpp"
#include "rdk/hal/clock.hpp"
#include "rdk/hal/registry.hpp"
#include "rdk/runtime/robot.hpp"
#include "rdk/telemetry/dashboard.hpp"

namespace rdk::app {

namespace {

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

class Recorder : public rdk::runtime::IInputObserver {
 public:
  explicit Recorder(std::unique_ptr<rdk::drivers::replay::LogWriter> writer) : writer_(std::move(writer)) {}
  void on_scan(const rdk::LaserScan& m) override { writer_->write(m); }
  void on_depth(const rdk::DepthImage& m) override { writer_->write(m); }
  void on_imu(const rdk::ImuSample& m) override { writer_->write(m); }
  void on_wheel(const rdk::WheelOdometry& m) override { writer_->write(m); }

 private:
  std::unique_ptr<rdk::drivers::replay::LogWriter> writer_;
};

template <typename Interface>
void list(const char* kind) {
  std::printf("%-8s", kind);
  for (const auto& n : rdk::hal::Registry<Interface>::instance().names()) std::printf(" %s", n.c_str());
  std::printf("\n");
}

}  // namespace

int run_robot(int argc, char** argv) {
  std::string path, record;
  std::vector<std::string> overrides;
  bool have_goal = false;
  rdk::Pose2 goal;
  double duration = -1;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto next = [&]() -> std::string {
        if (i + 1 >= argc) throw rdk::ConfigError("参数缺值: " + a);
        return argv[++i];
      };
      if (a == "-c" || a == "--config") path = next();
      else if (a == "--set") overrides.push_back(next());
      else if (a == "--goal") {
        goal.x = std::stod(next());
        goal.y = std::stod(next());
        have_goal = true;
      } else if (a == "--record") record = next();
      else if (a == "--duration") duration = std::stod(next());
      else if (a == "--list-drivers") {
        list<rdk::hal::ILidar>("lidar");
        list<rdk::hal::IDepthCamera>("depth");
        list<rdk::hal::IImu>("imu");
        list<rdk::hal::IChassis>("chassis");
        std::printf("%-8s", "导航");
        for (const auto& n : rdk::Registry<rdk::nav::INavigation>::instance().names()) std::printf(" %s", n.c_str());
        std::printf("\n");
        return 0;
      } else throw rdk::ConfigError("不认识的参数: " + a);
    }
    if (path.empty()) throw rdk::ConfigError("用法: rdk_robot -c <配置.ini> [--goal x y] [--record 文件]");
    rdk::Config config = rdk::Config::load(path);
    for (const auto& o : overrides) config.override_value(o);

    std::unique_ptr<rdk::nav::INavigation> navigation;
    try {
      navigation = rdk::nav::create_navigation(config);
    } catch (const rdk::ConfigError& e) {
      throw rdk::ConfigError(std::string(e.what()) +
                             "\n  module = nav2 在 ROS2 版主程序 rdk_robot_ros2 里 (adapters/ros2); "
                             "不用 ROS 时加 --set navigation.module=builtin");
    }
    rdk::runtime::Robot robot(config, rdk::hal::create_devices(config), std::move(navigation));
    std::unique_ptr<Recorder> recorder;
    if (!record.empty()) {
      auto writer = rdk::drivers::replay::LogWriter::open(record);
      if (!writer) throw rdk::ConfigError("录包文件写不了: " + record);
      recorder = std::make_unique<Recorder>(std::move(writer));
      robot.set_observer(recorder.get());
    }
    if (!robot.start()) return 1;
    rdk::telemetry::Dashboard dashboard(robot, rdk::telemetry::load_dashboard_config(config.section("dashboard")));
    if (!dashboard.start()) RDK_WARN("robot", "监控页端口打不开, 继续运行");
    for (const auto& key : config.unused()) {
      if (key.rfind("box.", 0) != 0 && key.rfind("world.", 0) != 0 && key.rfind("sim.", 0) != 0) {
        RDK_WARN("config", "没有任何模块读这个配置项 (拼错了?): %s", key.c_str());
      }
    }

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / robot.config().control_rate));
    const double begin = rdk::hal::steady_now();
    double report = begin + 2;
    auto next_tick = Clock::now();
    while (!g_stop && (duration < 0 || rdk::hal::steady_now() - begin < duration)) {
      const double now = rdk::hal::steady_now();
      if (have_goal && now - begin > 2.0) {
        robot.set_goal(goal);
        have_goal = false;
      }
      robot.step(now);
      if (now >= report) {
        report += 2;
        const auto s = robot.snapshot();
        RDK_INFO("robot", "位姿 (%.2f, %.2f, %.0f°) 导航 %s %s%s 匹配 %.0f%% 处理 %.1f ms", s->pose.x, s->pose.y,
                 rdk::rad2deg(s->pose.theta), rdk::nav::name(s->nav.state), s->waiting.empty() ? "" : "停车: ",
                 s->waiting.c_str(), s->localization.score * 100, s->step_ms);
      }
      next_tick += period;
      if (next_tick < Clock::now()) next_tick = Clock::now();  // 跟不上就丢拍, 不连发
      std::this_thread::sleep_until(next_tick);
    }
    RDK_INFO("robot", "退出, 停车");
    dashboard.stop();
    robot.cancel_goal();
    robot.step(rdk::hal::steady_now());
    robot.stop();
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "错误: %s\n", e.what());
    return 1;
  }
}

}  // namespace rdk::app
