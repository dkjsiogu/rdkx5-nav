// 点亮驱动: 只起驱动本身 (不起运行时和导航), 看数据进没进来、格式对不对。像拼积木, 一块一块加。
//
//   rdk_check -c config/robot.ini                    配置里的全部设备, 每秒刷新, Ctrl+C 结束
//   rdk_check -c config/robot.ini lidar imu          只点亮这几个
//   rdk_check lidar=ydlidar lidar.port=/dev/ttyUSB0  不要配置文件, 直接试一个驱动
//   rdk_check -c config/robot.ini --seconds 8        看 8 秒给结论后退出 (退出码 0 = 没有错误)
//   rdk_check -c config/robot.ini chassis --drive    试底盘指令: 轮子会转, 先架空
//   rdk_check --list                                 有哪些驱动
//   rdk_check ... --verbose                          连厂商 SDK 自己打的日志一起看 (默认丢掉, 免得顶掉画面)
//
// 设备名: lidar depth depth_aux imu chassis。名字=驱动 选驱动, 名字.键=值 设参数。
// 车停平地不动时看结论 (IMU 和里程计的几项按静止判断)。

#include "app.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rdk/common/log.hpp"
#include "rdk/diag/check.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::app {
namespace {

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

FILE* g_out = stdout;  ///< 本程序的画面写这里

/// 有的厂商 SDK 直接往 stdout 打日志, 会把画面顶掉: 自己的画面走一份复制出来的描述符, 原来的 stdout 接到 /dev/null
void hide_sdk_output() {
  std::fflush(stdout);
  const int keep = dup(STDOUT_FILENO);
  const int null = open("/dev/null", O_WRONLY);
  FILE* copy = keep >= 0 && null >= 0 ? fdopen(keep, "w") : nullptr;
  if (copy && dup2(null, STDOUT_FILENO) >= 0) g_out = copy;
  if (null >= 0) close(null);
}

const std::vector<std::string> kSections{"lidar", "depth", "depth_aux", "imu", "chassis"};

const char* label(const std::string& section) {  // 每个都占 4 列宽
  if (section == "lidar") return "雷达";
  if (section == "depth") return "深度";
  if (section == "depth_aux") return "补深";
  if (section == "imu") return "IMU ";
  return "底盘";
}

struct Style {
  bool colour = false;
  std::string paint(const char* code, const std::string& s) const {
    return colour ? "\x1b[" + std::string(code) + "m" + s + "\x1b[0m" : s;
  }
  std::string mark(diag::Level l) const {
    switch (l) {
      case diag::Level::Ok: return paint("32", "✓");
      case diag::Level::Warn: return paint("33", "!");
      case diag::Level::Fail: return paint("31", "✗");
      case diag::Level::Wait: return paint("2", "…");
    }
    return "?";
  }
  std::string verdict(diag::Level l) const {
    switch (l) {
      case diag::Level::Ok: return paint("32", "✓ 正常");
      case diag::Level::Warn: return paint("33", "! 注意");
      case diag::Level::Fail: return paint("31", "✗ 错误");
      case diag::Level::Wait: return paint("2", "… 等待");
    }
    return "?";
  }
};

using Probes = std::vector<std::unique_ptr<diag::Probe>>;

/// 打印一遍, 返回有几个设备没过 (错误或还在等)
int render(const Probes& probes, const Style& style, double elapsed) {
  const double now = hal::steady_now();
  std::vector<diag::Report> reports;
  for (const auto& p : probes) reports.push_back(p->report(now));
  std::fprintf(g_out, "已运行 %.0f s\n\n设备  驱动          结论      频率\n", elapsed);
  int bad = 0;
  for (std::size_t i = 0; i < probes.size(); ++i) {
    const auto level = reports[i].level();
    bad += level == diag::Level::Fail || level == diag::Level::Wait;
    std::fprintf(g_out, "%s  %-12s  %s  ", label(probes[i]->section()), probes[i]->driver().c_str(),
                style.verdict(level).c_str());
    if (reports[i].rate > 0) std::fprintf(g_out, "%6.1f Hz\n", reports[i].rate);
    else std::fprintf(g_out, "    --\n");
  }
  for (std::size_t i = 0; i < probes.size(); ++i) {
    std::fprintf(g_out, "\n%s  %s\n", label(probes[i]->section()), probes[i]->description().c_str());
    for (const auto& item : reports[i].items) std::fprintf(g_out, "  %s %s\n", style.mark(item.level).c_str(), item.text.c_str());
    if (!reports[i].preview.empty()) std::fprintf(g_out, "  %s\n", style.paint("2", reports[i].preview).c_str());
  }
  std::fflush(g_out);
  return bad;
}

void pause_for(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }

/// 给底盘发一段指令, 返回最后 0.8 s 里程计的平均值
Twist2 drive_phase(diag::Probe& probe, const Twist2& command, double seconds) {
  const double begin = hal::steady_now();
  while (!g_stop && hal::steady_now() - begin < seconds) {
    probe.chassis()->command(command);
    pause_for(0.05);
  }
  const auto samples = probe.odometry_since(hal::steady_now() - 0.8);
  Twist2 mean;
  for (const auto& s : samples) {
    mean.v += s.twist.v / samples.size();
    mean.w += s.twist.w / samples.size();
  }
  return mean;
}

int drive_test(diag::Probe& probe, const Style& style, bool confirmed) {
  hal::IChassis& chassis = *probe.chassis();
  const bool odometry = chassis.has_odometry();
  std::fprintf(g_out, "底盘指令检查: %s\n车轮会转 (前进 0.08 m/s, 左转 0.4 rad/s, 各 1.5 s)。先把车轮架空, 手边有急停。\n",
              probe.description().c_str());
  if (!confirmed) {
    std::fprintf(g_out, "输入 yes 继续: ");
    std::fflush(g_out);
    std::string answer;
    if (!std::getline(std::cin, answer) || answer != "yes") {
      std::fprintf(g_out, "没有动车\n");
      return 1;
    }
  }
  // 等驱动连上
  const double begin = hal::steady_now();
  while (!g_stop && hal::steady_now() - begin < 5) {
    const auto level = probe.report(hal::steady_now()).level();
    if (level != diag::Level::Wait && level != diag::Level::Fail && hal::steady_now() - begin > 1) break;
    pause_for(0.1);
  }
  if (g_stop) return 1;
  int failed = 0;
  auto judge = [&](const char* name, const char* wheels, double wanted, double got, double other) {
    if (!odometry) {
      std::fprintf(g_out, "  %s: 没有里程计, 请看车轮 -> %s\n", name, wheels);
      return;
    }
    const bool ok = got * wanted > 0 && std::abs(got) > 0.4 * std::abs(wanted);
    const char* why = ok ? "方向和大小对得上" : got * wanted < 0 && std::abs(got) > 0.02 ? "方向反了" : "响应太小或没响应";
    std::fprintf(g_out, "  %s %s: 指令 %+.2f, 里程计 %+.2f (另一轴 %+.2f) %s\n",
                style.mark(ok ? diag::Level::Ok : diag::Level::Fail).c_str(), name, wanted, got, other, why);
    failed += !ok;
  };
  const Twist2 forward = drive_phase(probe, {0.08, 0}, 1.5);
  drive_phase(probe, {}, 0.7);
  if (!g_stop) judge("前进", "两个轮子都应该向车头方向转", 0.08, forward.v, forward.w);
  const Twist2 left = g_stop ? Twist2{} : drive_phase(probe, {0, 0.4}, 1.5);
  drive_phase(probe, {}, 0.7);
  if (!g_stop) judge("左转", "右轮向前, 左轮向后", 0.4, left.w, left.v);
  chassis.command({});
  std::fprintf(g_out, "已发停车。%s\n", "拔线或强杀本程序后底盘应在 0.3 s 内自己停, 这一项要手动试。");
  return failed ? 2 : 0;
}

int usage() {
  std::fprintf(stderr,
               "用法: rdk_check [-c 配置.ini] [设备 ...] [--seconds N] [--set 节.键=值] [--drive [--yes]] [--list] [--verbose]\n"
               "  设备: lidar depth depth_aux imu chassis; 名字=驱动 选驱动, 名字.键=值 设参数\n"
               "  例:   rdk_check -c config/robot.ini lidar\n"
               "        rdk_check imu=witmotion imu.port=/dev/ttyUSB0\n");
  return 1;
}

}  // namespace

int run_check(int argc, char** argv) {
  std::string path;
  std::vector<std::string> overrides, selected;
  double seconds = -1;
  bool drive = false, yes = false, verbose = false;
  auto known = [](const std::string& s) { return std::find(kSections.begin(), kSections.end(), s) != kSections.end(); };
  auto select = [&selected](const std::string& s) {
    if (std::find(selected.begin(), selected.end(), s) == selected.end()) selected.push_back(s);
  };
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto next = [&]() -> std::string {
        if (i + 1 >= argc) throw ConfigError("参数缺值: " + a);
        return argv[++i];
      };
      const auto equals = a.find('=');
      if (a == "-c" || a == "--config") path = next();
      else if (a == "--seconds") seconds = std::stod(next());
      else if (a == "--set") overrides.push_back(next());
      else if (a == "--drive") drive = true;
      else if (a == "--yes") yes = true;
      else if (a == "--verbose") verbose = true;
      else if (a == "--list") {
        auto list = [](const char* kind, const std::vector<std::string>& names) {
          std::printf("%s ", kind);
          for (const auto& n : names) std::printf(" %s", n.c_str());
          std::printf("\n");
        };
        list(label("lidar"), hal::Registry<hal::ILidar>::instance().names());
        list(label("depth"), hal::Registry<hal::IDepthCamera>::instance().names());
        list(label("imu"), hal::Registry<hal::IImu>::instance().names());
        list(label("chassis"), hal::Registry<hal::IChassis>::instance().names());
        return 0;
      } else if (equals != std::string::npos && a[0] != '-') {
        const std::string key = a.substr(0, equals);
        const auto dot = key.find('.');
        const std::string section = key.substr(0, dot);
        if (!known(section)) return usage();
        overrides.push_back(dot == std::string::npos ? section + ".driver=" + a.substr(equals + 1) : a);
        select(section);
      } else if (known(a)) {
        select(a);
      } else {
        return usage();
      }
    }
    if (path.empty() && selected.empty()) return usage();
    Config config = path.empty() ? Config::parse("") : Config::load(path);
    for (const auto& o : overrides) config.override_value(o);
    if (selected.empty()) {
      for (const auto& s : kSections) {
        if (config.section(s).str("driver", "none") != "none") select(s);
      }
    }
    if (drive) {
      selected = {"chassis"};
      if (!yes && !isatty(STDIN_FILENO)) throw ConfigError("--drive 要在终端里确认 (脚本里加 --yes)");
    }

    if (!verbose) {
      set_log_level(LogLevel::Error);  // 驱动连不上的原因在状态里显示, 不让日志把画面顶掉
      hide_sdk_output();
    }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    Probes probes;
    for (const auto& s : selected) probes.push_back(diag::open_probe(config, s));
    Style style;
    style.colour = isatty(fileno(g_out));

    if (drive) {
      const int code = drive_test(*probes.front(), style, yes);
      probes.front()->stop();
      return code;
    }
    const double begin = hal::steady_now();
    double next = begin + 1;
    int bad = static_cast<int>(probes.size());
    while (!g_stop) {
      const double now = hal::steady_now();
      if (seconds > 0 && now - begin >= seconds) break;
      if (seconds <= 0 && now >= next) {
        next += 1;
        if (style.colour) std::fprintf(g_out, "\x1b[H\x1b[J");  // 终端里原地刷新
        else std::fprintf(g_out, "\n");
        bad = render(probes, style, now - begin);
      }
      for (auto& p : probes) p->poll(now);
      pause_for(0.1);
    }
    if (seconds > 0) bad = render(probes, style, hal::steady_now() - begin);
    for (auto& p : probes) p->stop();
    return bad ? 2 : 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "错误: %s\n", e.what());
    return 1;
  }
}

}  // namespace rdk::app
