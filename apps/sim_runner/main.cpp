// 确定性场景运行器: 用仿真驱动跑整套应用层, 虚拟时间 (通常比实时快), 同样的种子同样的结果。
//
//   rdk_sim_run config/sim/mixed.ini [--seed N] [--set section.key=value]...
//     [--no-low]                只用 2D 雷达 (对照)
//     [--goal x y]              覆盖场景目标
//     [--kill-depth-after S]    发目标 S 秒后让深度相机停止出图 (故障注入)
//     [--timeout S]  [--png out.png]  [--json out.json]  [--save-map prefix]
//
// 退出码: 0 到达且零碰撞; 2 到达但碰过; 3 没到达; 4 配置或启动错误

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "rdk/common/config.hpp"
#include "rdk/common/log.hpp"
#include "rdk/common/png.hpp"
#include "rdk/drivers/sim.hpp"
#include "rdk/nav_builtin/builtin.hpp"
#include "rdk/runtime/robot.hpp"

namespace {

using rdk::Pose2;

struct Options {
  std::string scenario, png, json, save_map;
  std::vector<std::string> overrides;
  double timeout = 120, kill_depth = -1;
  bool goal_set = false, quiet = false;
  bool blank_depth = false, expect_depth_unavailable = false;
  double goal_x = 0, goal_y = 0;
};

/// 雷达扫描面以下的盒子在代价地图里还剩多少 (致命格占底面采样点的比例, 3x3 邻域)
double footprint_fraction(const rdk::Grid<std::uint8_t>& map, const rdk::drivers::sim::Box& b, const Pose2& map_from_world) {
  int total = 0, hit = 0;
  for (double lx = -b.sx / 2 + 0.025; lx < b.sx / 2; lx += 0.05) {
    for (double ly = -b.sy / 2 + 0.025; ly < b.sy / 2; ly += 0.05) {
      const Pose2 w = Pose2{b.x, b.y, b.yaw} * Pose2{lx, ly, 0};
      const Pose2 m = map_from_world * w;
      const int i = map.col(m.x), j = map.row(m.y);
      if (!map.inside(i, j)) continue;
      ++total;
      bool found = false;
      for (int dj = -1; dj <= 1 && !found; ++dj) {
        for (int di = -1; di <= 1; ++di) {
          if (map.inside(i + di, j + dj) && map.at(i + di, j + dj) == rdk::nav::kLethal) found = true;
        }
      }
      hit += found;
    }
  }
  return total ? static_cast<double>(hit) / total : -1;
}

void draw(const std::string& path, const rdk::runtime::Snapshot& s, const rdk::drivers::sim::World& world,
          const std::vector<Pose2>& truth, const Pose2& map_from_world, const Pose2& goal) {
  if (!s.costmap) return;
  // 画布范围: 场景里所有盒子
  double x0 = -1, y0 = -1, x1 = 1, y1 = 1;
  for (const auto& b : world.boxes()) {
    const Pose2 c = map_from_world * Pose2{b.x, b.y, 0};
    const double r = std::hypot(b.sx, b.sy) / 2;
    x0 = std::min(x0, c.x - r);
    y0 = std::min(y0, c.y - r);
    x1 = std::max(x1, c.x + r);
    y1 = std::max(y1, c.y + r);
  }
  const double scale = std::min(140.0, 1400.0 / std::max(x1 - x0, y1 - y0));
  rdk::Image img(static_cast<int>((x1 - x0) * scale) + 20, static_cast<int>((y1 - y0) * scale) + 20, 235);
  auto px = [&](double x) { return static_cast<int>((x - x0) * scale) + 10; };
  auto py = [&](double y) { return static_cast<int>((y1 - y) * scale) + 10; };
  const rdk::Grid<std::uint8_t>& g = *s.costmap;
  for (int v = 0; v < img.height; ++v) {
    for (int u = 0; u < img.width; ++u) {
      const double x = x0 + (u - 10) / scale, y = y1 - (v - 10) / scale;
      const std::uint8_t c = g.inside(g.col(x), g.row(y)) ? g.at(g.col(x), g.row(y)) : rdk::nav::kUnknown;
      if (c == rdk::nav::kLethal) img.set(u, v, 40, 40, 40);
      else if (c == rdk::nav::kInscribed) img.set(u, v, 170, 170, 190);
      else if (c == rdk::nav::kUnknown) img.set(u, v, 205, 205, 205);
      else if (c > 0) img.set(u, v, 250 - c / 5, 250 - c / 5, 252);
      else img.set(u, v, 252, 252, 252);
    }
  }
  auto dot = [&](double x, double y, int r, int red, int green, int blue) {
    for (int a = -r; a <= r; ++a) {
      for (int b = -r; b <= r; ++b) img.set(px(x) + a, py(y) + b, red, green, blue);
    }
  };
  auto line = [&](const Pose2& a, const Pose2& b, int r, int red, int green, int blue) {
    const int n = std::max(1, static_cast<int>(a.distance(b) * scale));
    for (int i = 0; i <= n; ++i) {
      dot(a.x + (b.x - a.x) * i / n, a.y + (b.y - a.y) * i / n, r, red, green, blue);
    }
  };
  for (const auto& p : s.low_obstacles) dot(p.x(), p.y(), 1, 220, 30, 30);
  for (const auto& b : world.boxes()) {
    const bool low = b.z0 == 0 && b.h < 0.18;
    const bool overhang = b.z0 > 0;
    const int r = low ? 240 : overhang ? 140 : 90, gg = low ? 140 : overhang ? 80 : 90, bb = low ? 0 : overhang ? 190 : 90;
    const double c[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (int k = 0; k < 4; ++k) {
      const Pose2 p = map_from_world * (Pose2{b.x, b.y, b.yaw} * Pose2{c[k][0] * b.sx / 2, c[k][1] * b.sy / 2, 0});
      const Pose2 q = map_from_world * (Pose2{b.x, b.y, b.yaw} * Pose2{c[(k + 1) % 4][0] * b.sx / 2, c[(k + 1) % 4][1] * b.sy / 2, 0});
      line(p, q, 1, r, gg, bb);
    }
  }
  for (std::size_t i = 1; i < truth.size(); ++i) line(map_from_world * truth[i - 1], map_from_world * truth[i], 1, 30, 80, 220);
  dot(goal.x, goal.y, 4, 20, 160, 40);
  rdk::write_png(path, img);
}

int run(const Options& o) {
  rdk::Config config = rdk::Config::load(o.scenario);
  for (const auto& a : o.overrides) config.override_value(a);
  auto world = std::make_shared<rdk::drivers::sim::World>(config);
  rdk::runtime::Robot robot(config, rdk::drivers::sim::make_devices(world, false), rdk::nav::create_navigation(config));
  if (!robot.start()) return 4;

  const Pose2 start = world->start_pose();
  // 建图模式下地图系 = 开机时的车体系; 定位模式下地图来自之前从同一起点建的图
  const Pose2 map_from_world = start.inverse();
  std::vector<Pose2> waypoints = world->waypoints();
  if (o.goal_set) waypoints = {Pose2{o.goal_x, o.goal_y, 0}};
  std::size_t waypoint = 0;
  const Pose2 goal_world = waypoints.back();
  const Pose2 goal = map_from_world * goal_world;
  const double period = 1.0 / robot.config().control_rate;
  const double begin = world->time();
  double next_control = begin, next_record = begin, goal_time = -1, done_time = -1;
  double waypoint_time = -1;
  double killed_at = -1, last_motion = -1, travelled_after = 0, max_error = 0, max_drift = 0, end_error = 0;
  double zero_since = -1, distance_before_fault = 0;
  bool moving_before_fault = false, held_stop = true;
  double step_sum = 0, step_max = 0, path_length = 0;
  long steps = 0;
  std::vector<Pose2> truth;
  struct Coverage {
    double max = 0, close = -1;
  };
  std::map<std::string, Coverage> coverage;
  // 车周围 1.5 m 内的低矮记忆格, 按 "相对车的位置" 摆到真值里, 离真实障碍轮廓多远 (决定会不会撞)
  std::vector<double> memory_error;
  std::string waiting;
  Pose2 previous = world->truth();

  while (world->time() - begin < o.timeout) {
    world->advance(0.01);
    const double now = world->time();
    if (now + 1e-9 < next_control) continue;
    next_control += period;
    if (goal_time < 0 && now - begin > 2.0) {
      robot.set_goal(map_from_world * waypoints[0]);
      goal_time = now;
    }
    robot.step(now);
    const auto s = robot.snapshot();
    step_sum += s->step_ms;
    step_max = std::max(step_max, s->step_ms);
    ++steps;
    waiting = s->waiting;
    const Pose2 here = world->truth();
    path_length += previous.distance(here);
    const bool zero = s->command.v == 0 && s->command.w == 0;
    const bool depth_unavailable = waiting == "深度相机没有有效数据";
    if (o.expect_depth_unavailable) {
      held_stop &= zero && path_length == 0 && (goal_time < 0 || depth_unavailable);
    }
    if (killed_at >= 0) {
      travelled_after += previous.distance(here);
      if (std::abs(world->truth_speed()) > 0.02) last_motion = now - killed_at;
      if (!zero) zero_since = -1;
      else if (zero_since < 0) zero_since = now;
      if (now - killed_at >= robot.config().depth_timeout + period - 1e-6) {
        held_stop &= zero && (o.blank_depth ? depth_unavailable : waiting == "深度相机没有数据");
      }
    }
    previous = here;
    if (goal_time >= 0 && s->costmap) {
      const double error = s->pose.distance(map_from_world * here);
      max_error = std::max(max_error, error);
      end_error = error;
      max_drift = std::max(max_drift, s->odom.distance(map_from_world * here));
      if (steps % 5 == 0) {
        const Pose2 world_from_map = here * s->pose.inverse();
        for (const auto& p : s->low_obstacles) {
          if ((p - Eigen::Vector2d(s->pose.x, s->pose.y)).norm() > 1.5) continue;
          const Eigen::Vector2d w = world_from_map * p;
          double best = 1e9;
          for (const auto& b : world->boxes()) best = std::min(best, b.distance(w.x(), w.y()));
          memory_error.push_back(best);
        }
      }
      for (const auto& b : world->boxes()) {
        if (b.z0 != 0 || b.h >= 0.18) continue;
        const double f = footprint_fraction(*s->costmap, b, map_from_world);
        if (f < 0) continue;
        auto& c = coverage[b.name];
        c.max = std::max(c.max, f);
        if (b.distance(here.x, here.y) < 0.55) c.close = c.close < 0 ? f : std::min(c.close, f);
      }
    }
    if (now >= next_record) {
      next_record += 0.1;
      truth.push_back(here);
    }
    if (o.kill_depth >= 0 && killed_at < 0 && goal_time >= 0 && now - goal_time >= o.kill_depth) {
      moving_before_fault = path_length > 0.05 && !zero && waiting.empty() && std::abs(world->truth_speed()) > 0.02;
      distance_before_fault = path_length;
      if (o.blank_depth) world->blank_depth();
      else world->fail_depth();
      killed_at = now;
    }
    if (killed_at >= 0) {
      if (now - killed_at > 6) break;
      continue;
    }
    if (goal_time >= 0 && now - std::max(goal_time, waypoint_time) > 0.5 &&
        (s->nav.state == rdk::nav::State::Succeeded || s->nav.state == rdk::nav::State::Failed)) {
      if (s->nav.state == rdk::nav::State::Succeeded && waypoint + 1 < waypoints.size()) {
        robot.set_goal(map_from_world * waypoints[++waypoint]);
        waypoint_time = now;
        continue;
      }
      if (done_time < 0) done_time = now;
      if (now - done_time > 0.5) break;
    }
  }
  if (!o.save_map.empty()) {
    robot.request_map_save(o.save_map);
    robot.step(world->time());
  }
  const auto s = robot.snapshot();
  const double goal_error = world->truth().distance(goal_world);
  const auto collisions = world->collisions();
  const bool reached = s->nav.state == rdk::nav::State::Succeeded && waypoint + 1 == waypoints.size() && goal_error < 0.30;

  std::ostringstream j;
  j << "{\"reached\": " << (reached ? "true" : "false") << ", \"state\": \"" << rdk::nav::name(s->nav.state)
    << "\", \"goal_error_m\": " << goal_error << ", \"duration_s\": " << (done_time >= 0 ? done_time - goal_time : -1)
    << ", \"path_length_m\": " << path_length << ", \"collisions\": " << collisions.size() << ", \"collided\": [";
  for (std::size_t i = 0; i < collisions.size(); ++i) j << (i ? ", " : "") << "\"" << collisions[i] << "\"";
  j << "], \"localization_error_max_m\": " << max_error << ", \"localization_error_end_m\": " << end_error
    << ", \"odom_drift_max_m\": " << max_drift << ", \"keyframes\": " << s->localization.keyframes
    << ", \"loops\": " << s->localization.loops << ", \"recoveries\": " << s->nav.recoveries << ", \"waypoints_done\": " << waypoint + (s->nav.state == rdk::nav::State::Succeeded) 
    << ", \"low_box_in_costmap\": {";
  bool first = true;
  for (const auto& [name, c] : coverage) {
    j << (first ? "" : ", ") << "\"" << name << "\": {\"max\": " << c.max << ", \"min_when_close\": " << c.close << "}";
    first = false;
  }
  std::sort(memory_error.begin(), memory_error.end());
  auto quantile = [&](double q) {
    return memory_error.empty() ? 0.0 : memory_error[static_cast<std::size_t>(q * (memory_error.size() - 1))];
  };
  j << "}, \"low_memory_offset_m\": {\"p50\": " << quantile(0.5) << ", \"p95\": " << quantile(0.95) << ", \"p99\": "
    << quantile(0.99) << "}";
  j << ", \"step_ms_mean\": " << (steps ? step_sum / steps : 0) << ", \"step_ms_max\": " << step_max;
  if (killed_at >= 0) {
    j << ", \"fault_moving_before\": " << (moving_before_fault ? "true" : "false")
      << ", \"fault_distance_before_m\": " << distance_before_fault
      << ", \"fault_zero_s\": " << (zero_since < 0 ? -1 : zero_since - killed_at)
      << ", \"fault_last_motion_s\": " << std::max(0.0, last_motion) << ", \"fault_distance_m\": " << travelled_after
      << ", \"fault_waiting\": \"" << waiting << "\"";
  }
  j << ", \"sim_seconds\": " << world->time() - begin << "}";
  std::printf("RESULT %s\n", j.str().c_str());
  if (!o.json.empty()) std::ofstream(o.json) << j.str() << "\n";
  if (!o.png.empty()) draw(o.png, *s, *world, truth, map_from_world, goal);
  robot.stop();
  for (const auto& key : config.unused()) {
    if (key.rfind("box.", 0) != 0) RDK_DEBUG("config", "没用到的配置项: %s", key.c_str());
  }
  if (o.kill_depth >= 0) {
    const bool stopped_in_time = zero_since >= 0 && zero_since - killed_at <= robot.config().depth_timeout + period + 1e-6;
    const bool observed = killed_at >= 0 && world->time() - killed_at >= 6;
    return (moving_before_fault && stopped_in_time && held_stop && observed && last_motion < 2.0 && collisions.empty())
               ? 0 : 3;
  }
  if (o.expect_depth_unavailable) return goal_time >= 0 && held_stop && collisions.empty() ? 0 : 3;
  if (!reached) return 3;
  return collisions.empty() ? 0 : 2;
}

}  // namespace

int main(int argc, char** argv) {
  Options o;
  rdk::nav_builtin::register_navigation();  // 场景测试用自带导航: 纯 C++, 虚拟时间, 结果可复现
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      auto next = [&]() -> std::string {
        if (i + 1 >= argc) throw rdk::ConfigError("参数缺值: " + a);
        return argv[++i];
      };
      if (a == "--set") o.overrides.push_back(next());
      else if (a == "--seed") o.overrides.push_back("sim.seed=" + next());
      else if (a == "--no-low") o.overrides.push_back("robot.low_obstacle=false");
      else if (a == "--goal") {
        o.goal_x = std::stod(next());
        o.goal_y = std::stod(next());
        o.goal_set = true;
      } else if (a == "--kill-depth-after" || a == "--zero-depth-after") {
        o.kill_depth = std::stod(next());
        o.blank_depth = a == "--zero-depth-after";
      } else if (a == "--expect-depth-unavailable") o.expect_depth_unavailable = true;
      else if (a == "--timeout") o.timeout = std::stod(next());
      else if (a == "--png") o.png = next();
      else if (a == "--json") o.json = next();
      else if (a == "--save-map") o.save_map = next();
      else if (a == "--quiet") o.quiet = true;
      else if (o.scenario.empty() && a[0] != '-') o.scenario = a;
      else throw rdk::ConfigError("不认识的参数: " + a);
    }
    if (o.scenario.empty()) throw rdk::ConfigError("用法: rdk_sim_run <场景.ini> [选项]");
    if (o.quiet) rdk::set_log_level(rdk::LogLevel::Warn);
    return run(o);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "错误: %s\n", e.what());
    return 4;
  }
}
