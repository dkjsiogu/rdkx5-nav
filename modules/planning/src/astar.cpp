#include "rdk/planning/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace rdk::planning {
namespace {

class AStar : public IGlobalPlanner {
 public:
  explicit AStar(const PlannerConfig& config) : config_(config) {}

  Path plan(const Costmap& map, const Pose2& start, const Eigen::Vector2d& goal) const override {
    Path out;
    const auto& g = map.grid;
    const int si = g.col(start.x), sj = g.row(start.y);
    if (!g.inside(si, sj)) {
      out.error = "起点在代价地图外";
      return out;
    }
    int gi = g.col(goal.x()), gj = g.row(goal.y());
    if (!reachable_goal(g, goal, gi, gj)) {
      out.error = "目标附近被占或在地图外";
      return out;
    }
    // 起点可能因为定位噪声落在膨胀区里: 车半径内允许走出来
    const double escape = 0.35;
    auto traversable = [&](int i, int j) {
      const std::uint8_t c = g.at(i, j);
      if (c != kLethal && c != kInscribed) return true;
      return c == kInscribed && std::hypot(g.center_x(i) - start.x, g.center_y(j) - start.y) < escape;
    };
    auto factor = [&](int i, int j) {
      const std::uint8_t c = g.at(i, j);
      if (c == kUnknown) return config_.unknown_factor;
      if (c == kInscribed) return 1.0 + 4 * config_.cost_weight;
      return 1.0 + config_.cost_weight * c / 252.0;
    };
    const int n = g.width * g.height;
    std::vector<float> best(n, std::numeric_limits<float>::infinity());
    std::vector<int> parent(n, -1);
    using Item = std::pair<float, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    const int s = sj * g.width + si, t = gj * g.width + gi;
    auto heuristic = [&](int i, int j) {
      const double dx = std::abs(i - gi), dy = std::abs(j - gj);
      return static_cast<float>(std::max(dx, dy) + (M_SQRT2 - 1) * std::min(dx, dy));
    };
    best[s] = 0;
    open.push({heuristic(si, sj), s});
    bool found = false;
    while (!open.empty()) {
      const auto [f, k] = open.top();
      open.pop();
      if (k == t) {
        found = true;
        break;
      }
      const int i = k % g.width, j = k / g.width;
      if (f > best[k] + heuristic(i, j) + 1e-3f) continue;
      for (int dj = -1; dj <= 1; ++dj) {
        for (int di = -1; di <= 1; ++di) {
          if (!di && !dj) continue;
          const int a = i + di, b = j + dj;
          if (!g.inside(a, b) || !traversable(a, b)) continue;
          const float step = static_cast<float>((di && dj ? M_SQRT2 : 1.0) * factor(a, b));
          const int m = b * g.width + a;
          if (best[k] + step < best[m]) {
            best[m] = best[k] + step;
            parent[m] = k;
            open.push({best[m] + heuristic(a, b), m});
          }
        }
      }
    }
    if (!found) {
      out.error = "没有通路";
      return out;
    }
    std::vector<Eigen::Vector2d> raw;
    for (int k = t; k >= 0; k = parent[k]) raw.emplace_back(g.center_x(k % g.width), g.center_y(k / g.width));
    std::reverse(raw.begin(), raw.end());
    out.goal = (gi == g.col(goal.x()) && gj == g.row(goal.y())) ? goal : raw.back();
    raw.back() = out.goal;
    raw.front() = Eigen::Vector2d(start.x, start.y);
    out.points = smooth(map, raw);
    return out;
  }

 private:
  bool reachable_goal(const Grid<std::uint8_t>& g, const Eigen::Vector2d& goal, int& gi, int& gj) const {
    if (!g.inside(gi, gj)) return false;
    const auto ok = [&](int i, int j) { return g.inside(i, j) && g.at(i, j) != kLethal && g.at(i, j) != kInscribed; };
    if (ok(gi, gj)) return true;
    const int r = static_cast<int>(std::ceil(config_.goal_tolerance / g.resolution));
    double best = config_.goal_tolerance + 1e-9;
    bool found = false;
    const int ci = gi, cj = gj;
    for (int dj = -r; dj <= r; ++dj) {
      for (int di = -r; di <= r; ++di) {
        const int i = ci + di, j = cj + dj;
        if (!ok(i, j)) continue;
        const double d = std::hypot(g.center_x(i) - goal.x(), g.center_y(j) - goal.y());
        if (d < best) {
          best = d;
          gi = i;
          gj = j;
          found = true;
        }
      }
    }
    return found;
  }

  static bool line_clear(const Costmap& map, const Eigen::Vector2d& a, const Eigen::Vector2d& b, std::uint8_t limit) {
    const double length = (b - a).norm();
    const int n = std::max(1, static_cast<int>(std::ceil(length / (map.grid.resolution * 0.5))));
    for (int k = 0; k <= n; ++k) {
      const Eigen::Vector2d p = a + (b - a) * (static_cast<double>(k) / n);
      const std::uint8_t c = map.cost(p.x(), p.y());
      if (c != kUnknown && c > limit) return false;
    }
    return true;
  }

  /// 先按视线拉直 (只在低代价区拉, 保留绕障的弧), 再均匀取点做几轮平滑
  static std::vector<Eigen::Vector2d> smooth(const Costmap& map, const std::vector<Eigen::Vector2d>& raw) {
    std::vector<Eigen::Vector2d> corners{raw.front()};
    std::size_t at = 0;
    while (at + 1 < raw.size()) {
      std::size_t next = at + 1;
      for (std::size_t k = std::min(raw.size() - 1, at + 60); k > at + 1; --k) {
        if (line_clear(map, raw[at], raw[k], 60)) {
          next = k;
          break;
        }
      }
      corners.push_back(raw[next]);
      at = next;
    }
    std::vector<Eigen::Vector2d> dense;
    for (std::size_t k = 0; k + 1 < corners.size(); ++k) {
      const double length = (corners[k + 1] - corners[k]).norm();
      const int n = std::max(1, static_cast<int>(length / 0.05));
      for (int i = 0; i < n; ++i) dense.push_back(corners[k] + (corners[k + 1] - corners[k]) * (static_cast<double>(i) / n));
    }
    dense.push_back(corners.back());
    for (int it = 0; it < 30; ++it) {
      for (std::size_t i = 1; i + 1 < dense.size(); ++i) {
        const Eigen::Vector2d p = 0.5 * dense[i] + 0.25 * (dense[i - 1] + dense[i + 1]);
        const std::uint8_t before = map.cost(dense[i].x(), dense[i].y()), after = map.cost(p.x(), p.y());
        if (after == kUnknown || after <= std::max<std::uint8_t>(before, 100)) dense[i] = p;
      }
    }
    return dense;
  }

  PlannerConfig config_;
};

}  // namespace

PlannerConfig load_planner_config(const Section& s) {
  PlannerConfig c;
  c.goal_tolerance = s.num("goal_tolerance", c.goal_tolerance);
  c.cost_weight = s.num("cost_weight", c.cost_weight);
  c.unknown_factor = s.num("unknown_factor", c.unknown_factor);
  return c;
}

std::unique_ptr<IGlobalPlanner> make_astar(const PlannerConfig& config) { return std::make_unique<AStar>(config); }

}  // namespace rdk::planning
