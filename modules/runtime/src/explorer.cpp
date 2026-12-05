#include "rdk/runtime/explorer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

#include "rdk/common/log.hpp"

namespace rdk::runtime {
namespace {

constexpr int kDir4[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
constexpr int kDir8[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

inline bool is_traversable(std::uint8_t v) { return v < nav::kInscribed; }

}  // namespace

ExplorerConfig load_explorer_config(const Section& s) {
  ExplorerConfig c;
  c.min_frontier_cells = s.integer("min_frontier_cells", c.min_frontier_cells);
  c.max_frontier_cost = s.integer("max_frontier_cost", c.max_frontier_cost);
  c.patrol_max_cost = s.integer("patrol_max_cost", c.patrol_max_cost);
  c.min_goal_distance = s.num("min_goal_distance", c.min_goal_distance);
  c.patrol_min_distance = s.num("patrol_min_distance", c.patrol_min_distance);
  c.visit_cell = s.num("visit_cell", c.visit_cell);
  c.visit_radius = s.num("visit_radius", c.visit_radius);
  c.patrol_dwell = s.num("patrol_dwell", c.patrol_dwell);
  c.recheck_period = s.num("recheck_period", c.recheck_period);
  c.frontier_clear_radius = s.num("frontier_clear_radius", c.frontier_clear_radius);
  c.goal_timeout = s.num("goal_timeout", c.goal_timeout);
  c.stuck_timeout = s.num("stuck_timeout", c.stuck_timeout);
  c.blacklist_radius = s.num("blacklist_radius", c.blacklist_radius);
  c.blacklist_duration = s.num("blacklist_duration", c.blacklist_duration);
  return c;
}

Explorer::Explorer(ExplorerConfig config) : config_(config) {
  status_.mode = AutoMode::Off;
  status_.state = "关闭";
}

std::uint64_t Explorer::zone_key(int gx, int gy) {
  return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(gx)) << 32) |
         static_cast<std::uint32_t>(gy);
}

void Explorer::set_mode(AutoMode mode, double now) {
  mode_ = mode;
  has_active_ = false;
  active_is_frontier_ = false;
  nav_seen_active_ = false;
  empty_since_ = -1e9;
  next_dispatch_ = now;
  last_recheck_ = -1e9;
  status_.mode = mode;
  status_.target.reset();
  if (mode == AutoMode::Off) {
    status_.state = "关闭";
    status_.frontier_centers.clear();
  } else {
    status_.state = mode == AutoMode::Explore ? "准备探索建图" : "准备巡航刷新";
  }
  RDK_INFO("explorer", "切换自动模式: %s", name(mode));
}

void Explorer::reset_memory() {
  visit_time_.clear();
  blacklist_.clear();
  status_.visited_zones = 0;
}

void Explorer::on_map_jump(const Pose2& delta) {
  if (has_active_) {
    active_goal_ = delta * active_goal_;
    status_.target = active_goal_;
  }
  for (auto& b : blacklist_) b.pos = delta * b.pos;
  std::unordered_map<std::uint64_t, double> moved;
  moved.reserve(visit_time_.size());
  const double step = std::max(0.2, config_.visit_cell);
  for (const auto& [k, t] : visit_time_) {
    const int gx = static_cast<int>(static_cast<std::int32_t>(k >> 32));
    const int gy = static_cast<int>(static_cast<std::int32_t>(k & 0xFFFFFFFFu));
    const Eigen::Vector2d p = delta * Eigen::Vector2d((gx + 0.5) * step, (gy + 0.5) * step);
    const std::uint64_t nk =
        zone_key(static_cast<int>(std::floor(p.x() / step)), static_cast<int>(std::floor(p.y() / step)));
    auto it = moved.find(nk);
    if (it == moved.end() || t > it->second) moved[nk] = t;
  }
  visit_time_.swap(moved);
}

void Explorer::mark_visited(const Pose2& pose, double now) {
  const double step = std::max(0.2, config_.visit_cell);
  const int r = static_cast<int>(std::ceil(config_.visit_radius / step));
  const int cx = static_cast<int>(std::floor(pose.x / step));
  const int cy = static_cast<int>(std::floor(pose.y / step));
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const double x = (cx + dx + 0.5) * step;
      const double y = (cy + dy + 0.5) * step;
      if (std::hypot(x - pose.x, y - pose.y) <= config_.visit_radius) {
        visit_time_[zone_key(cx + dx, cy + dy)] = now;
      }
    }
  }
  status_.visited_zones = static_cast<int>(visit_time_.size());
}

bool Explorer::is_blacklisted(const Eigen::Vector2d& p, double now) const {
  for (const auto& b : blacklist_) {
    if (b.expires > now && (b.pos - p).norm() <= config_.blacklist_radius) return true;
  }
  return false;
}

void Explorer::add_blacklist(const Eigen::Vector2d& p, double now) {
  blacklist_.push_back({p, now + config_.blacklist_duration});
  RDK_WARN("explorer", "暂避不可达目标 (%.2f, %.2f) %.0f s", p.x(), p.y(), config_.blacklist_duration);
}

void Explorer::prune_blacklist(double now) {
  blacklist_.erase(
      std::remove_if(blacklist_.begin(), blacklist_.end(), [now](const BlacklistEntry& e) { return e.expires <= now; }),
      blacklist_.end());
}

bool Explorer::has_unknown_near(const Grid<std::uint8_t>& grid, const Eigen::Vector2d& p, double radius) const {
  const int ci = grid.col(p.x()), cj = grid.row(p.y());
  const int r = std::max(1, static_cast<int>(std::ceil(radius / grid.resolution)));
  const int r2 = r * r;
  for (int dj = -r; dj <= r; ++dj) {
    for (int di = -r; di <= r; ++di) {
      if (di * di + dj * dj > r2) continue;
      const int ni = ci + di, nj = cj + dj;
      if (grid.inside(ni, nj) && grid.at(ni, nj) == nav::kUnknown) return true;
    }
  }
  return false;
}

bool Explorer::cell_blocked(const Grid<std::uint8_t>& grid, const Eigen::Vector2d& p) const {
  const int ci = grid.col(p.x()), cj = grid.row(p.y());
  if (!grid.inside(ci, cj)) return true;
  return grid.at(ci, cj) >= nav::kInscribed && grid.at(ci, cj) != nav::kUnknown;
}

void Explorer::analyze(double now, const Pose2& pose, const Grid<std::uint8_t>& grid,
                       std::optional<Candidate>& best_frontier, std::optional<Pose2>& best_patrol,
                       int& frontier_count, double& mapped_area, std::vector<Eigen::Vector2d>& centers) const {
  frontier_count = 0;
  mapped_area = 0;
  centers.clear();
  best_frontier.reset();
  best_patrol.reset();
  if (grid.empty()) return;

  const int w = grid.width, h = grid.height;
  const std::size_t n = static_cast<std::size_t>(w) * h;

  // 统计全局已知可通行面积
  int free_cells = 0;
  for (std::uint8_t v : grid.data) {
    if (is_traversable(v)) ++free_cells;
  }
  mapped_area = free_cells * grid.resolution * grid.resolution;

  // 从当前位置找最近的可通行起点做 BFS 可达域泛洪
  int si = std::clamp(grid.col(pose.x), 0, w - 1);
  int sj = std::clamp(grid.row(pose.y), 0, h - 1);
  if (!is_traversable(grid.at(si, sj))) {
    bool found = false;
    int best_r2 = std::numeric_limits<int>::max();
    for (int r = 1; r <= 10 && !found; ++r) {
      for (int dj = -r; dj <= r; ++dj) {
        for (int di = -r; di <= r; ++di) {
          const int ni = si + di, nj = sj + dj;
          if (!grid.inside(ni, nj) || !is_traversable(grid.at(ni, nj))) continue;
          const int d2 = di * di + dj * dj;
          if (d2 < best_r2) {
            best_r2 = d2;
            si = ni;
            sj = nj;
            found = true;
          }
        }
      }
    }
    if (!found) return;
  }

  std::vector<int> dist(n, -1);
  std::vector<int> parent(n, -1);
  std::queue<int> q;
  const int start = sj * w + si;
  dist[start] = 0;
  q.push(start);
  while (!q.empty()) {
    const int cur = q.front();
    q.pop();
    const int ci = cur % w, cj = cur / w;
    const int nd = dist[cur] + 1;
    for (const auto& d : kDir4) {
      const int ni = ci + d[0], nj = cj + d[1];
      if (ni < 0 || nj < 0 || ni >= w || nj >= h) continue;
      const int idx = nj * w + ni;
      if (dist[idx] >= 0 || !is_traversable(grid.data[idx])) continue;
      dist[idx] = nd;
      parent[idx] = cur;
      q.push(idx);
    }
  }

  // 1) 找所有可达前沿格: 自身可通行且紧邻未知格
  std::vector<std::uint8_t> is_frontier(n, 0);
  for (int j = 1; j < h - 1; ++j) {
    for (int i = 1; i < w - 1; ++i) {
      const int idx = j * w + i;
      if (dist[idx] < 0) continue;
      if (grid.data[idx] > config_.max_frontier_cost) continue;
      if (grid.data[idx + 1] == nav::kUnknown || grid.data[idx - 1] == nav::kUnknown ||
          grid.data[idx + w] == nav::kUnknown || grid.data[idx - w] == nav::kUnknown) {
        is_frontier[idx] = 1;
      }
    }
  }

  // 2) 8 邻域聚类并评分
  std::vector<std::uint8_t> visited(n, 0);
  std::vector<int> cluster;
  std::vector<Candidate> candidates;
  for (int j = 1; j < h - 1; ++j) {
    for (int i = 1; i < w - 1; ++i) {
      const int start_idx = j * w + i;
      if (!is_frontier[start_idx] || visited[start_idx]) continue;
      cluster.clear();
      visited[start_idx] = 1;
      cluster.push_back(start_idx);
      for (std::size_t head = 0; head < cluster.size(); ++head) {
        const int cur = cluster[head];
        const int ci = cur % w, cj = cur / w;
        for (const auto& d : kDir8) {
          const int ni = ci + d[0], nj = cj + d[1];
          if (ni <= 0 || nj <= 0 || ni >= w - 1 || nj >= h - 1) continue;
          const int nidx = nj * w + ni;
          if (!is_frontier[nidx] || visited[nidx]) continue;
          visited[nidx] = 1;
          cluster.push_back(nidx);
        }
      }
      if (static_cast<int>(cluster.size()) < config_.min_frontier_cells) continue;

      double sx = 0, sy = 0;
      for (int idx : cluster) {
        sx += grid.center_x(idx % w);
        sy += grid.center_y(idx / w);
      }
      const Eigen::Vector2d centroid(sx / cluster.size(), sy / cluster.size());

      // 从聚类里选离质心近且代价低的点, 再沿 BFS 父指针往空地退 2 格避免紧贴未知墙角
      int pick = cluster.front();
      double pick_cost = std::numeric_limits<double>::infinity();
      for (int idx : cluster) {
        const double px = grid.center_x(idx % w), py = grid.center_y(idx / w);
        const double c = std::hypot(px - centroid.x(), py - centroid.y()) + 0.004 * grid.data[idx];
        if (c < pick_cost) {
          pick_cost = c;
          pick = idx;
        }
      }
      int safe = pick;
      for (int step = 0; step < 3; ++step) {
        const int p = parent[safe];
        if (p < 0) break;
        if (grid.data[p] <= grid.data[safe]) safe = p;
      }

      const Eigen::Vector2d gp(grid.center_x(safe % w), grid.center_y(safe / w));
      if (is_blacklisted(gp, now)) continue;
      const double geodesic = dist[safe] * grid.resolution;
      const double euclid = std::hypot(gp.x() - pose.x, gp.y() - pose.y);
      if (euclid < config_.min_goal_distance && static_cast<int>(cluster.size()) < config_.min_frontier_cells * 3) {
        continue;
      }

      const double heading_err = std::abs(wrap_angle(std::atan2(gp.y() - pose.y, gp.x() - pose.x) - pose.theta));
      const double size_bonus = 0.02 * std::min<int>(static_cast<int>(cluster.size()), 60);
      const double score = geodesic + 0.35 * heading_err - size_bonus + 0.003 * grid.data[safe];
      const double yaw = std::atan2(centroid.y() - gp.y(), centroid.x() - gp.x());
      candidates.push_back({{gp.x(), gp.y(), yaw}, centroid, static_cast<int>(cluster.size()), score});
    }
  }

  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
  frontier_count = static_cast<int>(candidates.size());
  for (std::size_t k = 0; k < candidates.size() && k < 16; ++k) centers.push_back(candidates[k].center);
  if (!candidates.empty()) best_frontier = candidates.front();

  // 3) 巡航模式备选: 找最久未覆盖的可达开阔区域
  struct Bucket {
    int idx = -1;
    std::uint8_t cost = 255;
    int dist = 0;
  };
  std::unordered_map<std::uint64_t, Bucket> buckets;
  const double step = std::max(0.2, config_.visit_cell);
  for (int j = 1; j < h - 1; ++j) {
    for (int i = 1; i < w - 1; ++i) {
      const int idx = j * w + i;
      if (dist[idx] < 0 || grid.data[idx] > config_.patrol_max_cost) continue;
      const double wx = grid.center_x(i), wy = grid.center_y(j);
      if (std::hypot(wx - pose.x, wy - pose.y) < config_.patrol_min_distance) continue;
      const int gx = static_cast<int>(std::floor(wx / step));
      const int gy = static_cast<int>(std::floor(wy / step));
      const std::uint64_t key = zone_key(gx, gy);
      auto& b = buckets[key];
      if (b.idx < 0 || grid.data[idx] < b.cost || (grid.data[idx] == b.cost && dist[idx] < b.dist)) {
        b = {idx, grid.data[idx], dist[idx]};
      }
    }
  }

  double oldest_t = std::numeric_limits<double>::infinity();
  struct PatrolCand {
    Pose2 goal;
    double last_visit = -1e9;
    double geodesic = 0;
  };
  std::vector<PatrolCand> patrols;
  patrols.reserve(buckets.size());
  for (const auto& [key, b] : buckets) {
    const Eigen::Vector2d gp(grid.center_x(b.idx % w), grid.center_y(b.idx / w));
    if (is_blacklisted(gp, now)) continue;
    const auto it = visit_time_.find(key);
    const double tv = it == visit_time_.end() ? -1e9 : it->second;
    oldest_t = std::min(oldest_t, tv);
    const double yaw = std::atan2(gp.y() - pose.y, gp.x() - pose.x);
    patrols.push_back({{gp.x(), gp.y(), yaw}, tv, b.dist * grid.resolution});
  }

  if (!patrols.empty()) {
    // 在 "最陈旧的 10 秒窗口" 里选距离最近的区域, 避免满屋子来回折返
    double best_d = std::numeric_limits<double>::infinity();
    for (const auto& pc : patrols) {
      const bool in_oldest_tier = (oldest_t < -1e8 && pc.last_visit < -1e8) || (pc.last_visit <= oldest_t + 10.0);
      if (in_oldest_tier && pc.geodesic < best_d) {
        best_d = pc.geodesic;
        best_patrol = pc.goal;
      }
    }
  }
}

ExplorerAction Explorer::update(double now, const Pose2& pose, const Grid<std::uint8_t>* costmap,
                                const nav::Status& nav, bool ready) {
  mark_visited(pose, now);
  prune_blacklist(now);
  status_.mode = mode_;

  if (mode_ == AutoMode::Off) {
    status_.state = "关闭";
    status_.target.reset();
    return {};
  }
  if (!ready) {
    status_.state = "等待传感器/导航就绪";
    return {};
  }
  if (!costmap || costmap->empty()) {
    status_.state = "等待实时地图";
    return {};
  }

  // 监测正在执行的目标
  if (has_active_) {
    if (nav.active()) nav_seen_active_ = true;
    if (pose.distance(progress_pose_) > 0.15) {
      progress_pose_ = pose;
      progress_time_ = now;
    }

    const bool grace_done = now - goal_sent_time_ > config_.dispatch_grace;
    if (nav.state == nav::State::Succeeded && (nav_seen_active_ || grace_done)) {
      RDK_INFO("explorer", "到达%s目标 (%.2f, %.2f)", active_is_frontier_ ? "探索" : "巡航", active_goal_.x,
               active_goal_.y);
      has_active_ = false;
      status_.target.reset();
      if (!active_is_frontier_) {
        next_dispatch_ = now + config_.patrol_dwell;
        status_.state = "停留刷新地图";
        return {};
      }
    } else if (nav.state == nav::State::Failed && (nav_seen_active_ || grace_done)) {
      add_blacklist({active_goal_.x, active_goal_.y}, now);
      has_active_ = false;
      status_.target.reset();
    } else if (now - goal_sent_time_ > config_.goal_timeout || now - progress_time_ > config_.stuck_timeout) {
      RDK_WARN("explorer", "%s目标超时/无进展 (%.2f, %.2f), 换下一个", active_is_frontier_ ? "探索" : "巡航",
               active_goal_.x, active_goal_.y);
      add_blacklist({active_goal_.x, active_goal_.y}, now);
      has_active_ = false;
      status_.target.reset();
      next_dispatch_ = now + 0.3;
      return {ExplorerAction::Cancel, {}};
    } else if (nav.state == nav::State::Idle && grace_done) {
      has_active_ = false;
      status_.target.reset();
    } else if (now - last_recheck_ >= config_.recheck_period) {
      last_recheck_ = now;
      const Eigen::Vector2d gp(active_goal_.x, active_goal_.y);
      const bool blocked = cell_blocked(*costmap, gp);
      const bool cleared = active_is_frontier_ && (now - goal_sent_time_ > 2.5) &&
                           !has_unknown_near(*costmap, gp, config_.frontier_clear_radius);
      // 同步刷新页面显示的边界统计
      std::optional<Candidate> bf;
      std::optional<Pose2> bp;
      analyze(now, pose, *costmap, bf, bp, status_.frontiers, status_.mapped_area, status_.frontier_centers);
      if (blocked || cleared) {
        RDK_INFO("explorer", "当前目标%s, 切换下一个目标", blocked ? "被新障碍堵住" : "周边已看清");
        if (blocked) add_blacklist(gp, now);
        has_active_ = false;
        status_.target.reset();
        // 直接进入下面选新目标 (set_goal 会无缝覆盖旧目标, 不必停车顿一下)
      }
    }
  }

  if (has_active_) return {};
  if (now < next_dispatch_) return {};

  std::optional<Candidate> best_frontier;
  std::optional<Pose2> best_patrol;
  analyze(now, pose, *costmap, best_frontier, best_patrol, status_.frontiers, status_.mapped_area,
          status_.frontier_centers);

  if (best_frontier) {
    empty_since_ = -1e9;
    has_active_ = true;
    active_is_frontier_ = true;
    active_goal_ = best_frontier->goal;
    goal_sent_time_ = now;
    last_recheck_ = now;
    nav_seen_active_ = false;
    progress_pose_ = pose;
    progress_time_ = now;
    status_.target = active_goal_;
    status_.state = "探索未知边界";
    RDK_INFO("explorer", "下发前沿目标 (%.2f, %.2f) 宽度 %d 格, 剩余边界 %d 处", active_goal_.x, active_goal_.y,
             best_frontier->size, status_.frontiers);
    return {ExplorerAction::SetGoal, active_goal_};
  }

  if (mode_ == AutoMode::Patrol) {
    if (best_patrol) {
      has_active_ = true;
      active_is_frontier_ = false;
      active_goal_ = *best_patrol;
      goal_sent_time_ = now;
      last_recheck_ = now;
      nav_seen_active_ = false;
      progress_pose_ = pose;
      progress_time_ = now;
      status_.target = active_goal_;
      status_.state = "巡航刷新活地图";
      RDK_INFO("explorer", "下发巡航刷新点 (%.2f, %.2f) 已覆盖 %d 区", active_goal_.x, active_goal_.y,
               status_.visited_zones);
      return {ExplorerAction::SetGoal, active_goal_};
    }
    status_.state = "等待可通行巡航区域";
    next_dispatch_ = now + 1.0;
    return {};
  }

  // Explore 模式无边界: 稍等 2 s 确认不是地图刚刷新瞬态
  if (empty_since_ < -1e8) {
    empty_since_ = now;
    status_.state = "确认是否探索完成";
    next_dispatch_ = now + 1.0;
    return {};
  }
  if (now - empty_since_ >= 2.0) {
    RDK_INFO("explorer", "可达未知边界已全部探索完成 (已知面积 %.1f m²)", status_.mapped_area);
    mode_ = AutoMode::Off;
    status_.mode = AutoMode::Off;
    status_.state = "探索建图完成";
    status_.target.reset();
    return {ExplorerAction::Cancel, {}};
  }
  return {};
}

}  // namespace rdk::runtime
