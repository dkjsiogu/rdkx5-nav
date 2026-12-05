#pragma once

// 自主探索建图 + 持续巡航刷新地图 (面向空气净化器等全天候动态室内场景):
//   Explore: 前沿探索 (BFS 可达空地 -> 未知边界聚类 -> 避开膨胀/黑名单 -> 全图探索完停下)
//   Patrol : 活地图巡航 (有新开的门/新未知边界优先探索; 全图已知时按 "最久未覆盖区域" 持续巡航,
//            配合 Cartographer 实时子图裁剪让地图随环境变化持续刷新)
// 只依赖 common 和 nav_api 的网格类型, 不碰 ROS, 可在纯 C++ 仿真和单元测试里直接跑。

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "rdk/common/config.hpp"
#include "rdk/common/grid.hpp"
#include "rdk/common/types.hpp"
#include "rdk/nav/navigation.hpp"

namespace rdk::runtime {

enum class AutoMode { Off, Explore, Patrol };

inline const char* name(AutoMode mode) {
  switch (mode) {
    case AutoMode::Off: return "关闭";
    case AutoMode::Explore: return "自动建图";
    case AutoMode::Patrol: return "巡航刷新";
  }
  return "?";
}

struct ExplorerConfig {
  int min_frontier_cells = 5;        ///< 忽略太窄的毛刺边界 (5 格 ≈ 25 cm)
  int max_frontier_cost = 200;       ///< 低于 kInscribed (253), 允许过门口又不贴死障碍
  int patrol_max_cost = 40;          ///< 巡航点选在较开阔的空地
  double min_goal_distance = 0.35;   ///< m, 太近的边界不抖动下发
  double patrol_min_distance = 0.90; ///< m, 巡航点至少离当前位置这么远
  double visit_cell = 0.80;          ///< m, 覆盖记忆格大小
  double visit_radius = 1.20;        ///< m, 机器人经过时标记已覆盖的半径
  double patrol_dwell = 3.0;         ///< s, 到巡航点后停留刷新地图/净化空气
  double recheck_period = 1.5;       ///< s, 检查当前边界是否已被看清或被新障碍堵住
  double frontier_clear_radius = 0.55;  ///< m, 目标附近全已知则提前换下一个边界
  double goal_timeout = 45.0;        ///< s, 单目标最长耗时
  double stuck_timeout = 22.0;       ///< s, 无明显位移判定卡住
  double blacklist_radius = 0.65;    ///< m, 失败/超时目标周边暂避半径
  double blacklist_duration = 90.0;  ///< s, 黑名单有效期
  double dispatch_grace = 1.5;       ///< s, 下发目标后等待导航模块进入执行态
};

ExplorerConfig load_explorer_config(const Section& s);

struct ExploreStatus {
  AutoMode mode = AutoMode::Off;
  std::string state = "关闭";
  int frontiers = 0;
  double mapped_area = 0;
  int visited_zones = 0;
  std::optional<Pose2> target;
  std::vector<Eigen::Vector2d> frontier_centers;
};

struct ExplorerAction {
  enum Kind { None, SetGoal, Cancel } kind = None;
  Pose2 goal;
};

class Explorer {
 public:
  explicit Explorer(ExplorerConfig config = {});

  void set_mode(AutoMode mode, double now);
  AutoMode mode() const { return mode_; }
  void reset_memory();
  void on_map_jump(const Pose2& delta);

  ExplorerAction update(double now, const Pose2& pose, const Grid<std::uint8_t>* costmap, const nav::Status& nav,
                        bool ready);
  ExploreStatus status() const { return status_; }

 private:
  struct BlacklistEntry {
    Eigen::Vector2d pos;
    double expires = 0;
  };
  struct Candidate {
    Pose2 goal;
    Eigen::Vector2d center;
    int size = 0;
    double score = 0;
  };

  static std::uint64_t zone_key(int gx, int gy);
  void mark_visited(const Pose2& pose, double now);
  bool is_blacklisted(const Eigen::Vector2d& p, double now) const;
  void add_blacklist(const Eigen::Vector2d& p, double now);
  void prune_blacklist(double now);
  bool has_unknown_near(const Grid<std::uint8_t>& grid, const Eigen::Vector2d& p, double radius) const;
  bool cell_blocked(const Grid<std::uint8_t>& grid, const Eigen::Vector2d& p) const;

  void analyze(double now, const Pose2& pose, const Grid<std::uint8_t>& grid,
               std::optional<Candidate>& best_frontier, std::optional<Pose2>& best_patrol, int& frontier_count,
               double& mapped_area, std::vector<Eigen::Vector2d>& centers) const;

  ExplorerConfig config_;
  AutoMode mode_ = AutoMode::Off;
  ExploreStatus status_;

  bool has_active_ = false;
  bool active_is_frontier_ = false;
  Pose2 active_goal_;
  double goal_sent_time_ = -1e9;
  double last_recheck_ = -1e9;
  double next_dispatch_ = -1e9;
  double empty_since_ = -1e9;
  bool nav_seen_active_ = false;
  Pose2 progress_pose_;
  double progress_time_ = -1e9;

  std::unordered_map<std::uint64_t, double> visit_time_;
  std::vector<BlacklistEntry> blacklist_;
};

}  // namespace rdk::runtime
