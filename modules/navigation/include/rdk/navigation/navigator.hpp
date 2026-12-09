#pragma once

// 导航状态机: 目标 -> 规划 -> 跟踪 -> (受阻重规划 / 脱困) -> 到达或放弃。
// 只有按定位结果实际量到目标距离在容差内才报告到达。

#include <memory>
#include <optional>
#include <string>

#include "rdk/control/controller.hpp"
#include "rdk/nav/navigation.hpp"
#include "rdk/planning/planner.hpp"

namespace rdk::navigation {

using nav::State;
using NavigatorStatus = nav::Status;
using nav::name;

struct NavigatorConfig {
  double goal_tolerance = 0.15;
  double yaw_tolerance = 0.30;
  double replan_period = 0.5;
  int plan_failures = 4;        ///< 连续规划失败这么多次进脱困
  double stuck_time = 8.0;      ///< s, 这么久几乎没动进脱困
  double stuck_distance = 0.15;
  int max_recoveries = 6;
  double wait_time = 2.0;       ///< 脱困第一招: 等 (动态障碍)
  double turn_speed = 0.6;      ///< 脱困: 原地转一圈看看
  double backup_distance = 0.20;
  double backup_speed = 0.10;
};
NavigatorConfig load_navigator_config(const Section& section);

class Navigator {
 public:
  Navigator(const NavigatorConfig& config, std::unique_ptr<planning::IGlobalPlanner> planner,
            std::unique_ptr<control::ILocalController> controller);

  void set_goal(const Pose2& goal, bool use_heading);
  void replan();
  void cancel();
  bool active() const;
  Twist2 update(double now, const Pose2& pose, const planning::Costmap& map);

  const NavigatorStatus& status() const { return status_; }
  const planning::Path& path() const { return path_; }
  std::optional<Pose2> goal() const { return goal_; }

 private:
  void enter(State state, const std::string& detail = "");
  void recover(double now, const std::string& why);
  Twist2 recovery_command(double now, const Pose2& pose, const planning::Costmap& map);

  NavigatorConfig config_;
  std::unique_ptr<planning::IGlobalPlanner> planner_;
  std::unique_ptr<control::ILocalController> controller_;
  std::optional<Pose2> goal_;
  bool use_heading_ = false;
  planning::Path path_;
  NavigatorStatus status_;
  double last_update_ = -1, last_plan_ = -1e9;
  int failures_ = 0;
  double progress_time_ = -1;
  Pose2 progress_pose_;
  double recovery_start_ = 0;
  int recovery_kind_ = 0;
  Pose2 recovery_pose_;
  double turned_ = 0, previous_heading_ = 0;
};

}  // namespace rdk::navigation
