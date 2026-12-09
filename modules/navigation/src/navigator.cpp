#include "rdk/navigation/navigator.hpp"

#include <algorithm>
#include <cmath>

#include "rdk/common/log.hpp"

namespace rdk::navigation {

NavigatorConfig load_navigator_config(const Section& s) {
  NavigatorConfig c;
  c.goal_tolerance = s.num("goal_tolerance", c.goal_tolerance);
  c.yaw_tolerance = s.num("yaw_tolerance", c.yaw_tolerance);
  c.replan_period = s.num("replan_period", c.replan_period);
  c.plan_failures = s.integer("plan_failures", c.plan_failures);
  c.stuck_time = s.num("stuck_time", c.stuck_time);
  c.stuck_distance = s.num("stuck_distance", c.stuck_distance);
  c.max_recoveries = s.integer("max_recoveries", c.max_recoveries);
  c.wait_time = s.num("wait_time", c.wait_time);
  c.turn_speed = s.num("turn_speed", c.turn_speed);
  c.backup_distance = s.num("backup_distance", c.backup_distance);
  c.backup_speed = s.num("backup_speed", c.backup_speed);
  return c;
}

Navigator::Navigator(const NavigatorConfig& config, std::unique_ptr<planning::IGlobalPlanner> planner,
                     std::unique_ptr<control::ILocalController> controller)
    : config_(config), planner_(std::move(planner)), controller_(std::move(controller)) {}

void Navigator::set_goal(const Pose2& goal, bool use_heading) {
  goal_ = goal;
  use_heading_ = use_heading;
  path_ = {};
  status_ = {};
  failures_ = 0;
  last_plan_ = -1e9;
  progress_time_ = -1;
  recovery_kind_ = 0;
  controller_->reset();
  enter(State::Planning);
}

void Navigator::cancel() {
  goal_.reset();
  path_ = {};
  controller_->reset();
  enter(State::Idle, "已取消");
}

void Navigator::replan() {
  if (!active()) return;
  set_goal(*goal_, use_heading_);
  last_update_ = -1;
}

bool Navigator::active() const { return status_.active(); }

void Navigator::enter(State state, const std::string& detail) {
  if (state != status_.state) RDK_INFO("navigator", "%s %s", name(state), detail.c_str());
  status_.state = state;
  status_.detail = detail;
}

void Navigator::recover(double now, const std::string& why) {
  if (status_.recoveries >= config_.max_recoveries) {
    path_ = {};
    enter(State::Failed, "脱困 " + std::to_string(status_.recoveries) + " 次仍不行: " + why);
    return;
  }
  ++status_.recoveries;
  recovery_start_ = now;
  // 依次: 等一等 -> 原地转一圈 -> 后退一点, 然后循环
  recovery_kind_ = (status_.recoveries - 1) % 3;
  turned_ = 0;
  previous_heading_ = 1e9;
  recovery_pose_ = {1e18, 0, 0};
  controller_->reset();
  const char* kinds[] = {"等待", "原地转", "后退"};
  enter(State::Recovering, std::string(kinds[recovery_kind_]) + ": " + why);
}

Twist2 Navigator::recovery_command(double now, const Pose2& pose, const planning::Costmap& map) {
  bool done = false;
  Twist2 cmd;
  if (recovery_kind_ == 0) {
    done = now - recovery_start_ > config_.wait_time;
  } else if (recovery_kind_ == 1) {
    if (previous_heading_ < 1e8) turned_ += std::abs(wrap_angle(pose.theta - previous_heading_));
    previous_heading_ = pose.theta;
    cmd.w = config_.turn_speed;
    done = turned_ > 2 * M_PI || now - recovery_start_ > 20;
  } else {
    if (recovery_pose_.x > 1e17) recovery_pose_ = pose;
    const Pose2 behind = pose * Pose2{-0.1, 0, 0};
    done = recovery_pose_.distance(pose) > config_.backup_distance || now - recovery_start_ > 6 ||
           map.blocked(behind.x, behind.y);
    cmd.v = -config_.backup_speed;
  }
  if (done) {
    failures_ = 0;
    last_plan_ = -1e9;
    progress_time_ = -1;
    path_ = {};
    enter(State::Planning);
    return {};
  }
  return cmd;
}

Twist2 Navigator::update(double now, const Pose2& pose, const planning::Costmap& map) {
  const double dt = last_update_ >= 0 ? std::clamp(now - last_update_, 0.0, 0.2) : 0.05;
  last_update_ = now;
  if (!goal_ || !active()) return {};
  const Eigen::Vector2d target(goal_->x, goal_->y);
  status_.distance_to_goal = (target - Eigen::Vector2d(pose.x, pose.y)).norm();

  if (status_.state == State::Aligning || status_.distance_to_goal <= config_.goal_tolerance) {
    const double error = wrap_angle(goal_->theta - pose.theta);
    if (!use_heading_ || std::abs(error) <= config_.yaw_tolerance) {
      path_ = {};
      enter(State::Succeeded, "离目标 " + std::to_string(status_.distance_to_goal).substr(0, 4) + " m");
      return {};
    }
    enter(State::Aligning);
    return {0, std::clamp(1.5 * error, -config_.turn_speed, config_.turn_speed)};
  }
  if (status_.state == State::Recovering) return recovery_command(now, pose, map);

  if (now - last_plan_ >= config_.replan_period || !path_.ok()) {
    last_plan_ = now;
    planning::Path fresh = planner_->plan(map, pose, target);
    if (fresh.ok()) {
      path_ = std::move(fresh);
      failures_ = 0;
      enter(State::Following);
    } else {
      path_ = {};
      status_.detail = fresh.error;
      if (++failures_ >= config_.plan_failures) {
        recover(now, "规划失败: " + fresh.error);
        return {};
      }
      enter(State::Planning, fresh.error);
    }
  }
  if (!path_.ok()) return {};
  // 目标被占时规划到附近可达点: 到了那里就结束, 但如实说明离原目标多远
  const double to_end = (path_.goal - Eigen::Vector2d(pose.x, pose.y)).norm();
  if ((path_.goal - target).norm() > 1e-6 && to_end <= config_.goal_tolerance / 2) {
    enter(State::Failed, "目标被占, 停在最近可达点, 离目标 " + std::to_string(status_.distance_to_goal).substr(0, 4) + " m");
    path_ = {};
    return {};
  }

  if (progress_time_ < 0 || progress_pose_.distance(pose) > config_.stuck_distance) {
    progress_time_ = now;
    progress_pose_ = pose;
  } else if (now - progress_time_ > config_.stuck_time) {
    recover(now, "长时间没有进展");
    return {};
  }

  const control::ControlOutput out = controller_->follow(pose, path_, map, dt);
  if (out.blocked) last_plan_ = std::min(last_plan_, now - config_.replan_period + 0.1);
  return out.command;
}

}  // namespace rdk::navigation
