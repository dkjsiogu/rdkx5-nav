// 导航模块 module = nav2: 建图定位用 slam_toolbox / AMCL, 规划控制用 Nav2。
// ROS 只存在于这个模块内部, 对框架暴露的就是 rdk::nav::INavigation。
// Nav2 那一组节点由 launch/nav.launch.py 起, 参数在 config/nav2.yaml。
//
// 框架 -> Nav2:  /rdk/scan, /rdk/odom, TF rdk_odom -> rdk_base -> rdk_laser,
//                /rdk/obstacle_grid (雷达看不见的障碍, 由 LowObstacleLayer 盖进代价地图),
//                navigate_to_pose 动作, /initialpose
// Nav2 -> 框架:  /rdk/nav/cmd_vel, TF map -> rdk_odom, /map, /plan, /global_costmap/costmap
//
// TF 链默认用带 rdk_ 前缀的私有坐标系: 样机上原有的 TF 树怎么发都不会和这里打架。
//
// 配置 [navigation] (都有默认值):
//   map_frame, odom_frame, base_frame, laser_frame
//   goal_tolerance = 0.20    没要求朝向时, 实测进到这个距离就算到达
//   yaw_tolerance = 0.45     要求朝向时的复核容差 (比 Nav2 自己的略宽)
//   cmd_timeout = 0.3        Nav2 的速度超过这么久没更新就当零
//   tf_timeout = 1.0         map -> odom 超过这么久没更新就停车

#include "nav2_navigation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/srv/clear_entire_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "bridge.hpp"
#include "rdk/common/log.hpp"
#include "rdk/mapping/occupancy_map.hpp"
#include "rdk/nav/navigation.hpp"

namespace rdk::ros2 {
namespace {

using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;
using Clear = nav2_msgs::srv::ClearEntireCostmap;

constexpr double kLostTime = 5.0;  ///< s, map -> odom 停这么久认定导航栈没了

struct Settings {
  std::string map_frame = "map", odom_frame = "rdk_odom", base_frame = "rdk_base", laser_frame = "rdk_laser";
  double goal_tolerance = 0.20, yaw_tolerance = 0.45;
  double cmd_timeout = 0.3, tf_timeout = 1.0;
  double max_range = 10, self_radius = 0.12;
};

geometry_msgs::msg::Quaternion quaternion(const Eigen::Quaterniond& q) {
  geometry_msgs::msg::Quaternion m;
  m.x = q.x();
  m.y = q.y();
  m.z = q.z();
  m.w = q.w();
  return m;
}

geometry_msgs::msg::Quaternion heading(double theta) {
  return quaternion(Eigen::Quaterniond(Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ())));
}

double yaw_of(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

/// 回调和模块本体共享的状态: 回调持有 shared_ptr, 模块析构时正在跑的回调不会踩空
struct State {
  std::mutex mutex;
  // 目标
  nav::State phase = nav::State::Idle;
  std::string detail;
  std::optional<Pose2> goal;
  bool use_heading = false;
  bool need_send = false;
  int sequence = 0;        ///< 换目标 / 取消就加一, 旧目标的回调据此丢弃
  int rejected = 0;
  int recoveries = 0;
  double next_send = 0;
  // 位姿
  Pose2 odom, map_from_odom;
  bool have_map = false;   ///< 拿到过 map -> odom
  double map_seen = -1e9;  ///< 最近一次新鲜的 map -> odom
  int jumps = 0;
  // Nav2 输出
  Twist2 command;
  double command_time = -1e9;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
  std::shared_ptr<const Grid<std::uint8_t>> costmap;
  std::vector<Eigen::Vector2d> path;

  double distance_to_goal() const {
    if (!goal) return 0;
    return goal->distance(map_from_odom * odom);
  }
  void finish(nav::State to, const std::string& why) {
    ++sequence;
    need_send = false;
    phase = to;
    detail = why;
    command = {};
    RDK_INFO("nav2", "%s %s", nav::name(to), why.c_str());
  }
};

std::string metres(double v) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.2f m", v);
  return buffer;
}

class Nav2Navigation : public nav::INavigation {
 public:
  explicit Nav2Navigation(Settings settings) : s_(std::move(settings)), state_(std::make_shared<State>()) {}
  ~Nav2Navigation() override { stop(); }

  std::string description() const override { return "Nav2 + slam_toolbox / AMCL (ROS2)"; }

  bool start() override {
    bridge_ = Bridge::shared();
    auto node = bridge_->node;
    tf_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_, node, false);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);
    static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node);

    scan_pub_ = node->create_publisher<sensor_msgs::msg::LaserScan>("/rdk/scan", rclcpp::SensorDataQoS());
    odom_pub_ = node->create_publisher<nav_msgs::msg::Odometry>("/rdk/odom", 20);
    grid_pub_ = node->create_publisher<nav_msgs::msg::OccupancyGrid>("/rdk/obstacle_grid", rclcpp::QoS(1).reliable());
    pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 1);

    auto st = state_;
    cmd_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
        "/rdk/nav/cmd_vel", 10, [st](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(st->mutex);
          const Twist2 command{m->linear.x, m->angular.z};
          const bool valid = command.finite();
          st->command = valid ? command : Twist2{};
          st->command_time = valid ? hal::steady_now() : -1e9;
        });
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", latched, [st](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(st->mutex);
          st->map = m;
        });
    costmap_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/global_costmap/costmap", latched, [st](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
          auto grid = std::make_shared<Grid<std::uint8_t>>(m->info.resolution, m->info.origin.position.x,
                                                           m->info.origin.position.y, m->info.width, m->info.height);
          if (m->data.size() != grid->data.size()) return;
          for (std::size_t i = 0; i < m->data.size(); ++i) {
            // costmap_2d 发布时的换算: 254 -> 100, 253 -> 99, 255 -> -1, 1..252 -> 1..98
            const int v = m->data[i];
            grid->data[i] = v < 0 ? nav::kUnknown
                            : v >= 100 ? nav::kLethal
                            : v == 99 ? nav::kInscribed
                                      : static_cast<std::uint8_t>(v == 0 ? 0 : 1 + (v - 1) * 251 / 97);
          }
          std::lock_guard<std::mutex> lock(st->mutex);
          st->costmap = std::move(grid);
        });
    path_sub_ = node->create_subscription<nav_msgs::msg::Path>(
        "/plan", 1, [st](nav_msgs::msg::Path::ConstSharedPtr m) {
          std::vector<Eigen::Vector2d> path;
          path.reserve(m->poses.size());
          for (const auto& p : m->poses) path.emplace_back(p.pose.position.x, p.pose.position.y);
          std::lock_guard<std::mutex> lock(st->mutex);
          st->path = std::move(path);
        });
    client_ = rclcpp_action::create_client<Navigate>(node, "navigate_to_pose");
    clear_global_ = node->create_client<Clear>("/global_costmap/clear_entirely_global_costmap");
    clear_local_ = node->create_client<Clear>("/local_costmap/clear_entirely_local_costmap");
    return true;
  }

  void stop() override {
    if (!bridge_) return;
    cancel();
    cmd_sub_.reset();
    map_sub_.reset();
    costmap_sub_.reset();
    path_sub_.reset();
    listener_.reset();
    client_.reset();
    clear_global_.reset();
    clear_local_.reset();
    bridge_.reset();
  }

  std::string not_ready(double now) const override {
    if (!client_ || !client_->action_server_is_ready()) return "Nav2 还没起来 (navigate_to_pose)";
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (!state_->have_map) return "没有 map -> odom (slam_toolbox / AMCL 还没在发)";
    if (now - state_->map_seen > s_.tf_timeout) return "map -> odom 停止更新";
    return "";
  }

  void on_scan(const LaserScan& scan, const Mount& mount, const Pose2& odom) override {
    if (!bridge_ || scan.ranges.empty() || !(scan.angle_increment != 0)) return;
    publish_mount(mount);
    const rclcpp::Time stamp = bridge_->to_ros(scan.stamp);
    publish_transform(stamp, odom);  // 扫描时刻的里程计, 保证对方能查到这一刻的 TF

    // slam_toolbox 要求每帧束数一致, 有些雷达每圈点数会变: 重采样到固定的整圈格子
    if (bins_ == 0) bins_ = std::clamp<int>(std::lround(2 * M_PI / std::abs(scan.angle_increment)), 90, 4000);
    const double step = 2 * M_PI / bins_;
    sensor_msgs::msg::LaserScan m;
    m.header.stamp = stamp;
    m.header.frame_id = s_.laser_frame;
    m.angle_min = static_cast<float>(-M_PI);
    m.angle_increment = static_cast<float>(step);
    m.angle_max = static_cast<float>(-M_PI + (bins_ - 1) * step);
    m.range_min = static_cast<float>(std::max(scan.range_min, 0.01));
    m.range_max = static_cast<float>(s_.max_range);
    m.ranges.assign(bins_, 0.f);  // 0 = 无效, 不标记也不清除
    const Eigen::Isometry3d base = mount.transform();
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!(r >= scan.range_min) || r <= 0) continue;
      const double a = scan.angle_min + i * scan.angle_increment;
      float out = static_cast<float>(r);
      if (r > s_.max_range || r > scan.range_max) {
        out = std::numeric_limits<float>::infinity();  // 超量程: 只用来清空地
      } else {
        const Eigen::Vector3d p = base * Eigen::Vector3d(r * std::cos(a), r * std::sin(a), 0);
        if (std::hypot(p.x(), p.y()) < s_.self_radius) continue;  // 打在车身上
      }
      int k = static_cast<int>(std::lround((wrap_angle(a) + M_PI) / step)) % bins_;
      if (k < 0) k += bins_;
      if (m.ranges[k] == 0.f || out < m.ranges[k]) m.ranges[k] = out;
    }
    scan_pub_->publish(m);
  }

  void on_odometry(double now, const Pose2& odom, const Twist2& velocity) override {
    if (!bridge_) return;
    const rclcpp::Time stamp = bridge_->to_ros(now);
    publish_transform(stamp, odom);
    nav_msgs::msg::Odometry m;
    m.header.stamp = stamp;
    m.header.frame_id = s_.odom_frame;
    m.child_frame_id = s_.base_frame;
    m.pose.pose.position.x = odom.x;
    m.pose.pose.position.y = odom.y;
    m.pose.pose.orientation = heading(odom.theta);
    m.twist.twist.linear.x = velocity.v;
    m.twist.twist.angular.z = velocity.w;
    odom_pub_->publish(m);

    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->odom = odom;
    }
    read_map_transform(now);
    republish_initial_pose(now);
    drive_goal(now);
  }

  void set_obstacles(double now, const std::vector<Eigen::Vector2d>& points, double cell_size) override {
    if (!bridge_ || !(cell_size > 0)) return;
    nav_msgs::msg::OccupancyGrid g;
    g.header.stamp = bridge_->to_ros(now);
    g.header.frame_id = s_.map_frame;
    g.info.resolution = static_cast<float>(cell_size);
    g.info.origin.orientation.w = 1;
    if (!points.empty()) {
      Eigen::Vector2d lo = points.front(), hi = points.front();
      for (const auto& p : points) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
      }
      const double x0 = lo.x() - cell_size / 2, y0 = lo.y() - cell_size / 2;
      const long w = std::lround((hi.x() - lo.x()) / cell_size) + 1, h = std::lround((hi.y() - lo.y()) / cell_size) + 1;
      if (w > 0 && h > 0 && w * h < 4000000) {
        g.info.origin.position.x = x0;
        g.info.origin.position.y = y0;
        g.info.width = static_cast<std::uint32_t>(w);
        g.info.height = static_cast<std::uint32_t>(h);
        g.data.assign(static_cast<std::size_t>(w * h), 0);
        for (const auto& p : points) {
          const long i = std::clamp<long>(static_cast<long>((p.x() - x0) / cell_size), 0, w - 1);
          const long j = std::clamp<long>(static_cast<long>((p.y() - y0) / cell_size), 0, h - 1);
          g.data[static_cast<std::size_t>(j * w + i)] = 100;
        }
      }
    }
    grid_pub_->publish(g);  // 空的也发: 表示 "现在什么都没有"
  }

  void set_goal(const Pose2& goal, bool use_heading) override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    State& st = *state_;
    ++st.sequence;
    st.goal = goal;
    st.use_heading = use_heading;
    st.need_send = true;
    st.next_send = 0;
    st.rejected = 0;
    st.recoveries = 0;
    st.command = {};
    st.path.clear();
    st.phase = nav::State::Planning;
    st.detail = "等待 Nav2 接受目标";
  }

  void cancel() override {
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      State& st = *state_;
      if (st.goal) st.finish(nav::State::Idle, "已取消");
      st.goal.reset();
      st.path.clear();
    }
    cancel_remote();
  }

  void set_pose(const Pose2& map_pose, const Pose2& odom) override {
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      // 记成 "给定时刻的里程计位姿对应地图里的哪里", 重发时按之后走过的路推过去
      initial_pose_ = map_pose * odom.inverse();
    }
    initial_pose_next_ = 0;
    initial_pose_tries_ = 0;
    forget();
  }

  void forget() override {
    for (const auto& client : {clear_global_, clear_local_}) {
      if (client && client->service_is_ready()) client->async_send_request(std::make_shared<Clear::Request>());
    }
  }

  bool save_map(const std::string& prefix) override {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr m;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      m = state_->map;
    }
    if (!m || m->data.size() != static_cast<std::size_t>(m->info.width) * m->info.height || m->data.empty()) {
      RDK_WARN("nav2", "还没收到 /map");
      return false;
    }
    mapping::OccupancyMap map(m->info.resolution);
    Grid<float> g(m->info.resolution, m->info.origin.position.x, m->info.origin.position.y, m->info.width,
                  m->info.height);
    for (std::size_t i = 0; i < m->data.size(); ++i) {
      const int v = m->data[i];
      g.data[i] = v < 0 ? std::numeric_limits<float>::quiet_NaN() : v >= 65 ? 2.f : v <= 25 ? -2.f : 0.f;
    }
    map.mutable_grid() = std::move(g);
    return map.save(prefix);
  }

  Twist2 update(double now) override {
    bool arrived = false;
    Twist2 out;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      State& st = *state_;
      if (!st.goal || (st.phase != nav::State::Following && st.phase != nav::State::Planning)) return {};
      if (!st.use_heading && st.distance_to_goal() <= s_.goal_tolerance) {
        // 没要求朝向: 按实测距离收尾, 不等 Nav2 原地转到某个朝向
        st.finish(nav::State::Succeeded, "离目标 " + metres(st.distance_to_goal()));
        arrived = true;
      } else if (st.phase == nav::State::Following && now - st.command_time <= s_.cmd_timeout) {
        out = st.command;
      }
    }
    if (arrived) cancel_remote();
    return out;
  }

  Pose2 map_from_odom() const override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->map_from_odom;
  }

  nav::Status status() const override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return {state_->phase, state_->detail, state_->distance_to_goal(), state_->recoveries};
  }

  nav::Localization localization() const override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    const bool tracking = state_->have_map && hal::steady_now() - state_->map_seen <= s_.tf_timeout;
    return {tracking, tracking ? 1.0 : 0.0, 0, 0, state_->jumps};
  }

  std::optional<Pose2> goal() const override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->goal;
  }

  nav::View view() const override {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return {state_->costmap, state_->path};
  }

 private:
  void publish_transform(const rclcpp::Time& stamp, const Pose2& odom) {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = s_.odom_frame;
    t.child_frame_id = s_.base_frame;
    t.transform.translation.x = odom.x;
    t.transform.translation.y = odom.y;
    t.transform.rotation = heading(odom.theta);
    broadcaster_->sendTransform(t);
  }

  void publish_mount(const Mount& mount) {
    if (mount_sent_) return;
    mount_sent_ = true;
    const Eigen::Isometry3d pose = mount.transform();
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = bridge_->node->now();
    t.header.frame_id = s_.base_frame;
    t.child_frame_id = s_.laser_frame;
    t.transform.translation.x = pose.translation().x();
    t.transform.translation.y = pose.translation().y();
    t.transform.translation.z = pose.translation().z();
    t.transform.rotation = quaternion(Eigen::Quaterniond(pose.linear()));
    static_broadcaster_->sendTransform(t);
  }

  void read_map_transform(double now) {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(s_.map_frame, s_.odom_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException&) {
      return;
    }
    // AMCL / slam_toolbox 会把时间戳往后推一点 (age 为负), 只挑出真正过期的
    const double age = (bridge_->node->now() - rclcpp::Time(t.header.stamp, RCL_ROS_TIME)).seconds();
    if (age > s_.tf_timeout) return;
    const Pose2 fresh{t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)};
    std::lock_guard<std::mutex> lock(state_->mutex);
    State& st = *state_;
    // 地图系跳变 (第一次定位、闭环、重定位): 框架记在地图系里的东西要跟着搬
    if (fresh.distance(st.map_from_odom) > 0.15 || std::abs(wrap_angle(fresh.theta - st.map_from_odom.theta)) > 0.09) {
      ++st.jumps;
    }
    st.map_from_odom = fresh;
    st.have_map = true;
    st.map_seen = now;
  }

  /// 定位节点可能还没激活: 没看到 map -> odom 之前每秒重发一次
  void republish_initial_pose(double now) {
    if (!initial_pose_ || now < initial_pose_next_) return;
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    bool have_map;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      const Pose2 pose = *initial_pose_ * state_->odom;
      m.pose.pose.position.x = pose.x;
      m.pose.pose.position.y = pose.y;
      m.pose.pose.orientation = heading(pose.theta);
      have_map = state_->have_map;
    }
    if (have_map && initial_pose_tries_ > 0) {  // 之前发的已经生效
      initial_pose_.reset();
      return;
    }
    if (pose_pub_->get_subscription_count() == 0) return;
    m.header.stamp = bridge_->to_ros(now);
    m.header.frame_id = s_.map_frame;
    m.pose.covariance[0] = m.pose.covariance[7] = 0.25;
    m.pose.covariance[35] = 0.07;
    pose_pub_->publish(m);
    initial_pose_next_ = now + 1.0;
    if (have_map || ++initial_pose_tries_ >= 30) initial_pose_.reset();
  }

  void drive_goal(double now) {
    Navigate::Goal request;
    int sequence;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      State& st = *state_;
      // 走着走着定位节点没了: 目标作废, 恢复之后不自己接着走
      if (st.goal && st.phase == nav::State::Following && now - st.map_seen > kLostTime) {
        st.finish(nav::State::Failed, "Nav2 掉线 (map -> odom 停了), 目标作废");
        return;
      }
      if (!st.need_send || !st.goal || now < st.next_send || !st.have_map || !client_->action_server_is_ready()) return;
      st.need_send = false;
      sequence = st.sequence;
      const Pose2 pose = st.map_from_odom * st.odom;
      // 不要求朝向时给一个顺路的朝向, 到位置就收尾 (见 update)
      const double theta = st.use_heading ? st.goal->theta : std::atan2(st.goal->y - pose.y, st.goal->x - pose.x);
      request.pose.header.frame_id = s_.map_frame;
      request.pose.header.stamp = bridge_->node->now();
      request.pose.pose.position.x = st.goal->x;
      request.pose.pose.position.y = st.goal->y;
      request.pose.pose.orientation = heading(theta);
    }
    auto st = state_;
    const Settings settings = s_;
    std::weak_ptr<rclcpp_action::Client<Navigate>> weak = client_;
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [st, weak, sequence](GoalHandle::SharedPtr handle) {
      std::lock_guard<std::mutex> lock(st->mutex);
      if (sequence != st->sequence) {  // 发出去之后又换了目标或取消了
        const auto client = weak.lock();
        if (handle && client) {
          try {
            client->async_cancel_goal(handle);
          } catch (const std::exception&) {
          }
        }
        return;
      }
      if (handle) {
        st->phase = nav::State::Following;
        st->detail = "";
      } else if (++st->rejected < 30) {  // Nav2 的生命周期节点还没激活时会拒绝
        st->need_send = true;
        st->next_send = hal::steady_now() + 1.0;
        st->detail = "Nav2 还没接受目标, 重试中";
      } else {
        st->finish(nav::State::Failed, "Nav2 一直拒绝目标");
      }
    };
    options.feedback_callback = [st, sequence](GoalHandle::SharedPtr, std::shared_ptr<const Navigate::Feedback> f) {
      std::lock_guard<std::mutex> lock(st->mutex);
      if (sequence == st->sequence) st->recoveries = f->number_of_recoveries;
    };
    options.result_callback = [st, sequence, settings](const GoalHandle::WrappedResult& result) {
      std::lock_guard<std::mutex> lock(st->mutex);
      if (sequence != st->sequence || !st->goal) return;
      if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
        st->finish(nav::State::Failed, result.code == rclcpp_action::ResultCode::ABORTED ? "Nav2 放弃了这个目标"
                                                                                         : "Nav2 取消了这个目标");
        return;
      }
      // 不直接信 "成功": Humble 的到达判断在 TF 过期时可能原地报成功, 按实测位姿复核
      const double distance = st->distance_to_goal();
      const double turned = std::abs(wrap_angle(st->goal->theta - (st->map_from_odom * st->odom).theta));
      if (distance <= settings.goal_tolerance + 0.10 && (!st->use_heading || turned <= settings.yaw_tolerance)) {
        st->finish(nav::State::Succeeded, "离目标 " + metres(distance));
      } else {
        st->finish(nav::State::Failed, "Nav2 报告到达, 实测离目标 " + metres(distance));
      }
    };
    client_->async_send_goal(request, options);
  }

  void cancel_remote() {
    if (client_ && client_->action_server_is_ready()) client_->async_cancel_all_goals();
  }

  Settings s_;
  std::shared_ptr<State> state_;
  std::shared_ptr<Bridge> bridge_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_, costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp_action::Client<Navigate>::SharedPtr client_;
  rclcpp::Client<Clear>::SharedPtr clear_global_, clear_local_;
  std::optional<Pose2> initial_pose_;  ///< map_from_odom 的初值; 只有主线程用
  double initial_pose_next_ = 0;
  int initial_pose_tries_ = 0;
  bool mount_sent_ = false;
  int bins_ = 0;
};

}  // namespace

void register_nav2_navigation() {
  Registry<nav::INavigation>::instance().add(
      "nav2", [](const Section& n, const Config& config) -> std::unique_ptr<nav::INavigation> {
        Settings s;
        s.map_frame = n.str("map_frame", s.map_frame);
        s.odom_frame = n.str("odom_frame", s.odom_frame);
        s.base_frame = n.str("base_frame", s.base_frame);
        s.laser_frame = n.str("laser_frame", s.laser_frame);
        s.goal_tolerance = n.num("goal_tolerance", s.goal_tolerance);
        s.yaw_tolerance = n.num("yaw_tolerance", s.yaw_tolerance);
        s.cmd_timeout = n.num("cmd_timeout", s.cmd_timeout);
        s.tf_timeout = n.num("tf_timeout", s.tf_timeout);
        s.max_range = config.section("robot").num("lidar_max_range", s.max_range);
        s.self_radius = config.section("robot").num("lidar_self_radius", s.self_radius);
        return std::make_unique<Nav2Navigation>(s);
      });
}

}  // namespace rdk::ros2
