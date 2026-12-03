#include "rdk_costmap_plugins/low_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>

#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace rdk_costmap_plugins {

void LowObstacleLayer::onInitialize() {
  auto node = node_.lock();
  if (!node) throw std::runtime_error("LowObstacleLayer: 节点已经销毁");
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/low_obstacle/grid")));
  declareParameter("data_timeout", rclcpp::ParameterValue(1.0));
  declareParameter("fail_closed", rclcpp::ParameterValue(true));
  std::string topic;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic);
  node->get_parameter(name_ + ".data_timeout", data_timeout_);
  node->get_parameter(name_ + ".fail_closed", fail_closed_);

  received_ = rclcpp::Time(0, 0, clock_->get_clock_type());
  current_ = !(enabled_ && fail_closed_);
  if (!enabled_) return;
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      topic, rclcpp::QoS(1).reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { on_grid(m); }, options);
  RCLCPP_INFO(logger_, "%s: 订阅 %s", name_.c_str(), topic.c_str());
}

void LowObstacleLayer::on_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid) {
  std::lock_guard<std::mutex> lock(mutex_);
  grid_ = grid;
  received_ = clock_->now();
}

void LowObstacleLayer::updateBounds(double, double, double, double* min_x, double* min_y, double* max_x,
                                    double* max_y) {
  if (!enabled_) {
    current_ = true;
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const bool fresh = grid_ && (clock_->now() - received_).seconds() <= data_timeout_;
  current_ = fresh || !fail_closed_;
  if (!fresh && grid_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "低矮障碍物栅格超过 %.1f s 没更新%s", data_timeout_,
                         fail_closed_ ? ", 代价地图标记为过期" : "");
  }

  std::vector<std::pair<double, double>> cells;
  if (grid_) {
    tf2::Transform to_global;
    to_global.setIdentity();
    bool have_tf = true;
    const std::string global = layered_costmap_->getGlobalFrameID();
    if (grid_->header.frame_id != global) {
      try {
        const auto t = tf_->lookupTransform(global, grid_->header.frame_id, tf2::TimePointZero);
        tf2::fromMsg(t.transform, to_global);
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "TF %s <- %s: %s", global.c_str(),
                             grid_->header.frame_id.c_str(), e.what());
        have_tf = false;
        current_ = !fail_closed_;
      }
    }
    if (have_tf) {
      const auto& info = grid_->info;
      const double res = info.resolution;
      for (std::uint32_t j = 0; j < info.height; ++j) {
        for (std::uint32_t i = 0; i < info.width; ++i) {
          if (grid_->data[static_cast<std::size_t>(j) * info.width + i] < 50) continue;
          // 每格取四个点, 坐标系有旋转时不漏缝
          for (const double dj : {0.25, 0.75}) {
            for (const double di : {0.25, 0.75}) {
              const tf2::Vector3 p = to_global * tf2::Vector3(info.origin.position.x + (i + di) * res,
                                                              info.origin.position.y + (j + dj) * res, 0);
              cells.emplace_back(p.x(), p.y());
            }
          }
        }
      }
    }
  }
  // 上次盖过的地方也要划进更新范围, 否则节点已经清掉的格子会留在总图里
  for (const auto* list : {&cells, &previous_}) {
    for (const auto& [x, y] : *list) {
      *min_x = std::min(*min_x, x);
      *min_y = std::min(*min_y, y);
      *max_x = std::max(*max_x, x);
      *max_y = std::max(*max_y, y);
    }
  }
  stamped_ = std::move(cells);
  previous_ = stamped_;
}

void LowObstacleLayer::updateCosts(nav2_costmap_2d::Costmap2D& master, int min_i, int min_j, int max_i, int max_j) {
  if (!enabled_) return;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [x, y] : stamped_) {
    unsigned int mx = 0, my = 0;
    if (!master.worldToMap(x, y, mx, my)) continue;
    const int i = static_cast<int>(mx), j = static_cast<int>(my);
    if (i < min_i || j < min_j || i >= max_i || j >= max_j) continue;
    master.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
}

void LowObstacleLayer::reset() {
  // 清除代价地图的恢复动作不清掉记忆: 盲区里的东西清掉就再也看不到了。要清记忆调 /low_obstacle/clear
  std::lock_guard<std::mutex> lock(mutex_);
  current_ = !(enabled_ && fail_closed_);
}

}  // namespace rdk_costmap_plugins

PLUGINLIB_EXPORT_CLASS(rdk_costmap_plugins::LowObstacleLayer, nav2_costmap_2d::Layer)
