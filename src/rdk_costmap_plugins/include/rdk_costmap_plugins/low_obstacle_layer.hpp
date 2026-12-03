#pragma once

#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rdk_costmap_plugins {

/// 把低矮障碍物节点的记忆栅格原样盖进代价地图。
///
/// 为什么不用 ObstacleLayer / VoxelLayer 直接吃点云: 它们靠从传感器发出的射线清除, 射向远处地面的射线
/// 会扫过相机盲区里 (< 0.6 m) 的低矮障碍物上方, 在 2D 层里就把它擦掉了。记不记、擦不擦由节点按
/// "有没有看穿" 决定, 这一层不自己做清除。
///
/// 参数: topic, data_timeout (s), fail_closed (数据停了就让代价地图 "不是最新", Nav2 停车)
class LowObstacleLayer : public nav2_costmap_2d::Layer {
 public:
  void onInitialize() override;
  void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y, double* max_x,
                    double* max_y) override;
  void updateCosts(nav2_costmap_2d::Costmap2D& master, int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  bool isClearable() override { return false; }

 private:
  void on_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  rclcpp::Time received_;
  std::vector<std::pair<double, double>> stamped_;  ///< 这一周期要盖的点 (代价地图全局系)
  std::vector<std::pair<double, double>> previous_;
  double data_timeout_ = 1.0;
  bool fail_closed_ = true;
};

}  // namespace rdk_costmap_plugins
