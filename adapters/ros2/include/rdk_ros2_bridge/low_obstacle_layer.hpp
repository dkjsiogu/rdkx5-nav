#pragma once

#include <mutex>
#include <utility>
#include <vector>

#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rdk_ros2_bridge {

/// 把框架给的 "雷达看不见的障碍" 栅格原样盖进 Nav2 代价地图。
///
/// 为什么不用 ObstacleLayer / VoxelLayer 直接吃点云: 它们靠从传感器发出的射线清除, 射向远处地面的射线
/// 会扫过相机盲区里 (< 0.6 m) 的低矮障碍物上方, 在 2D 层里就把它擦掉了。记不记、擦不擦由框架的感知
/// 模块按 "有没有看穿" 决定, 这一层不自己做清除。
///
/// 数据停了怎么办不在这里管: Nav2 的速度要经过框架的运行时才到底盘, 深度数据一停运行时直接停车。
///
/// 参数: enabled, topic
class LowObstacleLayer : public nav2_costmap_2d::Layer {
 public:
  void onInitialize() override;
  void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y, double* max_x,
                    double* max_y) override;
  void updateCosts(nav2_costmap_2d::Costmap2D& master, int min_i, int min_j, int max_i, int max_j) override;
  void reset() override {}
  /// 清代价地图的恢复动作不清这一层: 盲区里的东西清掉就再也看不到了
  bool isClearable() override { return false; }

 private:
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  std::vector<std::pair<double, double>> stamped_;  ///< 这一周期要盖的点 (代价地图全局系)
};

}  // namespace rdk_ros2_bridge
