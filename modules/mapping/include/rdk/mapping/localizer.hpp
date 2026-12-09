#pragma once

// 建图和定位对上层是同一个接口: 给一帧雷达和这一刻的里程计位姿, 回答 map_from_odom。
// 以后要换别的算法 (Cartographer、AMCL……) 实现这个接口即可。

#include <cstdint>
#include <memory>
#include <string>

#include "rdk/common/config.hpp"
#include "rdk/mapping/occupancy_map.hpp"

namespace rdk::mapping {

struct PoseStatus {
  bool tracking = false;  ///< 当前匹配可信
  double score = 0;       ///< 最近一次匹配的内点比例
  int keyframes = 0;
  int loops = 0;          ///< 接受过的闭环数 (仅建图)
  int jumps = 0;          ///< 地图系发生跳变的次数 (闭环、重定位、人工设位姿); 记在地图系里的东西要跟着搬
};

class ILocalization {
 public:
  virtual ~ILocalization() = default;
  /// odom: 雷达采样时刻的里程计位姿。返回 map_from_base
  virtual Pose2 update(const ScanPoints& scan, const Pose2& odom) = 0;
  virtual Pose2 map_from_odom() const = 0;
  virtual const OccupancyMap& map() const = 0;
  virtual std::uint64_t map_version() const = 0;
  virtual PoseStatus status() const = 0;
  /// 人工给定当前位姿 (地图系)
  virtual void reset_pose(const Pose2& map_pose, const Pose2& odom) = 0;
};

struct SlamConfig {
  double resolution = 0.05;
  double sigma = 0.08;               ///< 似然场宽度 m
  double keyframe_distance = 0.20;
  double keyframe_angle = 0.25;
  int submap_keyframes = 25;         ///< 前端匹配对最近这么多个关键帧
  double window_xy = 0.15;
  double window_theta = 0.10;
  double min_inlier = 0.35;
  int lost_after = 3;               ///< 连续匹配失效的停车阈值
  int loop_min_gap = 30;             ///< 相隔至少这么多关键帧才算闭环
  double loop_radius = 1.0;          ///< m, 加上走过路程的 loop_drift 倍
  double loop_drift = 0.04;
  double loop_max_radius = 4.0;
  double loop_window_xy = 1.0;
  double loop_window_theta = 0.35;
  double loop_min_inlier = 0.70;
  double loop_min_degeneracy = 0.08; ///< 长直墙 (只能定一个方向) 不拿来闭环
  int rebuild_per_update = 15;       ///< 闭环后每帧雷达重建这么多个关键帧
};
SlamConfig load_slam_config(const Section& section);

/// 在线建图: 里程计预测 -> 对最近子图匹配 -> 关键帧位姿图 -> 闭环优化
std::unique_ptr<ILocalization> make_slam(const SlamConfig& config);

struct LocalizerConfig {
  double sigma = 0.10;
  double window_xy = 0.20;
  double window_theta = 0.12;
  double min_inlier = 0.45;
  int lost_after = 20;               ///< 连续这么多帧对不上就放大搜索范围
};
LocalizerConfig load_localizer_config(const Section& section);

/// 已知地图上的定位
std::unique_ptr<ILocalization> make_map_localizer(OccupancyMap map, const LocalizerConfig& config);

}  // namespace rdk::mapping
