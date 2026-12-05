#pragma once

// 2D 雷达扫描面以下 (以及悬空) 的障碍物: 深度图 -> 按误差预算分类 -> 世界坐标系里的记忆栅格。
//
// 记忆栅格的规则 (从 jetson-vision 的 "看不见就不下结论" 搬过来):
//   * 看到: 一格里高出地面的像素够多 -> 加分
//   * 看穿: 视线穿过这格原来障碍物所在的位置、打到了更远的地方 -> 减分
//   * 其它 (在相机盲区里 / 出了画面 / 被更近的东西挡住 / 没有深度) -> 分数不变
// 深度相机看不到 0.6 m 以内, 所以车越靠近低矮障碍物越看不见它, 只能靠记忆。

#include <cstdint>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

#include "rdk/perception/ground_plane.hpp"
#include "rdk/perception/detector_config.hpp"

namespace rdk::perception {

struct Cell {
  float log_odds = 0;
  float height = 0;      ///< m, 见过的最高点 (离地); 坑为负
  float height_low = 0;  ///< m, 见过的最低点 (离地)。清除时只看 [最低, 最高] 这段, 桌面下面是空的不能算 "桌面没了"
  double last_hit = 0;   ///< s
  bool drop = false;     ///< 台阶向下 / 坑
};

struct CellPoint {
  double x = 0, y = 0;  ///< 世界系, 格子中心
  float height = 0;
  float freshness = 1;  ///< 0..1, 1 = 刚看到, 随未观测时间衰减 (供可视化淡出)
  bool drop = false;
};

/// 深度图可视化快照 (降采样到 sample_columns 宽):
/// pixels 每个 uint16_t 的低 14 位是深度毫米 (0=无效), 高 2 位是分类 (0=普通/高于车, 1=地面, 2=障碍, 3=坑/台阶向下)
struct DepthPreview {
  struct Box {
    int u0 = 0, v0 = 0, u1 = 0, v1 = 0;  ///< 预览图像素坐标
    float dist = 0;                      ///< m, 最近距离 (10% 分位, 抗单点噪点)
    float height = 0;                    ///< m, 相对地面高度 (坑为负)
    bool drop = false;
  };
  int width = 0, height = 0;
  float min_range = 0.6f, max_range = 3.5f;
  std::vector<std::uint16_t> pixels;
  std::vector<Box> boxes;
};

struct FrameStats {
  GroundPlane ground;
  int valid_pixels = 0;     ///< 在测距范围内的采样像素
  int sampled_pixels = 0;
  int obstacle_pixels = 0;
  int drop_pixels = 0;
  int ground_pixels = 0;
  int cells_hit = 0;
  int cells_cleared = 0;    ///< 本帧减过分的格子
  bool clearing_skipped = false;  ///< 转得太快, 这一帧只加不减
};

/// "世界系" 由调用者决定, 应当是不随时间漂移的那个 (有定位时是地图系)。记忆如果放在里程计系,
/// 之后累积的漂移会套到早先看到的东西上。
struct FrameInput {
  const DepthImage* depth = nullptr;
  Eigen::Isometry3d base_from_camera = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d world_from_base = Eigen::Isometry3d::Identity();
  double stamp = 0;       ///< s
  double yaw_rate = 0;    ///< rad/s
  /// 补充深度 (例如单目深度对齐出来的填补图): 只加分, 不清除, 不参与地面拟合
  bool mark_only = false;
};

class Detector {
 public:
  explicit Detector(const DetectorConfig& config) : config_(config) {}

  const DetectorConfig& config() const { return config_; }
  FrameStats process(const FrameInput& input);

  /// 当前确认占用的格子
  std::vector<CellPoint> occupied() const;
  /// 本帧看到地面的格子中心 (世界系), 只给可视化用
  const std::vector<CellPoint>& free_cells() const { return free_cells_; }
  /// 本帧的障碍点 (base 系), 给实时显示用
  const std::vector<Eigen::Vector3f>& live_points() const { return live_points_; }
  /// 最新一帧深度图可视化快照 (含障碍标红掩码和测距框)
  const DepthPreview& depth_preview() const { return preview_; }

  void clear() { cells_.clear(); }
  /// 世界系发生跳变 (闭环、重定位) 时把记忆整体搬过去: 新坐标 = motion * 旧坐标
  void move_memory(const Pose2& motion);
  std::size_t memory_size() const { return cells_.size(); }
  /// 测试用: 某个世界坐标所在的格子是否占用
  bool occupied_at(double x, double y) const;

  /// 高度为 h 的地面上目标, 在水平距离 r、相机高 camera_height 时能否从噪声里分出来 (写文档/诊断用)
  static double detectable_range(const DetectorConfig& config, double camera_height, double target_height);

 private:
  struct Tally {
    int obstacle = 0;
    int drop = 0;
    int ground = 0;
    float max_h = 0;    ///< 障碍像素最高
    float low_h = 0;    ///< 障碍像素最低
    float min_h = 0;    ///< 坑像素最深
    float range = 0;  ///< 到相机的最近深度
  };

  std::uint64_t key(double x, double y) const;
  void center(std::uint64_t key, double& x, double& y) const;
  int stride(const CameraModel& cam) const;
  int min_support(const CameraModel& cam, double z) const;
  bool seen_through(const Cell& cell, double x, double y, const FrameInput& input, const GroundPlane& ground,
                    const Eigen::Isometry3d& camera_from_base, double base_z) const;

  DetectorConfig config_;
  std::unordered_map<std::uint64_t, Cell> cells_;
  std::vector<CellPoint> free_cells_;
  std::vector<Eigen::Vector3f> live_points_;
  DepthPreview preview_;
  double last_stamp_ = 0;
  Eigen::Vector2d last_robot_ = Eigen::Vector2d::Zero();
};

}  // namespace rdk::perception
