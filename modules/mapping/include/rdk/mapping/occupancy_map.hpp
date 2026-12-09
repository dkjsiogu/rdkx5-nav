#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "rdk/common/grid.hpp"
#include "rdk/mapping/scan_types.hpp"

namespace rdk::mapping {

/// 对数几率占据栅格。没观测过的格子是 NaN (未知)
class OccupancyMap {
 public:
  explicit OccupancyMap(double resolution = 0.05) : grid_(resolution, 0, 0, 0, 0) {}

  /// pose: base 在地图里的位姿
  void integrate(const Pose2& pose, const ScanPoints& scan);
  void clear() { grid_ = Grid<float>(grid_.resolution, 0, 0, 0, 0); }

  const Grid<float>& grid() const { return grid_; }
  Grid<float>& mutable_grid() { return grid_; }
  double resolution() const { return grid_.resolution; }
  static bool occupied(float v) { return v > 0.6f; }   ///< NaN 比较恒为假
  static bool free(float v) { return v < -0.4f; }
  static bool unknown(float v) { return std::isnan(v); }

  /// 写成 ROS map_server 兼容的 prefix.pgm + prefix.yaml (方便和公司现有工具互通)
  bool save(const std::string& prefix) const;
  /// 读 map_server 格式的 yaml; 失败抛 std::runtime_error
  static OccupancyMap load(const std::string& yaml_path);

 private:
  Grid<float> grid_;
  std::vector<std::uint8_t> hit_mask_;
  std::vector<std::size_t> hit_cells_;
};

}  // namespace rdk::mapping
