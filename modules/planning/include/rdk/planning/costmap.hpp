#pragma once

// 代价地图: 若干 "层" 各自标出哪里有东西, 最后统一按车半径膨胀。
// 新增一种障碍来源 (超声、防撞条、禁行区……) 就写一个 ICostLayer, 规划和控制不用改。

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "rdk/common/config.hpp"
#include "rdk/common/grid.hpp"
#include "rdk/common/types.hpp"

namespace rdk::planning {

constexpr std::uint8_t kLethal = 254;     ///< 障碍本身
constexpr std::uint8_t kInscribed = 253;  ///< 车中心放这里一定碰
constexpr std::uint8_t kUnknown = 255;    ///< 没观测过

struct CostmapConfig {
  double resolution = 0.05;
  double robot_radius = 0.18;
  double inflation_radius = 0.45;
  double cost_decay = 8.0;      ///< 膨胀代价随距离指数衰减
  double window = 6.0;          ///< m, 至少覆盖车周围这么远
};
CostmapConfig load_costmap_config(const Section& section);

class Costmap {
 public:
  Grid<std::uint8_t> grid;
  std::uint8_t cost(double x, double y) const {
    const int i = grid.col(x), j = grid.row(y);
    return grid.inside(i, j) ? grid.at(i, j) : kUnknown;
  }
  /// 车中心在这里会碰 (未知不算)
  bool blocked(double x, double y) const {
    const std::uint8_t c = cost(x, y);
    return c == kLethal || c == kInscribed;
  }
};

/// 一层: 往 lethal 掩码里标障碍; 需要时扩大范围
class ICostLayer {
 public:
  virtual ~ICostLayer() = default;
  /// 这一层有东西的范围 (地图系), 用来决定代价地图多大; 没有返回 false
  virtual bool bounds(double& x0, double& y0, double& x1, double& y1) const = 0;
  virtual void mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const = 0;
};

/// 静态层: 占据对数几率栅格 (NaN = 未知, > 0.6 占用), 建图结果或加载的地图
class StaticLayer : public ICostLayer {
 public:
  void set(const Grid<float>* logodds) { map_ = logodds; }
  bool bounds(double& x0, double& y0, double& x1, double& y1) const override;
  void mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const override;

 private:
  const Grid<float>* map_ = nullptr;
};

/// 实时雷达层: 打到的格子记一段时间, 射线穿过就擦掉 (地图里没有的行人、临时堆放物)
class ScanLayer : public ICostLayer {
 public:
  explicit ScanLayer(double resolution = 0.05, double persistence = 3.0)
      : stamps_(resolution, 0, 0, 0, 0), persistence_(persistence) {}
  /// 地图系: 射线起点, 打到的点, 超量程射线终点
  void update(double stamp, const Eigen::Vector2d& origin, const std::vector<Eigen::Vector2d>& hits,
              const std::vector<Eigen::Vector2d>& free_ends);
  void advance(double now);
  void clear();
  std::uint64_t version() const { return version_; }
  bool bounds(double& x0, double& y0, double& x1, double& y1) const override;
  void mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const override;

 private:
  Grid<float> stamps_;  ///< 最后一次打到的时间 (相对 t0_), < 0 = 无
  double persistence_;
  double t0_ = 0;
  double now_ = -std::numeric_limits<double>::infinity();
  double last_scan_stamp_ = -std::numeric_limits<double>::infinity();
  float earliest_ = std::numeric_limits<float>::infinity();
  std::uint64_t version_ = 0;
  mutable std::uint64_t bounds_version_ = 0;
  mutable std::optional<std::array<double, 4>> bounds_;
};

/// 点层: 别的模块给的障碍格中心 (例如低矮障碍记忆), 每个周期整组替换
class PointLayer : public ICostLayer {
 public:
  bool set(const std::vector<Eigen::Vector2d>& points, double size);
  bool bounds(double& x0, double& y0, double& x1, double& y1) const override;
  void mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const override;

 private:
  std::vector<Eigen::Vector2d> points_;
  double size_ = 0.05;
};

struct CostmapGeometry {
  double x, y;
  int width, height;
  bool matches(const Grid<std::uint8_t>& grid) const {
    return x == grid.origin_x && y == grid.origin_y && width == grid.width && height == grid.height;
  }
};

class CostmapBuilder {
 public:
  explicit CostmapBuilder(const CostmapConfig& config) : config_(config) {}
  const CostmapConfig& config() const { return config_; }
  /// layers 里的指针在调用期间有效即可
  Costmap build(const Pose2& robot, const std::vector<const ICostLayer*>& layers) const;
  CostmapGeometry geometry(const Pose2& robot, const std::vector<const ICostLayer*>& layers) const;
  Costmap build_grid(const CostmapGeometry& geometry, const std::vector<const ICostLayer*>& layers) const;

 private:
  CostmapConfig config_;
};

}  // namespace rdk::planning
