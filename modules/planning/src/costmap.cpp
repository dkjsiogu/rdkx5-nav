#include "rdk/planning/costmap.hpp"

#include <algorithm>
#include <cmath>

namespace rdk::planning {
namespace {

void stamp_point(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known, double x, double y, double size) {
  // 点代表一个边长 size 的格子, 取四个角附近, 栅格不对齐时不漏
  for (const double dx : {-0.25, 0.25}) {
    for (const double dy : {-0.25, 0.25}) {
      const int i = lethal.col(x + dx * size), j = lethal.row(y + dy * size);
      if (!lethal.inside(i, j)) continue;
      lethal.at(i, j) = 1;
      known.at(i, j) = 1;
    }
  }
}

}  // namespace

CostmapConfig load_costmap_config(const Section& s) {
  CostmapConfig c;
  c.resolution = s.num("resolution", c.resolution);
  c.robot_radius = s.num("robot_radius", c.robot_radius);
  c.inflation_radius = s.num("inflation_radius", c.inflation_radius);
  c.cost_decay = s.num("cost_decay", c.cost_decay);
  c.window = s.num("window", c.window);
  return c;
}

bool StaticLayer::bounds(double& x0, double& y0, double& x1, double& y1) const {
  if (!map_ || map_->empty()) return false;
  x0 = map_->origin_x;
  y0 = map_->origin_y;
  x1 = x0 + map_->width * map_->resolution;
  y1 = y0 + map_->height * map_->resolution;
  return true;
}

void StaticLayer::mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const {
  if (!map_ || map_->empty()) return;
  for (int j = 0; j < lethal.height; ++j) {
    const int mj = map_->row(lethal.center_y(j));
    if (mj < 0 || mj >= map_->height) continue;
    for (int i = 0; i < lethal.width; ++i) {
      const int mi = map_->col(lethal.center_x(i));
      if (mi < 0 || mi >= map_->width) continue;
      const float v = map_->at(mi, mj);
      if (std::isnan(v)) continue;
      known.at(i, j) = 1;
      if (v > 0.6f) lethal.at(i, j) = 1;
    }
  }
}

void ScanLayer::update(double stamp, const Eigen::Vector2d& origin, const std::vector<Eigen::Vector2d>& hits,
                       const std::vector<Eigen::Vector2d>& free_ends) {
  if (!std::isfinite(stamp) || stamp < last_scan_stamp_ || stamp < now_ - persistence_) return;
  if (!std::isfinite(last_scan_stamp_)) t0_ = stamp;
  last_scan_stamp_ = stamp;
  advance(stamp);
  double x0 = origin.x(), y0 = origin.y(), x1 = x0, y1 = y0;
  for (const auto* list : {&hits, &free_ends}) {
    for (const auto& p : *list) {
      x0 = std::min(x0, p.x());
      y0 = std::min(y0, p.y());
      x1 = std::max(x1, p.x());
      y1 = std::max(y1, p.y());
    }
  }
  const double old_x = stamps_.origin_x, old_y = stamps_.origin_y;
  stamps_.cover(x0, y0, x1, y1, -1.f);
  bool changed = std::isfinite(earliest_) && (old_x != stamps_.origin_x || old_y != stamps_.origin_y);
  const int oi = stamps_.col(origin.x()), oj = stamps_.row(origin.y());
  const float t = static_cast<float>(stamp - t0_);
  // Protect the current scan's endpoints from all the free rays in this scan.
  for (const auto& p : hits) {
    const int i = stamps_.col(p.x()), j = stamps_.row(p.y());
    if (!stamps_.inside(i, j)) continue;
    float& hit = stamps_.at(i, j);
    changed |= hit == -1.f;
    hit = -2.f;
  }
  auto clear_ray = [&](const Eigen::Vector2d& p) {
    walk_line(oi, oj, stamps_.col(p.x()), stamps_.row(p.y()), [&](int i, int j) {
      if (!stamps_.inside(i, j)) return;
      float& hit = stamps_.at(i, j);
      if (hit >= 0) {
        changed = true;
        hit = -1.f;
      }
    });
  };
  for (const auto& p : hits) clear_ray(p);
  for (const auto& p : free_ends) clear_ray(p);
  for (const auto& p : hits) {
    const int i = stamps_.col(p.x()), j = stamps_.row(p.y());
    if (stamps_.inside(i, j)) stamps_.at(i, j) = t;
  }
  if (!hits.empty()) earliest_ = std::min(earliest_, t);
  if (changed) ++version_;
}

void ScanLayer::advance(double now) {
  now_ = std::max(now_, now);
  const float oldest = static_cast<float>(now_ - t0_ - persistence_);
  if (earliest_ >= oldest) return;
  earliest_ = std::numeric_limits<float>::infinity();
  bool changed = false;
  for (float& t : stamps_.data) {
    if (t < 0) continue;
    if (t < oldest) {
      t = -1.f;
      changed = true;
    } else {
      earliest_ = std::min(earliest_, t);
    }
  }
  if (changed) ++version_;
}

void ScanLayer::clear() {
  stamps_ = Grid<float>(stamps_.resolution, 0, 0, 0, 0);
  if (std::isfinite(earliest_)) ++version_;
  earliest_ = std::numeric_limits<float>::infinity();
}

bool ScanLayer::bounds(double& x0, double& y0, double& x1, double& y1) const {
  if (bounds_version_ != version_) {
    bounds_version_ = version_;
    bounds_.reset();
    for (int j = 0; j < stamps_.height; ++j) {
      for (int i = 0; i < stamps_.width; ++i) {
        if (stamps_.at(i, j) < 0) continue;
        const double x = stamps_.center_x(i), y = stamps_.center_y(j);
        if (!bounds_) bounds_ = std::array{x, y, x, y};
        auto& [a, b, c, d] = *bounds_;
        a = std::min(a, x);
        b = std::min(b, y);
        c = std::max(c, x);
        d = std::max(d, y);
      }
    }
  }
  if (!bounds_) return false;
  x0 = (*bounds_)[0];
  y0 = (*bounds_)[1];
  x1 = (*bounds_)[2];
  y1 = (*bounds_)[3];
  return true;
}

void ScanLayer::mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const {
  if (stamps_.empty()) return;
  for (int j = 0; j < stamps_.height; ++j) {
    for (int i = 0; i < stamps_.width; ++i) {
      const float t = stamps_.at(i, j);
      if (t >= 0) stamp_point(lethal, known, stamps_.center_x(i), stamps_.center_y(j), stamps_.resolution);
    }
  }
}

bool PointLayer::set(const std::vector<Eigen::Vector2d>& points, double size) {
  if (points == points_ && (points.empty() || size_ == size)) return false;
  points_ = points;
  size_ = size;
  return true;
}

bool PointLayer::bounds(double& x0, double& y0, double& x1, double& y1) const {
  if (points_.empty()) return false;
  x0 = x1 = points_[0].x();
  y0 = y1 = points_[0].y();
  for (const auto& p : points_) {
    x0 = std::min(x0, p.x());
    y0 = std::min(y0, p.y());
    x1 = std::max(x1, p.x());
    y1 = std::max(y1, p.y());
  }
  return true;
}

void PointLayer::mark(Grid<std::uint8_t>& lethal, Grid<std::uint8_t>& known) const {
  for (const auto& p : points_) stamp_point(lethal, known, p.x(), p.y(), size_);
}

Costmap CostmapBuilder::build(const Pose2& robot, const std::vector<const ICostLayer*>& layers) const {
  return build_grid(geometry(robot, layers), layers);
}

CostmapGeometry CostmapBuilder::geometry(const Pose2& robot, const std::vector<const ICostLayer*>& layers) const {
  double x0 = robot.x - config_.window, y0 = robot.y - config_.window;
  double x1 = robot.x + config_.window, y1 = robot.y + config_.window;
  for (const auto* layer : layers) {
    double a = 0, b = 0, c = 0, d = 0;
    if (layer->bounds(a, b, c, d)) {
      x0 = std::min(x0, a);
      y0 = std::min(y0, b);
      x1 = std::max(x1, c);
      y1 = std::max(y1, d);
    }
  }
  const double r = config_.resolution;
  x0 = std::floor(x0 / r) * r;
  y0 = std::floor(y0 / r) * r;
  const int w = static_cast<int>(std::ceil((x1 - x0) / r)) + 1, h = static_cast<int>(std::ceil((y1 - y0) / r)) + 1;
  return {x0, y0, w, h};
}

Costmap CostmapBuilder::build_grid(const CostmapGeometry& geometry, const std::vector<const ICostLayer*>& layers) const {
  const auto [x0, y0, w, h] = geometry;
  const double r = config_.resolution;
  Grid<std::uint8_t> lethal(r, x0, y0, w, h, 0), known(r, x0, y0, w, h, 0);
  for (const auto* layer : layers) layer->mark(lethal, known);

  const Grid<float> distance = distance_field(r, x0, y0, w, h, [&](int i, int j) { return lethal.at(i, j) != 0; });
  Costmap out;
  out.grid = Grid<std::uint8_t>(r, x0, y0, w, h, 0);
  for (std::size_t k = 0; k < out.grid.data.size(); ++k) {
    const double d = distance.data[k];
    std::uint8_t c = 0;
    if (lethal.data[k]) {
      c = kLethal;
    } else if (d <= config_.robot_radius) {
      c = kInscribed;
    } else if (d < config_.inflation_radius) {
      c = static_cast<std::uint8_t>(252.0 * std::exp(-config_.cost_decay * (d - config_.robot_radius)));
    }
    if (c < kInscribed && !known.data[k]) c = c > 0 ? c : kUnknown;
    out.grid.data[k] = c;
  }
  return out;
}

}  // namespace rdk::planning
