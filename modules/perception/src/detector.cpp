#include "rdk/perception/detector.hpp"

#include <algorithm>
#include <cmath>

namespace rdk::perception {
namespace {

struct Sample {
  Eigen::Vector3f p;    ///< base 系
  Eigen::Vector3f dir;  ///< base 系里单位深度对应的位移 (R * K^-1 [u v 1])
  float z;              ///< 沿光轴的深度
};

/// 点到相机的水平距离
double horizontal(const Eigen::Vector3f& p, const Eigen::Vector3d& origin) {
  return std::hypot(p.x() - origin.x(), p.y() - origin.y());
}

}  // namespace

std::uint64_t Detector::key(double x, double y) const {
  const auto ix = static_cast<std::int32_t>(std::floor(x / config_.resolution));
  const auto iy = static_cast<std::int32_t>(std::floor(y / config_.resolution));
  return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(ix)) << 32) | static_cast<std::uint32_t>(iy);
}

void Detector::center(std::uint64_t k, double& x, double& y) const {
  const auto ix = static_cast<std::int32_t>(static_cast<std::uint32_t>(k >> 32));
  const auto iy = static_cast<std::int32_t>(static_cast<std::uint32_t>(k & 0xffffffffu));
  x = (ix + 0.5) * config_.resolution;
  y = (iy + 0.5) * config_.resolution;
}

int Detector::stride(const CameraModel& cam) const {
  return std::max(1, static_cast<int>(std::lround(static_cast<double>(cam.width) / std::max(1, config_.sample_columns))));
}

int Detector::min_support(const CameraModel& cam, double z) const {
  const double across = config_.min_target_width * cam.fx / (z * stride(cam));
  const double up = config_.min_target_height * cam.fy / (z * stride(cam));
  const int n = static_cast<int>(std::lround(config_.min_support_fraction * across * up));
  return std::clamp(n, 2, config_.min_support_cap);
}

double Detector::detectable_range(const DetectorConfig& config, double camera_height, double target_height) {
  double best = 0;
  for (double r = 0.05; r <= config.max_range; r += 0.01) {
    const double drop = camera_height - target_height;
    const double z = std::hypot(r, drop);
    const double dh = std::abs(drop) / z * config.noise.sigma_z(z);
    const double sigma = std::sqrt(dh * dh + std::pow(config.noise.sigma_height, 2) +
                                   std::pow(r * config.noise.sigma_angle, 2));
    if (z <= config.max_range && config.noise.k * sigma <= target_height) best = r;
  }
  return best;
}

bool Detector::seen_through(const Cell& cell, double x, double y, const FrameInput& input, const GroundPlane& ground,
                            const Eigen::Isometry3d& camera_from_base, double base_z) const {
  const DepthImage& frame = *input.depth;
  const CameraModel& cam = frame.camera;
  const Eigen::Isometry3d base_from_world = input.world_from_base.inverse();

  const double top = std::clamp<double>(cell.height, config_.passable_height, config_.robot_height);
  const double bottom = std::clamp<double>(cell.height_low, config_.passable_height, top);
  // 在见过障碍物的高度段里取两层: 低的一层必须看得到; 高的一层看得到就必须也看穿
  const double levels[2] = {bottom + 0.35 * (top - bottom), bottom + 0.80 * (top - bottom)};
  const double q = 0.4 * config_.resolution;
  const double offsets[5][2] = {{0, 0}, {-q, -q}, {-q, q}, {q, -q}, {q, q}};

  int low_visible = 0;
  for (int level = 0; level < 2; ++level) {
    for (const auto& off : offsets) {
      Eigen::Vector3d p = base_from_world * Eigen::Vector3d(x + off[0], y + off[1], base_z);
      p.z() = ground.height(p.x(), p.y()) + levels[level];
      const Eigen::Vector3d c = camera_from_base * p;
      if (c.z() < config_.min_range || c.z() > config_.max_range) continue;
      const int u = static_cast<int>(std::lround(cam.fx * c.x() / c.z() + cam.cx));
      const int v = static_cast<int>(std::lround(cam.fy * c.y() / c.z() + cam.cy));
      if (u < 1 || v < 1 || u >= cam.width - 1 || v >= cam.height - 1) continue;
      // 3x3 里最近的有效深度: 边上有更近的东西就不算看穿
      float nearest = 0;
      for (int dv = -1; dv <= 1; ++dv) {
        for (int du = -1; du <= 1; ++du) {
          const float d = frame.at(u + du, v + dv);
          if (d > 0 && (nearest <= 0 || d < nearest)) nearest = d;
        }
      }
      if (nearest <= 0) continue;  // 测不到: 不下结论
      if (nearest <= c.z() + config_.noise.k * config_.noise.sigma_z(c.z())) return false;  // 挡住了或者还在那里
      if (level == 0) ++low_visible;
    }
  }
  return low_visible >= 3;
}

FrameStats Detector::process(const FrameInput& input, double min_valid_fraction) {
  FrameStats stats;
  free_cells_.clear();
  live_points_.clear();
  if (!input.depth || !input.depth->camera.valid()) return stats;
  const DepthImage& frame = *input.depth;
  const CameraModel& cam = frame.camera;
  if (frame.depth.size() != static_cast<std::size_t>(cam.width) * cam.height) return stats;

  const Eigen::Vector3d origin = input.base_from_camera.translation();
  const Eigen::Matrix3f rotation = input.base_from_camera.linear().cast<float>();
  const Eigen::Vector3f origin_f = origin.cast<float>();
  const int step = stride(cam);

  std::vector<Sample> samples;
  samples.reserve((cam.width / step + 1) * (cam.height / step + 1));
  for (int v = step / 2; v < cam.height; v += step) {
    for (int u = step / 2; u < cam.width; u += step) {
      ++stats.sampled_pixels;
      const float z = frame.at(u, v);
      if (!(z > 0 && z >= config_.min_range && z <= config_.max_range && std::isfinite(z))) continue;
      const Eigen::Vector3f ray(static_cast<float>((u - cam.cx) / cam.fx), static_cast<float>((v - cam.cy) / cam.fy),
                                1.f);
      Sample s;
      s.dir = rotation * ray;
      s.p = origin_f + s.dir * z;
      s.z = z;
      if (std::hypot(s.p.x(), s.p.y()) < config_.self_radius && s.p.z() < config_.robot_height) continue;
      samples.push_back(s);
    }
  }
  stats.valid_pixels = static_cast<int>(samples.size());
  const Eigen::Vector3d robot = input.world_from_base.translation();
  const auto discard = [&](const Cell& cell, double distance) {
    const bool stale = input.stamp - cell.last_hit > config_.forget_after && distance > config_.keep_radius;
    return cell.log_odds <= 0 || distance > config_.window_radius || stale;
  };
  if (stats.valid_pixels == 0 || stats.valid_pixels < min_valid_fraction * stats.sampled_pixels) {
    for (auto it = cells_.begin(); it != cells_.end();) {
      double x = 0, y = 0;
      center(it->first, x, y);
      if (discard(it->second, std::hypot(x - robot.x(), y - robot.y()))) {
        it = cells_.erase(it);
      } else {
        ++it;
      }
    }
    return stats;
  }

  const NoiseModel& noise = config_.noise;
  GroundPlane ground;
  if (config_.ground_fit && !input.mark_only) {
    std::vector<GroundSample> candidates;
    candidates.reserve(samples.size());
    for (const auto& s : samples) {
      const double r = horizontal(s.p, origin);
      if (r > config_.ground_fit_max_range) continue;
      const double dz = s.dir.z() * noise.sigma_z(s.z);
      const double sigma = std::sqrt(dz * dz + std::pow(noise.sigma_height, 2) +
                                     std::pow(r * noise.sigma_angle_unfitted, 2));
      const double gate = std::min(noise.k * sigma, config_.ground_max_offset + r * config_.ground_max_tilt);
      if (std::abs(s.p.z()) < gate) candidates.push_back({s.p, static_cast<float>(gate)});
    }
    ground = fit_ground(candidates, config_);
  }
  stats.ground = ground;
  // 单目补充深度不做拟合, 按没修正过算
  const double sigma_angle = ground.fitted ? noise.sigma_angle : noise.sigma_angle_unfitted;

  std::unordered_map<std::uint64_t, Tally> tallies;
  tallies.reserve(2048);
  auto tally_at = [&](const Eigen::Vector3d& base_point, float z) -> Tally& {
    const Eigen::Vector3d w = input.world_from_base * base_point;
    Tally& t = tallies[key(w.x(), w.y())];
    if (t.range <= 0 || z < t.range) t.range = z;
    return t;
  };

  for (const auto& s : samples) {
    const double h = s.p.z() - ground.height(s.p.x(), s.p.y());
    if (h > config_.robot_height) continue;
    const double dhdz = s.dir.z() - (ground.a * s.dir.x() + ground.b * s.dir.y());
    const double dz = dhdz * noise.sigma_z(s.z);
    const double r = horizontal(s.p, origin);
    const double sigma =
        std::sqrt(dz * dz + std::pow(noise.sigma_height, 2) + std::pow(r * sigma_angle, 2));
    const double band = noise.k * sigma;

    if (h > std::max(config_.passable_height, band)) {
      Tally& t = tally_at(s.p.cast<double>(), s.z);
      const float hf = static_cast<float>(h);
      if (t.obstacle == 0 || hf < t.low_h) t.low_h = hf;
      ++t.obstacle;
      t.max_h = std::max(t.max_h, hf);
      live_points_.push_back(s.p);
      ++stats.obstacle_pixels;
    } else if (config_.detect_drops && h < -std::max(config_.drop_height, band)) {
      // 视线穿过地面打到了下面: 坑沿在视线和地面平面的交点
      if (dhdz >= -1e-6) continue;
      const double t_hit = (ground.height(origin.x(), origin.y()) - origin.z()) / dhdz;
      if (!(t_hit > 0)) continue;
      const Eigen::Vector3d q = origin + s.dir.cast<double>() * t_hit;
      Tally& t = tally_at(q, static_cast<float>(t_hit));
      ++t.drop;
      t.min_h = std::min(t.min_h, static_cast<float>(h));
      live_points_.push_back(q.cast<float>());
      ++stats.drop_pixels;
    } else if (std::abs(h) <= std::max(config_.passable_height, band) && band <= 2 * config_.min_target_height) {
      ++tally_at(s.p.cast<double>(), s.z).ground;
      ++stats.ground_pixels;
    }
  }

  for (const auto& [k, t] : tallies) {
    const int need = min_support(cam, t.range);
    const bool obstacle = t.obstacle >= need;
    const bool drop = !obstacle && t.drop >= need;
    if (obstacle || drop) {
      Cell& cell = cells_[k];
      const float high = obstacle ? t.max_h : t.min_h;
      const float low = obstacle ? t.low_h : t.min_h;
      const bool fresh = cell.log_odds <= 0 || cell.drop != drop;
      // 高度段: 新看到的范围立即扩进来, 缩回去要慢
      cell.height = fresh || std::abs(high) > std::abs(cell.height) ? high : 0.8f * cell.height + 0.2f * high;
      cell.height_low = fresh || low < cell.height_low ? low : 0.8f * cell.height_low + 0.2f * low;
      cell.drop = drop;
      cell.log_odds = static_cast<float>(std::min<double>(cell.log_odds + config_.log_hit, config_.log_max));
      cell.last_hit = input.stamp;
      ++stats.cells_hit;
    } else if (t.ground >= need && t.obstacle == 0 && t.drop == 0) {
      CellPoint p;
      center(k, p.x, p.y);
      free_cells_.push_back(p);
    }
  }

  const Eigen::Isometry3d camera_from_base = input.base_from_camera.inverse();
  for (auto it = cells_.begin(); it != cells_.end();) {
    Cell& cell = it->second;
    double x = 0, y = 0;
    center(it->first, x, y);
    const double distance = std::hypot(x - robot.x(), y - robot.y());
    const auto seen = tallies.find(it->first);
    // 这一帧在这格里看到了任何高出/低于地面的像素 (哪怕不够数) 都不减分
    const bool touched = seen != tallies.end() && (seen->second.obstacle > 0 || seen->second.drop > 0);
    if (!input.mark_only && !touched) {
      if (std::abs(input.yaw_rate) * distance * config_.timing_sigma > config_.resolution) {
        stats.clearing_skipped = true;
      } else {
        bool miss = false;
        if (cell.drop) {
          miss = seen != tallies.end() && seen->second.ground >= min_support(cam, seen->second.range);
        } else {
          miss = seen_through(cell, x, y, input, ground, camera_from_base, robot.z());
        }
        if (miss) {
          cell.log_odds = static_cast<float>(cell.log_odds + config_.log_miss);
          ++stats.cells_cleared;
        }
      }
    }
    if (discard(cell, distance)) {
      it = cells_.erase(it);
    } else {
      ++it;
    }
  }
  return stats;
}

void Detector::move_memory(const Pose2& motion) {
  std::unordered_map<std::uint64_t, Cell> moved;
  moved.reserve(cells_.size());
  for (const auto& [k, cell] : cells_) {
    double x = 0, y = 0;
    center(k, x, y);
    const Eigen::Vector2d p = motion * Eigen::Vector2d(x, y);
    Cell& to = moved[key(p.x(), p.y())];
    if (cell.log_odds > to.log_odds) to = cell;  // 两格挤到一格时留证据多的
  }
  cells_ = std::move(moved);
}

std::vector<CellPoint> Detector::occupied() const {
  std::vector<CellPoint> out;
  out.reserve(cells_.size());
  for (const auto& [k, cell] : cells_) {
    if (cell.log_odds < config_.occupied_threshold) continue;
    CellPoint p;
    center(k, p.x, p.y);
    p.height = cell.height;
    p.drop = cell.drop;
    out.push_back(p);
  }
  return out;
}

bool Detector::occupied_at(double x, double y) const {
  const auto it = cells_.find(key(x, y));
  return it != cells_.end() && it->second.log_odds >= config_.occupied_threshold;
}

}  // namespace rdk::perception
