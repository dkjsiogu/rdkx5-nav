#include "rdk/perception/detector.hpp"

#include <algorithm>
#include <cmath>

namespace rdk::perception {
namespace {

struct Sample {
  Eigen::Vector3f p;    ///< base 系
  Eigen::Vector3f dir;  ///< base 系里单位深度对应的位移 (R * K^-1 [u v 1])
  float z;              ///< 沿光轴的深度
  int pu = 0, pv = 0;   ///< 预览图格子坐标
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

FrameStats Detector::process(const FrameInput& input) {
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
  const int pw = (cam.width - step / 2 + step - 1) / step;
  const int ph = (cam.height - step / 2 + step - 1) / step;
  const bool make_preview = !input.mark_only && pw > 0 && ph > 0;
  std::vector<float> preview_height;
  if (make_preview) {
    preview_.width = pw;
    preview_.height = ph;
    preview_.min_range = static_cast<float>(config_.min_range);
    preview_.max_range = static_cast<float>(config_.max_range);
    preview_.pixels.assign(static_cast<std::size_t>(pw) * ph, 0);
    preview_.boxes.clear();
    preview_height.assign(static_cast<std::size_t>(pw) * ph, 0.f);
  }

  std::vector<Sample> samples;
  samples.reserve(static_cast<std::size_t>(pw) * ph);
  for (int v = step / 2, pv = 0; v < cam.height; v += step, ++pv) {
    for (int u = step / 2, pu = 0; u < cam.width; u += step, ++pu) {
      ++stats.sampled_pixels;
      const float z = frame.at(u, v);
      if (make_preview && z > 0 && std::isfinite(z)) {
        const auto mm = static_cast<std::uint16_t>(std::clamp<int>(static_cast<int>(std::lround(z * 1000.f)), 1, 16383));
        preview_.pixels[static_cast<std::size_t>(pv) * pw + pu] = mm;
      }
      if (!(z >= config_.min_range && z <= config_.max_range)) continue;
      const Eigen::Vector3f ray(static_cast<float>((u - cam.cx) / cam.fx), static_cast<float>((v - cam.cy) / cam.fy),
                                1.f);
      Sample s;
      s.dir = rotation * ray;
      s.p = origin_f + s.dir * z;
      s.z = z;
      s.pu = pu;
      s.pv = pv;
      if (std::hypot(s.p.x(), s.p.y()) < config_.self_radius && s.p.z() < config_.robot_height) continue;
      samples.push_back(s);
    }
  }
  stats.valid_pixels = static_cast<int>(samples.size());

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
      if (make_preview) {
        const std::size_t idx = static_cast<std::size_t>(s.pv) * pw + s.pu;
        preview_.pixels[idx] = static_cast<std::uint16_t>((preview_.pixels[idx] & 0x3FFFu) | (2u << 14));
        preview_height[idx] = hf;
      }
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
      if (make_preview) {
        const std::size_t idx = static_cast<std::size_t>(s.pv) * pw + s.pu;
        preview_.pixels[idx] = static_cast<std::uint16_t>((preview_.pixels[idx] & 0x3FFFu) | (3u << 14));
        preview_height[idx] = static_cast<float>(h);
      }
    } else if (std::abs(h) <= std::max(config_.passable_height, band) && band <= 2 * config_.min_target_height) {
      ++tally_at(s.p.cast<double>(), s.z).ground;
      ++stats.ground_pixels;
      if (make_preview) {
        const std::size_t idx = static_cast<std::size_t>(s.pv) * pw + s.pu;
        preview_.pixels[idx] = static_cast<std::uint16_t>((preview_.pixels[idx] & 0x3FFFu) | (1u << 14));
      }
    }
  }

  // 把深度图里标红的障碍连通聚类成框, 给监控页显示距离和高度
  if (make_preview) {
    std::vector<std::uint8_t> visited(static_cast<std::size_t>(pw) * ph, 0);
    std::vector<int> queue;
    std::vector<float> dists, heights;
    for (int pv = 0; pv < ph; ++pv) {
      for (int pu = 0; pu < pw; ++pu) {
        const std::size_t start = static_cast<std::size_t>(pv) * pw + pu;
        const std::uint8_t lbl = static_cast<std::uint8_t>(preview_.pixels[start] >> 14);
        if ((lbl != 2 && lbl != 3) || visited[start]) continue;
        queue.clear();
        dists.clear();
        heights.clear();
        visited[start] = 1;
        queue.push_back(static_cast<int>(start));
        int u0 = pu, u1 = pu, v0 = pv, v1 = pv;
        for (std::size_t head = 0; head < queue.size(); ++head) {
          const int cur = queue[head];
          const int cv = cur / pw, cu = cur % pw;
          const std::uint16_t raw = preview_.pixels[cur];
          const float d_m = (raw & 0x3FFFu) * 0.001f;
          u0 = std::min(u0, cu);
          u1 = std::max(u1, cu);
          v0 = std::min(v0, cv);
          v1 = std::max(v1, cv);
          if (d_m > 0) dists.push_back(d_m);
          heights.push_back(preview_height[cur]);
          const int dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
          for (const auto& dir : dirs) {
            const int nu = cu + dir[0], nv = cv + dir[1];
            if (nu < 0 || nv < 0 || nu >= pw || nv >= ph) continue;
            const std::size_t ni = static_cast<std::size_t>(nv) * pw + nu;
            if (visited[ni] || (preview_.pixels[ni] >> 14) != lbl) continue;
            const float nd_m = (preview_.pixels[ni] & 0x3FFFu) * 0.001f;
            if (std::abs(nd_m - d_m) > 0.25f) continue;  // 深度跳变 > 25 cm 不合并成同一个框
            visited[ni] = 1;
            queue.push_back(static_cast<int>(ni));
          }
        }
        if (dists.size() < 12) continue;
        const std::size_t p10 = dists.size() / 10;
        std::nth_element(dists.begin(), dists.begin() + p10, dists.end());
        const std::size_t p90 = heights.size() * 9 / 10;
        std::nth_element(heights.begin(), heights.begin() + p90, heights.end());
        preview_.boxes.push_back({u0, v0, u1, v1, dists[p10], heights[p90], lbl == 3});
      }
    }
    std::sort(preview_.boxes.begin(), preview_.boxes.end(),
              [](const DepthPreview::Box& a, const DepthPreview::Box& b) { return a.dist < b.dist; });
    if (preview_.boxes.size() > 6) preview_.boxes.resize(6);
  }

  const Eigen::Vector3d robot = input.world_from_base.translation();
  last_stamp_ = input.stamp;
  last_robot_ = robot.head<2>();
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
    const double ttl = distance <= config_.keep_radius ? config_.keep_forget_after : config_.forget_after;
    const bool stale = ttl > 0 && input.stamp - cell.last_hit > ttl;
    if (cell.log_odds <= 0 || distance > config_.window_radius || stale) {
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
    const double distance = std::hypot(p.x - last_robot_.x(), p.y - last_robot_.y());
    const double ttl = distance <= config_.keep_radius ? config_.keep_forget_after : config_.forget_after;
    if (ttl > 0 && last_stamp_ > cell.last_hit) {
      const double age = last_stamp_ - cell.last_hit;
      const double fade_start = 0.25 * ttl;
      p.freshness = age <= fade_start
                        ? 1.f
                        : static_cast<float>(std::clamp(1.0 - (age - fade_start) / (ttl - fade_start), 0.15, 1.0));
    }
    out.push_back(p);
  }
  return out;
}

bool Detector::occupied_at(double x, double y) const {
  const auto it = cells_.find(key(x, y));
  return it != cells_.end() && it->second.log_odds >= config_.occupied_threshold;
}

}  // namespace rdk::perception
