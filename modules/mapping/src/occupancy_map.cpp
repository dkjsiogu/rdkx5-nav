#include "rdk/mapping/occupancy_map.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace rdk::mapping {
namespace {

constexpr float kHit = 0.85f;
constexpr float kMiss = -0.4f;
constexpr float kLimit = 4.0f;

void bump(float& cell, float delta) {
  cell = std::clamp((std::isnan(cell) ? 0.f : cell) + delta, -kLimit, kLimit);
}

}  // namespace

void OccupancyMap::integrate(const Pose2& pose, const ScanPoints& scan) {
  if (scan.hits.empty() && scan.free_ends.empty()) return;
  const Eigen::Vector2d origin = pose * scan.origin.cast<double>();
  std::vector<Eigen::Vector2d> hits, ends;
  double x0 = origin.x(), y0 = origin.y(), x1 = x0, y1 = y0;
  auto add = [&](const Eigen::Vector2f& p, std::vector<Eigen::Vector2d>& list) {
    const Eigen::Vector2d q = pose * p.cast<double>();
    list.push_back(q);
    x0 = std::min(x0, q.x());
    y0 = std::min(y0, q.y());
    x1 = std::max(x1, q.x());
    y1 = std::max(y1, q.y());
  };
  for (const auto& p : scan.hits) add(p, hits);
  for (const auto& p : scan.free_ends) add(p, ends);
  grid_.cover(x0, y0, x1, y1, std::numeric_limits<float>::quiet_NaN());

  const int oi = grid_.col(origin.x()), oj = grid_.row(origin.y());
  // 同一帧里先把终点格记下来, 免得相邻射线把刚打到的格子又擦掉
  hit_mask_.resize(grid_.data.size(), 0);
  hit_cells_.reserve(hits.size());
  for (const auto& q : hits) {
    const int i = grid_.col(q.x()), j = grid_.row(q.y());
    if (!grid_.inside(i, j)) continue;
    const std::size_t k = static_cast<std::size_t>(j) * grid_.width + i;
    if (hit_mask_[k]) continue;
    hit_cells_.push_back(k);
    hit_mask_[k] = 1;
  }
  auto trace = [&](const Eigen::Vector2d& q) {
    walk_line(oi, oj, grid_.col(q.x()), grid_.row(q.y()), [&](int i, int j) {
      if (grid_.inside(i, j) && !hit_mask_[static_cast<std::size_t>(j) * grid_.width + i]) bump(grid_.at(i, j), kMiss);
    });
  };
  for (const auto& q : hits) trace(q);
  for (const auto& q : ends) trace(q);
  for (const std::size_t k : hit_cells_) {
    bump(grid_.data[k], kHit);
    hit_mask_[k] = 0;
  }
  hit_cells_.clear();
}

bool OccupancyMap::save(const std::string& prefix) const {
  if (grid_.empty()) return false;
  std::FILE* f = std::fopen((prefix + ".pgm").c_str(), "wb");
  if (!f) return false;
  std::fprintf(f, "P5\n%d %d\n255\n", grid_.width, grid_.height);
  std::vector<unsigned char> row(grid_.width);
  for (int j = grid_.height - 1; j >= 0; --j) {  // pgm 第一行是地图最上面
    for (int i = 0; i < grid_.width; ++i) {
      const float v = grid_.at(i, j);
      row[i] = occupied(v) ? 0 : free(v) ? 254 : 205;
    }
    std::fwrite(row.data(), 1, row.size(), f);
  }
  const bool ok = std::fclose(f) == 0;
  const auto slash = prefix.find_last_of('/');
  const std::string name = slash == std::string::npos ? prefix : prefix.substr(slash + 1);
  std::ofstream yaml(prefix + ".yaml");
  yaml << "image: " << name << ".pgm\nmode: trinary\nresolution: " << grid_.resolution << "\norigin: ["
       << grid_.origin_x << ", " << grid_.origin_y << ", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
  return ok && yaml.good();
}

OccupancyMap OccupancyMap::load(const std::string& yaml_path) {
  std::ifstream yaml(yaml_path);
  if (!yaml) throw std::runtime_error("打不开地图: " + yaml_path);
  std::string line, image;
  double resolution = 0, ox = 0, oy = 0;
  while (std::getline(yaml, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    const std::string key = line.substr(0, colon);
    std::string value = line.substr(colon + 1);
    value.erase(0, value.find_first_not_of(" \t"));
    if (key == "image") image = value;
    if (key == "resolution") resolution = std::stod(value);
    if (key == "origin") {
      std::replace(value.begin(), value.end(), '[', ' ');
      std::replace(value.begin(), value.end(), ',', ' ');
      std::istringstream in(value);
      in >> ox >> oy;
    }
  }
  if (image.empty() || resolution <= 0) throw std::runtime_error("地图描述缺 image / resolution: " + yaml_path);
  const auto slash = yaml_path.find_last_of('/');
  if (image.front() != '/' && slash != std::string::npos) image = yaml_path.substr(0, slash + 1) + image;

  std::ifstream pgm(image, std::ios::binary);
  if (!pgm) throw std::runtime_error("打不开地图图片: " + image);
  auto token = [&pgm]() {
    std::string t;
    while (pgm >> t) {
      if (t[0] != '#') return t;
      std::string rest;
      std::getline(pgm, rest);
    }
    return std::string();
  };
  if (token() != "P5") throw std::runtime_error("只支持二进制 PGM (P5): " + image);
  const int w = std::stoi(token()), h = std::stoi(token()), max = std::stoi(token());
  if (w <= 0 || h <= 0 || max != 255 || static_cast<long>(w) * h > 100000000L) {
    throw std::runtime_error("PGM 尺寸或灰度级不对: " + image);
  }
  pgm.get();
  std::vector<unsigned char> pixels(static_cast<std::size_t>(w) * h);
  pgm.read(reinterpret_cast<char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
  if (!pgm) throw std::runtime_error("PGM 数据不完整: " + image);

  OccupancyMap map(resolution);
  map.grid_ = Grid<float>(resolution, ox, oy, w, h, std::numeric_limits<float>::quiet_NaN());
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) {
      const double p = (255 - pixels[static_cast<std::size_t>(h - 1 - j) * w + i]) / 255.0;
      if (p > 0.65) map.grid_.at(i, j) = 2.0f;
      else if (p < 0.196) map.grid_.at(i, j) = -2.0f;
    }
  }
  return map;
}

}  // namespace rdk::mapping
