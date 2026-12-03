#pragma once

// 二维栅格: 建图、代价地图、规划共用。

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rdk {

template <typename T>
struct Grid {
  double resolution = 0.05;
  double origin_x = 0, origin_y = 0;  ///< 第 (0,0) 格的左下角
  int width = 0, height = 0;
  std::vector<T> data;

  Grid() = default;
  Grid(double res, double ox, double oy, int w, int h, T fill = T{})
      : resolution(res), origin_x(ox), origin_y(oy), width(w), height(h),
        data(static_cast<std::size_t>(w) * h, fill) {}

  bool empty() const { return data.empty(); }
  bool inside(int i, int j) const { return i >= 0 && j >= 0 && i < width && j < height; }
  int col(double x) const { return static_cast<int>(std::floor((x - origin_x) / resolution)); }
  int row(double y) const { return static_cast<int>(std::floor((y - origin_y) / resolution)); }
  double center_x(int i) const { return origin_x + (i + 0.5) * resolution; }
  double center_y(int j) const { return origin_y + (j + 0.5) * resolution; }
  T& at(int i, int j) { return data[static_cast<std::size_t>(j) * width + i]; }
  const T& at(int i, int j) const { return data[static_cast<std::size_t>(j) * width + i]; }

  /// 扩大到能放下 (x0,y0)-(x1,y1), 原有内容保留。按整格扩, 并多留 margin。
  void cover(double x0, double y0, double x1, double y1, T fill, double margin = 2.0) {
    if (!empty() && x0 >= origin_x && y0 >= origin_y && x1 < origin_x + width * resolution &&
        y1 < origin_y + height * resolution) {
      return;
    }
    double nx0 = x0 - margin, ny0 = y0 - margin, nx1 = x1 + margin, ny1 = y1 + margin;
    if (!empty()) {
      nx0 = std::min(nx0, origin_x);
      ny0 = std::min(ny0, origin_y);
      nx1 = std::max(nx1, origin_x + width * resolution);
      ny1 = std::max(ny1, origin_y + height * resolution);
    }
    // 对齐到旧栅格的格线上
    const double base_x = empty() ? 0.0 : origin_x, base_y = empty() ? 0.0 : origin_y;
    nx0 = base_x + std::floor((nx0 - base_x) / resolution) * resolution;
    ny0 = base_y + std::floor((ny0 - base_y) / resolution) * resolution;
    const int w = static_cast<int>(std::ceil((nx1 - nx0) / resolution)) + 1;
    const int h = static_cast<int>(std::ceil((ny1 - ny0) / resolution)) + 1;
    Grid<T> bigger(resolution, nx0, ny0, w, h, fill);
    if (!empty()) {
      const int di = static_cast<int>(std::lround((origin_x - nx0) / resolution));
      const int dj = static_cast<int>(std::lround((origin_y - ny0) / resolution));
      for (int j = 0; j < height; ++j) {
        std::copy(data.begin() + static_cast<std::ptrdiff_t>(j) * width,
                  data.begin() + static_cast<std::ptrdiff_t>(j + 1) * width,
                  bigger.data.begin() + static_cast<std::ptrdiff_t>(j + dj) * w + di);
      }
    }
    *this = std::move(bigger);
  }
};

/// 沿格子走直线 (Bresenham), 对每一格调用 f(i, j); 不含终点
template <typename F>
void walk_line(int i0, int j0, int i1, int j1, F&& f) {
  const int di = std::abs(i1 - i0), dj = -std::abs(j1 - j0);
  const int si = i0 < i1 ? 1 : -1, sj = j0 < j1 ? 1 : -1;
  int err = di + dj;
  while (i0 != i1 || j0 != j1) {
    f(i0, j0);
    const int e2 = 2 * err;
    if (e2 >= dj) {
      err += dj;
      i0 += si;
    }
    if (e2 <= di) {
      err += di;
      j0 += sj;
    }
  }
}

/// 到最近 "种子格" 的欧氏距离 (米), 精确两遍算法 (Felzenszwalb)。seed(i,j) 返回是否种子
template <typename Seed>
Grid<float> distance_field(double resolution, double ox, double oy, int w, int h, Seed&& seed) {
  constexpr double kInf = 1e12;
  Grid<float> out(resolution, ox, oy, w, h, 0.f);
  std::vector<double> sq(static_cast<std::size_t>(w) * h, kInf);  // 到种子的格距平方
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) {
      if (seed(i, j)) sq[static_cast<std::size_t>(j) * w + i] = 0;
    }
  }
  const int n = std::max(w, h);
  std::vector<double> f(n), d(n), z(n + 1);
  std::vector<int> v(n);
  auto transform = [&](int len) {
    int k = 0;
    v[0] = 0;
    z[0] = -kInf * 2;
    z[1] = kInf * 2;
    auto meet = [&](int q, int p) {
      return ((f[q] + static_cast<double>(q) * q) - (f[p] + static_cast<double>(p) * p)) / (2.0 * (q - p));
    };
    for (int q = 1; q < len; ++q) {
      double s = meet(q, v[k]);
      while (k > 0 && s <= z[k]) s = meet(q, v[--k]);
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = kInf * 2;
    }
    k = 0;
    for (int q = 0; q < len; ++q) {
      while (z[k + 1] < q) ++k;
      const double dq = q - v[k];
      d[q] = dq * dq + f[v[k]];
    }
  };
  for (int i = 0; i < w; ++i) {
    for (int j = 0; j < h; ++j) f[j] = sq[static_cast<std::size_t>(j) * w + i];
    transform(h);
    for (int j = 0; j < h; ++j) sq[static_cast<std::size_t>(j) * w + i] = d[j];
  }
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) f[i] = sq[static_cast<std::size_t>(j) * w + i];
    transform(w);
    for (int i = 0; i < w; ++i) {
      out.at(i, j) = d[i] >= kInf / 2 ? 1e6f : static_cast<float>(std::sqrt(d[i]) * resolution);
    }
  }
  return out;
}

}  // namespace rdk
