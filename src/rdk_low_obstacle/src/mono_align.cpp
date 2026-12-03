#include "rdk_low_obstacle/mono_align.hpp"

#include <algorithm>
#include <cmath>
#include <random>

#include <Eigen/Dense>

namespace rdk_low_obstacle {
namespace {

double to_metric(double r, double scale, double shift, MonoModel model) {
  const double y = scale * r + shift;
  if (model == MonoModel::kDepth) return y;
  return y > 1e-6 ? 1.0 / y : 0.0;
}

double median(std::vector<double>& v) {
  if (v.empty()) return 0;
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

}  // namespace

MonoAlignResult fit_mono(const std::vector<float>& relative, const std::vector<float>& metric, int width, int height,
                         const MonoAlignOptions& options) {
  MonoAlignResult result;
  const std::size_t size = static_cast<std::size_t>(width) * height;
  if (relative.size() != size || metric.size() != size) return result;

  std::vector<std::pair<double, double>> pairs;  // (r, Z)
  const int stride = std::max(1, options.stride);
  for (int v = 0; v < height; v += stride) {
    for (int u = 0; u < width; u += stride) {
      const std::size_t i = static_cast<std::size_t>(v) * width + u;
      if (metric[i] > 0 && std::isfinite(relative[i])) pairs.emplace_back(relative[i], metric[i]);
    }
  }
  result.pairs = static_cast<int>(pairs.size());
  if (result.pairs < options.min_pairs) return result;

  auto relative_error = [&](const std::pair<double, double>& p, double s, double t) {
    const double z = to_metric(p.first, s, t, options.model);
    return z > 0 ? std::abs(z - p.second) / p.second : 1e3;
  };

  // 先用两点 RANSAC 找起点 (结构光边缘的错值、镜面反光会成片地错), 再只在内点上按相对误差加权最小二乘
  std::mt19937 rng(20261203);  // 固定种子: 同样的输入给同样的结果
  std::uniform_int_distribution<std::size_t> pick(0, pairs.size() - 1);
  const std::size_t step = std::max<std::size_t>(1, pairs.size() / 1000);
  double scale = 0, shift = 0;
  int best = -1;
  for (int it = 0; it < options.ransac_iterations; ++it) {
    const auto& a = pairs[pick(rng)];
    const auto& b = pairs[pick(rng)];
    if (std::abs(a.first - b.first) < 1e-6) continue;
    const double ya = options.model == MonoModel::kDepth ? a.second : 1.0 / a.second;
    const double yb = options.model == MonoModel::kDepth ? b.second : 1.0 / b.second;
    const double s = (ya - yb) / (a.first - b.first);
    const double t = ya - s * a.first;
    if (!(s > 0)) continue;
    int count = 0;
    for (std::size_t i = 0; i < pairs.size(); i += step) count += relative_error(pairs[i], s, t) <= options.inlier_relative;
    if (count > best) {
      best = count;
      scale = s;
      shift = t;
    }
  }
  if (best < 0) return result;

  for (int it = 0; it < options.iterations; ++it) {
    Eigen::Matrix2d ata = Eigen::Matrix2d::Zero();
    Eigen::Vector2d atb = Eigen::Vector2d::Zero();
    for (const auto& p : pairs) {
      const double e = relative_error(p, scale, shift);
      if (e >= options.inlier_relative) continue;
      const double u = e / options.inlier_relative;
      const double w = (1 - u * u) * (1 - u * u);  // Tukey
      const double y = options.model == MonoModel::kDepth ? p.second : 1.0 / p.second;
      // 方程除以 y: 让两种模型的残差都是相对误差
      const Eigen::Vector2d row(p.first / y, 1.0 / y);
      ata += w * row * row.transpose();
      atb += w * row;
    }
    const Eigen::Vector2d x = ata.ldlt().solve(atb);
    if (!x.allFinite()) return result;
    scale = x.x();
    shift = x.y();
  }

  std::vector<double> errors;
  errors.reserve(pairs.size());
  int inliers = 0;
  for (const auto& p : pairs) {
    const double e = relative_error(p, scale, shift);
    inliers += e <= options.inlier_relative;
    errors.push_back(e);
  }
  result.scale = scale;
  result.shift = shift;
  result.inlier_ratio = static_cast<double>(inliers) / pairs.size();
  result.median_relative_error = median(errors);
  // 尺度为负说明相对深度的含义反了 (model 选错) 或这一帧对不上
  result.ok = scale > 0 && result.inlier_ratio >= options.min_inlier_ratio;
  return result;
}

std::vector<float> fill_invalid(const std::vector<float>& relative, const std::vector<float>& metric,
                                const MonoAlignResult& fit, const MonoAlignOptions& options) {
  std::vector<float> out(metric.size(), 0.f);
  if (!fit.ok || relative.size() != metric.size()) return out;
  for (std::size_t i = 0; i < metric.size(); ++i) {
    if (metric[i] > 0 || !std::isfinite(relative[i])) continue;
    const double z = to_metric(relative[i], fit.scale, fit.shift, options.model);
    if (z >= options.min_fill && z <= options.max_fill) out[i] = static_cast<float>(z);
  }
  return out;
}

}  // namespace rdk_low_obstacle
