#include "rdk/scan/matcher.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Dense>

namespace rdk::scan {

LikelihoodField LikelihoodField::from_points(const std::vector<Eigen::Vector2d>& points, double resolution,
                                             double sigma) {
  if (points.empty()) return {};
  double x0 = points[0].x(), y0 = points[0].y(), x1 = x0, y1 = y0;
  for (const auto& p : points) {
    x0 = std::min(x0, p.x());
    y0 = std::min(y0, p.y());
    x1 = std::max(x1, p.x());
    y1 = std::max(y1, p.y());
  }
  const double margin = 1.5;
  const Grid<float> shape(resolution, x0 - margin, y0 - margin, static_cast<int>((x1 - x0 + 2 * margin) / resolution) + 1,
                          static_cast<int>((y1 - y0 + 2 * margin) / resolution) + 1, 0.f);
  // 距离按点的真实坐标量 (不是量到它所在格子的中心), 否则场本身就带半格的偏差
  const int reach = static_cast<int>(std::ceil(3 * sigma / resolution));
  std::vector<float> best(shape.data.size(), 1e9f);  // 距离平方
  for (const auto& p : points) {
    const int ci = shape.col(p.x()), cj = shape.row(p.y());
    for (int j = std::max(0, cj - reach); j <= std::min(shape.height - 1, cj + reach); ++j) {
      const float dy = static_cast<float>(shape.center_y(j) - p.y());
      float* row = best.data() + static_cast<std::size_t>(j) * shape.width;
      for (int i = std::max(0, ci - reach); i <= std::min(shape.width - 1, ci + reach); ++i) {
        const float dx = static_cast<float>(shape.center_x(i) - p.x());
        row[i] = std::min(row[i], dx * dx + dy * dy);
      }
    }
  }
  LikelihoodField f;
  f.sigma_ = sigma;
  f.value_ = shape;
  const float k = static_cast<float>(-0.5 / (sigma * sigma));
  for (std::size_t n = 0; n < best.size(); ++n) f.value_.data[n] = best[n] < 1e8f ? std::exp(k * best[n]) : 0.f;
  return f;
}

double LikelihoodField::value(double x, double y, Eigen::Vector2d* gradient) const {
  const double u = (x - value_.origin_x) / value_.resolution - 0.5;
  const double v = (y - value_.origin_y) / value_.resolution - 0.5;
  const int i = static_cast<int>(std::floor(u)), j = static_cast<int>(std::floor(v));
  if (i < 0 || j < 0 || i + 1 >= value_.width || j + 1 >= value_.height) {
    if (gradient) gradient->setZero();
    return 0;
  }
  const double a = u - i, b = v - j;
  const double f00 = value_.at(i, j), f10 = value_.at(i + 1, j), f01 = value_.at(i, j + 1), f11 = value_.at(i + 1, j + 1);
  if (gradient) {
    gradient->x() = ((1 - b) * (f10 - f00) + b * (f11 - f01)) / value_.resolution;
    gradient->y() = ((1 - a) * (f01 - f00) + a * (f11 - f10)) / value_.resolution;
  }
  return (1 - a) * (1 - b) * f00 + a * (1 - b) * f10 + (1 - a) * b * f01 + a * b * f11;
}

namespace {

double mean_value(const LikelihoodField& field, const std::vector<Eigen::Vector2d>& points, const Pose2& pose) {
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  double sum = 0;
  for (const auto& p : points) sum += field.value(pose.x + c * p.x() - s * p.y(), pose.y + s * p.x() + c * p.y());
  return sum / static_cast<double>(points.size());
}

}  // namespace

MatchResult match_scan(const LikelihoodField& field, const std::vector<Eigen::Vector2f>& input, const Pose2& guess,
                       const MatchOptions& o) {
  MatchResult result;
  result.pose = guess;
  if (field.empty() || input.size() < 20) return result;
  std::vector<Eigen::Vector2d> points;
  const std::size_t step = std::max<std::size_t>(1, input.size() / std::max(1, o.max_points));
  for (std::size_t i = 0; i < input.size(); i += step) points.push_back(input[i].cast<double>());

  // 穷举: 两级, 第二级在第一级最优附近缩小一半以上
  auto prior_cost = [&](const Pose2& p) {
    const double dx = (p.x - guess.x) / o.prior_sigma.x(), dy = (p.y - guess.y) / o.prior_sigma.y();
    const double dt = wrap_angle(p.theta - guess.theta) / o.prior_sigma.z();
    return 0.005 * (dx * dx + dy * dy + dt * dt);
  };
  Pose2 best = guess;
  double best_value = -std::numeric_limits<double>::infinity();
  double half_xy = o.window_xy, half_t = o.window_theta;
  double step_xy = std::max(field.sigma(), 0.05), step_t = 0.035;
  // 大窗口 (找闭环、重定位) 时第一级只用三分之一的点
  std::vector<Eigen::Vector2d> sparse;
  for (std::size_t i = 0; i < points.size(); i += 3) sparse.push_back(points[i]);
  const bool wide = o.window_xy > 0.5 && sparse.size() >= 40;
  for (int level = 0; level < 2; ++level) {
    const Pose2 center = best;
    const std::vector<Eigen::Vector2d>& used = (level == 0 && wide) ? sparse : points;
    if (level == 1) best_value = -std::numeric_limits<double>::infinity();  // 两级点数可能不同, 分数不能直接比
    const int nx = static_cast<int>(std::ceil(half_xy / step_xy)), nt = static_cast<int>(std::ceil(half_t / step_t));
    for (int it = -nt; it <= nt; ++it) {
      for (int iy = -nx; iy <= nx; ++iy) {
        for (int ix = -nx; ix <= nx; ++ix) {
          const Pose2 p{center.x + ix * step_xy, center.y + iy * step_xy, wrap_angle(center.theta + it * step_t)};
          const double v = mean_value(field, used, p) - prior_cost(p);
          if (v > best_value) {
            best_value = v;
            best = p;
          }
        }
      }
    }
    half_xy = step_xy;
    half_t = step_t;
    step_xy /= 3;
    step_t /= 3;
  }

  // 高斯牛顿细化: 残差 1 - f, 加里程计先验
  Pose2 pose = best;
  Eigen::Matrix3d data_information = Eigen::Matrix3d::Zero();
  constexpr double kResidualSigma = 0.35;
  for (int it = 0; it < 8; ++it) {
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
      Eigen::Vector2d g;
      const double f = field.value(pose.x + c * p.x() - s * p.y(), pose.y + s * p.x() + c * p.y(), &g);
      if (f <= 0.02) continue;  // 离任何东西都很远: 动态物体或新区域, 不参与
      const Eigen::Vector3d j(g.x(), g.y(), g.x() * (-s * p.x() - c * p.y()) + g.y() * (c * p.x() - s * p.y()));
      h += j * j.transpose();
      b += j * (1 - f);
    }
    h /= kResidualSigma * kResidualSigma;
    b /= kResidualSigma * kResidualSigma;
    data_information = h;
    const Eigen::Vector3d inv(1 / o.prior_sigma.x(), 1 / o.prior_sigma.y(), 1 / o.prior_sigma.z());
    const Eigen::Matrix3d prior = inv.cwiseProduct(inv).asDiagonal();
    const Eigen::Vector3d offset(guess.x - pose.x, guess.y - pose.y, wrap_angle(guess.theta - pose.theta));
    const Eigen::Vector3d delta = (h + prior + 1e-6 * Eigen::Matrix3d::Identity()).ldlt().solve(b + prior * offset);
    if (!delta.allFinite() || delta.head<2>().norm() > 0.2 || std::abs(delta.z()) > 0.2) break;
    pose = {pose.x + delta.x(), pose.y + delta.y(), wrap_angle(pose.theta + delta.z())};
    if (delta.norm() < 1e-4) break;
  }
  if (mean_value(field, points, pose) + 0.01 < mean_value(field, points, best)) pose = best;

  result.pose = pose;
  result.score = mean_value(field, points, pose);
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  const double threshold = std::exp(-2.0);  // d = 2 sigma
  int inliers = 0;
  for (const auto& p : points) {
    inliers += field.value(pose.x + c * p.x() - s * p.y(), pose.y + s * p.x() + c * p.y()) >= threshold;
  }
  result.inlier = static_cast<double>(inliers) / points.size();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(data_information.topLeftCorner<2, 2>());
  const double high = eig.eigenvalues()(1);
  result.degeneracy = high > 0 ? std::max(0.0, eig.eigenvalues()(0)) / high : 0;
  return result;
}

}  // namespace rdk::scan
