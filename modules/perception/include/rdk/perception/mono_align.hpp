#pragma once

// 单目相对深度 -> 米: 用结构光量到的像素拟合尺度和平移, 只填结构光测不到的地方
// (黑色/反光表面、0.6 m 以内的盲区)。和 jetson-vision 里 "双目深度为主, 单目补它看不到的证据" 是同一个分工。
//
// 填出来的深度只用来 "加" 障碍物, 不用来清除 (Detector 的 mark_only)。

#include <vector>

#include "rdk/perception/detector_config.hpp"

namespace rdk::perception {

enum class MonoModel {
  kInverseDepth,  ///< 网络输出近似逆深度 (视差): 1/Z = s * r + t
  kDepth,         ///< 网络输出近似深度:           Z = s * r + t
};

struct MonoAlignOptions {
  MonoModel model = MonoModel::kInverseDepth;
  double inlier_relative = 0.08;  ///< 深度相对误差在这以内算内点
  double min_inlier_ratio = 0.6;  ///< 内点比例低于它整帧不用
  int min_pairs = 500;            ///< 能配对的像素太少整帧不用
  int ransac_iterations = 100;
  int iterations = 8;
  double min_fill = 0.25;         ///< m
  double max_fill = 2.5;          ///< m
  int stride = 4;                 ///< 拟合时每隔几个像素取一个
};

struct MonoAlignResult {
  bool ok = false;
  double scale = 0, shift = 0;
  int pairs = 0;
  double inlier_ratio = 0;
  double median_relative_error = 0;
};

/// relative: 网络输出, 和 metric 同样大小 (已对齐到同一相机)。metric: 米, <= 0 = 测不到。
MonoAlignResult fit_mono(const std::vector<float>& relative, const std::vector<float>& metric, int width, int height,
                         const MonoAlignOptions& options);

/// 只在 metric 无效的像素上输出换算出来的米; 其它像素为 0。fit.ok 为假时全 0。
std::vector<float> fill_invalid(const std::vector<float>& relative, const std::vector<float>& metric,
                                const MonoAlignResult& fit, const MonoAlignOptions& options);

}  // namespace rdk::perception
