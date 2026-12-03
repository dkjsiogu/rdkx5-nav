#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "rdk_low_obstacle/mono_align.hpp"

using rdk_low_obstacle::fill_invalid;
using rdk_low_obstacle::fit_mono;
using rdk_low_obstacle::MonoAlignOptions;

namespace {
constexpr int kW = 160, kH = 120;

void make(std::vector<float>& relative, std::vector<float>& metric, double outlier_ratio) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> uni(0, 1);
  relative.resize(kW * kH);
  metric.resize(kW * kH);
  for (int v = 0; v < kH; ++v) {
    for (int u = 0; u < kW; ++u) {
      const double z = 0.4 + 2.0 * (kH - v) / kH + 0.3 * u / kW;
      const int i = v * kW + u;
      relative[i] = static_cast<float>(3.0 / z - 0.2);  // 逆深度, 带未知尺度和平移
      metric[i] = static_cast<float>(z);
      if (z < 0.6) metric[i] = 0;  // 结构光盲区
      if (metric[i] > 0 && uni(rng) < outlier_ratio) metric[i] = static_cast<float>(0.6 + 3 * uni(rng));
    }
  }
}
}  // namespace

TEST(MonoAlign, RecoversScaleAndFillsBlindZone) {
  std::vector<float> r, m;
  make(r, m, 0.15);
  MonoAlignOptions o;
  const auto fit = fit_mono(r, m, kW, kH, o);
  ASSERT_TRUE(fit.ok);
  EXPECT_NEAR(fit.scale, 1.0 / 3.0, 0.01);
  const auto filled = fill_invalid(r, m, fit, o);
  int n = 0;
  double worst = 0;
  for (int v = 0; v < kH; ++v) {
    for (int u = 0; u < kW; ++u) {
      const int i = v * kW + u;
      const double z = 0.4 + 2.0 * (kH - v) / kH + 0.3 * u / kW;
      if (m[i] > 0) {
        EXPECT_EQ(filled[i], 0.f);
      } else if (filled[i] > 0) {
        ++n;
        worst = std::max(worst, std::abs(filled[i] - z) / z);
      }
    }
  }
  EXPECT_GT(n, 100);
  EXPECT_LT(worst, 0.03);
}

TEST(MonoAlign, RefusesGarbage) {
  std::vector<float> r, m;
  make(r, m, 0.7);
  MonoAlignOptions o;
  const auto fit = fit_mono(r, m, kW, kH, o);
  EXPECT_FALSE(fit.ok);
  for (float v : fill_invalid(r, m, fit, o)) EXPECT_EQ(v, 0.f);
}
