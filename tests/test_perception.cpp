#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "rdk/perception/detector.hpp"
#include "rdk/perception/mono_align.hpp"
#include "synthetic.hpp"
#include "testing.hpp"

using Config = rdk::perception::DetectorConfig;
using rdk::perception::Detector;
using rdk::perception::FrameInput;
using rdk::perception::FrameStats;

namespace {

struct Rec {
  synthetic::Rig rig;
  Config config;
  Detector detector;
  double time = 0;
  unsigned seed = 1;

  explicit Rec(Config c = Config()) : config(c), detector(c) {}

  /// 机器人在 (x, 0, 朝 +x) 看一帧
  FrameStats look(double x, const std::vector<synthetic::Box>& boxes, double extra_pitch = 0,
                  bool floor_has_depth = true, double y = 0, double yaw = 0, bool mark_only = false) {
    const auto pose = synthetic::pose(x, y, yaw);
    const auto frame = synthetic::render(rig, pose, boxes, seed++, extra_pitch, floor_has_depth);
    FrameInput in;
    in.depth = &frame;
    in.base_from_camera = rig.base_from_camera();  // 节点用的是 URDF 里的外参
    in.world_from_base = pose;
    in.stamp = (time += 0.1);
    in.mark_only = mark_only;
    return detector.process(in);
  }

  int occupied_in(const synthetic::Box& b, double margin = 0.08) const {
    int n = 0;
    for (const auto& c : detector.occupied()) {
      n += c.x > b.x0 - margin && c.x < b.x1 + margin && c.y > b.y0 - margin && c.y < b.y1 + margin;
    }
    return n;
  }
  int occupied_outside(const std::vector<synthetic::Box>& boxes, double margin = 0.12) const {
    int n = 0;
    for (const auto& c : detector.occupied()) {
      bool inside = false;
      for (const auto& b : boxes) {
        inside = inside || (c.x > b.x0 - margin && c.x < b.x1 + margin && c.y > b.y0 - margin && c.y < b.y1 + margin);
      }
      n += !inside;
    }
    return n;
  }
};

// 5 cm 高、20 x 30 cm 的盒子, 在正前方 1.2 m
const synthetic::Box kLow{1.2, 1.4, -0.15, 0.15, 0.0, 0.05};

}  // namespace

TEST(Detector, EmptyFloorMarksNothing) {
  Rec r;
  for (int i = 0; i < 20; ++i) r.look(0.02 * i, {});
  EXPECT_EQ(r.detector.occupied().size(), 0u);
}

TEST(Detector, FindsFiveCentimetreBox) {
  Rec r;
  FrameStats s;
  for (int i = 0; i < 5; ++i) s = r.look(0, {kLow});
  EXPECT_TRUE(s.ground.fitted);
  EXPECT_GE(r.occupied_in(kLow), 6);
  EXPECT_EQ(r.occupied_outside({kLow}), 0);
}

TEST(Detector, SingleFrameIsNotEnough) {
  Rec r;
  r.look(0, {kLow});
  EXPECT_EQ(r.detector.occupied().size(), 0u);
}

// 开过去: 盒子进到 0.6 m 盲区以后看不见了, 必须一直记着
TEST(Detector, RemembersBoxInsideBlindZone) {
  Rec r;
  for (double x = 0; x <= 0.9; x += 0.03) r.look(x, {kLow});
  // 现在相机离盒子前沿 1.2 - 0.9 - 0.08 = 0.22 m
  const int remembered = r.occupied_in(kLow);
  EXPECT_GE(remembered, 6);
  for (int i = 0; i < 50; ++i) r.look(0.9, {kLow});
  EXPECT_EQ(r.occupied_in(kLow), remembered);
}

TEST(Detector, ClearsWhenSeenThrough) {
  Rec r;
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  ASSERT_GE(r.occupied_in(kLow), 6);
  for (int i = 0; i < 12; ++i) r.look(0, {});  // 盒子拿走了
  EXPECT_EQ(r.occupied_in(kLow), 0);
}

// 盒子前面又来一个更高的东西挡住视线: 没看穿, 不能把盒子忘掉
TEST(Detector, OccludedCellsAreKept) {
  Rec r;
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  const int before = r.occupied_in(kLow);
  const synthetic::Box blocker{0.85, 0.9, -0.35, 0.35, 0.0, 0.30};
  for (int i = 0; i < 20; ++i) r.look(0, {blocker});  // 盒子是否还在看不到
  EXPECT_EQ(r.occupied_in(kLow), before);
}

// 深度整片测不到 (黑色地面、强光): 不能据此清除
TEST(Detector, NoDepthNoClearing) {
  Rec r;
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  const int before = r.occupied_in(kLow);
  for (int i = 0; i < 20; ++i) r.look(0, {}, 0, false);
  EXPECT_EQ(r.occupied_in(kLow), before);
}

// 悬空障碍 (桌面 0.30~0.34 m): 要能记住, 而且看到桌面下方的地面不能当成 "桌面没了"
TEST(Detector, OverhangIsNotClearedByFloorUnderIt) {
  Rec r;
  const synthetic::Box table{1.3, 1.6, -0.2, 0.2, 0.20, 0.23};
  for (int i = 0; i < 30; ++i) r.look(0, {table});
  EXPECT_GE(r.occupied_in(table), 6);
}

TEST(Detector, TwoCentimetreCableIsWithinNoiseFarAway) {
  // 误差预算说了算: 0.28 m 高的相机, 2 cm 的目标在 3 m 外分不出来
  Config c;
  EXPECT_LT(Detector::detectable_range(c, 0.28, 0.02), 1.6);
  EXPECT_GT(Detector::detectable_range(c, 0.28, 0.05), 2.0);
}

// 相机实际比 URDF 多低头 1 度 (刹车点头 / 安装误差): 地面拟合要吸收掉, 不能满地都是假障碍
TEST(Detector, GroundFitAbsorbsSmallPitchError) {
  Rec r;
  const double err = 1.0 * M_PI / 180;
  FrameStats s;
  for (int i = 0; i < 8; ++i) s = r.look(0, {kLow}, err);
  EXPECT_TRUE(s.ground.fitted);
  EXPECT_NEAR(s.ground.tilt, err, 0.3 * M_PI / 180);
  EXPECT_GE(r.occupied_in(kLow), 4);
  EXPECT_EQ(r.occupied_outside({kLow}), 0);
}

// 外参差得太多 (6 度): 不能悄悄用, 要报出来
TEST(Detector, LargeExtrinsicErrorIsReported) {
  Rec r;
  const FrameStats s = r.look(0, {}, 6.0 * M_PI / 180);
  EXPECT_FALSE(s.ground.fitted);
}

TEST(Detector, DetectsStepDown) {
  // 地面在 x = 1.4 处结束, 下面 15 cm 是另一层地面
  Rec r;
  const std::vector<synthetic::Box> world{{-1.0, 1.4, -2.0, 2.0, -0.15, 0.0}};
  synthetic::Rig rig = r.rig;
  for (int i = 0; i < 6; ++i) {
    const auto pose = synthetic::pose(0, 0, 0);
    // 把整个世界抬高 0.15 渲染, 等价于下层地面在 -0.15
    std::vector<synthetic::Box> lifted{{-1.0, 1.4, -2.0, 2.0, 0.0, 0.15}};
    synthetic::Rig high = rig;
    high.height += 0.15;
    const auto frame = synthetic::render(high, pose, lifted, r.seed++);
    FrameInput in;
    in.depth = &frame;
    in.base_from_camera = rig.base_from_camera();
    in.world_from_base = pose;
    in.stamp = 0.1 * i;
    r.detector.process(in);
  }
  int drops = 0;
  for (const auto& c : r.detector.occupied()) drops += c.drop && c.x > 1.3 && c.x < 1.6;
  EXPECT_GE(drops, 5);
}

TEST(Detector, MarkOnlyNeverClears) {
  Rec r;
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  const int before = r.occupied_in(kLow);
  for (int i = 0; i < 20; ++i) r.look(0, {}, 0, true, 0, 0, true);
  EXPECT_EQ(r.occupied_in(kLow), before);
}

TEST(Detector, ForgetsOnlyFarCells) {
  Config c;
  c.forget_after = 5.0;
  Rec r(c);
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  const int before = r.occupied_in(kLow);
  r.time += 100;
  r.look(0.9, {kLow});  // 就在旁边: 不能忘
  EXPECT_EQ(r.occupied_in(kLow), before);
  r.time += 100;
  r.look(-1.5, {}, 0, false);  // 走远了
  EXPECT_EQ(r.occupied_in(kLow), 0);
}

TEST(Detector, GradualFadingAndKeepForget) {
  Config c;
  c.forget_after = 10.0;
  c.keep_forget_after = 15.0;
  Rec r(c);
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  ASSERT_GE(r.occupied_in(kLow), 6);
  // 刚看到时 freshness == 1
  for (const auto& cell : r.detector.occupied()) EXPECT_NEAR(cell.freshness, 1.0, 0.05);
  // 在盲区内过了一半时间: 仍在记忆里, 但 freshness 已经衰减
  r.time += 10.0;
  r.look(0.9, {kLow});
  ASSERT_GE(r.occupied_in(kLow), 6);
  bool faded = false;
  for (const auto& cell : r.detector.occupied()) faded = faded || cell.freshness < 0.7f;
  EXPECT_TRUE(faded);
  // 超过 keep_forget_after 后自动消散
  r.time += 10.0;
  r.look(0.9, {kLow});
  EXPECT_EQ(r.occupied_in(kLow), 0);
}

TEST(Detector, DepthPreviewMarksBoxAndDistance) {
  Rec r;
  for (int i = 0; i < 3; ++i) r.look(0, {kLow});
  const auto& p = r.detector.depth_preview();
  EXPECT_GT(p.width, 0);
  EXPECT_GT(p.height, 0);
  EXPECT_EQ(p.pixels.size(), static_cast<std::size_t>(p.width) * p.height);
  ASSERT_GE(p.boxes.size(), 1u);
  // 盒子在 x = 1.2 m, 相机在 x = 0.08 m, 距离约 1.1~1.3 m, 高 5 cm
  EXPECT_NEAR(p.boxes[0].dist, 1.2, 0.25);
  EXPECT_NEAR(p.boxes[0].height, 0.05, 0.03);
  EXPECT_FALSE(p.boxes[0].drop);
}

// 闭环 / 重定位让地图系跳一下: 记忆整体搬过去, 一格不丢
TEST(Detector, MemoryMovesWithMapJump) {
  Rec r;
  for (int i = 0; i < 6; ++i) r.look(0, {kLow});
  const int before = r.occupied_in(kLow);
  ASSERT_GE(before, 6);
  r.detector.move_memory({0.5, -0.3, 0});
  const synthetic::Box moved{kLow.x0 + 0.5, kLow.x1 + 0.5, kLow.y0 - 0.3, kLow.y1 - 0.3, kLow.z0, kLow.z1};
  EXPECT_GE(r.occupied_in(moved), before - 2);
  EXPECT_EQ(r.occupied_in(kLow, 0.0), 0);
}

// ---------------------------------------------------------------- 单目深度对齐

using rdk::perception::fill_invalid;
using rdk::perception::fit_mono;
using rdk::perception::MonoAlignOptions;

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

RDK_TEST_MAIN()
