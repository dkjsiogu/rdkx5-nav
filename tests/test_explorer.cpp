#include "rdk/runtime/explorer.hpp"

#include <cmath>

#include "testing.hpp"

using namespace rdk;
using namespace rdk::runtime;

namespace {

Grid<std::uint8_t> make_grid(int w, int h, std::uint8_t fill = nav::kUnknown) {
  return Grid<std::uint8_t>(0.05, 0.0, 0.0, w, h, fill);
}

void fill_rect(Grid<std::uint8_t>& g, int i0, int j0, int i1, int j1, std::uint8_t v) {
  for (int j = j0; j <= j1; ++j)
    for (int i = i0; i <= i1; ++i)
      if (g.inside(i, j)) g.at(i, j) = v;
}

}  // namespace

TEST(Explorer, FindsReachableFrontiersAndIgnoresWalledOffPocket) {
  // 80x80 (4m x 4m): 左侧/上下封墙, 右墙中间开一扇门通向未知区; 右下被整堵墙隔开一块不可达未知区
  auto g = make_grid(80, 80, nav::kUnknown);
  fill_rect(g, 5, 5, 45, 74, 0);               // 机器人所在空地 (x: 0.25..2.25)
  fill_rect(g, 4, 4, 4, 75, nav::kLethal);     // 左墙
  fill_rect(g, 4, 75, 47, 75, nav::kLethal);   // 上墙
  fill_rect(g, 4, 4, 74, 4, nav::kLethal);     // 下墙
  fill_rect(g, 46, 4, 46, 75, nav::kLethal);   // 右侧整堵墙
  fill_rect(g, 46, 35, 46, 48, 0);             // 右墙中间开一扇 0.65m 宽的门通向未知区 (x=2.3, y=1.75..2.4)

  Explorer exp;
  exp.set_mode(AutoMode::Explore, 0.0);
  nav::Status nav;
  const auto act = exp.update(0.1, {1.0, 2.0, 0.0}, &g, nav, true);
  ASSERT_TRUE(act.kind == ExplorerAction::SetGoal);
  EXPECT_GT(act.goal.x, 1.8);
  EXPECT_LT(act.goal.x, 2.5);
  EXPECT_GT(act.goal.y, 1.4);
  EXPECT_LT(act.goal.y, 2.7);
  EXPECT_GE(exp.status().frontiers, 1);
  EXPECT_GT(exp.status().mapped_area, 4.0);
}

TEST(Explorer, BlacklistsFailedFrontierAndSwitchesToAnother) {
  auto g = make_grid(100, 100, nav::kUnknown);
  fill_rect(g, 20, 20, 79, 79, 0);  // 3m x 3m 空地, 四周都是未知边界
  // 仅保留东侧 (i=79) 和西侧 (i=20) 两处边界, 南北封墙
  fill_rect(g, 19, 19, 80, 19, nav::kLethal);
  fill_rect(g, 19, 80, 80, 80, nav::kLethal);

  ExplorerConfig cfg;
  cfg.dispatch_grace = 0.5;
  Explorer exp(cfg);
  exp.set_mode(AutoMode::Explore, 0.0);
  nav::Status idle;
  // 机器人偏东 (x=3.2, y=2.5), 会先选东侧边界 (~3.9)
  const auto first = exp.update(1.0, {3.2, 2.5, 0.0}, &g, idle, true);
  ASSERT_TRUE(first.kind == ExplorerAction::SetGoal);
  EXPECT_GT(first.goal.x, 3.3);

  // 模拟 Nav2 对东侧边界报失败 -> 拉黑并改去西侧边界 (~1.1)
  nav::Status failed;
  failed.state = nav::State::Failed;
  const auto second = exp.update(2.0, {3.2, 2.5, 0.0}, &g, failed, true);
  ASSERT_TRUE(second.kind == ExplorerAction::SetGoal);
  EXPECT_LT(second.goal.x, 2.0);
}

TEST(Explorer, EarlySwitchesWhenTargetAreaIsMapped) {
  auto g = make_grid(100, 100, nav::kUnknown);
  fill_rect(g, 20, 20, 79, 79, 0);
  fill_rect(g, 19, 19, 80, 19, nav::kLethal);
  fill_rect(g, 19, 80, 80, 80, nav::kLethal);

  ExplorerConfig cfg;
  cfg.recheck_period = 1.0;
  Explorer exp(cfg);
  exp.set_mode(AutoMode::Explore, 0.0);
  nav::Status nav;
  const auto first = exp.update(1.0, {3.2, 2.5, 0.0}, &g, nav, true);
  ASSERT_TRUE(first.kind == ExplorerAction::SetGoal);
  EXPECT_GT(first.goal.x, 3.3);

  // 机器人还在赶往东侧边界的途中, 雷达已经把东侧完全看清并封上墙
  fill_rect(g, 80, 20, 99, 79, 0);
  fill_rect(g, 99, 19, 99, 80, nav::kLethal);
  nav.state = nav::State::Following;
  const auto switched = exp.update(4.0, {3.4, 2.5, 0.0}, &g, nav, true);
  ASSERT_TRUE(switched.kind == ExplorerAction::SetGoal);
  EXPECT_LT(switched.goal.x, 2.0);  // 自动提前改去西侧未探索边界
}

TEST(Explorer, PatrolVisitsStalestZoneAndPrioritizesNewlyOpenedDoor) {
  // 全已知 4m x 4m 房间 (四周有墙, 内部全 0)
  auto g = make_grid(80, 80, 0);
  fill_rect(g, 0, 0, 79, 1, nav::kLethal);
  fill_rect(g, 0, 78, 79, 79, nav::kLethal);
  fill_rect(g, 0, 0, 1, 79, nav::kLethal);
  fill_rect(g, 78, 0, 79, 79, nav::kLethal);

  ExplorerConfig cfg;
  cfg.patrol_dwell = 2.0;
  Explorer exp(cfg);
  exp.set_mode(AutoMode::Patrol, 0.0);
  nav::Status nav;
  const auto p1 = exp.update(1.0, {1.0, 1.0, 0.0}, &g, nav, true);
  ASSERT_TRUE(p1.kind == ExplorerAction::SetGoal);
  EXPECT_GT(std::hypot(p1.goal.x - 1.0, p1.goal.y - 1.0), cfg.patrol_min_distance - 0.05);
  EXPECT_EQ(exp.status().frontiers, 0);

  // 到达巡航点后停留 patrol_dwell, 然后此时北墙突然打开一扇门露出新未知区
  nav.state = nav::State::Succeeded;
  const auto dwell = exp.update(5.0, p1.goal, &g, nav, true);
  EXPECT_EQ(dwell.kind, ExplorerAction::None);

  fill_rect(g, 30, 78, 45, 79, nav::kUnknown);
  fill_rect(g, 30, 77, 45, 77, 0);
  nav.state = nav::State::Idle;
  const auto p2 = exp.update(8.0, p1.goal, &g, nav, true);
  ASSERT_TRUE(p2.kind == ExplorerAction::SetGoal);
  EXPECT_GT(p2.goal.y, 3.2);  // 优先去探索新打开的门
  EXPECT_GE(exp.status().frontiers, 1);
}

RDK_TEST_MAIN()
