// 建图定位、代价地图、规划、控制、安全层、导航状态机。

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "rdk/safety/safety.hpp"
#include "rdk/mapping/localizer.hpp"
#include "rdk/mapping/pose_graph.hpp"
#include "rdk/scan/matcher.hpp"
#include "rdk/scan/points.hpp"
#include "rdk/navigation/navigator.hpp"
#include "testing.hpp"

using rdk::Pose2;
namespace mapping = rdk::mapping;
namespace scan = rdk::scan;
namespace planning = rdk::planning;

namespace {

/// 4 x 3 m 房间的墙, 外加一个不对称的柱子
std::vector<Eigen::Vector2d> room_points() {
  std::vector<Eigen::Vector2d> out;
  for (double x = -2; x <= 2; x += 0.02) {
    out.emplace_back(x, -1.5);
    out.emplace_back(x, 1.5);
  }
  for (double y = -1.5; y <= 1.5; y += 0.02) {
    out.emplace_back(-2, y);
    out.emplace_back(2, y);
  }
  for (double t = 0; t < 0.4; t += 0.02) {
    out.emplace_back(0.8 + t, 0.5);
    out.emplace_back(0.8, 0.5 + t);
  }
  return out;
}

planning::Costmap costmap_with(const std::vector<Eigen::Vector2d>& obstacles) {
  planning::PointLayer layer;
  layer.set(obstacles, 0.05);
  planning::CostmapConfig c;
  c.window = 3;
  return planning::CostmapBuilder(c).build({0, 0, 0}, {&layer});
}

}  // namespace

TEST(Matcher, RecoversOffset) {
  const auto world = room_points();
  const auto field = scan::LikelihoodField::from_points(world, 0.05, 0.08);
  const Pose2 truth{0.3, -0.2, 0.15};
  std::vector<Eigen::Vector2f> scan;
  for (std::size_t i = 0; i < world.size(); i += 3) scan.push_back((truth.inverse() * world[i]).cast<float>());
  scan::MatchOptions o;
  o.window_xy = 0.3;
  o.window_theta = 0.2;
  o.prior_sigma = Eigen::Vector3d(1, 1, 0.5);
  const auto r = scan::match_scan(field, scan, {0.15, -0.05, 0.05}, o);
  EXPECT_NEAR(r.pose.x, truth.x, 0.02);
  EXPECT_NEAR(r.pose.y, truth.y, 0.02);
  EXPECT_NEAR(r.pose.theta, truth.theta, 0.01);
  EXPECT_GT(r.inlier, 0.95);
}

TEST(Matcher, CorridorIsReportedDegenerate) {
  std::vector<Eigen::Vector2d> walls;
  for (double x = -5; x <= 5; x += 0.02) {
    walls.emplace_back(x, -0.8);
    walls.emplace_back(x, 0.8);
  }
  const auto field = scan::LikelihoodField::from_points(walls, 0.05, 0.08);
  std::vector<Eigen::Vector2f> scan;
  for (double x = -2; x <= 2; x += 0.05) {
    scan.emplace_back(x, -0.8);
    scan.emplace_back(x, 0.8);
  }
  const auto r = scan::match_scan(field, scan, {0, 0, 0}, {});
  EXPECT_LT(r.degeneracy, 0.05);
}

TEST(PoseGraph, LoopEdgeRemovesDrift) {
  // 正方形走一圈, 里程计每个角多转 2 度; 闭环边说终点就是起点
  std::vector<Pose2> poses{{0, 0, 0}};
  std::vector<mapping::PoseEdge> edges;
  const Pose2 step{1, 0, rdk::deg2rad(90)};
  const Pose2 drifted{1, 0, rdk::deg2rad(92)};
  for (int i = 0; i < 4; ++i) {
    poses.push_back(poses.back() * drifted);
    edges.push_back({i, i + 1, step * Pose2{0, 0, rdk::deg2rad(0.5)}, {0.05, 0.05, 0.03}, false});
  }
  edges.push_back({0, 4, {0, 0, 0}, {0.01, 0.01, 0.005}, true});
  const double before = poses.back().distance({0, 0, 0});
  mapping::optimize_pose_graph(poses, edges);
  EXPECT_GT(before, 0.05);
  EXPECT_LT(poses.back().distance({0, 0, 0}), 0.02);
}

TEST(Map, SaveLoadRoundTrip) {
  mapping::OccupancyMap map(0.05);
  scan::ScanPoints points;
  for (double a = -1; a <= 1; a += 0.02) points.hits.emplace_back(2 * std::cos(a), 2 * std::sin(a));
  for (int k = 0; k < 3; ++k) map.integrate({0.5, 0.5, 0.3}, points);
  ASSERT_TRUE(map.save("/tmp/rdk_test_map"));
  const auto loaded = mapping::OccupancyMap::load("/tmp/rdk_test_map.yaml");
  const Eigen::Vector2d hit = Pose2{0.5, 0.5, 0.3} * Eigen::Vector2d(2, 0);
  const auto& g = loaded.grid();
  EXPECT_TRUE(mapping::OccupancyMap::occupied(g.at(g.col(hit.x()), g.row(hit.y()))));
  const Eigen::Vector2d middle = Pose2{0.5, 0.5, 0.3} * Eigen::Vector2d(1, 0);
  EXPECT_TRUE(mapping::OccupancyMap::free(g.at(g.col(middle.x()), g.row(middle.y()))));
  std::remove("/tmp/rdk_test_map.yaml");
  std::remove("/tmp/rdk_test_map.pgm");
}

TEST(Planner, GoesAroundWall) {
  std::vector<Eigen::Vector2d> wall;
  for (double y = -1.0; y <= 0.4; y += 0.05) wall.emplace_back(1.0, y);
  const auto map = costmap_with(wall);
  const auto planner = planning::make_astar({});
  const auto path = planner->plan(map, {0, 0, 0}, {2, 0});
  ASSERT_TRUE(path.ok());
  double top = 0;
  for (const auto& p : path.points) {
    EXPECT_FALSE(map.blocked(p.x(), p.y()));
    top = std::max(top, p.y());
  }
  EXPECT_GT(top, 0.55);
}

TEST(Planner, OccupiedGoalMovesNearbyOrFails) {
  const auto map = costmap_with({{2.0, 0.0}});
  const auto planner = planning::make_astar({});
  const auto near = planner->plan(map, {0, 0, 0}, {2.0, 0.0});
  ASSERT_TRUE(near.ok());
  EXPECT_GT((near.goal - Eigen::Vector2d(2, 0)).norm(), 0.15);
  std::vector<Eigen::Vector2d> block;
  for (double x = 1.4; x <= 2.6; x += 0.05) {
    for (double y = -0.6; y <= 0.6; y += 0.05) block.emplace_back(x, y);
  }
  EXPECT_FALSE(planner->plan(costmap_with(block), {0, 0, 0}, {2, 0}).ok());
}

TEST(Safety, StopsBeforeObstacleButAllowsTurning) {
  rdk::safety::SafetyConfig c;
  const std::vector<Eigen::Vector2f> ahead{{0.30f, 0.0f}};
  EXPECT_NEAR(rdk::safety::limit_velocity(c, {0.3, 0}, ahead).command.v, 0.0, 1e-9);
  EXPECT_NEAR(rdk::safety::limit_velocity(c, {0, 1.0}, ahead).command.w, 1.0, 1e-9);
  const std::vector<Eigen::Vector2f> behind{{-0.2f, 0.0f}};
  EXPECT_NEAR(rdk::safety::limit_velocity(c, {0.3, 0}, behind).command.v, 0.3, 1e-9);
  const std::vector<Eigen::Vector2f> far{{0.45f, 0.0f}};
  const auto slowed = rdk::safety::limit_velocity(c, {0.3, 0}, far);
  EXPECT_GT(slowed.command.v, 0.0);
  EXPECT_LT(slowed.command.v, 0.3);
}

TEST(Safety, CapsSpeedKeepingTheArc) {
  rdk::safety::SafetyConfig c;
  c.v_max = 0.2;
  c.w_max = 1.0;
  const auto fast = rdk::safety::limit_velocity(c, {0.4, 0.8}, {});
  EXPECT_NEAR(fast.command.v, 0.2, 1e-9);
  EXPECT_NEAR(fast.command.w, 0.4, 1e-9);
  const auto spin = rdk::safety::limit_velocity(c, {0.0, -3.0}, {});
  EXPECT_NEAR(spin.command.w, -1.0, 1e-9);
}

TEST(Navigator, OnlySucceedsWhenActuallyThere) {
  namespace nav = rdk::navigation;
  nav::Navigator n({}, planning::make_astar({}), rdk::control::make_pure_pursuit({}));
  const auto map = costmap_with({});
  n.set_goal({1.0, 0.0, 0}, false);
  Pose2 pose;
  double t = 0;
  for (; t < 30 && n.active(); t += 0.05) {
    const auto cmd = n.update(t, pose, map);
    if (n.status().state == nav::State::Succeeded) EXPECT_LE(pose.distance({1, 0, 0}), 0.151);
    pose = pose * Pose2{cmd.v * 0.05, 0, cmd.w * 0.05};
  }
  EXPECT_TRUE(n.status().state == nav::State::Succeeded);
  EXPECT_LT(pose.distance({1, 0, 0}), 0.16);
}

TEST(Navigator, GivesUpWhenWalledIn) {
  namespace nav = rdk::navigation;
  nav::NavigatorConfig c;
  c.max_recoveries = 3;
  c.wait_time = 0.5;
  nav::Navigator n(c, planning::make_astar({}), rdk::control::make_pure_pursuit({}));
  std::vector<Eigen::Vector2d> ring;
  for (double a = 0; a < 2 * M_PI; a += 0.03) ring.emplace_back(0.7 * std::cos(a), 0.7 * std::sin(a));
  const auto map = costmap_with(ring);
  n.set_goal({2.0, 0.0, 0}, false);
  Pose2 pose;
  for (double t = 0; t < 120 && n.active(); t += 0.05) {
    const auto cmd = n.update(t, pose, map);
    pose = pose * Pose2{cmd.v * 0.05, 0, cmd.w * 0.05};
    EXPECT_LT(std::hypot(pose.x, pose.y), 0.6);
  }
  EXPECT_TRUE(n.status().state == nav::State::Failed);
}

RDK_TEST_MAIN()
