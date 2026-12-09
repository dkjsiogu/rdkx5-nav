#include "rdk/nav_builtin/builtin.hpp"

#include <memory>

#include "rdk/common/log.hpp"
#include "rdk/mapping/localizer.hpp"
#include "rdk/nav/navigation.hpp"
#include "rdk/navigation/navigator.hpp"
#include "rdk/planning/costmap.hpp"
#include "rdk/scan/points.hpp"

namespace rdk::nav_builtin {
namespace {

static_assert(planning::kLethal == nav::kLethal && planning::kInscribed == nav::kInscribed &&
                  planning::kUnknown == nav::kUnknown,
              "代价地图格值要和接口一致");

std::unique_ptr<mapping::ILocalization> make_localization(const Config& config) {
  const Section s = config.section("robot");
  const std::string mode = s.str("mode", "slam");
  if (mode == "slam") return mapping::make_slam(mapping::load_slam_config(config.section("slam")));
  if (mode == "localization") {
    const std::string map = s.str("map", "");
    if (map.empty()) throw ConfigError("[robot] mode = localization 时要给 map = <地图.yaml>");
    return mapping::make_map_localizer(mapping::OccupancyMap::load(map),
                                       mapping::load_localizer_config(config.section("localizer")));
  }
  throw ConfigError("[robot] mode 只能是 slam 或 localization: " + mode);
}

class Builtin : public nav::INavigation {
 public:
  explicit Builtin(const Config& config)
      : costmap_rate_(config.section("robot").num("costmap_rate", 8)),
        max_range_(config.section("robot").num("lidar_max_range", 10)),
        self_radius_(config.section("robot").num("lidar_self_radius", 0.12)),
        localization_(make_localization(config)),
        builder_(planning::load_costmap_config(config.section("costmap"))),
        scan_layer_(builder_.config().resolution, config.section("robot").num("scan_persistence", 3.0)),
        navigator_(navigation::load_navigator_config(config.section("navigator")),
                   planning::make_astar(planning::load_planner_config(config.section("planner"))),
                   control::make_pure_pursuit(control::load_pursuit_config(config.section("controller")))) {}

  std::string description() const override { return "自带导航 (扫描匹配建图 + A* + 纯跟踪)"; }
  bool start() override { return true; }
  void stop() override { navigator_.cancel(); }
  std::string not_ready(double) const override {
    return have_scan_ && localization_->status().tracking ? "" : "扫描匹配定位不可用";
  }

  void on_scan(const LaserScan& scan, const Mount& mount, const Pose2& odom) override {
    const scan::ScanPoints points = scan::scan_to_points(scan, mount, max_range_, self_radius_);
    const bool was_tracking = localization_->status().tracking;
    const Pose2 pose = localization_->update(points, odom);
    const bool tracking = localization_->status().tracking;
    if (was_tracking && !tracking) navigator_.replan();
    if (!was_tracking && tracking) last_costmap_ = -1e9;
    std::vector<Eigen::Vector2d> hits, ends;
    hits.reserve(points.hits.size());
    for (const auto& p : points.hits) hits.push_back(pose * p.cast<double>());
    for (const auto& p : points.free_ends) ends.push_back(pose * p.cast<double>());
    scan_layer_.update(scan.stamp, pose * points.origin.cast<double>(), hits, ends);
    have_scan_ = true;
  }

  void on_odometry(double now, const Pose2& odom, const Twist2&) override {
    odom_ = odom;
    scan_layer_.advance(now);
    if (!have_scan_ || (costmap_ && now - last_costmap_ < 1.0 / costmap_rate_ - 1e-6)) return;
    last_costmap_ = now;
    static_layer_.set(&localization_->map().grid());
    const auto map_version = localization_->map_version();
    const auto scan_version = scan_layer_.version();
    const auto geometry = builder_.geometry(localization_->map_from_odom() * odom_, layers_);
    if (costmap_ && map_version == map_version_ && scan_version == scan_version_ &&
        !obstacles_changed_ && geometry.matches(costmap_->grid)) return;
    costmap_ = std::make_shared<planning::Costmap>(builder_.build_grid(geometry, layers_));
    map_version_ = map_version;
    scan_version_ = scan_version;
    obstacles_changed_ = false;
  }

  void set_obstacles(double, const std::vector<Eigen::Vector2d>& points, double cell_size) override {
    obstacles_changed_ |= obstacle_layer_.set(points, cell_size);
  }
  void set_goal(const Pose2& goal, bool use_heading) override { navigator_.set_goal(goal, use_heading); }
  void cancel() override { navigator_.cancel(); }
  void set_pose(const Pose2& map_pose, const Pose2& odom) override {
    localization_->reset_pose(map_pose, odom);
    scan_layer_.clear();
    navigator_.replan();
    last_costmap_ = -1e9;
  }
  void forget() override { scan_layer_.clear(); }
  bool save_map(const std::string& prefix) override { return localization_->map().save(prefix); }

  Twist2 update(double now) override {
    if (!navigator_.active() || !costmap_ || !not_ready(now).empty()) return {};
    return navigator_.update(now, localization_->map_from_odom() * odom_, *costmap_);
  }
  Pose2 map_from_odom() const override { return localization_->map_from_odom(); }
  nav::Status status() const override { return navigator_.status(); }
  nav::Localization localization() const override {
    const mapping::PoseStatus s = localization_->status();
    return {s.tracking, s.score, s.keyframes, s.loops, s.jumps};
  }
  std::optional<Pose2> goal() const override { return navigator_.goal(); }
  nav::View view() const override {
    nav::View v;
    if (costmap_) v.costmap = std::shared_ptr<const Grid<std::uint8_t>>(costmap_, &costmap_->grid);
    v.path = navigator_.path().points;
    return v;
  }

 private:
  double costmap_rate_, max_range_, self_radius_;
  std::unique_ptr<mapping::ILocalization> localization_;
  planning::CostmapBuilder builder_;
  planning::StaticLayer static_layer_;
  planning::ScanLayer scan_layer_;
  planning::PointLayer obstacle_layer_;
  const std::vector<const planning::ICostLayer*> layers_{&static_layer_, &scan_layer_, &obstacle_layer_};
  std::shared_ptr<planning::Costmap> costmap_;
  std::uint64_t map_version_ = 0, scan_version_ = 0;
  bool obstacles_changed_ = false;
  navigation::Navigator navigator_;
  Pose2 odom_;
  bool have_scan_ = false;
  double last_costmap_ = -1e9;
};

}  // namespace

void register_navigation() {
  Registry<nav::INavigation>::instance().add(
      "builtin", [](const Section&, const Config& c) -> std::unique_ptr<nav::INavigation> {
        return std::make_unique<Builtin>(c);
      });
}

}  // namespace rdk::nav_builtin
