// 低矮/悬空障碍物节点。
//
// 订阅  ~depth_topic / ~info_topic (深度图 16UC1 mm 或 32FC1 m)
//       可选 aux_depth_topic / aux_info_topic (单目补充深度, 只加障碍不清除)
// TF    base_frame <- 相机光学系 (静态, URDF); odom_frame <- base_frame (EKF, 按图像时间戳)
// 发布  ~/grid        nav_msgs/OccupancyGrid  odom 系滚动栅格: 100 占用, 0 本帧看到地面, -1 未知
//       ~/points      PointCloud2             odom 系, 记忆里的占用格 (z = 高度) —— 给 collision_monitor 和 rviz
//       ~/live_points PointCloud2             base 系, 本帧障碍像素
//       /diagnostics  地面拟合 / 外参是否可疑 / 处理耗时
// 服务  ~/clear       清空记忆

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "rdk_low_obstacle/detector.hpp"
#include "rdk_low_obstacle/ros_depth.hpp"

namespace rdk_low_obstacle {

class LowObstacleNode : public rclcpp::Node {
 public:
  LowObstacleNode() : Node("low_obstacle") {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    time_offset_ = declare_parameter<double>("time_offset", 0.0);
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.1);
    detector_ = std::make_unique<Detector>(load_config());

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/grid", rclcpp::QoS(1).reliable());
    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/points", rclcpp::QoS(5).reliable());
    live_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/live_points", rclcpp::QoS(5).reliable());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    const auto depth_topic = declare_parameter<std::string>("depth_topic", "/camera/depth/image_raw");
    const auto info_topic = declare_parameter<std::string>("info_topic", "/camera/depth/camera_info");
    const auto aux_depth = declare_parameter<std::string>("aux_depth_topic", "");
    const auto aux_info = declare_parameter<std::string>("aux_info_topic", "");

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        info_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { info_ = m; });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_depth(*m, info_, false); });
    if (!aux_depth.empty()) {
      aux_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
          aux_info, rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { aux_info_ = m; });
      aux_sub_ = create_subscription<sensor_msgs::msg::Image>(
          aux_depth, rclcpp::SensorDataQoS().keep_last(1),
          [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_depth(*m, aux_info_, true); });
    }
    clear_srv_ = create_service<std_srvs::srv::Empty>(
        "~/clear", [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
                          std::shared_ptr<std_srvs::srv::Empty::Response>) { detector_->clear(); });
    diag_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_diagnostics(); });
  }

 private:
  Config load_config() {
    Config c;
    auto d = [this](const char* name, double& value) { value = declare_parameter<double>(name, value); };
    auto i = [this](const char* name, int& value) {
      value = static_cast<int>(declare_parameter<int>(name, value));
    };
    auto b = [this](const char* name, bool& value) { value = declare_parameter<bool>(name, value); };
    d("noise.sigma_z0", c.noise.sigma_z0);
    d("noise.sigma_z2", c.noise.sigma_z2);
    d("noise.sigma_height", c.noise.sigma_height);
    d("noise.sigma_angle", c.noise.sigma_angle);
    d("noise.sigma_angle_unfitted", c.noise.sigma_angle_unfitted);
    d("noise.k", c.noise.k);
    d("min_range", c.min_range);
    d("max_range", c.max_range);
    d("passable_height", c.passable_height);
    d("min_target_height", c.min_target_height);
    d("min_target_width", c.min_target_width);
    d("robot_height", c.robot_height);
    d("self_radius", c.self_radius);
    b("detect_drops", c.detect_drops);
    d("drop_height", c.drop_height);
    i("sample_columns", c.sample_columns);
    d("resolution", c.resolution);
    d("window_radius", c.window_radius);
    d("min_support_fraction", c.min_support_fraction);
    i("min_support_cap", c.min_support_cap);
    d("log_hit", c.log_hit);
    d("log_miss", c.log_miss);
    d("log_max", c.log_max);
    d("occupied_threshold", c.occupied_threshold);
    d("forget_after", c.forget_after);
    d("keep_radius", c.keep_radius);
    d("timing_sigma", c.timing_sigma);
    b("ground_fit", c.ground_fit);
    d("ground_fit_max_range", c.ground_fit_max_range);
    d("ground_max_tilt", c.ground_max_tilt);
    d("ground_max_offset", c.ground_max_offset);
    i("ground_min_inliers", c.ground_min_inliers);
    return c;
  }

  std::optional<Eigen::Isometry3d> lookup(const std::string& target, const std::string& source,
                                          const tf2::TimePoint& time) {
    try {
      const auto t = tf_buffer_->lookupTransform(target, source, time, tf2::durationFromSec(tf_timeout_));
      return tf2::transformToEigen(t.transform);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF %s <- %s 查不到: %s", target.c_str(),
                           source.c_str(), e.what());
      return std::nullopt;
    }
  }

  void on_depth(const sensor_msgs::msg::Image& image, const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info,
                bool aux) {
    if (!info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "还没收到相机内参 (camera_info)");
      return;
    }
    const auto started = std::chrono::steady_clock::now();
    DepthFrame frame;
    if (!to_depth_frame(image, *info, frame)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "深度图格式不支持: %s", image.encoding.c_str());
      return;
    }
    const rclcpp::Time stamp = rclcpp::Time(image.header.stamp) + rclcpp::Duration::from_seconds(time_offset_);
    const auto base_from_camera = lookup(base_frame_, image.header.frame_id, tf2::TimePointZero);
    const auto odom_from_base =
        lookup(odom_frame_, base_frame_, tf2::TimePoint(std::chrono::nanoseconds(stamp.nanoseconds())));
    if (!base_from_camera || !odom_from_base) {
      ++dropped_;
      return;
    }

    FrameInput input;
    input.depth = &frame;
    input.base_from_camera = *base_from_camera;
    input.odom_from_base = *odom_from_base;
    input.stamp = stamp.seconds();
    input.mark_only = aux;
    if (!aux) {
      const double yaw = std::atan2(odom_from_base->linear()(1, 0), odom_from_base->linear()(0, 0));
      if (last_stamp_ && stamp.seconds() > *last_stamp_ && stamp.seconds() - *last_stamp_ < 0.5) {
        input.yaw_rate = std::remainder(yaw - last_yaw_, 2 * M_PI) / (stamp.seconds() - *last_stamp_);
      }
      last_stamp_ = stamp.seconds();
      last_yaw_ = yaw;
    }

    if (!announced_) {
      const double h = base_from_camera->translation().z();
      const auto& c = detector_->config();
      RCLCPP_INFO(get_logger(),
                  "相机离地 %.3f m; 能从噪声里分出的距离上限: 3 cm 高 %.2f m, 5 cm 高 %.2f m, 10 cm 高 %.2f m "
                  "(地面拟合成功时)",
                  h, Detector::detectable_range(c, h, 0.03), Detector::detectable_range(c, h, 0.05),
                  Detector::detectable_range(c, h, 0.10));
      announced_ = true;
    }

    const FrameStats stats = detector_->process(input);
    publish(stats, image.header.stamp, *odom_from_base);

    process_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    if (!aux) {
      last_stats_ = stats;
      last_frame_wall_ = std::chrono::steady_clock::now();
      ++frames_;
    }
  }

  static sensor_msgs::msg::PointCloud2 cloud(const std::string& frame, const builtin_interfaces::msg::Time& stamp,
                                             std::size_t n) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = frame;
    msg.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(n);
    return msg;
  }

  void publish(const FrameStats&, const builtin_interfaces::msg::Time& stamp, const Eigen::Isometry3d& odom_from_base) {
    const auto occupied = detector_->occupied();
    const auto& c = detector_->config();

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = odom_frame_;
    grid.header.stamp = stamp;
    grid.info.resolution = static_cast<float>(c.resolution);
    const int n = static_cast<int>(std::ceil(2 * c.window_radius / c.resolution)) + 2;
    grid.info.width = grid.info.height = static_cast<std::uint32_t>(n);
    const double ox = (std::floor(odom_from_base.translation().x() / c.resolution) - n / 2) * c.resolution;
    const double oy = (std::floor(odom_from_base.translation().y() / c.resolution) - n / 2) * c.resolution;
    grid.info.origin.position.x = ox;
    grid.info.origin.position.y = oy;
    grid.info.origin.orientation.w = 1;
    grid.data.assign(static_cast<std::size_t>(n) * n, -1);
    auto put = [&](double x, double y, std::int8_t value) {
      const int i = static_cast<int>(std::floor((x - ox) / c.resolution));
      const int j = static_cast<int>(std::floor((y - oy) / c.resolution));
      if (i >= 0 && j >= 0 && i < n && j < n) grid.data[static_cast<std::size_t>(j) * n + i] = value;
    };
    for (const auto& p : detector_->free_cells()) put(p.x, p.y, 0);
    for (const auto& p : occupied) put(p.x, p.y, 100);
    grid_pub_->publish(grid);

    auto memory = cloud(odom_frame_, stamp, occupied.size());
    {
      sensor_msgs::PointCloud2Iterator<float> x(memory, "x"), y(memory, "y"), z(memory, "z");
      for (const auto& p : occupied) {
        *x = static_cast<float>(p.x);
        *y = static_cast<float>(p.y);
        // 坑发在地面以上一点, 让只按高度过滤的下游 (collision_monitor) 也能看到
        *z = p.drop ? static_cast<float>(c.passable_height * 2) : p.height;
        ++x, ++y, ++z;
      }
    }
    points_pub_->publish(memory);

    const auto& live = detector_->live_points();
    auto now_points = cloud(base_frame_, stamp, live.size());
    {
      sensor_msgs::PointCloud2Iterator<float> x(now_points, "x"), y(now_points, "y"), z(now_points, "z");
      for (const auto& p : live) {
        *x = p.x();
        *y = p.y();
        *z = p.z();
        ++x, ++y, ++z;
      }
    }
    live_pub_->publish(now_points);
    occupied_count_ = occupied.size();
  }

  void publish_diagnostics() {
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "low_obstacle";
    s.hardware_id = "depth_camera";
    const double age =
        frames_ ? std::chrono::duration<double>(std::chrono::steady_clock::now() - last_frame_wall_).count() : 1e9;
    const auto& g = last_stats_.ground;
    if (age > 1.0) {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      s.message = "没有深度帧 (相机掉线或 TF 查不到)";
    } else if (g.mismatch) {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      s.message = "看到的地面和 URDF 相机外参对不上: 相机被碰歪或 URDF 没填对";
    } else if (!g.fitted) {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      s.message = "地面看得太少, 按 URDF 外参算 (能分辨的距离变短)";
    } else {
      s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      s.message = "ok";
    }
    auto add = [&s](const std::string& key, const std::string& value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      s.values.push_back(kv);
    };
    add("frames", std::to_string(frames_));
    add("dropped_no_tf", std::to_string(dropped_));
    add("process_ms", std::to_string(process_ms_));
    add("valid_ratio", std::to_string(last_stats_.sampled_pixels ? static_cast<double>(last_stats_.valid_pixels) /
                                                                       last_stats_.sampled_pixels
                                                                 : 0.0));
    add("ground_inliers", std::to_string(g.inliers));
    add("ground_rms_mm", std::to_string(g.rms * 1000));
    add("ground_tilt_deg", std::to_string(g.tilt * 180 / M_PI));
    add("ground_offset_mm", std::to_string(g.offset * 1000));
    add("memory_cells", std::to_string(detector_->memory_size()));
    add("occupied_cells", std::to_string(occupied_count_));
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(s);
    diag_pub_->publish(array);
    if (s.level != diagnostic_msgs::msg::DiagnosticStatus::OK) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", s.message.c_str());
    }
  }

  std::string base_frame_, odom_frame_;
  double time_offset_ = 0, tf_timeout_ = 0.1;
  std::unique_ptr<Detector> detector_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_, aux_info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_, aux_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_, aux_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_, live_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr clear_srv_;
  rclcpp::TimerBase::SharedPtr diag_timer_;

  std::optional<double> last_stamp_;
  double last_yaw_ = 0;
  bool announced_ = false;
  FrameStats last_stats_;
  std::chrono::steady_clock::time_point last_frame_wall_;
  std::size_t frames_ = 0, dropped_ = 0, occupied_count_ = 0;
  double process_ms_ = 0;
};

}  // namespace rdk_low_obstacle

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rdk_low_obstacle::LowObstacleNode>());
  rclcpp::shutdown();
  return 0;
}
