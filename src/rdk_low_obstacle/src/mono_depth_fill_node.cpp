// 单目相对深度填补节点 (可选, 配合 BPU 上的单目深度网络, 例如 rdk_model_zoo 的 yolo26_depth)。
//
// 订阅  ~relative_topic  32FC1 网络输出 (已缩放到和深度图同样大小, 且与深度图同一相机/已配准)
//       ~metric_topic    结构光深度 16UC1 mm / 32FC1 m
//       ~info_topic      对应的内参
// 发布  ~/depth          32FC1 米, 只有结构光无效的像素有值
//       ~/camera_info    原样转发
// 把 ~/depth 接到 low_obstacle 的 aux_depth_topic: 只加障碍物, 不清除。

#include <memory>
#include <string>
#include <vector>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "rdk_low_obstacle/mono_align.hpp"
#include "rdk_low_obstacle/ros_depth.hpp"

namespace rdk_low_obstacle {

class MonoDepthFillNode : public rclcpp::Node {
 public:
  using Image = sensor_msgs::msg::Image;
  using Policy = message_filters::sync_policies::ApproximateTime<Image, Image>;

  MonoDepthFillNode() : Node("mono_depth_fill") {
    const auto model = declare_parameter<std::string>("model", "inverse_depth");
    options_.model = model == "depth" ? MonoModel::kDepth : MonoModel::kInverseDepth;
    options_.inlier_relative = declare_parameter<double>("inlier_relative", options_.inlier_relative);
    options_.min_inlier_ratio = declare_parameter<double>("min_inlier_ratio", options_.min_inlier_ratio);
    options_.min_fill = declare_parameter<double>("min_fill", options_.min_fill);
    options_.max_fill = declare_parameter<double>("max_fill", options_.max_fill);
    const auto relative = declare_parameter<std::string>("relative_topic", "/mono_depth/relative");
    const auto metric = declare_parameter<std::string>("metric_topic", "/camera/depth/image_raw");
    const auto info = declare_parameter<std::string>("info_topic", "/camera/depth/camera_info");

    depth_pub_ = create_publisher<Image>("~/depth", rclcpp::SensorDataQoS());
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("~/camera_info", rclcpp::SensorDataQoS());
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        info, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) { info_ = m; });
    relative_sub_.subscribe(this, relative, rmw_qos_profile_sensor_data);
    metric_sub_.subscribe(this, metric, rmw_qos_profile_sensor_data);
    sync_ = std::make_unique<message_filters::Synchronizer<Policy>>(Policy(30), relative_sub_, metric_sub_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.05));
    sync_->registerCallback(&MonoDepthFillNode::on_pair, this);
  }

 private:
  void on_pair(const Image::ConstSharedPtr& relative, const Image::ConstSharedPtr& metric) {
    if (!info_) return;
    DepthFrame r, m;
    if (relative->encoding != "32FC1" || !to_depth_frame(*relative, *info_, r) || !to_depth_frame(*metric, *info_, m) ||
        r.camera.width != m.camera.width || r.camera.height != m.camera.height) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "相对深度和结构光深度的格式或尺寸不匹配");
      return;
    }
    // 相对深度允许任意符号和零, 不能走 "<=0 无效" 的深度转换
    std::vector<float> raw(r.depth.size());
    for (std::size_t v = 0; v < relative->height; ++v) {
      std::memcpy(raw.data() + v * relative->width, relative->data.data() + v * relative->step,
                  relative->width * sizeof(float));
    }
    const auto fit = fit_mono(raw, m.depth, m.camera.width, m.camera.height, options_);
    if (!fit.ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "单目对齐不可信: 配对 %d, 内点 %.0f%%, 本帧不用",
                           fit.pairs, fit.inlier_ratio * 100);
      return;
    }
    const auto filled = fill_invalid(raw, m.depth, fit, options_);
    Image out;
    out.header = metric->header;
    out.width = metric->width;
    out.height = metric->height;
    out.encoding = "32FC1";
    out.step = out.width * sizeof(float);
    out.data.resize(static_cast<std::size_t>(out.step) * out.height);
    std::memcpy(out.data.data(), filled.data(), out.data.size());
    auto info = *info_;
    info.header = metric->header;
    info_pub_->publish(info);
    depth_pub_->publish(out);
  }

  MonoAlignOptions options_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  message_filters::Subscriber<Image> relative_sub_, metric_sub_;
  std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
};

}  // namespace rdk_low_obstacle

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rdk_low_obstacle::MonoDepthFillNode>());
  rclcpp::shutdown();
  return 0;
}
