#pragma once

#include <cstring>
#include <limits>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "rdk_low_obstacle/types.hpp"

namespace rdk_low_obstacle {

/// sensor_msgs 深度图 (16UC1 毫米 或 32FC1 米) -> DepthFrame。内参按图像尺寸缩放。不认识的编码返回 false。
inline bool to_depth_frame(const sensor_msgs::msg::Image& image, const sensor_msgs::msg::CameraInfo& info,
                           DepthFrame& out) {
  namespace enc = sensor_msgs::image_encodings;
  const bool mm = image.encoding == enc::TYPE_16UC1 || image.encoding == enc::MONO16;
  const bool metres = image.encoding == enc::TYPE_32FC1;
  if ((!mm && !metres) || image.width == 0 || image.height == 0 || info.k[0] <= 0) return false;
  const std::size_t pixel = mm ? 2 : 4;
  if (image.step < image.width * pixel || image.data.size() < static_cast<std::size_t>(image.step) * image.height) {
    return false;
  }
  const double sx = info.width ? static_cast<double>(image.width) / info.width : 1.0;
  const double sy = info.height ? static_cast<double>(image.height) / info.height : 1.0;
  out.camera = {static_cast<int>(image.width), static_cast<int>(image.height),
                info.k[0] * sx, info.k[4] * sy, info.k[2] * sx, info.k[5] * sy};
  out.depth.resize(static_cast<std::size_t>(image.width) * image.height);
  for (std::size_t v = 0; v < image.height; ++v) {
    const std::uint8_t* row = image.data.data() + v * image.step;
    float* dst = out.depth.data() + v * image.width;
    for (std::size_t u = 0; u < image.width; ++u) {
      if (mm) {
        std::uint16_t raw;
        std::memcpy(&raw, row + u * 2, 2);
        dst[u] = raw * 0.001f;
      } else {
        float raw;
        std::memcpy(&raw, row + u * 4, 4);
        dst[u] = raw == raw && raw < std::numeric_limits<float>::max() ? raw : 0.f;
      }
    }
  }
  return true;
}

}  // namespace rdk_low_obstacle
