#pragma once

// 最小 PNG 写出 (RGB8, 不压缩), 给仿真结果图和地图截图用, 免得为画图引入图像库。

#include <cstdint>
#include <string>
#include <vector>

namespace rdk {

struct Image {
  int width = 0, height = 0;
  std::vector<std::uint8_t> rgb;
  Image() = default;
  Image(int w, int h, std::uint8_t gray = 255)
      : width(w), height(h), rgb(static_cast<std::size_t>(w) * h * 3, gray) {}
  void set(int x, int y, std::uint8_t r, std::uint8_t g, std::uint8_t b) {
    if (x < 0 || y < 0 || x >= width || y >= height) return;
    const std::size_t i = (static_cast<std::size_t>(y) * width + x) * 3;
    rgb[i] = r;
    rgb[i + 1] = g;
    rgb[i + 2] = b;
  }
};

bool write_png(const std::string& path, const Image& image);

}  // namespace rdk
