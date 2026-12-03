#include "rdk/drivers/openni_depth.hpp"

#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>

#include <OpenNI.h>

#include "rdk/drivers/threaded.hpp"
#include "rdk/hal/clock.hpp"

namespace rdk::drivers::openni_depth {
namespace {

class Camera : public hal::IDepthCamera, private DeviceThread {
 public:
  Camera(int width, int height, int fps) : width_(width), height_(height), fps_(fps) {}
  ~Camera() override { halt(); }
  std::string description() const override { return "Astra 深度 (OpenNI2)"; }
  hal::Status status() const override { return state(); }
  bool start(hal::Sink<DepthImage> sink) override {
    sink_ = std::move(sink);
    launch("depth");
    return true;
  }
  void stop() override { halt(); }

 private:
  static std::string fail(const char* what) {
    std::string why;  // SDK 的说明里带换行和制表符, 压成一行
    std::istringstream words(openni::OpenNI::getExtendedError());
    for (std::string word; words >> word;) why += " " + word;
    return std::string(what) + ":" + why;
  }

  std::string open_device() override {
    if (openni::OpenNI::initialize() != openni::STATUS_OK) return fail("OpenNI 初始化失败");
    initialized_ = true;
    device_ = std::make_unique<openni::Device>();
    if (device_->open(openni::ANY_DEVICE) != openni::STATUS_OK) return cleanup(fail("找不到深度相机"));
    stream_ = std::make_unique<openni::VideoStream>();
    if (stream_->create(*device_, openni::SENSOR_DEPTH) != openni::STATUS_OK) return cleanup(fail("建深度流失败"));
    openni::VideoMode mode;
    mode.setResolution(width_, height_);
    mode.setFps(fps_);
    mode.setPixelFormat(openni::PIXEL_FORMAT_DEPTH_1_MM);
    if (stream_->setVideoMode(mode) != openni::STATUS_OK) return cleanup(fail("设置深度模式失败"));
    stream_->setMirroringEnabled(false);
    if (stream_->start() != openni::STATUS_OK) return cleanup(fail("启动深度流失败"));
    read_intrinsics();
    misses_ = 0;
    return "";
  }

  void read_intrinsics() {
    OBCameraParams params{};
    int size = sizeof(params);
    const bool got = device_->getProperty(openni::OBEXTENSION_ID_CAM_PARAMS, reinterpret_cast<std::uint8_t*>(&params),
                                          &size) == openni::STATUS_OK;
    model_ = {};
    // 出厂参数按 640x480 给 [fx fy cx cy]
    if (got && params.l_intr_p[0] > 300 && params.l_intr_p[0] < 900) {
      const double sx = width_ / 640.0, sy = height_ / 480.0;
      model_ = {width_, height_, params.l_intr_p[0] * sx, params.l_intr_p[1] * sy, params.l_intr_p[2] * sx,
                params.l_intr_p[3] * sy};
      RDK_INFO("depth", "出厂内参 fx %.1f fy %.1f cx %.1f cy %.1f", model_.fx, model_.fy, model_.cx, model_.cy);
    } else {
      const double h = stream_->getHorizontalFieldOfView(), v = stream_->getVerticalFieldOfView();
      model_ = {width_, height_, width_ / 2.0 / std::tan(h / 2), height_ / 2.0 / std::tan(v / 2), (width_ - 1) / 2.0,
                (height_ - 1) / 2.0};
      RDK_WARN("depth", "读不到出厂内参, 按视场角 %.1f x %.1f 度算", rad2deg(h), rad2deg(v));
    }
  }

  std::string pump() override {
    openni::VideoStream* streams[] = {stream_.get()};
    int ready = -1;
    if (openni::OpenNI::waitForAnyStream(streams, 1, &ready, 500) != openni::STATUS_OK) {
      return ++misses_ >= 6 ? "3 s 没有深度帧" : "";
    }
    openni::VideoFrameRef frame;
    if (stream_->readFrame(&frame) != openni::STATUS_OK || !frame.isValid()) {
      return ++misses_ >= 6 ? fail("读深度帧失败") : "";
    }
    misses_ = 0;
    DepthImage image;
    image.stamp = hal::steady_now();  // 相机时间戳延迟在 [robot] depth_time_offset 里修正
    image.camera = model_;
    image.camera.width = frame.getWidth();
    image.camera.height = frame.getHeight();
    image.depth.resize(static_cast<std::size_t>(frame.getWidth()) * frame.getHeight());
    const auto* base = static_cast<const std::uint8_t*>(frame.getData());
    for (int v = 0; v < frame.getHeight(); ++v) {
      const auto* row = reinterpret_cast<const std::uint16_t*>(base + static_cast<std::size_t>(v) * frame.getStrideInBytes());
      for (int u = 0; u < frame.getWidth(); ++u) {
        image.depth[static_cast<std::size_t>(v) * frame.getWidth() + u] = row[u] * 0.001f;
      }
    }
    sink_(std::move(image));
    return "";
  }

  std::string cleanup(std::string error) {
    close_device();
    return error;
  }
  void close_device() override {
    if (stream_) {
      stream_->stop();
      stream_->destroy();
    }
    stream_.reset();
    if (device_) device_->close();
    device_.reset();
    if (initialized_) openni::OpenNI::shutdown();
    initialized_ = false;
  }

  int width_, height_, fps_;
  std::unique_ptr<openni::Device> device_;
  std::unique_ptr<openni::VideoStream> stream_;
  CameraModel model_;
  hal::Sink<DepthImage> sink_;
  bool initialized_ = false;
  int misses_ = 0;
};

}  // namespace

void register_drivers() {
  hal::Registry<hal::IDepthCamera>::instance().add(
      "openni", [](const Section& s, const Config&) -> std::unique_ptr<hal::IDepthCamera> {
        return std::make_unique<Camera>(s.integer("width", 640), s.integer("height", 480), s.integer("fps", 30));
      });
}

}  // namespace rdk::drivers::openni_depth
