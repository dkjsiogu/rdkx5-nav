#include "rdk/perception/detector_config.hpp"

namespace rdk::perception {

DetectorConfig load_detector_config(const Section& s) {
  DetectorConfig c;
  auto d = [&s](const char* key, double& v) { v = s.num(key, v); };
  auto i = [&s](const char* key, int& v) { v = s.integer(key, v); };
  auto b = [&s](const char* key, bool& v) { v = s.flag(key, v); };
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
  d("keep_forget_after", c.keep_forget_after);
  d("timing_sigma", c.timing_sigma);
  b("ground_fit", c.ground_fit);
  d("ground_fit_max_range", c.ground_fit_max_range);
  d("ground_max_tilt", c.ground_max_tilt);
  d("ground_max_offset", c.ground_max_offset);
  i("ground_min_inliers", c.ground_min_inliers);
  return c;
}

}  // namespace rdk::perception
