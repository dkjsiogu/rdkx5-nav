#include "rdk/common/log.hpp"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <vector>

namespace rdk {
namespace {

std::mutex g_mutex;
LogSink g_sink;
LogLevel g_level = LogLevel::Info;

}  // namespace

void set_log_sink(LogSink sink) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_sink = std::move(sink);
}

void set_log_level(LogLevel level) { g_level = level; }

void log(LogLevel level, const std::string& module, const std::string& text) {
  if (level < g_level) return;
  std::lock_guard<std::mutex> lock(g_mutex);
  if (g_sink) {
    g_sink(level, module, text);
    return;
  }
  static const auto start = std::chrono::steady_clock::now();
  const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  const char* names[] = {"调试", "信息", "警告", "错误"};
  std::fprintf(stderr, "[%8.3f] %s %s: %s\n", t, names[static_cast<int>(level)], module.c_str(), text.c_str());
}

void logf(LogLevel level, const char* module, const char* format, ...) {
  if (level < g_level) return;
  va_list args, copy;
  va_start(args, format);
  va_copy(copy, args);
  const int n = std::vsnprintf(nullptr, 0, format, copy);
  va_end(copy);
  std::vector<char> buffer(n > 0 ? n + 1 : 1, 0);
  std::vsnprintf(buffer.data(), buffer.size(), format, args);
  va_end(args);
  log(level, module, buffer.data());
}

}  // namespace rdk
