#pragma once

// 日志: 打到 stderr, 带时间和模块名。需要接别的日志系统时换 set_log_sink。

#include <functional>
#include <string>

namespace rdk {

enum class LogLevel { Debug, Info, Warn, Error };

using LogSink = std::function<void(LogLevel, const std::string& module, const std::string& text)>;
void set_log_sink(LogSink sink);
void set_log_level(LogLevel level);

void log(LogLevel level, const std::string& module, const std::string& text);
void logf(LogLevel level, const char* module, const char* format, ...) __attribute__((format(printf, 3, 4)));

#define RDK_INFO(module, ...) ::rdk::logf(::rdk::LogLevel::Info, module, __VA_ARGS__)
#define RDK_WARN(module, ...) ::rdk::logf(::rdk::LogLevel::Warn, module, __VA_ARGS__)
#define RDK_ERROR(module, ...) ::rdk::logf(::rdk::LogLevel::Error, module, __VA_ARGS__)
#define RDK_DEBUG(module, ...) ::rdk::logf(::rdk::LogLevel::Debug, module, __VA_ARGS__)

}  // namespace rdk
