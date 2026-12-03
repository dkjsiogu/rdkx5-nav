#pragma once

#include <cstddef>
#include <string>

namespace rdk::drivers {

/// 原始模式串口 (8N1, 无流控)
class SerialPort {
 public:
  SerialPort() = default;
  SerialPort(const SerialPort&) = delete;
  ~SerialPort() { close(); }

  /// 失败返回原因
  std::string open(const std::string& path, int baud);
  void close();
  bool is_open() const { return fd_ >= 0; }
  /// 最多等 timeout_ms; 返回读到的字节数, 0 = 超时, -1 = 出错 (例如拔掉了)
  int read(void* buffer, std::size_t size, int timeout_ms);
  bool write(const void* data, std::size_t size);

 private:
  int fd_ = -1;
};

}  // namespace rdk::drivers
