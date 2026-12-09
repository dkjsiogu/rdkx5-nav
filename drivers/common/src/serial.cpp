#include "rdk/drivers/serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace rdk::drivers {
namespace {

speed_t speed_of(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return 0;
  }
}

}  // namespace

std::string SerialPort::open(const std::string& path, int baud) {
  close();
  const speed_t speed = speed_of(baud);
  if (!speed) return "不支持的波特率 " + std::to_string(baud);
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) return "打不开 " + path + ": " + std::strerror(errno);
  termios t{};
  if (tcgetattr(fd_, &t) != 0) {
    close();
    return path + " 不是串口";
  }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~(CSTOPB | CRTSCTS);
  cfsetispeed(&t, speed);
  cfsetospeed(&t, speed);
  if (tcsetattr(fd_, TCSANOW, &t) != 0) {
    close();
    return "设置 " + path + " 失败: " + std::strerror(errno);
  }
  tcflush(fd_, TCIOFLUSH);
  return "";
}

void SerialPort::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

int SerialPort::read(void* buffer, std::size_t size, int timeout_ms) {
  if (fd_ < 0) return -1;
  pollfd p{fd_, POLLIN, 0};
  const int ready = ::poll(&p, 1, timeout_ms);
  if (ready == 0) return 0;
  if (ready < 0) return errno == EINTR ? 0 : -1;
  if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;
  const ssize_t n = ::read(fd_, buffer, size);
  if (n < 0) return errno == EAGAIN || errno == EINTR ? 0 : -1;
  return n == 0 ? -1 : static_cast<int>(n);  // 可读却读到 0 字节 = 设备没了
}

bool SerialPort::write(const void* data, std::size_t size) {
  if (fd_ < 0) return false;
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;
  const auto deadline = Clock::now() + 50ms;
  const auto* p = static_cast<const char*>(data);
  while (size > 0) {
    if (Clock::now() >= deadline) return false;
    const ssize_t n = ::write(fd_, p, size);
    if (n > 0) {
      p += n;
      size -= static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return false;
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
    if (remaining <= 0ms) return false;
    pollfd w{fd_, POLLOUT, 0};
    const int ready = ::poll(&w, 1, static_cast<int>(remaining.count()));
    if (ready < 0 && errno == EINTR) continue;
    if (ready <= 0 || (w.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
  }
  return true;
}

}  // namespace rdk::drivers
