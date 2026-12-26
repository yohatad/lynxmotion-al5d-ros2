#include "al5d_ssc32_bridge/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>

namespace al5d_ssc32_bridge
{

namespace
{

bool baudConstant(int baud, speed_t & constant)
{
  switch (baud) {
    case 1200: constant = B1200; return true;
    case 2400: constant = B2400; return true;
    case 4800: constant = B4800; return true;
    case 9600: constant = B9600; return true;
    case 19200: constant = B19200; return true;
    case 38400: constant = B38400; return true;
    case 57600: constant = B57600; return true;
    case 115200: constant = B115200; return true;
    default: return false;
  }
}

std::string systemError(const std::string & what)
{
  return what + ": " + std::strerror(errno);
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & path, int baud, std::string & error)
{
  close();
  speed_t speed;
  if (!baudConstant(baud, speed)) {
    error = "unsupported baud rate " + std::to_string(baud);
    return false;
  }
  // O_NONBLOCK: do not wait for a carrier signal while opening
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    error = systemError("cannot open " + path);
    return false;
  }
  if (!isatty(fd)) {
    error = path + " is not a serial port";
    ::close(fd);
    return false;
  }
  if (tcgetattr(fd, &saved_) != 0) {
    error = systemError("cannot read the settings of " + path);
    ::close(fd);
    return false;
  }
  fd_ = fd;
  restore_ = true;
  exclusive_ = ioctl(fd_, TIOCEXCL) == 0;

  termios raw = saved_;
  cfmakeraw(&raw);
  raw.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS | CSIZE);
  raw.c_cflag |= CS8 | CLOCAL | CREAD;
  raw.c_iflag &= ~(IXON | IXOFF | IXANY);
  raw.c_cc[VMIN] = 0;
  raw.c_cc[VTIME] = 0;
  cfsetispeed(&raw, speed);
  cfsetospeed(&raw, speed);
  if (tcsetattr(fd_, TCSANOW, &raw) != 0) {
    error = systemError("cannot configure " + path);
    close();
    return false;
  }
  // blocking writes from here on; reads wait with poll()
  const int flags = fcntl(fd_, F_GETFL);
  if (flags >= 0) {
    fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);
  }
  return true;
}

void SerialPort::close()
{
  if (fd_ < 0) {
    return;
  }
  // Let the last command go out before the settings change (tcdrain() could wait forever).
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  int pending = 0;
  while (ioctl(fd_, TIOCOUTQ, &pending) == 0 && pending > 0 &&
    std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (restore_) {
    tcsetattr(fd_, TCSANOW, &saved_);
    restore_ = false;
  }
  if (exclusive_) {
    ioctl(fd_, TIOCNXCL);
    exclusive_ = false;
  }
  ::close(fd_);
  fd_ = -1;
}

bool SerialPort::write(const std::string & data, std::string & error)
{
  if (fd_ < 0) {
    error = "the port is not open";
    return false;
  }
  std::size_t written = 0;
  while (written < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + written, data.size() - written);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      error = systemError("cannot write to the port");
      return false;
    }
    written += static_cast<std::size_t>(n);
  }
  return true;
}

void SerialPort::discardInput()
{
  if (fd_ >= 0) {
    tcflush(fd_, TCIFLUSH);
  }
}

std::string SerialPort::readAvailable(std::size_t count, std::chrono::milliseconds timeout)
{
  std::string data;
  if (fd_ < 0 || count == 0) {
    return data;
  }
  pollfd p{fd_, POLLIN, 0};
  int ready;
  do {
    ready = poll(&p, 1, static_cast<int>(std::max<std::int64_t>(0, timeout.count())));
  } while (ready < 0 && errno == EINTR);
  if (ready <= 0 || !(p.revents & POLLIN)) {
    return data;
  }
  char buffer[64];
  const ssize_t n = ::read(fd_, buffer, std::min(sizeof(buffer), count));
  if (n > 0) {
    data.assign(buffer, static_cast<std::size_t>(n));
  }
  return data;
}

std::string SerialPort::read(std::size_t count, std::chrono::milliseconds timeout)
{
  std::string data;
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (data.size() < count) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (left.count() <= 0) {
      break;
    }
    const std::string more = readAvailable(count - data.size(), left);
    if (more.empty()) {
      break;
    }
    data += more;
  }
  return data;
}

std::string SerialPort::readUntilIdle(
  std::chrono::milliseconds idle, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::string data = readAvailable(64, timeout);
  while (!data.empty()) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (left.count() <= 0) {
      break;
    }
    const std::string more = readAvailable(64, std::min(idle, left));
    if (more.empty()) {
      break;
    }
    data += more;
  }
  return data;
}

}  // namespace al5d_ssc32_bridge
