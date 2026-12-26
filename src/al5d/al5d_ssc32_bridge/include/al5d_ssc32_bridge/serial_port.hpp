#pragma once

#include <termios.h>

#include <chrono>
#include <string>

namespace al5d_ssc32_bridge
{

/// A serial port in raw mode (8N1, no flow control) that puts the terminal settings back as it
/// found them when it is closed or destroyed.
///
/// Module 4 writes to the port with `echo "..." > /dev/ttyUSB0` and relies on the normal terminal
/// mode; left in raw mode, its commands would not reach the board. The port is also opened in
/// exclusive mode (TIOCEXCL), so that nobody else (a module 4 program, a second bridge) can open it
/// while the bridge runs: they get "Device or resource busy" instead of mixing their commands in.
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// @return true on success; otherwise false with the reason in `error`
  bool open(const std::string & path, int baud, std::string & error);
  /// Waits (at most a second) for the output to be sent, restores the terminal settings, ends the
  /// exclusive mode and closes the port. Does nothing if the port is not open.
  void close();
  bool isOpen() const {return fd_ >= 0;}

  bool write(const std::string & data, std::string & error);
  /// Discards the bytes received and not read yet.
  void discardInput();
  /// Reads until `count` bytes have arrived or `timeout` has passed.
  std::string read(std::size_t count, std::chrono::milliseconds timeout);
  /// Reads until no byte has arrived for `idle` or `timeout` has passed.
  std::string readUntilIdle(std::chrono::milliseconds idle, std::chrono::milliseconds timeout);

private:
  /// One read of at most `count` bytes, after waiting at most `timeout` for the first.
  std::string readAvailable(std::size_t count, std::chrono::milliseconds timeout);

  int fd_{-1};
  termios saved_{};
  bool restore_{false};
  bool exclusive_{false};
};

}  // namespace al5d_ssc32_bridge
