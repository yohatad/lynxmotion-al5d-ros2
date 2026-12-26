// The serial port on a pseudo-terminal: raw mode while open, the settings restored afterwards.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <string>

#include "al5d_ssc32_bridge/serial_port.hpp"

using al5d_ssc32_bridge::SerialPort;

namespace
{

/// A pseudo-terminal pair; the slave side stands in for /dev/ttyUSB0, in its default (cooked)
/// settings, like a USB serial port nobody has configured.
struct Pty
{
  int master{-1};
  int slave{-1};
  std::string path;

  Pty()
  {
    char name[256] = {0};
    if (openpty(&master, &slave, name, nullptr, nullptr) == 0) {
      path = name;
    }
  }
  ~Pty()
  {
    if (master >= 0) {
      close(master);
    }
    if (slave >= 0) {
      close(slave);
    }
  }

  std::string readMaster(std::size_t count, int timeout_ms = 1000)
  {
    std::string data;
    while (data.size() < count) {
      pollfd p{master, POLLIN, 0};
      if (poll(&p, 1, timeout_ms) <= 0) {
        break;
      }
      char buffer[64];
      const ssize_t n = ::read(master, buffer, sizeof(buffer));
      if (n <= 0) {
        break;
      }
      data.append(buffer, static_cast<std::size_t>(n));
    }
    return data;
  }
};

termios settings(int fd)
{
  termios t{};
  tcgetattr(fd, &t);
  return t;
}

void expectSameSettings(const termios & a, const termios & b)
{
  EXPECT_EQ(a.c_iflag, b.c_iflag);
  EXPECT_EQ(a.c_oflag, b.c_oflag);
  EXPECT_EQ(a.c_cflag, b.c_cflag);
  EXPECT_EQ(a.c_lflag, b.c_lflag);
  EXPECT_EQ(cfgetispeed(&a), cfgetispeed(&b));
  EXPECT_EQ(cfgetospeed(&a), cfgetospeed(&b));
  EXPECT_EQ(0, std::memcmp(a.c_cc, b.c_cc, sizeof(a.c_cc)));
}

}  // namespace

TEST(SerialPort, RawWhileOpenAndRestoredWhenClosed)
{
  Pty pty;
  ASSERT_FALSE(pty.path.empty());
  const termios before = settings(pty.slave);
  ASSERT_TRUE(before.c_lflag & ICANON);
  ASSERT_TRUE(before.c_oflag & OPOST);

  SerialPort port;
  std::string error;
  ASSERT_TRUE(port.open(pty.path, 9600, error)) << error;
  const termios during = settings(pty.slave);
  EXPECT_FALSE(during.c_lflag & (ICANON | ECHO));
  EXPECT_FALSE(during.c_oflag & OPOST);
  EXPECT_EQ(cfgetospeed(&during), static_cast<speed_t>(B9600));

  // bytes go through unchanged: no CR/LF translation, no echo
  ASSERT_TRUE(port.write(" #0P1510S500\r", error)) << error;
  EXPECT_EQ(pty.readMaster(13), " #0P1510S500\r");
  ASSERT_EQ(::write(pty.master, "\x97", 1), 1);
  EXPECT_EQ(port.read(1, std::chrono::milliseconds(500)), "\x97");

  port.close();
  EXPECT_FALSE(port.isOpen());
  expectSameSettings(settings(pty.slave), before);
}

TEST(SerialPort, TheDestructorRestoresTheSettingsToo)
{
  Pty pty;
  const termios before = settings(pty.slave);
  {
    SerialPort port;
    std::string error;
    ASSERT_TRUE(port.open(pty.path, 9600, error)) << error;
  }
  expectSameSettings(settings(pty.slave), before);
}

TEST(SerialPort, NobodyElseCanOpenThePortWhileItIsOpen)
{
  if (geteuid() == 0) {
    GTEST_SKIP() << "root may open a port in exclusive mode";
  }
  Pty pty;
  SerialPort port;
  std::string error;
  ASSERT_TRUE(port.open(pty.path, 9600, error)) << error;
  const int other = ::open(pty.path.c_str(), O_RDWR | O_NOCTTY);
  EXPECT_LT(other, 0);
  EXPECT_EQ(errno, EBUSY);
  if (other >= 0) {
    close(other);
  }
  port.close();
  const int again = ::open(pty.path.c_str(), O_RDWR | O_NOCTTY);
  EXPECT_GE(again, 0);
  if (again >= 0) {
    close(again);
  }
}

TEST(SerialPort, ReadsGiveUpAfterTheTimeout)
{
  Pty pty;
  SerialPort port;
  std::string error;
  ASSERT_TRUE(port.open(pty.path, 9600, error)) << error;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(port.read(1, std::chrono::milliseconds(100)), "");
  const auto waited = std::chrono::steady_clock::now() - start;
  EXPECT_GE(waited, std::chrono::milliseconds(90));
  EXPECT_LT(waited, std::chrono::milliseconds(1000));
}

TEST(SerialPort, ReadUntilIdleCollectsAWholeAnswer)
{
  Pty pty;
  SerialPort port;
  std::string error;
  ASSERT_TRUE(port.open(pty.path, 9600, error)) << error;
  const std::string answer = "SSC32-V2.50USB\r";
  ASSERT_EQ(::write(pty.master, answer.data(), answer.size()), static_cast<ssize_t>(answer.size()));
  EXPECT_EQ(
    port.readUntilIdle(std::chrono::milliseconds(50), std::chrono::milliseconds(500)), answer);
}

TEST(SerialPort, DiscardInputDropsOldBytes)
{
  Pty pty;
  SerialPort port;
  std::string error;
  ASSERT_TRUE(port.open(pty.path, 9600, error)) << error;
  ASSERT_EQ(::write(pty.master, "old", 3), 3);
  usleep(50000);
  port.discardInput();
  EXPECT_EQ(port.read(1, std::chrono::milliseconds(100)), "");
}

TEST(SerialPort, ErrorsAreReported)
{
  SerialPort port;
  std::string error;
  EXPECT_FALSE(port.open("/nonexistent/ttyUSB0", 9600, error));
  EXPECT_NE(error.find("cannot open /nonexistent/ttyUSB0"), std::string::npos) << error;
  EXPECT_FALSE(port.open("/dev/null", 9600, error));
  EXPECT_NE(error.find("not a serial port"), std::string::npos) << error;
  Pty pty;
  EXPECT_FALSE(port.open(pty.path, 12345, error));
  EXPECT_NE(error.find("baud"), std::string::npos) << error;
  EXPECT_FALSE(port.write("x", error));
}
