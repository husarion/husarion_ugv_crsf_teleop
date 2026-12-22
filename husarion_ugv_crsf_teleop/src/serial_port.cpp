// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "husarion_ugv_crsf_teleop/serial_port.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace husarion_ugv_crsf_teleop
{
namespace
{

speed_t ToSpeed(int baud)
{
  switch (baud) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 500000:
      return B500000;
    case 576000:
      return B576000;
    case 921600:
      return B921600;
    case 1000000:
      return B1000000;
    case 1500000:
      return B1500000;
    case 2000000:
      return B2000000;
    default:
      return B0;
  }
}

std::string ErrnoString(const std::string & what) { return what + ": " + std::strerror(errno); }

}  // namespace

SerialPort::~SerialPort() { Close(); }

bool SerialPort::IsBaudSupported(int baud) { return ToSpeed(baud) != B0; }

void SerialPort::Open(const std::string & port, int baud)
{
  Close();

  const speed_t speed = ToSpeed(baud);
  if (speed == B0) {
    throw std::runtime_error("Unsupported baud rate: " + std::to_string(baud));
  }

  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    throw std::runtime_error(ErrnoString("Failed to open " + port));
  }

  termios tty{};
  if (::tcgetattr(fd, &tty) != 0) {
    const auto msg = ErrnoString("Failed to get attributes of " + port);
    ::close(fd);
    throw std::runtime_error(msg);
  }

  ::cfmakeraw(&tty);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~(CSTOPB | CRTSCTS);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
    const auto msg = ErrnoString("Failed to configure " + port);
    ::close(fd);
    throw std::runtime_error(msg);
  }

  // USB serial adapters buffer received bytes before passing them on (FTDI by 16 ms by
  // default, which delivered RC frames in bursts every ~80 ms). Low latency mode makes them
  // pass data on right away. Not every driver supports it, so failure is ignored.
  serial_struct serial{};
  if (::ioctl(fd, TIOCGSERIAL, &serial) == 0) {
    serial.flags |= ASYNC_LOW_LATENCY;
    ::ioctl(fd, TIOCSSERIAL, &serial);
  }

  ::tcflush(fd, TCIFLUSH);
  fd_ = fd;
}

void SerialPort::Close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

std::size_t SerialPort::Read(uint8_t * buffer, std::size_t size)
{
  if (fd_ < 0) {
    throw std::runtime_error("Serial port is not open");
  }

  pollfd pfd{fd_, POLLIN, 0};
  if (::poll(&pfd, 1, 0) < 0) {
    if (errno == EINTR) {
      return 0;
    }
    throw std::runtime_error(ErrnoString("Serial port poll failed"));
  }
  if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    throw std::runtime_error("Serial port disconnected");
  }
  if (!(pfd.revents & POLLIN)) {
    return 0;
  }

  const ssize_t n = ::read(fd_, buffer, size);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    throw std::runtime_error(ErrnoString("Serial port read failed"));
  }
  if (n == 0) {
    // Readable but no data means end of file: the device is gone
    throw std::runtime_error("Serial port disconnected");
  }
  return static_cast<std::size_t>(n);
}

std::size_t SerialPort::Write(const uint8_t * data, std::size_t size)
{
  if (fd_ < 0) {
    throw std::runtime_error("Serial port is not open");
  }

  const ssize_t n = ::write(fd_, data, size);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    throw std::runtime_error(ErrnoString("Serial port write failed"));
  }
  return static_cast<std::size_t>(n);
}

}  // namespace husarion_ugv_crsf_teleop
