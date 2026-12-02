#include "mosh_b_hardware/serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace mosh_b_hardware
{

namespace
{
speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return 0;
  }
}
}  // namespace

bool SerialPort::open(const std::string & device, int baud)
{
  close();
  const speed_t speed = to_speed(baud);
  if (!speed) { error_ = "unsupported baud rate " + std::to_string(baud); return false; }
  // O_NOCTTY: this port must not become our controlling terminal.
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) { error_ = device + ": " + std::strerror(errno); return false; }
  termios tio{};
  if (tcgetattr(fd_, &tio) != 0) { error_ = std::strerror(errno); close(); return false; }
  cfmakeraw(&tio);                       // raw: bytes in, bytes out, nothing interpreted
  tio.c_cflag |= CLOCAL | CREAD;         // ignore modem lines, enable the receiver
  tio.c_cflag &= ~CSTOPB;                // 1 stop bit
  tio.c_cflag &= ~CRTSCTS;               // no hardware flow control
  tio.c_cc[VMIN] = 0;                    // read() returns at once with what is there
  tio.c_cc[VTIME] = 0;
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) { error_ = std::strerror(errno); close(); return false; }
  tcflush(fd_, TCIOFLUSH);               // drop anything left over from before we opened it
  error_.clear();
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

long SerialPort::read_some(char * buf, std::size_t n)
{
  if (fd_ < 0) { error_ = "port not open"; return -1; }
  const ssize_t r = ::read(fd_, buf, n);
  if (r > 0) return r;
  if (r == 0) return 0;                  // nothing waiting
  if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
  error_ = std::strerror(errno);         // e.g.
  return -1;
}

bool SerialPort::write_all(const std::string & data, int timeout_ms)
{
  if (fd_ < 0) { error_ = "port not open"; return false; }
  std::size_t done = 0;
  while (done < data.size()) {
    const ssize_t w = ::write(fd_, data.data() + done, data.size() - done);
    if (w > 0) { done += static_cast<std::size_t>(w); continue; }
    if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      error_ = std::strerror(errno);
      return false;
    }
    pollfd p{fd_, POLLOUT, 0};           // OS buffer full: wait a little for room
    if (::poll(&p, 1, timeout_ms) <= 0) { error_ = "write timed out"; return false; }
  }
  return true;
}

}  // namespace mosh_b_hardware
