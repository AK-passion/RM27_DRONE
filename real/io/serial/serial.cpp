// 中文导读（serial）：UART 读写、后台收包和 AK 帧校验解码。
// 串口实现：字节流先按 AK 帧头和 CRC16 校验再解码，发送端显式编码各字段。
#include "io/serial/serial.hpp"

#include "tools/crc.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cerrno>
#include <chrono>
#include <exception>
#include <utility>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <termios.h>
#include <unistd.h>

namespace io {
namespace {

// 定点数编码仅用于线路传输，业务接口仍使用 SI 单位的浮点数。
constexpr double kCommandScale = 1000.0;  // 速度 (m/s) 和航向 (rad)

[[noreturn]] void fail(const char *message)
{
  throw std::system_error(errno, std::generic_category(), message);
}

speed_t baud_rate(int baud)
{
  switch (baud) {
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("Unsupported serial baud rate");
  }
}

}  // namespace

Serial::Serial(const std::string &device, int baud, ReceiveMode mode, ProtocolVersion version)
    : fd_(::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC)), mode_(mode), version_(version)
{
  if (fd_ < 0) fail("Open UART");
  try {
    termios options{};
    if (tcgetattr(fd_, &options) < 0) fail("Read serial settings");
    cfmakeraw(&options);
    options.c_cflag &= ~(CRTSCTS | CSTOPB | PARENB | CSIZE);
    options.c_cflag |= CS8 | CLOCAL | CREAD;
    options.c_cc[VMIN] = 1;
    options.c_cc[VTIME] = 0;
    const auto speed = baud_rate(baud);
    if (cfsetispeed(&options, speed) < 0 || cfsetospeed(&options, speed) < 0 ||
        tcsetattr(fd_, TCSANOW, &options) < 0) fail("Configure serial port");
    if (mode_ == ReceiveMode::imu) receiver_ = std::thread(&Serial::receive, this);
  } catch (...) {
    ::close(fd_);
    throw;
  }
}

Serial::~Serial()
{
  stopping_ = true;
  pending_batches_.close();
  if (receiver_.joinable()) receiver_.join();
  ::close(fd_);
}

Serial::Input Serial::read() const
{
  if (mode_ != ReceiveMode::raw) throw std::logic_error("Raw read requires raw mode");
  return read_bytes();
}

Serial::Input Serial::read_bytes() const
{
  Input input;
  ssize_t count;
  do {
    count = ::read(fd_, input.bytes.data(), input.bytes.size());
  } while (count < 0 && errno == EINTR);
  if (count < 0) fail("Read UART");
  if (count == 0) throw std::runtime_error("UART disconnected");
  input.size = static_cast<std::size_t>(count);
  return input;
}

void Serial::receive()
{
  // 解码器跨 read 调用保留半包状态，支持分包和连续多个包。
  RxDecoder decoder(version_);
  try {
    while (!stopping_) {
      pollfd port{fd_, POLLIN, 0};
      const int result = ::poll(&port, 1, 100);
      if (result < 0) {
        if (errno == EINTR) continue;
        fail("Poll UART");
      }
      if (stopping_ || result == 0) continue;
      if (port.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        throw std::runtime_error("UART disconnected");
      }
      if (!(port.revents & POLLIN)) continue;
      const auto chunk = read_bytes();
      const auto received_at = std::chrono::steady_clock::now();
      auto packets = decoder.feed(chunk.bytes.data(), chunk.size);
      if (packets.empty()) continue;

      const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        received_at.time_since_epoch()).count();
      // 同批数据共用主机收包时间；v2 每个包另有自己的 sample_timestamp_ns。
      pending_batches_.push(ImuBatch{ns, std::move(packets)});
    }
  } catch (...) {
    pending_batches_.close(std::current_exception());
  }
}

Serial::ImuBatch Serial::read_imu()
{
  if (mode_ != ReceiveMode::imu) throw std::logic_error("IMU read requires IMU mode");
  auto batch = pending_batches_.pop();
  if (!batch) throw std::runtime_error("UART receiver stopped");
  return std::move(*batch);
}

Serial::ImuBatch Serial::read_imu_for(std::chrono::milliseconds timeout)
{
  if (mode_ != ReceiveMode::imu) throw std::logic_error("IMU read requires IMU mode");
  auto batch = pending_batches_.pop_for(timeout);
  if (!batch) throw std::runtime_error("No valid IMU packet before timeout");
  return std::move(*batch);
}

void Serial::send(const TxPacket &packet)
{
  if ((packet.request_flags & (kTakeoffRequest | kLandRequest)) ==
      (kTakeoffRequest | kLandRequest)) {
    throw std::invalid_argument("Takeoff and land requests are mutually exclusive");
  }
  const std::array<float, 4> targets{packet.vx, packet.vy, packet.vz, packet.yaw_rad};
  // AK + velocity/yaw 4 x i16 + request u8 + CRC16.
  std::array<std::uint8_t, 13> frame{};
  std::copy(kPacketHeader.begin(), kPacketHeader.end(), frame.begin());

  std::size_t offset = kPacketHeader.size();
  for (const float component : targets) {
    if (!std::isfinite(component)) {
      throw std::invalid_argument("Velocity and yaw targets must be finite");
    }
    // 四舍五入到最近的定点数；超出范围直接拒绝，禁止整数回绕。
    const double encoded = std::round(static_cast<double>(component) * kCommandScale);
    if (encoded < std::numeric_limits<std::int16_t>::min() ||
        encoded > std::numeric_limits<std::int16_t>::max()) {
      throw std::out_of_range("Velocity or yaw outside int16 wire range");
    }
    const auto bits = static_cast<std::uint16_t>(static_cast<std::int16_t>(encoded));
    frame[offset++] = static_cast<std::uint8_t>(bits & 0xffu);
    frame[offset++] = static_cast<std::uint8_t>(bits >> 8);
  }

  frame[offset++] = packet.request_flags;
  const auto crc = tools::crc16(frame.data(), offset);
  frame[offset] = static_cast<std::uint8_t>(crc);
  frame[offset + 1] = static_cast<std::uint8_t>(crc >> 8);

  std::lock_guard<std::mutex> lock(send_mutex_);
  write(frame.data(), frame.size());
}

void Serial::write(const std::uint8_t *bytes, std::size_t size) const
{
  while (size > 0) {
    const auto count = ::write(fd_, bytes, size);
    if (count < 0) {
      if (errno == EINTR) continue;
      fail("Write UART");
    }
    if (count == 0) throw std::runtime_error("UART write made no progress");
    bytes += count;
    size -= static_cast<std::size_t>(count);
  }
}

}  // namespace io
