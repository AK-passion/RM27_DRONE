// 中文导读（serial）：UART 读写、后台收包和 AK 帧校验解码。
#include "io/serial/serial.hpp"
#include "tasks/planning/planner.hpp"
#include "tools/logger.hpp"
#include "tools/math_utils.hpp"

#include "tools/config.hpp"
#include <cmath>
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

// 姿态和速度取自同一包。无效包不覆盖差分所需的上一次合法采样。
bool update_state(FlightState &state, const RxPacket &packet)
{
  const auto &q = packet.ned_from_body_wxyz;
  Eigen::Quaterniond attitude(q[0], q[1], q[2], q[3]);
  if (!attitude.coeffs().allFinite() || std::abs(attitude.squaredNorm() - 1) > 0.02 ||
      packet.sample_timestamp_ns <= state.sample_timestamp_ns) return false;
  attitude.normalize();
  const Eigen::Vector3d forward = attitude * Eigen::Vector3d::UnitX();
  if (forward.head<2>().norm() < 1e-6) return false;

  const double yaw = std::atan2(forward.y(), forward.x());
  const double dt = (packet.sample_timestamp_ns - state.sample_timestamp_ns) * 1e-9;
  state.yaw_rate = state.sample_timestamp_ns && dt <= 0.1 ?
    std::remainder(yaw - state.yaw, rm_drone::kTwoPi) / dt : 0;
  state.yaw = yaw;
  state.ned_from_frd = attitude;
  state.sample_timestamp_ns = packet.sample_timestamp_ns;
  state.z = packet.position_z_ned_m;
  for (int i = 0; i < 3; ++i) state.velocity[i] = packet.velocity_ned_m_s[i];
  return true;
}

}  // namespace

Serial::Serial(const std::string &config_path)
  : Serial(tools::load(config_path)["serial"])
{
}

Serial::Serial(const YAML::Node &serial)
  : Serial(tools::read<std::string>(serial, "device"), tools::read<int>(serial, "baud"))
{
}

FlightState Serial::state(const std::function<void(const FlightState &)> &on_sample)
{
  bool lost = false;
  while (auto batch = try_read_state()) {
    const auto received = FlightState::TimePoint(std::chrono::duration_cast<FlightState::TimePoint::duration>(
      std::chrono::nanoseconds(batch->received_at_ns)));
    for (const auto &packet : batch->packets) {
      latest_.valid = update_state(latest_, packet);
      latest_.received = received;
      if (latest_.valid && on_sample) on_sample(latest_);
      lost |= !latest_.valid;
    }
  }
  // 同轮先坏后好也只撤销一轮，下一轮可用已缓存的最新合法包。
  auto result = latest_;
  result.valid = !lost && result.fresh(std::chrono::steady_clock::now());
  return result;
}

Serial::Serial(const std::string &device, int baud, ReceiveMode mode)
    : fd_(::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC)), mode_(mode)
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
    if (mode_ == ReceiveMode::state) receiver_ = std::thread(&Serial::receive, this);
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
  RxDecoder decoder;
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
      // 同批数据共用主机收包时间；每个包另有自己的 sample_timestamp_ns。
      pending_batches_.push(FlightStateBatch{ns, std::move(packets)});
    }
  } catch (...) {
    pending_batches_.close(std::current_exception());
  }
}

Serial::FlightStateBatch Serial::read_state()
{
  if (mode_ != ReceiveMode::state) throw std::logic_error("State read requires decoded mode");
  auto batch = pending_batches_.pop();
  if (!batch) throw std::runtime_error("UART receiver stopped");
  return std::move(*batch);
}

std::optional<Serial::FlightStateBatch> Serial::try_read_state()
{
  if (mode_ != ReceiveMode::state) throw std::logic_error("State read requires decoded mode");
  return pending_batches_.pop_for(std::chrono::milliseconds(0));
}

Serial::FlightStateBatch Serial::read_state_for(std::chrono::milliseconds timeout)
{
  if (mode_ != ReceiveMode::state) throw std::logic_error("State read requires decoded mode");
  auto batch = pending_batches_.pop_for(timeout);
  if (!batch) throw std::runtime_error("No valid state packet before timeout");
  return std::move(*batch);
}

void Serial::send_reference(const std::optional<planning::MotionReference> &reference)
{
  TxPacket packet;  // 默认 Alive=1、Control=0，无效参考不会沿用旧指令
  if (reference) {
    packet.vx = static_cast<float>(reference->vx);
    packet.vy = static_cast<float>(reference->vy);
    packet.z = static_cast<float>(reference->z);
    packet.yaw = static_cast<float>(reference->yaw);
    packet.orgpi_flags |= kControl;
  }
  send_logged(packet);
}

void Serial::send_shutdown()
{
  send_logged(TxPacket{0, 0, 0, 0, 0});
}

void Serial::send_logged(const TxPacket &packet)
{
  send(packet);
  tools::log(std::cout, "[TX] Alive=", bool(packet.orgpi_flags & kAlive),
    " Control=", bool(packet.orgpi_flags & kControl),
    tools::motion_fields(packet.vx, packet.vy, packet.z, packet.yaw));
}

void Serial::send(const TxPacket &packet)
{
  const auto frame = encode_tx_frame(packet);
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
