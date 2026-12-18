#pragma once

#include "tools/crc.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace io {

// Shared UART frame header for both receive and transmit.
inline constexpr std::array<std::uint8_t, 2> kPacketHeader{'A', 'K'};

// Fixed little-endian AK frames. CRC16 (0x8408, init 0xffff, no final XOR).
// RX: 0..1 AK, 2..9 uint64 sample time (ns), 10..15 NED velocity (mm/s),
// 16..17 NED z (mm), 18..25 FRD to NED quaternion (wxyz x 10000),
// 26 px4_flags, 27..28 CRC over bytes 0..26.
// TX: 0..1 AK, 2..5 NED vx/vy (mm/s), 6..7 NED z (mm), 8..9 yaw (rad x 10000),
// 10 orgpi_flags, 11..12 CRC over bytes 0..10. All scaled fields are int16.
inline constexpr std::size_t kRxFrameSize = 29;
inline constexpr std::size_t kTxFrameSize = 13;
inline constexpr float kVelocityScale = 1000.0f;
inline constexpr float kPositionScale = 1000.0f;
inline constexpr float kQuaternionScale = 10000.0f;
inline constexpr float kYawScale = 10000.0f;

// bit 2～7 保留，发送时置零。是否执行运动指令由电控决定。
enum FlightRequest : std::uint8_t {
  kAlive = 1u << 0,    // 上位机程序存活
  kControl = 1u << 1,  // 上位机声明运动目标有效
};

// 接收包解码后的业务数据，浮点 SI 单位；线路采用 int16 定点数。
struct RxPacket {
  std::array<float, 3> velocity_ned_m_s{};
  float position_z_ned_m{0.0f};  // Down positive.
  std::array<float, 4> ned_from_body_wxyz{};  // FRD to NED.
  std::uint8_t px4_flags{0};  // 全部保留，电控暂填 0，接收端原样保留。
  std::int64_t sample_timestamp_ns{0};
};

class RxDecoder {
 public:
  RxDecoder() = default;

  // 输入任意长度的字节块，返回本次完整解出的所有包。帧可以跨块拆分，
  // 校验失败或帧头被破坏时会在已缓冲字节中重新搜索下一个 'A','K'。
  std::vector<RxPacket> feed(const std::uint8_t *data, std::size_t size)
  {
    std::vector<RxPacket> decoded;
    for (std::size_t i = 0; i < size; ++i) {
      const std::uint8_t byte = data[i];
      if (used_ == 0) {
        if (byte != kPacketHeader[0]) continue;
        bytes_[used_++] = byte;
        continue;
      }
      if (used_ == 1) {
        if (byte == kPacketHeader[1]) {
          bytes_[used_++] = byte;
        } else {
          // 保留可能的新帧头 'A'，其余情况重新开始。
          used_ = byte == kPacketHeader[0] ? 1 : 0;
          if (used_ == 1) bytes_[0] = byte;
        }
        continue;
      }
      bytes_[used_++] = byte;
      if (used_ != frame_size()) continue;

      const std::size_t crc_offset = frame_size() - 2;
      if (tools::crc16(bytes_.data(), crc_offset) != read_le<std::uint16_t>(crc_offset)) {
        resync();
        continue;
      }
      decoded.push_back(decode_frame());
      used_ = 0;
    }
    return decoded;
  }

 private:
  std::size_t frame_size() const
  {
    return kRxFrameSize;
  }

  template<typename UInt>
  UInt read_le(std::size_t offset) const
  {
    UInt value = 0;
    for (std::size_t i = 0; i < sizeof(UInt); ++i) {
      value |= static_cast<UInt>(bytes_[offset + i]) << (8 * i);
    }
    return value;
  }

  // 按小端序读取有符号 16 位补码，显式扩展符号，避免依赖主机字节序。
  std::int32_t read_i16(std::size_t offset) const
  {
    const auto bits = read_le<std::uint16_t>(offset);
    return bits < 0x8000u ? static_cast<std::int32_t>(bits) :
      static_cast<std::int32_t>(bits) - 0x10000;
  }

  RxPacket decode_frame() const
  {
    RxPacket packet{};
    packet.sample_timestamp_ns = static_cast<std::int64_t>(read_le<std::uint64_t>(2));
    for (std::size_t axis = 0; axis < 3; ++axis) {
      packet.velocity_ned_m_s[axis] = read_i16(10 + 2 * axis) / kVelocityScale;
    }
    packet.position_z_ned_m = read_i16(16) / kPositionScale;
    packet.px4_flags = bytes_[26];
    for (std::size_t axis = 0; axis < packet.ned_from_body_wxyz.size(); ++axis) {
      packet.ned_from_body_wxyz[axis] = read_i16(18 + 2 * axis) / kQuaternionScale;
    }
    return packet;
  }

  // 校验失败后丢弃当前帧头，在已缓冲字节内寻找下一个可能的帧头。
  void resync()
  {
    const std::size_t n = used_;
    for (std::size_t i = 1; i + 1 < n; ++i) {
      if (bytes_[i] != kPacketHeader[0] || bytes_[i + 1] != kPacketHeader[1]) continue;
      std::copy(bytes_.begin() + i, bytes_.begin() + n, bytes_.begin());
      used_ = n - i;
      return;
    }
    if (bytes_[n - 1] == kPacketHeader[0]) {
      bytes_[0] = bytes_[n - 1];
      used_ = 1;
    } else {
      used_ = 0;
    }
  }

  std::array<std::uint8_t, kRxFrameSize> bytes_{};
  std::size_t used_ = 0;
};

namespace protocol_detail {

inline std::int16_t quantize(float value, float scale)
{
  if (!std::isfinite(value)) return 0;
  const double scaled = std::round(static_cast<double>(value) * scale);
  if (scaled <= static_cast<double>(std::numeric_limits<std::int16_t>::min()))
    return std::numeric_limits<std::int16_t>::min();
  if (scaled >= static_cast<double>(std::numeric_limits<std::int16_t>::max()))
    return std::numeric_limits<std::int16_t>::max();
  return static_cast<std::int16_t>(scaled);
}

inline void write_le(std::vector<std::uint8_t> &out, std::uint64_t value, std::size_t bytes)
{
  for (std::size_t i = 0; i < bytes; ++i) {
    out.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xffu));
  }
}

}  // namespace protocol_detail

// Loopback and diagnostics only. Non-finite values become zero.
inline std::vector<std::uint8_t> encode_rx_frame(const RxPacket &packet)
{
  using namespace protocol_detail;
  std::vector<std::uint8_t> frame;
  frame.reserve(kRxFrameSize);
  frame.push_back(kPacketHeader[0]);
  frame.push_back(kPacketHeader[1]);
  write_le(frame, static_cast<std::uint64_t>(packet.sample_timestamp_ns), 8);
  for (float component : packet.velocity_ned_m_s) {
    write_le(frame, static_cast<std::uint16_t>(quantize(component, kVelocityScale)), 2);
  }
  write_le(frame, static_cast<std::uint16_t>(quantize(packet.position_z_ned_m, kPositionScale)), 2);
  for (float component : packet.ned_from_body_wxyz) {
    write_le(frame, static_cast<std::uint16_t>(quantize(component, kQuaternionScale)), 2);
  }
  frame.push_back(packet.px4_flags);
  const auto crc = tools::crc16(frame.data(), frame.size());
  write_le(frame, crc, 2);
  return frame;
}

// Local NED setpoints in m/s, m and radians.
struct TxPacket {
  float vx{};
  float vy{};
  float z{};
  float yaw{};
  std::uint8_t orgpi_flags{kAlive};
};

inline std::array<std::uint8_t, kTxFrameSize> encode_tx_frame(const TxPacket &packet)
{
  std::array<std::uint8_t, kTxFrameSize> frame{};
  std::copy(kPacketHeader.begin(), kPacketHeader.end(), frame.begin());
  std::size_t offset = kPacketHeader.size();
  const auto put_u16 = [&](std::uint16_t bits) {
    frame[offset++] = static_cast<std::uint8_t>(bits);
    frame[offset++] = static_cast<std::uint8_t>(bits >> 8);
  };
  const auto put_target = [&](float value, float scale) {
    if (!std::isfinite(value)) throw std::invalid_argument("Non-finite setpoint");
    const double encoded = std::round(static_cast<double>(value) * scale);
    if (encoded < std::numeric_limits<std::int16_t>::min() ||
        encoded > std::numeric_limits<std::int16_t>::max()) {
      throw std::out_of_range("Setpoint outside int16 wire range");
    }
    put_u16(static_cast<std::int16_t>(encoded));
  };
  put_target(packet.vx, kVelocityScale);
  put_target(packet.vy, kVelocityScale);
  put_target(packet.z, kPositionScale);
  put_target(packet.yaw, kYawScale);
  frame[offset++] = packet.orgpi_flags & (kAlive | kControl);
  put_u16(tools::crc16(frame.data(), offset));
  return frame;
}

}  // namespace io
