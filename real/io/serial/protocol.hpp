// 中文导读（protocol）：串口业务包定义、协议版本和可复用的 AK 帧解码器。
// 本头文件不依赖串口设备/Linux，可在单元测试或其它传输层中直接使用。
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

// Receive protocol versions. v1 is the legacy 25-byte IMU frame; v2 adds a
// version byte plus per-sample sequence and timestamp. The transmit frame is
// still the legacy 13-byte format in both versions.
enum class ProtocolVersion { v1, v2 };

// 线路格式（全部多字节字段均为小端序）：
//
// v2 接收帧，总长 38 字节：
//   偏移  长度  字段
//   0     2     帧头 'A' 'K'
//   2     1     版本字节，固定为 2
//   3     4     sequence（uint32，飞控发送的 IMU 包序号）
//   7     8     sample_timestamp_ns（uint64，采样时刻，纳秒，与主机稳时时钟无关）
//   15    6     IMU 陀螺仪 3 × int16，比例 500 LSB/(rad/s)
//   21    6     IMU 加速度计 3 × int16，比例 100 LSB/(m/s²)
//   27    8     四元数 w,x,y,z 4 × int16，比例 10000 LSB/1
//   35    1     status_flags（uint8）
//   36    2     CRC16，覆盖偏移 0..35 共 36 字节
//
// v1 接收帧，总长 25 字节（没有版本字节）：
//   0..1   帧头 'A' 'K'
//   2..7   陀螺仪 3 × int16
//   8..13  加速度计 3 × int16
//   14..21 四元数 w,x,y,z 4 × int16
//   22     status_flags
//   23..24 CRC16，覆盖偏移 0..22 共 23 字节
//
// CRC16 参数：反射多项式 0x8408、初值 0xffff、无最终异或（见 tools/crc.hpp）。
// 飞控固件必须严格按上述偏移和比例编码；修改任何字段时主控与固件需同步升级。
inline constexpr std::size_t kProtocolV1FrameSize = 25;
inline constexpr std::size_t kProtocolV2FrameSize = 38;
inline constexpr std::uint8_t kProtocolV2VersionByte = 2;

// 定点数比例沿用 v1，业务接口仍使用 SI 单位的浮点数。
inline constexpr float kImuGyroScale = 500.0f;
inline constexpr float kImuAccelScale = 100.0f;
inline constexpr float kImuQuaternionScale = 10000.0f;

inline ProtocolVersion protocol_version_from_int(int value)
{
  switch (value) {
    case 1: return ProtocolVersion::v1;
    case 2: return ProtocolVersion::v2;
    default: throw std::invalid_argument("Unsupported serial protocol_version (expected 1 or 2)");
  }
}

enum FlightStatus : std::uint8_t {
  kFlightReady = 1u << 0,
  kAirborne = 1u << 1,
  kLanded = 1u << 2,
  kFlightFault = 1u << 3,
  kAttitudeValid = 1u << 4,
};

enum FlightRequest : std::uint8_t {
  kVelocityValid = 1u << 0,
  kYawValid = 1u << 1,
  kTakeoffRequest = 1u << 2,
  kLandRequest = 1u << 3,
};

// 接收包解码后的业务数据，浮点 SI 单位；线路采用 int16 定点数。
struct RxPacket {
  std::array<float, 3> angular_velocity_rad_s;
  std::array<float, 3> specific_force_m_s2;
  // Active rotation from FLU body to the flight controller's Z-up world frame.
  std::array<float, 4> world_from_body_wxyz;
  std::uint8_t status_flags;
  // v2 才有；v1 解码时保持 0，不伪造采样时刻或序号。
  std::int64_t sample_timestamp_ns{0};
  std::uint32_t sequence{0};
};

// 有状态接收解码器，可在多次 feed() 之间保留半包状态。构造时选择协议版本：
// v1 只接受 25 字节旧帧，v2 只接受带版本字节 2 的 38 字节帧。两者都先校验 CRC
// 再产出数据；v2 还会显式拒绝完整合法的 v1 帧，避免误解析旧固件数据。
class RxDecoder {
 public:
  explicit RxDecoder(ProtocolVersion version = ProtocolVersion::v2) : version_(version) {}

  ProtocolVersion version() const { return version_; }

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
      if (version_ == ProtocolVersion::v2 && used_ == 2 && byte != kProtocolV2VersionByte) {
        // 帧头后第三字节不是 v2 版本号：不是 v2 帧，重新同步。
        used_ = byte == kPacketHeader[0] ? 1 : 0;
        if (used_ == 1) bytes_[0] = byte;
        continue;
      }
      bytes_[used_++] = byte;
      if (version_ == ProtocolVersion::v2 && used_ == kProtocolV1FrameSize) {
        // 前 25 字节若本身就是一帧合法 v1 数据（包括偏移 2 恰好等于 2 的情况），
        // 按 v1 帧处理并丢弃，避免把 v1 帧连同后续字节误当成 v2 帧。
        const std::size_t v1_crc_offset = kProtocolV1FrameSize - 2;
        if (tools::crc16(bytes_.data(), v1_crc_offset) ==
            read_le<std::uint16_t>(v1_crc_offset)) {
          resync();
          continue;
        }
      }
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
    return version_ == ProtocolVersion::v1 ? kProtocolV1FrameSize : kProtocolV2FrameSize;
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
    std::size_t gyro_offset = 2;
    if (version_ == ProtocolVersion::v2) {
      packet.sequence = read_le<std::uint32_t>(3);
      packet.sample_timestamp_ns = static_cast<std::int64_t>(read_le<std::uint64_t>(7));
      gyro_offset = 15;
    }
    const std::size_t accel_offset = gyro_offset + 6;
    const std::size_t quaternion_offset = accel_offset + 6;
    const std::size_t status_offset = quaternion_offset + 8;

    for (std::size_t axis = 0; axis < 3; ++axis) {
      packet.angular_velocity_rad_s[axis] = read_i16(gyro_offset + 2 * axis) / kImuGyroScale;
      packet.specific_force_m_s2[axis] = read_i16(accel_offset + 2 * axis) / kImuAccelScale;
    }
    packet.status_flags = bytes_[status_offset];
    const bool attitude_valid = (packet.status_flags & kAttitudeValid) != 0;
    double quaternion_norm_squared = 0.0;
    if (attitude_valid) {
      for (std::size_t axis = 0; axis < packet.world_from_body_wxyz.size(); ++axis) {
        const float component = read_i16(quaternion_offset + 2 * axis) / kImuQuaternionScale;
        packet.world_from_body_wxyz[axis] = component;
        quaternion_norm_squared += static_cast<double>(component) * component;
      }
    }
    if (!attitude_valid || !std::isfinite(quaternion_norm_squared) ||
        std::abs(quaternion_norm_squared - 1.0) > 0.02) {
      packet.world_from_body_wxyz.fill(0.0f);
      packet.status_flags &= static_cast<std::uint8_t>(~kAttitudeValid);
    }
    return packet;
  }

  // 校验失败后丢弃当前帧头，在已缓冲字节内寻找下一个可能的帧头。
  // v2 还会检查候选帧的版本字节；只剩两字节时先保留，等下一块数据再判断。
  void resync()
  {
    const std::size_t n = used_;
    for (std::size_t i = 1; i + 1 < n; ++i) {
      if (bytes_[i] != kPacketHeader[0] || bytes_[i + 1] != kPacketHeader[1]) continue;
      if (version_ == ProtocolVersion::v2 && i + 2 < n &&
          bytes_[i + 2] != kProtocolV2VersionByte) continue;
      std::copy(bytes_.begin() + i, bytes_.begin() + n, bytes_.begin());
      used_ = n - i;
      return;
    }
    used_ = bytes_[n - 1] == kPacketHeader[0] ? 1 : 0;
  }

  std::array<std::uint8_t, kProtocolV2FrameSize> bytes_{};
  std::size_t used_ = 0;
  ProtocolVersion version_;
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

// 把业务字段编码成线路帧（v1 或 v2），主要供测试、回环和诊断使用。
// 超出 int16 范围的值会被钳制，非有限浮点值编码为 0；CRC 覆盖范围与解码器一致。
inline std::vector<std::uint8_t> encode_rx_frame(const RxPacket &packet,
  ProtocolVersion version = ProtocolVersion::v2)
{
  using namespace protocol_detail;
  std::vector<std::uint8_t> frame;
  frame.reserve(version == ProtocolVersion::v1 ? kProtocolV1FrameSize : kProtocolV2FrameSize);
  frame.push_back(kPacketHeader[0]);
  frame.push_back(kPacketHeader[1]);
  if (version == ProtocolVersion::v2) {
    frame.push_back(kProtocolV2VersionByte);
    write_le(frame, packet.sequence, 4);
    write_le(frame, static_cast<std::uint64_t>(packet.sample_timestamp_ns), 8);
  }
  for (float component : packet.angular_velocity_rad_s) {
    write_le(frame, static_cast<std::uint16_t>(quantize(component, kImuGyroScale)), 2);
  }
  for (float component : packet.specific_force_m_s2) {
    write_le(frame, static_cast<std::uint16_t>(quantize(component, kImuAccelScale)), 2);
  }
  for (float component : packet.world_from_body_wxyz) {
    write_le(frame, static_cast<std::uint16_t>(quantize(component, kImuQuaternionScale)), 2);
  }
  frame.push_back(packet.status_flags);
  const auto crc = tools::crc16(frame.data(), frame.size());
  write_le(frame, crc, 2);
  return frame;
}

}  // namespace io
