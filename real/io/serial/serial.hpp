// 中文导读（serial）：UART 读写、后台收包和 AK 帧校验解码。
// 串口对外接口：Serial 管理后台接收、数据队列和发送；RxPacket/TxPacket 是双方约定的业务字段。
#pragma once

#include "io/serial/protocol.hpp"
#include "tools/thread_safe_queue.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <mutex>
#include <atomic>
#include <thread>
#include <vector>

namespace io {

// 发送包的业务接口仍是浮点 SI 单位，send() 统一转换为 int16。
struct TxPacket {
  // Linear velocity in the flight controller's world axes after alignment.
  float vx;
  float vy;
  float vz;
  // Absolute heading in the same world frame, radians, positive about +Z.
  float yaw_rad = 0.0f;
  std::uint8_t request_flags = 0;
};

struct ImuData {
  // Sensor sample time mapped to the same monotonic clock as camera capture.
  std::int64_t timestamp_ns;
  // Both vectors are expressed in the calibrated IMU frame.
  std::array<double, 3> angular_velocity_rad_s;
  std::array<double, 3> specific_force_m_s2;
};

class Serial {
 public:
  struct Input {
    std::array<std::uint8_t, 512> bytes{};
    std::size_t size{};
  };

  struct ImuBatch {
    std::int64_t received_at_ns;
    std::vector<RxPacket> packets;
  };

  enum class ReceiveMode { imu, raw };
  // 协议版本默认 v2；旧飞控固件可显式传入 ProtocolVersion::v1。
  Serial(const std::string &device, int baud = 115200, ReceiveMode mode = ReceiveMode::imu,
    ProtocolVersion version = ProtocolVersion::v2);
  ~Serial();
  Serial(const Serial &) = delete;
  Serial &operator=(const Serial &) = delete;

  // A read returns available bytes, which can span protocol packet boundaries.
  Input read() const;
  ImuBatch read_imu();
  ImuBatch read_imu_for(std::chrono::milliseconds timeout);
  void send(const TxPacket &packet);

 private:
  void write(const std::uint8_t *bytes, std::size_t size) const;
  Input read_bytes() const;
  void receive();

  int fd_;
  ReceiveMode mode_;
  ProtocolVersion version_;
  std::atomic<bool> stopping_{false};
  tools::ThreadSafeQueue<ImuBatch> pending_batches_{500};
  std::mutex send_mutex_;
  std::thread receiver_;
};

}  // namespace io
