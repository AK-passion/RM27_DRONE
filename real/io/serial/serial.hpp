// 中文导读（serial）：UART 读写、后台收包和 AK 帧校验解码。
// 串口对外接口：Serial 管理后台接收、数据队列和发送；RxPacket/TxPacket 是双方约定的业务字段。
#pragma once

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

// Shared UART frame header for both receive and transmit.
inline constexpr std::array<std::uint8_t, 2> kPacketHeader{'A', 'K'};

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
};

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
  Serial(const std::string &device, int baud = 115200, ReceiveMode mode = ReceiveMode::imu);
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
  std::atomic<bool> stopping_{false};
  tools::ThreadSafeQueue<ImuBatch> pending_batches_{500};
  std::mutex send_mutex_;
  std::thread receiver_;
};

}  // namespace io
