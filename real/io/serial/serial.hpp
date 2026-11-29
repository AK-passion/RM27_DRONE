#pragma once

#include "tools/thread_safe_queue.hpp"

#include <array>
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

struct RxPacket {
  std::array<float, 3> angular_velocity_rad_s;
  std::array<float, 3> specific_force_m_s2;
};

struct TxPacket {
  float vx;
  float vy;
  float vz;
};

struct ImuSample {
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
