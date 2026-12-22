// 中文导读（serial）：UART 读写、后台收包和 AK 帧校验解码。
// 串口对外接口：Serial 管理后台接收、数据队列和发送；RxPacket/TxPacket 是双方约定的业务字段。
#pragma once

#include "io/serial/protocol.hpp"
#include "tools/log_timestamp.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/types.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <mutex>
#include <optional>
#include <atomic>
#include <thread>
#include <vector>

namespace YAML { class Node; }

namespace io {

// 空参考只发心跳。定点量化和 CRC 仍由 protocol.hpp 处理。
inline TxPacket make_packet(const std::optional<rm_drone::MotionReference> &reference)
{
  if (!reference) return {};
  const auto &r = *reference;
  return {static_cast<float>(r.vx), static_cast<float>(r.vy), static_cast<float>(r.z),
    static_cast<float>(r.yaw), kAlive | kControl};
}

// TX 记录交给串口的量化前目标。无串口平台只显示参考值。
inline void log_command(const TxPacket &p, bool sent)
{
  std::ostringstream line;
  line << tools::log_timestamp() << std::fixed << std::setprecision(4);
  if (sent) {
    line << "[TX] Alive=" << bool(p.orgpi_flags & kAlive)
         << " Control=" << bool(p.orgpi_flags & kControl);
  } else {
    line << "[REF only]";
  }
  line << " vx=" << p.vx << " vy=" << p.vy << " m/s z=" << p.z << " m yaw=" << p.yaw << " rad";
  std::cout << line.str() + '\n';
}

class Serial {
 public:
  struct Input {
    std::array<std::uint8_t, 512> bytes{};
    std::size_t size{};
  };

  struct FlightStateBatch {
    // 主机 steady_clock 收包时间，与飞控 sample_timestamp_ns 不共用时间基准。
    std::int64_t received_at_ns;
    std::vector<RxPacket> packets;
  };

  enum class ReceiveMode { state, raw };
  explicit Serial(const std::string &config_path);
  // 已加载配置时直接传入 serial 节点。
  explicit Serial(const YAML::Node &serial);
  // 直接指定设备时同时给出波特率。
  Serial(const std::string &device, int baud, ReceiveMode mode = ReceiveMode::state);
  ~Serial();
  Serial(const Serial &) = delete;
  Serial &operator=(const Serial &) = delete;

  // A read returns available bytes, which can span protocol packet boundaries.
  Input read() const;
  FlightStateBatch read_state();
  // 非阻塞取一批反馈。暂无数据时返回空，串口故障仍抛出异常。
  std::optional<FlightStateBatch> try_read_state();
  FlightStateBatch read_state_for(std::chrono::milliseconds timeout);
  // 主循环单消费者接口。与 read_state 系列共用队列，不应交替读取。
  rm_drone::FlightState state();
  void send(const TxPacket &packet);

 private:
  rm_drone::FlightState latest_;
  void write(const std::uint8_t *bytes, std::size_t size) const;
  Input read_bytes() const;
  void receive();

  int fd_;
  ReceiveMode mode_;
  std::atomic<bool> stopping_{false};
  tools::ThreadSafeQueue<FlightStateBatch> pending_batches_{500};
  std::mutex send_mutex_;
  std::thread receiver_;
};

}  // namespace io
