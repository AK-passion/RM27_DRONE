// 中文导读（serial）：UART 读写、后台收包和 AK 帧校验解码。
// 串口对外接口：Serial 管理后台接收、数据队列和发送；RxPacket/TxPacket 是双方约定的业务字段。
#pragma once

#include "io/serial/flight_state.hpp"
#include "io/serial/protocol.hpp"
#include "tools/thread_safe_queue.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace YAML { class Node; }
namespace planning { struct MotionReference; }

namespace io {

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
  // 可选回调在调用线程按顺序访问每个有效样本，包括同批次中间包。
  FlightState state(const std::function<void(const FlightState &)> &on_sample = {});
  // 原始接口供独立串口诊断使用，不向 CSV 混入控制日志。
  void send(const TxPacket &packet);
  // 跟随程序专用。空参考只发送 Alive，退出时发送全零标志。
  void send_reference(const std::optional<planning::MotionReference> &reference);
  void send_shutdown();

 private:
  FlightState latest_;
  void send_logged(const TxPacket &packet);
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
