// 中文导读（camera）：后台采集 USB 相机最新帧并附带采集时间戳。
// 相机接口：后台线程采集，read_frame 等待并取走最新一帧，try_read_frame 非阻塞取帧；
// 帧携带 Linux V4L2 缓冲时间戳（可用时）或主机单调时钟接收时间。
#pragma once

#include <chrono>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <opencv2/videoio.hpp>

namespace io {

class Camera {
 public:
  enum class Output { Bgr, Gray };
  struct Frame {
    cv::Mat image;
    // 采集时刻：Linux 上优先取 V4L2 缓冲区的单调时间戳
    // （V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC，与 steady_clock 同为内核 CLOCK_MONOTONIC）；
    // 驱动未提供单调时间戳或非 Linux 平台时，为 read 返回后的主机
    // steady_clock::now()。无论来源如何，都可与 steady_clock 直接比较、相减。
    // 字段名 received_at 保持不变，以免破坏既有调用方。
    std::chrono::steady_clock::time_point received_at;
  };

  // mjpg_fps > 0 时要求指定的 MJPG 帧率，默认沿用设备帧率并允许 YUYV。
  Camera(const std::string &device, int width, int height, int rotation_deg = 0, int mjpg_fps = 0,
         Output output = Output::Bgr);
  ~Camera();

  cv::Mat read();
  Frame read_frame();
  // 不等待：有待处理的最新帧则取走并返回，否则返回 std::nullopt。
  // 后台采集异常仍在此重新抛出；相机已停止时抛出异常。
  std::optional<Frame> try_read_frame();

 private:
  void capture();

  struct Impl;
  std::unique_ptr<Impl> impl_;
  cv::Size size_;
  int rotation_deg_;
  Output output_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<Frame> pending_;
  std::exception_ptr error_;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace io
