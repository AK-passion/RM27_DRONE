// 相机接口：后台线程采集，read_frame 等待并取走最新一帧；帧携带主机单调时钟时间。
#pragma once

#include <chrono>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <opencv2/videoio.hpp>

namespace io {

class Camera {
 public:
  struct Frame {
    cv::Mat image;
    // Software receipt time, recorded after VideoCapture::read returns.
    std::chrono::steady_clock::time_point received_at;
  };

  Camera(const std::string &device, int width, int height);
  ~Camera();

  cv::Mat read();
  Frame read_frame();

 private:
  void capture();

  cv::VideoCapture camera_;
  cv::Size size_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::optional<Frame> pending_;
  std::exception_ptr error_;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace io
