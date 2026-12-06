// 中文导读（camera）：后台采集 USB 相机最新帧并附带主机接收时间。
// 采集实现：只保留最新帧以限制延迟，采集线程的异常在读取端重新抛出。
#include "io/camera/camera.hpp"

#include <stdexcept>
#include <utility>

namespace io {

Camera::Camera(const std::string &device, int width, int height, int rotation_deg)
    : camera_(device, cv::CAP_V4L2), size_(width, height), rotation_deg_(rotation_deg)
{
  if (rotation_deg_ != 0 && rotation_deg_ != 180) {
    throw std::invalid_argument("Camera rotation_deg must be 0 or 180");
  }
  if (!camera_.isOpened()) {
    throw std::runtime_error("Cannot open USB camera: " + device);
  }
  camera_.set(cv::CAP_PROP_FRAME_WIDTH, width);
  camera_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
  worker_ = std::thread(&Camera::capture, this);
}

Camera::~Camera()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  ready_.notify_all();
  worker_.join();
}

void Camera::capture()
{
  try {
    while (true) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_) return;
      }

      cv::Mat image;
      if (!camera_.read(image) || image.empty()) {
        throw std::runtime_error("Camera frame read failed");
      }
      // 记录主机读帧结束时刻，实际曝光时刻还受相机和驱动延迟影响。
      const auto received_at = std::chrono::steady_clock::now();
      if (image.size() != size_) {
        throw std::runtime_error("Capture size differs from calibration size");
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
        // 用最新帧替换待处理帧，限制消费者处理落后时的积压。
        pending_ = Frame{std::move(image), received_at};
      }
      ready_.notify_one();
    }
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      error_ = std::current_exception();
    }
    ready_.notify_all();
  }
}

Camera::Frame Camera::read_frame()
{
  std::unique_lock<std::mutex> lock(mutex_);
  ready_.wait(lock, [this] { return pending_ || error_ || stopping_; });
  // 将后台线程的采集异常传回主处理线程。
  if (error_) std::rethrow_exception(error_);
  if (stopping_) throw std::runtime_error("Camera stopped");
  auto frame = std::move(*pending_);
  pending_.reset();
  // 释放队列锁后只旋转实际消费帧，时间戳保留原采集时刻。
  lock.unlock();
  if (rotation_deg_ == 180) cv::rotate(frame.image, frame.image, cv::ROTATE_180);
  return frame;
}

cv::Mat Camera::read()
{
  return read_frame().image;
}

}  // namespace io
