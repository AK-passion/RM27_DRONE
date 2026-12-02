// 采集实现：只保留最新帧以限制延迟，采集线程的异常在读取端重新抛出。
#include "io/camera/camera.hpp"

#include <stdexcept>
#include <utility>

namespace io {

Camera::Camera(const std::string &device, int width, int height)
    : camera_(device, cv::CAP_V4L2), size_(width, height)
{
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
      const auto received_at = std::chrono::steady_clock::now();
      if (image.size() != size_) {
        throw std::runtime_error("Capture size differs from calibration size");
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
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
  if (error_) std::rethrow_exception(error_);
  if (stopping_) throw std::runtime_error("Camera stopped");
  auto frame = std::move(*pending_);
  pending_.reset();
  return frame;
}

cv::Mat Camera::read()
{
  return read_frame().image;
}

}  // namespace io
