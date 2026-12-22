// 中文导读（camera）：后台采集 USB 相机最新帧并附带采集时间戳。
// Linux 直接使用 V4L2 取帧并读取缓冲时间戳；其他平台退回 OpenCV VideoCapture。
// 采集实现：只保留最新帧以限制延迟，采集线程的异常在读取端重新抛出。
#include "tools/log_timestamp.hpp"
#include "io/camera/camera.hpp"

#include <stdexcept>
#include <utility>
#include <opencv2/imgproc.hpp>

#ifdef __linux__
#include <cerrno>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#else
#include <opencv2/videoio.hpp>
#endif

namespace io {

#ifdef __linux__
namespace {

int xioctl(int fd, unsigned long request, void *argument)
{
  int result;
  do {
    result = ::ioctl(fd, request, argument);
  } while (result == -1 && errno == EINTR);
  return result;
}

[[noreturn]] void throw_errno(int error, const std::string &message)
{
  throw std::runtime_error(message + ": " + std::strerror(error));
}

}  // namespace

// Linux 实现：单平面 V4L2 采集 + mmap 缓冲，帧时间取自驱动缓冲时间戳。
struct Camera::Impl {
  struct Buffer {
    void *data = nullptr;
    std::size_t length = 0;
  };

  int fd = -1;
  std::vector<Buffer> buffers;
  std::uint32_t pixel_format = 0;
  int width = 0;
  int height = 0;
  std::size_t bytes_per_line = 0;
  bool streaming = false;

  Impl(const std::string &device, int requested_width, int requested_height, int mjpg_fps)
  {
    try {
      open(device, requested_width, requested_height, mjpg_fps);
    } catch (...) {
      // 构造失败时析构函数不会运行，先自行释放已占用的资源。
      close();
      throw;
    }
  }

  ~Impl() { close(); }

  Impl(const Impl &) = delete;
  Impl &operator=(const Impl &) = delete;

  void open(const std::string &device, int requested_width, int requested_height, int mjpg_fps)
  {
    fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
      const int error = errno;
      throw_errno(error, "Cannot open USB camera: " + device);
    }

    v4l2_capability capability{};
    if (xioctl(fd, VIDIOC_QUERYCAP, &capability) < 0) {
      const int error = errno;
      throw_errno(error, "Cannot query USB camera capabilities: " + device);
    }
    const std::uint32_t capabilities =
      (capability.capabilities & V4L2_CAP_DEVICE_CAPS) != 0 ?
      capability.device_caps : capability.capabilities;
    if ((capabilities & V4L2_CAP_VIDEO_CAPTURE) == 0 ||
        (capabilities & V4L2_CAP_STREAMING) == 0) {
      throw std::runtime_error(
        "USB camera does not support V4L2 video capture streaming: " + device);
    }

    // 优先 MJPG，其次 YUYV；驱动必须给出请求的格式和分辨率。
    const std::uint32_t candidates[] = {V4L2_PIX_FMT_MJPEG, V4L2_PIX_FMT_YUYV};
    v4l2_format format{};
    bool negotiated = false;
    for (const auto candidate : candidates) {
      if (mjpg_fps && candidate != V4L2_PIX_FMT_MJPEG) break;
      v4l2_format attempt{};
      attempt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      attempt.fmt.pix.width = static_cast<std::uint32_t>(requested_width);
      attempt.fmt.pix.height = static_cast<std::uint32_t>(requested_height);
      attempt.fmt.pix.pixelformat = candidate;
      attempt.fmt.pix.field = V4L2_FIELD_NONE;
      if (xioctl(fd, VIDIOC_S_FMT, &attempt) == 0 &&
          attempt.fmt.pix.pixelformat == candidate &&
          attempt.fmt.pix.width == static_cast<std::uint32_t>(requested_width) &&
          attempt.fmt.pix.height == static_cast<std::uint32_t>(requested_height)) {
        format = attempt;
        negotiated = true;
        break;
      }
    }
    if (!negotiated) {
      throw std::runtime_error(std::string("USB camera does not support ") +
        (mjpg_fps ? "MJPG at " : "MJPG or YUYV at ") +
        std::to_string(requested_width) + "x" + std::to_string(requested_height) + ": " + device);
    }
    pixel_format = format.fmt.pix.pixelformat;
    width = requested_width;
    height = requested_height;
    bytes_per_line = format.fmt.pix.bytesperline;
    if (pixel_format == V4L2_PIX_FMT_YUYV &&
        bytes_per_line < static_cast<std::size_t>(width) * 2) {
      // 个别驱动不填 bytesperline；YUYV 紧密打包时每像素 2 字节。
      bytes_per_line = static_cast<std::size_t>(width) * 2;
    }

    if (mjpg_fps) {
      v4l2_streamparm params{};
      params.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      auto &interval = params.parm.capture.timeperframe;
      interval = {1, static_cast<std::uint32_t>(mjpg_fps)};
      if (xioctl(fd, VIDIOC_S_PARM, &params) < 0 ||
          xioctl(fd, VIDIOC_G_PARM, &params) < 0) {
        throw_errno(errno, "Cannot set or read camera frame rate: " + device);
      }
      if (!interval.numerator ||
          interval.denominator != static_cast<std::uint64_t>(mjpg_fps) * interval.numerator) {
        throw std::runtime_error("Requested MJPG " + std::to_string(mjpg_fps) +
          " fps, driver returned " + std::to_string(interval.denominator) + "/" +
          std::to_string(interval.numerator) + " fps");
      }
    }

    v4l2_requestbuffers request{};
    request.count = 4;
    request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    request.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &request) < 0) {
      const int error = errno;
      throw_errno(error, "Cannot request V4L2 capture buffers: " + device);
    }
    if (request.count < 2) {
      throw std::runtime_error("USB camera returned fewer than two capture buffers: " + device);
    }
    buffers.resize(request.count);
    for (std::uint32_t index = 0; index < request.count; ++index) {
      v4l2_buffer buffer{};
      buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      buffer.memory = V4L2_MEMORY_MMAP;
      buffer.index = index;
      if (xioctl(fd, VIDIOC_QUERYBUF, &buffer) < 0) {
        const int error = errno;
        throw_errno(error, "Cannot query V4L2 capture buffer: " + device);
      }
      buffers[index].length = buffer.length;
      buffers[index].data = ::mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE,
        MAP_SHARED, fd, buffer.m.offset);
      if (buffers[index].data == MAP_FAILED) {
        const int error = errno;
        buffers[index].data = nullptr;
        throw_errno(error, "Cannot map V4L2 capture buffer: " + device);
      }
    }
    for (std::uint32_t index = 0; index < request.count; ++index) queue(index);
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
      const int error = errno;
      throw_errno(error, "Cannot start V4L2 capture stream: " + device);
    }
    streaming = true;
  }

  void queue(std::uint32_t index)
  {
    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    buffer.index = index;
    if (xioctl(fd, VIDIOC_QBUF, &buffer) < 0) {
      const int error = errno;
      throw_errno(error, "Cannot queue V4L2 capture buffer");
    }
  }

  void close()
  {
    if (fd < 0) return;
    if (streaming) {
      int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      xioctl(fd, VIDIOC_STREAMOFF, &type);
      streaming = false;
    }
    for (auto &buffer : buffers) {
      if (buffer.data != nullptr) ::munmap(buffer.data, buffer.length);
      buffer = Buffer{};
    }
    buffers.clear();
    ::close(fd);
    fd = -1;
  }

  std::uint64_t dropped_frames = 0;
  std::chrono::steady_clock::time_point next_warning{};

  // 坏帧仍占用驱动缓冲区。归还后让采集循环重试，不发布图像或更新时间戳。
  bool drop_frame(std::uint32_t index, const char *reason)
  {
    queue(index);
    ++dropped_frames;
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_warning) {
      std::cerr << tools::log_timestamp() << "Camera: skipping bad frame (" << reason << "), total dropped: "
                << dropped_frames << '\n';
      next_warning = now + std::chrono::seconds(2);
    }
    return false;
  }

  // 等待至多 100 ms 取一帧；没有帧（轮询超时或 EAGAIN）返回 false，让调用方检查停止标志。
  bool read(cv::Mat &image, std::chrono::steady_clock::time_point &received_at, Output output)
  {
    pollfd descriptor{};
    descriptor.fd = fd;
    descriptor.events = POLLIN;
    const int ready = ::poll(&descriptor, 1, 100);
    if (ready < 0) {
      const int error = errno;
      if (error == EINTR) return false;
      throw_errno(error, "Cannot poll V4L2 camera");
    }
    if (ready == 0) return false;
    if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      throw std::runtime_error("V4L2 camera poll reported an error");
    }
    if ((descriptor.revents & POLLIN) == 0) return false;

    v4l2_buffer buffer{};
    buffer.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buffer.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_DQBUF, &buffer) < 0) {
      const int error = errno;
      if (error == EAGAIN) return false;
      throw_errno(error, "Cannot dequeue V4L2 capture buffer");
    }
    if (buffer.index >= buffers.size()) {
      throw std::runtime_error("V4L2 camera returned an invalid buffer index");
    }
    const Buffer &captured = buffers[buffer.index];
    // QBUF 可能改写 v4l2_buffer，先复制出时间戳和索引。
    const auto kernel_time = buffer.timestamp;
    const bool monotonic =
      (buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    const std::uint32_t index = buffer.index;

    if (buffer.flags & V4L2_BUF_FLAG_ERROR) return drop_frame(index, "V4L2 error flag");
    if (buffer.bytesused == 0 || buffer.bytesused > captured.length)
      return drop_frame(index, "invalid payload size");

    cv::Mat decoded;
    if (pixel_format == V4L2_PIX_FMT_MJPEG) {
      const cv::Mat encoded(1, static_cast<int>(buffer.bytesused), CV_8UC1, captured.data);
      try {
        decoded = cv::imdecode(encoded, output == Output::Gray ? cv::IMREAD_GRAYSCALE : cv::IMREAD_COLOR);
      } catch (const cv::Exception &error) {
        if (error.code == cv::Error::StsNoMem) throw;
        return drop_frame(index, "MJPEG decode exception");
      }
      if (decoded.empty()) return drop_frame(index, "MJPEG decode failed");
    } else {
      const std::size_t minimum = (static_cast<std::size_t>(height) - 1) * bytes_per_line +
        static_cast<std::size_t>(width) * 2;
      if (buffer.bytesused < minimum) return drop_frame(index, "short YUYV frame");
      const cv::Mat packed(height, width, CV_8UC2, captured.data, bytes_per_line);
      cv::cvtColor(packed, decoded, output == Output::Gray ? cv::COLOR_YUV2GRAY_YUYV : cv::COLOR_YUV2BGR_YUYV);
    }
    queue(index);
    if (monotonic) {
      // V4L2 的 MONOTONIC 即 CLOCK_MONOTONIC，与 Linux 上 steady_clock 的计时原点一致。
      const auto since_epoch = std::chrono::seconds(kernel_time.tv_sec) +
        std::chrono::microseconds(kernel_time.tv_usec);
      received_at = std::chrono::steady_clock::time_point(
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(since_epoch));
    } else {
      received_at = std::chrono::steady_clock::now();
    }
    image = std::move(decoded);
    return true;
  }
};

#else

// 非 Linux 实现：保留原有 OpenCV VideoCapture 行为，时间戳只能是读取后的主机时间。
struct Camera::Impl {
  cv::VideoCapture camera;

  Impl(const std::string &device, int width, int height, int mjpg_fps)
  {
    if (mjpg_fps) throw std::invalid_argument("Explicit MJPG frame rate requires Linux V4L2");
    camera.open(device, cv::CAP_V4L2);
    if (!camera.isOpened()) {
      throw std::runtime_error("Cannot open USB camera: " + device);
    }
    camera.set(cv::CAP_PROP_FRAME_WIDTH, width);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, height);
  }

  bool read(cv::Mat &image, std::chrono::steady_clock::time_point &received_at, Output output)
  {
    if (!camera.read(image) || image.empty()) {
      throw std::runtime_error("Camera frame read failed");
    }
    if (output == Output::Gray && image.channels() != 1)
      cv::cvtColor(image, image, cv::COLOR_BGR2GRAY);
    // 第三方平台没有可用的采集缓冲时间戳，记录主机读帧结束时刻。
    received_at = std::chrono::steady_clock::now();
    return true;
  }
};

#endif

Camera::Camera(const std::string &device, int width, int height, int rotation_deg, int mjpg_fps, Output output)
    : size_(width, height), rotation_deg_(rotation_deg), output_(output)
{
  if (rotation_deg_ != 0 && rotation_deg_ != 180) {
    throw std::invalid_argument("Camera rotation_deg must be 0 or 180");
  }
  impl_ = std::make_unique<Impl>(device, width, height, mjpg_fps);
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
  impl_.reset();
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
      std::chrono::steady_clock::time_point received_at;
      if (!impl_->read(image, received_at, output_)) continue;
      if (image.empty()) {
        throw std::runtime_error("Camera frame read failed");
      }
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

std::optional<Camera::Frame> Camera::try_read_frame()
{
  std::unique_lock<std::mutex> lock(mutex_);
  // 不等待新帧，但已记录的采集异常仍要传回调用方。
  if (error_) std::rethrow_exception(error_);
  if (stopping_) throw std::runtime_error("Camera stopped");
  if (!pending_) return std::nullopt;
  auto frame = std::move(*pending_);
  pending_.reset();
  lock.unlock();
  if (rotation_deg_ == 180) cv::rotate(frame.image, frame.image, cv::ROTATE_180);
  return frame;
}

cv::Mat Camera::read()
{
  return read_frame().image;
}

}  // namespace io
