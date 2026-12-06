#pragma once

#include "tasks/vio/vio.hpp"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace tools {

// 无控制接口的调试快照。配置 debug 为 false 时关闭。
class Telemetry {
 public:
  explicit Telemetry(bool enabled)
  {
    if (!enabled) return;
    directory_ = "/dev/shm/rm27_debug";
    std::error_code ec;
    std::filesystem::create_directories(directory_, ec);
    if (ec) {
      std::cerr << "Debug telemetry disabled: " << ec.message() << '\n';
      directory_.clear();
    }
  }

  // 限制更新频率，缩小图像；临时文件写完后再替换，避免浏览器读到半帧。
  void publish(const cv::Mat &image, const std::optional<vio::Estimate> &estimate,
               const char *mode, int phase = -1, int status = -1,
               double processing_ms = -1, double imu_gap_s = -1,
               std::size_t skipped = 0)
  {
    if (directory_.empty()) return;
    const auto now = std::chrono::steady_clock::now();
    if (phase == last_phase_ && status == last_status_ &&
        now - last_ < std::chrono::milliseconds(250)) return;
    last_phase_ = phase;
    last_status_ = status;
    last_ = now;
    try {
      const bool valid = estimate && estimate->position_in_local_m.allFinite() &&
        estimate->velocity_in_local_m_s.allFinite() && estimate->local_to_imu_rotation.allFinite();
      const auto stamp = std::chrono::duration<double>(now.time_since_epoch()).count();
      std::ofstream out(directory_ / "state.tmp");
      out << std::setprecision(12) << "{\"stamp\":" << stamp
          << ",\"session\":" << session_
          << ",\"mode\":\"" << mode << "\",\"phase\":" << phase
          << ",\"status\":" << status << ",\"valid\":" << (valid ? "true" : "false")
          << ",\"processing_ms\":" << processing_ms << ",\"imu_gap_s\":" << imu_gap_s
          << ",\"skipped\":" << skipped;
      if (valid) {
        const auto &p = estimate->position_in_local_m;
        const auto &v = estimate->velocity_in_local_m_s;
        // IMU 到局部坐标系的旋转，供浏览器绘制姿态。
        const Eigen::Quaterniond q(estimate->local_to_imu_rotation.transpose());
        out << ",\"t\":" << estimate->camera_time_s << ",\"p\":[" << p.x() << ',' << p.y() << ',' << p.z()
            << "],\"v\":[" << v.x() << ',' << v.y() << ',' << v.z()
            << "],\"q\":[" << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ']';
      }
      out << '}';
      out.close();
      if (out) std::filesystem::rename(directory_ / "state.tmp", directory_ / "state.json");
      if (!image.empty() && now - last_image_ >= std::chrono::milliseconds(500)) {
        last_image_ = now;
        cv::Mat preview;
        const double scale = std::min(1.0, 480.0 / image.cols);
        cv::resize(image, preview, {}, scale, scale, cv::INTER_AREA);
        if (cv::imwrite((directory_ / "preview.tmp.jpg").string(), preview,
                        {cv::IMWRITE_JPEG_QUALITY, 60}))
          std::filesystem::rename(directory_ / "preview.tmp.jpg", directory_ / "preview.jpg");
      }
    } catch (const std::exception &e) {
      std::cerr << "Debug telemetry disabled: " << e.what() << '\n';
      directory_.clear();
    }
  }

 private:
  std::filesystem::path directory_;
  int last_phase_{-2}, last_status_{-2};
  const double session_{std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count()};
  std::chrono::steady_clock::time_point last_{}, last_image_{};
};
}  // namespace tools
