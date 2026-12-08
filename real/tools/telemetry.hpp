#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <locale>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace tools {

// 通用只读调试快照：不包含 VIO、任务状态机或串口的业务类型。
class Telemetry {
 public:
  using Fields = std::initializer_list<std::pair<std::string_view, double>>;

  struct Pose {
    double time_s;
    std::array<double, 3> position_m;
    std::array<double, 3> velocity_m_s;
    std::array<double, 4> orientation_wxyz;
  };

  // 声明程序名称和是否具有三维轨迹通道。无位姿的程序也可单独发布图像或数值。
  explicit Telemetry(bool enabled, std::string mode, bool show_pose = false)
    : mode_(std::move(mode)), show_pose_(show_pose)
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

  bool enabled() const { return !directory_.empty(); }

  // 通用位姿转换：输入三维向量和 wxyz 四元数，不需要包含其具体类型的头文件。
  template<class Vector, class Quaternion>
  static Pose make_pose(double t, const Vector &p, const Vector &v, const Quaternion &q)
  {
    return {t, {p.x(), p.y(), p.z()}, {v.x(), v.y(), v.z()},
      {q.w(), q.x(), q.y(), q.z()}};
  }

  // 图像、具名数值、位姿均可缺省。只发布当前快照，不积压历史。
  void publish(const cv::Mat &image = {}, Fields fields = {},
               const std::optional<Pose> &pose = std::nullopt, bool force = false)
  {
    if (!enabled()) return;
    const auto now = std::chrono::steady_clock::now();
    if (!force && now - last_ < std::chrono::milliseconds(250)) return;
    last_ = now;
    try {
      const bool valid = pose && std::isfinite(pose->time_s) &&
        finite(pose->position_m) && finite(pose->velocity_m_s) && finite(pose->orientation_wxyz);
      // 预览最多 2 FPS；先替换图像，再发布状态，避免网页显示未写完的文件。
      if (!image.empty() && now - last_image_ >= std::chrono::milliseconds(500)) {
        last_image_ = now;
        cv::Mat preview;
        const double scale = std::min(1.0, 480.0 / image.cols);
        cv::resize(image, preview, {}, scale, scale, cv::INTER_AREA);
        if (cv::imwrite((directory_ / "preview.tmp.jpg").string(), preview,
                        {cv::IMWRITE_JPEG_QUALITY, 60})) {
          std::filesystem::rename(directory_ / "preview.tmp.jpg", directory_ / "preview.jpg");
        }
      }
      std::ofstream out(directory_ / "state.tmp");
      out.imbue(std::locale::classic());
      out << std::setprecision(12) << "{\"stamp\":"
          << std::chrono::duration<double>(now.time_since_epoch()).count()
          << ",\"session\":" << session_ << ",\"mode\":";
      quote(out, mode_);
      out << ",\"has_image\":" << (image.empty() ? "false" : "true")
          << ",\"has_pose\":" << (show_pose_ ? "true" : "false")
          << ",\"valid\":" << (valid ? "true" : "false")
          << ",\"metrics\":{";
      bool first = true;
      for (const auto &[key, value] : fields) {
        if (!std::isfinite(value)) continue;
        if (!first) out << ',';
        first = false;
        quote(out, key);
        out << ':' << value;
      }
      out << '}';
      if (valid) {
        out << ",\"t\":" << pose->time_s << ",\"p\":";
        array(out, pose->position_m);
        out << ",\"v\":";
        array(out, pose->velocity_m_s);
        out << ",\"q\":";
        array(out, pose->orientation_wxyz);
      }
      out << '}';
      out.close();
      if (!out) throw std::runtime_error("Cannot write debug state");
      std::filesystem::rename(directory_ / "state.tmp", directory_ / "state.json");
    } catch (const std::exception &e) {
      std::cerr << "Debug telemetry disabled: " << e.what() << '\n';
      directory_.clear();
    }
  }

 private:
  template<std::size_t N>
  static bool finite(const std::array<double, N> &values)
  {
    return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
  }

  template<std::size_t N>
  static void array(std::ostream &out, const std::array<double, N> &values)
  {
    out << '[';
    for (std::size_t i = 0; i < N; ++i) {
      if (i) out << ',';
      out << values[i];
    }
    out << ']';
  }

  // 只用于 JSON 字段名和程序名，确保特殊字符不会破坏 JSON。
  static void quote(std::ostream &out, std::string_view value)
  {
    out << '"';
    for (unsigned char c : value) {
      if (c == '"' || c == '\\') out << '\\' << static_cast<char>(c);
      else if (c < 32) out << '?';
      else out << static_cast<char>(c);
    }
    out << '"';
  }

  std::filesystem::path directory_;
  std::string mode_;
  bool show_pose_;
  const double session_{std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count()};
  std::chrono::steady_clock::time_point last_{}, last_image_{};
};
}  // namespace tools
