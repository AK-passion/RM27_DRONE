// 棋盘格采集：Foxglove 显示角点，PNG 只保存转正后的原图。
#include "io/camera/camera.hpp"
#include "tools/config.hpp"
#include "tools/telemetry.hpp"

#include <poll.h>
#include <cerrno>
#include <chrono>
#include <algorithm>
#include <opencv2/imgproc.hpp>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

namespace {
namespace fs = std::filesystem;

constexpr const char *keys =
  "{help h usage ? |                               | Show help }"
  "{config-path c  |                      | Calibration YAML (default: configs/calibration.yaml) }"
  "{width w        | 0                             | Capture width; 0 uses camera.image_width }"
  "{height         | 0                             | Capture height; 0 uses camera.image_height }"
  "{@images        |                      | Image directory (default: calibration/images) }";
}

int main(int argc, char **argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  fs::path config_path = cli.get<std::string>("config-path");
  fs::path output = cli.get<std::string>(0);
  const int requested_width = cli.get<int>("width");
  const int requested_height = cli.get<int>("height");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  try {
    const auto real = fs::canonical(argv[0]).parent_path().parent_path();
    if (config_path.empty()) config_path = real / "configs/calibration.yaml";
    if (output.empty()) output = real / "calibration/images";
    const auto config = tools::load(config_path.string());
    const auto camera_config = config["camera"];
    const auto board = config["board"];
    if (tools::read<std::string>(board, "type") != "chessboard")
      throw std::invalid_argument("Expected board.type: chessboard");
    const cv::Size pattern(tools::read<int>(board, "pattern_cols"),
      tools::read<int>(board, "pattern_rows"));
    const int width = requested_width != 0 ? requested_width :
      tools::read<int>(camera_config, "image_width");
    const int height = requested_height != 0 ? requested_height :
      tools::read<int>(camera_config, "image_height");
    const int fps = tools::read<int>(camera_config, "mjpg_fps");
    const int preview_fps = rm_drone::get(config, "preview_fps", 20);
    if (preview_fps <= 0 || preview_fps > 1000)
      throw std::invalid_argument("preview_fps must be in [1, 1000]");
    if (fps <= 0 || width <= 0 || height <= 0 || pattern.width < 3 || pattern.height < 3) {
      throw std::invalid_argument("Set a positive MJPG fps, size and at least 3x3 inner corners");
    }
    if (fs::exists(output) && (!fs::is_directory(output) || !fs::is_empty(output))) {
      throw std::invalid_argument("Choose a new or empty output directory to avoid mixing sessions");
    }
    io::Camera camera(tools::read<std::string>(camera_config, "device"), width, height,
      tools::read<int>(camera_config, "rotation_deg"), fps);
    tools::Telemetry preview(rm_drone::get(config, "preview", true), "capture");
    fs::create_directories(output);
    std::cout << "V4L2: MJPG " << width << "x" << height << " @ " << fps << " fps"
              << "\nSaving oriented PNGs to " << fs::absolute(output)
              << "\nEnter: capture | q: quit\n" << std::flush;

    using namespace std::chrono;
    const auto period = microseconds(1000000 / preview_fps);
    auto next_preview = steady_clock::now();
    std::size_t count = 0;
    while (true) {
      // 等待输入期间继续刷新预览，按回车后对实际要保存的这一帧重新检测。
      pollfd input{0, POLLIN, 0};
      // 用绝对时刻调度，扣除上一帧的检测和编码耗时。
      const auto wait = ceil<milliseconds>(next_preview - steady_clock::now());
      const int ready = ::poll(&input, 1, preview.enabled() ? std::max(0, int(wait.count())) : -1);
      if (ready < 0) {
        if (errno == EINTR) continue;
        throw std::runtime_error("Cannot poll terminal");
      }
      if (ready) {
        std::string command;
        if (!std::getline(std::cin, command) || command == "q") break;
        if (!command.empty()) continue;
      }

      const auto image = camera.read();
      // 预览在缩略图上快速检测，按回车时仍检查完整分辨率的原图。
      cv::Mat view = image;
      if (!ready && image.cols > 480) {
        const double scale = 480.0 / image.cols;
        cv::resize(image, view, {}, scale, scale, cv::INTER_AREA);
      }
      cv::Mat gray;
      cv::cvtColor(view, gray, cv::COLOR_BGR2GRAY);
      std::vector<cv::Point2f> corners;
      const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;
      const bool found = cv::findChessboardCorners(gray, pattern, corners,
        ready ? flags : flags | cv::CALIB_CB_FAST_CHECK);
      if (ready && found) {
        const auto path = output / (std::to_string(count + 1) + ".png");
        if (!cv::imwrite(path.string(), image))
          throw std::runtime_error("Cannot save image: " + path.string());
        std::cout << "Saved " << path << " (" << ++count << " views)" << std::endl;
      } else if (ready) {
        std::cout << "Incomplete chessboard, not saved." << std::endl;
      }

      if (preview.enabled()) {
        if (view.data == image.data) view = image.clone();
        if (found) cv::drawChessboardCorners(view, pattern, corners, true);
        const std::string status = found ? "Corners OK" : "Grid missing";
        const double scale = view.cols / 1280.0;
        cv::putText(view, status + "   Saved: " + std::to_string(count), {6, cvRound(48 * scale)},
          cv::FONT_HERSHEY_SIMPLEX, 1.3 * scale, found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255),
          std::max(1, cvRound(3 * scale)));
        preview.publish(view, {{"detected", found ? 1.0 : 0.0}, {"saved", static_cast<double>(count)}},
          std::nullopt, true);
        next_preview = std::max(next_preview + period, steady_clock::now());
      }
    }
    std::cout << "Captured " << count
              << " views. Use --oriented=true when running calibrate_camera.\n";
  } catch (const std::exception &error) {
    std::cerr << "capture: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
