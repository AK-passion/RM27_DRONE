// 对应 SP 标定流程中的 capture：只保存相机图像，不采集 IMU 或姿态。
#include "io/camera/camera.hpp"
#include "tools/config.hpp"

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
  "{config-path c  | real/configs/main.yaml         | Project YAML file }"
  "{width w        | 0                             | Capture width; 0 uses camera.image_width }"
  "{height         | 0                             | Capture height; 0 uses camera.image_height }"
  "{@output        | real/calibration/images        | New or empty output directory }";
}

int main(int argc, char **argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>("config-path");
  const fs::path output = cli.get<std::string>(0);
  const int requested_width = cli.get<int>("width");
  const int requested_height = cli.get<int>("height");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  try {
    const auto config = tools::load(config_path);
    const auto camera_config = config["camera"];
    const auto board = config["calibration"];
    const cv::Size pattern(tools::read<int>(board, "pattern_cols"),
      tools::read<int>(board, "pattern_rows"));
    const int width = requested_width != 0 ? requested_width :
      tools::read<int>(camera_config, "image_width");
    const int height = requested_height != 0 ? requested_height :
      tools::read<int>(camera_config, "image_height");
    if (width <= 0 || height <= 0 || pattern.width < 3 || pattern.height < 3) {
      throw std::invalid_argument("Set a positive capture size and at least a 3x3 grid");
    }
    if (fs::exists(output) && (!fs::is_directory(output) || !fs::is_empty(output))) {
      throw std::invalid_argument("Choose a new or empty output directory to avoid mixing sessions");
    }
    io::Camera camera(tools::read<std::string>(camera_config, "device"), width, height,
      tools::read<int>(camera_config, "rotation_deg"));
    fs::create_directories(output);
    std::cout << "Saving " << width << "x" << height << " oriented PNGs to "
              << fs::absolute(output) << '\n';

    std::size_t count = 0;
    std::string command;
    while (true) {
      std::cout << "Enter: capture | q: quit > " << std::flush;
      if (!std::getline(std::cin, command) || command == "q") break;
      if (!command.empty()) continue;

      // 与 VIO 使用同一 Camera，保存的原图已完成运行时方向旋转。
      const auto image = camera.read();
      std::vector<cv::Point2f> centers;
      if (!cv::findCirclesGrid(image, pattern, centers, cv::CALIB_CB_SYMMETRIC_GRID)) {
        std::cout << "Grid not found; adjust the board and try again.\n";
        continue;
      }
      const auto path = output / (std::to_string(count + 1) + ".png");
      if (!cv::imwrite(path.string(), image)) {
        throw std::runtime_error("Cannot save image: " + path.string());
      }
      ++count;
      std::cout << "Saved " << path << " (" << count << " views)\n";
    }
    std::cout << "Captured " << count
              << " views. Use --oriented=true when running calibrate_camera.\n";
  } catch (const std::exception &error) {
    std::cerr << "capture: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
