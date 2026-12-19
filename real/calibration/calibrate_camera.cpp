// 离线检测棋盘格内角点并求解相机内参。
#include "tools/config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace {
namespace fs = std::filesystem;

constexpr const char *keys =
  "{help h usage ? |                       | Show help }"
  "{config-path c  |                      | Calibration YAML (default: configs/calibration.yaml) }"
  "{oriented       | false                 | Input images already have camera.rotation_deg applied }"
  "{@images        |                      | Image directory (default: calibration/images) }";

std::vector<fs::path> image_files(const fs::path &directory)
{
  std::vector<fs::path> files;
  for (const auto &entry : fs::directory_iterator(directory)) {
    if (!entry.is_regular_file()) continue;
    auto ext = entry.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp") {
      files.push_back(entry.path());
    }
  }
  std::sort(files.begin(), files.end());
  return files;
}

void print_yaml(const cv::Size &size, const cv::Mat &intrinsics, const cv::Mat &distortion, double rms)
{
  // 只输出可复制到 camera 段的字段，不覆盖 main.yaml。
  std::cout << std::fixed << std::setprecision(10)
            << "  # Reprojection RMS: " << rms << " px\n"
            << "  image_width: " << size.width << "\n"
            << "  image_height: " << size.height << "\n"
            << "  camera_matrix:\n";
  for (int r = 0; r < 3; ++r) {
    std::cout << "    - [" << intrinsics.at<double>(r, 0) << ", "
              << intrinsics.at<double>(r, 1) << ", " << intrinsics.at<double>(r, 2) << "]\n";
  }
  // OpenCV 原生结果含 k3；当前工程使用 [k1, k2, p1, p2]，标定时已固定 k3=0。
  const auto d = distortion.reshape(1, 1);
  std::cout << "  distortion_coefficients: [" << d.at<double>(0, 0) << ", "
            << d.at<double>(0, 1) << ", " << d.at<double>(0, 2) << ", "
            << d.at<double>(0, 3) << "]\n";
}
}  // namespace

int main(int argc, char **argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  fs::path directory = cli.get<std::string>(0);
  fs::path config_path = cli.get<std::string>("config-path");
  const bool oriented = cli.get<bool>("oriented");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  try {
    const auto real = fs::canonical(argv[0]).parent_path().parent_path();
    if (config_path.empty()) config_path = real / "configs/calibration.yaml";
    if (directory.empty()) directory = real / "calibration/images";
    const auto root = tools::load(config_path.string());
    const auto board = root["board"];
    if (tools::read<std::string>(board, "type") != "chessboard")
      throw std::invalid_argument("Expected board.type: chessboard");
    const cv::Size pattern(tools::read<int>(board, "pattern_cols"),
      tools::read<int>(board, "pattern_rows"));
    const float spacing = tools::read<float>(board, "square_size_mm");
    if (pattern.width < 3 || pattern.height < 3 || !std::isfinite(spacing) || spacing <= 0) {
      throw std::invalid_argument("Expected at least 3x3 inner corners and board.square_size_mm > 0 in calibration.yaml");
    }
    const auto camera = root["camera"];
    if (tools::read<std::string>(camera, "camera_model") != "pinhole" ||
        tools::read<std::string>(camera, "distortion_model") != "radtan") {
      throw std::invalid_argument("Expected camera model pinhole/radtan");
    }
    const int rotation = tools::read<int>(camera, "rotation_deg");
    if (rotation != 0 && rotation != 180) {
      throw std::invalid_argument("camera.rotation_deg must be 0 or 180");
    }

    // 按行生成棋盘格内角点的三维平面坐标，点间距单位为 mm。
    std::vector<cv::Point3f> grid;
    for (int y = 0; y < pattern.height; ++y) {
      for (int x = 0; x < pattern.width; ++x) grid.emplace_back(x * spacing, y * spacing, 0);
    }

    cv::Size size;
    std::vector<std::vector<cv::Point2f>> image_points;
    std::vector<fs::path> accepted;
    for (const auto &file : image_files(directory)) {
      auto image = cv::imread(file.string(), cv::IMREAD_GRAYSCALE | cv::IMREAD_IGNORE_ORIENTATION);
      if (image.empty()) {
        std::cerr << "Unreadable: " << file << '\n';
        continue;
      }
      if (size.empty()) size = image.size();
      if (image.size() != size) {
        throw std::runtime_error("Mixed image resolutions: " + file.string());
      }
      // 原始输入按运行时配置旋转；已旋转的图像不能再转一次。
      if (!oriented && rotation == 180) cv::rotate(image, image, cv::ROTATE_180);
      std::vector<cv::Point2f> corners;
      if (!cv::findChessboardCorners(image, pattern, corners)) {
        std::cerr << "Chessboard not found: " << file << '\n';
        continue;
      }
      cv::cornerSubPix(image, corners, {5, 5}, {-1, -1},
        {cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 30, 0.01});
      image_points.push_back(std::move(corners));
      accepted.push_back(file);
      std::cerr << "Accepted: " << file << '\n';
    }
    if (accepted.size() < 10) {
      throw std::runtime_error("Need at least 10 usable views; collect varied distances and angles");
    }

    const std::vector<std::vector<cv::Point3f>> object_points(accepted.size(), grid);
    cv::Mat intrinsics, distortion;
    std::vector<cv::Mat> rotations, translations;
    const double rms = cv::calibrateCamera(object_points, image_points, size, intrinsics,
      distortion, rotations, translations, cv::CALIB_FIX_K3,
      {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-10});
    if (!std::isfinite(rms) || !cv::checkRange(intrinsics) || !cv::checkRange(distortion) ||
        intrinsics.at<double>(0, 0) <= 0 || intrinsics.at<double>(1, 1) <= 0) {
      throw std::runtime_error("Invalid calibration result");
    }
    // 每张图的 RMS 可用于找出模糊、误检或姿态异常的样本。
    for (std::size_t i = 0; i < accepted.size(); ++i) {
      std::vector<cv::Point2f> projected;
      cv::projectPoints(grid, rotations[i], translations[i], intrinsics, distortion, projected);
      const double error = cv::norm(projected, image_points[i], cv::NORM_L2) /
        std::sqrt(static_cast<double>(grid.size()));
      std::cerr << "RMS " << error << " px: " << accepted[i] << '\n';
    }
    std::cerr << "Calibrated from " << accepted.size() << " views, RMS " << rms << " px\n";
    print_yaml(size, intrinsics, distortion, rms);
  } catch (const std::exception &error) {
    std::cerr << "calibrate_camera: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
