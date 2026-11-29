#ifdef RM_DRONE_LINUX_UART
#include "io/serial/serial.hpp"
#endif

#include "io/camera/camera.hpp"
#include "tasks/landing/marker_pose.hpp"
#include "tasks/vision/camera_calibration.hpp"
#include "tools/config.hpp"

#include <cmath>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
#include <opencv2/aruco.hpp>
#include <opencv2/imgcodecs.hpp>

int main(int argc, char **argv)
{
#ifdef RM_DRONE_LINUX_UART
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode == "--serial" || mode == "--imu") {
    if (argc != 3 && argc != 4) {
      std::cerr << "Usage: rm_drone_real (--serial | --imu) MAIN_YAML | DEVICE BAUD\n";
      return 1;
    }
    try {
      const auto config = argc == 3
        ? rm_drone::configSection(YAML::LoadFile(argv[2]), "serial") : YAML::Node{};
      const auto device = argc == 3 ? config["device"].as<std::string>() : std::string(argv[2]);
      const int baud = argc == 3 ? config["baud"].as<int>() : std::stoi(argv[3]);
      io::Serial uart(device, baud, mode == "--imu"
        ? io::Serial::ReceiveMode::imu : io::Serial::ReceiveMode::raw);
      while (true) {
        if (mode == "--imu") {
          const auto batch = uart.read_imu();
          for (const auto &packet : batch.packets) {
            std::cout << batch.received_at_ns;
            for (float value : packet.angular_velocity_rad_s) std::cout << ',' << value;
            for (float value : packet.specific_force_m_s2) std::cout << ',' << value;
            std::cout << '\n';
          }
          continue;
        }
        const auto chunk = uart.read();
        for (std::size_t i = 0; i < chunk.size; ++i)
          std::cout << std::hex << std::setfill('0') << std::setw(2)
                    << static_cast<unsigned>(chunk.bytes[i]) << ' ';
        std::cout << std::dec << '\n';
      }
    } catch (const std::exception &error) {
      std::cerr << error.what() << '\n';
      return 1;
    }
  }
#endif
  if (argc != 6) {
    std::cerr << "Usage: rm_drone_real IMAGE_OR_DEV_VIDEO MAIN_YAML DICTIONARY_ID MARKER_ID SIDE_M\n";
    return 1;
  }

  try {
    const int dictionary = std::stoi(argv[3]);
    const int marker_id = std::stoi(argv[4]);
    const float side_m = std::stof(argv[5]);
    if (dictionary < cv::aruco::DICT_4X4_50 ||
        dictionary > cv::aruco::DICT_APRILTAG_36h11 ||
        marker_id < 0 || !std::isfinite(side_m) || side_m <= 0) {
      throw std::invalid_argument("Invalid marker parameters");
    }

    const auto calibration = rm_drone::configSection(YAML::LoadFile(argv[2]), "camera");
    auto intrinsics = rm_drone::readCalibrationMatrix(calibration["camera_matrix"]);
    auto distortion = rm_drone::readCalibrationMatrix(calibration["distortion_coefficients"]);
    if (intrinsics.rows != 3 || intrinsics.cols != 3 ||
        intrinsics.channels() != 1 || !cv::checkRange(intrinsics) ||
        !cv::checkRange(distortion)) {
      throw std::invalid_argument("Invalid camera calibration");
    }
    intrinsics.convertTo(intrinsics, CV_64F);
    if (intrinsics.at<double>(0, 0) <= 0 || intrinsics.at<double>(1, 1) <= 0) {
      throw std::invalid_argument("Camera calibration requires positive fx and fy");
    }

    const auto extrinsic = rm_drone::getVec(calibration, "T_body_from_camera", {});
    cv::Matx33d body_from_camera_rotation;
    cv::Vec3d camera_origin_in_body;
    if (!extrinsic.empty()) {
      if (extrinsic.size() != 16 || !cv::checkRange(cv::Mat(extrinsic)) ||
          extrinsic[12] != 0 || extrinsic[13] != 0 ||
          extrinsic[14] != 0 || extrinsic[15] != 1) {
        throw std::invalid_argument("T_body_from_camera must be a row-major rigid 4x4 transform");
      }
      for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
          body_from_camera_rotation(row, col) = extrinsic[4 * row + col];
        }
        camera_origin_in_body[row] = extrinsic[4 * row + 3];
      }
      const auto orthogonality = body_from_camera_rotation.t() * body_from_camera_rotation;
      if (cv::norm(cv::Mat(orthogonality - cv::Matx33d::eye())) > 1e-3 ||
          std::abs(cv::determinant(cv::Mat(body_from_camera_rotation)) - 1.0) > 1e-3) {
        throw std::invalid_argument("T_body_from_camera has an invalid rotation");
      }
    }

    const auto process = [&](const cv::Mat &image) {
      const auto pose = landing::estimate_marker_pose(
        image, intrinsics, distortion, dictionary, marker_id, side_m);
      if (!pose) {
        std::cout << "No valid marker pose\n";
        return false;
      }
      std::cout << "camera_from_marker rotation_vector_rad " << pose->rotation
                << " translation_m " << pose->translation;
      if (!extrinsic.empty()) {
        const auto marker_in_body =
          body_from_camera_rotation * pose->translation + camera_origin_in_body;
        std::cout << " marker_in_body_frd_m " << marker_in_body;
      }
      std::cout << '\n';
      return true;
    };

    const std::string input = argv[1];
    if (input.rfind("/dev/", 0) != 0) {
      const auto image = cv::imread(input, cv::IMREAD_GRAYSCALE);
      if (image.empty()) {
        throw std::runtime_error("Cannot read image: " + input);
      }
      return process(image) ? 0 : 2;
    }

    const int width = rm_drone::get(calibration, "image_width", 0);
    const int height = rm_drone::get(calibration, "image_height", 0);
    if (width <= 0 || height <= 0) {
      throw std::invalid_argument("USB mode requires image_width and image_height in calibration");
    }

    io::Camera camera(input, width, height);
    while (true) {
      process(camera.read());
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
