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
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

namespace {

void check_hangar_task(const YAML::Node & task)
{
  if (!task.IsMap()) {
    throw std::invalid_argument("Missing hangar_task configuration");
  }
  const auto positive = [&task](const char * key) {
    const auto field = task[key];
    if (!field.IsDefined() || field.IsNull()) {
      throw std::invalid_argument(std::string("Set hangar_task.") + key);
    }
    const auto value = field.as<double>();
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(std::string("hangar_task.") + key + " must be positive");
    }
    return value;
  };

  const auto rise = positive("takeoff_height_m");
  const auto retreat = positive("backout_distance_m");
  const auto distance = positive("outbound_distance_m");
  const auto hold = positive("outbound_hold_s");
  positive("marker_enable_radius_m");
  positive("position_tolerance_m");
  if (positive("yaw_tolerance_deg") > 180.0) {
    throw std::invalid_argument("hangar_task.yaw_tolerance_deg must be at most 180");
  }

  const auto direction = rm_drone::getVec(task, "outbound_direction_xy", {});
  if (direction.size() != 2) {
    throw std::invalid_argument("Set hangar_task.outbound_direction_xy to [x, y]");
  }
  const auto norm = std::hypot(direction[0], direction[1]);
  if (!std::isfinite(norm) || norm <= 0.0) {
    throw std::invalid_argument("hangar_task.outbound_direction_xy must be finite and nonzero");
  }

  std::cout << "Hangar task parameters valid (no flight commands sent)\n"
            << "Takeoff relative height: " << rise << " m\n"
            << "Backout distance: " << retreat << " m\n"
            << "Outbound displacement from the observation point in hangar XY: ["
            << (direction[0] / norm) * distance << ", "
            << (direction[1] / norm) * distance << "] m\n"
            << "Hold at outbound waypoint: " << hold << " s\n";
}

}  // namespace

int main(int argc, char **argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode == "--check-hangar-task") {
    if (argc != 3) {
      std::cerr << "Usage: rm_drone_real --check-hangar-task MAIN_YAML\n";
      return 1;
    }
    try {
      const auto config = YAML::LoadFile(argv[2]);
      check_hangar_task(config["hangar_task"]);
      return 0;
    } catch (const std::exception & error) {
      std::cerr << error.what() << '\n';
      return 1;
    }
  }

#ifdef RM_DRONE_LINUX_UART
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
      if (mode == "--imu") {
        std::cout << "receive_time_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2,"
                     "qw,qx,qy,qz,status_flags\n";
      }
      while (true) {
        if (mode == "--imu") {
          const auto batch = uart.read_imu();
          for (const auto &packet : batch.packets) {
            std::cout << batch.received_at_ns;
            for (float value : packet.angular_velocity_rad_s) std::cout << ',' << value;
            for (float value : packet.specific_force_m_s2) std::cout << ',' << value;
            for (float value : packet.world_from_body_wxyz) std::cout << ',' << value;
            std::cout << ',' << static_cast<unsigned>(packet.status_flags) << '\n';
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
  const bool locate_hangar = mode == "--locate-hangar";
  if (argc != (locate_hangar ? 3 : 6)) {
    std::cerr << "Usage: rm_drone_real --locate-hangar MAIN_YAML\n"
              << "       rm_drone_real IMAGE_OR_DEV_VIDEO MAIN_YAML DICTIONARY_ID MARKER_ID SIDE_M\n";
    return 1;
  }

  try {
    const auto config = YAML::LoadFile(argv[2]);
    const auto calibration = rm_drone::configSection(config, "camera");
    const auto marker = config["vision"];
    const int dictionary = locate_hangar ? marker["landing_dictionary_id"].as<int>() : std::stoi(argv[3]);
    const int marker_id = locate_hangar ? marker["landing_marker_id"].as<int>() : std::stoi(argv[4]);
    const float side_m = locate_hangar ? marker["landing_marker_side_m"].as<float>() : std::stof(argv[5]);
    const double max_reprojection_error =
      locate_hangar ? marker["landing_max_reprojection_error"].as<double>() : 0.0;
    if (locate_hangar && (!std::isfinite(max_reprojection_error) || max_reprojection_error <= 0.0)) {
      throw std::invalid_argument("landing_max_reprojection_error must be positive");
    }
    if (dictionary < cv::aruco::DICT_4X4_50 ||
        dictionary > cv::aruco::DICT_APRILTAG_36h11 ||
        marker_id < 0 || !std::isfinite(side_m) || side_m <= 0) {
      throw std::invalid_argument("Invalid marker parameters");
    }

    auto intrinsics = rm_drone::readCalibrationMatrix(calibration["camera_matrix"], 3);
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

    const auto extrinsic = rm_drone::readCalibrationMatrix(calibration["T_body_from_camera"], 4);
    if (locate_hangar && extrinsic.empty()) {
      throw std::invalid_argument("Hangar localization requires calibrated camera.T_body_from_camera");
    }
    cv::Matx33d body_from_camera_rotation;
    cv::Vec3d camera_origin_in_body;
    if (!extrinsic.empty()) {
      if (extrinsic.rows != 4 || extrinsic.cols != 4 || !cv::checkRange(extrinsic) ||
          extrinsic.at<double>(3, 0) != 0 || extrinsic.at<double>(3, 1) != 0 ||
          extrinsic.at<double>(3, 2) != 0 || extrinsic.at<double>(3, 3) != 1) {
        throw std::invalid_argument("T_body_from_camera must be a row-major rigid 4x4 transform");
      }
      for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
          body_from_camera_rotation(row, col) = extrinsic.at<double>(row, col);
        }
        camera_origin_in_body[row] = extrinsic.at<double>(row, 3);
      }
      const auto orthogonality = body_from_camera_rotation.t() * body_from_camera_rotation;
      if (cv::norm(cv::Mat(orthogonality - cv::Matx33d::eye())) > 1e-3 ||
          std::abs(cv::determinant(cv::Mat(body_from_camera_rotation)) - 1.0) > 1e-3) {
        throw std::invalid_argument("T_body_from_camera has an invalid rotation");
      }
    }

    const auto process = [&](const cv::Mat &image) {
      if (locate_hangar) {
        const auto observation = landing::detect_marker(
          image, intrinsics, distortion, dictionary, marker_id, side_m);
        if (!observation || !std::isfinite(observation->reprojection_error) ||
            observation->reprojection_error > max_reprojection_error ||
            !cv::checkRange(cv::Mat(observation->r_vec)) ||
            !cv::checkRange(cv::Mat(observation->t_vec))) {
          return false;
        }
        cv::Matx33d camera_from_marker_rotation;
        cv::Rodrigues(observation->r_vec, camera_from_marker_rotation);
        const cv::Matx33d marker_from_body_rotation =
          (body_from_camera_rotation * camera_from_marker_rotation).t();
        const cv::Vec3d marker_in_body =
          body_from_camera_rotation * observation->t_vec + camera_origin_in_body;
        const cv::Vec3d body_in_marker = -(marker_from_body_rotation * marker_in_body);
        cv::Vec3d marker_from_body_rotation_vector;
        cv::Rodrigues(marker_from_body_rotation, marker_from_body_rotation_vector);
        std::cout << "marker_from_body rotation_vector_rad " << marker_from_body_rotation_vector
                  << " translation_m " << body_in_marker
                  << " reprojection_px " << observation->reprojection_error << std::endl;
        return true;
      }
      const auto pose = landing::estimate_marker_pose(
        image, intrinsics, distortion, dictionary, marker_id, side_m);
      if (!pose) {
        std::cout << "No valid marker pose\n";
        return false;
      }
      std::cout << "camera_from_marker rotation_vector_rad " << pose->r_vec
                << " translation_m " << pose->t_vec;
      if (!extrinsic.empty()) {
        const auto marker_in_body =
          body_from_camera_rotation * pose->t_vec + camera_origin_in_body;
        std::cout << " marker_in_body_frd_m " << marker_in_body;
      }
      std::cout << '\n';
      return true;
    };

    const std::string input = locate_hangar ? calibration["device"].as<std::string>() : argv[1];
    if (!locate_hangar && input.rfind("/dev/", 0) != 0) {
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
      if (process(camera.read()) && locate_hangar) return 0;
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
