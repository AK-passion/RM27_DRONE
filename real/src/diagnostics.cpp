// 台架诊断：任务干跑、配置检查、串口监视和墙码定位。
#include "diagnostics.hpp"

#ifdef RM_DRONE_LINUX_UART
#include "io/serial/serial.hpp"
#endif

#include "io/camera/camera.hpp"
#include "tasks/localization/marker.hpp"
#include "tasks/mission/mission.hpp"
#include "tools/camera_calibration.hpp"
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

int run_diagnostics(int argc, char **argv, const std::string &mode)
{
  if (mode == "--dry-run-mission") {
    if (argc != 3) {
      std::cerr << "Usage: drone --dry-run-mission MAIN_YAML\n";
      return 1;
    }

    try {
      mission::Mission machine(argv[2]);
      const auto &task = machine.config();
      mission::Feedback feedback;
      using Action = mission::Mission::Action;

      // Simulate a successful response to each action on the next state update.
      // Keep this branch independent of the camera and flight-controller I/O.
      for (int step = 0; step < 16; ++step) {
        const auto action = machine.update(feedback);
        feedback = {};
        switch (action) {
          case Action::Ascend:
            std::cout << "Takeoff: ascend " << task.takeoff_height_m << " m\n";
            feedback.at_takeoff_height = true;
            break;
          case Action::BackOut:
            std::cout << "Takeoff: back out " << task.backout_distance_m << " m\n";
            feedback.at_observation_point = true;
            break;
          case Action::ObserveMarker:
            std::cout << "Takeoff: observe wall marker and align the local frame\n";
            feedback.at_observation_point = true;
            feedback.hangar_frame_aligned = true;
            break;
          case Action::FlyToTask:
            std::cout << "Cruise: move from observation point by ["
                      << task.outbound_displacement_xy_m[0] << ", "
                      << task.outbound_displacement_xy_m[1] << "] m in hangar XY\n";
            feedback.at_task_point_and_stopped = true;
            break;
          case Action::ObserveArmor:
            std::cout << "Search: observe armor for " << task.outbound_hold_s
                      << " s (simulated elapsed time)\n";
            feedback.search_complete = true;
            break;
          case Action::FlyToObservation:
            std::cout << "Return: fly back to the observation point\n";
            feedback.at_observation_point = true;
            break;
          case Action::AlignToHangar:
            std::cout << "Landing: align with hangar using the wall marker\n";
            feedback.aligned_for_landing = true;
            break;
          case Action::Descend:
            std::cout << "Landing: descend to the takeoff point\n";
            feedback.touchdown_confirmed = true;
            break;
          case Action::None:
            if (machine.state().status != mission::Status::Complete) {
              throw std::runtime_error("Mission stopped before completion");
            }
            std::cout << "Mission dry run complete (simulated touchdown)\n";
            return 0;
        }
      }
      throw std::runtime_error("Mission dry run exceeded the transition limit");
    } catch (const std::exception &error) {
      std::cerr << error.what() << '\n';
      return 1;
    }
  }

  // 这个入口只读取并校验 hangar_task 配置，输出结果后退出。
  if (mode == "--check-hangar-task") {
    if (argc != 3) {
      std::cerr << "Usage: drone --check-hangar-task MAIN_YAML\n";
      return 1;
    }
    try {
      mission::Mission machine(argv[2]);
      const auto &task = machine.config();
      std::cout << "Hangar task parameters valid (no flight commands sent)\n"
                << "Takeoff relative height: " << task.takeoff_height_m << " m\n"
                << "Backout distance: " << task.backout_distance_m << " m\n"
                << "Outbound displacement from the observation point in hangar XY: ["
                << task.outbound_displacement_xy_m[0] << ", "
                << task.outbound_displacement_xy_m[1] << "] m\n"
                << "Hold at outbound waypoint: " << task.outbound_hold_s << " s\n";
      return 0;
    } catch (const std::exception & error) {
      std::cerr << error.what() << '\n';
      return 1;
    }
  }

#ifdef RM_DRONE_LINUX_UART
  if (mode == "--serial" || mode == "--state") {
    if (argc != 3 && argc != 4) {
      std::cerr << "Usage: drone (--serial | --state) MAIN_YAML | DEVICE BAUD\n";
      return 1;
    }
    try {
      const auto config = argc == 3
        ? rm_drone::configSection(tools::load(argv[2]), "serial") : YAML::Node{};
      const auto device = argc == 3 ? tools::read<std::string>(config, "device") : std::string(argv[2]);
      const int baud = argc == 3 ? tools::read<int>(config, "baud") : std::stoi(argv[3]);
      io::Serial uart(device, baud, mode == "--state"
        ? io::Serial::ReceiveMode::state : io::Serial::ReceiveMode::raw);
      if (mode == "--state") {
        std::cout << "receive_time_ns,sample_timestamp_ns,vx_ned,vy_ned,vz_ned,z_ned,"
                     "qw,qx,qy,qz,px4_flags\n";
      }
      while (true) {
        if (mode == "--state") {
          const auto batch = uart.read_state();
          for (const auto &packet : batch.packets) {
            std::cout << batch.received_at_ns << ',' << packet.sample_timestamp_ns;
            for (float value : packet.velocity_ned_m_s) std::cout << ',' << value;
            std::cout << ',' << packet.position_z_ned_m;
            for (float value : packet.ned_from_body_wxyz) std::cout << ',' << value;
            std::cout << ',' << static_cast<unsigned>(packet.px4_flags) << '\n';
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
    std::cerr << "Usage: drone --locate-hangar MAIN_YAML\n"
              << "       drone IMAGE_OR_DEV_VIDEO MAIN_YAML DICTIONARY_ID MARKER_ID SIDE_M\n";
    return 1;
  }

  try {
    const auto config = tools::load(argv[2]);
    const auto calibration = rm_drone::configSection(config, "camera");
    const auto marker = config["vision"];
    const int dictionary = locate_hangar ? tools::read<int>(marker, "landing_dictionary_id") : std::stoi(argv[3]);
    const int marker_id = locate_hangar ? tools::read<int>(marker, "landing_marker_id") : std::stoi(argv[4]);
    const float side_m = locate_hangar ? tools::read<float>(marker, "landing_marker_side_m") : std::stof(argv[5]);
    const double max_reprojection_error =
      locate_hangar ? tools::read<double>(marker, "landing_max_reprojection_error") : 0.0;
    if (locate_hangar && (!std::isfinite(max_reprojection_error) || max_reprojection_error <= 0.0)) {
      throw std::invalid_argument("landing_max_reprojection_error must be positive");
    }
    if (dictionary < cv::aruco::DICT_4X4_50 ||
        dictionary > cv::aruco::DICT_APRILTAG_36h11 ||
        marker_id < 0 || !std::isfinite(side_m) || side_m <= 0) {
      throw std::invalid_argument("Invalid marker parameters");
    }

    if (tools::read<std::string>(calibration, "camera_model") != "pinhole" ||
        tools::read<std::string>(calibration, "distortion_model") != "radtan") {
      throw std::invalid_argument("Expected camera model pinhole/radtan");
    }
    auto intrinsics = rm_drone::readCalibrationMatrix(calibration["camera_matrix"], 3);
    auto distortion = rm_drone::readCalibrationMatrix(calibration["distortion_coefficients"]);
    if (intrinsics.rows != 3 || intrinsics.cols != 3 ||
        intrinsics.channels() != 1 || !cv::checkRange(intrinsics) ||
        !cv::checkRange(distortion) || distortion.total() != 4) {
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

    const std::string input = locate_hangar ? tools::read<std::string>(calibration, "device") : argv[1];
    if (!locate_hangar && input.rfind("/dev/", 0) != 0) {
      const auto image = cv::imread(input, cv::IMREAD_GRAYSCALE);
      if (image.empty()) {
        throw std::runtime_error("Cannot read image: " + input);
      }
      rm_drone::scaleIntrinsics(intrinsics, calibration, image.size());
      return process(image) ? 0 : 2;
    }

    const int width = rm_drone::get(calibration, "image_width", 0);
    const int height = rm_drone::get(calibration, "image_height", 0);
    if (width <= 0 || height <= 0) {
      throw std::invalid_argument("USB mode requires image_width and image_height in calibration");
    }

    rm_drone::scaleIntrinsics(intrinsics, calibration, {width, height});
    io::Camera camera(input, width, height,
      rm_drone::get(calibration, "rotation_deg", 0), rm_drone::get(calibration, "mjpg_fps", 0));
    while (true) {
      if (process(camera.read()) && locate_hangar) return 0;
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
