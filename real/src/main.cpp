// 中文导读（main）：实机命令入口，组织联调模式和模块调用。
// 程序入口：按命令行选择配置检查、串口诊断或墙码定位；当前各模式的执行范围见对应分支。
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

#ifdef RM_DRONE_GROUND_MISSION
#include "tasks/vio/vio.hpp"
#include "tools/telemetry.hpp"
#include "tasks/vision/detector.hpp"
#include "tasks/vision/solver.hpp"
#include "core/VioManager.h"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <memory>
#include <optional>
#include <opencv2/imgproc.hpp>

static int run_ground_mission(const char *path)
{
  try {
    namespace fs = std::filesystem;
    const fs::path config_path(path);
    const auto config = tools::load(config_path.string());
    const auto camera_config = config["camera"];
    const auto serial_config = config["serial"];
    const int width = tools::read<int>(camera_config, "image_width");
    const int height = tools::read<int>(camera_config, "image_height");
    auto options = vio::load_options(config, width, height);
    ov_msckf::VioManager manager(options);


    const auto task_node = config["hangar_task"];
    mission::Mission machine(path);
    const auto &task = machine.config();
    rm_drone::CameraCalibration calibration;
    std::string error;
    if (!rm_drone::loadCameraCalibration(path, calibration, &error)) {
      throw std::invalid_argument(error);
    }
    const auto vision_config = config["vision"];
    const int dictionary = tools::read<int>(vision_config, "landing_dictionary_id");
    const int marker_id = tools::read<int>(vision_config, "landing_marker_id");
    const float marker_size = tools::read<float>(vision_config, "landing_marker_side_m");
    const double max_error = tools::read<double>(vision_config, "landing_max_reprojection_error");
    const auto rotation = rm_drone::readCalibrationMatrix(task_node["R_arcuo2odom"], 3);
    const auto translation = tools::read<std::vector<double>>(task_node, "T_aruco2odom");
    if (rotation.rows != 3 || rotation.cols != 3 || !cv::checkRange(rotation) ||
        translation.size() != 3 || dictionary < cv::aruco::DICT_4X4_50 ||
        dictionary > cv::aruco::DICT_APRILTAG_36h11 || marker_id < 0 ||
        !std::isfinite(marker_size) || marker_size <= 0 ||
        !std::isfinite(max_error) || max_error <= 0) {
      throw std::invalid_argument("Invalid wall marker configuration");
    }
    Eigen::Isometry3d hangar_from_marker = Eigen::Isometry3d::Identity();
    for (int row = 0; row < 3; ++row) {
      hangar_from_marker.translation()[row] = translation[row];
      for (int col = 0; col < 3; ++col) {
        hangar_from_marker.linear()(row, col) = rotation.at<double>(row, col);
      }
    }
    const auto &r = hangar_from_marker.linear();
    if (!hangar_from_marker.matrix().allFinite() ||
        (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
        std::abs(r.determinant() - 1) > 1e-3) {
      throw std::invalid_argument("Invalid hangar_from_marker transform");
    }

    vision::Detector detector(path);
    vision::Solver solver(path);
    io::Camera camera(tools::read<std::string>(camera_config, "device"), width, height,
      rm_drone::get(camera_config, "rotation_deg", 0));
    io::Serial serial(tools::read<std::string>(serial_config, "device"), tools::read<int>(serial_config, "baud"));

    // 地面诊断假设 VIO 的 IMU 轴与 FLU 机体轴一致。
    using Action = mission::Mission::Action;
    Action action = Action::Ascend;
    std::optional<Eigen::Isometry3d> origin;
    std::optional<Eigen::Isometry3d> hangar_from_local;
    Eigen::Vector3d observation_point = Eigen::Vector3d::Zero();
    Eigen::Vector3d task_point = Eigen::Vector3d::Zero();
    std::optional<double> search_started;
    std::size_t armor_count = 0;
    std::int64_t last_imu_ns = -1;
    std::optional<Eigen::Isometry3d> landing_from_local;
    std::uint8_t status = 0;
    auto last_report = std::chrono::steady_clock::now();
    tools::Telemetry telemetry(rm_drone::get(config, "debug", false), "ground_diagnostic", true);
    std::cout << "Ground mission: move the airframe by hand; waiting for VIO and flight readiness"
              << std::endl;
    while (true) {
      machine.check_timeout();
      if (machine.state().status == mission::Status::Failed)
        throw std::runtime_error(machine.state().error);
      auto frame = camera.read_frame();
      const auto frame_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        frame.received_at.time_since_epoch()).count();
      const double imu_cutoff_s = frame_ns * 1e-9 + options.calib_camimu_dt;
      while (last_imu_ns < 0 || last_imu_ns * 1e-9 <= imu_cutoff_s) {
        machine.check_timeout();
        if (machine.state().status == mission::Status::Failed)
          throw std::runtime_error(machine.state().error);
        const auto batch = serial.read_imu_for(std::chrono::milliseconds(2000));
        if (batch.received_at_ns <= last_imu_ns) {
          continue;
        }
        // The wire format carries no sample time. Do not feed multiple samples
        // at a single timestamp or invent a sampling interval.
        const auto &packet = batch.packets.back();
        io::ImuData sample{};
        sample.timestamp_ns = batch.received_at_ns;
        std::copy(packet.angular_velocity_rad_s.begin(), packet.angular_velocity_rad_s.end(),
          sample.angular_velocity_rad_s.begin());
        std::copy(packet.specific_force_m_s2.begin(), packet.specific_force_m_s2.end(),
          sample.specific_force_m_s2.begin());
        vio::feed_imu(manager, sample);
        status = packet.status_flags;
        last_imu_ns = sample.timestamp_ns;
      }

      cv::Mat gray = frame.image;
      if (gray.type() != CV_8UC1) cv::cvtColor(frame.image, gray, cv::COLOR_BGR2GRAY);
      vio::feed_frame(manager, frame_ns, gray);
      const auto estimate = vio::get_estimate(manager);
      if (!estimate || estimate->camera_time_s != frame_ns * 1e-9) {
        telemetry.publish(frame.image, {{"phase", static_cast<double>(machine.state().phase)},
          {"status", static_cast<double>(machine.state().status)}});
        const auto now = std::chrono::steady_clock::now();
        if (now - last_report >= std::chrono::seconds(2)) {
          std::cerr << "Ground mission: no current VIO estimate" << std::endl;
          last_report = now;
        }
        continue;
      }

      if (status & io::kFlightFault) {
        machine.fail("Flight controller reported a fault");
        throw std::runtime_error(machine.state().error);
      }
      Eigen::Isometry3d local_from_body = Eigen::Isometry3d::Identity();
      local_from_body.linear() = estimate->local_to_imu_rotation.transpose();
      local_from_body.translation() = estimate->position_in_local_m;
      if (!local_from_body.matrix().allFinite() ||
          !estimate->velocity_in_local_m_s.allFinite()) continue;
      if (!origin) {
        if (!(status & io::kFlightReady)) continue;
        origin = local_from_body;
        auto forward = local_from_body.linear().col(0).head<2>().eval();
        if (forward.norm() < 1e-6) {
          throw std::runtime_error("Body forward axis cannot define horizontal backout");
        }
        observation_point = origin->translation() +
          Eigen::Vector3d(0.0, 0.0, task.takeoff_height_m);
        observation_point.head<2>() -= forward.normalized() * task.backout_distance_m;
        std::cout << "Takeoff height above start: " << task.takeoff_height_m << " m" << std::endl;
      }

      const auto &position = local_from_body.translation();
      const bool stopped = estimate->velocity_in_local_m_s.norm() <= 0.15;
      const auto near = [&](const Eigen::Vector3d &point) {
        return (position - point).norm() <= task.position_tolerance_m && stopped;
      };
      mission::Feedback feedback{};
      feedback.at_takeoff_height = near(origin->translation() +
        Eigen::Vector3d(0.0, 0.0, task.takeoff_height_m));
      feedback.at_observation_point = near(observation_point);
      feedback.at_task_point_and_stopped = hangar_from_local && near(task_point);

      // A wall marker ties the VIO frame to the known hangar frame.
      if ((action == Action::ObserveMarker && feedback.at_observation_point) ||
          (action == Action::AlignToHangar &&
           (position - observation_point).norm() <= task.marker_enable_radius_m)) {
        const auto marker = landing::detect_marker(gray, calibration.intrinsics,
          calibration.distortion, dictionary, marker_id, marker_size);
        if (marker && std::isfinite(marker->reprojection_error) &&
            marker->reprojection_error <= max_error) {
          cv::Matx33d camera_rotation;
          cv::Rodrigues(marker->r_vec, camera_rotation);
          Eigen::Isometry3d camera_from_marker = Eigen::Isometry3d::Identity();
          for (int row = 0; row < 3; ++row) {
            camera_from_marker.translation()[row] = marker->t_vec[row];
            for (int col = 0; col < 3; ++col) {
              camera_from_marker.linear()(row, col) = camera_rotation(row, col);
            }
          }
          if (camera_from_marker.matrix().allFinite() && marker->t_vec[2] > 0.0) {
            const Eigen::Isometry3d aligned = hangar_from_marker *
              (calibration.body_from_camera * camera_from_marker).inverse() *
              local_from_body.inverse();
            if (!hangar_from_local) {
              hangar_from_local = aligned;
              task_point = observation_point + aligned.linear().transpose() *
                Eigen::Vector3d(task.outbound_displacement_xy_m[0],
                  task.outbound_displacement_xy_m[1], 0.0);
            } else {
              landing_from_local = aligned;
            }
          }
        }
      }
      feedback.hangar_frame_aligned = hangar_from_local.has_value();

      if (action == Action::ObserveArmor) {
        if (!search_started) search_started = estimate->camera_time_s;
        cv::Mat color = frame.image;
        if (color.channels() == 1) cv::cvtColor(frame.image, color, cv::COLOR_GRAY2BGR);
        const auto armors = detector.detect(color);
        const auto detected = solver.solve(armors, estimate->camera_time_s);
        armor_count += detected.armors.size();
        feedback.search_complete =
          estimate->camera_time_s - *search_started >= task.outbound_hold_s;
      }

      // After alignment, keep following VIO when the marker leaves the camera view.
      if (action == Action::AlignToHangar || action == Action::Descend) {
        if (landing_from_local && hangar_from_local) {
          const Eigen::Isometry3d hangar_from_start = *hangar_from_local * *origin;
          const Eigen::Isometry3d hangar_from_body = *landing_from_local * local_from_body;
          const Eigen::Vector3d offset =
            hangar_from_body.translation() - hangar_from_start.translation();
          const Eigen::Matrix3d relative =
            hangar_from_start.linear().transpose() * hangar_from_body.linear();
          const double yaw_error = std::abs(std::atan2(relative(1, 0), relative(0, 0)));
          feedback.aligned_for_landing =
            offset.head<2>().norm() <= task.position_tolerance_m &&
            yaw_error <= task.yaw_tolerance_deg * std::acos(-1.0) / 180.0;
          feedback.touchdown_confirmed = (status & io::kLanded) && stopped &&
            feedback.aligned_for_landing && std::abs(offset.z()) <= task.position_tolerance_m;
        }
      }

      const auto next = machine.update(feedback);
      if (telemetry.enabled()) {
        const auto pose = tools::Telemetry::make_pose(estimate->camera_time_s,
          estimate->position_in_local_m, estimate->velocity_in_local_m_s,
          Eigen::Quaterniond(estimate->local_to_imu_rotation.transpose()));
        telemetry.publish(frame.image, {{"phase", static_cast<double>(machine.state().phase)},
          {"status", static_cast<double>(machine.state().status)}}, pose, next != action ||
          machine.state().status != mission::Status::Running);
      }
      if (machine.state().status == mission::Status::Complete) {
        std::cout << "Ground mission complete. Armor observations: " << armor_count << std::endl;
        return 0;
      }
      if (next != action) {
        switch (next) {
          case Action::BackOut: std::cout << "Back out to " << observation_point.transpose(); break;
          case Action::ObserveMarker: std::cout << "Show the hangar marker"; break;
          case Action::FlyToTask: std::cout << "Move to task point " << task_point.transpose(); break;
          case Action::ObserveArmor: std::cout << "Observe armor for " << task.outbound_hold_s << " s"; break;
          case Action::FlyToObservation: std::cout << "Return to " << observation_point.transpose(); break;
          case Action::AlignToHangar: std::cout << "Show marker and align above " << origin->translation().transpose(); break;
          case Action::Descend: std::cout << "Lower to the takeoff point"; break;
          default: break;
        }
        std::cout << std::endl;
      }
      action = next;
    }
  } catch (const std::exception &error) {
    std::cerr << "Ground mission: " << error.what() << '\n';
    return 1;
  }
}
#endif

int main(int argc, char **argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode == "--ground-mission") {
#ifdef RM_DRONE_GROUND_MISSION
    if (argc == 3) return run_ground_mission(argv[2]);
    std::cerr << "Usage: drone --ground-mission MAIN_YAML\n";
#else
    std::cerr << "Ground mission requires a Linux build with RM_ENABLE_VIO=ON\n";
#endif
    return 1;
  }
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
      // Keep this branch independent of the camera, VIO and flight-controller I/O.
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
            std::cout << "Takeoff: observe wall marker and align the VIO frame\n";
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
  if (mode == "--serial" || mode == "--imu") {
    if (argc != 3 && argc != 4) {
      std::cerr << "Usage: drone (--serial | --imu) MAIN_YAML | DEVICE BAUD\n";
      return 1;
    }
    try {
      const auto config = argc == 3
        ? rm_drone::configSection(tools::load(argv[2]), "serial") : YAML::Node{};
      const auto device = argc == 3 ? tools::read<std::string>(config, "device") : std::string(argv[2]);
      const int baud = argc == 3 ? tools::read<int>(config, "baud") : std::stoi(argv[3]);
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
      return process(image) ? 0 : 2;
    }

    const int width = rm_drone::get(calibration, "image_width", 0);
    const int height = rm_drone::get(calibration, "image_height", 0);
    if (width <= 0 || height <= 0) {
      throw std::invalid_argument("USB mode requires image_width and image_height in calibration");
    }

    io::Camera camera(input, width, height,
      rm_drone::get(calibration, "rotation_deg", 0));
    while (true) {
      if (process(camera.read()) && locate_hangar) return 0;
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
