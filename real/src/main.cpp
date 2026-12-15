// 主程序组织任务状态机和传感器处理，诊断命令由独立实现处理。
#include "diagnostics.hpp"
#include "tasks/mission/mission.hpp"
#include "tools/config.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#ifdef RM_DRONE_GROUND_MISSION
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/localization/marker.hpp"
#include "tasks/vio/vio.hpp"
#include "tools/camera_calibration.hpp"
#include "tools/telemetry.hpp"
#include "tasks/vision/detector.hpp"
#include "tasks/vision/solver.hpp"
#include "tasks/strike/strike.hpp"
#include "tasks/strike/target_tracker.hpp"
#include "tools/clock_aligner.hpp"
#include "tools/math_utils.hpp"
#include "core/VioManager.h"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <optional>
#include <utility>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>
#endif

namespace mission {

static Config load_config(const YAML::Node & task)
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
  const auto marker_radius = positive("marker_enable_radius_m");
  const auto position_tolerance = positive("position_tolerance_m");
  const auto yaw_tolerance = positive("yaw_tolerance_deg");
  const auto timeout = positive("diagnostic_timeout_s");
  if (yaw_tolerance > 180.0) {
    throw std::invalid_argument("hangar_task.yaw_tolerance_deg must be at most 180");
  }

  const auto direction = rm_drone::getVec(task, "outbound_direction_xy", {});
  if (direction.size() != 2) {
    throw std::invalid_argument("Set hangar_task.outbound_direction_xy to [x, y]");
  }
  // 将方向归一化后乘以航程，得到机库坐标系下的水平位移。
  const auto norm = std::hypot(direction[0], direction[1]);
  if (!std::isfinite(norm) || norm <= 0.0) {
    throw std::invalid_argument("hangar_task.outbound_direction_xy must be finite and nonzero");
  }

  return {rise, retreat, {(direction[0] / norm) * distance, (direction[1] / norm) * distance},
    hold, marker_radius, position_tolerance, yaw_tolerance, timeout};
}

Mission::Mission(const std::string & config_path)
: config_(load_config(tools::load(config_path)["hangar_task"]))
{
}

void Mission::fail(const std::string & reason)
{
  if (state_.status != Status::Running) return;
  state_.status = Status::Failed;
  state_.error = reason;
}

void Mission::check_timeout()
{
  const auto elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - started_).count();
  if (elapsed >= config_.diagnostic_timeout_s) {
    fail("Ground diagnostic timeout");
  }
}

Mission::Action Mission::update(const Feedback & feedback)
{
  if (state_.status != Status::Running) {
    return Action::None;
  }

  switch (state_.phase) {
    case Phase::Takeoff:
      // 记住已达到起飞高度。后续进入后退和墙码观测。
      takeoff_height_reached_ |= feedback.at_takeoff_height;
      if (!takeoff_height_reached_) {
        return Action::Ascend;
      }
      if (!feedback.at_observation_point) {
        return Action::BackOut;
      }
      // 到观察点后，先用墙码将 VIO 局部坐标对齐到机库坐标。
      if (!feedback.hangar_frame_aligned) {
        return Action::ObserveMarker;
      }
      state_.phase = Phase::Cruise;
      return Action::FlyToTask;

    case Phase::Cruise:
      if (!feedback.at_task_point_and_stopped) {
        return Action::FlyToTask;
      }
      // 到任务点且停稳后开始观察。
      state_.phase = Phase::Search;
      return Action::ObserveArmor;

    case Phase::Search:
      if (!feedback.search_complete) {
        return Action::ObserveArmor;
      }
      state_.phase = Phase::Return;
      return Action::FlyToObservation;

    case Phase::Return:
      if (!feedback.at_observation_point) {
        return Action::FlyToObservation;
      }
      // 返航先回观察点，接下来用墙码对准机库。
      state_.phase = Phase::Landing;
      return Action::AlignToHangar;

    case Phase::Landing:
      // 已请求下降且调用方确认着地，才结束任务。
      if (descent_started_ && feedback.touchdown_confirmed) {
        state_.status = Status::Complete;
        return Action::None;
      }
      // 每轮检查对齐反馈。条件不满足时返回对齐动作。
      if (!feedback.aligned_for_landing) {
        return Action::AlignToHangar;
      }
      descent_started_ = true;
      return Action::Descend;
  }

  return Action::None;
}

}  // namespace mission

#ifdef RM_DRONE_GROUND_MISSION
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
    const auto serial_version = io::protocol_version_from_int(
      rm_drone::get(serial_config, "protocol_version", 2));
    io::Serial serial(tools::read<std::string>(serial_config, "device"),
      tools::read<int>(serial_config, "baud"), io::Serial::ReceiveMode::imu, serial_version);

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

static int run_strike(const char *path)
{
  try {
    const auto config = tools::load(path);
    const auto camera_config = config["camera"];
    const auto serial_config = config["serial"];
    const int width = tools::read<int>(camera_config, "image_width");
    const int height = tools::read<int>(camera_config, "image_height");
    const auto options = vio::load_options(config, width, height);
    ov_msckf::VioManager manager(options);

    rm_drone::CameraCalibration calibration;
    std::string error;
    if (!rm_drone::loadCameraCalibration(path, calibration, &error)) {
      throw std::invalid_argument(error);
    }
    vision::Detector detector(path);
    vision::Solver solver(path);
    strike::TargetConfig target_config;
    strike::StrikeConfig strike_config;
    if (!strike::loadTargetConfig(config, target_config) ||
      !strike::loadStrikeConfig(config, strike_config)) {
      throw std::invalid_argument("Invalid strike target/guidance configuration");
    }
    strike::TargetTracker tracker(target_config, calibration);
    strike::StrikeController controller(strike_config);

    const auto serial_version = io::protocol_version_from_int(
      rm_drone::get(serial_config, "protocol_version", 2));
    io::Serial serial(tools::read<std::string>(serial_config, "device"),
      tools::read<int>(serial_config, "baud"), io::Serial::ReceiveMode::imu, serial_version);
    io::Camera camera(tools::read<std::string>(camera_config, "device"), width, height,
      rm_drone::get(camera_config, "rotation_deg", 0));

    tools::ClockAligner clock;
    std::deque<std::pair<std::int64_t, io::RxPacket>> pending_imu;
    std::int64_t last_imu_ns = -1;
    std::uint8_t status = 0;
    bool have_attitude = false;
    Eigen::Quaterniond world_from_body = Eigen::Quaterniond::Identity();
    Eigen::Vector3d specific_force = Eigen::Vector3d::Zero();
    bool started = false;
    double done_since = -1.0;
    strike::State last_state = strike::State::Track;
    auto last_report = std::chrono::steady_clock::now();

    const auto feed_item = [&](std::int64_t timestamp_ns, const io::RxPacket & packet) {
      if (timestamp_ns <= last_imu_ns) return;
      io::ImuData sample{};
      sample.timestamp_ns = timestamp_ns;
      std::copy(packet.angular_velocity_rad_s.begin(), packet.angular_velocity_rad_s.end(),
        sample.angular_velocity_rad_s.begin());
      std::copy(packet.specific_force_m_s2.begin(), packet.specific_force_m_s2.end(),
        sample.specific_force_m_s2.begin());
      vio::feed_imu(manager, sample);
      last_imu_ns = timestamp_ns;
      status = packet.status_flags;
      specific_force = Eigen::Vector3d(packet.specific_force_m_s2[0],
        packet.specific_force_m_s2[1], packet.specific_force_m_s2[2]);
      if ((status & io::kAttitudeValid) != 0) {
        Eigen::Quaterniond q(packet.world_from_body_wxyz[0], packet.world_from_body_wxyz[1],
          packet.world_from_body_wxyz[2], packet.world_from_body_wxyz[3]);
        if (q.coeffs().allFinite() && q.norm() > 1e-6) {
          world_from_body = q.normalized();
          have_attitude = true;
        }
      }
    };

    const auto drain_imu = [&](std::int64_t cutoff_ns) {
      for (;;) {
        while (!pending_imu.empty() && pending_imu.front().first <= cutoff_ns) {
          const auto item = pending_imu.front();
          pending_imu.pop_front();
          feed_item(item.first, item.second);
        }
        if (!pending_imu.empty() && pending_imu.front().first > cutoff_ns) return;
        if (last_imu_ns >= cutoff_ns) return;
        const auto batch = serial.read_imu_for(std::chrono::milliseconds(2000));
        if (batch.packets.empty()) continue;
        if (serial_version == io::ProtocolVersion::v2) {
          clock.observe(batch.received_at_ns, batch.packets.back().sample_timestamp_ns);
          for (const auto &packet : batch.packets) {
            std::int64_t timestamp_ns = clock.toHost(packet.sample_timestamp_ns);
            if (timestamp_ns <= 0) timestamp_ns = batch.received_at_ns;
            if (timestamp_ns <= last_imu_ns) continue;
            if (!pending_imu.empty() && timestamp_ns <= pending_imu.back().first) continue;
            pending_imu.emplace_back(timestamp_ns, packet);
          }
        } else if (batch.received_at_ns > last_imu_ns) {
          pending_imu.emplace_back(batch.received_at_ns, batch.packets.back());
        }
      }
    };

    while (true) {
      auto frame = camera.read_frame();
      const auto frame_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        frame.received_at.time_since_epoch()).count();
      const double now_s = frame_ns * 1e-9;
      drain_imu(frame_ns + static_cast<std::int64_t>(
        std::llround(options.calib_camimu_dt * 1e9)));

      cv::Mat gray = frame.image;
      if (gray.type() != CV_8UC1) cv::cvtColor(frame.image, gray, cv::COLOR_BGR2GRAY);
      vio::feed_frame(manager, frame_ns, gray);
      const auto estimate = vio::get_estimate(manager);
      bool vio_ok = false;
      Eigen::Isometry3d local_from_body = Eigen::Isometry3d::Identity();
      if (estimate && estimate->position_in_local_m.allFinite() &&
        estimate->velocity_in_local_m_s.allFinite() &&
        estimate->local_to_imu_rotation.allFinite()) {
        const double age = now_s - estimate->camera_time_s;
        vio_ok = age >= -0.05 && age <= 0.25;
        local_from_body.linear() = estimate->local_to_imu_rotation.transpose();
        local_from_body.translation() = estimate->position_in_local_m;
      }

      if (vio_ok) {
        cv::Mat color = frame.image;
        if (color.channels() == 1) cv::cvtColor(frame.image, color, cv::COLOR_GRAY2BGR);
        const auto armors = detector.detect(color);
        const auto detections = solver.solve(armors, estimate->camera_time_s);
        tracker.update(detections, local_from_body, now_s);
      } else {
        tracker.reset();
      }

      if ((status & io::kFlightFault) != 0) {
        io::TxPacket stop{};
        stop.yaw_rad = static_cast<float>(rm_drone::yawOf(world_from_body));
        stop.request_flags = io::kVelocityValid | io::kYawValid;
        serial.send(stop);
        throw std::runtime_error("Flight controller reported a fault");
      }
      if (!started) {
        if ((status & io::kAirborne) != 0 && have_attitude) {
          controller.start(now_s);
          started = true;
        } else {
          const auto wall = std::chrono::steady_clock::now();
          if (wall - last_report >= std::chrono::seconds(2)) {
            std::cerr << "Strike: waiting for airborne FC status and valid attitude" << std::endl;
            last_report = wall;
          }
          continue;
        }
      }

      strike::StrikeInput input;
      input.local_from_body = local_from_body;
      input.velocity_local = estimate ? estimate->velocity_in_local_m_s : Eigen::Vector3d::Zero();
      input.target = tracker.state();
      input.vio_ok = vio_ok;
      input.fc_attitude_valid = have_attitude && (status & io::kAttitudeValid) != 0;
      input.world_from_body = world_from_body;
      input.specific_force = specific_force;
      input.now_s = now_s;
      const auto output = controller.update(input);
      serial.send(output.command);

      if (output.state != last_state) {
        std::cout << "Strike " << controller.stateName() << ": " << output.reason
                  << " target=" << input.target.valid
                  << " d=" << input.target.distance_m << " m" << std::endl;
        last_state = output.state;
      }
      if (output.state == strike::State::Done) {
        if (done_since < 0.0) done_since = now_s;
        if (now_s - done_since > 2.0) {
          std::cout << "Strike complete (egress finished)" << std::endl;
          return 0;
        }
      } else {
        done_since = -1.0;
      }
    }
  } catch (const std::exception &error) {
    std::cerr << "Strike: " << error.what() << '\n';
    return 1;
  }
}
#endif

int main(int argc, char **argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode == "--strike") {
#ifdef RM_DRONE_GROUND_MISSION
    if (argc == 3) return run_strike(argv[2]);
    std::cerr << "Usage: drone --strike MAIN_YAML\n";
#else
    std::cerr << "Strike mode requires a Linux build with RM_ENABLE_VIO=ON\n";
#endif
    return 1;
  }
  if (mode == "--ground-mission") {
#ifdef RM_DRONE_GROUND_MISSION
    if (argc == 3) return run_ground_mission(argv[2]);
    std::cerr << "Usage: drone --ground-mission MAIN_YAML\n";
#else
    std::cerr << "Ground mission requires a Linux build with RM_ENABLE_VIO=ON\n";
#endif
    return 1;
  }
  return run_diagnostics(argc, argv, mode);
}
