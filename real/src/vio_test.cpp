// VIO 联调入口：相机和串口 IMU 输入 OpenVINS，将估计结果及处理统计写到终端。
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/vio/vio.hpp"

#include "core/VioManager.h"
#include "utils/opencv_yaml_parse.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

int main(int argc, char **argv)
{
  if (argc != 2) {
    std::cerr << "Usage: vio_test MAIN_YAML\n";
    return 1;
  }

  try {
    namespace fs = std::filesystem;
    const fs::path config_path(argv[1]);
    const auto config = YAML::LoadFile(config_path.string());
    const auto camera_config = config["camera"];
    const auto serial_config = config["serial"];
    const int width = camera_config["image_width"].as<int>();
    const int height = camera_config["image_height"].as<int>();
    if (width <= 0 || height <= 0) {
      throw std::invalid_argument("Set camera.image_width and image_height to the calibrated resolution");
    }

    const auto estimator_path =
      (config_path.parent_path() / config["openvins_config"].as<std::string>()).lexically_normal();
    auto parser = std::make_shared<ov_core::YamlParser>(estimator_path.string());
    ov_msckf::VioManagerOptions options;
    options.print_and_load(parser);
    if (!parser->successful() || options.state_options.num_cameras != 1 ||
      options.use_mask || !std::isfinite(options.calib_camimu_dt)) {
      throw std::invalid_argument("Expected a valid monocular OpenVINS configuration without a mask");
    }
    options.use_multi_threading_subs = false;
    ov_msckf::VioManager manager(options);

    io::Camera camera(camera_config["device"].as<std::string>(), width, height);
    io::Serial serial(serial_config["device"].as<std::string>(), serial_config["baud"].as<int>());

    std::int64_t last_imu_ns = -1;
    double max_imu_gap_s = 0.0;
    double previous_estimate_s = 0.0;
    std::size_t skipped_packets = 0;
    std::cout << "camera_time_s,px_m,py_m,pz_m,qw,qx,qy,qz,vx_m_s,vy_m_s,vz_m_s,"
                 "frame_processing_ms,estimate_interval_s,max_imu_gap_s,skipped_packets_total\n";
    std::cout << std::fixed << std::setprecision(9);
    while (true) {
      auto frame = camera.read_frame();
      const auto frame_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        frame.received_at.time_since_epoch()).count();
      const double imu_cutoff_s = frame_ns * 1e-9 + options.calib_camimu_dt;
      while (last_imu_ns < 0 || last_imu_ns * 1e-9 <= imu_cutoff_s) {
        const auto batch = serial.read_imu();
        if (batch.received_at_ns <= last_imu_ns) {
          skipped_packets += batch.packets.size();
          continue;
        }
        // The wire format carries no sample time. Do not feed multiple samples
        // at a single timestamp or invent a sampling interval.
        skipped_packets += batch.packets.size() - 1;
        const auto &packet = batch.packets.back();
        io::ImuSample sample{};
        sample.timestamp_ns = batch.received_at_ns;
        std::copy(packet.angular_velocity_rad_s.begin(), packet.angular_velocity_rad_s.end(),
          sample.angular_velocity_rad_s.begin());
        std::copy(packet.specific_force_m_s2.begin(), packet.specific_force_m_s2.end(),
          sample.specific_force_m_s2.begin());
        vio::feed_imu(manager, sample);
        if (last_imu_ns >= 0) {
          max_imu_gap_s = std::max(max_imu_gap_s, (sample.timestamp_ns - last_imu_ns) * 1e-9);
        }
        last_imu_ns = sample.timestamp_ns;
      }

      const auto processing_started = std::chrono::steady_clock::now();
      cv::Mat gray = frame.image;
      if (gray.type() != CV_8UC1) cv::cvtColor(frame.image, gray, cv::COLOR_BGR2GRAY);
      const auto estimate = vio::feed_frame(manager, frame_ns, gray);
      if (!estimate) continue;
      const double processing_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - processing_started).count();
      const double estimate_interval_s = previous_estimate_s == 0.0 ? 0.0 :
        estimate->camera_time_s - previous_estimate_s;
      previous_estimate_s = estimate->camera_time_s;

      const auto &p = estimate->position_in_local_m;
      const auto &v = estimate->velocity_in_local_m_s;
      const Eigen::Quaterniond q(estimate->local_to_imu_rotation);
      std::cout << estimate->camera_time_s << ',' << p.x() << ',' << p.y() << ',' << p.z()
                << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z()
                << ',' << v.x() << ',' << v.y() << ',' << v.z()
                << ',' << processing_ms << ',' << estimate_interval_s
                << ',' << max_imu_gap_s << ',' << skipped_packets << '\n' << std::flush;
      max_imu_gap_s = 0.0;
    }
  } catch (const std::exception &error) {
    std::cerr << "vio_test: " << error.what() << '\n';
    return 1;
  }
}
