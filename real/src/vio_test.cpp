// 中文导读（vio_test）：相机与 IMU 的 VIO 实验入口，输出轨迹与运行统计。
// VIO 联调入口：相机和串口 IMU 输入 OpenVINS，将估计结果及处理统计写到终端。
#include "tools/config.hpp"
#include "tools/telemetry.hpp"
#include "tools/clock_aligner.hpp"
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/vio/vio.hpp"
#include "tasks/localization/marker.hpp"
#include "tasks/vision/solver.hpp"

#include "core/VioManager.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core/utility.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

namespace {
namespace fs = std::filesystem;

constexpr const char *keys =
  "{all-vision | false | Run armor and ArUco diagnostics on each VIO frame }"
  "{help h usage ? |                       | Show command-line help }"
  "{@config-path   | real/configs/main.yaml | YAML configuration path }"
  "{@output-csv    | auto                   | CSV output path (auto: real/assets/record) }";

// 从工作目录或配置文件所在目录查找实机工程，避免从 build 启动时写错位置。
fs::path default_output_path(const fs::path &config_path)
{
  fs::path directory;
  for (auto base : {fs::current_path(), fs::absolute(config_path).parent_path()}) {
    while (!base.empty()) {
      if (fs::is_regular_file(base / "CMakeLists.txt") &&
          fs::is_regular_file(base / "configs/main.yaml") &&
          fs::is_directory(base / "assets")) {
        directory = base / "assets/record";
        break;
      }
      if (base == base.parent_path()) break;
      base = base.parent_path();
    }
    if (!directory.empty()) break;
  }
  if (directory.empty() &&
      fs::is_regular_file(fs::current_path() / "real/configs/main.yaml")) {
    directory = fs::current_path() / "real/assets/record";
  }
  if (directory.empty()) {
    throw std::runtime_error("Cannot find real/assets/record; pass an explicit CSV output path");
  }
  fs::create_directories(directory);

  // 文件名用设备本地时间；同一秒内已有记录时加序号。
  const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  const auto *local = std::localtime(&now);
  if (!local) throw std::runtime_error("Cannot get local time for CSV filename");
  std::ostringstream name;
  name << "vio_" << std::put_time(local, "%Y%m%d_%H%M%S");
  const auto stem = name.str();
  auto path = directory / (stem + ".csv");
  for (unsigned i = 1; fs::exists(path); ++i) {
    path = directory / (stem + "_" + std::to_string(i) + ".csv");
  }
  return path;
}

// 加载 OpenVINS，并按图像时间戳和标定的时间偏移读取 IMU 数据。
class VioEstimator {
 public:
  VioEstimator(const YAML::Node &config, int width, int height, io::ProtocolVersion version)
      : VioEstimator(vio::load_options(config, width, height), version) {}

  std::optional<vio::Estimate> update(const io::Camera::Frame &frame, io::Serial &serial)
  {
    const auto frame_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      frame.received_at.time_since_epoch()).count();
    const double imu_cutoff_s = frame_ns * 1e-9 + camera_imu_offset_;
    while (last_imu_ns < 0 || last_imu_ns * 1e-9 <= imu_cutoff_s) {
      // 等待 IMU 覆盖当前图像时间。断流超过两秒后通过异常报告。
      const auto batch = serial.read_imu_for(std::chrono::milliseconds(2000));
      if (batch.packets.empty()) continue;
      if (protocol_version_ == io::ProtocolVersion::v2) {
        // v2 每个包带有独立采样时刻，按序号顺序喂入所有新样本。
        // 飞控时间戳可能是 MCU 启动时钟，先用主机收包时刻估计偏移。
        clock_.observe(batch.received_at_ns, batch.packets.back().sample_timestamp_ns);
        bool advanced = false;
        for (const auto &packet : batch.packets) {
          const auto timestamp_ns = clock_.toHost(packet.sample_timestamp_ns);
          if (timestamp_ns <= last_imu_ns || timestamp_ns <= 0) {
            ++skipped_packets;
            continue;
          }
          feed_packet(packet, timestamp_ns);
          advanced = true;
        }
        if (!advanced) continue;
      } else {
        // v1 没有采样时间戳。同一批只使用最后一个样本并沿用主机收包时间，
        // 避免给多个样本赋同一时间，也不猜测采样间隔。
        if (batch.received_at_ns <= last_imu_ns) {
          skipped_packets += batch.packets.size();
          continue;
        }
        skipped_packets += batch.packets.size() - 1;
        feed_packet(batch.packets.back(), batch.received_at_ns);
      }
    }

    const auto processing_started = std::chrono::steady_clock::now();
    cv::Mat gray = frame.image;
    if (gray.type() != CV_8UC1) cv::cvtColor(frame.image, gray, cv::COLOR_BGR2GRAY);
    // 同一对象依次接收 IMU 和图像，内部状态在帧间持续保留。
    vio::feed_frame(manager_, frame_ns, gray);
    auto estimate = vio::get_estimate(manager_);
    // 独立查询可能拿到上一帧结果；允许短时间年龄，但不要用精确浮点相等丢帧。
    if (estimate) {
      const double age = frame_ns * 1e-9 - estimate->camera_time_s;
      if (age < -0.05 || age > 0.15) estimate.reset();
    }
    if (estimate && (!estimate->position_in_local_m.allFinite() ||
        !estimate->velocity_in_local_m_s.allFinite() ||
        !estimate->local_to_imu_rotation.allFinite())) {
      throw std::runtime_error("OpenVINS returned a non-finite estimate");
    }
    processing_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - processing_started).count();
    return estimate;
  }

  std::size_t imu_samples = 0, skipped_packets = 0;
  double processing_ms = 0.0, max_imu_gap_s = 0.0;

 private:
  explicit VioEstimator(ov_msckf::VioManagerOptions options, io::ProtocolVersion version)
      : camera_imu_offset_(options.calib_camimu_dt), manager_(options), protocol_version_(version) {}

  void feed_packet(const io::RxPacket &packet, std::int64_t timestamp_ns)
  {
    io::ImuData sample{};
    sample.timestamp_ns = timestamp_ns;
    std::copy(packet.angular_velocity_rad_s.begin(), packet.angular_velocity_rad_s.end(),
      sample.angular_velocity_rad_s.begin());
    std::copy(packet.specific_force_m_s2.begin(), packet.specific_force_m_s2.end(),
      sample.specific_force_m_s2.begin());
    vio::feed_imu(manager_, sample);
    ++imu_samples;
    if (last_imu_ns >= 0) {
      max_imu_gap_s = std::max(max_imu_gap_s, (sample.timestamp_ns - last_imu_ns) * 1e-9);
    }
    last_imu_ns = sample.timestamp_ns;
  }

  double camera_imu_offset_;
  ov_msckf::VioManager manager_;
  io::ProtocolVersion protocol_version_;
  tools::ClockAligner clock_;
  std::int64_t last_imu_ns = -1;
};

// 将轨迹写入 CSV，并定期报告图像、IMU 和 VIO 输出频率。
class VioRecorder {
 public:
  explicit VioRecorder(const fs::path &output_path) : log(output_path)
  {
    if (!log) throw std::runtime_error("Cannot open trajectory CSV");
    const char *header = "camera_time_s,px_m,py_m,pz_m,qw,qx,qy,qz,vx_m_s,vy_m_s,vz_m_s,"
                 "frame_processing_ms,estimate_interval_s,max_imu_gap_s,skipped_packets_total,camera_age_ms\n";
    std::cout << header;
    log << header << std::fixed << std::setprecision(9);
    std::cerr << "Waiting for OpenVINS initialization. Keep the camera in a textured scene.\n";
    std::cout << std::fixed << std::setprecision(9);
  }

  void record(const io::Camera::Frame &frame, const std::optional<vio::Estimate> &estimate,
              VioEstimator &vio)
  {
    ++frames;
    if (estimate) ++estimates;
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_report).count();
    if (elapsed >= 1.0) {
      std::cerr << (estimate ? "VIO tracking" : "Waiting for valid VIO estimate")
                << " | camera processed Hz=" << (frames - interval_frames) / elapsed
                << " | IMU fed Hz=" << (vio.imu_samples - interval_imu) / elapsed
                << " | estimates Hz=" << (estimates - interval_estimates) / elapsed
                << " | skipped IMU packets=" << vio.skipped_packets << '\n';
      last_report = now;
      interval_frames = frames;
      interval_imu = vio.imu_samples;
      interval_estimates = estimates;
    }
    if (!estimate) return;
    const double estimate_interval_s = previous_estimate_s == 0.0 ? 0.0 :
      estimate->camera_time_s - previous_estimate_s;
    previous_estimate_s = estimate->camera_time_s;

    const auto &p = estimate->position_in_local_m;
    const auto &v = estimate->velocity_in_local_m_s;
    const Eigen::Quaterniond q(estimate->local_to_imu_rotation);
    // 按 OpenVINS 约定，四元数将 VIO 局部坐标系的向量转到 IMU 坐标系。
    const double camera_age_ms =
      std::chrono::duration<double, std::milli>(now - frame.received_at).count();
    auto write_row = [&](std::ostream &out) {
      out << estimate->camera_time_s << ',' << p.x() << ',' << p.y() << ',' << p.z()
          << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z()
          << ',' << v.x() << ',' << v.y() << ',' << v.z()
          << ',' << vio.processing_ms << ',' << estimate_interval_s
          << ',' << vio.max_imu_gap_s << ',' << vio.skipped_packets << ',' << camera_age_ms
          << '\n' << std::flush;
    };
    write_row(std::cout);
    write_row(log);
    if (!log) throw std::runtime_error("Trajectory CSV write failed");
    vio.max_imu_gap_s = 0.0;
  }

 private:
  std::ofstream log;
  std::size_t frames = 0, estimates = 0;
  std::size_t interval_frames = 0, interval_estimates = 0, interval_imu = 0;
  double previous_estimate_s = 0.0;
  std::chrono::steady_clock::time_point last_report = std::chrono::steady_clock::now();
};
}  // 匿名命名空间

int main(int argc, char **argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  fs::path config_path = cli.get<std::string>(0);
  fs::path output_path = cli.get<std::string>(1);
  const bool all_vision = cli.get<bool>("all-vision");
  if (!cli.check() || config_path.empty() || output_path.empty()) {
    cli.printErrors();
    cli.printMessage();
    return 1;
  }

  try {
    if (!cli.has("@config-path") && !fs::is_regular_file(config_path)) {
      if (fs::is_regular_file("configs/main.yaml")) {
        config_path = "configs/main.yaml";
      } else if (fs::is_regular_file("../configs/main.yaml")) {
        config_path = "../configs/main.yaml";
      }
    }
    if (output_path == "auto") output_path = default_output_path(config_path);
    std::cerr << "Config: " << config_path << '\n'
              << "Trajectory CSV: " << output_path << std::endl;
    const auto config = tools::load(config_path.string());
    const auto camera_config = config["camera"];
    const auto serial_config = config["serial"];
    const int width = tools::read<int>(camera_config, "image_width");
    const int height = tools::read<int>(camera_config, "image_height");
    const auto serial_version = io::protocol_version_from_int(
      rm_drone::get(serial_config, "protocol_version", 2));
    VioEstimator vio(config, width, height, serial_version);
    io::Camera camera(tools::read<std::string>(camera_config, "device"), width, height,
      rm_drone::get(camera_config, "rotation_deg", 0));
    io::Serial serial(tools::read<std::string>(serial_config, "device"),
      tools::read<int>(serial_config, "baud"), io::Serial::ReceiveMode::imu, serial_version);
    VioRecorder recorder(output_path);
    tools::Telemetry telemetry(rm_drone::get(config, "debug", false), "vio_test", true);

    // 可选台架压测共用相机。三个模块在同一线程按顺序处理同一帧。
    std::optional<vision::Detector> detector;
    std::optional<vision::Solver> solver;
    rm_drone::CameraCalibration calibration;
    int dictionary = 0, marker_id = 0;
    float marker_side = 0;
    if (all_vision) {
      std::string error;
      if (!rm_drone::loadCameraCalibration(config_path.string(), calibration, &error))
        throw std::invalid_argument(error);
      detector.emplace(config_path.string());
      solver.emplace(config_path.string());
      const auto settings = config["vision"];
      dictionary = tools::read<int>(settings, "landing_dictionary_id");
      marker_id = tools::read<int>(settings, "landing_marker_id");
      marker_side = tools::read<float>(settings, "landing_marker_side_m");
      if (!std::isfinite(marker_side) || marker_side <= 0)
        throw std::invalid_argument("landing_marker_side_m must be positive and finite");
      std::cerr << "All-vision bench test enabled\n";
    }
    auto last_vision_report = std::chrono::steady_clock::now();

    // 主循环按采集、估计、记录的顺序运行。
    while (true) {
      const auto frame = camera.read_frame();
      const auto estimate = vio.update(frame, serial);
      // VIO 输入在入口转换为通用调试位姿，Telemetry 不依赖 OpenVINS。
      if (telemetry.enabled()) {
        std::optional<tools::Telemetry::Pose> pose;
        if (estimate) pose = tools::Telemetry::make_pose(estimate->camera_time_s,
          estimate->position_in_local_m, estimate->velocity_in_local_m_s,
          Eigen::Quaterniond(estimate->local_to_imu_rotation.transpose()));
        telemetry.publish(frame.image, {{"VIO 处理 / ms", vio.processing_ms},
          {"IMU 最大间隔 / ms", vio.max_imu_gap_s * 1000.0},
          {"丢弃 IMU 包", static_cast<double>(vio.skipped_packets)}}, pose);
      }
      if (all_vision) {
        const auto start = std::chrono::steady_clock::now();
        cv::Mat color = frame.image;
        if (color.channels() == 1) cv::cvtColor(frame.image, color, cv::COLOR_GRAY2BGR);
        const auto armors = solver->solve(detector->detect(color),
          std::chrono::duration<double>(frame.received_at.time_since_epoch()).count());
        const auto armor_done = std::chrono::steady_clock::now();
        const auto marker = landing::detect_marker(frame.image, calibration.intrinsics,
          calibration.distortion, dictionary, marker_id, marker_side);
        const auto marker_done = std::chrono::steady_clock::now();
        if (marker_done - last_vision_report >= std::chrono::seconds(1)) {
          std::cerr << "armor_poses=" << armors.armors.size()
                    << " marker_pose=" << marker.has_value()
                    << " armor_ms=" << std::chrono::duration<double, std::milli>(armor_done - start).count()
                    << " aruco_ms=" << std::chrono::duration<double, std::milli>(marker_done - armor_done).count()
                    << '\n';
          last_vision_report = marker_done;
        }
      }
      recorder.record(frame, estimate, vio);
    }
  } catch (const std::exception &error) {
    std::cerr << "vio_test: " << error.what() << '\n';
    return 1;
  }
}
