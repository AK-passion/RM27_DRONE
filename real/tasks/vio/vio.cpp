// 把项目数据转换为 OpenVINS 输入。时间从纳秒转秒；图像必须为单通道 8 位灰度。
#include "tasks/vio/vio.hpp"
#include "core/VioManager.h"
#include "state/State.h"
#include "types/IMU.h"
#include "utils/sensor_data.h"
#include <stdexcept>

#include "tools/config.hpp"

#include "utils/opencv_yaml_parse.h"
#include <cmath>
#include <memory>
#include <vector>

namespace vio {

ov_msckf::VioManagerOptions load_options(const YAML::Node &config, int width, int height)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("Set camera.image_width and image_height to the calibrated resolution");
  }

  const auto settings = config["vio"];
  if (!settings.IsMap() || !settings["cam0"].IsMap() || !settings["imu0"].IsMap()) {
    throw std::invalid_argument("Expected vio.cam0 and vio.imu0 in main.yaml");
  }
  const auto resolution = tools::read<std::vector<int>>(settings["cam0"], "resolution");
  if (resolution.size() != 2 || resolution[0] != width || resolution[1] != height) {
    throw std::invalid_argument("Capture resolution differs from vio.cam0.resolution");
  }

  YAML::Emitter emitter;
  emitter.SetSeqFormat(YAML::Flow);
  emitter << settings;
  if (!emitter.good()) throw std::runtime_error("Cannot serialize VIO settings");

  const std::string document = std::string("%YAML:1.0\n---\n") + emitter.c_str() + "\n";
  auto storage = std::make_shared<cv::FileStorage>(
    document, cv::FileStorage::READ | cv::FileStorage::MEMORY);
  if (!storage->isOpened()) throw std::runtime_error("Cannot parse VIO settings");
  auto parser = std::make_shared<ov_core::YamlParser>(storage);
  ov_msckf::VioManagerOptions options;
  options.print_and_load(parser);
  if (!parser->successful() || options.state_options.num_cameras != 1 ||
      options.use_mask || !std::isfinite(options.calib_camimu_dt)) {
    throw std::invalid_argument("Expected a valid monocular OpenVINS configuration without a mask");
  }
  options.use_multi_threading_subs = false;
  return options;
}

void feed_imu(ov_msckf::VioManager &manager, const io::ImuData &sample) {
  ov_core::ImuData data;
  data.timestamp = sample.timestamp_ns * 1e-9;
  data.wm = Eigen::Map<const Eigen::Vector3d>(sample.angular_velocity_rad_s.data());
  data.am = Eigen::Map<const Eigen::Vector3d>(sample.specific_force_m_s2.data());
  manager.feed_measurement_imu(data);
}

void feed_frame(ov_msckf::VioManager &manager, std::int64_t timestamp_ns, const cv::Mat &gray) {
  if (gray.empty() || gray.type() != CV_8UC1)
    throw std::invalid_argument("VIO requires a mono8 image");

  ov_core::CameraData frame;
  frame.timestamp = timestamp_ns * 1e-9;
  frame.sensor_ids = {0};
  frame.images = {gray};
  frame.masks = {cv::Mat::zeros(gray.size(), CV_8UC1)};
  manager.feed_measurement_camera(frame);
}

std::optional<Estimate> get_estimate(ov_msckf::VioManager &manager) {
  if (!manager.initialized()) return std::nullopt;
  const auto state = manager.get_state();
  return Estimate{state->_timestamp, state->_imu->pos(), state->_imu->Rot(),
                  state->_imu->vel()};
}

}  // namespace vio
