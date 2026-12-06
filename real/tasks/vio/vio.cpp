// 中文导读（vio）：读取配置、转换测量输入并查询最近一次定位。
// 把项目数据转换为 OpenVINS 输入。时间从纳秒转秒；图像必须为单通道 8 位灰度。
#include "tasks/vio/vio.hpp"
#include "core/VioManager.h"
#include "state/State.h"
#include "types/IMU.h"
#include "utils/sensor_data.h"
#include <stdexcept>

#include "tools/config.hpp"

#include "utils/opencv_yaml_parse.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace vio {

ov_msckf::VioManagerOptions load_options(const YAML::Node &config, int width, int height)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("Set camera.image_width and image_height to the calibrated resolution");
  }

  auto settings = YAML::Clone(config["vio"]);
  if (!settings.IsMap() || !settings["cam0"].IsMap() || !settings["imu0"].IsMap()) {
    throw std::invalid_argument("Expected vio.cam0 and vio.imu0 in main.yaml");
  }
  const auto camera = config["camera"];
  if (tools::read<int>(camera, "image_width") != width ||
      tools::read<int>(camera, "image_height") != height) {
    throw std::invalid_argument("Capture resolution differs from camera calibration");
  }
  const auto matrix = camera["camera_matrix"];
  std::vector<double> k;
  if (matrix.IsMap()) {
    if (matrix["rows"].as<int>() != 3 || matrix["cols"].as<int>() != 3) {
      throw std::invalid_argument("camera_matrix must be 3x3");
    }
    k = tools::read<std::vector<double>>(matrix, "data");
  } else if (matrix.IsSequence() && matrix.size() == 3 && matrix[0].IsSequence()) {
    for (const auto &row : matrix) {
      const auto values = row.as<std::vector<double>>();
      if (values.size() != 3) throw std::invalid_argument("camera_matrix must be 3x3");
      k.insert(k.end(), values.begin(), values.end());
    }
  } else {
    k = tools::read<std::vector<double>>(camera, "camera_matrix");
  }
  if (k.size() != 9 || !std::all_of(k.begin(), k.end(), [](double v) { return std::isfinite(v); }) ||
      k[0] <= 0 || k[4] <= 0 || std::abs(k[1]) > 1e-9 || std::abs(k[3]) > 1e-9 ||
      std::abs(k[6]) > 1e-9 || std::abs(k[7]) > 1e-9 || std::abs(k[8] - 1) > 1e-9) {
    throw std::invalid_argument("camera_matrix requires finite pinhole intrinsics");
  }
  if (tools::read<std::string>(camera, "camera_model") != "pinhole" ||
      tools::read<std::string>(camera, "distortion_model") != "radtan") {
    throw std::invalid_argument("Expected camera model pinhole/radtan");
  }
  const auto distortion = tools::read<std::vector<double>>(camera, "distortion_coefficients");
  if (distortion.size() != 4 ||
      !std::all_of(distortion.begin(), distortion.end(), [](double v) { return std::isfinite(v); })) {
    throw std::invalid_argument("Expected four finite distortion coefficients [k1,k2,p1,p2]");
  }
  auto cam0 = settings["cam0"];
  cam0["camera_model"] = "pinhole";
  cam0["distortion_model"] = "radtan";
  cam0["intrinsics"] = std::vector<double>{k[0], k[4], k[2], k[5]};
  cam0["distortion_coeffs"] = distortion;
  cam0["resolution"] = std::vector<int>{width, height};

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
  // 复用 OpenVINS 的参数转换与标定加载逻辑。
  options.print_and_load(parser);
  if (!parser->successful() || options.state_options.num_cameras != 1 ||
      options.use_mask || !std::isfinite(options.calib_camimu_dt)) {
    throw std::invalid_argument("Expected a valid monocular OpenVINS configuration without a mask");
  }
  options.use_multi_threading_subs = false;
  return options;
}

void feed_imu(ov_msckf::VioManager &manager, const io::ImuData &sample) {
  // 构造 OpenVINS 原生测量。数据在赋值时复制，时间从纳秒换算为秒。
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
  // cv::Mat 共享图像像素缓冲区，调用期间应保证图像内容稳定。
  frame.images = {gray};
  // 全零掩膜表示整幅图像均允许提取特征。
  frame.masks = {cv::Mat::zeros(gray.size(), CV_8UC1)};
  manager.feed_measurement_camera(frame);
}

std::optional<Estimate> get_estimate(ov_msckf::VioManager &manager) {
  // 初始化尚未完成时，调用方拿不到有效定位。
  if (!manager.initialized()) return std::nullopt;
  const auto state = manager.get_state();
  return Estimate{state->_timestamp, state->_imu->pos(), state->_imu->Rot(),
                  state->_imu->vel()};
}

}  // namespace vio
