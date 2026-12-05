#include "tasks/vio/config.hpp"

#include "utils/opencv_yaml_parse.h"
#include <opencv2/core.hpp>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;
namespace vio {
namespace {

class TemporaryConfig {
 public:
  TemporaryConfig()
  {
    auto pattern = (fs::temp_directory_path() / "rm27-vio-XXXXXX").string();
    if (!::mkdtemp(pattern.data())) throw std::runtime_error("Cannot create OpenVINS config directory");
    directory = pattern;
  }

  ~TemporaryConfig()
  {
    std::error_code error;
    fs::remove(directory / "vio.yaml", error);
    fs::remove(directory, error);
  }

  fs::path directory;
};

void write_config(const fs::path &path, const YAML::Node &vio_config)
{
  // OpenVINS 通过文件路径查找标定。两个路径指向同一份临时配置。
  auto document = YAML::Clone(vio_config);
  document["relative_config_imu"] = "vio.yaml";
  document["relative_config_imucam"] = "vio.yaml";
  YAML::Emitter emitter;
  emitter.SetSeqFormat(YAML::Flow);
  emitter << document;
  std::ofstream file(path);
  file << "%YAML:1.0\n---\n" << emitter.c_str() << '\n';
  file.close();
  if (!emitter.good() || !file) throw std::runtime_error("Cannot write OpenVINS config");
}

}  // namespace

ov_msckf::VioManagerOptions load_options(const YAML::Node &config,
  const fs::path &config_dir, int width, int height)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("Set camera.image_width and image_height to the calibrated resolution");
  }

  std::optional<TemporaryConfig> temporary;
  fs::path estimator_path;
  if (const auto settings = config["vio"]; settings.IsDefined()) {
    if (!settings.IsMap() || !settings["cam0"].IsMap() || !settings["imu0"].IsMap()) {
      throw std::invalid_argument("Expected vio.cam0 and vio.imu0 in main.yaml");
    }
    const auto resolution = settings["cam0"]["resolution"].as<std::vector<int>>();
    if (resolution.size() != 2 || resolution[0] != width || resolution[1] != height) {
      throw std::invalid_argument("Capture resolution differs from vio.cam0.resolution");
    }
    temporary.emplace();
    estimator_path = temporary->directory / "vio.yaml";
    write_config(estimator_path, settings);
  } else {
    estimator_path = (config_dir / config["openvins_config"].as<std::string>()).lexically_normal();
    cv::FileStorage estimator(estimator_path.string(), cv::FileStorage::READ);
    if (!estimator.isOpened()) throw std::runtime_error("Cannot open OpenVINS configuration");
    std::string chain;
    estimator["relative_config_imucam"] >> chain;
    cv::FileStorage camera((estimator_path.parent_path() / chain).string(), cv::FileStorage::READ);
    if (!camera.isOpened()) throw std::runtime_error("Cannot open camera-IMU calibration");
    std::vector<int> resolution;
    camera["cam0"]["resolution"] >> resolution;
    if (resolution.size() != 2 || resolution[0] != width || resolution[1] != height) {
      throw std::invalid_argument("Capture resolution differs from OpenVINS cam0.resolution");
    }
  }

  auto parser = std::make_shared<ov_core::YamlParser>(estimator_path.string());
  ov_msckf::VioManagerOptions options;
  options.print_and_load(parser);
  if (!parser->successful() || options.state_options.num_cameras != 1 ||
      options.use_mask || !std::isfinite(options.calib_camimu_dt)) {
    throw std::invalid_argument("Expected a valid monocular OpenVINS configuration without a mask");
  }
  options.use_multi_threading_subs = false;
  return options;
}

}  // namespace vio
