#pragma once

#include "core/VioManager.h"
#include <filesystem>
#include <yaml-cpp/yaml.h>

namespace vio {

ov_msckf::VioManagerOptions load_options(const YAML::Node &config,
  const std::filesystem::path &config_dir, int width, int height);

}  // namespace vio
