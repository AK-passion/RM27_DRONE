#pragma once
#include "tasks/vision/detector.hpp"
#include "tools/camera_calibration.hpp"
#include "tools/types.hpp"

namespace vision {

// 统一使用相机标定参数，计算图像观测的相机系位姿。
class Solver {
public:
  explicit Solver(const std::string &config_path);
  rm_drone::ArmorDetectionArray solve(const std::vector<Armor> &armors, double stamp_s) const;
private:
  rm_drone::CameraCalibration calibration_;
  double small_width_, large_width_, height_, min_distance_, max_distance_, max_error_;
};

}  // namespace vision
