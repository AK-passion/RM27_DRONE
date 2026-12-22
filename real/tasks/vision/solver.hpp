#pragma once
#include "tasks/vision/detector.hpp"
#include "tools/camera_calibration.hpp"
#include "tools/vision_types.hpp"

namespace vision {

// 统一使用相机标定参数，计算图像观测的相机系位姿。
class Solver {
public:
  explicit Solver(const std::string &config_path);
  explicit Solver(const YAML::Node &root);
  rm_drone::ArmorDetectionArray solve(const std::vector<Armor> &armors, double stamp_s) const;
  // 仅用于固定机库引导。多候选时不挑选目标，保留角点和拒绝原因。
  rm_drone::Detection solve_panel(std::vector<Armor> candidates, rm_drone::TimePoint captured) const;
  const rm_drone::CameraCalibration &calibration() const { return calibration_; }
private:
  rm_drone::CameraCalibration calibration_;
  double small_width_, large_width_, height_, min_distance_, max_distance_, max_error_;
};

}  // namespace vision
