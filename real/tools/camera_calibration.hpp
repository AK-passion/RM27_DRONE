// 中文导读（camera_calibration）：读取相机内参、畸变和安装外参。
// 相机标定接口：集中读取内参、畸变和安装外参，坐标转换前应确认矩阵方向。
#pragma once
#include <yaml-cpp/yaml.h>
// Loads real/configs/main.yaml (camera section). One physical color camera
// is shared by VIO, armor detection and landing; all consumers must use this
// single calibration instead of their own copies of xyz/pitch.
#include <string>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace rm_drone
{
// Accepts rows of values, a flat sequence, or the legacy rows/cols/data map.
cv::Mat readCalibrationMatrix(const YAML::Node & node, int flat_rows = 1);

struct CameraCalibration
{
  int width{-1};
  int height{-1};
  cv::Mat intrinsics;    // 3x3 CV_64F
  cv::Mat distortion;    // 1xN CV_64F
  bool has_body_from_camera{false};
  Eigen::Isometry3d body_from_camera{Eigen::Isometry3d::Identity()};
  bool has_imu_from_camera{false};
  Eigen::Isometry3d imu_from_camera{Eigen::Isometry3d::Identity()};

  // body <- imu, derived from the two calibrated transforms when both exist.
  bool bodyFromImu(Eigen::Isometry3d & out) const;
};

// Returns false with a diagnostic in `error` on missing/invalid fields. The
// calibration must include positive image_width/image_height and a rigid
// T_body_from_camera; T_imu_from_camera is optional but required for VIO->body
// conversion in the runtime.
bool loadCameraCalibration(const std::string & path, CameraCalibration & calibration, std::string * error = nullptr);

}  // namespace rm_drone
