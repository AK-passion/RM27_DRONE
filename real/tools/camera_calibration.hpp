// 中文导读（camera_calibration）：读取相机内参、畸变和安装外参。
// 相机标定接口：集中读取内参、畸变和安装外参，坐标转换前应确认矩阵方向。
#pragma once
#include <yaml-cpp/yaml.h>
// Loads real/configs/main.yaml (camera section). One physical color camera
// is shared by ArUco, armor detection and landing; all consumers must use this
// single calibration instead of their own copies of xyz/pitch.
#include <string>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace rm_drone
{
// Accepts rows of values, a flat sequence, or the legacy rows/cols/data map.
cv::Mat readCalibrationMatrix(const YAML::Node & node, int flat_rows = 1);

// 仅适用于视场不变的等比例缩放。
void scaleIntrinsics(cv::Mat & k, const YAML::Node & camera, cv::Size size);

struct CameraCalibration
{
  int width{-1};
  int height{-1};
  cv::Mat intrinsics;    // 3x3 CV_64F
  cv::Mat distortion;    // 1xN CV_64F
  // 正向图像的 OpenCV 光学系到机体 FRD（前、右、下），平移单位 m。
  bool has_body_from_camera{false};
  Eigen::Isometry3d body_from_camera{Eigen::Isometry3d::Identity()};
};

// Returns false with a diagnostic in `error` on missing/invalid fields. The
// calibration must include positive image_width/image_height and a rigid
// T_body_from_camera.
bool loadCameraCalibration(const std::string & path, CameraCalibration & calibration, std::string * error = nullptr);

}  // namespace rm_drone
