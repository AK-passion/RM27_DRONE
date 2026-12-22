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
struct CameraCalibration
{
  int width{-1};
  int height{-1};
  cv::Mat intrinsics;    // 3x3 CV_64F
  cv::Mat distortion;    // 1xN CV_64F
  // 正向图像的 OpenCV 光学系到机体 FRD（前、右、下），平移单位 m。
  Eigen::Isometry3d body_from_camera{Eigen::Isometry3d::Identity()};
};

// 从同一份配置读取内参与外参。参数无效时抛出异常，调用方不会得到半初始化的标定。
CameraCalibration loadCameraCalibration(const YAML::Node &config);

}  // namespace rm_drone
