// 中文导读（marker）：墙码识别与标记到相机的相对位姿求解。
// 墙码位姿接口：r_vec 是 Rodrigues 旋转向量，t_vec 是平移；结果表示标记坐标到相机坐标的变换。
#pragma once
#include "tools/camera_calibration.hpp"
#include "tools/vision_types.hpp"
#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <optional>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

namespace landing
{

struct MarkerLimits {
  double min_distance_m, max_distance_m, max_error_px;
  bool require_front = true;
};

struct MarkerConfig {
  int dictionary, id;
  float side_m;  // 黑色外框边长，不含白边
  MarkerLimits limits;
};

MarkerConfig loadMarkerConfig(const YAML::Node &config);

// 跟随程序使用的 ArUco 入口，独立观测和标定仍可直接调用 detect_marker。
class MarkerDetector {
 public:
  explicit MarkerDetector(const std::string &config_path);
  explicit MarkerDetector(const YAML::Node &config);
  rm_drone::Detection detect(const cv::Mat &image, rm_drone::TimePoint captured) const;
  const rm_drone::CameraCalibration &calibration() const { return cal_; }

 private:
  MarkerConfig marker_;
  rm_drone::CameraCalibration cal_;
};

struct MarkerObservation
{
  cv::Vec3d r_vec;  // Rodrigues 旋转向量（rad）
  cv::Vec3d t_vec;  // 标记原点在相机光学系中的坐标（m）
  std::vector<cv::Point2f> corners;  // 图像角点，顺序与三维方形角点一致
  double reprojection_error{0.0};  // px
  int id{-1};
  double distance_m{};  // 光心到码中心
  double side_px{};     // 四条边的平均像素长度
  double normal_dot{};  // 码面外法线点乘光心到码中心的向量，负值表示正面
  Eigen::Isometry3d camera_from_marker = Eigen::Isometry3d::Identity();

  // 质量筛选不丢弃观测，调用方仍可查看未通过的各项指标。
  bool valid(const MarkerLimits &limits, const char **status = nullptr) const;
  Eigen::Isometry3d body_from_marker(const Eigen::Isometry3d &body_from_camera) const
  {
    return body_from_camera * camera_from_marker;
  }
};

// 返回匹配的图像角点、相对位姿和平均重投影误差（px）。
std::optional<MarkerObservation> detect_marker(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m,
  cv::SolvePnPMethod method = cv::SOLVEPNP_IPPE_SQUARE,
  const char **status = nullptr);

}  // namespace landing
