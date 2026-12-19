// 中文导读（marker）：墙码识别与标记到相机的相对位姿求解。
// 墙码位姿接口：r_vec 是 Rodrigues 旋转向量，t_vec 是平移；结果表示标记坐标到相机坐标的变换。
#pragma once

#include <optional>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

namespace landing
{

struct MarkerPose
{
  cv::Vec3d r_vec;  // Rodrigues 旋转向量（rad）
  cv::Vec3d t_vec;  // 标记原点在相机光学系中的坐标（m）
};

struct MarkerObservation
{
  cv::Vec3d r_vec;  // Rodrigues 旋转向量（rad）
  cv::Vec3d t_vec;  // 标记原点在相机光学系中的坐标（m）
  std::vector<cv::Point2f> corners;  // 图像角点，顺序与三维方形角点一致
  double reprojection_error{0.0};
};

std::optional<MarkerPose> estimate_marker_pose(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m);

// 返回匹配的图像角点、相对位姿和平均重投影误差（px）。
std::optional<MarkerObservation> detect_marker(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m,
  cv::SolvePnPMethod method = cv::SOLVEPNP_IPPE_SQUARE,
  const char **status = nullptr);

}  // namespace landing
