#pragma once

#include <optional>
#include <vector>
#include <opencv2/core.hpp>

namespace landing
{

struct MarkerPose
{
  cv::Vec3d rotation;
  cv::Vec3d translation;
};

struct MarkerObservation
{
  cv::Vec3d rotation;
  cv::Vec3d translation;
  std::vector<cv::Point2f> corners;  // marker image corners, same order as the object square
  double reprojection_error{0.0};
};

std::optional<MarkerPose> estimate_marker_pose(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m);

// Same PnP as estimate_marker_pose, but also returns the matched image corners
// and mean reprojection error so a landing controller can gate the measurement.
std::optional<MarkerObservation> detect_marker(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m);

}  // namespace landing
