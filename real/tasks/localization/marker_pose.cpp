// 单目墙码定位：已知码边长和相机内参后，用角点求解标记相对相机的位姿。
#include "tasks/localization/marker_pose.hpp"

#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

namespace landing {

std::optional<MarkerObservation> detect_marker(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m)
{
  const auto markers = cv::aruco::getPredefinedDictionary(dictionary);
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  // OpenCV >= 4.7 returns a Dictionary value and deprecated detectMarkers().
  cv::aruco::ArucoDetector detector(markers);
  detector.detectMarkers(image, corners, ids);
#else
  cv::aruco::detectMarkers(image, markers, corners, ids);
#endif

  const auto found = std::find(ids.begin(), ids.end(), marker_id);
  if (found == ids.end() || std::count(ids.begin(), ids.end(), marker_id) != 1) {
    return std::nullopt;
  }

  const float half = side_m / 2;
  const std::vector<cv::Point3f> square{
    {-half, half, 0}, {half, half, 0}, {half, -half, 0}, {-half, -half, 0}};
  MarkerObservation observation;
  if (!cv::solvePnP(square, corners[found - ids.begin()], intrinsics, distortion,
      observation.r_vec, observation.t_vec, false, cv::SOLVEPNP_IPPE_SQUARE) ||
      !cv::checkRange(cv::Mat(observation.r_vec)) ||
      !cv::checkRange(cv::Mat(observation.t_vec)) || observation.t_vec[2] <= 0) {
    return std::nullopt;
  }
  observation.corners = corners[found - ids.begin()];

  std::vector<cv::Point2f> projected;
  cv::projectPoints(square, observation.r_vec, observation.t_vec,
    intrinsics, distortion, projected);
  double error = 0.0;
  for (std::size_t i = 0; i < projected.size() && i < observation.corners.size(); ++i) {
    error += cv::norm(projected[i] - observation.corners[i]);
  }
  observation.reprojection_error = projected.empty() ? 0.0 :
    error / static_cast<double>(projected.size());
  if (!std::isfinite(observation.reprojection_error)) {return std::nullopt;}
  return observation;
}

std::optional<MarkerPose> estimate_marker_pose(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m)
{
  const auto observation = detect_marker(image, intrinsics, distortion, dictionary, marker_id, side_m);
  if (!observation) {return std::nullopt;}
  return MarkerPose{observation->r_vec, observation->t_vec};
}

}  // namespace landing
