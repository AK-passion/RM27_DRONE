// 中文导读（marker）：墙码识别与标记到相机的相对位姿求解。
// 单目墙码定位：已知码边长和相机内参后，用角点求解标记相对相机的位姿。
#include "tasks/localization/marker.hpp"

#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

namespace landing {

std::optional<MarkerObservation> detect_marker(
  const cv::Mat &image, const cv::Mat &intrinsics, const cv::Mat &distortion,
  int dictionary, int marker_id, float side_m,
  cv::SolvePnPMethod method, const char **status)
{
  const auto markers = cv::aruco::getPredefinedDictionary(dictionary);
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  // OpenCV 4.7 及以上使用 ArucoDetector；兼容旧版接口。
  cv::aruco::ArucoDetector detector(markers);
  detector.detectMarkers(image, corners, ids);
#else
  cv::aruco::detectMarkers(image, markers, corners, ids);
#endif

  // 仅接受唯一匹配的指定 ID。
  const auto found = std::find(ids.begin(), ids.end(), marker_id);
  if (found == ids.end() || std::count(ids.begin(), ids.end(), marker_id) != 1) {
    if (status) {
      *status = ids.empty() ? "NO_MARKER" : (found == ids.end() ? "ID_MISMATCH" : "DUPLICATE_ID");
    }
    return std::nullopt;
  }

  // 方形标记的三维角点：X 向右，Y 向上，Z 指向码外。
  const float half = side_m / 2;
  const std::vector<cv::Point3f> square{
    {-half, half, 0}, {half, half, 0}, {half, -half, 0}, {-half, -half, 0}};
  if (status) {*status = "PNP_FAILED";}
  MarkerObservation observation;
  if (!cv::solvePnP(square, corners[found - ids.begin()], intrinsics, distortion,
      observation.r_vec, observation.t_vec, false, method) ||
      !cv::checkRange(cv::Mat(observation.r_vec)) ||
      !cv::checkRange(cv::Mat(observation.t_vec)) || observation.t_vec[2] <= 0) {
    return std::nullopt;
  }
  observation.corners = corners[found - ids.begin()];

  // 将三维角点重新投影到图像，计算平均像素误差。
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
  if (status) {*status = "OK";}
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
