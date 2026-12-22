// 中文导读（marker）：墙码识别与标记到相机的相对位姿求解。
// 单目墙码定位：已知码边长和相机内参后，用角点求解标记相对相机的位姿。
#include "tasks/localization/marker.hpp"

#include "tools/config.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

namespace landing {
namespace {
// OpenCV Rodrigues 向量转换成相机光学系下的刚体位姿。
Eigen::Isometry3d camera_pose(const cv::Vec3d &r_vec, const cv::Vec3d &t_vec)
{
  cv::Matx33d rotation;
  cv::Rodrigues(r_vec, rotation);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      pose.linear()(row, col) = rotation(row, col);
  pose.translation() = Eigen::Vector3d(t_vec[0], t_vec[1], t_vec[2]);
  return pose;
}

}  // namespace

MarkerConfig loadMarkerConfig(const YAML::Node &config)
{
  const auto v = rm_drone::configSection(config, "vision");
  MarkerConfig marker{
    tools::read<int>(v, "landing_dictionary_id"),
    tools::read<int>(v, "landing_marker_id"),
    tools::read<float>(v, "landing_marker_side_m"),
    {tools::read<double>(v, "landing_min_distance"),
     tools::read<double>(v, "landing_max_distance"),
     tools::read<double>(v, "landing_max_reprojection_error")}};
  const auto &l = marker.limits;
  if (!(marker.side_m > 0 && l.min_distance_m > 0 && l.max_distance_m > l.min_distance_m &&
        l.max_error_px > 0) || !std::isfinite(marker.side_m) ||
      !std::isfinite(l.max_distance_m) || !std::isfinite(l.max_error_px))
    throw std::invalid_argument("Invalid marker size or observation limits");
  return marker;
}

MarkerDetector::MarkerDetector(const std::string &path)
  : MarkerDetector(tools::load(path)) {}

MarkerDetector::MarkerDetector(const YAML::Node &config)
  : marker_(loadMarkerConfig(config)), cal_(rm_drone::loadCameraCalibration(config)) {}

rm_drone::Detection MarkerDetector::detect(const cv::Mat &image, rm_drone::TimePoint captured) const
{
  rm_drone::Detection result;
  result.observation.captured = captured;
  result.id = marker_.id;
  const char *status = "NO_MARKER";
  auto marker = detect_marker(image, cal_.intrinsics, cal_.distortion, marker_.dictionary,
    marker_.id, marker_.side_m, cv::SOLVEPNP_ITERATIVE, &status);
  if (marker) {
    result.observation.distance_m = marker->distance_m;
    result.observation.reprojection_error_px = marker->reprojection_error;
    if (marker->valid(marker_.limits, &status))
      result.observation.body_from_target = marker->body_from_marker(cal_.body_from_camera);
    result.corners = std::move(marker->corners);
    result.width_m = result.height_m = marker_.side_m;
    result.label = "ID " + std::to_string(marker_.id);
  }
  result.status = status;
  return result;
}

bool MarkerObservation::valid(const MarkerLimits &limits, const char **status) const
{
  const char *reason = nullptr;
  if (!(distance_m >= limits.min_distance_m && distance_m <= limits.max_distance_m))
    reason = "RANGE_REJECT";
  else if (!(reprojection_error <= limits.max_error_px))
    reason = "REPROJ_REJECT";
  else if (limits.require_front && !(normal_dot < 0))
    reason = "NORMAL_REJECT";
  if (status) *status = reason ? reason : "OK";
  return !reason;
}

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
  observation.id = marker_id;
  observation.corners = std::move(corners[found - ids.begin()]);
  observation.side_px = cv::arcLength(observation.corners, true) / 4;
  observation.distance_m = cv::norm(observation.t_vec);
  observation.camera_from_marker = camera_pose(observation.r_vec, observation.t_vec);
  const auto &pose = observation.camera_from_marker;
  observation.normal_dot = pose.linear().col(2).dot(pose.translation());
  if (!pose.matrix().allFinite() || !std::isfinite(observation.normal_dot) ||
      !std::isfinite(observation.distance_m) || !std::isfinite(observation.side_px))
    return std::nullopt;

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

}  // namespace landing
