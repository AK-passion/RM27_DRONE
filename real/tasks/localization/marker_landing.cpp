// 降落观测处理：距离和重投影误差门限用于筛除不可靠观测。
#include "tasks/localization/marker_landing.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "tools/config.hpp"
#include "tools/math_utils.hpp"
#include "tasks/localization/marker_pose.hpp"

namespace rm_drone
{

bool loadMarkerLandingConfig(const YAML::Node & root, MarkerLandingConfig & config)
{
  const auto node = configSection(root, "vision");
  config.dictionary_id = get(node, "landing_dictionary_id", config.dictionary_id);
  config.marker_id = get(node, "landing_marker_id", config.marker_id);
  config.marker_side_m = get(node, "landing_marker_side_m", config.marker_side_m);
  const auto offset = getVec(node, "landing_marker_offset_m", {0.0, 0.0, 0.0});
  config.min_distance_m = get(node, "landing_min_distance", config.min_distance_m);
  config.max_distance_m = get(node, "landing_max_distance", config.max_distance_m);
  config.max_reprojection_error_px = get(node, "landing_max_reprojection_error", config.max_reprojection_error_px);

  if (offset.size() != 3 || !std::all_of(offset.begin(), offset.end(),
      [](double value) {return std::isfinite(value);}) ||
    !std::isfinite(config.marker_side_m) || config.marker_side_m <= 0 ||
    !std::isfinite(config.min_distance_m) || !std::isfinite(config.max_distance_m) ||
    config.min_distance_m < 0 || config.max_distance_m <= config.min_distance_m ||
    !std::isfinite(config.max_reprojection_error_px) || config.max_reprojection_error_px <= 0 ||
    config.dictionary_id < 0 || config.marker_id < 0) {
    return false;
  }
  config.marker_offset_m = Vec3(offset[0], offset[1], offset[2]);
  return true;
}

MarkerLandingDetector::MarkerLandingDetector(const MarkerLandingConfig & config)
: cfg_(config)
{
}

std::optional<LandingMeasurement> MarkerLandingDetector::detect(
  const cv::Mat & bgr, const cv::Mat & K, const cv::Mat & D,
  const Eigen::Isometry3d & T_body_camera,
  const Eigen::Isometry3d & T_map_body, bool pose_ok,
  double stamp_s, cv::Mat * debug_image) const
{
  if (bgr.empty() || K.rows != 3 || K.cols != 3 || !std::isfinite(stamp_s)) {return std::nullopt;}
  const auto observation = landing::detect_marker(
    bgr, K, D, cfg_.dictionary_id, cfg_.marker_id, static_cast<float>(cfg_.marker_side_m));
  if (!observation) {return std::nullopt;}

  const double distance = cv::norm(observation->t_vec);
  if (!std::isfinite(distance) || distance < cfg_.min_distance_m ||
    distance > cfg_.max_distance_m ||
    observation->reprojection_error > cfg_.max_reprojection_error_px) {
    return std::nullopt;
  }

  // camera <- marker (OpenCV pose), then body <- marker.
  Eigen::Isometry3d T_camera_marker = Eigen::Isometry3d::Identity();
  cv::Mat R_cv;
  cv::Rodrigues(observation->r_vec, R_cv);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      T_camera_marker.linear()(row, col) = R_cv.at<double>(row, col);
    }
  }
  T_camera_marker.translation() = Vec3(
    observation->t_vec[0], observation->t_vec[1], observation->t_vec[2]);
  if (!T_camera_marker.matrix().allFinite()) {return std::nullopt;}

  const Eigen::Isometry3d T_body_marker = T_body_camera * T_camera_marker;
  const Vec3 pad_in_body = T_body_marker * cfg_.marker_offset_m;
  // The marker is on the pad top: the pad must be below the body along body z.
  if (!pad_in_body.allFinite() || pad_in_body.z() > -0.05) {return std::nullopt;}
  if (pad_in_body.head<2>().norm() > 2.5 || std::abs(pad_in_body.z()) > 4.0) {return std::nullopt;}

  LandingMeasurement measurement;
  measurement.stamp_s = stamp_s;
  measurement.has_error = true;
  // mission expects (pad - body) for x/y and (body.z - pad.z) for z.
  measurement.error_body = Vec3(pad_in_body.x(), pad_in_body.y(), -pad_in_body.z());
  if (pose_ok && T_map_body.matrix().allFinite()) {
    measurement.has_position = true;
    measurement.position_map = T_map_body * pad_in_body;
  }

  if (debug_image && !debug_image->empty()) {
    std::vector<cv::Point> polygon;
    for (const auto & corner : observation->corners) {
      polygon.emplace_back(cv::Point(cvRound(corner.x), cvRound(corner.y)));
    }
    if (polygon.size() >= 4) {
      cv::polylines(*debug_image, std::vector<std::vector<cv::Point>>{polygon}, true,
        cv::Scalar(0, 255, 0), 2);
      cv::putText(*debug_image,
        cv::format("marker %d d=%.2fm e=%.2fpx", cfg_.marker_id, distance,
          observation->reprojection_error),
        polygon[0] + cv::Point(0, -8), cv::FONT_HERSHEY_SIMPLEX, 0.45,
        cv::Scalar(0, 255, 0), 1);
    }
  }
  return measurement;
}

}  // namespace rm_drone
