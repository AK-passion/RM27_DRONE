// 降落观测接口：封装墙码检测、观测质量筛选和坐标转换，供任务侧使用。
#pragma once
// Monocular landing feedback from a single ArUco/AprilTag marker on the pad.
// The camera is the same fixed oblique color camera used for VIO and armor
// detection; no depth or downward camera is assumed. The marker side length is
// the metric scale, so it must be measured accurately.
//
// Frames: `T_body_camera` is body <- camera optical, `T_map_body` is map <- body
// at the image timestamp. The marker frame is the PnP target frame (x right,
// y up, z out of the marker plane).
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include "tools/types.hpp"

namespace rm_drone
{

struct MarkerLandingConfig
{
  int dictionary_id{0};        // cv::aruco::DICT_4X4_50
  int marker_id{0};
  double marker_side_m{0.10};
  Vec3 marker_offset_m{Vec3::Zero()};  // marker centre -> pad contact point, marker frame
  double min_distance_m{0.12};
  double max_distance_m{4.0};
  double max_reprojection_error_px{3.0};
};

// Reads configSection(root, "vision"); landing_* keys.
bool loadMarkerLandingConfig(const YAML::Node & root, MarkerLandingConfig & config);

class MarkerLandingDetector
{
public:
  explicit MarkerLandingDetector(const MarkerLandingConfig & config);

  // Returns nullopt when no unique marker, invalid PnP, or gated measurement.
  // `has_error` is always true on success; `has_position` requires pose_ok.
  std::optional<LandingMeasurement> detect(
    const cv::Mat & bgr, const cv::Mat & K, const cv::Mat & D,
    const Eigen::Isometry3d & T_body_camera,
    const Eigen::Isometry3d & T_map_body, bool pose_ok,
    double stamp_s, cv::Mat * debug_image = nullptr) const;

  const MarkerLandingConfig & config() const {return cfg_;}

private:
  MarkerLandingConfig cfg_;
};

}  // namespace rm_drone
