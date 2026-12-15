#pragma once
// Fixed-target tracker for the first strike milestone.
//
// The armor detector returns a camera-frame PnP pose. This tracker converts
// every detection into the VIO local frame using the calibrated body<-camera
// transform and the VIO local<-body pose at image time, then keeps a short,
// multi-frame target state. The strike controller consumes only this state.
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "tools/camera_calibration.hpp"
#include "tools/types.hpp"

namespace strike
{

struct TargetConfig
{
  int confirm_frames{5};
  double max_age_s{0.25};
  double position_gate_m{0.25};
  double normal_gate_deg{20.0};
  double min_distance_m{0.2};
  double max_distance_m{6.0};
  double position_alpha{0.35};
  double normal_alpha{0.25};
  double max_reprojection_error_px{3.0};
};

bool loadTargetConfig(const YAML::Node & root, TargetConfig & config);

struct TargetState
{
  bool valid{false};
  rm_drone::Vec3 position{rm_drone::Vec3::Zero()};  // VIO local frame
  rm_drone::Vec3 normal{rm_drone::Vec3::UnitX()};   // outward armor normal, local frame
  double stamp_s{-1.0};                             // image timestamp
  int frames{0};
  double distance_m{0.0};
  double reprojection_error_px{0.0};
};

class TargetTracker
{
public:
  TargetTracker(const TargetConfig & config, const rm_drone::CameraCalibration & calibration);

  // `local_from_body` is the VIO local<-body pose at image time. `now_s` is
  // the host monotonic time used for diagnostics; the state timestamp remains
  // the image timestamp.
  void update(const rm_drone::ArmorDetectionArray & detections,
    const Eigen::Isometry3d & local_from_body, double now_s);

  const TargetState & state() const {return state_;}
  void reset();

private:
  TargetConfig config_;
  Eigen::Isometry3d body_from_camera_{Eigen::Isometry3d::Identity()};
  TargetState state_;
};

}  // namespace strike
