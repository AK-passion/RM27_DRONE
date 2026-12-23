#include "tasks/strike/target_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tools/config.hpp"
#include "tools/math_utils.hpp"

namespace strike
{
namespace
{
bool finiteVec(const Eigen::Vector3d & v) {return v.allFinite();}
}

bool loadTargetConfig(const YAML::Node & root, TargetConfig & config)
{
  const auto node = rm_drone::configSection(root, "strike");
  config.confirm_frames = rm_drone::get(node, "target_confirm_frames", config.confirm_frames);
  config.max_age_s = rm_drone::get(node, "target_max_age_s", config.max_age_s);
  config.position_gate_m = rm_drone::get(node, "target_position_gate_m", config.position_gate_m);
  config.normal_gate_deg = rm_drone::get(node, "target_normal_gate_deg", config.normal_gate_deg);
  config.min_distance_m = rm_drone::get(node, "target_min_distance_m", config.min_distance_m);
  config.max_distance_m = rm_drone::get(node, "target_max_distance_m", config.max_distance_m);
  config.position_alpha = rm_drone::get(node, "target_position_alpha", config.position_alpha);
  config.normal_alpha = rm_drone::get(node, "target_normal_alpha", config.normal_alpha);
  config.max_reprojection_error_px = rm_drone::get(node, "target_max_reprojection_error", config.max_reprojection_error_px);
  return config.confirm_frames >= 1 && std::isfinite(config.max_age_s) && config.max_age_s > 0.0 &&
    std::isfinite(config.position_gate_m) && config.position_gate_m > 0.0 &&
    std::isfinite(config.normal_gate_deg) && config.normal_gate_deg > 0.0 &&
    config.normal_gate_deg < 90.0 && config.min_distance_m >= 0.0 &&
    config.max_distance_m > config.min_distance_m &&
    config.position_alpha > 0.0 && config.position_alpha <= 1.0 &&
    config.normal_alpha > 0.0 && config.normal_alpha <= 1.0 &&
    config.max_reprojection_error_px > 0.0;
}

TargetTracker::TargetTracker(const TargetConfig & config, const io::CameraCalibration & calibration)
: config_(config), body_from_camera_(calibration.body_from_camera)
{
}

void TargetTracker::reset()
{
  state_ = TargetState{};
}

void TargetTracker::update(const armor::ArmorDetectionArray & detections,
  const Eigen::Isometry3d & local_from_body, double now_s)
{
  (void)now_s;
  if (!local_from_body.matrix().allFinite()) {
    reset();
    return;
  }
  const double gate_cos = std::cos(config_.normal_gate_deg * rm_drone::kPi / 180.0);
  bool have_candidate = false;
  Eigen::Vector3d best_position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d best_normal{Eigen::Vector3d::UnitX()};
  double best_score = std::numeric_limits<double>::infinity();
  double best_distance = 0.0;
  double best_reprojection = 0.0;

  const Eigen::Matrix3d R_local_camera = local_from_body.linear() * body_from_camera_.linear();

  for (const auto & armor : detections.armors) {
    if (!armor.camera_translation.allFinite() || !finiteVec(armor.camera_translation)) {continue;}
    if (!armor.camera_rotation.coeffs().allFinite()) {continue;}
    const double distance = armor.camera_translation.norm();
    if (distance < config_.min_distance_m || distance > config_.max_distance_m) {continue;}
    if (!std::isfinite(armor.reprojection_error) ||
      armor.reprojection_error > config_.max_reprojection_error_px) {
      continue;
    }

    // Camera <- armor. The armor frame's +Z points into the plate, so the
    // outward normal is -Z (the same convention as the ROS armor detector).
    const Eigen::Matrix3d R_camera_armor = armor.camera_rotation.normalized().toRotationMatrix();
    const Eigen::Vector3d normal_camera = -R_camera_armor.col(2);
    const Eigen::Vector3d position_local =
      local_from_body * (body_from_camera_ * armor.camera_translation);
    Eigen::Vector3d normal_local = R_local_camera * normal_camera;
    if (normal_local.norm() < 1e-6) {continue;}
    normal_local.normalize();
    // Keep the normal pointing from the target towards the vehicle. This
    // resolves the front/back ambiguity of a planar PnP solution.
    if (normal_local.dot(local_from_body.translation() - position_local) < 0.0) {
      normal_local = -normal_local;
    }
    if (!position_local.allFinite() || !normal_local.allFinite()) {continue;}

    double score = distance;
    if (state_.frames > 0) {
      const double position_jump = (position_local - state_.position).norm();
      const double normal_jump = 1.0 - normal_local.dot(state_.normal);
      if (position_jump > config_.position_gate_m || normal_jump > 1.0 - gate_cos) {continue;}
      score = position_jump + 0.2 * normal_jump;
    }
    if (score < best_score) {
      best_score = score;
      best_position = position_local;
      best_normal = normal_local;
      best_distance = distance;
      best_reprojection = armor.reprojection_error;
      have_candidate = true;
    }
  }

  if (!have_candidate) {
    // Keep the last pose for diagnostics but mark it invalid; the strike
    // controller must not command a terminal approach without a fresh target.
    state_.valid = false;
    state_.frames = 0;
    return;
  }

  if (state_.frames == 0) {
    state_.position = best_position;
    state_.normal = best_normal;
    state_.frames = 1;
  } else {
    const double pa = config_.position_alpha;
    const double na = config_.normal_alpha;
    state_.position = (1.0 - pa) * state_.position + pa * best_position;
    state_.normal = ((1.0 - na) * state_.normal + na * best_normal).normalized();
    ++state_.frames;
  }
  state_.stamp_s = detections.stamp_s;
  state_.distance_m = best_distance;
  state_.reprojection_error_px = best_reprojection;
  state_.valid = state_.frames >= config_.confirm_frames;
}

}  // namespace strike
