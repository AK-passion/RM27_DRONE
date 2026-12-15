#include "tasks/strike/strike.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tools/config.hpp"
#include "tools/math_utils.hpp"

namespace strike
{
namespace
{
Eigen::Vector3d clampNorm(const Eigen::Vector3d & v, double limit)
{
  if (!v.allFinite()) {return Eigen::Vector3d::Zero();}
  const double norm = v.norm();
  return norm > limit && norm > 1e-9 ? v * (limit / norm) : v;
}

bool orthonormal(const Eigen::Matrix3d & r)
{
  return (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() < 1e-3 &&
    std::abs(r.determinant() - 1.0) < 1e-3;
}
}  // namespace

bool loadStrikeConfig(const YAML::Node & root, StrikeConfig & config)
{
  const auto node = rm_drone::configSection(root, "strike");
  config.standoff_m = rm_drone::get(node, "standoff_m", config.standoff_m);
  config.approach_gain = rm_drone::get(node, "approach_gain", config.approach_gain);
  config.approach_speed_m_s = rm_drone::get(node, "approach_speed_m_s", config.approach_speed_m_s);
  config.approach_tolerance_m = rm_drone::get(node, "approach_tolerance_m", config.approach_tolerance_m);
  config.terminal_speed_m_s = rm_drone::get(node, "terminal_speed_m_s", config.terminal_speed_m_s);
  config.lateral_gain = rm_drone::get(node, "lateral_gain", config.lateral_gain);
  config.max_terminal_speed_m_s = rm_drone::get(node, "max_terminal_speed_m_s", config.max_terminal_speed_m_s);
  config.impact_distance_m = rm_drone::get(node, "impact_distance_m", config.impact_distance_m);
  config.impact_accel_threshold_m_s2 = rm_drone::get(node, "impact_accel_threshold_m_s2", config.impact_accel_threshold_m_s2);
  config.impact_timeout_s = rm_drone::get(node, "impact_timeout_s", config.impact_timeout_s);
  config.egress_distance_m = rm_drone::get(node, "egress_distance_m", config.egress_distance_m);
  config.egress_speed_m_s = rm_drone::get(node, "egress_speed_m_s", config.egress_speed_m_s);
  config.egress_timeout_s = rm_drone::get(node, "egress_timeout_s", config.egress_timeout_s);
  config.target_timeout_s = rm_drone::get(node, "target_timeout_s", config.target_timeout_s);
  const auto positive = [](double v) {return std::isfinite(v) && v > 0.0;};
  return positive(config.standoff_m) && positive(config.approach_gain) &&
    positive(config.approach_speed_m_s) && positive(config.approach_tolerance_m) &&
    positive(config.terminal_speed_m_s) && positive(config.lateral_gain) &&
    positive(config.max_terminal_speed_m_s) && positive(config.impact_distance_m) &&
    positive(config.impact_accel_threshold_m_s2) && positive(config.impact_timeout_s) &&
    positive(config.egress_distance_m) && positive(config.egress_speed_m_s) &&
    positive(config.egress_timeout_s) && positive(config.target_timeout_s) &&
    config.max_terminal_speed_m_s >= config.terminal_speed_m_s;
}

StrikeController::StrikeController(const StrikeConfig & config)
: config_(config)
{
}

void StrikeController::start(double now_s)
{
  started_ = true;
  state_ = State::Track;
  aligned_ = false;
  world_from_local_.setIdentity();
  yaw_offset_ = 0.0;
  terminal_started_s_ = -1.0;
  egress_started_s_ = -1.0;
  (void)now_s;
}

const char * StrikeController::stateName() const
{
  switch (state_) {
    case State::Track: return "TRACK";
    case State::Approach: return "APPROACH";
    case State::Terminal: return "TERMINAL";
    case State::Egress: return "EGRESS";
    case State::Done: return "DONE";
    case State::Abort: return "ABORT";
  }
  return "?";
}

StrikeOutput StrikeController::update(const StrikeInput & input)
{
  StrikeOutput output;
  const auto zero = [&](const std::string & reason) {
      output.command.vx = 0.0f;
      output.command.vy = 0.0f;
      output.command.vz = 0.0f;
      double yaw = 0.0;
      if (input.world_from_body.coeffs().allFinite() &&
        input.world_from_body.norm() > 1e-6) {
        yaw = rm_drone::yawOf(input.world_from_body.normalized());
      }
      output.command.yaw_rad = static_cast<float>(rm_drone::wrapPi(yaw));
      output.command.request_flags = aligned_ ?
        static_cast<std::uint8_t>(io::kVelocityValid | io::kYawValid) : 0u;
      output.state = state_;
      output.reason = reason;
      return output;
    };

  if (!started_) {return zero("strike not started");}
  if (!input.vio_ok) {
    state_ = State::Abort;
    return zero("VIO unavailable");
  }

  // One-time frame alignment: VIO local <- body and FC world <- body are both
  // gravity-aligned; only yaw and translation differ. We only need the yaw.
  if (!aligned_) {
    if (!input.fc_attitude_valid) {return zero("waiting for FC attitude");}
    const Eigen::Matrix3d world_from_body = input.world_from_body.normalized().toRotationMatrix();
    const Eigen::Matrix3d local_from_body = input.local_from_body.linear();
    const Eigen::Matrix3d world_from_local = world_from_body * local_from_body.transpose();
    if (!world_from_local.allFinite() || !orthonormal(world_from_local)) {
      state_ = State::Abort;
      return zero("invalid VIO/FC frame alignment");
    }
    world_from_local_ = world_from_local;
    yaw_offset_ = std::atan2(world_from_local_(1, 0), world_from_local_(0, 0));
    aligned_ = true;
  }

  if (!input.fc_attitude_valid) {
    state_ = State::Abort;
    return zero("FC attitude invalid");
  }

  const Eigen::Vector3d position = input.local_from_body.translation();
  const double yaw_local = rm_drone::yawOf(Eigen::Quaterniond(input.local_from_body.linear()));
  const double yaw_current_world = rm_drone::wrapPi(yaw_local + yaw_offset_);

  const double target_age = input.now_s - input.target.stamp_s;
  const bool target_ok = input.target.valid &&
    input.target.position.allFinite() && input.target.normal.allFinite() &&
    input.target.normal.norm() > 0.5 && std::isfinite(target_age) &&
    target_age >= -0.05 && target_age <= config_.target_timeout_s;
  const Eigen::Vector3d target_normal = target_ok ?
    input.target.normal.normalized() : Eigen::Vector3d::UnitX();
  const double target_yaw_local = target_ok ?
    std::atan2(input.target.position.y() - position.y(),
      input.target.position.x() - position.x()) : 0.0;
  const double target_yaw_world = rm_drone::wrapPi(target_yaw_local + yaw_offset_);

  const auto command = [&](const Eigen::Vector3d & velocity_local, double yaw_world,
    const std::string & reason) {
      const Eigen::Vector3d velocity_world = world_from_local_ * velocity_local;
      output.command.vx = static_cast<float>(velocity_world.x());
      output.command.vy = static_cast<float>(velocity_world.y());
      output.command.vz = static_cast<float>(velocity_world.z());
      output.command.yaw_rad = static_cast<float>(rm_drone::wrapPi(yaw_world));
      output.command.request_flags = io::kVelocityValid | io::kYawValid;
      output.state = state_;
      output.reason = reason;
      return output;
    };

  switch (state_) {
    case State::Track: {
        if (!target_ok) {return command(Eigen::Vector3d::Zero(), yaw_current_world, "waiting for target");}
        state_ = State::Approach;
        return command(Eigen::Vector3d::Zero(), target_yaw_world, "target confirmed");
      }
    case State::Approach: {
        if (!target_ok) {state_ = State::Track; return command(Eigen::Vector3d::Zero(), yaw_current_world, "target lost");}
        const Eigen::Vector3d standoff = input.target.position + target_normal * config_.standoff_m;
        const Eigen::Vector3d error = standoff - position;
        const Eigen::Vector3d velocity = clampNorm(config_.approach_gain * error, config_.approach_speed_m_s);
        if (error.norm() <= config_.approach_tolerance_m && input.velocity_local.norm() <= 0.15) {
          state_ = State::Terminal;
          terminal_started_s_ = input.now_s;
          return command(Eigen::Vector3d::Zero(), target_yaw_world, "at standoff");
        }
        return command(velocity, target_yaw_world, "approach standoff");
      }
    case State::Terminal: {
        if (!target_ok) {state_ = State::Abort; return zero("target lost during terminal");}
        const Eigen::Vector3d error = input.target.position - position;
        // Positive when the vehicle is still on the outward side of the armor.
        const double outward = (position - input.target.position).dot(target_normal);
        const Eigen::Vector3d lateral = error - target_normal * error.dot(target_normal);
        Eigen::Vector3d velocity = -target_normal * config_.terminal_speed_m_s +
          config_.lateral_gain * lateral;
        velocity = clampNorm(velocity, config_.max_terminal_speed_m_s);
        const double accel_deviation = std::abs(input.specific_force.norm() - 9.81);
        const bool imu_impact = input.specific_force.allFinite() &&
          input.specific_force.norm() > 5.0 &&
          accel_deviation > config_.impact_accel_threshold_m_s2 && outward < 0.6;
        const bool distance_impact = outward <= config_.impact_distance_m;
        if (distance_impact || imu_impact) {
          egress_start_ = position;
          egress_normal_ = target_normal;
          egress_started_s_ = input.now_s;
          state_ = State::Egress;
          return command(Eigen::Vector3d::Zero(), target_yaw_world, "impact detected");
        }
        if (terminal_started_s_ >= 0.0 && input.now_s - terminal_started_s_ > config_.impact_timeout_s) {
          egress_start_ = position;
          egress_normal_ = target_normal;
          egress_started_s_ = input.now_s;
          state_ = State::Egress;
          return command(Eigen::Vector3d::Zero(), target_yaw_world, "terminal timeout");
        }
        return command(velocity, target_yaw_world, "terminal approach");
      }
    case State::Egress: {
        const double traveled = (position - egress_start_).norm();
        if (traveled >= config_.egress_distance_m ||
          (egress_started_s_ >= 0.0 && input.now_s - egress_started_s_ > config_.egress_timeout_s)) {
          state_ = State::Done;
          return command(Eigen::Vector3d::Zero(), yaw_current_world, "egress complete");
        }
        return command(egress_normal_ * config_.egress_speed_m_s, yaw_current_world, "egress");
      }
    case State::Done:
      return command(Eigen::Vector3d::Zero(), yaw_current_world, "done");
    case State::Abort:
      return command(Eigen::Vector3d::Zero(), yaw_current_world, "abort");
  }
  return zero("unknown state");
}

}  // namespace strike
