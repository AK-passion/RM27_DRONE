#pragma once
// Minimal terminal strike controller for the M1 milestone:
//   hover -> track -> approach standoff -> terminal along armor normal -> egress.
//
// Target and vehicle positions are in the VIO local frame. The serial command
// is velocity + absolute heading in the flight controller's world frame; a
// one-time VIO-local -> FC-world rotation is estimated from the first valid
// VIO pose and FC attitude. No takeoff/land requests are issued.
#include <string>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "io/serial/serial.hpp"
#include "tasks/strike/target_tracker.hpp"

namespace strike
{

enum class State { Track, Approach, Terminal, Egress, Done, Abort };

struct StrikeConfig
{
  double standoff_m{1.2};
  double approach_gain{1.0};
  double approach_speed_m_s{0.6};
  double approach_tolerance_m{0.12};
  double terminal_speed_m_s{0.6};
  double lateral_gain{1.5};
  double max_terminal_speed_m_s{0.9};
  double impact_distance_m{0.10};
  double impact_accel_threshold_m_s2{3.0};
  double impact_timeout_s{2.5};
  double egress_distance_m{0.5};
  double egress_speed_m_s{0.4};
  double egress_timeout_s{3.0};
  double target_timeout_s{0.25};
};

bool loadStrikeConfig(const YAML::Node & root, StrikeConfig & config);

struct StrikeInput
{
  Eigen::Isometry3d local_from_body{Eigen::Isometry3d::Identity()};
  Eigen::Vector3d velocity_local{Eigen::Vector3d::Zero()};
  TargetState target;
  bool vio_ok{false};
  bool fc_attitude_valid{false};
  Eigen::Quaterniond world_from_body{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d specific_force{Eigen::Vector3d::Zero()};
  double now_s{0.0};
};

struct StrikeOutput
{
  io::TxPacket command{};
  State state{State::Track};
  std::string reason;
};

class StrikeController
{
public:
  explicit StrikeController(const StrikeConfig & config = StrikeConfig{});
  void start(double now_s);
  StrikeOutput update(const StrikeInput & input);
  State state() const {return state_;}
  const char * stateName() const;

private:
  StrikeConfig config_;
  State state_{State::Track};
  bool started_{false};
  bool aligned_{false};
  Eigen::Matrix3d world_from_local_{Eigen::Matrix3d::Identity()};
  double yaw_offset_{0.0};
  double terminal_started_s_{-1.0};
  Eigen::Vector3d egress_start_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d egress_normal_{Eigen::Vector3d::UnitX()};
  double egress_started_s_{-1.0};
};

}  // namespace strike
