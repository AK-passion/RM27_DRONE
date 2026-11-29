#pragma once
// 机载位置控制器（实机路径，无 ROS 依赖）：
// 输入：估计器里程计 odom（map/ENU）+ 轨迹设定点 setpoint；输出：姿态 + 归一化推力。
// 控制律：a_des = a_ff + Kp*e_p + Kv*e_v + Ki*∫e_p + g，机体 z 轴对齐 a_des
// （带倾角限制），推力投影到当前机体 z 轴。
#include <optional>

#include <yaml-cpp/yaml.h>

#include "tools/types.hpp"
#include "tasks/control/fault_policy.hpp"

namespace rm_drone
{

struct PositionControlConfig
{
  bool require_vio{false};
  double mass{0.150};
  double max_thrust{6.0};  // N，4 * kf * wmax^2
  double kp_xy{6.0};
  double kp_z{8.0};
  double kv_xy{4.0};
  double kv_z{5.0};
  double ki_xy{0.5};
  double ki_z{1.5};
  double max_tilt_deg{40.0};
  double max_acc{12.0};
  double setpoint_timeout{0.5};
  double hover_thrust{0.25};
  double thrust_limit{0.35};
};

// Reads the `control:` section; falls back to the document root when absent.
bool loadPositionControlConfig(const YAML::Node & root, PositionControlConfig & config);

class PositionController
{
public:
  explicit PositionController(const PositionControlConfig & config = PositionControlConfig{});

  // All receive times are monotonic seconds on the same clock as sample stamps.
  void onOdometry(double now_s, const OdometrySample & sample);
  void onSetpoint(double now_s, const TrajectorySetpoint & setpoint);
  void onEstimatorStatus(double now_s, const EstimatorStatus & status);

  void setArmed(bool armed);
  void triggerEstop();
  void resetEstop();
  // Simulation/lockstep helper; real deployments leave this false.
  void setPaused(bool paused) {paused_ = paused;}
  bool armed() const {return armed_;}
  bool estopLatched() const {return estop_latched_;}

  // Returns no target until the first valid odometry sample, matching the node
  // which simply does not publish before odometry arrives.
  std::optional<AttitudeTarget> tick(double now_s);

private:
  using Vec3 = Eigen::Vector3d;

  PositionControlConfig cfg_;
  double max_tilt_{0.0};

  Vec3 p_{Vec3::Zero()};
  Vec3 v_{Vec3::Zero()};
  Eigen::Quaterniond q_{Eigen::Quaterniond::Identity()};
  Vec3 integ_{Vec3::Zero()};

  TrajectorySetpoint sp_;
  EstimatorStatus est_;
  double odom_stamp_{-1.0};
  double sp_stamp_{-1.0};
  double odom_rx_{-1.0};
  double sp_rx_{-1.0};
  double last_healthy_{-1.0};
  double last_tick_{-1.0};

  bool have_odom_{false};
  bool odom_valid_{false};
  bool have_sp_{false};
  bool sp_valid_{false};
  bool armed_{false};
  bool estop_latched_{false};
  bool paused_{false};
};

}  // namespace rm_drone
