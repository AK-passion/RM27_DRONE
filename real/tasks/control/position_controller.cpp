#include "tasks/control/position_controller.hpp"

#include <algorithm>
#include <cmath>

#include "tools/config.hpp"
#include "tools/math_utils.hpp"

namespace rm_drone
{

bool loadPositionControlConfig(const YAML::Node & root, PositionControlConfig & config)
{
  const auto node = configSection(root, "control");
  config.require_vio = get(node, "require_vio", config.require_vio);
  config.mass = get(node, "mass", config.mass);
  config.max_thrust = get(node, "max_thrust", config.max_thrust);
  config.kp_xy = get(node, "kp_xy", config.kp_xy);
  config.kp_z = get(node, "kp_z", config.kp_z);
  config.kv_xy = get(node, "kv_xy", config.kv_xy);
  config.kv_z = get(node, "kv_z", config.kv_z);
  config.ki_xy = get(node, "ki_xy", config.ki_xy);
  config.ki_z = get(node, "ki_z", config.ki_z);
  config.max_tilt_deg = get(node, "max_tilt_deg", config.max_tilt_deg);
  config.max_acc = get(node, "max_acc", config.max_acc);
  config.setpoint_timeout = get(node, "setpoint_timeout", config.setpoint_timeout);
  config.hover_thrust = get(node, "hover_thrust", config.hover_thrust);
  config.thrust_limit = get(node, "thrust_limit", config.thrust_limit);
  if (!std::isfinite(config.mass) || config.mass <= 0 || !std::isfinite(config.max_thrust) ||
    config.max_thrust <= 0 || !std::isfinite(config.max_tilt_deg) || config.max_tilt_deg <= 0 ||
    config.max_tilt_deg >= 89 || !std::isfinite(config.max_acc) || config.max_acc <= 0 ||
    !std::isfinite(config.setpoint_timeout) || config.setpoint_timeout <= 0 ||
    config.hover_thrust <= 0 || config.hover_thrust > 1 ||
    config.thrust_limit <= 0 || config.thrust_limit > 1) {
    return false;
  }
  return true;
}

PositionController::PositionController(const PositionControlConfig & config)
: cfg_(config), max_tilt_(config.max_tilt_deg * M_PI / 180.0)
{
}

void PositionController::onOdometry(double now_s, const OdometrySample & sample)
{
  odom_rx_ = now_s;
  const Vec3 p = sample.position;
  const Eigen::Quaterniond q = sample.orientation;
  const Vec3 vb = sample.body_linear_velocity;
  const double prev = odom_stamp_;
  if (!stampUsable(sample.stamp_s, now_s, prev, finiteVec(p) && finiteVec(vb), finiteQuat(q))) {
    odom_valid_ = false;
    return;
  }
  p_ = p;
  q_ = q.normalized();
  v_ = q_ * vb;
  odom_stamp_ = sample.stamp_s;
  have_odom_ = true;
  odom_valid_ = true;
}

void PositionController::onSetpoint(double now_s, const TrajectorySetpoint & setpoint)
{
  sp_rx_ = now_s;
  if (!finiteVec(setpoint.position) || !finiteVec(setpoint.velocity) ||
    !finiteVec(setpoint.acceleration) || !std::isfinite(setpoint.yaw)) {
    sp_valid_ = false;
    return;
  }
  sp_ = setpoint;
  sp_stamp_ = setpoint.stamp_s;
  have_sp_ = true;
  sp_valid_ = true;
}

void PositionController::onEstimatorStatus(double now_s, const EstimatorStatus & status)
{
  est_ = status;
  const double age = now_s - status.stamp_s;
  if (age >= -0.05 && age < 0.3 && status.initialized && status.vio_ok && status.source == "healthy") {
    last_healthy_ = now_s;
  }
}

void PositionController::setArmed(bool armed)
{
  if (armed && !armed_ && !estop_latched_) {integ_.setZero();}
  armed_ = armed && !estop_latched_;
}

void PositionController::triggerEstop()
{
  estop_latched_ = true;
  armed_ = false;
  integ_.setZero();
}

void PositionController::resetEstop()
{
  if (estopRelease(estop_latched_, true, armed_)) {estop_latched_ = false;}
}

std::optional<AttitudeTarget> PositionController::tick(double now_s)
{
  const double dt = last_tick_ < 0.0 ? 0.02 : std::clamp(now_s - last_tick_, 0.0, 0.05);
  last_tick_ = now_s;
  if (!have_odom_) {return std::nullopt;}

  const double odom_age = now_s - odom_stamp_;
  const double odom_receive_age = now_s - odom_rx_;
  const double sp_receive_age = now_s - sp_rx_;
  auto act = positionFault(estop_latched_, paused_, odom_valid_, odom_age, odom_receive_age,
    sp_valid_, sp_receive_age, cfg_.setpoint_timeout);
  if (cfg_.require_vio && !paused_ && act != FaultAct::CutMotors &&
    (last_healthy_ < 0.0 || now_s - last_healthy_ > 0.3)) {
    // Fresh timestamps do not make a degraded inertial estimate usable.
    // Hand off to level-attitude descent instead of chasing a drifting pose.
    act = FaultAct::Descend;
  }

  AttitudeTarget out;
  out.stamp_s = now_s;
  out.mode = AttitudeTarget::MODE_ATTITUDE;
  out.armed = armed_ && act != FaultAct::CutMotors;
  if (act == FaultAct::CutMotors || !armed_) {
    out.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yawOf(q_), Vec3::UnitZ()));
    out.thrust = 0.0f;
    out.armed = false;
    integ_.setZero();
    return out;
  }
  if (act == FaultAct::Descend) {
    out.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(yawOf(q_), Vec3::UnitZ()));
    out.thrust = static_cast<float>(std::clamp(0.8 * cfg_.hover_thrust, 0.05, cfg_.thrust_limit));
    return out;
  }

  const Vec3 kp(cfg_.kp_xy, cfg_.kp_xy, cfg_.kp_z);
  const Vec3 kv(cfg_.kv_xy, cfg_.kv_xy, cfg_.kv_z);
  const Vec3 ki(cfg_.ki_xy, cfg_.ki_xy, cfg_.ki_z);
  const Vec3 p_sp = sp_.position, v_sp = sp_.velocity, a_sp = sp_.acceleration;
  Vec3 ep = p_sp - p_, ev = v_sp - v_;
  ep.z() = std::clamp(ep.z(), -0.35, 0.35);
  ev.z() = std::clamp(ev.z(), -0.8, 0.8);
  const Vec3 a_unsat = a_sp + kp.cwiseProduct(ep) + kv.cwiseProduct(ev) + ki.cwiseProduct(integ_);
  Vec3 a_lim = a_unsat;
  if (a_lim.norm() > cfg_.max_acc) {a_lim *= cfg_.max_acc / a_lim.norm();}
  integ_ += (ep - 0.5 * (a_unsat - a_lim)) * (paused_ ? 0.0 : dt);
  integ_ = integ_.cwiseMax(-1.0).cwiseMin(1.0);
  Vec3 a_des = a_sp + kp.cwiseProduct(ep) + kv.cwiseProduct(ev) + ki.cwiseProduct(integ_);
  if (a_des.norm() > cfg_.max_acc) {a_des *= cfg_.max_acc / a_des.norm();}
  a_des.z() += 9.81;
  a_des.z() = std::max(a_des.z(), 0.5);

  // 倾角限制：保持竖直分量，缩小水平分量
  const double h = a_des.head<2>().norm();
  const double h_max = a_des.z() * std::tan(max_tilt_);
  if (h > h_max) {a_des.head<2>() *= h_max / h;}

  const Vec3 zb = a_des.normalized();
  const Vec3 xc(std::cos(sp_.yaw), std::sin(sp_.yaw), 0.0);
  Vec3 yb = zb.cross(xc);
  if (yb.norm() < 1e-3) {yb = Vec3::UnitY();}
  yb.normalize();
  const Vec3 xb = yb.cross(zb);
  Eigen::Matrix3d R;
  R << xb, yb, zb;
  const Eigen::Quaterniond q_des(R);

  const double thrust_n = cfg_.mass * a_des.dot(q_ * Vec3::UnitZ());
  out.orientation = q_des;
  out.body_rate = Vec3(0, 0, sp_.yaw_rate);
  // thrust_limit 是保护上限；没有台架数据，不代表实机推力已经标定。
  out.thrust = static_cast<float>(std::clamp(thrust_n / cfg_.max_thrust, 0.0, cfg_.thrust_limit));
  return out;
}

}  // namespace rm_drone
