#include "tasks/estimation/eskf.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>

#include <Eigen/Dense>

#include "tools/config.hpp"
#include "tools/math_utils.hpp"
#include "tasks/control/fault_policy.hpp"

namespace rm_drone
{
namespace
{

using Mat3 = Eigen::Matrix3d;

Mat3 skew(const Vec3 & v)
{
  Mat3 m;
  m << 0.0, -v.z(), v.y(),
    v.z(), 0.0, -v.x(),
    -v.y(), v.x(), 0.0;
  return m;
}

Quat expQ(const Vec3 & w)
{
  const double angle = w.norm();
  if (angle < 1e-9) {
    return Quat(1.0, 0.5 * w.x(), 0.5 * w.y(), 0.5 * w.z()).normalized();
  }
  return Quat(Eigen::AngleAxisd(angle, w / angle));
}

Vec3 logQ(Quat q)
{
  if (q.w() < 0.0) {q.coeffs() *= -1.0;}
  const double n = q.vec().norm();
  if (n < 1e-9) {return 2.0 * q.vec();}
  return 2.0 * std::atan2(n, q.w()) * q.vec() / n;
}

bool finiteArray(const std::array<double, 3> & values)
{
  return std::isfinite(values[0]) && std::isfinite(values[1]) && std::isfinite(values[2]);
}

bool finitePoseVariances(const OdometrySample & sample)
{
  return finiteArray(sample.position_variance) && finiteArray(sample.orientation_variance);
}

bool finiteNonNegative(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool finitePositive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

bool loadEskfConfig(const YAML::Node & root, EskfConfig & config)
{
  const YAML::Node node = configSection(root, "estimator");
  config.team = get(node, "team", config.team);
  config.init_z_offset = get(node, "init_z_offset", config.init_z_offset);
  config.acc_noise_density = get(node, "acc_noise_density", config.acc_noise_density);
  config.gyro_noise_density = get(node, "gyro_noise_density", config.gyro_noise_density);
  config.acc_random_walk = get(node, "acc_random_walk", config.acc_random_walk);
  config.gyro_random_walk = get(node, "gyro_random_walk", config.gyro_random_walk);
  config.use_vio = get(node, "use_vio", config.use_vio);
  config.use_tof = get(node, "use_tof", config.use_tof);
  config.use_barometer = get(node, "use_barometer", config.use_barometer);
  config.tof_timeout = get(node, "tof_timeout", config.tof_timeout);
  config.tof_sigma = get(node, "tof_sigma", config.tof_sigma);
  config.tof_gate = get(node, "tof_gate", config.tof_gate);
  config.tof_offset_z = get(node, "tof_offset_z", config.tof_offset_z);
  config.vio_update_rate = get(node, "vio_update_rate", config.vio_update_rate);
  config.vio_pos_sigma_min = get(node, "vio_pos_sigma_min", config.vio_pos_sigma_min);
  config.vio_att_sigma_min = get(node, "vio_att_sigma_min", config.vio_att_sigma_min);
  config.vio_chi2_gate = get(node, "vio_chi2_gate", config.vio_chi2_gate);
  config.vio_timeout = get(node, "vio_timeout", config.vio_timeout);
  config.use_armor_landmarks = get(node, "use_armor_landmarks", config.use_armor_landmarks);

  if ((config.team != "red" && config.team != "blue") || !std::isfinite(config.init_z_offset) ||
    !finiteNonNegative(config.acc_noise_density) || !finiteNonNegative(config.gyro_noise_density) ||
    !finiteNonNegative(config.acc_random_walk) || !finiteNonNegative(config.gyro_random_walk) ||
    !finitePositive(config.tof_timeout) || !finitePositive(config.tof_sigma) ||
    !finiteNonNegative(config.tof_gate) || !std::isfinite(config.tof_offset_z) ||
    !finitePositive(config.vio_update_rate) || !finitePositive(config.vio_pos_sigma_min) ||
    !finitePositive(config.vio_att_sigma_min) || !finiteNonNegative(config.vio_chi2_gate) ||
    !finitePositive(config.vio_timeout)) {
    return false;
  }
  return true;
}

Eskf::Eskf(const EskfConfig & config, const FieldMap * field)
: cfg_(config), field_(field), have_map_(field != nullptr),
  init_p_(Vec3::Zero()), init_yaw_(0.0)
{
  const int team_index = cfg_.team == "blue" ? 1 : 0;
  if (have_map_) {
    init_p_ = field_->hangar_pos[team_index];
    init_yaw_ = field_->hangar_yaw[team_index];
  }
  init_p_.z() += cfg_.init_z_offset;
  emitLog("estimator team=%s init=(%.2f %.2f %.2f) yaw=%.2f use_vio=%s",
    cfg_.team.c_str(), init_p_.x(), init_p_.y(), init_p_.z(), init_yaw_,
    cfg_.use_vio ? "on" : "off");
}

// ------------------------------------------------------------------ IMU

void Eskf::onImu(const ImuReading & sample)
{
  const Vec3 a = sample.specific_force;
  const Vec3 w = sample.angular_velocity;
  const double stamp = sample.stamp_s;
  if (!std::isfinite(stamp)) {return;}

  if (!initialized_) {
    if (!init_buf_.empty()) {
      const double gap = stamp - init_buf_.back().stamp;
      if (!std::isfinite(gap) || gap < 0.0 || gap > 0.02) {init_buf_.clear();}
    }
    init_buf_.push_back({a, w, stamp});
    if (init_buf_.size() >= 200) {initialize(stamp);}
    return;
  }

  const double raw_dt = stamp - t_;
  if (!std::isfinite(raw_dt) || raw_dt < 0.0 || raw_dt > 0.05) {
    imu_history_.clear();
    pending_vio_.reset();
    imu_gap_ = true;
    t_ = stamp;
    // A missing IMU interval invalidates the propagated covariance, not just
    // the state; inflate before the next usable sample arrives.
    P_.diagonal().array() += 0.05;
    if (t_ - last_imu_gap_log_ >= 1.0) {
      last_imu_gap_log_ = t_;
      emitLog("IMU interval invalid dt=%.4f s; skipping this sample and inflating covariance", raw_dt);
    }
    return;
  }

  imu_gap_ = false;
  t_ = stamp;
  imu_history_.push_back({a, w, stamp});
  while (!imu_history_.empty() &&
    (stamp - imu_history_.front().stamp > .5 || imu_history_.size() > 512)) {
    imu_history_.pop_front();
  }
  propagate(a, w, raw_dt);
  last_w_ = w - bg_;

  if (armed_) {left_pad_ = true;}
  // Before arming only the stationary zero-velocity constraint is applied; the
  // hangar pose is a one-time prior and is never re-applied every sample.
  if (!armed_ && w.norm() < 0.2) {
    const Mat3 R = q_.toRotationMatrix();
    const Vec3 expected = R.transpose() * Vec3(0, 0, 9.81);
    if ((a - expected).norm() < 1.0) {ba_ = 0.995 * ba_ + 0.005 * (a - expected);}
    zeroVelocityUpdate();
  }
  if (pending_vio_ && pending_vio_->stamp_s <= t_) {
    const OdometrySample pending = std::move(*pending_vio_);
    pending_vio_.reset();
    onVio(pending);
  }
}

void Eskf::initialize(double stamp)
{
  Vec3 am = Vec3::Zero();
  Vec3 wm = Vec3::Zero();
  for (const auto & sample : init_buf_) {
    am += sample.a;
    wm += sample.w;
  }
  const double count = static_cast<double>(init_buf_.size());
  am /= count;
  wm /= count;
  Vec3 acc_var = Vec3::Zero();
  for (const auto & sample : init_buf_) {acc_var += (sample.a - am).cwiseAbs2();}
  acc_var /= count;
  // The simulated IMU has about 0.2 m/s^2 of discrete noise and contact with
  // the hangar shakes it further. Only clearly moving or free-falling windows
  // are rejected.
  const bool still = wm.norm() < 0.8 && acc_var.norm() < 4.0 &&
    am.norm() > 8.5 && am.norm() < 11.0;
  if (!still) {
    emitLog("ESKF initialization abandoned: not still |w|=%.3f acc_var=%.4f |a|=%.2f",
      wm.norm(), acc_var.norm(), am.norm());
    init_buf_.clear();
    return;
  }
  const Quat q_rp = Quat::FromTwoVectors(am.normalized(), Vec3::UnitZ());
  // q_rp maps the measured body-frame "up" to world +z with arbitrary yaw;
  // replace that yaw with the surveyed hangar yaw.
  q_ = (Quat(Eigen::AngleAxisd(wrapPi(init_yaw_ - yawOf(q_rp)), Vec3::UnitZ())) * q_rp).normalized();
  p_ = init_p_;
  v_.setZero();
  bg_ = wm;
  // At rest the residual specific force after removing gravity is the
  // accelerometer bias. Without this, a 0.05 m/s^2 sim bias integrates into
  // metres of false altitude before arming.
  ba_ = am - q_.conjugate() * Vec3(0, 0, 9.81);
  P_.setZero();
  P_.block<3, 3>(0, 0) = Mat3::Identity() * 0.02 * 0.02;
  P_.block<3, 3>(3, 3) = Mat3::Identity() * 0.01 * 0.01;
  P_.block<3, 3>(6, 6) = Mat3::Identity() * std::pow(2.0 * M_PI / 180.0, 2);
  P_.block<3, 3>(9, 9) = Mat3::Identity() * 0.1 * 0.1;
  P_.block<3, 3>(12, 12) = Mat3::Identity() * 0.005 * 0.005;
  t_ = stamp;
  initialized_ = true;
  init_buf_.clear();
  emitLog("ESKF initialized: p=(%.2f %.2f %.2f) yaw=%.1f deg bg=(%.4f %.4f %.4f) ba=(%.3f %.3f %.3f)",
    p_.x(), p_.y(), p_.z(), yawOf(q_) * 180.0 / M_PI,
    bg_.x(), bg_.y(), bg_.z(), ba_.x(), ba_.y(), ba_.z());
}

void Eskf::propagate(const Vec3 & a_m, const Vec3 & w_m, double dt)
{
  if (dt <= 0.0) {return;}
  const Vec3 a = a_m - ba_;
  const Vec3 w = w_m - bg_;
  const Mat3 R = q_.toRotationMatrix();
  const Vec3 acc = R * a + Vec3(0, 0, -9.81);
  p_ += v_ * dt + 0.5 * acc * dt * dt;
  v_ += acc * dt;
  const Quat dq = expQ(w * dt);
  q_ = (q_ * dq).normalized();

  Mat15 F = Mat15::Identity();
  F.block<3, 3>(0, 3) = Mat3::Identity() * dt;
  F.block<3, 3>(3, 6) = -R * skew(a) * dt;
  F.block<3, 3>(3, 9) = -R * dt;
  F.block<3, 3>(6, 6) = dq.toRotationMatrix().transpose();
  F.block<3, 3>(6, 12) = -Mat3::Identity() * dt;
  Mat15 Q = Mat15::Zero();
  Q.block<3, 3>(3, 3) = Mat3::Identity() * cfg_.acc_noise_density * cfg_.acc_noise_density * dt;
  Q.block<3, 3>(6, 6) = Mat3::Identity() * cfg_.gyro_noise_density * cfg_.gyro_noise_density * dt;
  Q.block<3, 3>(9, 9) = Mat3::Identity() * cfg_.acc_random_walk * cfg_.acc_random_walk * dt;
  Q.block<3, 3>(12, 12) = Mat3::Identity() * cfg_.gyro_random_walk * cfg_.gyro_random_walk * dt;
  // Evaluate the product from a snapshot: P_ is both input and output.
  const Mat15 P_old = P_;
  P_ = F * P_old * F.transpose() + Q;
  // A collision is not nominal smooth IMU excitation. Reflect the velocity
  // uncertainty from an unresolved short impulse instead of trusting it as
  // highly precise motion until the next visual update.
  if (a_m.norm() > 40.0 || w_m.norm() > 8.0) {
    P_.block<3, 3>(3, 3) += Mat3::Identity() * .02;
  }
}

bool Eskf::update(const Eigen::MatrixXd & H, const Eigen::VectorXd & residual,
  const Eigen::MatrixXd & noise, double chi2_gate)
{
  const Eigen::MatrixXd S = H * P_ * H.transpose() + noise;
  const Eigen::MatrixXd S_inv = S.inverse();
  if (chi2_gate > 0.0) {
    const double chi2 = residual.dot(S_inv * residual);
    if (chi2 > chi2_gate) {return false;}
  }
  const Eigen::Matrix<double, 15, Eigen::Dynamic> K = P_ * H.transpose() * S_inv;
  const Eigen::Matrix<double, 15, 1> dx = K * residual;
  const Eigen::MatrixXd IKH = Eigen::MatrixXd::Identity(15, 15) - K * H;
  // Joseph form: keeps P symmetric positive semidefinite even with a large
  // correction, which matters for the chi-square gate on the next update.
  const Mat15 P_old = P_;
  P_ = IKH * P_old * IKH.transpose() + K * noise * K.transpose();
  p_ += dx.segment<3>(0);
  v_ += dx.segment<3>(3);
  q_ = (q_ * expQ(dx.segment<3>(6))).normalized();
  ba_ += dx.segment<3>(9);
  bg_ += dx.segment<3>(12);
  return true;
}

void Eskf::zeroVelocityUpdate()
{
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, 15);
  H.block<3, 3>(0, 3) = Mat3::Identity();
  Eigen::VectorXd residual = -v_;
  Eigen::MatrixXd noise = Mat3::Identity() * (0.01 * 0.01);
  update(H, residual, noise, 0.0);
}

// ------------------------------------------------------------- map frame

void Eskf::applyMapTranslation(const Vec3 & step)
{
  p_ += step;
  t_mv_ += step;
  pending_map_shift_ += step;
  if (pending_map_shift_.norm() > .1) {
    requestMapReset();
    pending_map_shift_.setZero();
  }
}

void Eskf::applyMapYaw(double angle)
{
  const Mat3 rotation = Eigen::AngleAxisd(angle, Vec3::UnitZ()).toRotationMatrix();
  // Rotate the aligned VIO frame about the current body position. Velocity and
  // its covariance stay in the same map frame; VIO is never reset to truth.
  q_ = (Quat(rotation) * q_).normalized();
  const Vec3 old_v = v_;
  v_ = rotation * old_v;
  const Mat3 old_rmv = R_mv_;
  R_mv_ = rotation * old_rmv;
  const Vec3 old_tmv = t_mv_;
  t_mv_ = p_ + rotation * (old_tmv - p_);
  Mat15 transform = Mat15::Identity();
  transform.block<3, 3>(0, 0) = rotation;
  transform.block<3, 3>(3, 3) = rotation;
  const Mat15 P_old = P_;
  P_ = transform * P_old * transform.transpose();
  pending_map_yaw_ += angle;
  if (std::abs(pending_map_yaw_) > .01) {
    requestMapReset();
    pending_map_yaw_ = 0.0;
  }
}

void Eskf::requestMapReset()
{
  if (map_reset_) {map_reset_();}
}

// ------------------------------------------------------------- barometer

void Eskf::onBarometer(const BarometerReading & sample)
{
  if (!cfg_.use_barometer || !initialized_) {return;}
  const double pressure = sample.pressure_pa;
  // Callbacks carry no wall-clock reception time. Use the newest of the last
  // IMU time and this sample's stamp as "now": stale samples are still
  // rejected, while a sample whose stamp is ahead of the IMU (out-of-order
  // delivery) is treated as current instead of being dropped.
  const double age = std::max(t_ - sample.stamp_s, 0.0);
  if (!std::isfinite(sample.stamp_s) || !std::isfinite(pressure) ||
    pressure < 90000 || pressure > 105000 || age > .2) {
    return;
  }
  const double altitude = (1.0 - std::pow(pressure / 101325.0, 1.0 / 5.25588)) / 2.25577e-5;
  if (baro_count_ < 20) {
    if (armed_) {return;}
    baro_zero_ += altitude;
    if (++baro_count_ == 20) {baro_zero_ /= 20.0;}
    return;
  }
  const double measured = init_p_.z() + altitude - baro_zero_;
  const double residual = measured - p_.z();
  if (std::abs(residual) > .6) {return;}
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 15);
  H(0, 2) = 1.0;
  Eigen::VectorXd innovation(1);
  innovation << residual;
  Eigen::MatrixXd noise(1, 1);
  noise << .08 * .08;
  const Vec3 old = p_;
  if (update(H, innovation, noise, 0.0) && vio_aligned_) {
    t_mv_ += p_ - old;
    pending_map_shift_ += p_ - old;
    if (pending_map_shift_.norm() > .1) {
      requestMapReset();
      pending_map_shift_.setZero();
    }
  }
}

// ------------------------------------------------------------------- ToF

void Eskf::onTof(const RangeReading & sample)
{
  if (!initialized_ || !cfg_.use_tof) {return;}
  // Clipped near-range readings are censored, not unbiased measurements. In the
  // hangar the sensor is only ~2.5 mm above the deck, below its 20 mm minimum;
  // fusing occasional noisy returns would lift the estimated robot.
  const double clip_margin = 0.024;  // three simulated ToF noise standard deviations
  const bool in_range = std::isfinite(sample.range) &&
    sample.range > sample.min_range + clip_margin &&
    sample.range < sample.max_range - clip_margin;
  if (!in_range) {
    ++tof_reject_;
    return;
  }
  // The ray is along body -Z; the impact point is not necessarily directly
  // below the body origin because of tilt.
  const Mat3 R = q_.toRotationMatrix();
  const Vec3 dir = R * Vec3(0, 0, -1);
  const Vec3 origin = p_ + R * Vec3(0, 0, cfg_.tof_offset_z);
  if (dir.z() > -0.3) {
    ++tof_reject_;
    return;
  }
  const double terrain0 = have_map_ ?
    field_->terrainHeight(origin.x(), origin.y(), origin.z()) : 0.0;
  const double range_pred0 = (terrain0 - origin.z()) / dir.z();
  const Vec3 hit = origin + dir * range_pred0;
  const double terrain = have_map_ ?
    field_->terrainHeight(hit.x(), hit.y(), origin.z()) : 0.0;
  const double range_pred = (terrain - origin.z()) / dir.z();
  const double innov = sample.range - range_pred;
  if (range_pred <= sample.min_range + clip_margin ||
    range_pred >= sample.max_range - clip_margin ||
    std::abs(innov) > cfg_.tof_gate) {
    ++tof_reject_;
    return;
  }
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 15);
  H(0, 2) = -1.0 / dir.z();
  Eigen::VectorXd residual(1);
  residual << innov;
  Eigen::MatrixXd noise(1, 1);
  noise << cfg_.tof_sigma * cfg_.tof_sigma;
  if (!update(H, residual, noise, 0.0)) {
    ++tof_reject_;
    return;
  }
  tof_reject_ = 0;
  // The node stamped ToF health with its wall clock at acceptance. Without a
  // wall clock, the newest of the last IMU time and this sample's stamp is the
  // closest equivalent of "now".
  last_tof_ok_ = t_;
}

// ------------------------------------------------------------------- VIO

void Eskf::onVio(const OdometrySample & sample)
{
  if (!initialized_ || !cfg_.use_vio) {return;}
  const double stamp = sample.stamp_s;
  // Same clock convention as the other callbacks: a stamp ahead of the last
  // IMU is future VIO to be held pending, not a stale sample.
  const double sample_age = std::max(t_ - stamp, 0.0);
  if (!std::isfinite(stamp) || stamp <= 0.0 || sample_age > cfg_.vio_timeout) {return;}
  if (stamp > t_) {
    // Independent callbacks can deliver fast VIO before its IMU sample.
    if (!pending_vio_ || stamp > pending_vio_->stamp_s) {pending_vio_ = sample;}
    return;
  }
  if (last_vio_used_ > 0.0 && (stamp - last_vio_used_) < 1.0 / cfg_.vio_update_rate) {return;}
  last_vio_used_ = stamp;

  const Vec3 p_v = sample.position;
  const Quat q_v = sample.orientation;
  if (!finiteVec(p_v) || !finiteQuat(q_v) || !finitePoseVariances(sample)) {return;}

  if (!vio_aligned_) {
    // VIO world and map are both gravity-aligned; only yaw and translation
    // differ.
    vio_yaw_ = wrapPi(yawOf(q_) - yawOf(q_v));
    R_mv_ = Eigen::AngleAxisd(vio_yaw_, Vec3::UnitZ()).toRotationMatrix();
    t_mv_ = p_ - R_mv_ * p_v;
    vio_aligned_ = true;
    vio_reject_ = 0;
    emitLog("VIO aligned to map frame: yaw_offset=%.2f deg t=(%.2f %.2f %.2f)",
      vio_yaw_ * 180.0 / M_PI, t_mv_.x(), t_mv_.y(), t_mv_.z());
  }

  Vec3 p_m = R_mv_ * p_v + t_mv_;
  Quat q_m = Quat(R_mv_) * q_v;
  const Vec3 body_velocity = sample.body_linear_velocity;
  if (!body_velocity.allFinite() || body_velocity.norm() > 5.0 ||
    !finiteArray(sample.velocity_variance)) {
    return;
  }
  Vec3 velocity_m = q_m * body_velocity;
  const double delay = t_ - stamp;
  if (delay > cfg_.vio_timeout ||
    (delay > 0.0 && (imu_history_.empty() || imu_history_.front().stamp > stamp))) {
    return;
  }
  // Compare measurements at the same physical time. A delayed pose during a
  // turn can otherwise fail the gate despite correct visual odometry.
  double propagated = stamp;
  for (const auto & imu : imu_history_) {
    if (imu.stamp <= propagated) {continue;}
    const double dt = imu.stamp - propagated;
    if (dt > .05) {return;}
    const Vec3 omega = imu.w - bg_;
    const Quat midpoint = q_m * expQ(.5 * omega * dt);
    const Vec3 acceleration = midpoint * (imu.a - ba_) + Vec3(0, 0, -9.81);
    p_m += velocity_m * dt + 0.5 * acceleration * dt * dt;
    velocity_m += acceleration * dt;
    q_m = (q_m * expQ(omega * dt)).normalized();
    propagated = imu.stamp;
  }

  double ps = cfg_.vio_pos_sigma_min;
  double as = cfg_.vio_att_sigma_min;
  ps = std::max(ps, std::sqrt(std::max(0.0,
    (sample.position_variance[0] + sample.position_variance[1] + sample.position_variance[2]) / 3.0)));
  as = std::max(as, std::sqrt(std::max(0.0,
    (sample.orientation_variance[0] + sample.orientation_variance[1] +
    sample.orientation_variance[2]) / 3.0)));

  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(6, 15);
  H.block<3, 3>(0, 0) = Mat3::Identity();
  H.block<3, 3>(3, 6) = Mat3::Identity();
  Eigen::VectorXd residual(6);
  residual.head<3>() = p_m - p_;
  residual.tail<3>() = logQ(q_.conjugate() * q_m);
  Eigen::MatrixXd noise = Eigen::MatrixXd::Zero(6, 6);
  noise.block<3, 3>(0, 0) = Mat3::Identity() * ps * ps;
  noise.block<3, 3>(3, 3) = Mat3::Identity() * as * as;
  const double velocity_variance = std::max(.1 * .1,
    (sample.velocity_variance[0] + sample.velocity_variance[1] +
    sample.velocity_variance[2]) / 3.0);
  // The pose was propagated to t_; account for that motion uncertainty and the
  // yaw-noise growth over the same delay.
  noise.block<3, 3>(0, 0).diagonal().array() +=
    velocity_variance * delay * delay +
    cfg_.acc_noise_density * cfg_.acc_noise_density * delay * delay * delay / 3.0;
  noise.block<3, 3>(3, 3).diagonal().array() +=
    cfg_.gyro_noise_density * cfg_.gyro_noise_density * delay;

  if (update(H, residual, noise, cfg_.vio_chi2_gate)) {
    Eigen::MatrixXd Hv = Eigen::MatrixXd::Zero(3, 15);
    Hv.block<3, 3>(0, 3) = Mat3::Identity();
    const double variance = std::max(.1 * .1,
      (sample.velocity_variance[0] + sample.velocity_variance[1] +
      sample.velocity_variance[2]) / 3.0);
    Eigen::VectorXd velocity_residual = velocity_m - v_;
    Eigen::MatrixXd velocity_noise = Mat3::Identity() * variance;
    update(Hv, velocity_residual, velocity_noise, 16.0);
    vio_reject_ = 0;
    last_vio_wall_ = stamp;  // health follows an accepted measurement's sampling time
  } else if (++vio_reject_ > 10) {
    // Reanchoring to inconsistent VIO while flying would hide estimator
    // failure. Only a stationary preflight estimator may re-establish the
    // alignment; otherwise the unhealthy state is kept.
    if (t_ - last_vio_reject_log_ >= 1.0) {
      last_vio_reject_log_ = t_;
      emitLog("VIO repeatedly failed the consistency gate; keeping the estimator degraded "
        "instead of resetting the map frame in flight");
    }
    if (!armed_ && !left_pad_) {vio_aligned_ = false;}
  }
}

// ---------------------------------------------------------- landing aids

void Eskf::onLanding(const LandingMeasurement & sample)
{
  if (!initialized_ || !std::isfinite(sample.stamp_s)) {return;}
  const double age = std::max(t_ - sample.stamp_s, 0.0);
  if (age > .2) {return;}
  // Absolute pad position: only the horizontal component corrects the map
  // frame. Timestamps/frames are validated by the caller (plain types carry no
  // frame_id, so map-frame coordinates are assumed).
  if (sample.has_position && vio_aligned_) {
    const Vec3 observed = sample.position_map;
    if (observed.allFinite() && (observed - p_).norm() <= 1.0 &&
      (observed.head<2>() - init_p_.head<2>()).norm() <= 1.2) {
      Vec3 correction = .2 * (observed - p_);
      correction.z() = 0.0;
      if (correction.norm() > .02) {correction *= .02 / correction.norm();}
      applyMapTranslation(correction);
    }
  }
  // Relative height error: error_body.z is (body.z - pad.z), matching the
  // node's landing/error height; the observed absolute height uses the known
  // hangar deck height, not the current estimate.
  if (sample.has_error && vio_aligned_) {
    const double height = sample.error_body.z();
    if (std::isfinite(height) && height >= .02 && height <= .9 &&
      (p_.head<2>() - init_p_.head<2>()).norm() <= .9) {
      const double observed_z = init_p_.z() - cfg_.init_z_offset + height;
      if (std::abs(observed_z - p_.z()) <= .35) {
        applyMapTranslation(Vec3(0, 0, std::clamp(.2 * (observed_z - p_.z()), -.02, .02)));
      }
    }
  }
}

// -------------------------------------------------------- armor landmarks

void Eskf::onArmorLandmarks(const ArmorDetectionArray & sample)
{
  if (!initialized_ || !cfg_.use_vio || !cfg_.use_armor_landmarks || !have_map_) {return;}
  const double stamp = sample.stamp_s;
  const double age = std::max(t_ - stamp, 0.0);
  if (!std::isfinite(stamp) || stamp <= last_landmark_ || age > .2) {return;}
  last_landmark_ = stamp;

  Vec3 best = Vec3::Zero();
  double score = 1e9;
  bool found = false;
  bool have_yaw = false;
  double yaw_error = 0.0;
  Vec3 measured_point = Vec3::Zero();
  for (const auto & armor : sample.armors) {
    if (!armor.has_map_pose || armor.kind.empty() || armor.confidence < .8 ||
      armor.reprojection_error > 1.5 || armor.distance < .4 || armor.distance > 3.0) {
      continue;
    }
    const Quat orientation = armor.map_rotation;
    const Vec3 measured = armor.map_translation;
    if (!finiteQuat(orientation) || !measured.allFinite()) {continue;}
    const Vec3 normal = orientation.normalized() * Vec3::UnitX();
    for (const auto & target : field_->targets) {
      if (target.team != armor.color || target.kind != armor.kind ||
        std::abs(target.spin_speed) > 1e-3 ||
        armor.armor_type != (target.armor_type == "large" ? ArmorType::Large : ArmorType::Small)) {
        continue;
      }
      const double agreement = normal.dot(target.normal);
      const Vec3 residual = target.position - measured;
      if (agreement < .9 || residual.norm() > .8) {continue;}
      const double candidate = residual.norm() + 2.0 * (1.0 - agreement);
      if (candidate < score) {
        score = candidate;
        best = residual;
        found = true;
        measured_point = measured;
        yaw_error = wrapPi(std::atan2(target.normal.y(), target.normal.x()) -
          std::atan2(normal.y(), normal.x()));
        have_yaw = armor.has_depth_normal && target.normal.head<2>().norm() > .25 &&
          normal.head<2>().norm() > .25 &&
          std::abs(normal.z() - target.normal.z()) < .06 && std::abs(yaw_error) < .35;
      }
    }
  }
  if (!found) {
    landmark_count_ = 0;
    return;
  }

  bool yaw_applied = false;
  // Depth planes are intermittent at small image sizes. Require three fresh,
  // mutually consistent valid normals; an intervening 2-D-only observation is
  // not a contradictory normal and must not erase that evidence.
  if (have_yaw) {
    if (last_landmark_yaw_stamp_ <= 0.0 || (stamp - last_landmark_yaw_stamp_) > .75 ||
      std::abs(wrapPi(yaw_error - last_landmark_yaw_)) > .02) {
      landmark_yaw_count_ = 0;
    }
    last_landmark_yaw_ = yaw_error;
    last_landmark_yaw_stamp_ = stamp;
    if (++landmark_yaw_count_ >= 3) {
      const double angle = std::clamp(.2 * yaw_error, -.002, .002);
      const Mat3 rotation = Eigen::AngleAxisd(angle, Vec3::UnitZ()).toRotationMatrix();
      best += (Mat3::Identity() - rotation) * (measured_point - p_);
      applyMapYaw(angle);
      yaw_applied = true;
    }
  }
  if ((stamp - landmark_candidate_stamp_) > .3 ||
    (best - landmark_candidate_).norm() > .06) {
    landmark_count_ = 0;
  }
  landmark_candidate_ = best;
  landmark_candidate_stamp_ = stamp;
  if (++landmark_count_ < 3) {return;}
  // Move the navigation-frame translation gradually, preserving velocity and
  // IMU biases, and apply exactly the same correction to the aligned VIO frame.
  Vec3 step = .2 * best;
  if (step.norm() > .02) {step *= .02 / step.norm();}
  applyMapTranslation(step);
  // A large landmark correction means the prior position is no longer
  // supported; keep the position covariance from collapsing around it.
  if (best.norm() > .1) {
    for (int i = 0; i < 3; ++i) {P_(i, i) = std::max(P_(i, i), .05 * .05);}
  }
  if (pending_map_shift_.norm() > .1) {
    requestMapReset();
    pending_map_shift_.setZero();
  }
  if (t_ - last_landmark_log_ >= 3.0) {
    last_landmark_log_ = t_;
    emitLog("armor landmark correction: residual %.3f m, step %.3f m, yaw=%d, "
      "consecutive=%d, yaw_error=%.2f deg",
      best.norm(), step.norm(), static_cast<int>(yaw_applied), landmark_yaw_count_,
      yaw_error * 180.0 / M_PI);
  }
}

// --------------------------------------------------------------- outputs

std::optional<OdometrySample> Eskf::latestOdometry() const
{
  if (!initialized_) {return std::nullopt;}
  OdometrySample output;
  output.stamp_s = t_;
  output.position = p_;
  output.orientation = q_;
  output.body_linear_velocity = q_.conjugate() * v_;
  output.body_angular_velocity = last_w_;
  for (int i = 0; i < 3; ++i) {
    output.position_variance[i] = P_(i, i);
    output.orientation_variance[i] = P_(6 + i, 6 + i);
    output.velocity_variance[i] = P_(3 + i, 3 + i);
  }
  return output;
}

EstimatorStatus Eskf::status(double now_s) const
{
  EstimatorStatus output;
  output.stamp_s = now_s;
  // Health follows accepted VIO measurements. The ROS node additionally kept a
  // raw visual-pose stream fresh, but that stream is not part of this API.
  const double raw_age = last_vio_wall_ > 0.0 ? now_s - last_vio_wall_ : 1e3;
  const double age = raw_age < 0.0 ? 1e3 : raw_age;
  const EstimateHealth health = classifyEstimate(false, cfg_.use_vio, initialized_,
    vio_aligned_, age, cfg_.vio_timeout, vio_reject_);
  output.source = imu_gap_ ? "imu_gap" : health.source;
  output.initialized = initialized_;
  output.vio_ok = health.vio_ok && !imu_gap_;
  const double tof_age = last_tof_ok_ > 0.0 ? now_s - last_tof_ok_ : 1e3;
  output.tof_ok = tof_age < cfg_.tof_timeout && tof_reject_ < 5;
  output.vio_age = static_cast<float>(std::min(age, 1e3));
  output.position_std = static_cast<float>(
    std::sqrt(std::max(0.0, P_.block<3, 3>(0, 0).trace() / 3.0)));
  return output;
}

void Eskf::emitLog(const char * format, ...) const
{
  if (!log_) {return;}
  char buffer[512];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  log_(buffer);
}

}  // namespace rm_drone
