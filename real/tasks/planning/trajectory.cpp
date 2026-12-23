#include "tasks/planning/trajectory.hpp"

#include "tools/config.hpp"
#include "tools/math_utils.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace planning
{

namespace
{
constexpr double kMinDuration = 0.1;
constexpr double kMaxDuration = 30.0;
constexpr int kMaxAttempts = 33;

bool finiteState(const MotionState & s)
{
  return s.position.allFinite() && s.velocity.allFinite() && s.acceleration.allFinite() &&
    std::isfinite(s.yaw) && std::isfinite(s.yaw_rate);
}

// 允许多项式在端点求值时的浮点舍入误差。
bool within(double value, double bound)
{
  return std::abs(value) <= bound * (1.0 + 1e-12);
}

bool withinAxes(const Eigen::Vector3d & v, double xy, double z)
{
  return within(v.head<2>().norm(), xy) && within(v.z(), z);
}

// 一次计算 XYZ 和航向的值及前三阶时间导数，采样与约束检查共用。
struct Sample
{
  Eigen::Vector4d p, v, a, j;
};

Sample evaluate(const Eigen::Matrix<double, 4, 6> & c, double u, double T)
{
  // Horner 递推，导数先对 u 求，再按 T 换算回秒。
  Sample s{c.col(5), Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero(), Eigen::Vector4d::Zero()};
  for (int i = 4; i >= 0; --i) {
    s.j = u * s.j + 3 * s.a;
    s.a = u * s.a + 2 * s.v;
    s.v = u * s.v + s.p;
    s.p = u * s.p + c.col(i);
  }
  s.v /= T;
  s.a /= T * T;
  s.j /= T * T * T;
  return s;
}
}  // namespace

Trajectory::Trajectory(const MotionState & start, const MotionState & goal, double T)
: duration_(T)
{
  auto & c = coefficients_;
  c.col(0) << start.position, start.yaw;
  c.col(1) << start.velocity * T, start.yaw_rate * T;
  c.col(2) << start.acceleration * (0.5 * T * T), 0.0;

  // 航向沿最短角差展开，两端角加速度取零。
  Eigen::Vector4d dp, dv, da;
  dp << goal.position - start.position, std::remainder(goal.yaw - start.yaw, rm_drone::kTwoPi);
  dv << goal.velocity * T, goal.yaw_rate * T;
  da << goal.acceleration * (T * T), 0.0;
  // 扣除低阶项在 u=1 的贡献，直接解剩余三个终点条件。
  dp -= c.col(1) + c.col(2);
  dv -= c.col(1) + 2 * c.col(2);
  da -= 2 * c.col(2);
  c.col(3) = 10 * dp - 4 * dv + 0.5 * da;
  c.col(4) = -15 * dp + 7 * dv - da;
  c.col(5) = 6 * dp - 3 * dv + 0.5 * da;
}

MotionState Trajectory::sample(double t) const
{
  const auto s = evaluate(coefficients_, std::clamp(t / duration_, 0.0, 1.0), duration_);
  return {s.p.head<3>(), s.v.head<3>(), s.a.head<3>(), s.p.w(), s.v.w()};
}

MotionLimits loadMotionLimits(const YAML::Node &config)
{
  const auto section = rm_drone::configSection(config, "planning");
  const auto limit = [&](const char *key) {return tools::read<double>(section, key);};
  return {limit("max_velocity_xy"), limit("max_velocity_z"),
          limit("max_acceleration_xy"), limit("max_acceleration_z"),
          limit("max_jerk_xy"), limit("max_jerk_z"),
          limit("max_yaw_rate"), limit("max_yaw_acceleration")};
}

TrajectoryPlanner::TrajectoryPlanner(const MotionLimits & limits) : limits_(limits)
{
  for (double bound : {limits.max_velocity_xy, limits.max_velocity_z,
      limits.max_acceleration_xy, limits.max_acceleration_z, limits.max_jerk_xy,
      limits.max_jerk_z, limits.max_yaw_rate, limits.max_yaw_acceleration}) {
    if (!std::isfinite(bound) || bound <= 0.0) {
      throw std::invalid_argument("Motion limits must be finite and positive");
    }
  }
}

double TrajectoryPlanner::estimateDuration(const MotionState & start, const MotionState & goal) const
{
  const Eigen::Vector3d delta = goal.position - start.position;
  const double angle = std::remainder(goal.yaw - start.yaw, rm_drone::kTwoPi);
  return std::max({kMinDuration, delta.head<2>().norm() / limits_.max_velocity_xy,
    std::abs(delta.z()) / limits_.max_velocity_z, std::abs(angle) / limits_.max_yaw_rate});
}

bool TrajectoryPlanner::checkLimits(const Trajectory & trajectory) const
{
  // 归一化时间上均匀采样，包含两端。离散检查不保证采样点之间的极值。
  constexpr int intervals = 512;
  for (int i = 0; i <= intervals; ++i) {
    const auto s = evaluate(trajectory.coefficients_, static_cast<double>(i) / intervals,
      trajectory.duration());
    if (!s.p.allFinite() ||
        !withinAxes(s.v.head<3>(), limits_.max_velocity_xy, limits_.max_velocity_z) ||
        !withinAxes(s.a.head<3>(), limits_.max_acceleration_xy, limits_.max_acceleration_z) ||
        !withinAxes(s.j.head<3>(), limits_.max_jerk_xy, limits_.max_jerk_z) ||
        !within(s.v.w(), limits_.max_yaw_rate) ||
        !within(s.a.w(), limits_.max_yaw_acceleration)) {
      return false;
    }
  }
  return true;
}

std::optional<Trajectory> TrajectoryPlanner::plan(
  const MotionState & start, const MotionState & goal) const
{
  // 端点已超限时，延长轨迹也无法满足边界条件。
  for (const auto * s : {&start, &goal}) {
    if (!finiteState(*s) ||
        !withinAxes(s->velocity, limits_.max_velocity_xy, limits_.max_velocity_z) ||
        !withinAxes(s->acceleration, limits_.max_acceleration_xy, limits_.max_acceleration_z) ||
        !within(s->yaw_rate, limits_.max_yaw_rate)) {
      return std::nullopt;
    }
  }
  double T = estimateDuration(start, goal);
  for (int i = 0; i < kMaxAttempts && T <= kMaxDuration; ++i) {
    Trajectory trajectory(start, goal, T);
    if (checkLimits(trajectory)) {return trajectory;}
    if (T == kMaxDuration) {break;}
    T = std::min(kMaxDuration, T * 1.2);
  }
  return std::nullopt;
}

}  // namespace planning
