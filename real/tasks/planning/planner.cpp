#include "tasks/planning/planner.hpp"
#include "tools/config.hpp"
#include "tools/math_utils.hpp"
#include "io/serial/flight_state.hpp"
#include "tools/vision_types.hpp"
#include "tools/logger.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace planning {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

Planner::Planner(const YAML::Node &config)
  : generator_(loadMotionLimits(config)),
    standoff_(tools::read<double>(config["traj_test"], "standoff_m"))
{
  if (!std::isfinite(standoff_) || standoff_ <= 0)
    throw std::invalid_argument("Invalid standoff_m");
}

void Planner::update(const vision::Observation &target, const io::FlightState &state, TimePoint now, TimePoint tick)
{
  // 每次发送前检查，不能等到下一个规划周期。当前只比较时间窗，不做姿态插值。
  if (!target.valid() || !state.fresh(now) || now - target.captured > 150ms ||
      std::chrono::abs(target.captured - state.received) > 100ms) {
    reset();
    return;
  }
  if (valid() && tick < next_plan_) return;

  // 方案 B：连续跟踪时继承参考状态。首次或撤销 Control 后从实测状态起步。
  const bool resume = valid();
  MotionState start;
  if (resume) {
    start = trajectory_->sample(std::chrono::duration<double>(now - started_).count());
    start.position.setZero();
  } else {
    start.velocity = state.velocity;
    start.yaw = state.yaw;
    start.yaw_rate = state.yaw_rate;
  }

  // 每段以当前机体为原点、轴向与 NED 一致。机头朝目标中心，停在板面外法线上。
  const auto &pose = *target.body_from_target;
  const Eigen::Vector3d center = state.ned_from_frd * pose.translation();
  MotionState goal;
  goal.position = center + standoff_ * (state.ned_from_frd * pose.linear().col(2));
  goal.yaw = center.head<2>().norm() > 1e-4 ? std::atan2(center.y(), center.x()) : state.yaw;

  const auto begin = Clock::now();
  trajectory_ = generator_.plan(start, goal);  // 失败时直接清空，不回退到旧轨迹
  const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
  started_ = now;
  next_plan_ = tick + 100ms;
  origin_z_ = state.z;
  tools::log(std::cout, "[PLAN] ok=", valid(), " plan_ms=", std::fixed, std::setprecision(3), ms,
    " goal_NED_m=(", goal.position.transpose(), ")", " start=", resume ? "reference" : "feedback");
}

std::optional<MotionReference> Planner::sample(TimePoint now)
{
  if (!valid()) return std::nullopt;
  const auto s = trajectory_->sample(std::chrono::duration<double>(now - started_).count());
  const double z = origin_z_ + s.position.z();
  // 绝对 NED z 必须能表示为有符号 16 位毫米数。
  if (!(z >= -32.768 && z <= 32.767)) {
    reset();
    return std::nullopt;
  }
  return MotionReference{s.velocity.x(), s.velocity.y(), z, std::remainder(s.yaw, rm_drone::kTwoPi)};
}
}  // namespace planning
