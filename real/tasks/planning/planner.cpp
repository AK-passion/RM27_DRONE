#include "tasks/planning/planner.hpp"
#include "tools/config.hpp"
#include "tools/math_utils.hpp"
#include "io/serial/flight_state.hpp"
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

void Planner::update(const std::optional<tracking::Target> &target, const io::FlightState &state, TimePoint now, TimePoint tick)
{
  // Tracker 每轮检查图像与反馈时效，失效时立即撤销原计划。
  if (!target || !state.fresh(now)) {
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
  const auto &center = target->center;
  MotionState goal;
  goal.position = center + standoff_ * target->normal;
  goal.yaw = center.head<2>().norm() > 1e-4 ? std::atan2(center.y(), center.x()) : state.yaw;

  const auto begin = Clock::now();
  trajectory_ = generator_.plan(start, goal);  // 失败时直接清空，不回退到旧轨迹
  const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
  started_ = now;
  next_plan_ = tick + 100ms;
  // 相对目标已补偿到 now，绝对 z 的原点也要对齐到同一时刻。
  origin_z_ = state.z + state.velocity.z() * target->feedback_age_s;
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
