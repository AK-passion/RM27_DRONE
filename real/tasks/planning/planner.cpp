#include "tasks/planning/planner.hpp"
#include "tools/math_utils.hpp"
#include "io/serial/flight_state.hpp"
#include "tools/logger.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

namespace planning {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

Planner::Planner(const YAML::Node &config)
  : generator_(loadMotionLimits(config))
{
}

void Planner::hold(const io::FlightState &state, TimePoint now)
{
  if (!state.fresh(now) || !std::isfinite(state.yaw) ||
      !(state.z >= -32.768 && state.z <= 32.767)) {
    reset();
    return;
  }
  // 仅延续已有控制请求。首次漏检锁定实测高度与航向，不沿旧轨迹前进。
  if (trajectory_) {
    hold_ = MotionReference{0, 0, state.z, state.yaw, 0};
    trajectory_.reset();
  }
}

void Planner::update(const MotionState &goal, const io::FlightState &state, TimePoint now, TimePoint tick)
{
  if (!state.fresh(now)) {
    reset();
    return;
  }
  hold_.reset();  // 恢复观测后从反馈状态重新规划。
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

  const auto begin = Clock::now();
  trajectory_ = generator_.plan(start, goal);  // 失败时直接清空，不回退到旧轨迹
  const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
  started_ = now;
  next_plan_ = tick + 100ms;
  origin_z_ = state.z;
  tools::log(std::cout, "[PLAN] ok=", valid(), " plan_ms=", std::fixed, std::setprecision(3), ms,
    " goal_NED_m=(", goal.position.transpose(), ") goal_v_NED_m_s=(", goal.velocity.transpose(), ")",
    " start=", resume ? "reference" : "feedback");
}

std::optional<MotionReference> Planner::sample(TimePoint now)
{
  if (!valid()) return hold_;
  const auto s = trajectory_->sample(std::chrono::duration<double>(now - started_).count());
  const double z = origin_z_ + s.position.z();
  // 绝对 NED z 和航向角速度必须能按协议编码为 int16。
  if (!(z >= -32.768 && z <= 32.767) || !(s.yaw_rate >= -3.2768 && s.yaw_rate <= 3.2767)) {
    reset();
    return std::nullopt;
  }
  return MotionReference{s.velocity.x(), s.velocity.y(), z, std::remainder(s.yaw, rm_drone::kTwoPi), s.yaw_rate};
}
}  // namespace planning
