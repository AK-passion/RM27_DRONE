#pragma once
#include "tasks/planning/trajectory.hpp"
#include "tools/types.hpp"

namespace rm_drone {

// 固定机库标志的滚动规划。主循环持有实例，调用方负责调度和串口发送。
class Planner {
 public:
  explicit Planner(const YAML::Node &config);

  // now 是实际采样时刻，tick 是 50 Hz 调度时刻，避免重规划周期随调度抖动漂移。
  void update(const Observation &target, const FlightState &state, TimePoint now, TimePoint tick);
  std::optional<MotionReference> sample(TimePoint now);
  void reset() { trajectory_.reset(); }
  bool valid() const { return trajectory_.has_value(); }
  const std::optional<Trajectory> &trajectory() const { return trajectory_; }
  double standoff() const { return standoff_; }

 private:
  TrajectoryPlanner generator_;
  std::optional<Trajectory> trajectory_;
  TimePoint started_{}, next_plan_{};
  double standoff_, origin_z_{};
};

}  // namespace rm_drone
