#pragma once
#include "tasks/planning/trajectory.hpp"
#include <chrono>

namespace io { struct FlightState; }

namespace planning {

// 水平速度、绝对下坐标、航向及航向角速度均在 NED 中，使用 SI 单位。
struct MotionReference {
  double vx, vy, z, yaw, yaw_rate;
};

// 滚动规划。主循环持有实例，调用方负责调度和串口发送。
class Planner {
 public:
  using TimePoint = std::chrono::steady_clock::time_point;
  explicit Planner(const YAML::Node &config);

  // now 是实际采样时刻，tick 是 50 Hz 调度时刻，避免重规划周期随调度抖动漂移。
  // goal.position 为当前机体到终点的剩余 NED 位移，goal.velocity 为到达速度，默认零。
  // state.z 与目标对齐至 now。短暂漏检调用 hold()，彻底丢失调用 reset()，不要传入全零目标代替。
  void update(const MotionState &goal, const io::FlightState &state, TimePoint now, TimePoint tick);
  std::optional<MotionReference> sample(TimePoint now);
  void hold(const io::FlightState &state, TimePoint now);
  void reset() { trajectory_.reset(); hold_.reset(); }
  bool valid() const { return trajectory_.has_value(); }
  const std::optional<Trajectory> &trajectory() const { return trajectory_; }

 private:
  std::optional<MotionReference> hold_;
  TrajectoryPlanner generator_;
  std::optional<Trajectory> trajectory_;
  TimePoint started_{}, next_plan_{};
  double origin_z_{};
};

}  // namespace planning
