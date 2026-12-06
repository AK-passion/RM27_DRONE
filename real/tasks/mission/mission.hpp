// 中文导读（mission）：根据实测反馈切换起飞、巡航、搜索、返航和降落阶段。
#pragma once

#include <array>
#include <yaml-cpp/yaml.h>

namespace mission {

struct Config {
  double takeoff_height_m;
  double backout_distance_m;
  std::array<double, 2> outbound_displacement_xy_m;
  double outbound_hold_s;
  double marker_enable_radius_m;
  double position_tolerance_m;
  double yaw_tolerance_deg;
};

// Reads the hangar_task section and throws for missing or invalid parameters.
Config load_config(const YAML::Node & task);

enum class Phase { Takeoff, Cruise, Search, Return, Landing };

// Observations belong to the current phase and must come from the current run.
// Alignment flags describe validated pose estimates, not merely a detected tag.
// 调用方根据当前传感器和飞控反馈填写这些条件。默认 false 表示条件还没确认。
struct Feedback {
  // 起飞高度已达到，由定位结果判断。
  bool at_takeoff_height{};
  // 已到出库观察点，返航也回到该点。
  bool at_observation_point{};
  // 墙码观测有效，且已完成 VIO 到机库系的对齐。
  bool hangar_frame_aligned{};
  bool at_task_point_and_stopped{};
  // 观察结束并记录结果后置 true，未检出也能结束搜索。
  bool search_complete{};
  // 位置和航向满足降落对齐要求。
  bool aligned_for_landing{};
  // 调用方已获得可靠的着地确认。
  bool touchdown_confirmed{};
};

struct State {
  Phase phase{Phase::Takeoff};
  bool complete{};
};

class StateMachine {
 public:
  // Outputs remain explicit so the caller can run its own flight and sensing loops.
  enum class Action {
    Ascend, BackOut, ObserveMarker, FlyToTask, ObserveArmor, FlyToObservation,
    AlignToHangar, Descend, None
  };

  // 根据本轮反馈返回下一步动作。速度计算和串口发送由调用方负责。
  Action update(const Feedback & feedback);
  State state() const { return state_; }

 private:
  State state_{};
  // 记录本次任务是否已完成上升，避免后退时重新进入上升阶段。
  bool takeoff_height_reached_{};
  // 记录是否已经发出下降动作，用于约束结束条件。
  bool descent_started_{};
};

}  // namespace mission
