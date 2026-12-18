// 中文导读（mission）：根据实测反馈切换起飞、巡航、搜索、返航和降落阶段。
#pragma once

#include <array>
#include <chrono>
#include <string>

namespace mission {

struct Config {
  double takeoff_height_m;
  double backout_distance_m;
  std::array<double, 2> outbound_displacement_xy_m;
  double outbound_hold_s;
  double marker_enable_radius_m;
  double position_tolerance_m;
  double yaw_tolerance_deg;
  double diagnostic_timeout_s;  // 地面诊断总超时（秒）
};

enum class Phase { Takeoff, Cruise, Search, Return, Landing };

// 调用方根据当前传感器和飞控反馈填写这些条件。默认 false 表示条件还没确认。
struct Feedback {
  // 起飞高度已达到，由定位结果判断。
  bool at_takeoff_height{};
  // 已到出库观察点，返航也回到该点。
  bool at_observation_point{};
  // 墙码观测有效，且已完成 局部坐标系到机库系的对齐。
  bool hangar_frame_aligned{};
  // 任务位置和静止条件已满足。
  bool at_task_point_and_stopped{};
  // 观察结束并记录结果后置 true，未检出也能结束搜索。
  bool search_complete{};
  // 位置和航向满足降落对齐要求。
  bool aligned_for_landing{};
  // 调用方已获得可靠的着地确认。
  bool touchdown_confirmed{};
};

// 诊断结果与任务阶段分开，失败不等于正常完成。
enum class Status { Running, Complete, Failed };

struct State {
  Phase phase{Phase::Takeoff};
  Status status{Status::Running};
  std::string error;  // 失败原因
};

class Mission {
 public:
  // 从统一配置文件读取任务参数，状态机不直接操作硬件。
  explicit Mission(const std::string & config_path);

  // 动作仅表示任务阶段的意图。
  enum class Action {
    Ascend, BackOut, ObserveMarker, FlyToTask, ObserveArmor, FlyToObservation,
    AlignToHangar, Descend, None
  };

  // 根据本轮反馈返回下一步诊断动作，不执行硬件操作。
  Action update(const Feedback & feedback);
  const State & state() const { return state_; }
  const Config & config() const { return config_; }
  // 地面诊断主动检查超时，或由调用方报告数据异常。
  void check_timeout();
  void fail(const std::string & reason);

 private:
  Config config_;
  State state_{};
  const std::chrono::steady_clock::time_point started_{std::chrono::steady_clock::now()};
  // 记录本次任务是否已完成上升，避免后退时重新进入上升阶段。
  bool takeoff_height_reached_{};
  // 记录是否已经发出下降动作，用于约束结束条件。
  bool descent_started_{};
};

}  // namespace mission
