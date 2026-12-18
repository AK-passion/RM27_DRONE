// 主程序组织任务状态机和传感器处理，诊断命令由独立实现处理。
#include "diagnostics.hpp"
#include "tasks/mission/mission.hpp"
#include "tools/config.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace mission {

static Config load_config(const YAML::Node & task)
{
  if (!task.IsMap()) {
    throw std::invalid_argument("Missing hangar_task configuration");
  }
  const auto positive = [&task](const char * key) {
    const auto field = task[key];
    if (!field.IsDefined() || field.IsNull()) {
      throw std::invalid_argument(std::string("Set hangar_task.") + key);
    }
    const auto value = field.as<double>();
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(std::string("hangar_task.") + key + " must be positive");
    }
    return value;
  };

  const auto rise = positive("takeoff_height_m");
  const auto retreat = positive("backout_distance_m");
  const auto distance = positive("outbound_distance_m");
  const auto hold = positive("outbound_hold_s");
  const auto marker_radius = positive("marker_enable_radius_m");
  const auto position_tolerance = positive("position_tolerance_m");
  const auto yaw_tolerance = positive("yaw_tolerance_deg");
  const auto timeout = positive("diagnostic_timeout_s");
  if (yaw_tolerance > 180.0) {
    throw std::invalid_argument("hangar_task.yaw_tolerance_deg must be at most 180");
  }

  const auto direction = rm_drone::getVec(task, "outbound_direction_xy", {});
  if (direction.size() != 2) {
    throw std::invalid_argument("Set hangar_task.outbound_direction_xy to [x, y]");
  }
  // 将方向归一化后乘以航程，得到机库坐标系下的水平位移。
  const auto norm = std::hypot(direction[0], direction[1]);
  if (!std::isfinite(norm) || norm <= 0.0) {
    throw std::invalid_argument("hangar_task.outbound_direction_xy must be finite and nonzero");
  }

  return {rise, retreat, {(direction[0] / norm) * distance, (direction[1] / norm) * distance},
    hold, marker_radius, position_tolerance, yaw_tolerance, timeout};
}

Mission::Mission(const std::string & config_path)
: config_(load_config(tools::load(config_path)["hangar_task"]))
{
}

void Mission::fail(const std::string & reason)
{
  if (state_.status != Status::Running) return;
  state_.status = Status::Failed;
  state_.error = reason;
}

void Mission::check_timeout()
{
  const auto elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - started_).count();
  if (elapsed >= config_.diagnostic_timeout_s) {
    fail("Ground diagnostic timeout");
  }
}

Mission::Action Mission::update(const Feedback & feedback)
{
  if (state_.status != Status::Running) {
    return Action::None;
  }

  switch (state_.phase) {
    case Phase::Takeoff:
      // 记住已达到起飞高度。后续进入后退和墙码观测。
      takeoff_height_reached_ |= feedback.at_takeoff_height;
      if (!takeoff_height_reached_) {
        return Action::Ascend;
      }
      if (!feedback.at_observation_point) {
        return Action::BackOut;
      }
      // 到观察点后，先用墙码将 局部坐标对齐到机库坐标。
      if (!feedback.hangar_frame_aligned) {
        return Action::ObserveMarker;
      }
      state_.phase = Phase::Cruise;
      return Action::FlyToTask;

    case Phase::Cruise:
      if (!feedback.at_task_point_and_stopped) {
        return Action::FlyToTask;
      }
      // 到任务点且停稳后开始观察。
      state_.phase = Phase::Search;
      return Action::ObserveArmor;

    case Phase::Search:
      if (!feedback.search_complete) {
        return Action::ObserveArmor;
      }
      state_.phase = Phase::Return;
      return Action::FlyToObservation;

    case Phase::Return:
      if (!feedback.at_observation_point) {
        return Action::FlyToObservation;
      }
      // 返航先回观察点，接下来用墙码对准机库。
      state_.phase = Phase::Landing;
      return Action::AlignToHangar;

    case Phase::Landing:
      // 已请求下降且调用方确认着地，才结束任务。
      if (descent_started_ && feedback.touchdown_confirmed) {
        state_.status = Status::Complete;
        return Action::None;
      }
      // 每轮检查对齐反馈。条件不满足时返回对齐动作。
      if (!feedback.aligned_for_landing) {
        return Action::AlignToHangar;
      }
      descent_started_ = true;
      return Action::Descend;
  }

  return Action::None;
}

}  // namespace mission

int main(int argc, char **argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  return run_diagnostics(argc, argv, mode);
}
