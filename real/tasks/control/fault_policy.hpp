#pragma once
// 断流、急停和小幅保护判定，实机版本。所有时间都是单调时钟秒。
// 实机接收超时使用单调时间；仿真时钟分支保留为工具函数，实机运行时不要使用。
#include <algorithm>
#include <cmath>
#include <string>

namespace rm_drone
{

enum class FaultAct
{
  None,
  Descend,    // 视觉或设定值失效：保持水平并减小推力，不是空中零推力
  CutMotors   // 明确急停：停桨
};

// 时钟未推进时视为仿真暂停/锁步等待。实机单调时钟不会出现该分支。
inline bool simPaused(double ros_dt, double steady_dt)
{
  return steady_dt > 0.0 && ros_dt >= 0.0 && ros_dt < 1e-9;
}

// 仿真数据的新鲜度必须与物理使用同一时间轴；实机使用单调时钟。
inline double receiveAge(bool simulation_clock, double ros_age, double steady_age)
{
  return simulation_clock ? std::max(0.0, ros_age) : steady_age;
}

// sample/now/prev 都是单调时间（秒）。finite/quat_ok 为假、超前、过期或乱序都拒绝。
inline bool stampUsable(double sample, double now, double prev, bool finite, bool quat_ok)
{
  if (!finite || !quat_ok) {return false;}
  if (!std::isfinite(sample) || !std::isfinite(now)) {return false;}
  if (sample > now + 0.05) {return false;}
  if (now - sample > 0.5) {return false;}
  if (prev >= 0.0 && sample + 1e-4 < prev) {return false;}
  return true;
}

inline FaultAct positionFault(
  bool estop, bool paused, bool odom_valid, double odom_age, double odom_receive_age,
  bool sp_valid, double sp_receive_age, double sp_timeout)
{
  if (estop) {return FaultAct::CutMotors;}
  if (paused) {return FaultAct::None;}
  if (!odom_valid || odom_age > 0.3 || odom_receive_age > 0.3) {return FaultAct::Descend;}
  if (!sp_valid || sp_receive_age > sp_timeout) {return FaultAct::Descend;}
  return FaultAct::None;
}

// 急停锁存。armed=true 不能解除；必须显式复位，且当前不能处于解锁。
inline bool estopRelease(bool latched, bool reset, bool armed)
{
  return latched && reset && !armed;
}

struct EstimateHealth
{
  const char * source;
  bool vio_ok;
};

// use_vio=false 时不得报告 VIO 健康。真值模式单独标明，不伪装成视觉。
inline EstimateHealth classifyEstimate(
  bool ground_truth, bool use_vio, bool initialized, bool aligned, double age, double timeout, int reject)
{
  if (ground_truth) {return {"ground_truth", false};}
  if (!use_vio) {return {initialized ? "disabled" : "waiting", false};}
  if (!initialized) {return {"waiting", false};}
  if (aligned && age >= 0.0 && age < timeout && reject < 5) {return {"healthy", true};}
  return {"degraded", false};
}

}  // namespace rm_drone
