// 故障条件辅助函数：检查时间戳是否可用，以及急停解除条件。
#pragma once
#include <cmath>

namespace rm_drone
{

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

// 急停锁存。armed=true 不能解除；必须显式复位，且当前不能处于解锁。
inline bool estopRelease(bool latched, bool reset, bool armed)
{
  return latched && reset && !armed;
}

}  // namespace rm_drone
