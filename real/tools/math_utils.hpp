// 中文导读（math_utils）：公共向量、旋转和数值计算工具。
// 公共数学工具：提供模块复用的旋转、向量等运算。
#pragma once

#include <cmath>

#include <Eigen/Geometry>

#include "tools/types.hpp"

namespace rm_drone
{

inline double yawOf(const Quat & q)
{
  return std::atan2(
    2.0 * (q.w() * q.z() + q.x() * q.y()),
    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

inline double wrapPi(double a)
{
  while (a > M_PI) {a -= 2.0 * M_PI;}
  while (a < -M_PI) {a += 2.0 * M_PI;}
  return a;
}

}  // namespace rm_drone
