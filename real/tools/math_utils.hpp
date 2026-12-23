// 中文导读（math_utils）：公共向量、旋转和数值计算工具。
// 公共数学工具：提供模块复用的旋转、向量等运算。
#pragma once

#include <cmath>

#include <Eigen/Geometry>

namespace rm_drone
{

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 2 * kPi;

inline double yawOf(const Eigen::Quaterniond & q)
{
  return std::atan2(
    2.0 * (q.w() * q.z() + q.x() * q.y()),
    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

inline double wrapPi(double a)
{
  while (a > kPi) {a -= kTwoPi;}
  while (a < -kPi) {a += kTwoPi;}
  return a;
}

}  // namespace rm_drone
