#pragma once

#include <chrono>
#include <cstdint>
#include <Eigen/Geometry>

namespace io {

// 主机单调时间用于判断时效，飞控采样时间用于差分和积分。
struct FlightState {
  using TimePoint = std::chrono::steady_clock::time_point;
  TimePoint received{};
  std::int64_t sample_timestamp_ns{};
  Eigen::Quaterniond ned_from_frd = Eigen::Quaterniond::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // NED，m/s
  double z{}, yaw{}, yaw_rate{};  // NED 下坐标 m，航向 rad，航向角速度 rad/s
  bool valid{false};

  // 相邻采样间的 NED 位移（m）。调用方负责检查时间间隔和处理断流。
  Eigen::Vector3d displacement_from(const FlightState &previous) const {
    const auto dt_ns = sample_timestamp_ns - previous.sample_timestamp_ns;
    return (previous.velocity + velocity) * (0.5e-9 * dt_ns);
  }

  bool fresh(TimePoint now) const {
    return valid && now - received <= std::chrono::milliseconds(100);
  }
};

}  // namespace io
