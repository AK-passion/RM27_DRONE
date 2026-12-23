#pragma once

#include <chrono>
#include <cstdint>
#include <Eigen/Geometry>

namespace io {

// 引导回路只交换主机单调时间。飞控采样时间单独用于检查顺序和航向差分。
struct FlightState {
  using TimePoint = std::chrono::steady_clock::time_point;
  TimePoint received{};
  std::int64_t sample_timestamp_ns{};
  Eigen::Quaterniond ned_from_frd = Eigen::Quaterniond::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // NED，m/s
  double z{}, yaw{}, yaw_rate{};  // NED 下坐标 m，航向 rad，航向角速度 rad/s
  bool valid{false};

  bool fresh(TimePoint now) const {
    return valid && now - received <= std::chrono::milliseconds(100);
  }
};

}  // namespace io
