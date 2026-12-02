// VIO 适配接口：同一个 VioManager 持续接收 IMU 和图像，保留历次运动状态。
#pragma once

#include "io/serial/serial.hpp"
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <optional>

namespace ov_msckf { class VioManager; }

namespace vio {

struct Estimate {
  double camera_time_s;
  Eigen::Vector3d position_in_local_m;
  Eigen::Matrix3d local_to_imu_rotation;
  Eigen::Vector3d velocity_in_local_m_s;
};

// Use one manager for the entire sequence. Call from a single processing thread.
void feed_imu(ov_msckf::VioManager &manager, const io::ImuSample &sample);
// Feed IMU through the frame exposure time (including camera-IMU offset) first.
std::optional<Estimate> feed_frame(ov_msckf::VioManager &manager,
                                   std::int64_t timestamp_ns, const cv::Mat &gray);

}  // namespace vio
