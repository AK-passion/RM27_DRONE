// 把项目数据转换为 OpenVINS 输入。时间从纳秒转秒；图像必须为单通道 8 位灰度。
#include "tasks/vio/vio.hpp"
#include "core/VioManager.h"
#include "state/State.h"
#include "types/IMU.h"
#include "utils/sensor_data.h"
#include <stdexcept>

namespace vio {

void feed_imu(ov_msckf::VioManager &manager, const io::ImuSample &sample) {
  ov_core::ImuData data;
  data.timestamp = sample.timestamp_ns * 1e-9;
  data.wm = Eigen::Map<const Eigen::Vector3d>(sample.angular_velocity_rad_s.data());
  data.am = Eigen::Map<const Eigen::Vector3d>(sample.specific_force_m_s2.data());
  manager.feed_measurement_imu(data);
}

std::optional<Estimate> feed_frame(ov_msckf::VioManager &manager,
                                   std::int64_t timestamp_ns, const cv::Mat &gray) {
  if (gray.empty() || gray.type() != CV_8UC1)
    throw std::invalid_argument("VIO requires a mono8 image");

  ov_core::CameraData frame;
  frame.timestamp = timestamp_ns * 1e-9;
  frame.sensor_ids = {0};
  frame.images = {gray};
  frame.masks = {cv::Mat::zeros(gray.size(), CV_8UC1)};
  manager.feed_measurement_camera(frame);
  const auto state = manager.get_state();
  if (!manager.initialized() || state->_timestamp != frame.timestamp)
    return std::nullopt;
  return Estimate{state->_timestamp, state->_imu->pos(), state->_imu->Rot(),
                  state->_imu->vel()};
}

}  // namespace vio
