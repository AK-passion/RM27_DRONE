#pragma once

#include "io/serial/flight_state.hpp"
#include "tools/time_sync.hpp"
#include "tools/pose_history.hpp"
#include <chrono>
#include <cstdint>
#include <optional>
#include <yaml-cpp/yaml.h>

namespace vision { struct Observation; }

namespace tracking {

// 仅表达相对量，轴向为 NED。raw 和 filtered 均对应图像时刻，center 对应控制时刻。
struct Target {
  Eigen::Vector3d raw, filtered, center, normal;
  double age_ms, gain;
  double feedback_age_s{};  // 控制时刻与最新飞控采样时刻之间的预测时长
};

enum class TrackingState { LOST, TRACKING, TEMP_LOST };

// 固定机库标志。由控制线程依次交入每包飞控反馈和最新图像观测。
class Tracker {
 public:
  explicit Tracker(const YAML::Node &config);
  TrackingState status() const { return status_; }
  void push(const io::FlightState &sample);
  std::optional<Target> update(const vision::Observation &obs, const io::FlightState &state,
                               std::chrono::steady_clock::time_point now);

 private:
  void clear_target();
  TrackingState status_{TrackingState::LOST};
  tools::TimeSync clock_;
  rm_drone::PoseHistory history_;
  io::FlightState previous_;
  Eigen::Vector3d displacement_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d at_image_ = Eigen::Vector3d::Zero();
  std::optional<Target> estimate_;
  std::chrono::steady_clock::time_point last_image_{};
  std::int64_t anchor_ns_{};
  double variance_{}, process_noise_, measurement_noise_, normal_alpha_;
  std::chrono::milliseconds camera_delay_;
};

}  // namespace tracking
