// 中文导读（pose_history）：历史位姿缓存和按时间插值查询。
// 位姿历史缓存：按图像时间查找并插值位姿；新端短时查询使用最新位姿，不做运动预测。
#pragma once
// Bounded odometry history for image-time pose lookup. The ROS nodes interpolated
// odometry at the camera timestamp instead of using the newest pose; this keeps
// that behavior without ROS/tf.
#include <algorithm>
#include <array>
#include <iterator>
#include <cmath>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

namespace rm_drone
{

// 历史位姿缓存使用的地图系里程计，独立于当前的 NED 飞控反馈。
struct OdometrySample
{
  double stamp_s{-1.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};       // map <- body
  Eigen::Vector3d body_linear_velocity{Eigen::Vector3d::Zero()};  // body frame, m/s
  Eigen::Vector3d body_angular_velocity{Eigen::Vector3d::Zero()}; // body frame, rad/s
  std::array<double, 3> position_variance{{0.0, 0.0, 0.0}};
  std::array<double, 3> orientation_variance{{0.0, 0.0, 0.0}};
  std::array<double, 3> velocity_variance{{0.0, 0.0, 0.0}};
};

class PoseHistory
{
public:
  explicit PoseHistory(std::size_t capacity = 400) : capacity_(capacity) {}

  void clear() {samples_.clear();}

  void push(const OdometrySample & sample)
  {
    if (!std::isfinite(sample.stamp_s) || !sample.position.allFinite() ||
      !sample.orientation.coeffs().allFinite()) {
      return;
    }
    if (!samples_.empty() && sample.stamp_s <= samples_.back().stamp_s) {return;}
    samples_.push_back(sample);
    while (samples_.size() > capacity_) {samples_.pop_front();}
  }

  // Returns map<-body at `stamp`. Allows `max_gap` seconds of extrapolation at
  // the newest end; older-than-oldest samples are rejected.
  std::optional<Eigen::Isometry3d> poseAt(double stamp, double max_gap = 0.05) const
  {
    if (samples_.empty() || !std::isfinite(stamp)) {return std::nullopt;}
    if (stamp < samples_.front().stamp_s) {return std::nullopt;}
    if (stamp >= samples_.back().stamp_s) {
      if (stamp - samples_.back().stamp_s > max_gap) {return std::nullopt;}
      return toIsometry(samples_.back());
    }
    const auto upper = std::lower_bound(samples_.begin(), samples_.end(), stamp,
      [](const OdometrySample & sample, double value) {return sample.stamp_s < value;});
    if (upper == samples_.begin()) {return toIsometry(samples_.front());}
    const auto lower = std::prev(upper);
    const double span = upper->stamp_s - lower->stamp_s;
    if (!(span > 1e-9) || span > 0.1) {return std::nullopt;}
    const double alpha = (stamp - lower->stamp_s) / span;
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.translation() = (1.0 - alpha) * lower->position + alpha * upper->position;
    out.linear() = lower->orientation.normalized().slerp(alpha, upper->orientation.normalized()).toRotationMatrix();
    return out;
  }

  std::optional<OdometrySample> latest() const
  {
    if (samples_.empty()) {return std::nullopt;}
    return samples_.back();
  }

  bool empty() const {return samples_.empty();}

private:
  static Eigen::Isometry3d toIsometry(const OdometrySample & sample)
  {
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.translation() = sample.position;
    out.linear() = sample.orientation.normalized().toRotationMatrix();
    return out;
  }

  std::size_t capacity_;
  std::deque<OdometrySample> samples_;
};

}  // namespace rm_drone
